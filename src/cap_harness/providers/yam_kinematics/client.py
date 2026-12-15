"""YAM's own mink IK behind the harness ``IKProvider`` seam.

The shipped PyRoki provider solves a seven-joint Panda and rejects a YAM seed
outright ("seed joints must be a finite seven-joint vector"). Rather than teach
that service a YAM description, this exposes the solver the station already
uses -- :class:`~cap_harness.yam_real.kinematics.YamKinematics`, mink over the
calibrated station model -- at the same seam. The protocol is the harness's;
only the solver is ours.

It earns its place next to the cuRobo planner because the two answer different
questions. cuRobo returns a configuration reached by a **collision-free plan**,
which is what you want before moving. This returns the configuration that
**satisfies the pose**, which is what you want when asking whether a pose is
reachable at all -- and it runs in-process, with no service on the path.

That distinction is what makes the contact segment of a pick work. A descent
onto an object is, by construction, a move into the observed point cloud, so a
collision-aware planner is right to refuse it. Solving those waypoints here and
executing them as an explicitly ``collision_aware=False`` trajectory keeps the
refusal meaningful everywhere else instead of switching collision checking off
globally to get one motion through.
"""

from __future__ import annotations

import numpy as np

from ...contracts import IKResult, Pose, RobotState
from ...errors import ApiError, ErrorCode

_ARMS = ("left", "right")

#: How close the forward kinematics of a returned configuration must land to the
#: requested position for the solve to count as converged. Matches the default
#: execution tolerance in ``CapApi.move_to_pose``: a solution the executor would
#: reject on arrival must not be handed out as a success beforehand.
DEFAULT_IK_TOLERANCE_M = 0.01

ARM_DOF = 6

#: Iterations of the first solve (the solver's own default) and of each retry.
_FIRST_ITERATIONS = 20
_RETRY_ITERATIONS = 100
#: Sampled starts per arm for the retries, and the generator seed that fixes them.
_RETRY_SAMPLES = 12
_RETRY_SEED = 20261203
#: A retried solution must also match the requested orientation this closely. The
#: first solve is judged on position alone, as before; a start elsewhere in joint
#: space can land on the position with the tool turned, so it is held to more.
_RETRY_ORIENTATION_TOLERANCE_RAD = 0.05


class YamKinematicsIKProvider:
    """Local IK for the 6-DOF YAM arms."""

    def __init__(
        self,
        kinematics: object,
        *,
        tolerance_m: float = DEFAULT_IK_TOLERANCE_M,
    ) -> None:
        self._kin = kinematics
        self._tolerance_m = float(tolerance_m)
        self._limits: dict[str, tuple[np.ndarray, np.ndarray] | None] = {}
        self._sampled: dict[str, list[np.ndarray]] = {}

    def solve_ik(
        self,
        target_pose: Pose,
        robot_state: RobotState,
        *,
        arm: str = "primary",
    ) -> IKResult:
        side = "left" if arm not in _ARMS else arm

        try:
            current = {
                name: np.asarray(robot_state.joint_positions[name], dtype=float).reshape(ARM_DOF)
                for name in _ARMS
            }
            poses = {name: robot_state.end_effector_poses[name] for name in _ARMS}
        except (KeyError, TypeError, ValueError) as exc:
            return IKResult(
                ok=False,
                embodiment=robot_state.embodiment,
                error=ApiError(
                    code=ErrorCode.INVALID_REQUEST,
                    message=f"robot state does not carry both YAM arms: {exc}",
                ),
            )

        # The solver is bimanual and moves whatever it is given a target for, so
        # the arm we are not solving is pinned to its measured pose. Passing that
        # arm's current pose as its target is what "hold still" means here.
        targets: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for name in _ARMS:
            pose = target_pose if name == side else poses[name]
            quaternion = np.asarray(pose.quaternion_wxyz, dtype=float).reshape(4)
            targets[name] = (
                np.asarray(pose.position, dtype=float).reshape(3),
                # contracts carry wxyz; YamKinematics takes xyzw
                np.array([quaternion[1], quaternion[2], quaternion[3], quaternion[0]]),
            )

        # First the solve this provider has always done: one short run from the
        # measured configuration. When it converges nothing below runs, so every
        # pose that solved before still returns the same joints.
        attempts = 1
        try:
            joints, position_error_m, _ = self._attempt(
                side, targets, current, current[side], _FIRST_ITERATIONS
            )
        except Exception as exc:
            return self._solver_failure(robot_state, exc)
        if joints is None:
            return IKResult(
                ok=False,
                embodiment=robot_state.embodiment,
                error=ApiError(
                    code=ErrorCode.IK_FAILED,
                    message="solver returned an unusable configuration",
                ),
            )
        if np.isfinite(position_error_m) and position_error_m <= self._tolerance_m:
            return IKResult(
                ok=True,
                embodiment=robot_state.embodiment,
                joint_positions=joints,
                arm=side,
                diagnostics={
                    "solver": "mink",
                    "position_error_m": position_error_m,
                    "seed": "current",
                    "attempts": attempts,
                },
            )

        # It did not converge. That is not yet "unreachable": the solve is a
        # local descent of 20 steps, so a target far from the measured pose, or
        # one that needs the wrist turned over, is missed although a
        # configuration for it exists. Measured on the AIRBOT bench: 3 of 7
        # refusals in one bottle task were reachable poses.
        #
        # Retry from other starts, each a pure function of the arguments (the
        # sampled starts are fixed at construction). Longer from the measured
        # configuration first: if that converges it is the same branch and is
        # returned at once. Otherwise every other start is tried and the
        # converged solution nearest the measured joints wins, so the arm is not
        # sent through a larger reconfiguration than the pose needs.
        best_error = position_error_m if np.isfinite(position_error_m) else float("inf")
        chosen: tuple[float, np.ndarray, float, float, str] | None = None
        for label, seed in self._retry_seeds(side, current[side]):
            attempts += 1
            candidate, error_m, error_rad = self._attempt_or_none(
                side, targets, current, seed, _RETRY_ITERATIONS
            )
            if candidate is None or not np.isfinite(error_m):
                continue
            best_error = min(best_error, error_m)
            if error_m > self._tolerance_m or error_rad > _RETRY_ORIENTATION_TOLERANCE_RAD:
                continue
            if not self._within_joint_limits(side, candidate):
                continue
            change = float(np.max(np.abs(candidate - current[side])))
            if chosen is None or change < chosen[0]:
                chosen = (change, candidate, error_m, error_rad, label)
            if label == "current-extended":
                break

        if chosen is None:
            return IKResult(
                ok=False,
                embodiment=robot_state.embodiment,
                error=ApiError(
                    code=ErrorCode.IK_UNREACHABLE,
                    message=(
                        f"mink did not converge: best configuration is "
                        f"{best_error:.3f} m from the target "
                        f"(tolerance {self._tolerance_m:.3f} m, {attempts} starts tried)"
                    ),
                    details={"position_error_m": best_error, "arm": side, "attempts": attempts},
                ),
            )

        change, joints, position_error_m, orientation_error_rad, label = chosen
        return IKResult(
            ok=True,
            embodiment=robot_state.embodiment,
            joint_positions=joints,
            arm=side,
            diagnostics={
                "solver": "mink",
                "position_error_m": position_error_m,
                "orientation_error_rad": orientation_error_rad,
                "seed": label,
                "attempts": attempts,
                # How far the largest joint has to travel. A solution found from
                # another start can be on another branch (wrist turned over); the
                # caller sees that here before it plans the move.
                "max_joint_change_rad": change,
            },
        )

    # -- one solve -----------------------------------------------------------

    def _attempt(
        self,
        side: str,
        targets: dict[str, tuple[np.ndarray, np.ndarray]],
        current: dict[str, np.ndarray],
        seed: np.ndarray,
        max_iters: int,
    ) -> tuple[np.ndarray | None, float, float]:
        """Solve `side` from `seed`; return its joints and the achieved pose error.

        The other arm starts at its measured joints and is held at its measured
        pose. The errors come from forward kinematics of the returned joints:
        mink returns its best effort whether or not it converged, so a solution
        is checked before it is called a success. Without this an unreachable
        grasp comes back ok, and ``move_to_pose`` drives the arm at it and fails
        its own tolerance check afterwards -- after moving.
        """
        start = {name: (seed if name == side else current[name]) for name in _ARMS}
        # Seed the solver from the caller's state before solving. Without
        # this the call is not a function of its arguments: ``seeded=True``
        # means "continue from the CURRENT configuration", and that
        # configuration is shared mutable state left behind by whatever
        # solved last. The seed passed in here was reaching only the
        # opposite arm's hold target, never the arm actually being solved.
        #
        # The symptom is a solve that succeeds alone and fails in sequence.
        # Measured: a rim pose that solves from a clean solver fails with
        # "best configuration is 0.067 m from the target" once two dozen
        # unrelated reachability probes have run on the same instance --
        # which is exactly what a program does when it surveys the workspace
        # before planning into it.
        self._kin.seed(start["left"], start["right"])
        left_solution, right_solution = self._kin.inverse_kinematics(
            targets["left"][0],
            targets["left"][1],
            targets["right"][0],
            targets["right"][1],
            seeded=True,
            max_iters=max_iters,
        )
        joints = np.asarray(
            left_solution if side == "left" else right_solution, dtype=float
        ).reshape(-1)
        if joints.shape[0] != ARM_DOF or not bool(np.all(np.isfinite(joints))):
            return None, float("inf"), float("inf")

        left_position, left_quat, right_position, right_quat = self._kin.forward_kinematics(
            joints if side == "left" else current["left"],
            joints if side == "right" else current["right"],
        )
        achieved = left_position if side == "left" else right_position
        achieved_quat = np.asarray(left_quat if side == "left" else right_quat, dtype=float)
        position_error_m = float(
            np.linalg.norm(np.asarray(achieved, dtype=float).reshape(3) - targets[side][0])
        )
        # Angle between two unit quaternions (xyzw); the sign of q is irrelevant.
        overlap = abs(float(np.dot(achieved_quat.reshape(4), targets[side][1])))
        norm = float(np.linalg.norm(achieved_quat) * np.linalg.norm(targets[side][1]))
        orientation_error_rad = (
            float(2.0 * np.arccos(min(1.0, overlap / norm))) if norm > 0.0 else float("inf")
        )
        return joints, position_error_m, orientation_error_rad

    def _attempt_or_none(
        self,
        side: str,
        targets: dict[str, tuple[np.ndarray, np.ndarray]],
        current: dict[str, np.ndarray],
        seed: np.ndarray,
        max_iters: int,
    ) -> tuple[np.ndarray | None, float, float]:
        """A retry from a start the solver cannot use is skipped, not fatal."""
        try:
            return self._attempt(side, targets, current, seed, max_iters)
        except Exception:
            return None, float("inf"), float("inf")

    def _solver_failure(self, robot_state: RobotState, exc: Exception) -> IKResult:
        return IKResult(
            ok=False,
            embodiment=robot_state.embodiment,
            error=ApiError(
                code=ErrorCode.IK_FAILED,
                message=f"mink IK failed: {exc}",
                details={"exception_type": type(exc).__name__},
            ),
        )

    # -- other starts --------------------------------------------------------

    def _joint_limits(self, side: str) -> tuple[np.ndarray, np.ndarray] | None:
        """The solved arm's joint range from the station model, if it has one."""
        if side not in self._limits:
            limits = None
            model = getattr(self._kin, "model", None)
            if model is not None:
                from ...yam_real.kinematics import ARM_QSLICE

                # The station model has only hinge and slide joints, so a joint's
                # index is its qpos index.
                joint_range = np.asarray(model.jnt_range, dtype=float)[ARM_QSLICE[side]]
                if joint_range.shape == (ARM_DOF, 2) and bool(
                    np.all(joint_range[:, 0] < joint_range[:, 1])
                ):
                    limits = (joint_range[:, 0].copy(), joint_range[:, 1].copy())
            self._limits[side] = limits
        return self._limits[side]

    def _within_joint_limits(self, side: str, joints: np.ndarray) -> bool:
        limits = self._joint_limits(side)
        if limits is None:
            return True
        return bool(np.all(joints >= limits[0] - 1e-6) and np.all(joints <= limits[1] + 1e-6))

    def _retry_seeds(self, side: str, measured: np.ndarray) -> list[tuple[str, np.ndarray]]:
        """Starts for the retries, in order. Fixed per provider, so repeatable."""
        seeds = [("current-extended", measured), ("home", np.zeros(ARM_DOF))]
        limits = self._joint_limits(side)
        if limits is not None:
            if side not in self._sampled:
                rng = np.random.default_rng(_RETRY_SEED)
                self._sampled[side] = [
                    rng.uniform(limits[0], limits[1]) for _ in range(_RETRY_SAMPLES)
                ]
            seeds += [(f"sampled-{k}", seed) for k, seed in enumerate(self._sampled[side])]
        return seeds


__all__ = ["ARM_DOF", "DEFAULT_IK_TOLERANCE_M", "YamKinematicsIKProvider"]
