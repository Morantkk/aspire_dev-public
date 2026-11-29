# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0
"""Board-on-table station calibration: nothing is measured by hand.

A ChArUco board rests on the table and does not move. Each arm carries its wrist
camera through a fixed joint trajectory that looks at the board from many
directions; the wrist hand-eye solve (AX=XB) also places the board in that
arm's frame. The left arm defines world, so the shared board gives the right
arm's base and the fixed camera.

The whole trajectory is checked in the station model before the first move:
joint limits, table clearance and the distance between the arms. Nothing
outside the model is avoided.
"""

from __future__ import annotations

from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .core import Board, Detector, solve_hand_eye, transform

SIDES = ("left", "right")
#: Lowest any moving link may come to the table, in the model.
TABLE_CLEARANCE_M = 0.05
ARM_CLEARANCE_M = 0.12
LIMIT_MARGIN_RAD = 0.02
#: Longest joint step between two clearance checks along a leg.
CHECK_STEP_RAD = 0.05
#: A start pose this close to Home is driven Home first. The power-on pose is
#: just past a joint limit, so it cannot be a checked start itself.
NEAR_HOME_RAD = 0.2
ARRIVAL_TOLERANCE_RAD = 0.02
#: Views with fewer corners are not used: a few corners in a row give a board
#: pose that is far off, and one such view spoils the hand-eye solve. Fewer at
#: the first pose means the board is not where the trajectory looks.
MIN_VIEW_CORNERS = 12
FIXED_FRAMES = 15
#: Wrist camera centre in the link-6 frame, metres: a D405 on the AIRBOT bracket,
#: both arms measured within 5 mm of this. The meshes do not contain the camera,
#: so the clearance checks add points around it and along its bracket.
WRIST_CAMERA_M = np.array([-0.010, -0.075, 0.123])
_CAMERA_POINTS = np.vstack(
    [WRIST_CAMERA_M + 0.03 * offset for offset in np.vstack([np.zeros(3), np.eye(3), -np.eye(3)])]
    + [WRIST_CAMERA_M * [1.0, 0.5, 1.0]]
)


def mean_transform(transforms) -> np.ndarray:
    stack = np.array([transform(value) for value in transforms])
    result = np.eye(4)
    result[:3, :3] = Rotation.from_matrix(stack[:, :3, :3]).mean().as_matrix()
    result[:3, 3] = stack[:, :3, 3].mean(axis=0)
    return result


def _closer(tree: cKDTree, cloud: np.ndarray, limit: float = ARM_CLEARANCE_M) -> bool:
    """Whether any point of ``cloud`` is within ``limit`` of the tree's points."""
    return bool(np.isfinite(tree.query(cloud, distance_upper_bound=limit)[0]).any())


class Scene:
    """The station model as kinematics and clearance oracle."""

    def __init__(self, model_xml: Path):
        import mujoco

        self._mujoco = mujoco
        self.model = model = mujoco.MjModel.from_xml_path(str(model_xml))
        self.data = mujoco.MjData(model)
        self.address, self.limits, self._meshes, self._moving = {}, {}, {}, {}
        for side in SIDES:
            joints = [model.joint(f"{side}_joint{index}") for index in range(1, 7)]
            self.address[side] = [int(joint.qposadr[0]) for joint in joints]
            self.limits[side] = np.array([joint.range for joint in joints])
            self._meshes[side], moving = [], []
            for geom in range(model.ngeom):
                body = model.body(model.geom_bodyid[geom]).name
                if (
                    body.startswith(f"{side}_")
                    and model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH
                ):
                    mesh = model.geom_dataid[geom]
                    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
                    vertices = model.mesh_vert[start : start + count : 6]
                    self._meshes[side].append((geom, vertices))
                    # The base and link 1 do not leave the mount.
                    moving += [body not in (f"{side}_arm", f"{side}_link_1")] * len(vertices)
            self._moving[side] = np.array(moving + [True] * len(_CAMERA_POINTS))

    def _pose(self, side: str, joints) -> None:
        self.data.qpos[self.address[side]] = joints
        self._mujoco.mj_kinematics(self.model, self.data)

    def _body(self, name: str) -> np.ndarray:
        body = self.data.body(name)
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = body.xmat.reshape(3, 3), body.xpos
        return pose

    def link6(self, side: str, joints) -> np.ndarray:
        self._pose(side, joints)
        return self._body(f"{side}_link_6")

    def base(self, side: str) -> np.ndarray:
        self._mujoco.mj_kinematics(self.model, self.data)
        return self._body(f"{side}_arm")

    def cloud(self, side: str, joints) -> np.ndarray:
        """Surface points of one arm, with its wrist camera, in world."""
        link6 = self.link6(side, joints)
        return np.vstack(
            [
                vertices @ self.data.geom_xmat[geom].reshape(3, 3).T + self.data.geom_xpos[geom]
                for geom, vertices in self._meshes[side]
            ]
            + [_CAMERA_POINTS @ link6[:3, :3].T + link6[:3, 3]]
        )

    def blocked(self, side: str, cloud: np.ndarray, joints) -> str | None:
        """Why one arm may not be at ``joints`` on its own, or None."""
        lower, upper = self.limits[side].T
        if np.any(joints < lower + LIMIT_MARGIN_RAD) or np.any(joints > upper - LIMIT_MARGIN_RAD):
            return "joint limit"
        if cloud[self._moving[side], 2].min() < TABLE_CLEARANCE_M:
            return "table"
        return None

    def leg_blocked(self, legs: dict, parked: dict) -> str | None:
        """Why straight joint-space legs are not clear, or None.

        ``legs`` maps each moving arm to (start, goal); two arms move in
        lockstep. ``parked`` maps the arms that stand still to their joints.
        """
        travel = max(float(np.max(np.abs(goal - start))) for start, goal in legs.values())
        fractions = np.linspace(0.0, 1.0, int(np.ceil(travel / CHECK_STEP_RAD)) + 1)
        still = [cKDTree(self.cloud(side, joints)) for side, joints in parked.items()]
        swept = {}
        for side, (start, goal) in legs.items():
            swept[side] = []
            for fraction in fractions:
                joints = start + fraction * (goal - start)
                cloud = self.cloud(side, joints)
                reason = self.blocked(side, cloud, joints)
                if reason is None and any(_closer(tree, cloud) for tree in still):
                    reason = "other arm"
                if reason is not None:
                    return f"{side} arm, {reason}"
                swept[side].append(cloud)
        if len(swept) == 2:
            # Lockstep is commanded, not guaranteed: every position of one arm
            # on this leg is checked against every position of the other.
            first, second = swept.values()
            for cloud in first:
                tree = cKDTree(cloud)
                if any(_closer(tree, other) for other in second):
                    return "the two arms come too close"
        return None


def check_plan(scene: Scene, starts: dict, paths: dict, groups) -> None:
    """Refuse, before any motion, a trajectory that is not clear in the model."""
    at = {}
    for side in SIDES:
        if np.max(np.abs(starts[side] - paths[side][0])) > NEAR_HOME_RAD:
            raise RuntimeError(f"{side} arm is not near Home; send both arms Home first")
        lower, upper = scene.limits[side].T
        at[side] = np.clip(starts[side], lower + LIMIT_MARGIN_RAD, upper - LIMIT_MARGIN_RAD)
    for group in groups:
        for index in range(len(paths[group[0]])):
            legs = {
                s: (at[s] if index == 0 else paths[s][index - 1], paths[s][index]) for s in group
            }
            reason = scene.leg_blocked(legs, {s: at[s] for s in SIDES if s not in group})
            if reason is not None:
                raise RuntimeError(
                    f"the calibration trajectory is not clear in the model at leg {index} "
                    f"({reason}); nothing was moved"
                )
        for side in group:
            at[side] = paths[side][-1]


def _move(arms: dict, targets: dict, limits: dict, speed: float, poll) -> None:
    """Drive the given arms to their targets in lockstep and wait until all have arrived."""
    starts = {side: arms[side].get_joint_pos() for side in targets}
    travel = max(float(np.max(np.abs(targets[side] - starts[side]))) for side in targets)
    duration = max(0.5, travel / speed)
    began = time.monotonic()
    while True:
        poll()
        fraction = min(1.0, (time.monotonic() - began) / duration)
        for side, target in targets.items():
            # Clipped for the power-on pose, which starts just past a limit.
            arms[side].command(
                np.clip(starts[side] + fraction * (target - starts[side]), *limits[side].T)
            )
        if fraction == 1.0:
            break
        time.sleep(0.02)
    deadline = time.monotonic() + 4.0
    while any(
        np.max(np.abs(arms[side].get_joint_pos() - target)) > ARRIVAL_TOLERANCE_RAD
        for side, target in targets.items()
    ):
        if time.monotonic() > deadline:
            raise RuntimeError("an arm did not reach its calibration pose; the arms hold here")
        poll()
        time.sleep(0.02)


def _view(arm, camera, detect, scene: Scene, side: str, window_s: float) -> dict | None:
    """Best stationary board view at the current pose, with link 6 from the model."""
    best = None
    deadline = time.monotonic() + window_s
    while True:
        before = arm.get_joint_pos()
        if not camera.grab():
            raise RuntimeError("camera stopped delivering frames; calibration stopped")
        image = camera.get_image()
        after = arm.get_joint_pos()
        found = detect(image)
        if (
            found is not None
            and found["corners"] >= MIN_VIEW_CORNERS
            and found["reprojection_rms_px"] <= 2.0
            and np.max(np.abs(after - before)) <= 0.005
            and (best is None or found["corners"] > best["corners"])
        ):
            joints = (before + after) / 2
            best = {
                **found,
                "T_base_from_ee": scene.link6(side, joints).tolist(),
                "joints": joints.tolist(),
                "image": image,
            }
        if time.monotonic() >= deadline:
            return best


def capture_fixed(camera, detect, out: Path) -> dict:
    """Average the fixed camera's view of the resting board."""
    import cv2

    views, image = [], None
    for _ in range(FIXED_FRAMES):
        if not camera.grab():
            raise RuntimeError("fixed camera stopped delivering frames")
        image = camera.get_image()
        found = detect(image)
        if found is not None and found["corners"] >= 12 and found["reprojection_rms_px"] <= 2.0:
            views.append(found)
    if image is not None:
        cv2.imwrite(str(out / "fixed.png"), image)
    if len(views) < FIXED_FRAMES // 3:
        raise RuntimeError(
            "the fixed camera does not see the board (need 12 corners); "
            "move the board into its view, clear of the arms"
        )
    return {
        "T_camera_from_board": mean_transform(v["T_camera_from_board"] for v in views).tolist(),
        "corners": int(np.median([v["corners"] for v in views])),
        "reprojection_rms_px": float(np.median([v["reprojection_rms_px"] for v in views])),
        "frames": len(views),
    }


def solve_tabletop(dataset: dict, *, translation_mm: float = 10.0, rotation_deg: float = 3.0):
    """Wrist hand-eye per arm, then the right base and the fixed camera through the board."""
    wrists, boards = {}, {}
    for side in SIDES:
        samples = dataset["arms"][side]["samples"]
        wrists[side] = solve_hand_eye(
            samples,
            mode="wrist",
            max_translation_rms_mm=translation_mm,
            max_rotation_rms_deg=rotation_deg,
        )
        camera = transform(wrists[side]["T_parent_from_camera"])
        boards[side] = mean_transform(
            transform(s["T_base_from_ee"]) @ camera @ transform(s["T_camera_from_board"])
            for s in samples
        )
    # The right chain used the model's right base; the board says where it really is.
    model_base = {s: transform(dataset["arms"][s]["T_world_from_base_model"]) for s in SIDES}
    right_base = boards["left"] @ np.linalg.inv(boards["right"]) @ model_base["right"]
    fixed = boards["left"] @ np.linalg.inv(transform(dataset["fixed"]["T_camera_from_board"]))
    correction = right_base @ np.linalg.inv(model_base["right"])
    return {
        "wrist_cameras": wrists,
        "T_world_from_board": boards["left"].tolist(),
        "board_tilt_deg": float(np.degrees(np.arccos(abs(boards["left"][2, 2])))),
        "board_height_m": float(boards["left"][2, 3]),
        "T_world_from_right_base": right_base.tolist(),
        "right_base_shift_mm": ((right_base[:3, 3] - model_base["right"][:3, 3]) * 1000).tolist(),
        "right_base_rotation_deg": float(
            np.degrees(Rotation.from_matrix(correction[:3, :3]).magnitude())
        ),
        "arm_base_distance_m": float(np.linalg.norm(right_base[:3, 3] - model_base["left"][:3, 3])),
        "T_world_from_fixed_camera": fixed.tolist(),
    }


def refresh_kinematics(dataset: dict) -> dict:
    """Recompute base and link-6 poses from the saved joints with the current station model."""
    scene = Scene(Path(dataset["model_xml"]))
    for side in SIDES:
        entry = dataset["arms"][side]
        entry["T_world_from_base_model"] = scene.base(side).tolist()
        for sample in entry["samples"]:
            sample["T_base_from_ee"] = scene.link6(side, sample["joints"]).tolist()
    return dataset


def table_frame_bases(dataset: dict, board_thickness_m: float) -> dict[str, np.ndarray]:
    """Arm base poses as the board measured them, with world z = 0 on the table under it.

    The left arm keeps its place and heading; the right arm goes where the shared
    board puts it; both move in z so that the board's face is its thickness high.
    """
    solution = solve_tabletop(dataset)
    drop = np.eye(4)
    drop[2, 3] = board_thickness_m - solution["board_height_m"]
    return {
        "left": drop @ transform(dataset["arms"]["left"]["T_world_from_base_model"]),
        "right": drop @ transform(solution["T_world_from_right_base"]),
    }


def write_arm_bases(description: Path, bases: dict[str, np.ndarray]) -> list[Path]:
    """Set both arm base poses in the station MuJoCo XML and in every URDF beside it."""

    def text(values) -> str:
        return " ".join(f"{float(v) + 0.0:.9g}" for v in values)

    contents = {}
    for path in sorted([*description.glob("*.xml"), *description.glob("*.urdf")]):
        content = path.read_text(encoding="utf-8")
        for side in SIDES:
            pose = transform(bases[side], f"{side} base")
            rotation = Rotation.from_matrix(pose[:3, :3])
            if path.suffix == ".xml":
                pattern = rf'(<body name="{side}_arm" pos=")[^"]*(" quat=")[^"]*(")'
                values = (text(pose[:3, 3]), text(rotation.as_quat()[[3, 0, 1, 2]]))
            else:
                pattern = (
                    rf'(<joint name="{side}_arm_joint" type="fixed">\s*<parent[^\n]*\n'
                    rf'\s*<origin xyz=")[^"]*(" rpy=")[^"]*(")'
                )
                values = (text(pose[:3, 3]), text(rotation.as_euler("xyz")))
            content, count = re.subn(
                pattern,
                lambda match, values=values: match[1] + values[0] + match[2] + values[1] + match[3],
                content,
            )
            if count != 1:
                raise ValueError(
                    f"{path.name}: expected exactly one {side} arm base, found {count}"
                )
        contents[path] = content
    # Written only once every file has matched, so the model is never half changed.
    for path, content in contents.items():
        path.write_text(content, encoding="utf-8")
    return list(contents)


def write_solution(dataset: dict, output_dir: Path) -> dict:
    """Solve and write tabletop.json plus a fixed-camera calibration.json for installation."""
    solution = solve_tabletop(dataset)
    left = solution["wrist_cameras"]["left"]
    fixed = dataset["fixed"]
    record = {
        "schema_version": 1,
        "camera_name": fixed["camera_name"],
        "camera_serial": fixed["camera_serial"],
        "mode": "fixed",
        "arm": "left",
        "parent_frame": "world",
        "model_xml": dataset["model_xml"],
        "resolution": fixed["resolution"],
        "intrinsics": fixed["intrinsics"],
        "distortion": fixed["distortion"],
        "board": dataset["board"],
        "captured_at": dataset["captured_at"],
        "solution": {
            "method": f"tabletop board via left wrist ({left['method']})",
            "T_parent_from_camera": solution["T_world_from_fixed_camera"],
            "translation_rms_mm": left["translation_rms_mm"],
            "rotation_rms_deg": left["rotation_rms_deg"],
            "sample_count": left["sample_count"],
        },
    }
    for name, payload in (
        (
            "tabletop.json",
            {k: v for k, v in dataset.items() if k != "arms"} | {"solution": solution},
        ),
        ("calibration.json", record),
    ):
        path = output_dir / name
        if path.exists():
            raise ValueError(f"{name} already exists; choose a new output directory")
        path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")
    return solution


def calibrate_tabletop(args, *, open_arm=None, open_camera=None) -> dict:
    """Capture all three cameras against a board resting on the table, then solve."""
    if not args.confirm_motion:
        raise ValueError("tabletop calibration moves both arms; pass --confirm-motion")
    if not np.isfinite(args.speed) or not 0 < args.speed <= 0.3:
        raise ValueError("calibration speed must be in (0, 0.3] rad/s")
    import cv2

    from cap_harness.yam_real.config import load_yam_station_config

    from .airbot_tabletop_poses import AIM_POINT_M, POSES

    if open_arm is None:
        from .arm_client import ArmClient as open_arm
    if open_camera is None:
        from .camera import RealSenseCamera

        def open_camera(serial, resolution):
            return RealSenseCamera(serial, resolution=resolution)

    config = load_yam_station_config(args.station, config_root=args.config_root)
    if config.airbot is None:
        raise ValueError("the tabletop trajectory is for the AIRBOT station")
    board = Board(
        args.squares_x, args.squares_y, args.square_length, args.marker_length, args.dictionary
    )
    detector = Detector(board)
    scene = Scene(config.model_xml)
    specs = {"fixed": config.camera} | {s: config.aux_cameras[f"wrist_{s}"] for s in SIDES}
    # Every arm: Home, the trajectory, Home.
    home = {s: np.asarray(config.arms[s].home_joints, dtype=float) for s in SIDES}
    paths = {s: [home[s], *np.asarray(POSES[s], dtype=float), home[s]] for s in SIDES}
    count = len(POSES["left"])
    groups = [SIDES] if args.together else [(side,) for side in SIDES]
    args.output_dir.mkdir(parents=True, exist_ok=False)
    cameras, arms, detect, dataset, moved = {}, {}, {}, {}, set()

    def save() -> None:
        (args.output_dir / "samples.json").write_text(
            json.dumps(dataset, indent=2, allow_nan=False)
        )

    try:
        # Claim every camera before any motor command: a running camera owner
        # makes this fail instead of calibrating beside a live session.
        for key, spec in specs.items():
            cameras[key] = open_camera(spec.serial, spec.resolution)
            cameras[key].open()

        def info(key) -> dict:
            intrinsics, distortion, resolution = cameras[key].get_intrinsics()
            detect[key] = lambda image: detector.detect(
                cv2.cvtColor(image, cv2.COLOR_BGR2RGB), intrinsics, distortion
            )
            return {
                "camera_name": specs[key].role,
                "camera_serial": specs[key].serial,
                "resolution": list(resolution),
                "intrinsics": intrinsics.tolist(),
                "distortion": distortion.tolist(),
            }

        dataset = {
            "schema_version": 1,
            "mode": "tabletop",
            "station": config.station,
            "model_xml": str(config.model_xml),
            "board": asdict(board),
            "captured_at": datetime.now(timezone.utc).isoformat(),
            "fixed": info("fixed"),
            "arms": {
                side: info(side)
                | {"T_world_from_base_model": scene.base(side).tolist(), "samples": []}
                for side in SIDES
            },
        }
        dataset["fixed"] |= capture_fixed(cameras["fixed"], detect["fixed"], args.output_dir)
        print(f"[fixed] board seen: {dataset['fixed']['corners']} corners", flush=True)
        for side in SIDES:
            arms[side] = open_arm(config.arms[side].host, config.arms[side].port)
        print("checking the trajectory in the model ...", flush=True)
        check_plan(scene, {s: arms[s].get_joint_pos() for s in SIDES}, paths, groups)

        def grab() -> None:
            for camera in cameras.values():
                camera.grab()

        for group in groups:
            name = " + ".join(group)

            def go(index: int, label: str, group=group, name=name) -> None:
                if args.step:
                    input(f"[{name}] Enter moves to {label} ")
                moved.update(group)
                targets = {side: paths[side][index] for side in group}
                _move(arms, targets, scene.limits, args.speed, grab)

            go(0, "Home")
            for index in range(1, count + 1):
                go(index, f"pose {index}/{count}")
                deadline = time.monotonic() + args.settle_s
                while time.monotonic() < deadline:
                    grab()
                for side in group:
                    found = _view(
                        arms[side], cameras[side], detect[side], scene, side, args.window_s
                    )
                    corners = 0 if found is None else found["corners"]
                    if index == 1 and found is None:
                        go(0, "Home")
                        raise RuntimeError(
                            f"the {side} wrist camera does not see the board at the first pose; "
                            f"put the board's centre near x = {AIM_POINT_M[0]} m, "
                            f"y = {AIM_POINT_M[1]} m (world) and run again"
                        )
                    if found is None:
                        print(f"[{side}] pose {index}/{count}: no board", flush=True)
                        continue
                    cv2.imwrite(
                        str(args.output_dir / f"{side}-{index:02d}.png"), found.pop("image")
                    )
                    dataset["arms"][side]["samples"].append(found | {"pose": index})
                    print(
                        f"[{side}] pose {index}/{count}: {corners} corners, "
                        f"{found['reprojection_rms_px']:.2f} px",
                        flush=True,
                    )
                # After every pose: an interrupted run keeps what it captured.
                save()
            go(count + 1, "Home")
    finally:
        try:
            for side, arm in arms.items():
                try:
                    if side in moved:
                        arm.hold()
                finally:
                    arm.close()
        finally:
            for camera in cameras.values():
                camera.close()
    return write_solution(dataset, args.output_dir)
