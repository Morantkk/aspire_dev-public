"""Design the fixed joint trajectory of the AIRBOT tabletop calibration.

Every pose points the wrist camera at one aim point on the table, from a
different direction, spin about the optical axis and distance. Poses are solved
with the station model and a measured wrist camera mount, kept only if both
arms can take them clear of the table with the board in view, chosen for
rotation diversity, ordered for short moves, and checked as a whole for both
arms moving in turn and at once. The result is written as
``calibration/airbot_tabletop_poses.py``.

    pixi run python scripts/airbot/design_tabletop_poses.py \
      --station airbot-bench --config-root stations \
      --calibration bringup-reports/calibration/20261129-tabletop
"""

from __future__ import annotations

import argparse
from itertools import product
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from cap_harness.yam_real.calibration import tabletop
from cap_harness.yam_real.calibration.core import Board, Detector
from cap_harness.yam_real.config import load_yam_station_config

SIDES = tabletop.SIDES
OUTPUT = Path(tabletop.__file__).with_name("airbot_tabletop_poses.py")
#: Gripper pitched down over the table: the IK seed, and the camera's upright.
SEED = {
    "left": np.array([-0.85, -1.4, 1.5, -1.571, 1.2, 1.571]),
    "right": np.array([0.85, -1.4, 1.5, -1.571, 1.2, 1.571]),
}
#: Candidate views, degrees and metres. ``out`` leans the view toward the arm's
#: own side, ``fwd`` along the table. Below about 20 degrees out, the two arms
#: taking the same view at once would meet over the board.
OUT, FWD, SPIN, DISTANCE = (20, 30, 40, 50), (-36, -24, -12, 0, 12), (-45, 0, 45), (0.34, 0.42)
#: Board placements a pose must still see: shifted and turned from the nominal.
SHIFTS_M, YAWS_DEG = (-0.06, 0.0, 0.06), (-105.0, -90.0, -75.0)
BOARD_THICKNESS_M = 0.008
#: Least distance between the arms when both take the same view.
PAIR_GAP_M = 0.15


def camera_target(side: str, nominal: np.ndarray, aim: np.ndarray, view) -> np.ndarray:
    out, fwd, spin, distance = view
    sign = 1.0 if side == "left" else -1.0
    up = Rotation.from_euler("y", fwd, degrees=True) * Rotation.from_euler(
        "x", -sign * out, degrees=True
    )
    axis = -up.apply([0.0, 0.0, 1.0])
    # The smallest turn that points the nominal camera along the view, then the spin.
    turn = np.cross(nominal[:3, 2], axis)
    angle = np.arctan2(np.linalg.norm(turn), nominal[:3, 2] @ axis)
    turn = turn / np.linalg.norm(turn) * angle if angle > 1e-9 else np.zeros(3)
    target = np.eye(4)
    target[:3, :3] = (
        Rotation.from_rotvec(turn)
        * Rotation.from_matrix(nominal[:3, :3])
        * Rotation.from_euler("z", sign * spin, degrees=True)
    ).as_matrix()
    target[:3, 3] = aim - distance * axis
    return target


def solve_joints(scene, side: str, mount: np.ndarray, target: np.ndarray, seed: np.ndarray):
    lower, upper = scene.limits[side].T + np.array([[0.05], [-0.05]])

    def error(joints):
        camera = scene.link6(side, joints) @ mount
        turn = Rotation.from_matrix(target[:3, :3].T @ camera[:3, :3]).as_rotvec()
        return np.r_[(camera[:3, 3] - target[:3, 3]) * 5.0, turn]

    solved = least_squares(error, np.clip(seed, lower, upper), bounds=(lower, upper), max_nfev=60)
    return solved.x if np.max(np.abs(solved.fun)) < 1e-3 else None


def visible_corners(points, intrinsics, distortion, resolution, camera, aim, shift, yaw) -> int:
    board = np.eye(4)
    board[:3, :3] = Rotation.from_euler("zx", [yaw, 180.0], degrees=True).as_matrix()
    board[:3, 3] = [aim[0] + shift[0], aim[1] + shift[1], BOARD_THICKNESS_M]
    view = np.linalg.inv(camera) @ board
    local = points @ view[:3, :3].T + view[:3, 3]
    pixels = cv2.projectPoints(local, np.zeros(3), np.zeros(3), intrinsics, distortion)[0]
    # Far outside the view the distortion model folds points back into the image,
    # so a corner must also be inside without distortion.
    ideal = (local[:, :2] / local[:, 2:]) @ intrinsics[:2, :2].T + intrinsics[:2, 2]
    inside = np.ones(len(local), dtype=bool)
    for pixel in (pixels.reshape(-1, 2), ideal):
        inside &= (pixel > 15).all(axis=1) & (pixel < np.array(resolution) - 15).all(axis=1)
    return int((inside & (local[:, 2] > 0.05)).sum())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--station", required=True)
    parser.add_argument("--config-root", default=None)
    parser.add_argument("--calibration", type=Path, required=True, help="tabletop result folder")
    parser.add_argument("--aim", type=float, nargs=2, default=(0.40, 0.0), metavar=("X", "Y"))
    parser.add_argument("--count", type=int, default=21)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()

    config = load_yam_station_config(args.station, config_root=args.config_root)
    scene = tabletop.Scene(config.model_xml)
    samples = json.loads((args.calibration / "samples.json").read_text())
    solution = json.loads((args.calibration / "tabletop.json").read_text())["solution"]
    points = Detector(Board(**samples["board"])).points
    aim = np.array([*args.aim, BOARD_THICKNESS_M])
    home = {s: np.asarray(config.arms[s].home_joints, dtype=float) for s in SIDES}
    parked = {s: cKDTree(scene.cloud(s, home[s])) for s in SIDES}

    # 1. Every candidate view both arms can take, with the corners it sees.
    candidates = []
    for view in product(OUT, FWD, SPIN, DISTANCE):
        entry = {"view": view, "joints": {}, "corners": []}
        for side, other in (SIDES, SIDES[::-1]):
            mount = np.array(solution["wrist_cameras"][side]["T_parent_from_camera"])
            nominal = scene.link6(side, SEED[side]) @ mount
            joints = solve_joints(
                scene, side, mount, camera_target(side, nominal, aim, view), SEED[side]
            )
            if joints is None:
                break
            cloud = scene.cloud(side, joints)
            if scene.blocked(side, cloud, joints) is not None or tabletop._closer(
                parked[other], cloud
            ):
                break
            camera = samples["arms"][side]
            seen = [
                visible_corners(
                    points,
                    np.array(camera["intrinsics"]),
                    np.array(camera["distortion"]),
                    camera["resolution"],
                    scene.link6(side, joints) @ mount,
                    aim,
                    shift,
                    yaw,
                )
                for shift in product(SHIFTS_M, SHIFTS_M)
                for yaw in YAWS_DEG
            ]
            entry["joints"][side] = joints
            entry["corners"].append((seen[len(seen) // 2], min(seen)))
        else:
            gap = cKDTree(scene.cloud("left", entry["joints"]["left"])).query(
                scene.cloud("right", entry["joints"]["right"])
            )[0]
            if min(worst for _, worst in entry["corners"]) >= 16 and gap.min() >= PAIR_GAP_M:
                turn = Rotation.from_matrix(scene.link6("left", entry["joints"]["left"])[:3, :3])
                entry["turn"] = turn
                candidates.append(entry)
    print(f"{len(candidates)} of {len(OUT) * len(FWD) * len(SPIN) * len(DISTANCE)} views usable")

    # 2. Greedy D-optimal choice on the link-6 rotation (and, weakly, the distance).
    chosen = [min(candidates, key=lambda c: (abs(c["view"][2]), abs(c["view"][1]), c["view"][0]))]
    information = 1e-4 * np.eye(4)
    while len(chosen) < args.count:

        def gain(candidate):
            turn = (candidate["turn"] * chosen[0]["turn"].inv()).as_rotvec()
            row = np.r_[turn, (candidate["view"][3] - chosen[0]["view"][3]) * 2.0]
            return np.linalg.det(information + np.outer(row, row)), row

        best = max((c for c in candidates if c not in chosen), key=lambda c: gain(c)[0])
        information += np.outer(gain(best)[1], gain(best)[1])
        chosen.append(best)

    # 3. Order for short moves, both arms counted.
    def travel(a, b) -> float:
        return max(float(np.max(np.abs(a["joints"][s] - b["joints"][s]))) for s in SIDES)

    ordered, rest = [chosen[0]], chosen[1:]
    while rest:
        rest.sort(key=lambda c: travel(ordered[-1], c))
        ordered.append(rest.pop(0))
    paths = {s: [home[s], *[c["joints"][s] for c in ordered], home[s]] for s in SIDES}

    # 4. The whole trajectory, in turn and at once; report the margins.
    for groups in ([(s,) for s in SIDES], [SIDES]):
        tabletop.check_plan(scene, home, paths, groups)
    gap, floor, seconds = 1.0, np.inf, 0.0
    for index in range(1, len(paths["left"])):
        legs = {s: (paths[s][index - 1], paths[s][index]) for s in SIDES}
        step = max(float(np.max(np.abs(b - a))) for a, b in legs.values())
        seconds += max(0.5, step / 0.2)
        fractions = np.linspace(0, 1, int(np.ceil(step / tabletop.CHECK_STEP_RAD)) + 1)
        clouds = {
            s: [scene.cloud(s, a + f * (b - a)) for f in fractions] for s, (a, b) in legs.items()
        }
        floor = min(floor, *(c[scene._moving[s], 2].min() for s in SIDES for c in clouds[s]))
        for cloud in clouds["left"]:
            tree = cKDTree(cloud)
            for other in clouds["right"]:
                gap = min(gap, tree.query(other, distance_upper_bound=gap)[0].min())
    turns = Rotation.concatenate([c["turn"] * ordered[0]["turn"].inv() for c in ordered])
    spread = np.linalg.svd(turns.as_rotvec(), compute_uv=False) / np.sqrt(len(ordered))
    print(f"rotation spread about three axes: {np.degrees(spread).round(1)} deg")
    print(f"closest the two arms come when moving at once: {gap * 100:.1f} cm")
    print(f"lowest point above the table: {floor * 100:.1f} cm")
    print(f"moving time at 0.2 rad/s: {seconds:.0f} s per arm")
    for number, entry in enumerate(ordered, 1):
        corners = " ".join(f"{nominal}/{worst}" for nominal, worst in entry["corners"])
        print(f"  {number:2d} out {entry['view'][0]:2d} fwd {entry['view'][1]:3d} "
              f"spin {entry['view'][2]:3d} dist {entry['view'][3]:.2f}  corners (nominal/worst) {corners}")  # fmt: skip

    rows = {
        s: "".join(f"        {np.round(c['joints'][s], 4).tolist()},\n" for c in ordered)
        for s in SIDES
    }
    args.output.write_text(
        '"""Fixed joint trajectory of the AIRBOT tabletop calibration.\n\n'
        "Generated by scripts/airbot/design_tabletop_poses.py; do not edit by hand.\n"
        "Each pose points the wrist camera at AIM_POINT_M from another direction.\n"
        '"""\n\n'
        f"#: Where the board's centre belongs, world frame, metres.\n"
        f"AIM_POINT_M = ({args.aim[0]}, {args.aim[1]})\n"
        "#: Joint targets in radians, in the order they are visited.\n"
        f'POSES = {{\n    "left": [\n{rows["left"]}    ],\n    "right": [\n{rows["right"]}    ],\n}}\n',
        encoding="utf-8",
    )
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
