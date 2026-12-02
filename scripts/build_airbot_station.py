#!/usr/bin/env python3
"""Generate the bimanual AIRBOT Play (G2 gripper) station description.

Reads the vendor single-arm URDF and meshes and writes, under
``src/cap_harness/yam_real/description/airbot_station``:

* ``station.xml`` -- bimanual MuJoCo model, used for FK/IK, the off-robot
  station and camera calibration;
* ``station.urdf`` -- articulated fingers, for the Viser page;
* ``station_fixed_fingers.urdf`` -- fingers fixed open, for cuRobo;
* ``curobo/airbot_dual.yml`` -- sparse planning spheres;
* ``curobo/airbot_dual_segmentation_spheres.yml`` -- dense spheres that carve
  the robot out of the depth cloud;
* ``assets/*.stl`` -- decimated meshes.

Names follow the YAM station (``left_joint1``, ``left_link_6``,
``left_grasp_site``, ``left_left_finger`` ...) and the qpos layout is the same
(six arm joints then two fingers, left arm first), so the YAM runtime drives
this model unchanged.

The mount geometry (``--arm-y``, ``--mount-z``) is nominal. Re-run after
measuring the bench, and keep ``station.yaml``'s ``base_transform`` in step.

    uv run --no-project --with mujoco==3.3.0 --with trimesh --with scipy \
      --with fast-simplification --with pyyaml --with numpy \
      scripts/build_airbot_station.py --urdf .../arm-with-g2.urdf \
      --package-root .../airbot_play_description
"""

from __future__ import annotations

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = REPO_ROOT / "src/cap_harness/yam_real/description/airbot_station"
SIDES = ("left", "right")

#: Vendor link -> (station link suffix, mesh file stem, target face count).
LINKS = {
    "base_link": ("arm", "arm_base", 6000),
    "link1": ("link_1", "link1", 5000),
    "link2": ("link_2", "link2", 6000),
    "link3": ("link_3", "link3", 5000),
    "link4": ("link_4", "link4", 3000),
    "link5": ("link_5", "link5", 3000),
    "link6": ("link_6", "link6", 800),
    "connector_base_link": ("connector", "connector", 1500),
    "g2_base_link": ("gripper_base", "g2_base", 5000),
    "left_link": ("left_link_finger", "g2_finger_left", 2000),
    "right_link": ("right_link_finger", "g2_finger_right", 2000),
}
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
#: Sim-only joint dynamics; hardware dynamics belong to the vendor runtime.
ARMATURE = [0.03, 0.03, 0.03, 0.002, 0.002, 0.002]
#: Links that carry planning spheres. Fingers are left out, as on the YAM
#: station: fixed-open finger spheres would refuse every approach to an object.
PLANNING_LINKS = ("arm", "link_1", "link_2", "link_3", "link_4", "link_5", "link_6", "gripper_base")
SEGMENTATION_RADIUS_M = 0.015


def origin_matrix(element: ET.Element | None) -> np.ndarray:
    pose = np.eye(4)
    if element is None:
        return pose
    pose[:3, 3] = [float(v) for v in element.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in element.get("rpy", "0 0 0").split()]
    pose[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    return pose


def fmt(values) -> str:
    return " ".join(f"{float(v):.9g}" for v in np.asarray(values).reshape(-1))


def quat_wxyz(pose: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(pose[:3, :3]).as_quat()[[3, 0, 1, 2]]


def rpy(pose: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(pose[:3, :3]).as_euler("xyz")


class VendorArm:
    """The vendor URDF reduced to what the station needs."""

    def __init__(self, urdf: Path, package_root: Path) -> None:
        root = ET.parse(urdf).getroot()
        self.links = {link.get("name"): link for link in root.findall("link")}
        self.joints = {joint.get("name"): joint for joint in root.findall("joint")}
        self.package_root = package_root
        self.package_name = package_root.name

    def joint_origin(self, name: str) -> np.ndarray:
        return origin_matrix(self.joints[name].find("origin"))

    def joint_axis(self, name: str) -> np.ndarray:
        return np.array([float(v) for v in self.joints[name].find("axis").get("xyz").split()])

    def joint_limits(self, name: str) -> tuple[float, float]:
        limit = self.joints[name].find("limit")
        return float(limit.get("lower")), float(limit.get("upper"))

    def mesh_path(self, link: str) -> Path:
        filename = self.links[link].find("visual/geometry/mesh").get("filename")
        return self.package_root / filename.removeprefix(f"package://{self.package_name}/")

    def inertial(self, link: str) -> tuple[float, np.ndarray, list[float]]:
        node = self.links[link].find("inertial")
        inertia = node.find("inertia")
        full = [float(inertia.get(key)) for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        return float(node.find("mass").get("value")), origin_matrix(node.find("origin")), full


def write_meshes(arm: VendorArm, assets: Path) -> dict[str, np.ndarray]:
    """Decimate every mesh into ``assets`` and return surface samples per link."""
    import fast_simplification
    import trimesh

    assets.mkdir(parents=True, exist_ok=True)
    samples = {}
    for vendor, (suffix, stem, faces) in LINKS.items():
        mesh = trimesh.load(arm.mesh_path(vendor), force="mesh")
        mesh.merge_vertices()
        if len(mesh.faces) > faces:
            points, triangles = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float32),
                np.asarray(mesh.faces, dtype=np.int32),
                target_count=faces,
            )
            mesh = trimesh.Trimesh(points, triangles, process=True)
        mesh.export(assets / f"{stem}.stl")
        surface, _ = trimesh.sample.sample_surface(mesh, 4000, seed=0)
        samples[suffix] = np.vstack([np.asarray(surface), np.asarray(mesh.vertices)])
    return samples


# -- spheres ---------------------------------------------------------------


def planning_spheres(points: np.ndarray) -> list[dict]:
    """Cover one link with a few fat spheres centred near its medial axis."""
    rng = np.random.default_rng(0)
    hull = ConvexHull(points)
    normals, offsets = hull.equations[:, :3], hull.equations[:, 3]
    lower, upper = points.min(axis=0), points.max(axis=0)
    candidates = rng.uniform(lower, upper, size=(30000, 3))
    depth = np.min(-(candidates @ normals.T + offsets), axis=1)
    candidates, depth = candidates[depth > 0], depth[depth > 0]
    radius = float(np.clip(depth.max() * 1.3, 0.02, 0.055))
    targets = points[hull.vertices]
    uncovered = np.ones(len(targets), dtype=bool)
    centres = []
    for threshold in (0.6, 0.3, 0.0):
        pool = candidates[depth >= threshold * depth.max()][:3000]
        covers = np.linalg.norm(pool[:, None] - targets[None], axis=2) <= radius
        while uncovered.any():
            gain = (covers & uncovered).sum(axis=1)
            best = int(gain.argmax())
            if gain[best] == 0:
                break
            centres.append(pool[best])
            uncovered &= ~covers[best]
    if uncovered.any():
        raise RuntimeError("planning spheres failed to cover a link")
    return [{"center": np.round(c, 4).tolist(), "radius": round(radius, 4)} for c in centres]


def segmentation_spheres(points: np.ndarray) -> tuple[list[dict], float]:
    """Farthest-point surface spheres; returns them and the worst surface gap."""
    chosen = [0]
    distance = np.linalg.norm(points - points[0], axis=1)
    while distance.max() > SEGMENTATION_RADIUS_M:
        chosen.append(int(distance.argmax()))
        distance = np.minimum(distance, np.linalg.norm(points - points[chosen[-1]], axis=1))
    spheres = [
        {"center": np.round(points[i], 6).tolist(), "radius": SEGMENTATION_RADIUS_M} for i in chosen
    ]
    return spheres, float(distance.max())


# -- MuJoCo ----------------------------------------------------------------


def mjcf(arm: VendorArm, args: argparse.Namespace) -> str:
    out = [
        '<mujoco model="airbot_dual_station">',
        '  <compiler angle="radian" meshdir="assets/" autolimits="true" balanceinertia="true" />',
        "  <default>",
        '    <default class="airbot">',
        '      <joint frictionloss="0.1" />',
        '      <default class="visual">',
        '        <geom type="mesh" contype="0" conaffinity="0" group="2" density="0"'
        ' rgba="0.25 0.25 0.25 1" />',
        "      </default>",
        '      <default class="finger">',
        '        <joint type="slide" armature="0.1" />',
        "      </default>",
        "    </default>",
        "  </default>",
        "  <asset>",
    ]
    out += [f'    <mesh name="{stem}" file="{stem}.stl" />' for _, stem, _ in LINKS.values()]
    table = args.table
    out += [
        "  </asset>",
        "  <worldbody>",
        '    <light pos="0 0 1.5" dir="0 0 -1" directional="true" />',
        '    <body name="play_table">',
        f'      <geom type="box" contype="0" conaffinity="0" group="2" density="0" rgba="1 1 1 1"'
        f' size="{fmt(np.array(table[3:]) / 2)}" pos="{fmt(table[:3])}" />',
        "    </body>",
    ]

    def body(side: str, vendor: str, pose: np.ndarray, joint: str, depth: int, tail: list[str]):
        suffix, stem, _ = LINKS[vendor]
        pad = "  " * depth
        mass, com, full = arm.inertial(vendor)
        extra = ' childclass="airbot"' if vendor == "base_link" else ""
        lines = [
            f'{pad}<body name="{side}_{suffix}" pos="{fmt(pose[:3, 3])}"'
            f' quat="{fmt(quat_wxyz(pose))}"{extra}>',
            f'{pad}  <inertial pos="{fmt(com[:3, 3])}" mass="{mass:.9g}"'
            f' fullinertia="{fmt(full)}" />',
        ]
        if joint:
            lines.append(f"{pad}  {joint}")
        lines.append(f'{pad}  <geom class="visual" mesh="{stem}" />')
        return lines, [f"{pad}</body>", *tail]

    for side in SIDES:
        sign = 1.0 if side == "left" else -1.0
        mount = np.eye(4)
        mount[:3, 3] = [args.arm_x, sign * args.arm_y, args.mount_z]
        opened, closing = body(side, "base_link", mount, "", 2, [])
        for index, name in enumerate(ARM_JOINTS):
            lower, upper = arm.joint_limits(name)
            joint = (
                f'<joint name="{side}_{name}" axis="{fmt(arm.joint_axis(name))}"'
                f' range="{lower:.9g} {upper:.9g}" armature="{ARMATURE[index]}" />'
            )
            lines, closing = body(
                side, f"link{index + 1}", arm.joint_origin(name), joint, 3 + index, closing
            )
            opened += lines
        pad = "  " * 9
        opened += [
            f'{pad}<site name="{side}_tcp_site" pos="0 0 0" rgba="1 0 0 1" />',
            f'{pad}<site name="{side}_grasp_site" pos="0 0 {args.grasp_z:.9g}" rgba="0 1 0 1" />',
        ]
        connector = arm.joint_origin("end_joint") @ arm.joint_origin("end_to_connector")
        lines, tail = body(side, "connector_base_link", connector, "", 9, [])
        opened += lines + tail
        gripper = connector @ arm.joint_origin("connector_to_eef")
        lines, gripper_tail = body(side, "g2_base_link", gripper, "", 9, [])
        opened += lines
        for finger, direction in (("left", 1.0), ("right", -1.0)):
            # The right finger's axis is flipped so that its open stop is its
            # lower bound, which is what the YAM runtime and viewer assume.
            vendor = f"{finger}_joint"
            lower, upper = arm.joint_limits(vendor)
            bounds = (lower, upper) if direction > 0 else (-upper, -lower)
            joint = (
                f'<joint name="{side}_{finger}_finger" class="finger"'
                f' axis="{fmt(direction * arm.joint_axis(vendor))}"'
                f' range="{bounds[0]:.9g} {bounds[1]:.9g}" />'
            )
            lines, tail = body(side, f"{finger}_link", arm.joint_origin(vendor), joint, 10, [])
            opened += lines + tail
        out += opened + gripper_tail + closing
    out += ["  </worldbody>", "  <equality>"]
    out += [
        f'    <joint joint1="{side}_left_finger" joint2="{side}_right_finger"'
        ' polycoef="0 -1 0 0 0" />'
        for side in SIDES
    ]
    out += ["  </equality>", "</mujoco>", ""]
    return "\n".join(out)


# -- URDF ------------------------------------------------------------------


def urdf(arm: VendorArm, args: argparse.Namespace, *, fixed_fingers: bool) -> str:
    out = ['<?xml version="1.0" encoding="utf-8"?>', '<robot name="airbot_dual_station">']
    out.append('  <link name="base_link" />')

    def link(name: str, vendor: str | None) -> None:
        if vendor is None:
            out.append(f'  <link name="{name}" />')
            return
        stem = LINKS[vendor][1]
        mass, com, full = arm.inertial(vendor)
        ixx, iyy, izz, ixy, ixz, iyz = full
        geometry = f'<geometry><mesh filename="assets/{stem}.stl" /></geometry>'
        out.extend(
            [
                f'  <link name="{name}">',
                f'    <inertial><origin xyz="{fmt(com[:3, 3])}" rpy="0 0 0" />'
                f'<mass value="{mass:.9g}" />'
                f'<inertia ixx="{ixx:.9g}" ixy="{ixy:.9g}" ixz="{ixz:.9g}"'
                f' iyy="{iyy:.9g}" iyz="{iyz:.9g}" izz="{izz:.9g}" /></inertial>',
                f"    <visual>{geometry}</visual>",
                f"    <collision>{geometry}</collision>",
                "  </link>",
            ]
        )

    def joint(name, kind, parent, child, pose, axis=None, limits=None) -> None:
        out.append(f'  <joint name="{name}" type="{kind}">')
        out.append(f'    <parent link="{parent}" /><child link="{child}" />')
        out.append(f'    <origin xyz="{fmt(pose[:3, 3])}" rpy="{fmt(rpy(pose))}" />')
        if axis is not None:
            out.append(f'    <axis xyz="{fmt(axis)}" />')
            out.append(
                f'    <limit lower="{limits[0]:.9g}" upper="{limits[1]:.9g}"'
                ' effort="1000.0" velocity="1000.0" />'
            )
        out.append("  </joint>")

    for side in SIDES:
        sign = 1.0 if side == "left" else -1.0
        mount = np.eye(4)
        mount[:3, 3] = [args.arm_x, sign * args.arm_y, args.mount_z]
        link(f"{side}_arm", "base_link")
        joint(f"{side}_arm_joint", "fixed", "base_link", f"{side}_arm", mount)
        parent = f"{side}_arm"
        for index, name in enumerate(ARM_JOINTS, 1):
            child = f"{side}_link_{index}"
            link(child, f"link{index}")
            joint(
                f"{side}_{name}",
                "revolute",
                parent,
                child,
                arm.joint_origin(name),
                arm.joint_axis(name),
                arm.joint_limits(name),
            )
            parent = child
        grasp = np.eye(4)
        grasp[2, 3] = args.grasp_z
        link(f"{side}_tcp", None)
        joint(f"{side}_tcp_joint", "fixed", parent, f"{side}_tcp", np.eye(4))
        link(f"{side}_grasp", None)
        joint(f"{side}_grasp_joint", "fixed", f"{side}_tcp", f"{side}_grasp", grasp)
        connector = arm.joint_origin("end_joint") @ arm.joint_origin("end_to_connector")
        link(f"{side}_connector", "connector_base_link")
        joint(f"{side}_connector_joint", "fixed", parent, f"{side}_connector", connector)
        link(f"{side}_gripper_base", "g2_base_link")
        joint(
            f"{side}_gripper_base_joint",
            "fixed",
            f"{side}_connector",
            f"{side}_gripper_base",
            arm.joint_origin("connector_to_eef"),
        )
        for finger, direction in (("left", 1.0), ("right", -1.0)):
            vendor = f"{finger}_joint"
            child = f"{side}_{finger}_link_finger"
            lower, upper = arm.joint_limits(vendor)
            pose = arm.joint_origin(vendor)
            link(child, f"{finger}_link")
            if fixed_fingers:
                opened = np.eye(4)
                opened[:3, 3] = arm.joint_axis(vendor) * upper
                joint(
                    f"{side}_{finger}_finger_joint",
                    "fixed",
                    f"{side}_gripper_base",
                    child,
                    pose @ opened,
                )
            else:
                joint(
                    f"{side}_{finger}_finger_joint",
                    "prismatic",
                    f"{side}_gripper_base",
                    child,
                    pose,
                    direction * arm.joint_axis(vendor),
                    (lower, upper) if direction > 0 else (-upper, -lower),
                )
    out += ["</robot>", ""]
    return "\n".join(out)


# -- cuRobo ----------------------------------------------------------------


def sphere_overlaps(xml_path: Path, spheres: dict, qpos: np.ndarray, buffer: float) -> set:
    """Link pairs whose planning spheres intersect at ``qpos``."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    data.qpos[:] = qpos
    mujoco.mj_forward(model, data)
    world = {}
    for name, items in spheres.items():
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        centres = np.array([item["center"] for item in items])
        radii = np.array([item["radius"] for item in items]) + buffer
        world[name] = (centres @ data.xmat[body].reshape(3, 3).T + data.xpos[body], radii)
    names = sorted(world)
    pairs = set()
    for i, first in enumerate(names):
        for second in names[i + 1 :]:
            gap = np.linalg.norm(world[first][0][:, None] - world[second][0][None], axis=2)
            if np.any(gap < world[first][1][:, None] + world[second][1][None]):
                pairs.add((first, second))
    return pairs


def curobo_config(xml_path: Path, spheres: dict, ready: dict[str, list[float]]) -> dict:
    buffer = 0.005
    qpos_ready = np.zeros(16)
    qpos_ready[0:6], qpos_ready[8:14] = ready["left"], ready["right"]
    ignore: dict[str, list[str]] = {}
    for side in SIDES:
        chain = [f"{side}_{suffix}" for suffix in PLANNING_LINKS]
        for first, second in zip(chain, chain[1:], strict=False):
            ignore.setdefault(first, []).append(second)
    # Auto-generated spheres are fat, so links two apart can touch at valid
    # poses. Those pairs are ignored; an arm-to-arm overlap is never ignored.
    for qpos in (np.zeros(16), qpos_ready):
        for first, second in sorted(sphere_overlaps(xml_path, spheres, qpos, buffer)):
            if first.split("_")[0] != second.split("_")[0]:
                raise RuntimeError(f"arms overlap at a reference pose: {first} / {second}")
            if second not in ignore.get(first, []):
                ignore.setdefault(first, []).append(second)
    links = sorted(spheres)
    return {
        "robot_cfg": {
            "kinematics": {
                "use_usd_kinematics": False,
                "urdf_path": "station_fixed_fingers.urdf",
                "base_link": "base_link",
                "ee_link": "left_grasp",
                "link_names": ["left_grasp", "right_grasp"],
                "lock_joints": None,
                "extra_links": None,
                "collision_link_names": links,
                "collision_spheres": spheres,
                "collision_sphere_buffer": buffer,
                "extra_collision_spheres": {},
                "self_collision_ignore": ignore,
                "self_collision_buffer": dict.fromkeys(links, 0.0),
                "use_global_cumul": True,
                "mesh_link_names": links,
                "cspace": {
                    "joint_names": [f"{side}_{name}" for side in SIDES for name in ARM_JOINTS],
                    "retract_config": [*ready["left"], *ready["right"]],
                    "null_space_weight": [1.0] * 12,
                    "cspace_distance_weight": [1.0] * 12,
                    "max_jerk": 500.0,
                    "max_acceleration": 15.0,
                },
            }
        }
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--urdf", type=Path, required=True, help="vendor arm-with-g2.urdf")
    parser.add_argument("--package-root", type=Path, required=True, help="airbot_play_description")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--arm-x", type=float, default=0.0)
    parser.add_argument("--arm-y", type=float, default=0.40, help="half the arm spacing, metres")
    parser.add_argument("--mount-z", type=float, default=0.01, help="arm base above the table")
    parser.add_argument(
        "--grasp-z",
        type=float,
        default=0.2265,
        help="grasp point along link 6's z axis (fingertips are at 0.2515)",
    )
    parser.add_argument(
        "--table",
        type=float,
        nargs=6,
        default=[0.45, 0.0, -0.005, 0.7, 1.2, 0.01],
        metavar=("X", "Y", "Z", "SX", "SY", "SZ"),
        help="visual table box: centre and full size",
    )
    parser.add_argument(
        "--ready",
        type=float,
        nargs=12,
        default=None,
        help="left then right ready joints, used as cuRobo's retract pose",
    )
    args = parser.parse_args()

    arm = VendorArm(args.urdf, args.package_root)
    out = args.out
    (out / "curobo").mkdir(parents=True, exist_ok=True)
    samples = write_meshes(arm, out / "assets")
    (out / "station.xml").write_text(mjcf(arm, args), encoding="utf-8")
    (out / "station.urdf").write_text(urdf(arm, args, fixed_fingers=False), encoding="utf-8")
    (out / "station_fixed_fingers.urdf").write_text(
        urdf(arm, args, fixed_fingers=True), encoding="utf-8"
    )

    ready = {"left": [0.0] * 6, "right": [0.0] * 6}
    if args.ready is not None:
        ready = {"left": args.ready[:6], "right": args.ready[6:]}
    planning = {
        f"{side}_{suffix}": planning_spheres(samples[suffix])
        for side in SIDES
        for suffix in PLANNING_LINKS
    }
    header = "# Generated by scripts/build_airbot_station.py; do not edit by hand.\n"
    (out / "curobo/airbot_dual.yml").write_text(
        header
        + yaml.safe_dump(curobo_config(out / "station.xml", planning, ready), sort_keys=False),
        encoding="utf-8",
    )

    dense, worst = {}, 0.0
    for suffix in samples:
        spheres, gap = segmentation_spheres(samples[suffix])
        worst = max(worst, gap)
        for side in SIDES:
            dense[f"{side}_{suffix}"] = spheres
    # The base never moves, and its fat planning spheres reach below the table.
    # Whatever depth returns inside them is the base or the table under it, so
    # those points are carved with the robot instead of read as a collision the
    # arm starts in. Moving links keep the tight set.
    for side in SIDES:
        dense[f"{side}_arm"] = dense[f"{side}_arm"] + planning[f"{side}_arm"]
    document = {
        "schema_version": 1,
        "purpose": "Segmentation-only sphere geometry: removes the live robot from camera "
        "point clouds. NOT the self-collision model, which stays sparse in airbot_dual.yml.",
        "generated_by": "scripts/build_airbot_station.py",
        "generated_from": "station_fixed_fingers.urdf",
        "surface_radius_m": SEGMENTATION_RADIUS_M,
        "worst_surface_gap_m": round(worst, 6),
        "collision_spheres": dense,
    }
    (out / "curobo/airbot_dual_segmentation_spheres.yml").write_text(
        yaml.safe_dump(document, sort_keys=False), encoding="utf-8"
    )
    print(f"wrote {out}")
    print(f"planning spheres: {sum(len(v) for v in planning.values())}")
    print(f"segmentation spheres: {sum(len(v) for v in dense.values())}")


if __name__ == "__main__":
    main()
