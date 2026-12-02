"""The bimanual AIRBOT Play station, off-robot.

AIRBOT reuses the YAM runtime, so what is pinned here is the contract that makes
that reuse sound: the generated models follow the YAM naming and qpos layout,
the profile agrees with them, the unchanged env and IK drive them, and the arm
server bridges to the vendor runtime correctly against a fake link.

What cannot be tested here is the vendor runtime itself -- that the ROS topics
exist and the arm does what the bridge asked. That only proves out on the bench.
"""

from __future__ import annotations

from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
import yaml

from cap_harness.yam_real.config import load_yam_station_config
from cap_harness.yam_real.kinematics import ARM_QSLICE, YamKinematics
from cap_harness.yam_real.server.airbot_robot import (
    MAX_TARGET_STEP_RAD,
    STATE_TIMEOUT_S,
    AirbotRobot,
    AirbotState,
)
from cap_harness.yam_real.server.launch import build_server
from cap_harness.yam_real.sim import FINGER_QSLICE
from cap_harness.yam_real.station import build_sim_station

STATION = "airbot-example"
SIDES = ("left", "right")


@pytest.fixture(scope="module")
def config():
    return load_yam_station_config(STATION)


@pytest.fixture(scope="module")
def model(config):
    return mujoco.MjModel.from_xml_path(str(config.model_xml))


def _joint_names(model, qslice):
    by_address = {
        int(model.jnt_qposadr[index]): mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, index)
        for index in range(model.njnt)
    }
    return [by_address[address] for address in range(qslice.start, qslice.stop)]


# -- profile and models ----------------------------------------------------


def test_profile_selects_the_airbot_bridge(config):
    assert config.motors is None
    assert config.arm_model_xml is None
    assert set(config.airbot.namespaces) == set(SIDES)
    assert config.airbot.gripper_open_m == pytest.approx(0.072)
    assert load_yam_station_config("yam-example").airbot is None
    # The fixed D405 drops low-confidence depth; a profile that says nothing keeps the device's.
    assert config.camera.depth_preset == "High Accuracy"
    assert load_yam_station_config("yam-example").camera.depth_preset is None


def test_arms_are_identified_by_serial_not_can_interface(config, tmp_path):
    # CAN interface names follow USB enumeration order and swap across
    # reboots, so an AIRBOT profile must not record them.
    assert all(config.arms[side].can_interface is None for side in SIDES)
    scratch = tmp_path / "stations"
    shutil.copytree(config.source_path.parent, scratch / STATION)
    path = scratch / STATION / "station.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    data["arms"]["left"]["can_interface"] = "can0"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ValueError, match=r"airbot\.namespaces"):
        load_yam_station_config(STATION, config_root=scratch)


def test_model_follows_the_yam_qpos_layout(model):
    """The runtime indexes qpos by fixed slices; the model has to match them."""
    for side in SIDES:
        assert _joint_names(model, ARM_QSLICE[side]) == [f"{side}_joint{i}" for i in range(1, 7)]
        assert _joint_names(model, FINGER_QSLICE[side]) == [
            f"{side}_left_finger",
            f"{side}_right_finger",
        ]
        for name in (f"{side}_grasp_site", f"{side}_tcp_site"):
            assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, name) >= 0
        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_link_6") >= 0


def test_profile_agrees_with_the_model(config, model):
    for side in SIDES:
        arm = config.arms[side]
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_arm")
        np.testing.assert_allclose(model.body_pos[body], arm.base_transform[:3, 3], atol=1e-8)
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, model.body_quat[body])
        np.testing.assert_allclose(rotation.reshape(3, 3), arm.base_transform[:3, :3], atol=1e-8)
        for index, name in enumerate(arm.joint_names):
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            np.testing.assert_allclose(
                model.jnt_range[joint],
                (config.joint_limits_lower[index], config.joint_limits_upper[index]),
            )


def test_finger_open_stops_match_the_viewer_convention(config):
    """The viewer opens the left finger to its upper bound, the right to its lower."""
    limits = {
        joint.get("name"): (
            float(joint.find("limit").get("lower")),
            float(joint.find("limit").get("upper")),
        )
        for joint in ET.parse(config.model_urdf).getroot().findall("joint")
        if joint.get("type") == "prismatic"
    }
    for side in SIDES:
        assert limits[f"{side}_left_finger_joint"] == pytest.approx((0.0, 0.0366))
        assert limits[f"{side}_right_finger_joint"] == pytest.approx((-0.0366, 0.0))


def test_urdfs_and_mujoco_model_share_kinematics(config, model):
    """Planner (URDF), viewer (URDF) and IK (MuJoCo) must describe one robot."""
    yourdfpy = pytest.importorskip("yourdfpy")
    viewer = yourdfpy.URDF.load(str(config.model_urdf), load_meshes=False)
    planner = yourdfpy.URDF.load(
        str(config.model_urdf.with_name("station_fixed_fingers.urdf")), load_meshes=False
    )
    data = mujoco.MjData(model)
    rng = np.random.default_rng(0)
    for _ in range(20):
        data.qpos[:] = rng.uniform(model.jnt_range[:, 0], model.jnt_range[:, 1])
        mujoco.mj_forward(model, data)
        arm_cfg = {
            name: float(data.qpos[ARM_QSLICE[side]][index])
            for side in SIDES
            for index, name in enumerate(f"{side}_joint{i}" for i in range(1, 7))
        }
        for urdf in (viewer, planner):
            urdf.update_cfg({name: arm_cfg.get(name, 0.0) for name in urdf.actuated_joint_names})
            for side in SIDES:
                site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_grasp_site")
                pose = urdf.get_transform(f"{side}_grasp", "base_link")
                np.testing.assert_allclose(pose[:3, 3], data.site_xpos[site], atol=1e-6)
                np.testing.assert_allclose(
                    pose[:3, :3], data.site_xmat[site].reshape(3, 3), atol=1e-6
                )


def test_curobo_description_is_consistent(config, model):
    curobo = config.model_xml.parent / "curobo"
    planning = yaml.safe_load((curobo / "airbot_dual.yml").read_text(encoding="utf-8"))
    kinematics = planning["robot_cfg"]["kinematics"]
    urdf = ET.parse(config.model_xml.parent / kinematics["urdf_path"]).getroot()
    links = {link.get("name") for link in urdf.findall("link")}
    moving = [j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed"]

    assert kinematics["cspace"]["joint_names"] == moving
    assert moving == [name for side in SIDES for name in config.arms[side].joint_names]
    assert set(kinematics["link_names"]) == {"left_grasp", "right_grasp"} <= links
    assert set(kinematics["collision_spheres"]) <= links
    np.testing.assert_allclose(
        kinematics["cspace"]["retract_config"],
        np.concatenate([config.arms[side].ready_joints for side in SIDES]),
    )

    # The service looks for the segmentation set beside a configured file.
    dense = yaml.safe_load(
        (curobo / "airbot_dual_segmentation_spheres.yml").read_text(encoding="utf-8")
    )
    assert dense["worst_surface_gap_m"] < 0.02
    for side in SIDES:
        for suffix in ("arm", "link_3", "link_6", "gripper_base", "left_link_finger"):
            assert f"{side}_{suffix}" in dense["collision_spheres"]
            assert f"{side}_{suffix}" in links


def test_planning_spheres_keep_the_arms_apart_at_reference_poses(config, model):
    spheres = yaml.safe_load(
        (config.model_xml.parent / "curobo/airbot_dual.yml").read_text(encoding="utf-8")
    )["robot_cfg"]["kinematics"]["collision_spheres"]
    data = mujoco.MjData(model)
    for pose in ("home_joints", "ready_joints"):
        for side in SIDES:
            data.qpos[ARM_QSLICE[side]] = getattr(config.arms[side], pose)
        mujoco.mj_forward(model, data)
        world = {}
        for side in SIDES:
            centres, radii = [], []
            for link, items in spheres.items():
                if not link.startswith(side):
                    continue
                body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link)
                local = np.array([item["center"] for item in items])
                centres.append(local @ data.xmat[body].reshape(3, 3).T + data.xpos[body])
                radii.append([item["radius"] for item in items])
            world[side] = np.vstack(centres), np.concatenate(radii)
        gap = np.linalg.norm(world["left"][0][:, None] - world["right"][0][None], axis=2)
        assert np.all(gap > world["left"][1][:, None] + world["right"][1][None] + 0.05)


def test_depth_inside_the_base_planning_spheres_is_carved_with_the_robot(config):
    # The base's planning spheres reach below the table. Depth returned inside
    # them must count as robot, or the arm starts every plan in collision.
    curobo = config.model_xml.parent / "curobo"
    planning = yaml.safe_load((curobo / "airbot_dual.yml").read_text("utf-8"))
    planning = planning["robot_cfg"]["kinematics"]["collision_spheres"]
    dense = yaml.safe_load((curobo / "airbot_dual_segmentation_spheres.yml").read_text("utf-8"))
    dense = dense["collision_spheres"]
    for side in SIDES:
        assert all(sphere in dense[f"{side}_arm"] for sphere in planning[f"{side}_arm"])
        # Moving links keep the tight set: nothing as fat as a planning sphere.
        fattest = min(sphere["radius"] for sphere in planning[f"{side}_link_2"])
        assert all(sphere["radius"] < fattest for sphere in dense[f"{side}_link_2"])


def test_curobo_service_resolves_a_configured_station(config, monkeypatch):
    pytest.importorskip("fastapi")
    from cap_harness.providers.curobo import service

    source = config.model_xml.parent / "curobo/airbot_dual.yml"
    monkeypatch.setenv("CAP_HARNESS_CUROBO_YAM_REAL_CONFIG", str(source))
    service._yam_real_robot_config.cache_clear()
    try:
        planning = yaml.safe_load(Path(service._yam_real_robot_config()).read_text("utf-8"))
        dense = yaml.safe_load(Path(service._yam_real_segmentation_config()).read_text("utf-8"))
    finally:
        service._yam_real_robot_config.cache_clear()
    kinematics = planning["robot_cfg"]["kinematics"]
    assert Path(kinematics["urdf_path"]) == config.model_xml.parent / "station_fixed_fingers.urdf"
    assert kinematics["tool_frames"] == ["left_grasp", "right_grasp"]
    assert "left_left_link_finger" in dense["robot_cfg"]["kinematics"]["collision_spheres"]


# -- the unchanged runtime on this model ------------------------------------


def test_ik_reaches_a_top_down_grasp_pose(config):
    kinematics = YamKinematics(config.model_xml)
    ready = {side: config.arms[side].ready_joints for side in SIDES}
    left_pos, left_quat, right_pos, right_quat = kinematics.forward_kinematics(
        ready["left"], ready["right"]
    )
    left_goal = left_pos + np.array([0.03, 0.02, -0.05])
    right_goal = right_pos + np.array([0.03, -0.02, -0.05])
    kinematics.seed(ready["left"], ready["right"])
    left, right = kinematics.inverse_kinematics(
        left_goal, left_quat, right_goal, right_quat, seeded=True, max_iters=200
    )
    solved = kinematics.forward_kinematics(left, right)
    np.testing.assert_allclose(solved[0], left_goal, atol=1e-3)
    np.testing.assert_allclose(solved[2], right_goal, atol=1e-3)
    assert np.all(left >= config.joint_limits_lower) and np.all(left <= config.joint_limits_upper)


def test_sim_station_tracks_ready_and_moves_one_gripper(config):
    env = build_sim_station(STATION)
    try:
        assert env.go_ready(duration_s=2.0)["success"]
        for side in SIDES:
            measured = env.get_observations(side)["joint_pos"]
            np.testing.assert_allclose(
                measured,
                config.arms[side].ready_joints,
                atol=config.controller.final_joint_tolerance_rad,
            )
        assert env.set_gripper("left", 1.0)["success"]
        assert env.get_observations("left")["gripper_pos"][0] > 0.9
        assert env.get_observations("right")["gripper_pos"][0] < 0.1
    finally:
        env.close()


# -- the arm server bridge ---------------------------------------------------


class FakeLink:
    """Records what the bridge forwards and reports the state it is given."""

    def __init__(self) -> None:
        self.position = np.zeros(6)
        self.gripper_m = 0.0
        self.received_at = 0.0
        self.joint_targets: list[np.ndarray] = []
        self.gripper_targets: list[float] = []
        self.modes: list[bool] = []
        self.connected = False

    def connect(self) -> None:
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def read_state(self) -> AirbotState:
        return AirbotState(
            position=self.position.copy(),
            velocity=np.zeros(6),
            effort=np.zeros(6),
            gripper_m=self.gripper_m,
            received_at=self.received_at,
        )

    def send_joint_target(self, positions) -> None:
        self.joint_targets.append(np.array(positions))

    def send_gripper_target(self, opening_m) -> None:
        self.gripper_targets.append(opening_m)

    def set_compliant(self, compliant) -> None:
        self.modes.append(compliant)


@pytest.fixture
def robot(config):
    return AirbotRobot(config, "left", FakeLink(), clock=lambda: 0.0)


def _target(gripper=0.0, joint1=0.0):
    return {"pos": np.array([joint1, 0.0, 0.0, 0.0, 0.0, 0.0, gripper])}


def test_observation_matches_the_follower_wire_shape(robot):
    robot.link.position = np.linspace(0.0, 0.05, 6)
    robot.link.gripper_m = 0.036
    observation = robot.get_observations()
    np.testing.assert_allclose(observation["joint_pos"], robot.link.position)
    assert observation["joint_vel"].shape == (7,)
    assert observation["joint_eff"].shape == (7,)
    assert observation["gripper_pos"] == pytest.approx([0.5])
    assert robot.get_joint_pos().shape == (7,)


def test_stale_state_is_refused_for_reads_and_commands(config):
    robot = AirbotRobot(config, "left", FakeLink(), clock=lambda: STATE_TIMEOUT_S + 0.1)
    with pytest.raises(RuntimeError, match="stale"):
        robot.get_observations()
    with pytest.raises(RuntimeError, match="stale"):
        robot.command_joint_state(_target())


def test_hold_step_forwards_joints_and_gripper_in_metres(robot):
    assert robot.hold_step() is False
    assert robot.command_joint_state(_target(gripper=0.5, joint1=0.1))["accepted"] is True
    assert robot.hold_step() is True
    assert robot.hold_step() is True
    assert len(robot.link.joint_targets) == 2
    np.testing.assert_allclose(robot.link.joint_targets[-1], [0.1, 0, 0, 0, 0, 0])
    assert robot.link.gripper_targets[-1] == pytest.approx(0.036)
    assert robot.link.modes == []


def test_rejects_limits_and_steps_before_buffering(robot, config):
    robot.command_joint_state(_target(joint1=0.1))
    with pytest.raises(ValueError, match="outside the configured limits"):
        robot.command_joint_state(_target(joint1=float(config.joint_limits_upper[0]) + 0.5))
    with pytest.raises(ValueError, match="must be interpolated"):
        robot.command_joint_state(_target(joint1=MAX_TARGET_STEP_RAD + 0.1))
    robot.hold_step()
    assert robot.link.joint_targets[-1][0] == pytest.approx(0.1)


def test_zero_arm_gains_request_hand_guiding(robot):
    """The calibration client's convention: arm kp all zero means compliant."""
    kd = np.ones(7)
    robot.command_joint_state({**_target(), "kp": np.r_[np.zeros(6), 10.0], "kd": kd})
    robot.hold_step()
    robot.hold_step()
    assert robot.link.modes == [True]
    assert robot.link.joint_targets == []
    assert robot.get_health()["compliant"] is True

    robot.command_joint_state({**_target(), "kp": np.full(7, 40.0), "kd": kd})
    robot.hold_step()
    assert robot.link.modes == [True, False]
    assert len(robot.link.joint_targets) == 1


def test_stop_latches_the_measured_pose_as_a_stiff_target(robot):
    robot.command_joint_state({**_target(), "kp": np.zeros(7)})
    robot.hold_step()
    robot.link.position = np.full(6, 0.2) * np.array([1, -1, 1, 1, 1, 1])
    robot.stop()
    robot.hold_step()
    assert robot.link.modes == [True, False]
    np.testing.assert_allclose(robot.link.joint_targets[-1], robot.link.position)


def test_start_and_close_own_the_link(robot):
    robot.start()
    assert robot.link.connected and robot.get_health()["running"]
    robot.close()
    assert not robot.link.connected


def test_yam_servers_builds_the_bridge_for_an_airbot_station():
    """Construction opens nothing, so this needs no ROS installation."""
    server = build_server(STATION, "right")
    assert isinstance(server.robot, AirbotRobot)
    assert server.robot.link.namespace == "/PZ51C02521000620"
    assert server.port == 11334


def test_generator_is_packaged_with_the_description():
    """The description is generated; the script that regenerates it must exist."""
    root = Path(__file__).resolve().parents[1]
    header = (
        root / "src/cap_harness/yam_real/description/airbot_station/curobo/airbot_dual.yml"
    ).read_text(encoding="utf-8")
    assert "scripts/build_airbot_station.py" in header
    assert (root / "scripts/build_airbot_station.py").is_file()
