"""Offline calibration checks; no camera, network connection, or motor access."""

from __future__ import annotations

from concurrent.futures import Future
import json
from types import SimpleNamespace

import cv2
import mujoco
import numpy as np
from PIL import Image
import pytest
from scipy.spatial.transform import Rotation

from .__main__ import main
from .arm_client import KD, KP, ArmClient
from .calibrator import MODEL, calibrate, checked_poses
from .core import Board, Detector, solve_hand_eye


def pose(position, rotvec):
    value = np.eye(4)
    value[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    value[:3, 3] = position
    return value


def dataset(mode):
    rng = np.random.default_rng(42)
    expected = pose([0.2, -0.1, 0.4], [0.2, -0.3, 0.1])
    mount = pose([0.1, 0.2, 0.6], [-0.2, 0.1, 0.3])
    samples = []
    for _ in range(20):
        ee = pose(rng.normal(0, 0.1, 3), rng.normal(0, 0.5, 3))
        board = np.linalg.inv(expected) @ (ee if mode == "fixed" else np.linalg.inv(ee)) @ mount
        samples.append({"T_base_from_ee": ee.tolist(), "T_camera_from_board": board.tolist()})
    return {
        "mode": mode,
        "samples": samples,
        "model_xml": str(MODEL),
        "parent_frame": "world" if mode == "fixed" else "left_link_6",
        "camera_body": "top_camera_d405" if mode == "fixed" else "left_camera_d405",
        "camera_name": "top" if mode == "fixed" else "wrist_left",
        "intrinsics": [[600, 0, 320], [0, 610, 240], [0, 0, 1]],
        "resolution": [640, 480],
    }, expected


@pytest.mark.parametrize("mode", ["fixed", "wrist"])
def test_solve_cli_exports_correct_camera_frame_and_loadable_model(tmp_path, mode):
    record, expected = dataset(mode)
    source = MODEL.read_bytes()
    samples = tmp_path / "samples.json"
    samples.write_text(json.dumps(record))
    output = tmp_path / "result"
    assert main(["solve", str(samples), "--output-dir", str(output)]) == 0
    solved = json.loads((output / "calibration.json").read_text())
    np.testing.assert_allclose(solved["solution"]["T_parent_from_camera"], expected, atol=1e-8)
    model = mujoco.MjModel.from_xml_path(str(output / "station_calibrated.xml"))
    state = mujoco.MjData(model)
    mujoco.mj_forward(model, state)
    camera = model.camera(record["camera_name"]).id
    parent = model.body(record["parent_frame"]).id
    expected_world = np.eye(4)
    expected_world[:3, :3] = state.xmat[parent].reshape(3, 3)
    expected_world[:3, 3] = state.xpos[parent]
    expected_world = expected_world @ expected
    np.testing.assert_allclose(state.cam_xpos[camera], expected_world[:3, 3], atol=1e-8)
    np.testing.assert_allclose(
        state.cam_xmat[camera].reshape(3, 3),
        expected_world[:3, :3] @ np.diag([1, -1, -1]),
        atol=1e-8,
    )
    assert model.ncam == mujoco.MjModel.from_xml_path(str(MODEL)).ncam
    assert MODEL.read_bytes() == source
    with pytest.raises(ValueError, match="already exists"):
        main(["solve", str(samples), "--output-dir", str(output)])


@pytest.mark.parametrize("failure", ["few", "degenerate", "nonfinite", "inconsistent"])
def test_bad_samples_are_rejected(failure):
    record, _ = dataset("fixed")
    samples = record["samples"]
    if failure == "few":
        samples = samples[:11]
    elif failure == "degenerate":
        samples = [samples[0]] * 20
    elif failure == "nonfinite":
        samples[0]["T_base_from_ee"][0][3] = float("nan")
    else:
        for index, sample in enumerate(samples):
            sample["T_camera_from_board"][0][3] += index % 3
    with pytest.raises(ValueError):
        solve_hand_eye(samples, mode="fixed")


def test_printed_board_has_correct_scale_and_can_be_detected(tmp_path):
    path = tmp_path / "board.png"
    board = Board()
    board.write_png(path, dpi=100)
    with Image.open(path) as image:
        pixels = round(0.04 / 0.0254 * 100)
        assert image.size == (pixels * 7, pixels * 7)
        assert pixels / image.info["dpi"][0] * 0.0254 == pytest.approx(0.04, abs=1e-5)
        rgb = np.array(image.convert("RGB"))
    center = (rgb.shape[0] - 1) / 2
    intrinsics = np.array([[1000, 0, center], [0, 1000, center], [0, 0, 1]], dtype=float)
    result = Detector(board).detect(rgb, intrinsics, np.zeros(5))
    assert result is not None
    assert result["corners"] == 16
    assert result["reprojection_rms_px"] < 0.1
    assert result["T_camera_from_board"][2][3] == pytest.approx(1000 * 0.04 / pixels, abs=1e-3)


class FakeRPC:
    def __init__(self):
        self.commands = []
        self.gripper = 0.37
        self.accepted = True

    @staticmethod
    def reply(value):
        future = Future()
        future.set_result(value)
        return future

    def get_observations(self):
        return self.reply({"joint_pos": np.zeros(6), "gripper_pos": [self.gripper]})

    def command_joint_state(self, command):
        self.commands.append(command)
        return self.reply({"accepted": self.accepted})


def test_follower_contract_preserves_gripper_and_restores_stiffness():
    rpc = FakeRPC()
    arm = ArmClient("unused", 0, client=rpc)
    arm.command(arm.get_joint_pos(), gravity=True)
    np.testing.assert_array_equal(rpc.commands[-1]["kp"], np.r_[np.zeros(6), KP[-1]])
    rpc.gripper = 0.5
    arm.hold()
    for command in rpc.commands:
        np.testing.assert_array_equal(command["pos"], np.r_[np.zeros(6), 0.37])
        np.testing.assert_array_equal(command["kd"], KD)
    np.testing.assert_array_equal(rpc.commands[-1]["kp"], KP)
    rpc.accepted = False
    with pytest.raises(RuntimeError, match="refused"):
        arm.hold()


def test_invalid_sweep_and_unconfirmed_motion_are_rejected():
    limits = np.tile([-0.1, 0.1], (6, 1))
    with pytest.raises(ValueError, match="joint limits"):
        checked_poses(np.zeros(6), limits)
    with pytest.raises(ValueError, match="confirm-motion"):
        calibrate(SimpleNamespace(confirm_motion=False))


def test_camera_failure_closes_resources_and_requests_hold(tmp_path, monkeypatch):
    from . import calibrator, camera

    events = []

    class Camera:
        serial = "test"

        def __init__(self, *_args, **_kwargs):
            pass

        def open(self):
            events.append("open")

        def get_intrinsics(self):
            return np.eye(3), np.zeros(5), (640, 480)

        def grab(self):
            return False

        def close(self):
            events.append("camera_close")

    class Arm:
        def __init__(self, *_args):
            pass

        def get_joint_pos(self):
            return np.zeros(6)

        def command(self, _joints, *, gravity):
            assert gravity
            events.append("gravity")

        def hold(self):
            events.append("hold")

        def close(self):
            events.append("arm_close")

    monkeypatch.setattr(camera, "RealSenseCamera", Camera)
    monkeypatch.setattr(calibrator, "ArmClient", Arm)
    monkeypatch.setattr(cv2, "namedWindow", lambda *_args: None)
    monkeypatch.setattr(cv2, "destroyAllWindows", lambda: events.append("window_close"))
    with pytest.raises(RuntimeError, match="camera stopped"):
        main(
            [
                "calibrate",
                "--serial",
                "test",
                "--camera-name",
                "top",
                "--mode",
                "fixed",
                "--arm",
                "left",
                "--output-dir",
                str(tmp_path / "capture"),
                "--confirm-motion",
            ]
        )
    assert events == ["open", "gravity", "hold", "arm_close", "camera_close", "window_close"]


# -- tabletop: a board resting on the table, seen by all three cameras ------


class _TabletopRig:
    """Ground truth for the tabletop tests: fake arms, cameras and clock around a board."""

    def __init__(self, tmp_path, monkeypatch, *, centre=(0.41, 0.02), together=False):
        from cap_harness.yam_real.config import load_yam_station_config

        from . import tabletop

        self.config = config = load_yam_station_config("airbot-example")
        self.scene = scene = tabletop.Scene(config.model_xml)
        board = Board(9, 7, 0.045, 0.033, "DICT_5X5_1000")
        self.scale = 60 / board.square_length_m  # pattern pixels per metre
        size = (60 * board.squares_x, 60 * board.squares_y)
        pattern = np.pad(board.create().generateImage(size), 200, constant_values=255)
        self.pattern = cv2.GaussianBlur(pattern, (0, 0), 0.8)  # warping does not anti-alias
        self.half = np.array([size[0] / 2 + 200, size[1] / 2 + 200])
        # Face up on the table, 8 mm thick, turned from square: its z axis points down.
        self.board = pose([*centre, 0.008], [0, 0, np.radians(-82)]) @ pose(
            [0, 0, 0], [np.pi, 0, 0]
        )
        # The real right base is not where the model has it.
        self.right_shift = pose([0.012, -0.02, 0.004], [0, 0, np.radians(1.0)])
        self.wrist = {
            "left": pose([-0.009, -0.075, 0.121], [-0.229, -0.013, -0.019]),
            "right": pose([-0.011, -0.076, 0.125], [-0.222, -0.012, 0.006]),
        }
        self.fixed = pose([0.45, 0.0, 0.9], [0, 0, 0]) @ np.array(
            [[0, -1, 0, 0], [-1, 0, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1.0]]
        ) @ pose([0, 0, 0], [0.05, -0.03, 0.02])  # fmt: skip
        # The power-on pose: joint 3 just past its lower limit.
        self.joints = {side: np.array([0, 0, -0.09, 0, 0, 0.0]) for side in ("left", "right")}
        self.commands, self.events, self.clock, self.fail_after = [], [], 0.0, None
        monkeypatch.setattr(tabletop, "time", self)
        rig = self

        class Arm:
            def __init__(self, _host, port):
                self.side = "left" if port == config.arms["left"].port else "right"

            def get_joint_pos(self):
                return rig.joints[self.side].copy()

            def command(self, joints):
                if rig.fail_after is not None and len(rig.commands) >= rig.fail_after:
                    raise RuntimeError("arm server refused calibration command")
                rig.commands.append((self.side, np.array(joints)))
                rig.joints[self.side] = np.array(joints)

            def hold(self):
                rig.events.append(f"{self.side} hold")

            def close(self):
                pass

        class Camera:
            def __init__(self, serial, resolution):
                self.key = {
                    config.camera.serial: "fixed",
                    config.aux_cameras["wrist_left"].serial: "left",
                    config.aux_cameras["wrist_right"].serial: "right",
                }[serial]
                self.resolution = tuple(resolution)
                focal = 0.6 * self.resolution[0]
                self.intrinsics = np.array(
                    [[focal, 0, resolution[0] / 2], [0, focal, resolution[1] / 2], [0, 0, 1]]
                )

            def open(self):
                pass

            def close(self):
                rig.events.append(f"{self.key} camera closed")

            def grab(self):
                return True

            def get_image(self):
                camera = rig.fixed
                if self.key != "fixed":
                    link6 = scene.link6(self.key, rig.joints[self.key])
                    if self.key == "right":
                        link6 = rig.right_shift @ link6
                    camera = link6 @ rig.wrist[self.key]
                view = np.linalg.inv(camera) @ rig.board
                metric = np.array([[1 / rig.scale, 0, -rig.half[0] / rig.scale],
                                   [0, 1 / rig.scale, -rig.half[1] / rig.scale], [0, 0, 1]])  # fmt: skip
                homography = self.intrinsics @ view[:3, [0, 1, 3]] @ metric
                gray = cv2.warpPerspective(
                    rig.pattern, homography, self.resolution, borderValue=128
                )
                return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

            def get_intrinsics(self):
                return self.intrinsics, np.zeros(5), self.resolution

        self.args = SimpleNamespace(
            confirm_motion=True, speed=0.2, step=False, together=together, settle_s=0.0,
            window_s=0.0, station="airbot-example", config_root=None, squares_x=9, squares_y=7,
            square_length=0.045, marker_length=0.033, dictionary="DICT_5X5_1000",
            output_dir=tmp_path / "tabletop",
        )  # fmt: skip
        self.run = lambda: tabletop.calibrate_tabletop(self.args, open_arm=Arm, open_camera=Camera)

    # The clock the capture runs on: sleeping is what advances it.
    def monotonic(self):
        return self.clock

    def sleep(self, seconds):
        self.clock += seconds


def _close(actual, expected, *, mm, deg):
    delta = np.linalg.inv(expected) @ np.asarray(actual)
    assert np.linalg.norm(delta[:3, 3]) * 1000 < mm
    assert np.degrees(Rotation.from_matrix(delta[:3, :3]).magnitude()) < deg


@pytest.mark.parametrize("together", [False, True])
def test_tabletop_recovers_wrists_right_base_and_fixed_camera(tmp_path, monkeypatch, together):
    from .airbot_tabletop_poses import POSES
    from .tabletop import table_frame_bases

    rig = _TabletopRig(tmp_path, monkeypatch, together=together)
    solution = rig.run()

    count = len(POSES["left"])
    for side in ("left", "right"):
        wrist = solution["wrist_cameras"][side]
        assert wrist["sample_count"] == count  # the whole board is in every view
        _close(wrist["T_parent_from_camera"], rig.wrist[side], mm=2.0, deg=0.3)
        np.testing.assert_allclose(rig.joints[side], 0.0, atol=1e-9)  # both end at Home
        # The power-on pose is past a limit; no command may be.
        lower = rig.scene.limits[side][:, 0]
        assert all(np.all(joints >= lower) for arm, joints in rig.commands if arm == side)
    model_right = rig.scene.base("right")
    _close(solution["T_world_from_right_base"], rig.right_shift @ model_right, mm=3.0, deg=0.3)
    _close(solution["T_world_from_fixed_camera"], rig.fixed, mm=3.0, deg=0.3)
    _close(solution["T_world_from_board"], rig.board, mm=2.0, deg=0.3)
    assert solution["board_height_m"] == pytest.approx(0.008, abs=0.002)
    assert solution["board_tilt_deg"] < 0.3
    order = [arm for arm, _ in rig.commands]
    first_right = order.index("right")
    # In turn, the left arm is done before the right starts; at once, they alternate.
    assert ("left" in order[first_right:]) is together
    assert rig.events[:2] == ["left hold", "right hold"]
    record = json.loads((rig.args.output_dir / "calibration.json").read_text())
    assert (record["mode"], record["camera_name"]) == ("fixed", "top")
    _close(record["solution"]["T_parent_from_camera"], rig.fixed, mm=3.0, deg=0.3)
    # Bases for the model: the left arm stays, the right goes where the board put it.
    saved = json.loads((rig.args.output_dir / "samples.json").read_text())
    assert [s["pose"] for s in saved["arms"]["right"]["samples"]] == list(range(1, count + 1))
    bases = table_frame_bases(saved, 0.008)
    _close(bases["right"], rig.right_shift @ model_right, mm=3.0, deg=0.3)
    _close(bases["left"], rig.scene.base("left"), mm=2.0, deg=1e-6)
    # The saved observations re-solve offline to the same answer.
    again = tmp_path / "again"
    assert main(["solve", str(rig.args.output_dir / "samples.json"), "--output-dir", str(again)]) == 0  # fmt: skip
    resolved = json.loads((again / "tabletop.json").read_text())["solution"]
    np.testing.assert_allclose(
        resolved["T_world_from_fixed_camera"], solution["T_world_from_fixed_camera"]
    )


def test_tabletop_refuses_before_moving(tmp_path, monkeypatch):
    from .tabletop import calibrate_tabletop, capture_fixed

    with pytest.raises(ValueError, match="confirm-motion"):
        calibrate_tabletop(SimpleNamespace(confirm_motion=False))
    blank = SimpleNamespace(
        grab=lambda: True, get_image=lambda: np.full((48, 64, 3), 128, np.uint8)
    )
    with pytest.raises(RuntimeError, match="does not see the board"):
        capture_fixed(blank, lambda _image: None, tmp_path)
    # An arm away from Home: the trajectory was checked from Home, so nothing moves.
    rig = _TabletopRig(tmp_path, monkeypatch)
    rig.joints["right"] = np.array([0.5, -0.4, 0.4, 0, 0, 0.0])
    with pytest.raises(RuntimeError, match="right arm is not near Home"):
        rig.run()
    assert not rig.commands and "right hold" not in rig.events


def test_tabletop_goes_home_when_the_board_is_not_under_the_trajectory(tmp_path, monkeypatch):
    # The fixed camera sees the board, but it lies beside where the wrist cameras look.
    rig = _TabletopRig(tmp_path, monkeypatch, centre=(0.45, 0.52))
    with pytest.raises(RuntimeError, match="left wrist camera does not see the board"):
        rig.run()
    np.testing.assert_allclose(rig.joints["left"], 0.0, atol=1e-9)
    assert {arm for arm, _ in rig.commands} == {"left"}


def test_tabletop_keeps_what_it_captured_when_a_move_fails(tmp_path, monkeypatch):
    rig = _TabletopRig(tmp_path, monkeypatch)
    rig.fail_after = 900  # some poses into the left arm's turn
    with pytest.raises(RuntimeError, match="refused"):
        rig.run()
    saved = json.loads((rig.args.output_dir / "samples.json").read_text())["arms"]
    assert 0 < len(saved["left"]["samples"]) < 21 and saved["right"]["samples"] == []
    assert rig.events[0] == "left hold" and "right hold" not in rig.events
    assert not (rig.args.output_dir / "calibration.json").exists()


def test_arm_bases_are_written_to_the_mujoco_model_and_urdfs(tmp_path):
    import shutil
    import xml.etree.ElementTree as ET

    from cap_harness.yam_real.config import load_yam_station_config

    from .tabletop import Scene, refresh_kinematics, write_arm_bases

    source = load_yam_station_config("airbot-example").model_xml.parent
    description = tmp_path / "airbot_station"
    shutil.copytree(source, description)
    bases = {
        "left": pose([0.0, 0.4, -0.008], [0, 0, 0]),
        "right": pose([-0.03, -0.388, -0.006], [-0.01, 0.005, -0.018]),
    }
    for _ in range(2):  # a second write finds the values the first one left
        files = write_arm_bases(description, bases)
    assert sorted(path.name for path in files) == [
        "station.urdf",
        "station.xml",
        "station_fixed_fingers.urdf",
    ]
    scene = Scene(description / "station.xml")
    for side in ("left", "right"):
        np.testing.assert_allclose(scene.base(side), bases[side], atol=1e-8)
        for name in ("station.urdf", "station_fixed_fingers.urdf"):
            joints = ET.parse(description / name).getroot().findall("joint")
            origin = next(j for j in joints if j.get("name") == f"{side}_arm_joint").find("origin")
            xyz = [float(v) for v in origin.get("xyz").split()]
            rpy = [float(v) for v in origin.get("rpy").split()]
            np.testing.assert_allclose(xyz, bases[side][:3, 3], atol=1e-8)
            np.testing.assert_allclose(
                Rotation.from_euler("xyz", rpy).as_matrix(), bases[side][:3, :3], atol=1e-8
            )
    # Saved joints re-solve against the moved model.
    sample = {"joints": [0.1, -0.5, 0.6, 0.0, 0.3, 0.0]}
    dataset = {
        "model_xml": str(description / "station.xml"),
        "arms": {side: {"samples": [dict(sample)]} for side in ("left", "right")},
    }
    moved = refresh_kinematics(dataset)["arms"]["right"]
    np.testing.assert_allclose(moved["T_world_from_base_model"], bases["right"], atol=1e-8)
    np.testing.assert_allclose(
        moved["samples"][0]["T_base_from_ee"],
        bases["right"]
        @ np.linalg.inv(Scene(source / "station.xml").base("right"))
        @ Scene(source / "station.xml").link6("right", sample["joints"]),
        atol=1e-8,
    )
    # A file that does not match fails the write before any file is changed.
    (description / "station.xml").write_text("<mujoco/>")
    before = (description / "station.urdf").read_text()
    with pytest.raises(ValueError, match="exactly one"):
        write_arm_bases(description, {side: np.eye(4) for side in bases})
    assert (description / "station.urdf").read_text() == before
