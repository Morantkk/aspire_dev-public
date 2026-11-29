#!/usr/bin/env python3
"""Bring-up checks for an AIRBOT station, through the running arm servers.

Every subcommand talks to the arm servers over portal, exactly as the CAP
runtime does, prints a JSON report and ends with ``<NAME> PASS`` or
``<NAME> FAIL``. Commands that move hardware refuse to run without
``--confirm-motion``.

    pixi run bringup init-station --station <station> --config-root stations ...
    pixi run bringup server-check --station <station>
    pixi run bringup jog --station <station> --arm left --joint 6 --confirm-motion
    pixi run bringup gripper --station <station> --arm left --confirm-motion
    pixi run bringup sweep --station <station> --arm left --joint 6 --confirm-motion
    pixi run bringup handguide --station <station> --arm left --confirm-motion
    pixi run bringup install-calibration --station <station> \
        --calibration outputs/calibration/top/calibration.json
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import time

import numpy as np

from cap_harness.yam_real.config import load_yam_station_config, station_config_path

SIDES = ("left", "right")
EXAMPLE_PROFILE = (
    Path(__file__).resolve().parents[2] / "src/cap_harness/configs/yam_real/airbot-example"
)
STREAM_HZ = 60.0
#: Largest jog this tool will perform, radians.
MAX_JOG_RAD = 0.2
#: Largest swing and highest speed of the recorded sweep.
MAX_SWEEP_RAD = 0.4
MAX_SWEEP_SPEED_RAD_S = 1.0
#: Smallest hand-guided displacement that makes the retake check meaningful, radians.
MIN_HANDGUIDE_RAD = 0.1


def _finish(name: str, report: dict, passed: bool) -> int:
    print(json.dumps(report, indent=2, default=lambda value: np.asarray(value).tolist()))
    print(f"{name} {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


def _client(config, side: str):
    import portal

    arm = config.arms[side]
    return portal.Client(f"{arm.host}:{arm.port}")


def _observe(client) -> tuple[np.ndarray, float]:
    state = client.get_observations().result(timeout=3.0)
    return (
        np.asarray(state["joint_pos"], dtype=float).reshape(6),
        float(np.asarray(state["gripper_pos"]).reshape(1)[0]),
    )


def _command(client, config, joints: np.ndarray, gripper: float) -> None:
    result = client.command_joint_state(
        {"pos": np.r_[joints, gripper], "kp": config.controller.kp, "kd": config.controller.kd}
    ).result(timeout=3.0)
    if not result.get("accepted"):
        raise RuntimeError(f"arm server refused the command: {result}")


def server_check(args, config) -> int:
    """Read health and state from both arm servers. Commands nothing."""
    report, passed = {}, True
    for side in SIDES:
        client = _client(config, side)
        health = client.get_health().result(timeout=3.0)
        joints, gripper = _observe(client)
        within = bool(
            np.all(joints >= config.joint_limits_lower - 0.01)
            and np.all(joints <= config.joint_limits_upper + 0.01)
        )
        fresh = health.get("state_age_s") is None or health["state_age_s"] < 0.5
        report[side] = {
            "health": health,
            "joint_positions_rad": joints.round(4),
            "gripper_normalized": round(gripper, 4),
            "joints_within_limits": within,
        }
        passed &= (
            bool(health["running"]) and health["background_error"] is None and within and fresh
        )
        client.close()
    return _finish("SERVER-CHECK", report, passed)


def jog(args, config) -> int:
    """Move one joint by a small offset and back, reporting the tracking error."""
    if not args.confirm_motion:
        raise SystemExit("jog moves the arm; pass --confirm-motion")
    if not 0 < abs(args.delta) <= MAX_JOG_RAD:
        raise SystemExit(f"--delta must be within +-{MAX_JOG_RAD} rad and non-zero")
    client = _client(config, args.arm)
    start, gripper = _observe(client)
    goal = start.copy()
    goal[args.joint - 1] += args.delta
    if np.any(goal < config.joint_limits_lower) or np.any(goal > config.joint_limits_upper):
        raise SystemExit("jog target is outside the profile's joint limits; use the other sign")
    duration = max(1.0, abs(args.delta) / args.speed)
    reached = {}
    try:
        for label, origin, target in (("out", start, goal), ("back", goal, start)):
            began = time.monotonic()
            while (fraction := min(1.0, (time.monotonic() - began) / duration)) < 1.0:
                _command(client, config, origin + fraction * (target - origin), gripper)
                time.sleep(1.0 / STREAM_HZ)
            for _ in range(int(STREAM_HZ)):
                _command(client, config, target, gripper)
                time.sleep(1.0 / STREAM_HZ)
            measured, _ = _observe(client)
            reached[label] = {
                "target_rad": target.round(4),
                "measured_rad": measured.round(4),
                "max_error_rad": round(float(np.max(np.abs(measured - target))), 4),
            }
    finally:
        client.close()
    tolerance = config.controller.final_joint_tolerance_rad
    passed = all(entry["max_error_rad"] <= tolerance for entry in reached.values())
    report = {"arm": args.arm, "joint": args.joint, "delta_rad": args.delta, **reached}
    return _finish("JOG", report | {"tolerance_rad": tolerance}, passed)


def _tip_displacement_m(config, side: str, start: np.ndarray, goal: np.ndarray) -> np.ndarray:
    """World-frame motion of the grasp point that the model predicts for a joint move."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(config.model_xml))
    data = mujoco.MjData(model)
    address = [model.joint(f"{side}_joint{index + 1}").qposadr[0] for index in range(6)]
    tips = []
    for joints in (start, goal):
        data.qpos[address] = joints
        mujoco.mj_forward(model, data)
        tips.append(data.site(f"{side}_grasp_site").xpos.copy())
    return tips[1] - tips[0]


def _stroke_metrics(samples: np.ndarray, speed: float, sign: float, tolerance: float) -> dict:
    """Tracking numbers of one stroke. ``samples`` rows are (time, target, measured).

    The stroke is a constant-speed ramp followed by a dwell at the goal. ``sign``
    is the direction of the ramp.
    """
    seconds, target, measured = samples.T
    ramp = target != target[-1]
    ramp_end = seconds[ramp][-1] if ramp.any() else seconds[0]
    behind = sign * (target - measured)
    middle = ramp & (seconds > 0.25 * ramp_end) & (seconds < 0.75 * ramp_end)
    late = np.abs(target - measured)[~ramp] > tolerance
    dwell_seconds = seconds[~ramp]
    return {
        # At constant speed the arm trails the target by speed x delay.
        "lag_s": float(np.median(behind[middle]) / speed) if middle.any() else float("nan"),
        "max_tracking_error_rad": float(np.max(np.abs(behind[ramp]))) if ramp.any() else 0.0,
        "overshoot_rad": float(max(0.0, np.max(-behind[~ramp]))),
        "settle_s": float(dwell_seconds[late][-1] - ramp_end) if late.any() else 0.0,
        "final_error_rad": float(abs(target[-1] - measured[-1])),
    }


def sweep(args, config) -> int:
    """Swing one joint out and back at several speeds, recording target and measured."""
    if not args.confirm_motion:
        raise SystemExit("sweep moves the arm; pass --confirm-motion")
    if not 0 < abs(args.amplitude) <= MAX_SWEEP_RAD:
        raise SystemExit(f"--amplitude must be within +-{MAX_SWEEP_RAD} rad and non-zero")
    speeds = sorted(args.speeds)
    if speeds[0] <= 0 or speeds[-1] > MAX_SWEEP_SPEED_RAD_S:
        raise SystemExit(f"--speeds must be within 0..{MAX_SWEEP_SPEED_RAD_S} rad/s")
    controller = config.controller
    tolerance, abort_error = controller.final_joint_tolerance_rad, controller.max_tracking_error_rad
    index, sign = args.joint - 1, float(np.sign(args.amplitude))
    client = _client(config, args.arm)
    start, gripper = _observe(client)
    goal = start.copy()
    goal[index] += args.amplitude
    if np.any(goal < config.joint_limits_lower) or np.any(goal > config.joint_limits_upper):
        raise SystemExit("sweep target is outside the profile's joint limits; use the other sign")
    report = {
        "arm": args.arm,
        "joint": args.joint,
        "amplitude_rad": args.amplitude,
        "repeats": args.repeats,
        "start_rad": start.round(4),
        "predicted_tip_motion_m": dict(
            zip("xyz", _tip_displacement_m(config, args.arm, start, goal).round(3), strict=True)
        ),
    }
    print(json.dumps({"about_to_move": report}, default=lambda value: np.asarray(value).tolist()))
    rows, tiers, stopped = [], {}, None
    began = time.monotonic()
    try:
        for speed in speeds:
            strokes = []
            for repeat in range(args.repeats):
                for direction, origin, target in ((sign, start, goal), (-sign, goal, start)):
                    ramp_s = abs(args.amplitude) / speed
                    samples, stroke_began = [], time.monotonic()
                    while (elapsed := time.monotonic() - stroke_began) < ramp_s + args.dwell:
                        command = origin + min(1.0, elapsed / ramp_s) * (target - origin)
                        _command(client, config, command, gripper)
                        measured, _ = _observe(client)
                        samples.append((elapsed, command[index], measured[index]))
                        rows.append(
                            (time.monotonic() - began, speed, repeat, direction, command[index])
                            + tuple(measured)
                        )
                        if np.max(np.abs(measured - command)) > abort_error:
                            # Latch the measured position: the arm stops where it is.
                            _command(client, config, measured, gripper)
                            raise RuntimeError(
                                f"tracking error above {abort_error} rad at {speed} rad/s"
                            )
                        time.sleep(1.0 / STREAM_HZ)
                    strokes.append(_stroke_metrics(np.array(samples), speed, direction, tolerance))
            tiers[f"{speed:g}"] = {
                key: {
                    "mean": round(float(np.mean(values)), 4),
                    "max": round(float(np.max(values)), 4),
                    "std": round(float(np.std(values)), 4),
                }
                for key in strokes[0]
                for values in [[stroke[key] for stroke in strokes]]
            }
            if tiers[f"{speed:g}"]["final_error_rad"]["max"] > tolerance:
                stopped = (
                    f"final error above {tolerance} rad at {speed} rad/s; faster tiers skipped"
                )
                break
    except (RuntimeError, KeyboardInterrupt) as error:
        # No further target is sent: the arm server keeps holding the last one.
        stopped = str(error) or "interrupted by the operator"
        time.sleep(1.0)
        last = np.array(rows[-1][5:]) if rows else start
        report["drift_after_stop_rad"] = round(float(np.max(np.abs(_observe(client)[0] - last))), 4)
    finally:
        client.close()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
    path = args.output / f"{stamp}_{args.arm}_joint{args.joint}.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    header = "time_s,speed_rad_s,repeat,direction,target_rad," + ",".join(
        f"measured_joint{n}_rad" for n in range(1, 7)
    )
    np.savetxt(path, np.array(rows), delimiter=",", header=header, comments="", fmt="%.6f")
    report |= {"tiers": tiers, "stopped": stopped, "tolerance_rad": tolerance, "csv": str(path)}
    return _finish("SWEEP", report, stopped is None and len(tiers) == len(speeds))


def handguide(args, config) -> int:
    """Release one arm for hand guiding, then take it back and measure the jump."""
    if not args.confirm_motion:
        raise SystemExit("handguide releases the arm; pass --confirm-motion")
    client = _client(config, args.arm)
    start, gripper = _observe(client)
    lower, upper = config.joint_limits_lower, config.joint_limits_upper
    released = {"pos": np.r_[start, gripper], "kp": [0.0] * 7, "kd": config.controller.kd}
    try:
        client.command_joint_state(released).result(timeout=3.0)
        for remaining in range(int(args.duration), 0, -1):
            print(f"arm is released; move it by hand ... {remaining} s", flush=True)
            time.sleep(1.0)
        compliant = bool(client.get_health().result(timeout=3.0)["compliant"])
        # Take the arm back at its measured pose, as the CAP runtime does.
        held, _ = _observe(client)
        hold = np.clip(held, lower, upper)
        jump = 0.0
        for _ in range(int(2.0 * STREAM_HZ)):
            _command(client, config, hold, gripper)
            jump = max(jump, float(np.max(np.abs(_observe(client)[0] - held))))
            time.sleep(1.0 / STREAM_HZ)
        stiff = not client.get_health().result(timeout=3.0)["compliant"]
    finally:
        client.close()
    moved = float(np.max(np.abs(held - start)))
    report = {
        "arm": args.arm,
        "compliant_while_released": compliant,
        "stiff_after_retake": stiff,
        "moved_by_hand_rad": round(moved, 4),
        "jump_on_retake_rad": round(jump, 4),
        "tolerance_rad": config.controller.final_joint_tolerance_rad,
    }
    # An arm that was not moved by hand cannot show a jump back to an old target.
    passed = compliant and stiff and moved >= MIN_HANDGUIDE_RAD
    return _finish(
        "HANDGUIDE", report, passed and jump <= config.controller.final_joint_tolerance_rad
    )


def gripper(args, config) -> int:
    """Open, close and reopen one gripper while the arm holds its pose."""
    if not args.confirm_motion:
        raise SystemExit("gripper moves the fingers; pass --confirm-motion")
    client = _client(config, args.arm)
    joints, _ = _observe(client)
    measured = {}
    try:
        for label, target in (("open", 1.0), ("closed", 0.0), ("reopened", 1.0)):
            deadline = time.monotonic() + config.controller.gripper_full_travel_s + 1.0
            while time.monotonic() < deadline:
                _command(client, config, joints, target)
                time.sleep(1.0 / STREAM_HZ)
            measured[label] = round(_observe(client)[1], 4)
    finally:
        client.close()
    passed = measured["open"] > 0.9 and measured["closed"] < 0.1 and measured["reopened"] > 0.9
    return _finish("GRIPPER", {"arm": args.arm, "measured_normalized": measured}, passed)


def install_calibration(args, config) -> int:
    """Write a solved fixed-camera calibration into the station profile as a new bundle."""
    record = json.loads(args.calibration.read_text(encoding="utf-8"))
    camera = config.camera
    if record["mode"] != "fixed" or record["camera_name"] != camera.role:
        raise SystemExit(f"expected a fixed-camera calibration for role {camera.role!r}")
    if str(record["camera_serial"]) != camera.serial:
        raise SystemExit("calibration serial differs from camera.serial in station.yaml")
    if tuple(record["resolution"]) != camera.resolution:
        raise SystemExit("calibration resolution differs from camera.resolution in station.yaml")
    solution = record["solution"]
    station_path = station_config_path(config.station, config_root=args.config_root)
    bundle_id = args.bundle_id or f"{config.station}-{datetime.now(timezone.utc):%Y%m%d-%H%M%S}"
    bundle = station_path.parent / "calibration" / bundle_id
    bundle.mkdir(parents=True, exist_ok=False)

    def write(name: str, payload: dict) -> str:
        data = (json.dumps(payload, indent=2) + "\n").encode()
        (bundle / name).write_bytes(data)
        return hashlib.sha256(data).hexdigest()

    calibration_sha = write(
        "calibration.json",
        {
            "schema_version": 1,
            "complete": True,
            "cameras": {
                camera.role: {
                    "camera_serial": camera.serial,
                    "parent_frame": config.base_frame,
                    "transform_name": "T_base_from_camera",
                    "T_base_from_camera": solution["T_parent_from_camera"],
                }
            },
        },
    )
    provenance = {
        key: solution[key]
        for key in ("method", "translation_rms_mm", "rotation_rms_deg", "sample_count")
        if key in solution
    }
    manifest_sha = write(
        "manifest.json",
        {
            "schema_version": 1,
            "bundle_id": bundle_id,
            "station": config.station,
            "captured_at": record["captured_at"],
            "calibration_sha256": calibration_sha,
            "cameras": {
                camera.role: {
                    "serial": camera.serial,
                    "resolution": list(camera.resolution),
                    "intrinsics": record["intrinsics"],
                }
            },
            "provenance": provenance | {"arm": record["arm"], "model_xml": record["model_xml"]},
        },
    )
    text = station_path.read_text(encoding="utf-8")
    text, bundles = re.subn(r"(?m)^(  bundle: ).*$", rf"\g<1>calibration/{bundle_id}", text)
    text, digests = re.subn(r"(?m)^(  manifest_sha256: ).*$", rf"\g<1>{manifest_sha}", text)
    if (bundles, digests) != (1, 1):
        raise SystemExit("station.yaml must contain one calibration.bundle and manifest_sha256")
    station_path.write_text(text, encoding="utf-8")
    loaded = load_yam_station_config(config.station, config_root=args.config_root)
    report = {
        "station_yaml": str(station_path),
        "bundle": str(bundle),
        "provenance": provenance,
        "camera_position_m": np.asarray(loaded.camera.base_from_camera)[:3, 3].round(4),
    }
    return _finish("INSTALL-CALIBRATION", report, loaded.calibration.bundle_id == bundle_id)


def apply_tabletop(args, config) -> int:
    """Move the arm bases in the model and profile to a tabletop calibration, then re-solve."""
    from cap_harness.yam_real.calibration import tabletop

    dataset = json.loads((args.tabletop / "samples.json").read_text(encoding="utf-8"))
    if Path(dataset["model_xml"]) != config.model_xml:
        raise SystemExit(f"the capture used {dataset['model_xml']}, not this station's model")
    if not 0 < args.board_thickness < 0.05:
        raise SystemExit("--board-thickness is in metres")
    # From the model as it is now, so a second run changes nothing.
    bases = tabletop.table_frame_bases(tabletop.refresh_kinematics(dataset), args.board_thickness)
    files = tabletop.write_arm_bases(config.model_xml.parent, bases)
    station_path = station_config_path(config.station, config_root=args.config_root)
    text = station_path.read_text(encoding="utf-8")
    for side in SIDES:
        rows = "".join(
            f"    - [{', '.join(repr(round(float(v), 10) + 0.0) for v in row)}]\n"
            for row in bases[side]
        )
        text, count = re.subn(
            rf"(?m)^(  {side}:\n(?:    .*\n)*?    base_transform:\n)(?:    - \[.*\]\n){{4}}",
            lambda match, rows=rows: match.group(1) + rows,
            text,
        )
        if count != 1:
            raise SystemExit(f"station.yaml must contain one arms.{side}.base_transform")
    station_path.write_text(text, encoding="utf-8")
    load_yam_station_config(config.station, config_root=args.config_root)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    solution = tabletop.write_solution(tabletop.refresh_kinematics(dataset), args.output_dir)
    shift = float(np.linalg.norm(solution["right_base_shift_mm"]))
    report = {
        "station_yaml": str(station_path),
        "model_files": [str(path) for path in files],
        "base_position_m": {side: bases[side][:3, 3].round(4) for side in SIDES},
        "arm_base_distance_m": round(solution["arm_base_distance_m"], 4),
        "after": {
            "right_base_shift_mm": round(shift, 3),
            "right_base_rotation_deg": round(solution["right_base_rotation_deg"], 4),
            "board_height_m": round(solution["board_height_m"], 5),
            "board_tilt_deg": round(solution["board_tilt_deg"], 3),
        },
        "fixed_camera_calibration": str(args.output_dir / "calibration.json"),
    }
    passed = shift < 1.0 and abs(solution["board_height_m"] - args.board_thickness) < 0.001
    return _finish("APPLY-TABLETOP", report, passed)


def init_station(args, _config) -> int:
    """Create a station profile from ``airbot-example`` with this bench's identifiers.

    The new profile carries a placeholder calibration: it loads, but world-frame
    localization is wrong until ``install-calibration`` replaces it.
    """
    source = EXAMPLE_PROFILE
    target = Path(args.config_root) / args.station
    if target.exists():
        raise SystemExit(f"{target} already exists")
    bundle_id = f"{args.station}-uncalibrated"
    bundle = target / "calibration" / bundle_id
    bundle.mkdir(parents=True)
    old_bundle = source / "calibration/airbot-example-v0"
    calibration = json.loads((old_bundle / "calibration.json").read_text(encoding="utf-8"))
    manifest = json.loads((old_bundle / "manifest.json").read_text(encoding="utf-8"))
    calibration["cameras"]["top"]["camera_serial"] = args.top_serial
    manifest["cameras"]["top"]["serial"] = args.top_serial
    manifest.update(bundle_id=bundle_id, station=args.station)
    data = (json.dumps(calibration, indent=2) + "\n").encode()
    (bundle / "calibration.json").write_bytes(data)
    manifest["calibration_sha256"] = hashlib.sha256(data).hexdigest()
    data = (json.dumps(manifest, indent=2) + "\n").encode()
    (bundle / "manifest.json").write_bytes(data)

    text = (source / "station.yaml").read_text(encoding="utf-8")
    edits = {
        r"(?m)^(station: ).*$": args.station,
        r"(?m)^(  bundle: ).*$": f"calibration/{bundle_id}",
        r"(?m)^(  manifest_sha256: ).*$": hashlib.sha256(data).hexdigest(),
        r"(?m)^(    left: ).*$": args.left_namespace,
        r"(?m)^(    right: ).*$": args.right_namespace,
        r"(?m)^(camera:\n  role: top\n  serial: ).*$": f"'{args.top_serial}'",
        r"(?m)^(- role: wrist_left\n  serial: ).*$": f"'{args.wrist_left_serial}'",
        r"(?m)^(- role: wrist_right\n  serial: ).*$": f"'{args.wrist_right_serial}'",
    }
    for pattern, value in edits.items():
        text, count = re.subn(pattern, lambda match, value=value: match.group(1) + value, text)
        if count != 1:
            raise SystemExit(f"example profile layout changed; no single match for {pattern}")
    (target / "station.yaml").write_text(text, encoding="utf-8")
    loaded = load_yam_station_config(args.station, config_root=args.config_root)
    report = {
        "station_yaml": str(target / "station.yaml"),
        "namespaces": dict(loaded.airbot.namespaces),
        "cameras": {loaded.camera.role: loaded.camera.serial}
        | {role: camera.serial for role, camera in loaded.aux_cameras.items()},
        "calibration_bundle": loaded.calibration.bundle_id,
    }
    return _finish("INIT-STATION", report, True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)

    def add(name: str, handler):
        sub = commands.add_parser(name, help=handler.__doc__)
        sub.add_argument("--station", required=True)
        sub.add_argument("--config-root", default=None)
        sub.set_defaults(handler=handler)
        return sub

    add("server-check", server_check)
    sub = add("jog", jog)
    sub.add_argument("--arm", choices=SIDES, required=True)
    sub.add_argument("--joint", type=int, choices=range(1, 7), required=True)
    sub.add_argument("--delta", type=float, default=0.05, help="offset in radians")
    sub.add_argument("--speed", type=float, default=0.1, help="joint speed, rad/s")
    sub.add_argument("--confirm-motion", action="store_true")
    sub = add("sweep", sweep)
    sub.add_argument("--arm", choices=SIDES, required=True)
    sub.add_argument("--joint", type=int, choices=range(1, 7), required=True)
    sub.add_argument("--amplitude", type=float, default=0.3, help="signed swing in radians")
    sub.add_argument("--speeds", type=float, nargs="+", default=[0.1, 0.2], help="rad/s")
    sub.add_argument("--repeats", type=int, default=3)
    sub.add_argument("--dwell", type=float, default=1.0, help="hold at each end, seconds")
    sub.add_argument("--output", type=Path, default=Path("bringup-reports/sweeps"))
    sub.add_argument("--confirm-motion", action="store_true")
    sub = add("handguide", handguide)
    sub.add_argument("--arm", choices=SIDES, required=True)
    sub.add_argument("--duration", type=float, default=15.0, help="released time, seconds")
    sub.add_argument("--confirm-motion", action="store_true")
    sub = add("gripper", gripper)
    sub.add_argument("--arm", choices=SIDES, required=True)
    sub.add_argument("--confirm-motion", action="store_true")
    sub = add("install-calibration", install_calibration)
    sub.add_argument("--calibration", type=Path, required=True, help="solved calibration.json")
    sub.add_argument("--bundle-id", default=None)
    sub = add("apply-tabletop", apply_tabletop)
    sub.add_argument("--tabletop", type=Path, required=True, help="tabletop output directory")
    sub.add_argument("--board-thickness", type=float, required=True, help="metres")
    sub.add_argument("--output-dir", type=Path, required=True, help="new directory, re-solved")
    sub = add("init-station", init_station)
    sub.add_argument("--left-namespace", required=True, help="left arm serial number")
    sub.add_argument("--right-namespace", required=True, help="right arm serial number")
    sub.add_argument("--top-serial", required=True, help="fixed RealSense serial")
    sub.add_argument("--wrist-left-serial", required=True)
    sub.add_argument("--wrist-right-serial", required=True)
    args = parser.parse_args()
    if args.handler is init_station:
        if args.config_root is None:
            raise SystemExit("init-station needs --config-root")
        return init_station(args, None)
    config = load_yam_station_config(args.station, config_root=args.config_root)
    return args.handler(args, config)


if __name__ == "__main__":
    raise SystemExit(main())
