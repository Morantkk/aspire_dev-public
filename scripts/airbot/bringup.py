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
    sub = add("gripper", gripper)
    sub.add_argument("--arm", choices=SIDES, required=True)
    sub.add_argument("--confirm-motion", action="store_true")
    sub = add("install-calibration", install_calibration)
    sub.add_argument("--calibration", type=Path, required=True, help="solved calibration.json")
    sub.add_argument("--bundle-id", default=None)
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
