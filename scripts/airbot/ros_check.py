#!/usr/bin/env python3
"""Read-only check of the vendor ROS 2 interface for both arms of a station.

Publishes nothing and calls no service. For each arm it reports the joint-state
rate and content, and whether the command topics and services the arm server
needs are present. Exit status is 0 only when every check passes.

    pixi run -e ros2 ros-check --station <station>
"""

from __future__ import annotations

import argparse
import json
import time

import rclpy
from sensor_msgs.msg import JointState

from cap_harness.yam_real.config import load_yam_station_config
from cap_harness.yam_real.server import airbot_robot as bridge

LISTEN_S = 3.0


def check_arm(side: str, namespace: str, config) -> dict:
    node = rclpy.create_node(f"aspire_ros_check_{side}", namespace="/" + namespace)
    messages: list[JointState] = []
    node.create_subscription(JointState, bridge.JOINT_STATE_TOPIC, messages.append, 50)
    deadline = time.monotonic() + LISTEN_S
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)

    report: dict = {"side": side, "namespace": "/" + namespace, "checks": {}}
    checks = report["checks"]
    checks["joint_states_received"] = len(messages) > 0
    if messages:
        last = messages[-1]
        index = {name: i for i, name in enumerate(last.name)}
        report["joint_state_rate_hz"] = round(len(messages) / LISTEN_S, 1)
        report["joint_state_names"] = list(last.name)
        checks["joint_state_rate_at_least_50hz"] = report["joint_state_rate_hz"] >= 50.0
        checks["arm_joints_present"] = all(name in index for name in bridge.ARM_JOINT_NAMES)
        checks["gripper_state_present"] = bridge.GRIPPER_STATE_NAME in index
        if checks["arm_joints_present"]:
            joints = [float(last.position[index[name]]) for name in bridge.ARM_JOINT_NAMES]
            report["joint_positions_rad"] = [round(value, 4) for value in joints]
            checks["joints_within_profile_limits"] = all(
                lower - 0.01 <= value <= upper + 0.01
                for value, lower, upper in zip(
                    joints, config.joint_limits_lower, config.joint_limits_upper, strict=True
                )
            )
        if checks["gripper_state_present"]:
            opening = float(last.position[index[bridge.GRIPPER_STATE_NAME]])
            report["gripper_opening_m"] = round(opening, 5)
            checks["gripper_opening_is_metres"] = (
                -0.005 <= opening <= config.airbot.gripper_open_m + 0.01
            )
    prefix = "/" + namespace + "/"
    checks["joint_command_has_a_subscriber"] = (
        node.count_subscribers(prefix + bridge.JOINT_COMMAND_TOPIC) > 0
    )
    checks["gripper_command_has_a_subscriber"] = (
        node.count_subscribers(prefix + bridge.GRIPPER_COMMAND_TOPIC) > 0
    )
    services = {name for name, _types in node.get_service_names_and_types()}
    checks["control_mode_service_present"] = prefix + bridge.CONTROL_MODE_SERVICE in services
    checks["servo_command_type_service_present"] = (
        prefix + bridge.SERVO_COMMAND_TYPE_SERVICE in services
    )
    node.destroy_node()
    report["pass"] = all(checks.values())
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--station", default="airbot-example")
    parser.add_argument("--config-root", default=None)
    args = parser.parse_args()
    config = load_yam_station_config(args.station, config_root=args.config_root)
    rclpy.init()
    reports = [
        check_arm(side, namespace, config) for side, namespace in config.airbot.namespaces.items()
    ]
    rclpy.shutdown()
    print(json.dumps(reports, indent=2))
    passed = all(report["pass"] for report in reports)
    print("ROS-CHECK " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
