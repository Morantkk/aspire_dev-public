#!/usr/bin/env python3
"""Stand-in for the AIRBOT vendor runtime, for dry runs without arms.

Serves the ROS 2 interface the arm server bridges to, for both namespaces of a
station profile: ``joint_states``, the joint and gripper command topics, and the
FSM and MoveIt Servo services. Joints follow commands at a bounded speed; in
gravity compensation they stay where they are. It models the interface, not the
arm's dynamics.

    pixi run -e ros2 fake-vendor --station airbot-example
"""

from __future__ import annotations

import argparse

from airbot_controller_msgs.msg import GripperControl
from fsm_msgs.srv import SetControlMode
from moveit_msgs.srv import ServoCommandType
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from cap_harness.yam_real.config import load_yam_station_config
from cap_harness.yam_real.server import airbot_robot as bridge

RATE_HZ = 250.0
JOINT_SPEED_RAD_S = 1.0
GRIPPER_SPEED_M_S = 0.1


class FakeArm(Node):
    def __init__(self, namespace: str, guide_speed: float) -> None:
        super().__init__("fake_fsm_node", namespace=namespace)
        self.guide_speed = guide_speed
        self.position = np.zeros(6)
        self.target = np.zeros(6)
        self.gripper = 0.0
        self.gripper_target = 0.0
        self.mode = SetControlMode.Request.UNDEFINED
        self.publisher = self.create_publisher(JointState, bridge.JOINT_STATE_TOPIC, 10)
        self.create_subscription(JointState, bridge.JOINT_COMMAND_TOPIC, self.on_joints, 10)
        self.create_subscription(GripperControl, bridge.GRIPPER_COMMAND_TOPIC, self.on_gripper, 10)
        self.create_service(SetControlMode, bridge.CONTROL_MODE_SERVICE, self.on_mode)
        self.create_service(ServoCommandType, bridge.SERVO_COMMAND_TYPE_SERVICE, self.on_type)
        self.create_timer(1.0 / RATE_HZ, self.step)

    def on_joints(self, message: JointState) -> None:
        if self.mode == SetControlMode.Request.SERVO_JOINT_POS:
            self.target = np.array(message.position, dtype=float)

    def on_gripper(self, message: GripperControl) -> None:
        self.gripper_target = float(message.pos[0])

    def on_mode(self, request, response):
        self.mode = request.control_mode
        self.target = self.position.copy()
        self.get_logger().info(f"control mode -> {request.control_mode}")
        response.ok = True
        return response

    def on_type(self, request, response):
        response.success = request.command_type == 0
        return response

    def step(self) -> None:
        dt = 1.0 / RATE_HZ
        if self.mode == SetControlMode.Request.GRAVITY_COMP:
            # A stand-in for a person moving the released arm.
            self.target[0] = self.position[0] + self.guide_speed * dt
        self.position += np.clip(
            self.target - self.position, -JOINT_SPEED_RAD_S * dt, JOINT_SPEED_RAD_S * dt
        )
        self.gripper += float(
            np.clip(
                self.gripper_target - self.gripper, -GRIPPER_SPEED_M_S * dt, GRIPPER_SPEED_M_S * dt
            )
        )
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [*bridge.ARM_JOINT_NAMES, bridge.GRIPPER_STATE_NAME]
        message.position = [*self.position.tolist(), self.gripper]
        message.velocity = [0.0] * 7
        message.effort = [0.0] * 7
        self.publisher.publish(message)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--station", default="airbot-example")
    parser.add_argument("--config-root", default=None)
    parser.add_argument(
        "--guide-speed",
        type=float,
        default=0.0,
        help="joint 1 speed while an arm is in gravity compensation, rad/s",
    )
    args = parser.parse_args()
    config = load_yam_station_config(args.station, config_root=args.config_root)
    rclpy.init()
    executor = SingleThreadedExecutor()
    for side, namespace in config.airbot.namespaces.items():
        executor.add_node(FakeArm(namespace, args.guide_speed))
        print(f"[fake-vendor] {side} arm on /{namespace}", flush=True)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
