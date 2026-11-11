"""Level 2 for an AIRBOT Play arm: the same follower surface, bridged to ROS 2.

A YAM server drives its motors itself. An AIRBOT arm is driven by the vendor
runtime (``fsm_node``, one container per arm), which owns CAN, the motor gains
and gravity compensation. This module is therefore a bridge, not a motor driver:
it keeps the portal surface, the target validation and the hold loop of
:class:`~cap_harness.yam_real.server.yam_robot.YamRobot`, and forwards the
buffered target as a joint-position servo command.

Two things differ from the YAM server and are worth knowing:

* Gains are not ours. ``kp``/``kd`` in a command are read only to tell a stiff
  target from a hand-guiding request: arm ``kp`` all zero switches the vendor
  FSM to gravity compensation, anything else to joint-position servo. That is
  the convention camera calibration already uses to let an operator pose the arm.
* The gripper is commanded as a jaw opening in metres, so there is no travel to
  calibrate; ``airbot.gripper_open_m`` is what a normalized 1.0 means.

:class:`AirbotLink` is the narrow seam to ROS, so everything above it runs
against a fake on a machine with no ROS installation.
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Any, Protocol

import numpy as np

from cap_harness.yam_real.config import YamStationConfig
from cap_harness.yam_real.server.yam_robot import (
    ARM_DOF,
    MAXIMUM_CONSECUTIVE_FAULTS,
    validate_joint7_target,
)

#: Vendor runtime interface, relative to the arm's namespace. These are fixed by
#: the vendor ``fsm_node`` rather than by a station.
JOINT_STATE_TOPIC = "joint_states"
JOINT_COMMAND_TOPIC = "servo_node/joint_pos_cmds"
GRIPPER_COMMAND_TOPIC = "gripper_control"
CONTROL_MODE_SERVICE = "fsm/set_control_mode"
SERVO_COMMAND_TYPE_SERVICE = "servo_node/switch_command_type"
ARM_JOINT_NAMES = tuple(f"joint{index}" for index in range(1, ARM_DOF + 1))
#: ``joint_states`` reports the measured jaw opening under the controller's
#: name; commands are addressed to the gripper joint.
GRIPPER_STATE_NAME = "gripper_mapping_controller"
GRIPPER_COMMAND_NAME = "eef_gripper_joint"

#: A measurement older than this is not the arm's state any more. Observations
#: and commands are both refused, so a dead vendor node cannot be mistaken for a
#: stationary arm.
STATE_TIMEOUT_S = 0.5

#: Largest admissible distance between a commanded joint and its measurement.
#: Level 1 streams interpolated targets a few milliradians apart, so anything
#: this far away is a caller error, and forwarding it would ask the vendor
#: servo for a step.
MAX_TARGET_STEP_RAD = 0.5

SERVICE_TIMEOUT_S = 5.0
FIRST_STATE_TIMEOUT_S = 10.0


@dataclass(frozen=True, slots=True)
class AirbotState:
    """One arm's measurement, in SI units."""

    position: np.ndarray
    velocity: np.ndarray
    effort: np.ndarray
    gripper_m: float
    received_at: float
    """Host monotonic time the message arrived."""


class AirbotLink(Protocol):
    """What the bridge needs from one arm's vendor runtime."""

    def connect(self) -> None: ...

    def disconnect(self) -> None: ...

    def read_state(self) -> AirbotState | None:
        """The most recent measurement, or None before the first one."""

    def send_joint_target(self, positions: np.ndarray) -> None: ...

    def send_gripper_target(self, opening_m: float) -> None: ...

    def set_compliant(self, compliant: bool) -> None:
        """Gravity compensation when True, joint-position servo when False."""


class AirbotRobot:
    """One AIRBOT follower arm behind the YAM follower surface."""

    def __init__(
        self,
        config: YamStationConfig,
        side: str,
        link: AirbotLink,
        *,
        clock: Any = time.monotonic,
    ) -> None:
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right'; got {side!r}")
        if config.airbot is None:
            raise ValueError(f"station {config.station!r} is not an AIRBOT station")
        self.config = config
        self.side = side
        self.link = link
        self._clock = clock
        self._gripper_open_m = config.airbot.gripper_open_m

        self._lock = threading.RLock()
        self._target: np.ndarray | None = None
        self._compliant = False
        self._applied_compliant = False
        self._accepted_at: float | None = None
        self._background_error: BaseException | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # -- state -------------------------------------------------------------

    def _fresh_state(self) -> AirbotState:
        state = self.link.read_state()
        if state is None:
            raise RuntimeError(f"{self.side} arm has published no joint state")
        age = float(self._clock() - state.received_at)
        if age > STATE_TIMEOUT_S:
            raise RuntimeError(f"{self.side} arm joint state is stale ({age:.2f} s old)")
        return state

    def get_observations(self) -> dict[str, np.ndarray]:
        """Measured state, in the shape the harness client expects.

        ``joint_vel`` and ``joint_eff`` are published at motor width, six joints
        plus the gripper, like the YAM server. The vendor runtime reports no
        gripper velocity or effort, so that last entry is zero.
        """
        state = self._fresh_state()
        return {
            "joint_pos": state.position.copy(),
            "joint_vel": np.concatenate([state.velocity, [0.0]]),
            "joint_eff": np.concatenate([state.effort, [0.0]]),
            "gripper_pos": np.array([np.clip(state.gripper_m / self._gripper_open_m, 0.0, 1.0)]),
        }

    def get_joint_pos(self) -> np.ndarray:
        observation = self.get_observations()
        return np.concatenate([observation["joint_pos"], observation["gripper_pos"]])

    def get_health(self) -> dict[str, Any]:
        with self._lock:
            accepted_at = self._accepted_at
            compliant = self._compliant
        state = self.link.read_state()
        now = self._clock()
        return {
            "side": self.side,
            "can_interface": self.config.arms[self.side].can_interface,
            "has_target": accepted_at is not None,
            "buffered_target_age_s": None if accepted_at is None else float(now - accepted_at),
            "state_age_s": None if state is None else float(now - state.received_at),
            "compliant": compliant,
            "gripper_calibrated": True,
            "background_error": (
                None if self._background_error is None else repr(self._background_error)
            ),
            "running": self._thread is not None and self._thread.is_alive(),
        }

    # -- commands ----------------------------------------------------------

    def command_joint_state(self, joint_state: dict[str, Any]) -> dict[str, Any]:
        """Validate and buffer one target. Acceptance is not arrival."""
        target = validate_joint7_target(self.config, self.side, joint_state)
        kp = joint_state.get("kp")
        compliant = kp is not None and not np.any(np.asarray(kp, dtype=np.float64)[:ARM_DOF])
        if not compliant:
            step = np.abs(target[:ARM_DOF] - self._fresh_state().position)
            if np.any(step > MAX_TARGET_STEP_RAD):
                joint = int(step.argmax())
                raise ValueError(
                    f"joint{joint + 1} target is {step[joint]:.3f} rad from its measured "
                    f"position on {self.side!r}; targets must be interpolated"
                )
        with self._lock:
            self._target = target
            self._compliant = compliant
            self._accepted_at = self._clock()
        return {"accepted": True, "accepted_at": self._accepted_at}

    def command_joint_pos(self, joint_pos: np.ndarray) -> dict[str, Any]:
        return self.command_joint_state({"pos": joint_pos})

    def hold_step(self) -> bool:
        """One iteration of the hold loop: re-send the buffered target.

        Returns False when nothing has been commanded yet: an arm that has
        received no target is left in whatever state the vendor runtime holds.
        """
        with self._lock:
            target = None if self._target is None else self._target.copy()
            compliant = self._compliant
        if target is None:
            return False
        if compliant != self._applied_compliant:
            self.link.set_compliant(compliant)
            self._applied_compliant = compliant
        if compliant:
            return True
        self.link.send_joint_target(target[:ARM_DOF])
        self.link.send_gripper_target(float(target[ARM_DOF]) * self._gripper_open_m)
        return True

    # -- lifecycle ---------------------------------------------------------

    def stop(self) -> None:
        """Latch the measured position as a stiff target: a safe hold in place."""
        measured = self.get_joint_pos()
        with self._lock:
            self._target = measured
            self._compliant = False
            self._accepted_at = self._clock()

    def start(self) -> None:
        """Connect to the vendor runtime and run the hold loop."""
        if self._thread is not None:
            return
        self.link.connect()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=f"airbot-{self.side}", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        """Hold the buffered target, riding out transient publish failures."""
        period = 1.0 / float(self.config.controller.follower_hold_frequency_hz)
        consecutive = 0
        while not self._stop.is_set():
            try:
                self.hold_step()
            except Exception as exc:
                consecutive += 1
                self._background_error = exc
                if consecutive >= MAXIMUM_CONSECUTIVE_FAULTS:
                    self._stop.set()
                    raise
            else:
                if consecutive:
                    consecutive = 0
                    self._background_error = None
            time.sleep(period)

    def close(self) -> None:
        """Stop bridging. The vendor runtime keeps the arm powered and holding."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self.link.disconnect()


class RosAirbotLink:
    """One arm's vendor runtime, over ROS 2.

    ``rclpy`` and the vendor message packages are imported lazily, so the
    harness stays importable where ROS is not installed. Run this from the
    environment that provides them (the AIRBOT workspace).
    """

    def __init__(self, namespace: str, *, label: str) -> None:
        self.namespace = "/" + str(namespace).strip("/")
        self.label = str(label)
        self._state: AirbotState | None = None
        self._node: Any = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None

    def connect(self) -> None:
        from airbot_controller_msgs.msg import GripperControl
        from fsm_msgs.srv import SetControlMode
        from moveit_msgs.srv import ServoCommandType
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import JointState

        if not rclpy.ok():
            rclpy.init()
        self._joint_state_type, self._gripper_type = JointState, GripperControl
        self._control_mode_type = SetControlMode
        node = rclpy.create_node(f"aspire_arm_server_{self.label}", namespace=self.namespace)
        self._node = node
        self._joint_command = node.create_publisher(JointState, JOINT_COMMAND_TOPIC, 10)
        self._gripper_command = node.create_publisher(GripperControl, GRIPPER_COMMAND_TOPIC, 10)
        node.create_subscription(JointState, JOINT_STATE_TOPIC, self._on_joint_state, 10)
        self._control_mode = node.create_client(SetControlMode, CONTROL_MODE_SERVICE)
        self._command_type = node.create_client(ServoCommandType, SERVO_COMMAND_TYPE_SERVICE)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        self._thread = threading.Thread(
            target=self._executor.spin, name=f"airbot-ros-{self.label}", daemon=True
        )
        self._thread.start()

        deadline = time.monotonic() + FIRST_STATE_TIMEOUT_S
        while self._state is None:
            if time.monotonic() > deadline:
                raise RuntimeError(
                    f"no joint state on {self.namespace}/{JOINT_STATE_TOPIC}; "
                    "is the vendor fsm_node running for this arm?"
                )
            time.sleep(0.05)
        request = ServoCommandType.Request()
        request.command_type = 0  # joint commands; 1 is twist, 2 is pose
        if not self._call(self._command_type, request).success:
            raise RuntimeError(f"{self.label}: MoveIt Servo refused the joint command type")
        self.set_compliant(False)

    def _call(self, client: Any, request: Any) -> Any:
        """Call a service from outside the executor thread and wait for it."""
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
            raise RuntimeError(f"{self.label}: service {client.srv_name} is not available")
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(SERVICE_TIMEOUT_S) or future.result() is None:
            raise RuntimeError(f"{self.label}: service {client.srv_name} did not answer")
        return future.result()

    def _on_joint_state(self, message: Any) -> None:
        index = {name: i for i, name in enumerate(message.name)}
        try:
            arm = [index[name] for name in ARM_JOINT_NAMES]
            gripper = index[GRIPPER_STATE_NAME]
        except KeyError:
            return

        def channel(values: Any) -> np.ndarray:
            if len(values) != len(message.name):
                return np.zeros(ARM_DOF)
            return np.array([values[i] for i in arm], dtype=np.float64)

        self._state = AirbotState(
            position=np.array([message.position[i] for i in arm], dtype=np.float64),
            velocity=channel(message.velocity),
            effort=channel(message.effort),
            gripper_m=float(message.position[gripper]),
            received_at=time.monotonic(),
        )

    def read_state(self) -> AirbotState | None:
        return self._state

    def send_joint_target(self, positions: np.ndarray) -> None:
        message = self._joint_state_type()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = list(ARM_JOINT_NAMES)
        message.position = [float(value) for value in positions]
        self._joint_command.publish(message)

    def send_gripper_target(self, opening_m: float) -> None:
        message = self._gripper_type()
        message.stamp = self._node.get_clock().now().to_msg()
        message.name = [GRIPPER_COMMAND_NAME]
        message.pos = [float(opening_m)]
        self._gripper_command.publish(message)

    def set_compliant(self, compliant: bool) -> None:
        request = self._control_mode_type.Request()
        request.control_mode = request.GRAVITY_COMP if compliant else request.SERVO_JOINT_POS
        if not self._call(self._control_mode, request).ok:
            raise RuntimeError(f"{self.label}: the vendor FSM refused the control mode")

    def disconnect(self) -> None:
        if self._executor is not None:
            self._executor.shutdown()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._node is not None:
            self._node.destroy_node()
        self._executor = self._thread = self._node = None


__all__ = ["AirbotLink", "AirbotRobot", "AirbotState", "RosAirbotLink"]
