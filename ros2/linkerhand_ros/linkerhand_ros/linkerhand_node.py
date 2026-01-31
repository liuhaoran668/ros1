from __future__ import annotations

import math
import time

import rclpy
from linkerhand import L6
from linkerhand.exceptions import LinkerHandError, TimeoutError, ValidationError
from linkerhand.hand.l6.force_sensor import AllFingersData
from linkerhand_msgs.msg import Capabilities, ForceSensor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState


HAND_CAPABILITIES: dict[str, dict[str, bool]] = {
    "L6": {
        "angle_read": True,
        "angle_write": True,
        "speed_read": False,  # SDK has no speed readback API, only set_speeds()
        "speed_write": True,
        "torque_read": True,
        "torque_write": True,
        "force_sensor": True,
    },
}


class LinkerhandNode(Node):
    def __init__(self) -> None:
        super().__init__("linkerhand_node")

        self.declare_parameter("side", "left")
        self.declare_parameter("model", "L6")
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("publish_rate", 100.0)
        self.declare_parameter("force_sensor_rate", 50.0)
        self.declare_parameter("force_sensor_enabled", True)
        self.declare_parameter(
            "joint_names",
            ["thumb", "index", "middle", "ring", "pinky", "thumb_rotation"],
        )

        self._side = str(self.get_parameter("side").value)
        self._model = str(self.get_parameter("model").value)
        self._can_interface = str(self.get_parameter("can_interface").value)
        self._publish_rate = float(self.get_parameter("publish_rate").value)
        self._force_sensor_rate = float(self.get_parameter("force_sensor_rate").value)
        self._force_sensor_enabled = bool(self.get_parameter("force_sensor_enabled").value)
        self._joint_names = [str(v) for v in self.get_parameter("joint_names").value]

        self._warn_last_time: dict[str, float] = {}

        self._validate_parameters()

        self._capability = HAND_CAPABILITIES[self._model]
        self._warn_if_namespace_mismatch()

        try:
            self._hand = L6(side=self._side, interface_name=self._can_interface)
        except Exception as exc:
            self.get_logger().error(
                f"Failed to initialize Linkerhand SDK (side={self._side}, "
                f"can_interface={self._can_interface}): {exc}"
            )
            raise

        # Best-effort, low-latency state QoS (sensor-like stream).
        self._state_qos = qos_profile_sensor_data

        # Reliable command QoS.
        self._command_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._pub_angles: rclpy.publisher.Publisher | None = None
        self._pub_torques: rclpy.publisher.Publisher | None = None
        self._pub_force_sensor: rclpy.publisher.Publisher | None = None
        self._pub_capabilities: rclpy.publisher.Publisher | None = None

        self._sub_cmd_angles: rclpy.subscription.Subscription | None = None
        self._sub_cmd_speeds: rclpy.subscription.Subscription | None = None
        self._sub_cmd_torques: rclpy.subscription.Subscription | None = None

        self._create_io()
        self._publish_capabilities()
        self._start_timers()

    def destroy_node(self) -> bool:
        try:
            self._hand.close()
        except Exception as exc:
            self.get_logger().warn(f"Failed to close Linkerhand SDK cleanly: {exc}")
        return super().destroy_node()

    def _validate_parameters(self) -> None:
        if self._side not in {"left", "right"}:
            raise ValueError("Parameter 'side' must be 'left' or 'right'.")

        if self._model not in HAND_CAPABILITIES:
            raise ValueError(
                f"Unsupported model '{self._model}'. Supported: {sorted(HAND_CAPABILITIES)}"
            )

        if len(self._joint_names) != 6:
            raise ValueError(
                f"Parameter 'joint_names' must contain 6 names for model {self._model}, "
                f"got {len(self._joint_names)}."
            )

        if self._publish_rate <= 0.0:
            raise ValueError("Parameter 'publish_rate' must be positive.")

        if self._force_sensor_rate <= 0.0:
            raise ValueError("Parameter 'force_sensor_rate' must be positive.")

        if self._force_sensor_rate > self._publish_rate:
            self.get_logger().warn(
                "force_sensor_rate is higher than publish_rate; force sensor polling may "
                "impact overall timing depending on hardware latency."
            )

    def _create_io(self) -> None:
        if self._capability["angle_read"]:
            self._pub_angles = self.create_publisher(
                JointState, "state/angles", self._state_qos
            )
            self._start_angle_streaming()

        if self._capability["torque_read"]:
            self._pub_torques = self.create_publisher(
                JointState, "state/torques", self._state_qos
            )
            self._start_torque_streaming()

        if self._capability["force_sensor"] and self._force_sensor_enabled:
            self._pub_force_sensor = self.create_publisher(
                ForceSensor, "state/force_sensor", self._state_qos
            )

        if self._capability["angle_write"]:
            self._sub_cmd_angles = self.create_subscription(
                JointState,
                "command/angles",
                self._on_command_angles,
                self._command_qos,
            )

        if self._capability["speed_write"]:
            self._sub_cmd_speeds = self.create_subscription(
                JointState,
                "command/speeds",
                self._on_command_speeds,
                self._command_qos,
            )

        if self._capability["torque_write"]:
            self._sub_cmd_torques = self.create_subscription(
                JointState,
                "command/torques",
                self._on_command_torques,
                self._command_qos,
            )

    def _warn_if_namespace_mismatch(self) -> None:
        expected = f"/linkerhand_{self._side}"
        actual = self.get_namespace()
        if actual != expected:
            self.get_logger().warn(
                f"Node namespace is '{actual}', expected '{expected}' for side='{self._side}'. "
                "Launch via linkerhand_ros/linkerhand.launch.py is recommended."
            )

    def _publish_capabilities(self) -> None:
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub_capabilities = self.create_publisher(Capabilities, "capabilities", qos)

        msg = Capabilities()
        msg.model_name = self._model
        msg.angle_read = self._capability["angle_read"]
        msg.angle_write = self._capability["angle_write"]
        msg.speed_read = self._capability["speed_read"]
        msg.speed_write = self._capability["speed_write"]
        msg.torque_read = self._capability["torque_read"]
        msg.torque_write = self._capability["torque_write"]
        msg.force_sensor = self._capability["force_sensor"] and self._force_sensor_enabled
        msg.joint_names = list(self._joint_names)
        self._pub_capabilities.publish(msg)

    def _start_timers(self) -> None:
        self._state_callback_group = MutuallyExclusiveCallbackGroup()
        self._force_sensor_callback_group = MutuallyExclusiveCallbackGroup()

        self._state_timer = self.create_timer(
            1.0 / self._publish_rate,
            self._publish_state,
            callback_group=self._state_callback_group,
        )

        if self._capability["force_sensor"] and self._force_sensor_enabled:
            self._force_sensor_timer = self.create_timer(
                1.0 / self._force_sensor_rate,
                self._publish_force_sensor,
                callback_group=self._force_sensor_callback_group,
            )

    def _start_angle_streaming(self) -> None:
        interval_ms = 1000.0 / self._publish_rate
        try:
            self._hand.angle.stream(interval_ms=interval_ms, maxsize=1)
        except Exception as exc:
            self.get_logger().warn(f"Failed to start angle streaming: {exc}")

    def _start_torque_streaming(self) -> None:
        interval_ms = 1000.0 / self._publish_rate
        try:
            self._hand.torque.stream(interval_ms=interval_ms, maxsize=1)
        except Exception as exc:
            self.get_logger().warn(f"Failed to start torque streaming: {exc}")

    def _publish_state(self) -> None:
        now_msg = self.get_clock().now().to_msg()

        if self._pub_angles is not None:
            try:
                data = self._hand.angle.get_current_angles()
                if data is not None:
                    angles, _ts = data
                    msg = JointState()
                    msg.header.stamp = now_msg
                    msg.name = list(self._joint_names)
                    msg.position = [float(v) for v in angles]
                    self._pub_angles.publish(msg)
            except Exception as exc:
                self._warn_throttle("angles_read", f"Failed to read angles: {exc}")

        if self._pub_torques is not None:
            try:
                data = self._hand.torque.get_current_torques()
                if data is not None:
                    torques, _ts = data
                    msg = JointState()
                    msg.header.stamp = now_msg
                    msg.name = list(self._joint_names)
                    msg.effort = [float(v) for v in torques]
                    self._pub_torques.publish(msg)
            except Exception as exc:
                self._warn_throttle("torques_read", f"Failed to read torques: {exc}")

    def _publish_force_sensor(self) -> None:
        if self._pub_force_sensor is None:
            return

        try:
            all_data = self._hand.force_sensor.get_data_blocking(timeout_ms=500)
        except TimeoutError as exc:
            self._warn_throttle("force_sensor_timeout", f"Force sensor timeout: {exc}")
            return
        except Exception as exc:
            self._warn_throttle("force_sensor_error", f"Force sensor read failed: {exc}")
            return

        msg = ForceSensor()
        msg.header.stamp = self.get_clock().now().to_msg()
        self._fill_force_sensor_msg(msg, all_data)
        self._pub_force_sensor.publish(msg)

    def _fill_force_sensor_msg(self, msg: ForceSensor, data: AllFingersData) -> None:
        msg.thumb = self._to_float32_array_72(data.thumb.values)
        msg.index_finger = self._to_float32_array_72(data.index.values)
        msg.middle_finger = self._to_float32_array_72(data.middle.values)
        msg.ring_finger = self._to_float32_array_72(data.ring.values)
        msg.pinky = self._to_float32_array_72(data.pinky.values)

    @staticmethod
    def _to_float32_array_72(values: tuple) -> list[float]:
        if len(values) != 72:
            raise ValueError(f"Expected 72 values, got {len(values)}")
        return [float(v) for v in values]

    def _on_command_angles(self, msg: JointState) -> None:
        try:
            angles = self._validate_command_array("angles", msg.position)
            self._hand.angle.set_angles(angles)
        except ValidationError as exc:
            self._warn_throttle("cmd_angles_validation", f"Invalid angle command: {exc}")
        except LinkerHandError as exc:
            self._warn_throttle("cmd_angles_sdk", f"Angle command failed: {exc}")
        except Exception as exc:
            self._warn_throttle("cmd_angles_error", f"Angle command error: {exc}")

    def _on_command_speeds(self, msg: JointState) -> None:
        try:
            speeds = self._validate_command_array("speeds", msg.velocity)
            self._hand.speed.set_speeds(speeds)
            self._last_commanded_speeds = tuple(float(v) for v in speeds)
        except ValidationError as exc:
            self._warn_throttle("cmd_speeds_validation", f"Invalid speed command: {exc}")
        except LinkerHandError as exc:
            self._warn_throttle("cmd_speeds_sdk", f"Speed command failed: {exc}")
        except Exception as exc:
            self._warn_throttle("cmd_speeds_error", f"Speed command error: {exc}")

    def _on_command_torques(self, msg: JointState) -> None:
        try:
            torques = self._validate_command_array("torques", msg.effort)
            self._hand.torque.set_torques(torques)
        except ValidationError as exc:
            self._warn_throttle("cmd_torques_validation", f"Invalid torque command: {exc}")
        except LinkerHandError as exc:
            self._warn_throttle("cmd_torques_sdk", f"Torque command failed: {exc}")
        except Exception as exc:
            self._warn_throttle("cmd_torques_error", f"Torque command error: {exc}")

    def _validate_command_array(self, name: str, values: list[float]) -> tuple[int, ...]:
        if len(values) != len(self._joint_names):
            raise ValidationError(
                f"Expected {len(self._joint_names)} values for {name}, got {len(values)}"
            )

        validated: list[int] = []
        for idx, v in enumerate(values):
            if not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValidationError(f"{name}[{idx}] must be a finite number, got {v!r}")

            fv = float(v)
            if not fv.is_integer():
                raise ValidationError(f"{name}[{idx}] must be an integer value, got {fv}")

            iv = int(fv)
            if not 0 <= iv <= 255:
                raise ValidationError(f"{name}[{idx}] out of range [0, 255]: {iv}")
            validated.append(iv)

        return tuple(validated)

    def _warn_throttle(self, key: str, message: str, period_sec: float = 5.0) -> None:
        now = time.monotonic()
        last = self._warn_last_time.get(key)
        if last is not None and (now - last) < period_sec:
            return
        self._warn_last_time[key] = now
        self.get_logger().warn(message)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: LinkerhandNode | None = None
    try:
        node = LinkerhandNode()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
