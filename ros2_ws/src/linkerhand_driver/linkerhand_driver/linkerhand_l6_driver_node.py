"""LinkerHand L6 ROS2 驱动节点。

该节点复用现有 linkerhand Python SDK，通过 ROS2 标准接口暴露：
- sensor_msgs/JointState：关节角度(position) 与力矩(effort)
- linkerhand_msgs/Force72：单指 72 字节力传感器原始数据

命名空间建议：/linkerhand/left 或 /linkerhand/right
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

from linkerhand_msgs.msg import Force72

try:
    from linkerhand.hand.l6.l6 import L6
except ModuleNotFoundError as exc:  # pragma: no cover
    raise ModuleNotFoundError(
        "无法导入 linkerhand SDK。请通过以下任一方式确保可导入：\n"
        "1) 在 ROS2 环境中安装 linkerhand（例如：pip install -e .）\n"
        "2) 设置 PYTHONPATH 指向本仓库的 src/ 目录\n"
    ) from exc


DEFAULT_JOINT_NAMES = [
    "thumb_flexion",
    "thumb_abduction",
    "index_flexion",
    "middle_flexion",
    "ring_flexion",
    "pinky_flexion",
]

FINGER_NAMES = ["thumb", "index", "middle", "ring", "pinky"]


@dataclass
class _ForcePublishState:
    last_timestamp: float | None = None


class LinkerHandL6DriverNode(Node):
    """LinkerHand L6 驱动节点（基于 rclpy）。"""

    def __init__(self) -> None:
        super().__init__("linkerhand_l6_driver")

        self.declare_parameter("side", "left")
        self.declare_parameter("interface_name", "can0")
        self.declare_parameter("interface_type", "socketcan")
        self.declare_parameter("joint_names", DEFAULT_JOINT_NAMES)
        self.declare_parameter("state_publish_rate", 50.0)
        self.declare_parameter("force_publish_rate", 20.0)
        self.declare_parameter("enabled", True)

        self._side = str(self.get_parameter("side").value)
        self._interface_name = str(self.get_parameter("interface_name").value)
        self._interface_type = str(self.get_parameter("interface_type").value)

        joint_names = list(self.get_parameter("joint_names").value)
        if len(joint_names) != 6:
            self.get_logger().warning(
                "参数 joint_names 长度不是 6，将回退为默认关节名称。"
            )
            joint_names = list(DEFAULT_JOINT_NAMES)
        self._joint_names = joint_names

        self._enabled = bool(self.get_parameter("enabled").value)

        self._hand: L6 | None = None
        self._connect()

        self._joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self._force_pubs = {
            finger: self.create_publisher(Force72, f"force_sensor/{finger}", 10)
            for finger in FINGER_NAMES
        }

        self._cmd_sub = self.create_subscription(
            JointState, "command", self._on_command, 10
        )

        self._enable_srv = self.create_service(SetBool, "enable", self._on_enable)
        self._reset_srv = self.create_service(Trigger, "reset", self._on_reset)

        self._force_pub_state: dict[str, _ForcePublishState] = {
            finger: _ForcePublishState() for finger in FINGER_NAMES
        }
        self._last_joint_stamp: tuple[float | None, float | None] = (None, None)

        state_rate = float(self.get_parameter("state_publish_rate").value)
        force_rate = float(self.get_parameter("force_publish_rate").value)

        self._state_timer = None
        self._force_timer = None

        if state_rate > 0:
            self._state_timer = self.create_timer(1.0 / state_rate, self._on_state_tick)
        else:
            self.get_logger().warning("state_publish_rate <= 0，已禁用关节状态定时器。")

        if force_rate > 0:
            self._force_timer = self.create_timer(1.0 / force_rate, self._on_force_tick)
        else:
            self.get_logger().warning("force_publish_rate <= 0，已禁用力传感器定时器。")

        self.get_logger().info(
            f"LinkerHand L6 driver started: side={self._side}, "
            f"interface={self._interface_type}:{self._interface_name}, "
            f"enabled={self._enabled}"
        )

    def destroy_node(self) -> bool:
        self._disconnect()
        return super().destroy_node()

    def _connect(self) -> None:
        if self._side not in ("left", "right"):
            self.get_logger().warning("参数 side 非法，将使用 left。")
            self._side = "left"

        try:
            self._hand = L6(
                side=self._side,
                interface_name=self._interface_name,
                interface_type=self._interface_type,
            )
        except Exception as exc:
            self._hand = None
            self.get_logger().error(f"创建 L6 实例失败：{exc}")

    def _disconnect(self) -> None:
        if self._hand is None:
            return
        try:
            self._hand.close()
        except Exception as exc:
            self.get_logger().warning(f"关闭 L6 实例失败：{exc}")
        finally:
            self._hand = None

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self._enabled = bool(request.data)
        response.success = True
        response.message = "enabled" if self._enabled else "disabled"
        return response

    def _on_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        _ = request
        self.get_logger().info("收到 reset 请求，正在重建连接...")
        self._disconnect()
        self._connect()

        for state in self._force_pub_state.values():
            state.last_timestamp = None
        self._last_joint_stamp = (None, None)

        response.success = self._hand is not None
        response.message = "reset ok" if response.success else "reset failed"
        return response

    def _on_state_tick(self) -> None:
        if self._hand is None:
            return

        try:
            self._hand.angle.request_sense()
            self._hand.torque.request_sense()
        except Exception as exc:
            self.get_logger().warning(f"发送状态请求失败：{exc}")
            return

        angles = self._hand.angle.get_current_angles()
        torques = self._hand.torque.get_current_torques()

        angle_stamp = angles[1] if angles else None
        torque_stamp = torques[1] if torques else None
        if (angle_stamp, torque_stamp) == self._last_joint_stamp:
            return
        self._last_joint_stamp = (angle_stamp, torque_stamp)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._joint_names)

        if angles and len(angles[0]) == 6:
            msg.position = [float(v) for v in angles[0]]
        else:
            msg.position = [math.nan] * 6

        if torques and len(torques[0]) == 6:
            msg.effort = [float(v) for v in torques[0]]
        else:
            msg.effort = [math.nan] * 6

        self._joint_pub.publish(msg)

    def _on_force_tick(self) -> None:
        if self._hand is None:
            return

        try:
            self._hand.force_sensor.request_all()
        except Exception as exc:
            self.get_logger().warning(f"发送力传感器请求失败：{exc}")
            return

        all_latest = self._hand.force_sensor.get_latest_data()
        for finger in FINGER_NAMES:
            data = all_latest.get(finger)
            if data is None:
                continue

            state = self._force_pub_state[finger]
            if state.last_timestamp == data.timestamp:
                continue
            state.last_timestamp = data.timestamp

            msg = Force72()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = finger
            msg.data = list(data.values)
            self._force_pubs[finger].publish(msg)

    def _on_command(self, msg: JointState) -> None:
        if not self._enabled:
            return
        if self._hand is None:
            return

        try:
            if msg.position:
                angles = self._resolve_joint_array(msg.name, msg.position)
                if angles is not None:
                    self._hand.angle.set_angles(angles)
            if msg.effort:
                torques = self._resolve_joint_array(msg.name, msg.effort)
                if torques is not None:
                    self._hand.torque.set_torques(torques)
            if msg.velocity:
                speeds = self._resolve_joint_array(msg.name, msg.velocity)
                if speeds is not None:
                    self._hand.speed.set_speeds(speeds)
        except Exception as exc:
            self.get_logger().warning(f"下发控制命令失败：{exc}")

    def _resolve_joint_array(self, names: list[str], values: list[float]) -> list[int] | None:
        """将 JointState 数组解析为 SDK 需要的 6 个 uint8（0-255）。"""
        if len(values) != 6:
            self.get_logger().warning("命令数组长度不是 6，已忽略。")
            return None

        resolved: list[float]
        if len(names) == 6 and set(names) == set(self._joint_names):
            mapping = {n: float(v) for n, v in zip(names, values, strict=False)}
            resolved = [mapping[n] for n in self._joint_names]
        else:
            resolved = [float(v) for v in values]

        ints: list[int] = []
        for v in resolved:
            if not math.isfinite(v):
                self.get_logger().warning("命令包含 NaN/Inf，已忽略。")
                return None
            i = int(round(v))
            if not 0 <= i <= 255:
                self.get_logger().warning(f"命令值 {i} 超出范围 [0, 255]，已忽略。")
                return None
            ints.append(i)

        return ints


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LinkerHandL6DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
