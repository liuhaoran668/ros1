# Linkerhand ROS2 Integration Design

## Overview

为 Linkerhand 机械手 Python SDK 添加 ROS2 封装层，使其可在 ROS2 生态中使用，支持与机械臂、视觉等系统协同工作。

## Key Decisions

| Decision | Choice |
|----------|--------|
| Communication | Topic（标准 ROS2 消息） |
| Joint Messages | `sensor_msgs/JointState` |
| Force Sensor | Custom `linkerhand_msgs/ForceSensor`（扁平化数组） |
| Node Architecture | 单节点 + 命名空间区分（左右手独立进程） |
| Package Structure | 双包（`linkerhand_msgs` + `linkerhand_ros`） |
| Parameters | 基础参数配置（side, can_interface, publish_rate 等） |
| Code Organization | Monorepo（SDK + ROS2 在同一仓库） |
| Multi-model Support | 分离读写 Topic + 能力声明 |

## Directory Structure

```
linkerhand/                          # 项目根目录
├── src/linkerhand/                  # Python SDK 核心（现有代码）
│   ├── __init__.py
│   ├── exceptions.py
│   ├── comm/can/
│   ├── hand/l6/
│   └── queue/
├── ros2/                            # ROS2 封装层（新增）
│   ├── linkerhand_msgs/             # 消息定义包 (ament_cmake)
│   │   ├── msg/
│   │   │   ├── ForceSensor.msg
│   │   │   └── Capabilities.msg
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── linkerhand_ros/              # 节点实现包 (ament_python)
│       ├── linkerhand_ros/
│       │   ├── __init__.py
│       │   └── linkerhand_node.py
│       ├── launch/
│       │   ├── linkerhand.launch.py
│       │   └── dual_hand.launch.py
│       ├── config/
│       │   └── default.yaml
│       ├── setup.py
│       └── package.xml
├── pyproject.toml                   # SDK 打包配置（现有）
└── README.md
```

### Dependency Graph

```
用户代码 ──Topic──► linkerhand_ros ──Python import──► linkerhand SDK ──CAN──► 硬件
                         │
                         └── 依赖 linkerhand_msgs（消息定义）
```

## Topic Interface Design

### State Topics (Published by Node, Created Based on Capabilities)

| Topic | Message Type | Description |
|-------|-------------|-------------|
| `~/state/angles` | `sensor_msgs/JointState` | position 字段填充角度 |
| `~/state/speeds` | `sensor_msgs/JointState` | velocity 字段填充速度 |
| `~/state/torques` | `sensor_msgs/JointState` | effort 字段填充扭矩 |
| `~/state/force_sensor` | `linkerhand_msgs/ForceSensor` | 五指力传感器 |

### Command Topics (Subscribed by Node, Created Based on Capabilities)

| Topic | Message Type | Description |
|-------|-------------|-------------|
| `~/command/angles` | `sensor_msgs/JointState` | position → set_angles() |
| `~/command/speeds` | `sensor_msgs/JointState` | velocity → set_speeds() |
| `~/command/torques` | `sensor_msgs/JointState` | effort → set_torques() |

### Meta Topics

| Topic | Message Type | Description |
|-------|-------------|-------------|
| `~/capabilities` | `linkerhand_msgs/Capabilities` | 能力声明（latched，启动时发布） |

### Namespace Examples

```bash
# Left Hand L6 (full capabilities)
/linkerhand_left/state/angles
/linkerhand_left/state/speeds
/linkerhand_left/state/torques
/linkerhand_left/state/force_sensor
/linkerhand_left/command/angles
/linkerhand_left/command/speeds
/linkerhand_left/command/torques
/linkerhand_left/capabilities

# Right Hand Future Model X (angle control + speed read-only)
/linkerhand_right/state/angles
/linkerhand_right/state/speeds
/linkerhand_right/command/angles
/linkerhand_right/capabilities
```

## Message Definitions

### ForceSensor.msg

```
std_msgs/Header header
float32[72] thumb
float32[72] index_finger
float32[72] middle_finger
float32[72] ring_finger
float32[72] pinky
```

### Capabilities.msg

```
string model_name
bool angle_read
bool angle_write
bool speed_read
bool speed_write
bool torque_read
bool torque_write
bool force_sensor
string[] joint_names
```

## Node Architecture

### LinkerhandNode Class

```
LinkerhandNode (rclpy.Node)
│
├── Parameters
│   ├── side: str              # "left" / "right"
│   ├── can_interface: str     # "can0"
│   ├── publish_rate: float    # State publish rate (Hz)
│   ├── force_sensor_rate: float  # Force sensor rate (Hz)
│   ├── force_sensor_enabled: bool
│   └── model: str             # "L6" (reserved for extension)
│
├── SDK Instance
│   └── L6(side, interface_name)
│
├── Publishers (dynamically created based on capabilities)
│   ├── pub_angles: Publisher<JointState>
│   ├── pub_speeds: Publisher<JointState>
│   ├── pub_torques: Publisher<JointState>
│   ├── pub_force_sensor: Publisher<ForceSensor>
│   └── pub_capabilities: Publisher<Capabilities>
│
├── Subscribers (dynamically created based on capabilities)
│   ├── sub_cmd_angles: Subscription<JointState>
│   ├── sub_cmd_speeds: Subscription<JointState>
│   └── sub_cmd_torques: Subscription<JointState>
│
└── Timers
    ├── state_timer         # Periodic joint state publishing
    └── force_sensor_timer  # Periodic force sensor publishing
```

### Core Flow

```
Startup → Read params → Create SDK instance → Query capabilities
       → Dynamically create Topics → Publish capabilities → Start timers

State publish loop:
  timer → SDK.angle.get_current_angles() → fill JointState → publish
          SDK.speed (if supported)
          SDK.torque (if supported)

Command callback:
  receive command/angles → validate → SDK.angle.set_angles()
                        → on error: log warning
```

### Capability Registry (Extensible)

```python
HAND_CAPABILITIES = {
    "L6": {
        "angle_read": True, "angle_write": True,
        "speed_read": True, "speed_write": True,
        "torque_read": True, "torque_write": True,
        "force_sensor": True,
    },
    "X1": {
        "angle_read": True, "angle_write": True,
        "speed_read": True, "speed_write": False,
        "torque_read": False, "torque_write": False,
        "force_sensor": False,
    },
}
```

## Configuration

### Default YAML

```yaml
# config/default.yaml
linkerhand_node:
  ros__parameters:
    side: "left"
    model: "L6"
    can_interface: "can0"
    publish_rate: 100.0
    force_sensor_rate: 50.0
    force_sensor_enabled: true
    joint_names:
      - thumb
      - index
      - middle
      - ring
      - pinky
      - thumb_rotation
```

### Launch Examples

```bash
# Single hand
ros2 launch linkerhand_ros linkerhand.launch.py side:=left can_interface:=can0

# Dual hands
ros2 launch linkerhand_ros dual_hand.launch.py \
    left_can_interface:=can0 right_can_interface:=can1

# With custom config
ros2 launch linkerhand_ros linkerhand.launch.py \
    config_file:=/path/to/custom.yaml
```

## Error Handling

| Scenario | Strategy |
|----------|----------|
| CAN bus connection failure | Node exits with error log on startup |
| CAN communication interruption | Log WARN, stop publishing state, auto-reconnect |
| Command data validation failure | Log WARN, discard command, do not forward to SDK |
| Unsupported command | Topic not created, user cannot send (prevented at root) |
| SDK exception | Catch and convert to ROS2 log, node does not crash |

## User Usage Examples

### CLI

```bash
# Build
cd ~/ros2_ws
ln -s /path/to/linkerhand/ros2/linkerhand_msgs src/
ln -s /path/to/linkerhand/ros2/linkerhand_ros src/
pip install -e /path/to/linkerhand
colcon build --packages-select linkerhand_msgs linkerhand_ros

# Launch
ros2 launch linkerhand_ros linkerhand.launch.py side:=left can_interface:=can0

# Check capabilities
ros2 topic echo /linkerhand_left/capabilities --once

# Monitor angles
ros2 topic echo /linkerhand_left/state/angles

# Send angle command
ros2 topic pub /linkerhand_left/command/angles sensor_msgs/JointState \
  "{position: [10, 20, 30, 40, 50, 60]}"

# Record bag
ros2 bag record /linkerhand_left/state/angles /linkerhand_left/state/force_sensor
```

### Python

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class MyAlgorithm(Node):
    def __init__(self):
        super().__init__('my_algorithm')
        self.sub = self.create_subscription(
            JointState, '/linkerhand_left/state/angles',
            self.on_angles, 10)
        self.pub = self.create_publisher(
            JointState, '/linkerhand_left/command/angles', 10)

    def on_angles(self, msg):
        target = JointState()
        target.position = [v + 1.0 for v in msg.position]
        self.pub.publish(target)
```
