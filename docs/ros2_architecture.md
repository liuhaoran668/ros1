# LinkerHand ROS2 架构设计文档

> 本文档描述将 `linkerhand-python-sdk` 转换为 ROS2 架构的技术方案。

---

## 1. 设计目标

- **复用现有 SDK**：不重写 CAN 协议与解析逻辑，在其上构建 ROS2 Driver 层
- **标准接口**：使用 `sensor_msgs/JointState` 作为主要接口
- **最小自定义**：仅为力传感器数据创建自定义消息
- **用户友好**：简洁的启动方式和清晰的话题命名

---

## 2. 现有 SDK 模块分析

### 2.1 代码结构

```
src/linkerhand/
├── comm/can/
│   └── can.py              # CAN 通信分发器
├── hand/l6/
│   ├── l6.py               # L6 手主入口
│   ├── angle.py            # 角度控制/感知
│   ├── torque.py           # 力矩控制/感知
│   ├── speed.py            # 速度控制
│   └── force_sensor.py     # 力传感器 (72字节/手指)
├── queue/
│   └── iterable_queue.py   # 可迭代队列
└── exceptions.py           # 异常定义
```

### 2.2 核心模块功能

| 模块 | CAN 命令 | 功能 | 数据格式 |
|------|---------|------|---------|
| `AngleManager` | 0x01 | 关节角度控制/读取 | 6 × uint8 (0-255) |
| `TorqueManager` | 0x02 | 关节力矩控制/读取 | 6 × uint8 (0-255) |
| `SpeedManager` | 0x05 | 电机速度控制 | 6 × uint8 (0-255) |
| `ForceSensorManager` | 0xB1-0xB5 | 力传感器读取 | 5指 × 72 bytes |

### 2.3 左右手区分

- **左手 (left)**：arbitration_id = `0x28`
- **右手 (right)**：arbitration_id = `0x27`

---

## 3. ROS2 架构设计

### 3.1 分层架构

```
┌─────────────────────────────────────────────────────────┐
│                    ROS2 应用层                           │
│         (MoveIt / 遥操作 / 自定义控制节点)                │
└─────────────────────────────────────────────────────────┘
                           │
                           ▼
┌─────────────────────────────────────────────────────────┐
│              linkerhand_driver (rclpy)                  │
│                                                         │
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────────┐ │
│  │ JointState  │  │ JointState  │  │ Force72 Topics  │ │
│  │  /command   │  │/joint_states│  │ (5 fingers)     │ │
│  └──────┬──────┘  └──────┬──────┘  └────────┬────────┘ │
│         │                │                   │          │
│         ▼                ▼                   ▼          │
│  ┌─────────────────────────────────────────────────┐   │
│  │           linkerhand_l6_driver_node             │   │
│  │  • ROS2 Timer 调度请求                           │   │
│  │  • 读取 SDK cache 发布状态                       │   │
│  │  • 订阅命令并下发控制                            │   │
│  └─────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────┘
                           │
                           ▼
┌─────────────────────────────────────────────────────────┐
│              linkerhand Python SDK (现有)               │
│                                                         │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌────────┐  │
│  │  L6 类   │  │ Angle    │  │ Torque   │  │ Force  │  │
│  │ (入口)   │  │ Manager  │  │ Manager  │  │ Sensor │  │
│  └────┬─────┘  └────┬─────┘  └────┬─────┘  └───┬────┘  │
│       │             │             │             │       │
│       └─────────────┴─────────────┴─────────────┘       │
│                           │                             │
│                           ▼                             │
│              ┌─────────────────────────┐               │
│              │   CANMessageDispatcher  │               │
│              │   (python-can Bus)      │               │
│              └─────────────────────────┘               │
└─────────────────────────────────────────────────────────┘
                           │
                           ▼
┌─────────────────────────────────────────────────────────┐
│                  SocketCAN / CAN 硬件                    │
└─────────────────────────────────────────────────────────┘
```

### 3.2 ROS2 包组织

```
ros2_ws/src/
├── linkerhand_msgs/           # 接口定义包 (ament_cmake)
│   ├── msg/
│   │   └── Force72.msg        # 力传感器消息 (唯一自定义)
│   ├── CMakeLists.txt
│   └── package.xml
│
├── linkerhand_driver/         # 驱动节点包 (ament_python)
│   ├── linkerhand_driver/
│   │   ├── __init__.py
│   │   └── linkerhand_l6_driver_node.py
│   ├── launch/
│   │   └── l6_driver.launch.py
│   ├── resource/
│   │   └── linkerhand_driver
│   ├── setup.py
│   ├── setup.cfg
│   └── package.xml
│
└── linkerhand_bringup/        # 启动配置包 (ament_cmake)
    ├── launch/
    │   ├── left_hand.launch.py
    │   ├── right_hand.launch.py
    │   └── dual_hands.launch.py
    ├── config/
    │   ├── left.yaml
    │   └── right.yaml
    ├── CMakeLists.txt
    └── package.xml
```

---

## 4. 接口定义

### 4.1 话题 (Topics)

#### 关节状态发布 (输出)

| 话题名 | 消息类型 | 频率 | 说明 |
|-------|---------|------|------|
| `/<ns>/joint_states` | `sensor_msgs/JointState` | 50-100Hz | 关节角度、力矩 |
| `/<ns>/force_sensor/thumb` | `linkerhand_msgs/Force72` | 10-50Hz | 拇指力传感器 |
| `/<ns>/force_sensor/index` | `linkerhand_msgs/Force72` | 10-50Hz | 食指力传感器 |
| `/<ns>/force_sensor/middle` | `linkerhand_msgs/Force72` | 10-50Hz | 中指力传感器 |
| `/<ns>/force_sensor/ring` | `linkerhand_msgs/Force72` | 10-50Hz | 无名指力传感器 |
| `/<ns>/force_sensor/pinky` | `linkerhand_msgs/Force72` | 10-50Hz | 小指力传感器 |

> `<ns>` 命名空间建议：`/linkerhand/left` 或 `/linkerhand/right`

#### 关节命令订阅 (输入)

| 话题名 | 消息类型 | 说明 |
|-------|---------|------|
| `/<ns>/command` | `sensor_msgs/JointState` | 关节控制命令 |

**命令字段映射**：
- `position[]` → `AngleManager.set_angles()`
- `effort[]` → `TorqueManager.set_torques()`
- `velocity[]` → `SpeedManager.set_speeds()`

### 4.2 服务 (Services)

| 服务名 | 类型 | 说明 |
|-------|------|------|
| `/<ns>/enable` | `std_srvs/SetBool` | 启用/禁用控制命令下发 |
| `/<ns>/reset` | `std_srvs/Trigger` | 重置驱动（重建连接） |

### 4.3 参数 (Parameters)

| 参数名 | 类型 | 默认值 | 说明 |
|-------|------|-------|------|
| `side` | string | `"left"` | 左手/右手 (`left`/`right`) |
| `interface_name` | string | `"can0"` | CAN 接口名 |
| `interface_type` | string | `"socketcan"` | CAN 接口类型 |
| `joint_names` | string[] | 见下 | 6 个关节名称 |
| `state_publish_rate` | double | `50.0` | 状态发布频率 (Hz) |
| `force_publish_rate` | double | `20.0` | 力传感器发布频率 (Hz) |
| `enabled` | bool | `true` | 是否允许控制命令 |

**默认关节名称**：
```yaml
joint_names:
  - thumb_flexion
  - thumb_abduction
  - index_flexion
  - middle_flexion
  - ring_flexion
  - pinky_flexion
```

### 4.4 自定义消息定义

**`linkerhand_msgs/msg/Force72.msg`**：
```
# 单指力传感器数据 (72 字节)
std_msgs/Header header
uint8[72] data
```

---

## 5. 文件变更清单

### 5.1 保留复用 (无需修改)

| 文件 | 说明 |
|------|------|
| `src/linkerhand/comm/can/can.py` | CAN 通信分发器 |
| `src/linkerhand/hand/l6/l6.py` | L6 主入口类 |
| `src/linkerhand/hand/l6/speed.py` | 速度控制 |
| `src/linkerhand/queue/iterable_queue.py` | 可迭代队列 |
| `src/linkerhand/exceptions.py` | 异常定义 |

### 5.2 建议修改 (最小增强)

| 文件 | 修改内容 | 原因 |
|------|---------|------|
| `src/linkerhand/hand/l6/angle.py` | 新增 `request_sense()` 公开方法 | 让 ROS2 timer 调度请求 |
| `src/linkerhand/hand/l6/torque.py` | 新增 `request_sense()` 公开方法 | 让 ROS2 timer 调度请求 |
| `src/linkerhand/hand/l6/force_sensor.py` | 新增 `request()` 公开方法 | 让 ROS2 timer 调度请求 |

**修改示例 (`angle.py`)**：
```python
# 新增公开方法（在 AngleManager 类中）
def request_sense(self) -> None:
    """Send angle sensing request (for external scheduling)."""
    self._send_sense_request()
```

### 5.3 需要新增

| 路径 | 类型 | 说明 |
|------|------|------|
| `ros2_ws/src/linkerhand_msgs/` | 包 | 消息定义包 |
| `ros2_ws/src/linkerhand_msgs/msg/Force72.msg` | 文件 | 力传感器消息 |
| `ros2_ws/src/linkerhand_driver/` | 包 | 驱动节点包 |
| `ros2_ws/src/linkerhand_driver/linkerhand_driver/linkerhand_l6_driver_node.py` | 文件 | 主节点 |
| `ros2_ws/src/linkerhand_bringup/` | 包 | 启动配置包 |
| `ros2_ws/src/linkerhand_bringup/config/left.yaml` | 文件 | 左手参数 |
| `ros2_ws/src/linkerhand_bringup/config/right.yaml` | 文件 | 右手参数 |
| `ros2_ws/src/linkerhand_bringup/launch/*.launch.py` | 文件 | 启动文件 |
| `docs/ros2_architecture.md` | 文件 | 本文档 |

---

## 6. 实施步骤

### Phase 0: 环境准备

1. **确认 Python 版本兼容性**
   - 当前 SDK 要求 `Python >= 3.13`
   - ROS2 Jazzy 默认 Python 3.12
   - **决策**：将 `requires-python` 下调至 `>=3.12` 或使用 ROS2 Rolling

2. **系统 CAN 配置**
   ```bash
   # 配置 SocketCAN 接口
   sudo ip link set can0 type can bitrate 1000000
   sudo ip link set can0 up
   ```

### Phase 1: 最小可用闭环

1. 创建 `linkerhand_msgs` 包，定义 `Force72.msg`
2. 创建 `linkerhand_driver` 包，实现基础节点：
   - 创建 `L6` 实例
   - Timer 周期请求角度/力矩/力传感器
   - 发布 `joint_states` 和力传感器话题
   - 订阅 `command` 并下发控制
3. 创建 `linkerhand_bringup` 包，提供 launch 和参数文件

### Phase 2: 健壮性增强

1. 添加 `enable/reset` 服务
2. 实现重复数据抑制（按时间戳判断）
3. 添加错误处理和日志
4. 优化线程模型（使用 ROS2 timer 替代 SDK streaming）

### Phase 3: 可选扩展

1. 添加 `linkerhand_description` 包（URDF/可视化）
2. 集成 `ros2_control` 硬件接口
3. 添加 `diagnostic_msgs` 状态诊断

---

## 7. 用户使用示例

### 7.1 启动单手

```bash
# 启动左手
ros2 launch linkerhand_bringup left_hand.launch.py

# 启动右手
ros2 launch linkerhand_bringup right_hand.launch.py

# 自定义参数启动
ros2 launch linkerhand_driver l6_driver.launch.py \
    side:=left \
    interface_name:=can0
```

### 7.2 查看状态

```bash
# 查看关节状态
ros2 topic echo /linkerhand/left/joint_states

# 查看力传感器
ros2 topic echo /linkerhand/left/force_sensor/thumb
```

### 7.3 发送命令

```bash
# 设置关节角度 (6个关节，值域 0-255)
ros2 topic pub /linkerhand/left/command sensor_msgs/JointState \
    "{position: [100, 100, 100, 100, 100, 100]}"

# 设置速度
ros2 topic pub /linkerhand/left/command sensor_msgs/JointState \
    "{velocity: [50, 50, 50, 50, 50, 50]}"
```

### 7.4 Python 代码示例

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class HandController(Node):
    def __init__(self):
        super().__init__('hand_controller')

        # 订阅状态
        self.state_sub = self.create_subscription(
            JointState,
            '/linkerhand/left/joint_states',
            self.state_callback,
            10
        )

        # 发布命令
        self.cmd_pub = self.create_publisher(
            JointState,
            '/linkerhand/left/command',
            10
        )

    def state_callback(self, msg):
        self.get_logger().info(f'Angles: {msg.position}')

    def set_angles(self, angles):
        msg = JointState()
        msg.position = [float(a) for a in angles]
        self.cmd_pub.publish(msg)

def main():
    rclpy.init()
    node = HandController()
    node.set_angles([100, 100, 100, 100, 100, 100])
    rclpy.spin(node)
    rclpy.shutdown()
```

---

## 8. 风险与对策

| 风险 | 影响 | 对策 |
|------|------|------|
| Python 版本不兼容 | SDK 无法在 ROS2 环境运行 | 下调 `requires-python` 或使用 ROS2 Rolling |
| 线程过多 | 资源占用高，生命周期难控 | 使用 ROS2 timer 替代 SDK streaming |
| 单位语义混淆 | 用户误解 position/effort 含义 | 文档明确说明值域 0-255，提供转换参数 |
| CAN 通信故障 | 节点卡死或崩溃 | 实现 reset 服务，添加超时处理 |

---

## 9. 附录

### A. JointState 字段语义

| 字段 | SDK 映射 | 值域 | 说明 |
|------|---------|------|------|
| `position` | `AngleManager` | 0-255 | 关节角度 (raw) |
| `velocity` | `SpeedManager` | 0-255 | 电机速度 (raw) |
| `effort` | `TorqueManager` | 0-255 | 关节力矩 (raw) |

### B. 力传感器命令前缀

| 手指 | 命令前缀 |
|------|---------|
| Thumb | 0xB1 |
| Index | 0xB2 |
| Middle | 0xB3 |
| Ring | 0xB4 |
| Pinky | 0xB5 |

### C. CAN Arbitration ID

| 手 | Arbitration ID |
|----|----------------|
| Left | 0x28 |
| Right | 0x27 |
