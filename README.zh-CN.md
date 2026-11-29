# C20D ROS 2 串口驱动

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Humble%20%7C%20Lyrical-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![CI](https://github.com/wee733/c20d-ros2-driver/actions/workflows/ci.yml/badge.svg)](https://github.com/wee733/c20d-ros2-driver/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

[English](README.md) | **简体中文**

先飞（Xianfei）**C-20D 卧式两轴云台**的独立 **C++17 ROS 2 串口驱动**，完整实现厂家《云台私有协议-XF(A5)V1.0.4》40 字节控制帧与 26 字节反馈帧，提供清晰的标准 ROS 2 API、Python 客户端封装、串口探测工具及可选的本地 Web 控制面板。

## 核心特性

- **API 优先设计**：按模式拆分为清晰的 ROS 2 话题与服务（LOCK 姿态角、FPV 相对角、角速度、比例角速度、设备控制），附带开箱即用的 Python 客户端（[examples/c20d_client.py](examples/c20d_client.py)）。
- **高可靠串口状态机**：独占串口锁、CRC 校验与流同步、超时自动重连、速度指令超时安全归零、断线不重放旧指令。
- **100 Hz 完整反馈**：同帧发布相机姿态角、相对角、角速度、硬件错误/电机状态、原始 26 字节报文与可选 `JointState`。
- **轻量无冗余依赖**：核心 `c20d_driver` 仅依赖标准 ROS 2 组件；浏览器控制面板位于 `extras/web_panel/`，按需启用。

## 系统架构

```mermaid
flowchart LR
    Client["ROS 2 节点 / Python 客户端"]
    Panel["可选 Web 控制面板<br/>(extras/web_panel)"]
    Driver["c20d_driver (C++17)<br/>100 Hz 串口循环 + CRC + 超时保护"]
    Gimbal["先飞 C-20D 云台<br/>(3.3V TTL UART · 115200 8N1)"]

    Client -->|"attitude / relative_angle / rate<br/>device_command"| Driver
    Panel -.->|"ROS 2 API"| Driver
    Driver <-->|"40B 控制帧 / 26B 反馈帧"| Gimbal
    Driver -->|"state (~100 Hz)<br/>joint_states / diagnostics"| Client
```

## 快速开始

### 1. 硬件接线与串口权限

> [!WARNING]
> 串口采用 **3.3 V TTL、115200、8N1、无流控**（TX/RX 交叉、共地），**严禁将 RS-232 电平直接接入 TTL 接口**。USB 转串口建议使用 `/dev/serial/by-id/...` 稳定路径。

```bash
sudo usermod -aG dialout "$USER"   # 重新登录后生效
ls -l /dev/serial/by-id/
```

### 2. 编译与启动

```bash
git clone https://github.com/wee733/c20d-ros2-driver.git
cd c20d-ros2-driver
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths c20d_driver --ignore-src -r -y
colcon build --packages-select c20d_driver
source install/setup.bash

PORT=/dev/ttyUSB0   # 按实际串口修改
ros2 run c20d_driver c20d_probe "$PORT"
ros2 launch c20d_driver c20d.launch.xml port:="$PORT"
```

### 3. 读取状态与调用 Python API

另开终端并 `source install/setup.bash`：

```bash
ros2 topic echo /c20d_driver/state --qos-reliability best_effort --once
python3 examples/c20d_client.py
```

[Python 客户端](examples/c20d_client.py) 封装了 `read_state()`、`set_attitude(roll_deg, pitch_deg)`、`set_relative_angle(...)`、`set_angular_rate(roll_deg_s, pitch_deg_s)`、`center()` 与 `look_down()`。

## ROS 2 API

> [!NOTE]
> **单位与方向约定**：自定义控制与反馈角度均采用 **度（`_deg`）** 与 **度/秒（`_deg_s`）**，俯仰统一为 **抬头正、低头负**；标准 `joint_states` 为弧度。与 ROS REP-103 坐标系混用前请显式转换。

| 话题 / 服务（相对 `/c20d_driver/`） | 类型 | 说明 |
| --- | --- | --- |
| `command/attitude` | `AttitudeCommand` | 输入 · LOCK 增稳横滚/俯仰姿态角（°） |
| `command/relative_angle` | `RelativeAngleCommand` | 输入 · FPV 相对安装位横滚/俯仰角（°），灵敏度 `-16..15`，支持单次回中标志 |
| `command/angular_rate` | `AngularRateCommand` | 输入 · LOCK 横滚/俯仰角速度（°/s），超时自动归零 |
| `command/proportional_rate` | `ProportionalRateCommand` | 输入（可选）· 结合 FOV/倍率的比例角速度 |
| `carrier` / `camera` | `CarrierData` / `CameraData` | 输入（可选）· 载体惯导与相机视场/跟踪偏移 |
| `state` | `GimbalState` | 输出（~100 Hz）· 姿态角、相对角、角速度、温度、故障码与原始报文 |
| `joint_states` | `sensor_msgs/msg/JointState` | 输出（可选）· 横滚/俯仰关节角（rad） |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 输出（1 Hz）· 链路状态、CRC 错误与拒收计数 |
| `device_command` | `c20d_driver/srv/DeviceCommand` | 服务 · `1` 陀螺校准、`2/3` 电机启停、`4` 手动保持、`5/6` 点动/跟踪 |
| `/gimbal_teleop/cmd` | `geometry_msgs/msg/Twist` | 输入（可选）· `teleop_enabled:=true` 时启用，`angular.x/y` 单位为 °/s |

详细协议定义与实机验证记录见 [docs/protocol.md](docs/protocol.md) 与 [docs/validation.md](docs/validation.md)。

## 可选 Web 控制面板

驱动运行后，在同一 workspace 环境下启动：

```bash
python3 extras/web_panel/scripts/ui_control_server.py --params-file c20d_driver/config/c20d.yaml
# 浏览器打开 http://localhost:19291/（可用 --port 指定端口）
```

## 测试

```bash
source install/setup.bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --packages-select c20d_driver
colcon test-result --verbose
ROS_DOMAIN_ID=93 python3 -m unittest discover -s extras/web_panel/tests -v
node --test extras/web_panel/tests/test_ui_control.mjs
```

## 许可

采用 [MIT 许可证](LICENSE)。
