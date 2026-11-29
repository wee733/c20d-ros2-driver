# C20D ROS 2 Driver

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Humble%20%7C%20Lyrical-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![CI](https://github.com/wee733/c20d-ros2-driver/actions/workflows/ci.yml/badge.svg)](https://github.com/wee733/c20d-ros2-driver/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

**English** | [简体中文](README.zh-CN.md)

A standalone **C++17 ROS 2 serial driver** for the **Xianfei (先飞) C-20D horizontal two-axis gimbal**, implementing the vendor XF(A5) binary protocol with a clean ROS 2 control/telemetry API, Python client helper, hardware probe tool, and an optional local Web control panel.

## Highlights

- **Clean API-First Design**: Dedicated ROS 2 topics for LOCK attitude, FPV mount-relative angle, angular rate, proportional rate, and device commands—plus a ready-to-use Python client ([examples/c20d_client.py](examples/c20d_client.py)).
- **Hardware-Safe Serial Loop**: Exclusive serial port locking, CRC framing/resync, automatic reconnect on stale feedback, velocity command timeout zeroing, and diagnostics counters.
- **Full 100 Hz Telemetry**: Publishes attitude, relative angles, camera angular rates, motor/hardware fault flags, raw 26-byte frames, and optional `sensor_msgs/JointState`.
- **Zero-Dependency Core + Optional Web Panel**: The core `c20d_driver` package builds with standard `colcon`; the local browser panel lives in `extras/web_panel/` as an optional add-on.

## Architecture

```mermaid
flowchart LR
    Client["ROS 2 Nodes / Python Client"]
    Panel["Optional Web Panel<br/>(extras/web_panel)"]
    Driver["c20d_driver (C++17)<br/>100 Hz Serial Loop + CRC + Watchdog"]
    Gimbal["Xianfei C-20D Gimbal<br/>(3.3V TTL UART · 115200 8N1)"]

    Client -->|"attitude / relative_angle / rate<br/>device_command"| Driver
    Panel -.->|"ROS 2 API"| Driver
    Driver <-->|"40B cmd / 26B feedback"| Gimbal
    Driver -->|"state (~100 Hz)<br/>joint_states / diagnostics"| Client
```

## Supported Platforms

| OS | ROS 2 | Architecture | Hardware |
| --- | --- | --- | --- |
| Ubuntu 24.04 | Jazzy | `aarch64` / `x86_64` | Xianfei C-20D (horizontal 2-axis) |
| Ubuntu 22.04 / 26.04 | Humble / Lyrical | `x86_64` | Protocol & pseudo-terminal verified |

See [docs/protocol.md](docs/protocol.md) for wire protocol details and [docs/validation.md](docs/validation.md) for hardware test records.

## Quick Start

### 1. Hardware wiring

> [!WARNING]
> Use **3.3 V TTL, 115200 baud, 8N1, no flow control** (cross TX/RX and share GND). Never connect RS-232 voltage levels directly to the gimbal TTL port.

Grant serial port access if needed and use a stable device symlink (`/dev/serial/by-id/...`) for USB-TTL adapters:

```bash
sudo usermod -aG dialout "$USER"   # re-login to take effect
ls -l /dev/serial/by-id/
```

### 2. Build and launch

```bash
git clone https://github.com/wee733/c20d-ros2-driver.git
cd c20d-ros2-driver
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths c20d_driver --ignore-src -r -y
colcon build --packages-select c20d_driver
source install/setup.bash

PORT=/dev/ttyUSB0   # or /dev/serial/by-id/...
ros2 run c20d_driver c20d_probe "$PORT"
ros2 launch c20d_driver c20d.launch.xml port:="$PORT"
```

### 3. Verify telemetry & Python API

In a second sourced terminal:

```bash
ros2 topic echo /c20d_driver/state --qos-reliability best_effort --once
python3 examples/c20d_client.py
```

The [Python client](examples/c20d_client.py) provides `read_state()`, `set_attitude(roll_deg, pitch_deg)`, `set_relative_angle(...)`, `set_angular_rate(roll_deg_s, pitch_deg_s)`, `center()`, and `look_down()`.

## ROS 2 API

All relative names are under `/c20d_driver/`. Custom messages live in `c20d_driver/msg`.

> [!NOTE]
> **Units & Sign Convention**: Custom control/state fields use **degrees** (`_deg`) and **degrees/s** (`_deg_s`), with **pitch up = positive, pitch down = negative**. Standard `joint_states` uses radians. Convert explicitly before mixing with ROS REP-103 conventions.

### Topics & Services

| Name | Type | Direction & Behavior |
| --- | --- | --- |
| `command/attitude` | `AttitudeCommand` | In · LOCK stabilized roll/pitch (°) |
| `command/relative_angle` | `RelativeAngleCommand` | In · FPV mount-relative roll/pitch (°), sensitivity `-16..15`, one-shot center flags |
| `command/angular_rate` | `AngularRateCommand` | In · LOCK roll/pitch rate (°/s); auto-zeroes on `command_timeout` |
| `command/proportional_rate` | `ProportionalRateCommand` | In (optional) · Base °/s scaled by FOV/zoom |
| `carrier` | `CarrierData` | In (optional) · Carrier RPY (°) and earth NEU acceleration (m/s²) |
| `camera` | `CameraData` | In (optional) · Vertical FOV (°), zoom (×), target offsets (°) |
| `state` | `GimbalState` | Out (~100 Hz) · Converted RPY, rates, raw 26-byte reply, temperature, faults, command status |
| `joint_states` | `sensor_msgs/msg/JointState` | Out (optional) · Roll/pitch joint positions (rad) |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Out (1 Hz) · Serial link health, CRC error and rejection counters |
| `device_command` | `c20d_driver/srv/DeviceCommand` | Service · `1` gyro cal, `2/3` motors on/off, `4` manual hold, `5/6` point/track |
| `/gimbal_teleop/cmd` | `geometry_msgs/msg/Twist` | In (optional) · Relay input (`angular.x/y` in °/s) when `teleop_enabled:=true` |

**QoS**: Motion inputs use `Reliable / Volatile / KeepLast(1)` with `command_timeout` lifespan; feedback topics use `SensorDataQoS` (`BestEffort`, depth 5); diagnostics use `Reliable` depth 10.

### Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `port`, `frame_id` | `/dev/ttyUSB0`, `c20d_head_up` | Serial device path and feedback TF frame ID |
| `update_rate` | `100` Hz | Serial polling/control loop frequency (`50–150` Hz) |
| `feedback_timeout`, `command_timeout`, `auxiliary_timeout` | `0.5` s | Serial reconnect timeout, velocity zeroing timeout, auxiliary data expiry |
| `max_rate` | `28.65` °/s | Per-axis angular velocity limit |
| `roll_limit`, `pitch_limit` | `60°`, `120°` | Absolute target angle limits |
| `control_enabled` | `true` | Enable motion and device commands (`false` for read-only telemetry) |
| `publish_joint_states`, `enable_auxiliary_interfaces` | `false` | Enable optional `joint_states` output and `carrier`/`camera` inputs |
| `teleop_enabled` *(launch)* | `false` | Start the optional Twist teleop relay node |

## Optional Web Control Panel

With the driver running in a sourced workspace:

```bash
python3 extras/web_panel/scripts/ui_control_server.py --params-file c20d_driver/config/c20d.yaml
# Open http://localhost:19291/ (override port with --port)
```

## Testing

```bash
source install/setup.bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --packages-select c20d_driver
colcon test-result --verbose
ROS_DOMAIN_ID=93 python3 -m unittest discover -s extras/web_panel/tests -v
node --test extras/web_panel/tests/test_ui_control.mjs
```

## License

Distributed under the [MIT License](LICENSE).
