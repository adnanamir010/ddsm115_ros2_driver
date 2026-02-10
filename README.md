# ddsm115_ros2_driver

ROS 2 Humble `ros2_control` hardware interface for **Waveshare DDSM115 hub motors** via the **DDSM Driver HAT (A)** ESP32 JSON serial protocol.

Designed for 4WD skid-steer mobile bases using `diff_drive_controller`.

## Hardware

- **4x Waveshare DDSM115** hub motors (115 RPM rated, RS485)
- **Waveshare DDSM Driver HAT (A)** — ESP32 board that converts JSON commands over USB serial to RS485
- Tested on **Jetson AGX Orin** (Ubuntu 20.04/22.04)

## Features

- `ros2_control` `SystemInterface` plugin — works with standard ROS 2 controllers
- `diff_drive_controller` with 4-wheel skid-steer support
- Encoder position feedback via wrap detection (0-360° per revolution)
- Velocity control in speed loop mode (±200 RPM)
- ESP32 heartbeat watchdog (configurable timeout)
- Periodic temperature monitoring with over-temp warnings
- Motor error code logging
- Mock hardware mode for testing without real motors
- Configurable motor IDs, directions, and acceleration

## Prerequisites

```bash
# ROS 2 Humble
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-diff-drive-controller ros-humble-joint-state-broadcaster \
  ros-humble-xacro ros-humble-robot-state-publisher

# Serial port access
sudo usermod -aG dialout $USER
# Log out and back in for group change to take effect
```

## Build

```bash
cd ~/workspaces/ddsm115_ros2_driver
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Usage

### Test with mock hardware (no motors needed)

```bash
ros2 launch ddsm115_ros2_driver driver.launch.py use_mock_hardware:=true
```

In another terminal:
```bash
source install/setup.bash
ros2 topic pub /diff_drive_controller/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.0}}" -r 10
```

### Run with real hardware

```bash
ros2 launch ddsm115_ros2_driver driver.launch.py serial_port:=/dev/ttyACM0
```

### Verify

```bash
# Check hardware interfaces
ros2 control list_hardware_interfaces

# Watch joint states
ros2 topic echo /joint_states

# Watch odometry
ros2 topic echo /diff_drive_controller/odom
```

## Configuration

### Launch arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `serial_port` | `/dev/ttyACM0` | USB serial port for the Driver HAT |
| `use_mock_hardware` | `false` | Use mock hardware for testing |

### URDF parameters (hardware-level)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `port` | `/dev/ttyACM0` | Serial port path |
| `baudrate` | `115200` | Serial baud rate |
| `heartbeat_ms` | `2000` | ESP32 watchdog timeout (ms). -1 to disable |
| `acceleration` | `3` | Motor acceleration (0.1ms per RPM, higher = smoother) |
| `overtemp_threshold` | `80.0` | Temperature warning threshold (°C) |

### URDF parameters (per-joint)

| Parameter | Description |
|-----------|-------------|
| `motor_id` | DDSM115 motor ID (1-4) |
| `direction` | `1` or `-1` to flip rotation direction |

### Controller config (`config/controllers.yaml`)

Key parameters:
- `update_rate: 20` — Controller loop rate (Hz). Limited by serial throughput (~80ms for 4 motors).
- `wheel_separation: 0.3` — Distance between left and right wheels (meters)
- `wheel_radius: 0.0575` — DDSM115 wheel radius (meters)
- `cmd_vel_timeout: 0.5` — Stop if no velocity command for 500ms

## Motor ID Setup

Each DDSM115 motor must have a unique ID (1-4). To set motor IDs:

1. Connect **only one motor** to the Driver HAT
2. Power on
3. Send ID change command: `{"T":10011,"id":1}` (for motor 1)
4. Power cycle and repeat for each motor

## ESP32 JSON Protocol

The Driver HAT ESP32 accepts newline-terminated JSON commands at 115200 baud:

| Command | Format | Purpose |
|---------|--------|---------|
| Set type | `{"T":11002,"type":115}` | Initialize for DDSM115 (once per power cycle) |
| Speed | `{"T":10010,"id":1,"cmd":50,"act":3}` | Set speed (RPM) with acceleration |
| Stop | `{"T":10000,"id":1}` | Stop motor |
| Mode | `{"T":10012,"id":1,"mode":2}` | Set speed loop mode |
| Heartbeat | `{"T":11001,"time":2000}` | Watchdog timeout (ms) |
| Info | `{"T":10032,"id":1}` | Query temperature |

Speed command response:
```json
{"T":20010,"id":1,"typ":115,"mode":2,"tor":-150,"spd":50,"pos":16384,"err":0}
```

## Troubleshooting

**Serial port permission denied:**
```bash
sudo usermod -aG dialout $USER
# Then log out and back in
```

**No response from motors:**
- Check USB connection and `ls /dev/ttyACM*`
- Verify motor IDs are set (1-4)
- Ensure motors are powered (18V DC)
- Check `dmesg` for USB disconnect events

**Motors don't spin:**
- Verify `ros2 control list_hardware_interfaces` shows `velocity` command interfaces
- Check controller is active: `ros2 control list_controllers`
- Verify cmd_vel is being published: `ros2 topic hz /diff_drive_controller/cmd_vel`

## License

MIT License. See [LICENSE](LICENSE).
