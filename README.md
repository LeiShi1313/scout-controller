# scout-controller

Control a [Moorebot Scout](https://www.moorebot.com/) robot from your computer via ROS.

## Features

- **Movement**: forward, backward, turn, strafe, spin
- **Camera**: capture JPEG snapshots
- **Battery**: read charging state and percentage
- **IMU**: read orientation and acceleration
- **Go Home**: send the robot back to its charging station

## Install

Download a pre-built binary from [Releases](https://github.com/LeiShi1313/scout-controller/releases), or build from source:

```bash
cd go-ctrl
go build -o scout-ctrl .
```

## Configuration

Create `~/.scout/config.json` to avoid passing `-host` every time:

```json
{
  "local": {
    "scout_ip": "<SCOUT_IP>",
    "ros_port": 11311
  },
  "tailscale": {
    "scout_ip": "<TAILSCALE_IP>",
    "my_ip": "<YOUR_TAILSCALE_IP>",
    "ros_port": 11311
  }
}
```

## Usage

```bash
# If config exists, host is auto-detected
scout-ctrl -cmd status

# Or specify host explicitly
scout-ctrl -host <SCOUT_IP>:11311 -cmd status

# Movement
scout-ctrl -cmd forward -speed 0.2 -time 2
scout-ctrl -cmd backward -speed 0.2 -time 1
scout-ctrl -cmd left -time 0.5
scout-ctrl -cmd right -time 0.5
scout-ctrl -cmd spin
scout-ctrl -cmd stop

# Sensors
scout-ctrl -cmd battery
scout-ctrl -cmd camera
scout-ctrl -cmd imu

# Navigation
scout-ctrl -cmd home

# Undock / onboard movement services
# Useful when the robot is charging and raw /cmd_vel movement is ignored.
scout-ctrl -cmd algoaction -x 0 -y 0.12 -z 0 -time 2
scout-ctrl -cmd algoroll -angle 3.1416 -speed 1.5 -timeout 12000
scout-ctrl -cmd home

# Over Tailscale (must specify local IP)
scout-ctrl -host <TAILSCALE_IP>:11311 -local <YOUR_TAILSCALE_IP> -cmd battery
```

The Scout exposes a ROS 1 master on port 11311. Find the robot's IP from your router or the Moorebot app.

## How it works

`scout-ctrl` connects directly to the Scout's ROS master using [goroslib](https://github.com/aler9/goroslib) and publishes `geometry_msgs/Twist` messages to `/cmd_vel` for movement. No rosbridge or full ROS installation needed on your machine.

### Key ROS topics

| Topic | Type | Purpose |
|-------|------|---------|
| `/cmd_vel` | `geometry_msgs/Twist` | Movement control |
| `/CoreNode/jpg` | `roller_eye/frame` | Camera JPEG frames |
| `/SensorNode/simple_battery_status` | `roller_eye/status` | Battery state + percentage |
| `/SensorNode/imu` | `sensor_msgs/Imu` | IMU data |
| `/SensorNode/tof` | `sensor_msgs/Range` | Time-of-flight distance |

### Key ROS services

| Service | Purpose |
|---------|---------|
| `/UtilNode/algo_action` | Onboard velocity action, useful for leaving the charger |
| `/UtilNode/algo_roll` | Onboard rotation by angle |
| `/nav_low_bat` | Auto-dock / return to charger |

## SSH access

Enable ROOT via the Moorebot app (tap firmware version 5 times), then SSH in:

```bash
ssh root@<SCOUT_IP>
```

## Related projects

- [Scout-open-source](https://github.com/Pilot-Labs-Dev/Scout-open-source) — Moorebot's official ROS source code
- [go-scout](https://github.com/shell-company/go-scout) — Go controller with gamepad support and video display

## License

MIT
