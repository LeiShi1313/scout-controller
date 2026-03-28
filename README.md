# scout-controller

Control a [Moorebot Scout](https://www.moorebot.com/) robot from your computer via ROS.

## Features

- **Movement**: forward, backward, turn, strafe, spin
- **Camera**: capture JPEG snapshots
- **Battery**: read charging state and percentage
- **Go Home**: send the robot back to its charging station
- **Sensors**: IMU, ToF, light (via ROS topics)

## Install

Download a pre-built binary from [Releases](https://github.com/LeiShi1313/scout-controller/releases), or build from source:

```bash
cd go-ctrl
go build -o scout-ctrl .
```

## Usage

```bash
# Check connection
scout-ctrl -host <SCOUT_IP>:11311 -cmd status

# Movement
scout-ctrl -host <SCOUT_IP>:11311 -cmd forward -speed 0.2 -time 2
scout-ctrl -host <SCOUT_IP>:11311 -cmd backward -speed 0.2 -time 1
scout-ctrl -host <SCOUT_IP>:11311 -cmd left -time 0.5
scout-ctrl -host <SCOUT_IP>:11311 -cmd right -time 0.5
scout-ctrl -host <SCOUT_IP>:11311 -cmd spin
scout-ctrl -host <SCOUT_IP>:11311 -cmd stop

# Sensors
scout-ctrl -host <SCOUT_IP>:11311 -cmd battery
scout-ctrl -host <SCOUT_IP>:11311 -cmd camera

# Navigation
scout-ctrl -host <SCOUT_IP>:11311 -cmd home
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
