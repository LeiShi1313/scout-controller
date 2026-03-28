#!/usr/bin/env python3
"""
Scout Robot Controller - Control a Moorebot Scout via ROS.

Two modes:
  1. rosbridge mode (default): connects via roslibpy to rosbridge_suite on the robot
  2. direct mode: SSH into the robot and publish commands via rostopic

Usage:
    python scout_controller.py                    # interactive keyboard control
    python scout_controller.py --check            # check connectivity
    python scout_controller.py --ssh-cmd "ls /"   # run SSH command on robot
"""

import argparse
import json
import subprocess
import sys
import threading
import time

SCOUT_IP = "192.168.1.181"
ROS_MASTER_PORT = 11311
ROSBRIDGE_PORT = 9090
SSH_USER = "root"
SSH_PASS = "plt"


def check_connectivity(ip: str) -> dict:
    """Check if the robot is reachable and which services are available."""
    results = {}

    # Ping check
    ret = subprocess.run(
        ["ping", "-c", "1", "-W", "2", ip],
        capture_output=True, text=True,
    )
    results["ping"] = ret.returncode == 0

    # ROS master check (XMLRPC on 11311)
    import socket
    for name, port in [("ros_master", ROS_MASTER_PORT), ("rosbridge", ROSBRIDGE_PORT)]:
        try:
            s = socket.create_connection((ip, port), timeout=3)
            s.close()
            results[name] = True
        except (ConnectionRefusedError, TimeoutError, OSError):
            results[name] = False

    # SSH check
    try:
        ret = subprocess.run(
            ["ssh", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=3",
             f"{SSH_USER}@{ip}", "echo ok"],
            capture_output=True, text=True, timeout=10,
            input=f"{SSH_PASS}\n",
        )
        results["ssh"] = "ok" in ret.stdout
    except Exception:
        results["ssh"] = False

    return results


def ssh_command(ip: str, cmd: str) -> str:
    """Run a command on the robot via SSH."""
    try:
        ret = subprocess.run(
            ["sshpass", "-p", SSH_PASS, "ssh",
             "-o", "StrictHostKeyChecking=no", f"{SSH_USER}@{ip}", cmd],
            capture_output=True, text=True, timeout=30,
        )
        return ret.stdout + ret.stderr
    except FileNotFoundError:
        print("Install sshpass: brew install hudochenkov/sshpass/sshpass")
        sys.exit(1)


class ScoutRosbridgeController:
    """Control Scout via rosbridge (WebSocket on port 9090)."""

    def __init__(self, ip: str):
        import roslibpy
        self.ip = ip
        self.client = roslibpy.Ros(host=ip, port=ROSBRIDGE_PORT)
        self.cmd_vel = roslibpy.Topic(self.client, "/cmd_vel", "geometry_msgs/Twist")
        self.speed = 0.2
        self.turn_speed = 1.5

    def connect(self):
        print(f"Connecting to rosbridge at {self.ip}:{ROSBRIDGE_PORT}...")
        self.client.run()
        print("Connected!" if self.client.is_connected else "Connection failed!")
        return self.client.is_connected

    def disconnect(self):
        self.cmd_vel.unadvertise()
        self.client.terminate()

    def send_twist(self, linear_x=0.0, linear_y=0.0, angular_z=0.0):
        """Send a Twist message. linear_y = forward/back, linear_x = strafe, angular_z = rotate."""
        import roslibpy
        msg = roslibpy.Message({
            "linear": {"x": linear_x, "y": linear_y, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": angular_z},
        })
        self.cmd_vel.publish(msg)

    def forward(self, speed=None):
        self.send_twist(linear_y=speed or self.speed)

    def backward(self, speed=None):
        self.send_twist(linear_y=-(speed or self.speed))

    def turn_left(self, speed=None):
        self.send_twist(angular_z=speed or self.turn_speed)

    def turn_right(self, speed=None):
        self.send_twist(angular_z=-(speed or self.turn_speed))

    def strafe_left(self):
        self.send_twist(linear_x=-0.2)

    def strafe_right(self):
        self.send_twist(linear_x=0.2)

    def stop(self):
        self.send_twist()

    def call_service(self, name: str, srv_type: str, request: dict = None):
        """Call a ROS service."""
        import roslibpy
        service = roslibpy.Service(self.client, name, srv_type)
        req = roslibpy.ServiceRequest(request or {})
        result = service.call(req)
        return result

    def go_home(self):
        """Tell the robot to return to its charging station."""
        print("Sending Scout home...")
        try:
            self.call_service("/nav_low_bat", "std_srvs/Trigger")
            print("Go home command sent!")
        except Exception as e:
            print(f"Go home failed: {e}")

    def adjust_light(self, cmd: int):
        """Adjust the robot's light. 0 = decrease brightness, 1 = increase brightness."""
        try:
            self.call_service("/CoreNode/adjust_light", "roller_eye/adjust_light",
                              {"cmd": cmd})
            print(f"Light adjusted: {cmd}")
        except Exception as e:
            print(f"Light control failed: {e}")


class ScoutDirectController:
    """Control Scout by publishing rostopic commands via SSH."""

    def __init__(self, ip: str):
        self.ip = ip
        self.speed = 0.2
        self.turn_speed = 1.5

    def send_twist(self, linear_x=0.0, linear_y=0.0, angular_z=0.0):
        cmd = (
            f"rostopic pub -1 /cmd_vel geometry_msgs/Twist "
            f"'{{linear: {{x: {linear_x}, y: {linear_y}, z: 0.0}}, "
            f"angular: {{x: 0.0, y: 0.0, z: {angular_z}}}}}'"
        )
        ssh_command(self.ip, cmd)

    def forward(self, speed=None):
        self.send_twist(linear_y=speed or self.speed)

    def backward(self, speed=None):
        self.send_twist(linear_y=-(speed or self.speed))

    def turn_left(self, speed=None):
        self.send_twist(angular_z=speed or self.turn_speed)

    def turn_right(self, speed=None):
        self.send_twist(angular_z=-(speed or self.turn_speed))

    def stop(self):
        self.send_twist()

    def go_home(self):
        ssh_command(self.ip,
                    "rosservice call /nav_low_bat")

    def adjust_light(self, cmd: int):
        ssh_command(self.ip,
                    f"rosservice call /CoreNode/adjust_light '{{cmd: {cmd}}}'")


def interactive_control(controller):
    """Interactive keyboard control loop (terminal-based, no GUI needed)."""
    import tty
    import termios

    print("\n=== Scout Interactive Controller ===")
    print("  W/S     - Forward / Backward")
    print("  A/D     - Turn Left / Right")
    print("  Q/E     - Strafe Left / Right")
    print("  +/-     - Increase / Decrease speed")
    print("  H       - Go Home")
    print("  L       - Toggle Light")
    print("  Space   - Stop")
    print("  Esc/X   - Quit")
    print(f"\n  Current speed: {controller.speed}")
    print("====================================\n")

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    try:
        tty.setraw(fd)
        while True:
            ch = sys.stdin.read(1)

            if ch in ("\x1b", "x", "X"):
                controller.stop()
                print("\r\nExiting...")
                break
            elif ch in ("w", "W"):
                controller.forward()
                sys.stdout.write("\rForward          ")
            elif ch in ("s", "S"):
                controller.backward()
                sys.stdout.write("\rBackward         ")
            elif ch in ("a", "A"):
                controller.turn_left()
                sys.stdout.write("\rTurn Left        ")
            elif ch in ("d", "D"):
                controller.turn_right()
                sys.stdout.write("\rTurn Right       ")
            elif ch in ("q", "Q"):
                controller.strafe_left()
                sys.stdout.write("\rStrafe Left      ")
            elif ch in ("e", "E"):
                controller.strafe_right()
                sys.stdout.write("\rStrafe Right     ")
            elif ch == " ":
                controller.stop()
                sys.stdout.write("\rStopped          ")
            elif ch in ("h", "H"):
                controller.go_home()
                sys.stdout.write("\rGoing Home...    ")
            elif ch in ("l", "L"):
                controller.adjust_light(1)
                sys.stdout.write("\rLight toggled    ")
            elif ch == "+":
                controller.speed = min(1.0, controller.speed + 0.05)
                sys.stdout.write(f"\rSpeed: {controller.speed:.2f}     ")
            elif ch == "-":
                controller.speed = max(0.05, controller.speed - 0.05)
                sys.stdout.write(f"\rSpeed: {controller.speed:.2f}     ")
            sys.stdout.flush()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def main():
    parser = argparse.ArgumentParser(description="Moorebot Scout Controller")
    parser.add_argument("--ip", default=SCOUT_IP, help=f"Scout IP address (default: {SCOUT_IP})")
    parser.add_argument("--check", action="store_true", help="Check robot connectivity")
    parser.add_argument("--ssh-cmd", type=str, help="Run an SSH command on the robot")
    parser.add_argument("--direct", action="store_true",
                        help="Use SSH/rostopic instead of rosbridge")
    parser.add_argument("--forward", type=float, metavar="SECS",
                        help="Move forward for N seconds")
    parser.add_argument("--backward", type=float, metavar="SECS",
                        help="Move backward for N seconds")
    parser.add_argument("--left", type=float, metavar="SECS",
                        help="Turn left for N seconds")
    parser.add_argument("--right", type=float, metavar="SECS",
                        help="Turn right for N seconds")
    parser.add_argument("--home", action="store_true", help="Send Scout home")
    parser.add_argument("--speed", type=float, default=0.2, help="Movement speed (0.05-1.0)")

    args = parser.parse_args()

    if args.check:
        print(f"Checking connectivity to Scout at {args.ip}...")
        results = check_connectivity(args.ip)
        for service, status in results.items():
            icon = "OK" if status else "FAIL"
            print(f"  {service:15s} [{icon}]")

        if results.get("rosbridge"):
            print("\n  Recommendation: use rosbridge mode (default)")
        elif results.get("ssh"):
            print("\n  Recommendation: use --direct mode (SSH + rostopic)")
        elif results.get("ros_master"):
            print("\n  ROS master is reachable. Try go-scout: ./scout -h \"{args.ip}:11311\"")
        return

    if args.ssh_cmd:
        print(ssh_command(args.ip, args.ssh_cmd))
        return

    # Create controller
    if args.direct:
        ctrl = ScoutDirectController(args.ip)
    else:
        ctrl = ScoutRosbridgeController(args.ip)
        if not ctrl.connect():
            print("Rosbridge not available. Trying --direct mode...")
            ctrl = ScoutDirectController(args.ip)

    ctrl.speed = args.speed

    # One-shot commands
    if args.home:
        ctrl.go_home()
        return

    if args.forward:
        ctrl.forward()
        time.sleep(args.forward)
        ctrl.stop()
        return

    if args.backward:
        ctrl.backward()
        time.sleep(args.backward)
        ctrl.stop()
        return

    if args.left:
        ctrl.turn_left()
        time.sleep(args.left)
        ctrl.stop()
        return

    if args.right:
        ctrl.turn_right()
        time.sleep(args.right)
        ctrl.stop()
        return

    # Interactive mode
    interactive_control(ctrl)

    if hasattr(ctrl, "disconnect"):
        ctrl.disconnect()


if __name__ == "__main__":
    main()
