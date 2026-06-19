package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"log"
	"os"
	"os/user"
	"path/filepath"
	"time"

	"github.com/aler9/goroslib"
	"github.com/aler9/goroslib/pkg/msg"
	"github.com/aler9/goroslib/pkg/msgs/geometry_msgs"
	"github.com/aler9/goroslib/pkg/msgs/nav_msgs"
	"github.com/aler9/goroslib/pkg/msgs/sensor_msgs"
	"github.com/aler9/goroslib/pkg/msgs/std_msgs"
)

// Frame matches roller_eye/frame message
type Frame struct {
	msg.Package     `ros:"roller_eye"`
	msg.Definitions `ros:"int8 VIDEO_STREAM_H264=0,int8 VIDEO_STREAM_JPG=1,int8 AUDIO_STREAM_AAC=2"`
	Seq             uint32
	Stamp           uint64
	Session         uint32
	Type            int8
	Oseq            uint32
	Par1            int32
	Par2            int32
	Par3            int32
	Par4            int32
	Data            []uint8
}

// Status matches roller_eye/status
type Status struct {
	msg.Package     `ros:"roller_eye"`
	msg.Definitions `ros:"int8 PROCESS_OK=0,int8 PROCESS_ERROR=-1,int8 OBJ_DETECT_CHARGE=1,int8 RECORD_START=1,int8 RECORD_STOP=2,int8 RECORD_ERROR=3,int8 P2P_AV_PLAYING=1,int8 P2P_AV_STOP=2,int8 P2P_AV_ERROR=3,int8 WIFI_MODE_AP=0,int8 WIFI_MODE_STA=1,int8 WIFI_STATUS_DISCONNECT=0,int8 WIFI_STATUS_CONNECTED=1,int8 WIFI_STATUS_CONNECTING=2,int8 WIFI_STATUS_WRONG_KEY=3,int8 WIFI_STATUS_CONN_FAIL=4,int8 WIFI_STATUS_STOP=5,int8 BACK_UP_DETECT=1,int8 BACK_UP_ALIGN=2,int8 BACK_UP_BACK=3,int8 BACK_UP_SUCCESS=4,int8 BACK_UP_FAIL=5,int8 BACK_UP_INACTIVE=6,int8 BACK_UP_CANCEL=7,int8 BACK_UP_REDETECT=8,int8 BATTERY_CHARGING=0,int8 BATTERY_UNCHARGE=1,int8 BATTERY_FULL=2,int8 BATTERY_UNKOWN=3"`
	Status          []int32
}

type EmptyReq struct {
	msg.Package `ros:"roller_eye"`
}

type EmptyRes struct {
	msg.Package `ros:"roller_eye"`
}

type EmptySrv struct {
	msg.Package `ros:"roller_eye"`
	EmptyReq
	EmptyRes
}

type AlgoMoveReq struct {
	msg.Package `ros:"roller_eye"`
	XDistance   float32 `rosname:"xDistance"`
	YDistance   float32 `rosname:"yDistance"`
	Speed       float32 `rosname:"speed"`
}

type AlgoMoveRes struct {
	msg.Package `ros:"roller_eye"`
	Ret         int32 `rosname:"ret"`
}

type AlgoMoveSrv struct {
	msg.Package `ros:"roller_eye"`
	AlgoMoveReq
	AlgoMoveRes
}

type AlgoRollReq struct {
	msg.Package  `ros:"roller_eye"`
	Angle        float32 `rosname:"angle"`
	RotatedSpeed float32 `rosname:"rotatedSpeed"`
	Timeout      int32   `rosname:"timeout"`
	Error        float32 `rosname:"error"`
}

type AlgoRollRes struct {
	msg.Package `ros:"roller_eye"`
	Ret         int32 `rosname:"ret"`
}

type AlgoRollSrv struct {
	msg.Package `ros:"roller_eye"`
	AlgoRollReq
	AlgoRollRes
}

type AlgoActionReq struct {
	msg.Package  `ros:"roller_eye"`
	XSpeed       float32 `rosname:"xSpeed"`
	YSpeed       float32 `rosname:"ySpeed"`
	RotatedSpeed float32 `rosname:"rotatedSpeed"`
	Time         int32   `rosname:"time"`
}

type AlgoActionRes struct {
	msg.Package `ros:"roller_eye"`
	Ret         int32 `rosname:"ret"`
}

type AlgoActionSrv struct {
	msg.Package `ros:"roller_eye"`
	AlgoActionReq
	AlgoActionRes
}

type scoutConfig struct {
	Local struct {
		ScoutIP string `json:"scout_ip"`
		ROSPort int    `json:"ros_port"`
	} `json:"local"`
	Tailscale struct {
		ScoutIP string `json:"scout_ip"`
		MyIP    string `json:"my_ip"`
		ROSPort int    `json:"ros_port"`
	} `json:"tailscale"`
}

func loadConfig() *scoutConfig {
	u, err := user.Current()
	if err != nil {
		return nil
	}
	data, err := os.ReadFile(filepath.Join(u.HomeDir, ".scout", "config.json"))
	if err != nil {
		return nil
	}
	var cfg scoutConfig
	if json.Unmarshal(data, &cfg) != nil {
		return nil
	}
	return &cfg
}

func defaultHost() string {
	if cfg := loadConfig(); cfg != nil && cfg.Local.ScoutIP != "" {
		port := cfg.Local.ROSPort
		if port == 0 {
			port = 11311
		}
		return fmt.Sprintf("%s:%d", cfg.Local.ScoutIP, port)
	}
	return ""
}

var (
	flagHost    = flag.String("host", defaultHost(), "ROS master address (ip:port)")
	flagLocal   = flag.String("local", "", "Local IP address (required for Tailscale, auto-detect for LAN)")
	flagCmd     = flag.String("cmd", "status", "Command: status, forward, backward, left, right, stop, spin, battery, camera, imu, odom, home, algoaction, algomove, algoroll, navcancel")
	flagSpeed   = flag.Float64("speed", 0.2, "Movement speed (0.0-1.0)")
	flagTime    = flag.Float64("time", 1.0, "Duration in seconds for movement commands")
	flagTopic   = flag.String("topic", "/cmd_vel", "Movement topic: /cmd_vel or /cmd_vel_force")
	flagValue   = flag.Int("value", 1, "Integer value for std_msgs commands")
	flagX       = flag.Float64("x", 0, "Raw linear.x for -cmd raw")
	flagY       = flag.Float64("y", 0, "Raw linear.y for -cmd raw")
	flagZ       = flag.Float64("z", 0, "Raw angular.z for -cmd raw")
	flagAngle   = flag.Float64("angle", 0, "Angle in radians for -cmd algoroll")
	flagError   = flag.Float64("error", 0.052333, "Allowed angle error in radians for -cmd algoroll")
	flagTimeout = flag.Int("timeout", 10000, "Timeout in milliseconds for -cmd algoroll")
)

func main() {
	flag.Parse()

	if *flagHost == "" {
		fmt.Println("No host specified and ~/.scout/config.json not found.")
		fmt.Println("Usage: scout-ctrl -host <SCOUT_IP>:11311 -cmd <command>")
		fmt.Println("\nOr create ~/.scout/config.json with your Scout's IP.")
		os.Exit(1)
	}

	fmt.Printf("Connecting to Scout ROS master at %s...\n", *flagHost)

	conf := goroslib.NodeConf{
		Name:          fmt.Sprintf("scout_ctrl_%d", os.Getpid()),
		MasterAddress: *flagHost,
	}
	if *flagLocal != "" {
		conf.Host = *flagLocal
	}

	n, err := goroslib.NewNode(conf)
	if err != nil {
		log.Fatalf("Failed to connect: %v", err)
	}
	defer n.Close()
	fmt.Println("Connected to ROS master!")

	switch *flagCmd {
	case "status":
		showStatus(n)
	case "forward":
		move(n, *flagTopic, 0, *flagSpeed, 0, *flagTime)
	case "backward":
		move(n, *flagTopic, 0, -*flagSpeed, 0, *flagTime)
	case "left":
		move(n, *flagTopic, 0, 0, 1.5, *flagTime)
	case "right":
		move(n, *flagTopic, 0, 0, -1.5, *flagTime)
	case "spin":
		move(n, *flagTopic, 0, 0, 3.0, 2.0)
	case "stop":
		move(n, *flagTopic, 0, 0, 0, 0.5)
	case "raw":
		move(n, *flagTopic, *flagX, *flagY, *flagZ, *flagTime)
	case "int8":
		publishInt8(n, *flagTopic, int8(*flagValue), *flagTime)
	case "int32sub":
		getInt32(n, *flagTopic, *flagTime)
	case "rollerstatus":
		getRollerStatus(n, *flagTopic, *flagTime)
	case "battery":
		getBattery(n)
	case "camera":
		getSnapshot(n)
	case "imu":
		getIMU(n)
	case "odom":
		getOdometry(n, *flagTopic, *flagTime)
	case "algoaction":
		callAlgoAction(n, float32(*flagX), float32(*flagY), float32(*flagZ), int32(*flagTime*1000))
	case "algomove":
		callAlgoMove(n, float32(*flagX), float32(*flagY), float32(*flagSpeed))
	case "algoroll":
		callAlgoRoll(n, float32(*flagAngle), float32(*flagSpeed), int32(*flagTimeout), float32(*flagError))
	case "navcancel":
		serviceName := *flagTopic
		if serviceName == "/cmd_vel" {
			serviceName = "/NavPathNode/nav_cancel"
		}
		callEmptyService(n, serviceName, &EmptySrv{})
	case "home":
		goHome(n)
	default:
		fmt.Printf("Unknown command: %s\n", *flagCmd)
		flag.Usage()
		os.Exit(1)
	}
}

func showStatus(n *goroslib.Node) {
	nodes, err := n.MasterGetNodes()
	if err != nil {
		log.Printf("Could not get nodes: %v", err)
	} else {
		fmt.Println("\n=== Active ROS Nodes ===")
		for name := range nodes {
			fmt.Printf("  %s\n", name)
		}
	}

	topics, err := n.MasterGetTopics()
	if err != nil {
		log.Printf("Could not get topics: %v", err)
	} else {
		fmt.Printf("\n=== Topics (%d) ===\n", len(topics))
		for name, topic := range topics {
			fmt.Printf("  %-45s %s\n", name, topic.Type)
		}
	}
	fmt.Println("\nScout is online and responsive!")
}

func move(n *goroslib.Node, topic string, linearX, linearY, angularZ, duration float64) {
	pub, err := goroslib.NewPublisher(goroslib.PublisherConf{
		Node:  n,
		Topic: topic,
		Msg:   &geometry_msgs.Twist{},
		Latch: true,
	})
	if err != nil {
		log.Fatalf("Failed to create publisher: %v", err)
	}
	defer pub.Close()

	twist := &geometry_msgs.Twist{
		Linear: geometry_msgs.Vector3{
			X: linearX,
			Y: linearY,
		},
		Angular: geometry_msgs.Vector3{
			Z: angularZ,
		},
	}

	fmt.Printf("Moving on %s: linear=(%.2f, %.2f) angular=%.2f for %.1fs\n",
		topic, linearX, linearY, angularZ, duration)

	time.Sleep(300 * time.Millisecond)
	publishRepeated(pub, twist, duration)

	stopTwist := &geometry_msgs.Twist{}
	publishRepeated(pub, stopTwist, 0.5)
	fmt.Println("Stopped.")
}

func publishRepeated(pub *goroslib.Publisher, twist *geometry_msgs.Twist, duration float64) {
	deadline := time.Now().Add(time.Duration(duration*1000) * time.Millisecond)
	for !time.Now().After(deadline) {
		pub.Write(twist)
		time.Sleep(100 * time.Millisecond)
	}
	pub.Write(twist)
}

func publishInt8(n *goroslib.Node, topic string, value int8, duration float64) {
	pub, err := goroslib.NewPublisher(goroslib.PublisherConf{
		Node:  n,
		Topic: topic,
		Msg:   &std_msgs.Int8{},
		Latch: true,
	})
	if err != nil {
		log.Fatalf("Failed to create publisher: %v", err)
	}
	defer pub.Close()

	msg := &std_msgs.Int8{Data: value}
	fmt.Printf("Publishing int8 on %s: %d for %.1fs\n", topic, value, duration)
	time.Sleep(300 * time.Millisecond)
	deadline := time.Now().Add(time.Duration(duration*1000) * time.Millisecond)
	for !time.Now().After(deadline) {
		pub.Write(msg)
		time.Sleep(100 * time.Millisecond)
	}
	pub.Write(msg)
	fmt.Println("Published.")
}

func getInt32(n *goroslib.Node, topic string, duration float64) {
	fmt.Printf("Reading int32 from %s for %.1fs...\n", topic, duration)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: topic,
		Callback: func(msg *std_msgs.Int32) {
			fmt.Printf("%s: %d\n", topic, msg.Data)
		},
	})
	if err != nil {
		log.Fatalf("Failed to subscribe: %v", err)
	}
	defer sub.Close()

	time.Sleep(time.Duration(duration*1000) * time.Millisecond)
}

func getRollerStatus(n *goroslib.Node, topic string, duration float64) {
	fmt.Printf("Reading roller_eye/status from %s for %.1fs...\n", topic, duration)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: topic,
		Callback: func(msg *Status) {
			fmt.Printf("%s: %v\n", topic, msg.Status)
		},
	})
	if err != nil {
		log.Fatalf("Failed to subscribe: %v", err)
	}
	defer sub.Close()

	time.Sleep(time.Duration(duration*1000) * time.Millisecond)
}

func getBattery(n *goroslib.Node) {
	fmt.Println("Subscribing to battery status...")
	done := make(chan bool, 1)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: "/SensorNode/simple_battery_status",
		Callback: func(msg *Status) {
			if len(msg.Status) >= 2 {
				charging := "unknown"
				switch msg.Status[0] {
				case 0:
					charging = "charging"
				case 1:
					charging = "discharging"
				case 2:
					charging = "full"
				}
				fmt.Printf("Battery: %d%% (%s)\n", msg.Status[1], charging)
			} else {
				fmt.Printf("Battery status: %v\n", msg.Status)
			}
			done <- true
		},
	})
	if err != nil {
		log.Fatalf("Failed to subscribe: %v", err)
	}
	defer sub.Close()

	select {
	case <-done:
	case <-time.After(5 * time.Second):
		fmt.Println("Timeout waiting for battery status")
	}
}

func getSnapshot(n *goroslib.Node) {
	fmt.Println("Capturing camera frame...")
	done := make(chan bool, 1)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: "/CoreNode/jpg",
		Callback: func(msg *Frame) {
			filename := fmt.Sprintf("scout-%s.jpg", time.Now().Format("2006-01-02-15-04-05"))
			err := os.WriteFile(filename, msg.Data, 0644)
			if err != nil {
				log.Printf("Failed to save: %v", err)
			} else {
				fmt.Printf("Saved camera snapshot: %s (%d bytes)\n", filename, len(msg.Data))
			}
			done <- true
		},
	})
	if err != nil {
		log.Fatalf("Failed to subscribe: %v", err)
	}
	defer sub.Close()

	select {
	case <-done:
	case <-time.After(5 * time.Second):
		fmt.Println("Timeout waiting for camera frame")
	}
}

func getIMU(n *goroslib.Node) {
	fmt.Println("Reading IMU data...")
	done := make(chan bool, 1)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: "/SensorNode/imu",
		Callback: func(msg *sensor_msgs.Imu) {
			fmt.Printf("Orientation: x=%.3f y=%.3f z=%.3f w=%.3f\n",
				msg.Orientation.X, msg.Orientation.Y,
				msg.Orientation.Z, msg.Orientation.W)
			fmt.Printf("Angular Vel: x=%.3f y=%.3f z=%.3f\n",
				msg.AngularVelocity.X, msg.AngularVelocity.Y, msg.AngularVelocity.Z)
			fmt.Printf("Linear Acc:  x=%.3f y=%.3f z=%.3f\n",
				msg.LinearAcceleration.X, msg.LinearAcceleration.Y, msg.LinearAcceleration.Z)
			done <- true
		},
	})
	if err != nil {
		log.Fatalf("Failed to subscribe: %v", err)
	}
	defer sub.Close()

	select {
	case <-done:
	case <-time.After(5 * time.Second):
		fmt.Println("Timeout waiting for IMU data")
	}
}

func getOdometry(n *goroslib.Node, topic string, duration float64) {
	fmt.Printf("Reading odometry from %s for %.1fs...\n", topic, duration)
	done := make(chan bool, 1)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: topic,
		Callback: func(msg *nav_msgs.Odometry) {
			pos := msg.Pose.Pose.Position
			ori := msg.Pose.Pose.Orientation
			linear := msg.Twist.Twist.Linear
			angular := msg.Twist.Twist.Angular
			fmt.Printf("Pose: x=%.3f y=%.3f z=%.3f | q=(%.3f %.3f %.3f %.3f)\n",
				pos.X, pos.Y, pos.Z, ori.X, ori.Y, ori.Z, ori.W)
			fmt.Printf("Twist: linear=(%.3f %.3f %.3f) angular=(%.3f %.3f %.3f)\n",
				linear.X, linear.Y, linear.Z, angular.X, angular.Y, angular.Z)
			select {
			case done <- true:
			default:
			}
		},
	})
	if err != nil {
		log.Fatalf("Failed to subscribe: %v", err)
	}
	defer sub.Close()

	time.Sleep(time.Duration(duration*1000) * time.Millisecond)
}

func callAlgoAction(n *goroslib.Node, xSpeed, ySpeed, rotatedSpeed float32, durationMs int32) {
	fmt.Printf("Calling /UtilNode/algo_action: xSpeed=%.3f ySpeed=%.3f rotatedSpeed=%.3f duration=%dms\n",
		xSpeed, ySpeed, rotatedSpeed, durationMs)

	cl, err := goroslib.NewServiceClient(goroslib.ServiceClientConf{
		Node: n,
		Name: "/UtilNode/algo_action",
		Srv:  &AlgoActionSrv{},
	})
	if err != nil {
		log.Fatalf("Failed to create algo_action client: %v", err)
	}
	defer cl.Close()

	req := AlgoActionReq{
		XSpeed:       xSpeed,
		YSpeed:       ySpeed,
		RotatedSpeed: rotatedSpeed,
		Time:         durationMs,
	}
	res := AlgoActionRes{}
	if err := cl.Call(&req, &res); err != nil {
		log.Fatalf("algo_action failed: %v", err)
	}
	fmt.Printf("algo_action ret=%d\n", res.Ret)
}

func callAlgoMove(n *goroslib.Node, xDistance, yDistance, speed float32) {
	fmt.Printf("Calling /UtilNode/algo_move: xDistance=%.3f yDistance=%.3f speed=%.3f\n",
		xDistance, yDistance, speed)

	cl, err := goroslib.NewServiceClient(goroslib.ServiceClientConf{
		Node: n,
		Name: "/UtilNode/algo_move",
		Srv:  &AlgoMoveSrv{},
	})
	if err != nil {
		log.Fatalf("Failed to create algo_move client: %v", err)
	}
	defer cl.Close()

	req := AlgoMoveReq{
		XDistance: xDistance,
		YDistance: yDistance,
		Speed:     speed,
	}
	res := AlgoMoveRes{}
	if err := cl.Call(&req, &res); err != nil {
		log.Fatalf("algo_move failed: %v", err)
	}
	fmt.Printf("algo_move ret=%d\n", res.Ret)
}

func callAlgoRoll(n *goroslib.Node, angle, rotatedSpeed float32, timeout int32, allowedError float32) {
	fmt.Printf("Calling /UtilNode/algo_roll: angle=%.3f rotatedSpeed=%.3f timeout=%dms error=%.3f\n",
		angle, rotatedSpeed, timeout, allowedError)

	cl, err := goroslib.NewServiceClient(goroslib.ServiceClientConf{
		Node: n,
		Name: "/UtilNode/algo_roll",
		Srv:  &AlgoRollSrv{},
	})
	if err != nil {
		log.Fatalf("Failed to create algo_roll client: %v", err)
	}
	defer cl.Close()

	req := AlgoRollReq{
		Angle:        angle,
		RotatedSpeed: rotatedSpeed,
		Timeout:      timeout,
		Error:        allowedError,
	}
	res := AlgoRollRes{}
	if err := cl.Call(&req, &res); err != nil {
		log.Fatalf("algo_roll failed: %v", err)
	}
	fmt.Printf("algo_roll ret=%d\n", res.Ret)
}

func callEmptyService(n *goroslib.Node, name string, srv interface{}) {
	fmt.Printf("Calling %s...\n", name)

	cl, err := goroslib.NewServiceClient(goroslib.ServiceClientConf{
		Node: n,
		Name: name,
		Srv:  srv,
	})
	if err != nil {
		log.Fatalf("Failed to create service client: %v", err)
	}
	defer cl.Close()

	req := EmptyReq{}
	res := EmptyRes{}
	if err := cl.Call(&req, &res); err != nil {
		log.Fatalf("Service call failed: %v", err)
	}
	fmt.Printf("%s accepted.\n", name)
}

func goHome(n *goroslib.Node) {
	fmt.Println("Sending Scout home...")

	cl, err := goroslib.NewServiceClient(goroslib.ServiceClientConf{
		Node: n,
		Name: "/nav_low_bat",
		Srv:  &EmptySrv{},
	})
	if err != nil {
		log.Fatalf("Failed to create service client: %v", err)
	}
	defer cl.Close()

	req := EmptyReq{}
	res := EmptyRes{}
	err = cl.Call(&req, &res)
	if err != nil {
		log.Fatalf("Go home failed: %v", err)
	}
	fmt.Println("Scout is heading home!")
}
