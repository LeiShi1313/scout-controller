package main

import (
	"flag"
	"fmt"
	"log"
	"os"
	"time"

	"github.com/aler9/goroslib"
	"github.com/aler9/goroslib/pkg/msg"
	"github.com/aler9/goroslib/pkg/msgs/geometry_msgs"
	"github.com/aler9/goroslib/pkg/msgs/sensor_msgs"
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

var (
	flagHost    = flag.String("host", "192.168.1.181:11311", "ROS master address")
	flagLocal   = flag.String("local", "", "Local IP address (auto-detect if empty)")
	flagCmd     = flag.String("cmd", "status", "Command: status, forward, backward, left, right, stop, spin, battery, camera, home")
	flagSpeed   = flag.Float64("speed", 0.2, "Movement speed (0.0-1.0)")
	flagTime    = flag.Float64("time", 1.0, "Duration in seconds for movement commands")
)

func main() {
	flag.Parse()

	fmt.Printf("Connecting to Scout ROS master at %s...\n", *flagHost)

	conf := goroslib.NodeConf{
		Name:          "scout-ctrl",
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
		move(n, 0, *flagSpeed, 0, *flagTime)
	case "backward":
		move(n, 0, -*flagSpeed, 0, *flagTime)
	case "left":
		move(n, 0, 0, 1.5, *flagTime)
	case "right":
		move(n, 0, 0, -1.5, *flagTime)
	case "spin":
		move(n, 0, 0, 3.0, 2.0)
	case "stop":
		move(n, 0, 0, 0, 0.5)
	case "battery":
		getBattery(n)
	case "camera":
		getSnapshot(n)
	case "home":
		goHome(n)
	default:
		fmt.Printf("Unknown command: %s\n", *flagCmd)
		flag.Usage()
		os.Exit(1)
	}
}

func showStatus(n *goroslib.Node) {
	// Get list of nodes
	nodes, err := n.MasterGetNodes()
	if err != nil {
		log.Printf("Could not get nodes: %v", err)
	} else {
		fmt.Println("\n=== Active ROS Nodes ===")
		for name := range nodes {
			fmt.Printf("  %s\n", name)
		}
	}

	// Get topics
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

func move(n *goroslib.Node, linearX, linearY, angularZ, duration float64) {
	pub, err := goroslib.NewPublisher(goroslib.PublisherConf{
		Node:  n,
		Topic: "/cmd_vel",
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

	fmt.Printf("Moving: linear=(%.2f, %.2f) angular=%.2f for %.1fs\n",
		linearX, linearY, angularZ, duration)

	pub.Write(twist)
	time.Sleep(time.Duration(duration*1000) * time.Millisecond)

	// Stop
	stopTwist := &geometry_msgs.Twist{}
	pub.Write(stopTwist)
	fmt.Println("Stopped.")
}

func getBattery(n *goroslib.Node) {
	fmt.Println("Subscribing to battery status...")
	done := make(chan bool, 1)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: "/SensorNode/simple_battery_status",
		Callback: func(msg *Status) {
			fmt.Printf("Battery status values: %v\n", msg.Status)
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

func goHome(n *goroslib.Node) {
	fmt.Println("Sending Scout home...")

	type GoHomeReq struct{}
	type GoHomeRes struct{}
	type GoHomeSrv struct {
		msg.Package `ros:"/nav_low_bat"`
		Request     GoHomeReq
		Response    GoHomeRes
	}

	cl, err := goroslib.NewServiceClient(goroslib.ServiceClientConf{
		Node: n,
		Name: "/nav_low_bat",
		Srv:  &GoHomeSrv{},
	})
	if err != nil {
		log.Fatalf("Failed to create service client: %v", err)
	}
	defer cl.Close()

	req := GoHomeReq{}
	res := GoHomeRes{}
	err = cl.Call(&req, &res)
	if err != nil {
		log.Fatalf("Go home failed: %v", err)
	}
	fmt.Println("Scout is heading home!")
}

func getIMU(n *goroslib.Node) {
	fmt.Println("Reading IMU data...")
	done := make(chan bool, 1)

	sub, err := goroslib.NewSubscriber(goroslib.SubscriberConf{
		Node:  n,
		Topic: "/SensorNode/imu",
		Callback: func(msg *sensor_msgs.Imu) {
			fmt.Printf("IMU Orientation: x=%.3f y=%.3f z=%.3f w=%.3f\n",
				msg.Orientation.X, msg.Orientation.Y,
				msg.Orientation.Z, msg.Orientation.W)
			fmt.Printf("Angular Vel: x=%.3f y=%.3f z=%.3f\n",
				msg.AngularVelocity.X, msg.AngularVelocity.Y, msg.AngularVelocity.Z)
			fmt.Printf("Linear Acc: x=%.3f y=%.3f z=%.3f\n",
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
