"""Start mapping and manual driving on the Jetson."""

import atexit
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import time
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


WORKSPACE = Path(__file__).resolve().parents[1]


def mapping_view():
    slam_dir = Path(get_package_share_directory("slam_toolbox"))
    nav_dir = Path(get_package_share_directory("nav2_bringup"))
    view = yaml.safe_load((slam_dir / "config/slam_toolbox_default.rviz").read_text())
    nav = yaml.safe_load((nav_dir / "rviz/nav2_default_view.rviz").read_text())
    manager = view["Visualization Manager"]
    for name in ("Map", "LaserScan"):
        manager["Displays"].append(next(display for display in nav["Visualization Manager"]["Displays"]
                                        if display.get("Name") == name))
    vehicle_tf = next(display for display in nav["Visualization Manager"]["Displays"]
                      if display.get("Name") == "TF")
    vehicle_tf["Enabled"] = False
    vehicle_tf["Value"] = False
    vehicle_tf["Frames"] = {"All Enabled": False, "base_link": {"Value": True}}
    vehicle_tf["Show Arrows"] = False
    vehicle_tf["Show Axes"] = True
    vehicle_tf["Show Names"] = True
    manager["Displays"].append(vehicle_tf)
    vehicle_model = next(display for display in nav["Visualization Manager"]["Displays"]
                         if display.get("Name") == "RobotModel")
    vehicle_model["Description Source"] = "File"
    vehicle_model["Description File"] = str(WORKSPACE / "config/jetson_car.urdf")
    vehicle_model["Enabled"] = True
    vehicle_model["Value"] = True
    manager["Displays"].append(vehicle_model)
    manager["Views"] = nav["Visualization Manager"]["Views"]
    current_view = manager["Views"]["Current"]
    current_view["X"] = 0.0
    current_view["Y"] = 0.0
    current_view["Scale"] = 100.0
    view["Panels"] = [panel for panel in view["Panels"]
                       if not panel["Class"].startswith("slam_toolbox::")]
    config = tempfile.NamedTemporaryFile(mode="w", suffix=".rviz")
    yaml.safe_dump(view, config, sort_keys=False)
    config.flush()
    atexit.register(config.close)
    return config.name


def generate_launch_description():
    tf = Node(package="tf2_ros", executable="static_transform_publisher",
              arguments=["--x", "0.07", "--y", "0", "--z", "0", "--roll", "0",
                         "--pitch", "0", "--yaw", "0", "--frame-id", "base_link",
                         "--child-frame-id", "laser"])
    rf2o = Node(package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node",
                output={"both": "log"},
                parameters=[{"laser_scan_topic": "/scan", "odom_topic": "/odom_rf2o",
                             "publish_tf": True, "base_frame_id": "base_link",
                             "odom_frame_id": "odom", "init_pose_from_topic": "",
                             "freq": 20.0}])
    lidar = Node(package="sllidar_ros2", executable="sllidar_node",
                 parameters=[{"channel_type": "serial", "serial_port": "/dev/ttyUSB0",
                              "serial_baudrate": 115200, "frame_id": "laser",
                              "inverted": False, "angle_compensate": True,
                              "scan_mode": "Sensitivity"}])
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("slam_toolbox")) /
                                          "launch/online_async_launch.py")),
        launch_arguments={"slam_params_file": str(WORKSPACE / "config/slam_toolbox.yaml")}.items())
    bridge = Node(package="stm32_bridge", executable="serial_bridge")
    robot_model = Node(package="robot_state_publisher", executable="robot_state_publisher",
                       parameters=[{"robot_description": (WORKSPACE / "config/jetson_car.urdf").read_text()}])
    rviz = Node(package="rviz2", executable="rviz2",
                arguments=["-d", mapping_view()],
                additional_env={"DISPLAY": ":1.0", "XAUTHORITY": str(Path.home() / ".Xauthority")})

    # RF2O initializes its laser pose on the first scan, so delay the scanner
    # until the static transform and RF2O subscription have been discovered.
    gate = ExecuteProcess(cmd=[sys.executable, "-B", str(Path(__file__).resolve()),
                               "--wait-for-rf2o"], output="screen")

    def start_mapping(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="TF/RF2O initialization failed"))]
        return [lidar, slam, rviz]

    def stop_on_failure(event, context):
        if context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason="Required node exited"))]

    handlers = [RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=start_mapping))]
    for node in (tf, rf2o, lidar, bridge, robot_model):
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=node,
            on_exit=stop_on_failure)))
    return LaunchDescription([*handlers, tf, rf2o, bridge, robot_model, gate])


def wait_for_rf2o():
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node("mapping_startup_check")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            subscribers = node.get_subscriptions_info_by_topic("/scan")
            if (buffer.can_transform("base_link", "laser", Time()) and
                    any(info.node_name == "CLaserOdometry2DNode" for info in subscribers)):
                return 0
        raise RuntimeError("TF or RF2O did not become ready")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def wait_for_mapping(process):
    import rclpy
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("mapping_ready_check")
    received = set()
    node.create_subscription(LaserScan, "/scan", lambda _: received.add("scan"),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom_rf2o", lambda _: received.add("odom"), 10)
    node.create_subscription(OccupancyGrid, "/map", lambda _: received.add("map"),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, "/stm32/reply", lambda msg: received.add(msg.data), 10)
    request = node.create_publisher(String, "/stm32/request", 10)
    try:
        deadline = time.monotonic() + 35
        next_request = 0.0
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("ROS launch stopped before initialization")
            if select.select([sys.stdin], [], [], 0)[0]:
                raise RuntimeError("SSH input closed during startup")
            rclpy.spin_once(node, timeout_sec=0.1)
            if {"scan", "odom", "map", "PONG", "OK STOP"} <= received:
                print("Mapping and STM32 ready", file=sys.stderr, flush=True)
                return
            if request.get_subscription_count() and time.monotonic() >= next_request:
                if "PONG" not in received:
                    request.publish(String(data="PING"))
                elif "OK STOP" not in received:
                    request.publish(String(data="STOP"))
                next_request = time.monotonic() + 1.0
        raise RuntimeError(f"Startup timed out; received {sorted(received)}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def run_session():
    # The relay owns SSH stdin/stdout. ROS launch logs go to stderr so they
    # cannot be mistaken for drive telemetry.
    for device in ("/dev/ttyUSB0", "/dev/ttyACM0"):
        if not os.access(device, os.R_OK | os.W_OK):
            raise RuntimeError(f"Device unavailable: {device}")
        if subprocess.run(["fuser", device], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0:
            raise RuntimeError(f"Device already in use: {device}")

    process = subprocess.Popen(["ros2", "launch", str(Path(__file__).resolve())],
                               stdin=subprocess.DEVNULL, stdout=sys.stderr,
                               stderr=sys.stderr, start_new_session=True)
    relay = None
    try:
        wait_for_mapping(process)
        relay = subprocess.Popen([str(WORKSPACE / "install/stm32_bridge/lib/stm32_bridge/keyboard_relay")])
        while relay.poll() is None and process.poll() is None:
            time.sleep(0.1)
        return relay.returncode if relay.returncode is not None else 1
    finally:
        try:
            if relay is not None and relay.poll() is None:
                relay.send_signal(signal.SIGINT)
                relay.wait(timeout=5)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=5)


if __name__ == "__main__":
    try:
        if sys.argv[1:] == ["--wait-for-rf2o"]:
            sys.exit(wait_for_rf2o())
        if sys.argv[1:] == ["--session"]:
            signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
            signal.signal(signal.SIGHUP, lambda *_: signal.raise_signal(signal.SIGINT))
            sys.exit(run_session())
        sys.exit("Use ros2 launch with this file, or --session for SSH driving.")
    except (OSError, RuntimeError, KeyboardInterrupt) as error:
        print(error, file=sys.stderr)
        sys.exit(1)
