"""
robot.launch.py - starts everything inside the container:
    YDLIDAR driver (/scan)  +  gopigo_node (/odom, TF, /cmd_vel)  +  slam_toolbox (/map)
    +  web_node (the robot's brain and web API)  +  Foxglove bridge (only with settings web.foxglove: true)

Started by robot.sh (which also starts the motor bridge and the camera on the Pi).
All adjustable values come from settings.yaml; slam_toolbox's own settings are in slam.yaml.
"""
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import settings  # noqa: E402

S = settings.load()


def generate_launch_description():
    lidar = Node(
        package="ydlidar_ros2_driver",
        executable="ydlidar_ros2_driver_node",
        name="ydlidar_ros2_driver_node",
        parameters=[os.path.join(HERE, "ydlidar.yaml"), {"port": S["lidar"]["port"]}],
        output="screen",
        emulate_tty=True,
    )

    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_laser",
        arguments=["--x", str(S["lidar"]["x_m"]), "--y", str(S["lidar"]["y_m"]), "--z", str(S["lidar"]["z_m"]),
                   "--yaw", str(math.radians(S["lidar"]["yaw_deg"])), "--pitch", "0", "--roll", "0",
                   "--frame-id", "base_link", "--child-frame-id", "laser_frame"],
    )

    gopigo = ExecuteProcess(
        cmd=["python3", "-u", os.path.join(HERE, "gopigo_node.py"), "--ros-args",
             "-p", "turn_scale:=%s" % float(S["robot"]["turn_scale"]),
             "-p", "dist_scale:=%s" % float(S["robot"]["dist_scale"]),
             "-p", "wheel_diameter:=%s" % float(S["robot"]["wheel_diameter_m"]),
             "-p", "track_width:=%s" % float(S["robot"]["track_width_m"]),
             "-p", "max_dps:=%s" % float(S["robot"]["max_wheel_dps"]),
             "-p", "left_wheel_scale:=%s" % float(S["robot"]["left_wheel_scale"]),
             "-p", "right_wheel_scale:=%s" % float(S["robot"]["right_wheel_scale"]),
             "-p", "use_gyro:=%s" % ("true" if S["gyro"]["enabled"] else "false"),
             "-p", "gyro_scale:=%s" % float(S["gyro"]["scale"])],
        output="screen",
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")),
        launch_arguments={
            "slam_params_file": os.path.join(HERE, "slam.yaml"),
            "use_sim_time": "false",
        }.items(),
    )

    foxglove = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        parameters=[{"port": 8765, "address": "0.0.0.0"}],
        output="screen",
    )

    web = ExecuteProcess(
        cmd=["python3", "-u", os.path.join(HERE, "web_node.py"), "--ros-args",
             "-p", "lidar_x:=%s" % float(S["lidar"]["x_m"]),
             "-p", "lidar_y:=%s" % float(S["lidar"]["y_m"]),
             "-p", "lidar_yaw_deg:=%s" % float(S["lidar"]["yaw_deg"]),
             "-p", "port:=%d" % int(S["web"]["internal_port"])],
        output="screen",
    )

    nodes = [lidar, lidar_tf, gopigo, slam, web]
    if S["web"]["foxglove"]:
        nodes.append(foxglove)
    run_dir = os.environ.get("ROBOT_RUN_DIR")
    if S["record"]["enabled"] and run_dir:
        # this run's ROS data into logs/<run>/bag (stopped cleanly with the rest when the robot stops)
        topics = ["/odom", "/tf", "/tf_static", "/map", "/battery_voltage", "/lifted"]
        if S["record"]["scans"]:
            topics.append("/scan")
        nodes.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-s", "mcap", "-o", os.path.join(run_dir, "bag")] + topics,
            output="screen",
        ))
    return LaunchDescription(nodes)
