"""Gazebo Harmonic smoke test. ROS/Gazebo execution is not yet verified."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share = Path(get_package_share_directory("skidsteer_description"))
    gz = Path(get_package_share_directory("ros_gz_sim"))
    description = Command([
        FindExecutable(name="xacro"), " ",
        str(share / "urdf/skidsteer.urdf.xacro"),
        " suspension:=", LaunchConfiguration("suspension"),
    ])
    return LaunchDescription([
        DeclareLaunchArgument("suspension", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz / "launch/gz_sim.launch.py")),
            launch_arguments={"gz_args": str(share / "worlds/flat.sdf") + " -r"}.items(),
        ),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description, "use_sim_time": True}],
             output="screen"),
        Node(package="ros_gz_sim", executable="create",
             arguments=["-world", "default", "-name", "skidsteer",
                        "-topic", "robot_description", "-z", "0.23"],
             output="screen"),
    ])
