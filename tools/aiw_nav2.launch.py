# Nav2 for the Isaac Sim AI Worker: what ffw_navigation's navigation.launch.py starts (Nav2 localization with AMCL on a saved
# map + Nav2 navigation, ROBOTIS's own navigation.yaml), plus robot_state_publisher on the robot's URDF for the base_link ->
# sensor-link transforms the real bringup gives. Nav2 runs on simulated time (/clock from tools/aiw_sim_ros.py).
#
#   ros2 launch tools/aiw_nav2.launch.py [map:=<map.yaml>] [params_file:=<yaml>] [use_sim_time:=false]
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(R, "assets", "robots", "FFW", "ffw_description", "urdf", "ffw_sg2_follower.urdf")

START = os.environ.get("NAV_START", "-7.0,3.5,0.0").split(",")


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory("nav2_bringup"), "launch")
    sim = LaunchConfiguration("use_sim_time")
    args = {"use_sim_time": sim, "params_file": LaunchConfiguration("params_file")}
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(R, "config", "nav2", "navigation.yaml")),
        DeclareLaunchArgument("map", default_value=os.path.join(R, "maps", "nav2", "map.yaml")),
        Node(package="tf2_ros", executable="static_transform_publisher", arguments=[  # sim odom is exact: map -> odom is the start pose
            "--x", START[0], "--y", START[1], "--yaw", START[2], "--frame-id", "map", "--child-frame-id", "odom"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": open(URDF).read(), "use_sim_time": sim}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, "localization_launch.py")),
                                 launch_arguments={**args, "map": LaunchConfiguration("map")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, "navigation_launch.py")),
                                 launch_arguments=args.items()),
    ])
