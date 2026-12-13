"""
sim.launch.py (v1) - fake MBot world + robot_state_publisher (+ RViz).

  ros2 launch rob550_sim sim.launch.py            # world + RViz
  ros2 launch rob550_sim sim.launch.py rviz:=false

Then start the real nodes as on the robot (slam_toolbox, navigation_node, controller_node).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory("rob550_sim")
    urdf = os.path.join(get_package_share_directory("mbot_description"), "urdf", "mbot_classic.urdf.xacro")
    robot_desc = open(urdf).read()            # this URDF has no xacro macros, so plain text is fine
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_desc}], output="screen"),
        Node(package="rob550_sim", executable="sim_world_node", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(sim_share, "rviz", "sim.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
