"""Démo complète : simulation + perception (+ RViz)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory("perception_sim"), "launch")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "sim.launch.py")),
        launch_arguments={"headless": LaunchConfiguration("headless")}.items(),
    )
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "perception.launch.py")),
        launch_arguments={
            "rviz": LaunchConfiguration("rviz"),
            "calibrate": LaunchConfiguration("calibrate"),
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("calibrate", default_value="true"),
            sim,
            # Laisse Gazebo démarrer (chargement du monde, premiers messages /clock).
            TimerAction(period=5.0, actions=[perception]),
        ]
    )
