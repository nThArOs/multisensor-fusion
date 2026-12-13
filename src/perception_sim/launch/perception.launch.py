"""Chaîne de perception composée dans un seul process (communication intra-process, sans copie)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    pkg = get_package_share_directory("perception_sim")
    params = os.path.join(pkg, "config", "perception.yaml")
    rviz_cfg = os.path.join(pkg, "rviz", "fusion.rviz")
    common = [params, {"use_sim_time": True}]
    ipc = [{"use_intra_process_comms": True}]

    def comp(plugin, name):
        return ComposableNode(
            package="perception_ros",
            plugin=plugin,
            name=name,
            parameters=common,
            extra_arguments=ipc,
        )

    container = ComposableNodeContainer(
        name="perception_container",
        namespace="",
        package="rclcpp_components",
        # Exécuteur multi-thread : lidar, IR et fusion tournent en parallèle.
        executable="component_container_mt",
        composable_node_descriptions=[
            comp("perception_ros::LidarDetectorNode", "lidar_detector"),
            comp("perception_ros::ThermalDetectorNode", "thermal_detector"),
            comp("perception_ros::RadarSimNode", "radar_sim"),
            comp("perception_ros::FusionTrackerNode", "fusion_tracker"),
        ],
        output="screen",
    )

    calibration = Node(
        package="perception_ros",
        executable="calibration_node",
        name="calibration",
        parameters=common,
        output="screen",
        condition=IfCondition(LaunchConfiguration("calibrate")),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("calibrate", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            container,
            calibration,
            rviz,
        ]
    )
