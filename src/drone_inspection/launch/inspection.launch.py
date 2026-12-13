"""Simulation complète du drone d'inspection.

Gazebo Harmonic (site d'inspection + X500 équipé) -> PX4 SITL (mode « standalone »,
il s'attache au drone déjà présent dans le monde) -> agent uXRCE-DDS -> nœuds ROS 2 :
pont PX4, détecteur thermique, navigation autonome, RViz.

Pré-requis : scripts/setup_px4.sh (PX4 v1.16 dans ~/PX4-Autopilot, MicroXRCEAgent).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def static_tfs(extrinsics_file):
    with open(extrinsics_file, encoding="utf-8") as f:
        sensors = yaml.safe_load(f)["sensors"]
    nodes = []
    for child, tf in sensors.items():
        x, y, z = (str(v) for v in tf["xyz"])
        roll, pitch, yaw = (str(v) for v in tf["rpy"])
        nodes.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name=f"tf_base_to_{child}",
            arguments=["--x", x, "--y", y, "--z", z, "--roll", roll, "--pitch", pitch,
                       "--yaw", yaw, "--frame-id", "base_link", "--child-frame-id", child],
            parameters=[{"use_sim_time": True}]))
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory("drone_inspection")
    world = os.path.join(pkg, "worlds", "inspection_site.sdf")
    models = os.path.join(pkg, "models")
    params = os.path.join(pkg, "config", "inspection.yaml")
    px4_dir = LaunchConfiguration("px4_dir")
    headless = LaunchConfiguration("headless")
    px4_models = PythonExpression(["'", px4_dir, "' + '/Tools/simulation/gz/models'"])

    # Les modèles PX4 (x500) et les nôtres doivent être trouvables par Gazebo.
    resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        [models, ":", px4_models, ":", EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")])

    gz_args = PythonExpression(
        ["'-r -s --headless-rendering ", world, "' if '", headless, "' == 'true' else '-r ", world, "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items())

    # PX4 SITL s'attache au modèle « drone » déjà chargé dans le monde.
    px4 = ExecuteProcess(
        cmd=["./build/px4_sitl_default/bin/px4"],
        cwd=px4_dir,
        additional_env={
            "PX4_GZ_STANDALONE": "1",
            "PX4_SYS_AUTOSTART": "4001",          # airframe X500
            "PX4_GZ_MODEL_NAME": "drone",
            "PX4_GZ_WORLD": "inspection_site",
        },
        output="screen")

    xrce_agent = ExecuteProcess(cmd=["MicroXRCEAgent", "udp4", "-p", "8888"], output="screen")

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge",
                  parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml"),
                               "use_sim_time": True}],
                  output="screen")

    common = [params, {"use_sim_time": True}]
    px4_bridge = Node(package="drone_inspection", executable="px4_bridge_node",
                      name="px4_bridge", parameters=common, output="screen")
    thermal = Node(package="perception_ros", executable="thermal_detector_node",
                   name="thermal_detector", parameters=common,
                   remappings=[("thermal/image", "/drone/thermal/image"),
                               ("thermal/camera_info", "/drone/thermal/camera_info")])
    navigator = Node(package="drone_inspection", executable="inspection_navigator_node",
                     name="inspection_navigator", parameters=common, output="screen")
    rviz = Node(package="rviz2", executable="rviz2", name="rviz",
                arguments=["-d", os.path.join(pkg, "rviz", "inspection.rviz")],
                parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))

    return LaunchDescription([
        DeclareLaunchArgument("px4_dir", default_value=os.path.expanduser("~/PX4-Autopilot"),
                              description="Dossier PX4-Autopilot compilé (make px4_sitl)"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        resource_path,
        gazebo,
        bridge,
        xrce_agent,
        *static_tfs(os.path.join(pkg, "config", "extrinsics.yaml")),
        # PX4 attend que le monde soit chargé ; la navigation attend PX4.
        TimerAction(period=4.0, actions=[px4]),
        TimerAction(period=8.0, actions=[px4_bridge, thermal, navigator, rviz]),
    ])
