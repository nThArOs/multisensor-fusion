"""Lance Gazebo Harmonic, le pont ROS <-> Gazebo, les TF statiques et le pilote de scénario."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def static_tfs(extrinsics_file):
    with open(extrinsics_file, encoding="utf-8") as f:
        sensors = yaml.safe_load(f)["sensors"]
    nodes = []
    for child, tf in sensors.items():
        x, y, z = (str(v) for v in tf["xyz"])
        roll, pitch, yaw = (str(v) for v in tf["rpy"])
        nodes.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name=f"tf_base_to_{child}",
                arguments=[
                    "--x", x, "--y", y, "--z", z,
                    "--roll", roll, "--pitch", pitch, "--yaw", yaw,
                    "--frame-id", "base_link", "--child-frame-id", child,
                ],
                parameters=[{"use_sim_time": True}],
            )
        )
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory("perception_sim")
    world = PathJoinSubstitution([pkg, "worlds", LaunchConfiguration("world")])
    bridge_cfg = os.path.join(pkg, "config", "bridge.yaml")
    params = os.path.join(pkg, "config", "perception.yaml")
    extrinsics = os.path.join(pkg, "config", "extrinsics.yaml")

    headless = LaunchConfiguration("headless")
    gz_args = PythonExpression(
        ["'-r -s --headless-rendering ", world, "' if '", headless, "' == 'true' else '-r ", world, "'"]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        parameters=[{"config_file": bridge_cfg, "use_sim_time": True}],
        output="screen",
    )

    driver = Node(
        package="perception_ros",
        executable="scenario_driver_node",
        name="scenario_driver",
        parameters=[params, {
            "use_sim_time": True,
            "autonomous": ParameterValue(LaunchConfiguration("autonomous"), value_type=bool),
        }],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false",
                                  description="Gazebo sans interface (rendu EGL, conteneur/CI)"),
            DeclareLaunchArgument("world", default_value="fusion_world.sdf",
                                  description="Fichier de worlds/ (ex. city_world.sdf)"),
            DeclareLaunchArgument("autonomous", default_value="false",
                                  description="Évitement et caméra orientable"),
            gazebo,
            bridge,
            driver,
            *static_tfs(extrinsics),
        ]
    )
