"""Alertes sur un drone réel : ni Gazebo, ni patrouille, ni horloge simulée.

Les pilotes (caméra, télémètre) et la liaison PX4 sont lancés à part ; voir INSTRUMENTATION.md.
Les topics du profil (config/drone_real.yaml) se remplacent par les arguments *_topic.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# px4_bridge sert ici à la seule odométrie : ses consignes partent sur des topics que PX4
# n'écoute pas, pour qu'il ne puisse ni armer ni commander le drone.
UNUSED = "/alerts_read_only/"


def generate_launch_description():
    pkg = get_package_share_directory("perception_alerts")

    def value(name, kind=str):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    # Le jeton passe par l'environnement : il n'apparaît pas dans la liste des processus.
    token = {"MSF_ALERTS_TOKEN": LaunchConfiguration("token")}
    names = ("targets_file", "drone_profile", "drone_id", "platform_url", "model_path",
             "image_topic", "camera_info_topic", "pose_topic", "rangefinder_topic")
    alerts = Node(
        package="perception_alerts",
        executable="alert_node",
        parameters=[{
            **{name: value(name) for name in names},
            "state_dir": ParameterValue([LaunchConfiguration("output_dir"), "/drone_state"],
                                        value_type=str),
            "input_size": value("input_size", int),
            "tiles": value("tiles", int),
            "max_range_m": value("max_range_m", float),
        }],
        additional_env=token,
        output="screen",
    )
    px4_bridge = Node(
        package="drone_inspection",
        executable="px4_bridge_node",
        name="px4_bridge",
        parameters=[{
            "auto_arm": False,
            "vehicle_odometry_topic": value("vehicle_odometry_topic"),
            "offboard_mode_topic": UNUSED + "offboard_control_mode",
            "trajectory_setpoint_topic": UNUSED + "trajectory_setpoint",
            "vehicle_command_topic": UNUSED + "vehicle_command",
        }],
        condition=IfCondition(LaunchConfiguration("px4_bridge")),
        output="screen",
    )
    platform = ExecuteProcess(
        cmd=["python3", "-m", "perception_alerts.platform_server",
             "--host", LaunchConfiguration("web_host"),
             "--port", LaunchConfiguration("web_port"),
             "--output-dir", LaunchConfiguration("output_dir")],
        additional_env=token,
        condition=IfCondition(LaunchConfiguration("platform")),
        output="screen",
    )

    arguments = [
        ("drone_profile", os.path.join(pkg, "config", "drone_real.yaml"), "Entrées et montage"),
        ("image_topic", "", "Remplace camera.topic du profil"),
        ("camera_info_topic", "", "Remplace camera_info.topic du profil"),
        ("pose_topic", "", "Remplace pose.topic du profil"),
        ("rangefinder_topic", "", "Active le télémètre sur ce topic"),
        ("px4_bridge", "false", "true : publie /drone/odom depuis PX4 (paquet drone_inspection)"),
        ("vehicle_odometry_topic", "/fmu/out/vehicle_odometry", "Odométrie PX4 (uXRCE-DDS)"),
        ("targets_file", os.path.join(pkg, "config", "targets.yaml"), "Liste des cibles"),
        ("drone_id", "drone1", "Nom du drone vu par la plateforme"),
        ("model_path", "/opt/msf_ai/yolox_nano.onnx", "Détecteur YOLOX (ONNX)"),
        ("input_size", "416", "Entrée du réseau, px"),
        ("tiles", "1", "Découpage de l'image en tuiles x tuiles"),
        ("max_range_m", "80.0", "Au-delà, la détection située est écartée"),
        ("output_dir", "~/perception_alerts", "Alertes en attente et état du drone"),
        ("platform", "false", "true : lance aussi la plateforme sur cette machine"),
        ("web_host", "127.0.0.1", "Adresse d'écoute de la page"),
        ("web_port", "8080", "Port de la page"),
        ("platform_url", ["http://127.0.0.1:", LaunchConfiguration("web_port")],
         "Adresse de la plateforme vue du drone"),
        ("token", EnvironmentVariable("MSF_ALERTS_TOKEN", default_value=""),
         "Jeton partagé ; obligatoire si la plateforme écoute au-delà de la machine"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in arguments]
        + [px4_bridge, alerts, platform]
    )
