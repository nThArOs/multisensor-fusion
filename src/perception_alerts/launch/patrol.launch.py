"""Patrouille en simulation légère : Gazebo, pont, vol du drone, alertes et plateforme web.

La plateforme est un processus à part, sans ROS ; « platform:=false » ne la lance pas (elle tourne
ailleurs, voir platform_url).

Le monde est produit par src/perception_sim/scripts/spawn_targets.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("perception_alerts")
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    gz_args = PythonExpression(
        ["'-r -s --headless-rendering ", world, "' if '", headless, "' == 'true' else '-r ", world,
         "'"]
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
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
        ],
        output="screen",
    )
    patrol = Node(
        package="perception_alerts",
        executable="patrol_node",
        parameters=[{"use_sim_time": True, "gnss": LaunchConfiguration("gnss"),
                     "heading_deg": ParameterValue(LaunchConfiguration("heading_deg"),
                                                   value_type=float),
                     "noise_seed": ParameterValue(LaunchConfiguration("noise_seed"),
                                                  value_type=int)}],
        output="screen",
    )

    def value(name, kind=str):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    # Le jeton passe par l'environnement : il n'apparaît pas dans la liste des processus.
    token = {"MSF_ALERTS_TOKEN": LaunchConfiguration("token")}
    alerts = Node(
        package="perception_alerts",
        executable="alert_node",
        parameters=[{
            "use_sim_time": True,
            "targets_file": value("targets_file"),
            "drone_profile": value("drone_profile"),
            "drone_id": value("drone_id"),
            "platform_url": value("platform_url"),
            "state_dir": ParameterValue([LaunchConfiguration("output_dir"), "/drone_state"],
                                        value_type=str),
            "model_path": value("model_path"),
            "tiles": value("tiles", int),
        }],
        additional_env=token,
        output="screen",
    )
    # Pas un Node : la plateforme ne connaît pas ROS et refuserait ses arguments.
    platform = ExecuteProcess(
        cmd=["python3", "-m", "perception_alerts.platform_server",
             "--host", LaunchConfiguration("web_host"),
             "--port", LaunchConfiguration("web_port"),
             "--output-dir", LaunchConfiguration("output_dir"),
             "--world", world],
        additional_env=token,
        condition=IfCondition(LaunchConfiguration("platform")),
        output="screen",
    )

    arguments = [
        ("headless", "false", "Gazebo sans interface"),
        ("targets_file", os.path.join(pkg, "config", "targets.yaml"), "Liste des cibles"),
        ("drone_profile", os.path.join(pkg, "config", "drone.yaml"), "Entrées du drone"),
        ("drone_id", "drone1", "Nom du drone vu par la plateforme"),
        ("model_path", "/opt/msf_ai/yolox_nano.onnx", "Détecteur YOLOX (ONNX)"),
        ("tiles", "1", "Découpage de l'image en tuiles x tuiles"),
        ("output_dir", "~/perception_alerts", "Alertes, vignettes, retours et état du drone"),
        ("web_host", "127.0.0.1", "Adresse d'écoute de la page"),
        ("web_port", "8080", "Port de la page"),
        ("platform", "true", "false : la plateforme tourne ailleurs"),
        ("platform_url", ["http://127.0.0.1:", LaunchConfiguration("web_port")],
         "Adresse de la plateforme vue du drone"),
        ("token", EnvironmentVariable("MSF_ALERTS_TOKEN", default_value=""),
         "Jeton partagé ; obligatoire si la plateforme écoute au-delà de la machine"),
        ("gnss", "standard", "Erreur de position : none, rtk ou standard"),
        ("heading_deg", "3.0", "Écart-type du biais de cap, degrés (0 = cap exact)"),
        ("noise_seed", "1", "Graine du bruit, pour rejouer un essai"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument("world", description="Chemin du monde SDF à lancer")]
        + [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in arguments]
        + [gazebo, bridge, patrol, alerts, platform]
    )
