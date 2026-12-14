"""Nœud d'alerte, côté drone : images et pose -> détection -> alertes envoyées à la plateforme.

Fine adaptation ROS : le traitement est dans pipeline.py, les envois dans uplink.py.
"""
import array
import json
import os
import pathlib
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range
from std_msgs.msg import String

from perception_alerts import geometry
from perception_alerts.contract import DRONE_ID, alert_payload
from perception_alerts.dedup import Deduplicator
from perception_alerts.detector import Detector
from perception_alerts.drone_profile import load_profile, override_topics
from perception_alerts.pipeline import Pipeline, image_to_bgr
from perception_alerts.targets import enabled_names, load_targets
from perception_alerts.uplink import Uplink


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class AlertNode(Node):
    def __init__(self):
        super().__init__("alerts")
        config = os.path.join(get_package_share_directory("perception_alerts"), "config")
        param = lambda name, default: self.declare_parameter(name, default).value

        self.targets = load_targets(param("targets_file", os.path.join(config, "targets.yaml")))
        self.class_names = enabled_names(self.targets)
        profile = load_profile(param("drone_profile", os.path.join(config, "drone.yaml")))
        profile = override_topics(
            profile, image=param("image_topic", ""), camera_info=param("camera_info_topic", ""),
            pose=param("pose_topic", ""), rangefinder=param("rangefinder_topic", ""))
        self.drone_id = param("drone_id", "drone1")
        if not DRONE_ID.fullmatch(self.drone_id):
            raise ValueError(f"drone_id : lettres, chiffres, '_' et '-' (32 au plus), reçu "
                             f"'{self.drone_id}'")

        state = pathlib.Path(os.path.expanduser(param("state_dir", "~/perception_alerts_drone")))
        log = lambda text: self.get_logger().warning(text)
        dedup = Deduplicator(self.targets, state / "onboard.json",
                             param("unlocated_window_s", 30.0), log=log)
        self.pipeline = Pipeline(profile, self.targets, dedup, param("max_range_m", 80.0))
        url = param("platform_url", "http://127.0.0.1:8080")
        token = param("token", "") or os.environ.get("MSF_ALERTS_TOKEN", "")
        self.uplink = Uplink(url, token, state / "outbox", log=log)
        self.detector = self.load_detector(param("model_path", "/opt/msf_ai/yolox_nano.onnx"),
                                           param("input_size", 416), param("tiles", 1))

        self.alert_pub = self.create_publisher(String, "/alerts", 10)
        self.image_pub = self.create_publisher(Image, "/alerts/annotated", 2)
        if profile.pose_topic:
            # Fiable et file longue : perdre l'annonce d'un déplacement fausserait les positions.
            # Une odométrie est continue, et certains pilotes la publient en « best effort ».
            reliability = ReliabilityPolicy.RELIABLE if profile.pose_type == "pose" \
                else ReliabilityPolicy.BEST_EFFORT
            pose_qos = QoSProfile(depth=100, reliability=reliability)
            if profile.pose_type == "pose":
                self.create_subscription(PoseStamped, profile.pose_topic,
                                         lambda m: self.on_pose(m.header, m.pose), pose_qos)
            else:
                self.create_subscription(Odometry, profile.pose_topic,
                                         lambda m: self.on_pose(m.header, m.pose.pose), pose_qos)
        else:
            self.get_logger().warning("Aucune pose : les alertes seront sans position")
        if profile.camera_info_topic:
            self.create_subscription(CameraInfo, profile.camera_info_topic, self.on_info,
                                     qos_profile_sensor_data)
        if profile.rangefinder_topic:
            self.create_subscription(Range, profile.rangefinder_topic, self.on_range,
                                     qos_profile_sensor_data)
        # File d'une image : si le réseau est lent, on saute des images plutôt que de prendre du
        # retard sur les poses.
        self.create_subscription(Image, profile.image_topic, self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

        self.uplink.start()
        # Horloge de la machine : le battement continue si la simulation est en pause.
        self.create_timer(1.0, self.heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Drone '{self.drone_id}', plateforme {url}")

    def load_detector(self, model, input_size, tiles):
        """Sans détecteur utilisable, le nœud reste en vie et le signale à la plateforme."""
        try:
            if not os.path.isfile(model):
                raise FileNotFoundError("fichier absent")
            detector = Detector(model, self.targets, input_size, tiles)
        except (OSError, ValueError, cv2.error) as error:
            self.get_logger().error(f"Détecteur inutilisable, AUCUNE détection : {model} "
                                    f"({error}). Corriger le paramètre model_path puis relancer.")
            return None
        for name in detector.undetectable():
            self.get_logger().warning(f"Cible '{name}' : le modèle {model} ne sait pas la voir")
        return detector

    def on_pose(self, header, pose):
        if header.frame_id == geometry.MOVING:
            position, quaternion = None, None
        else:
            p, q = pose.position, pose.orientation
            position, quaternion = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
            if not np.isfinite(position + quaternion).all() or not any(quaternion):
                self.get_logger().warning("Pose invalide ignorée", throttle_duration_sec=10.0)
                return
        self.publish(self.pipeline.on_pose(seconds(header.stamp), position, quaternion,
                                           time.monotonic()))

    def on_info(self, msg):
        if not self.pipeline.on_intrinsics([float(msg.k[i]) for i in (0, 4, 2, 5)],
                                           time.monotonic(), msg.d, msg.distortion_model,
                                           (msg.width, msg.height)):
            self.get_logger().warning(
                f"CameraInfo inexploitable (caméra non calibrée ou modèle de distorsion "
                f"'{msg.distortion_model}' non géré)", throttle_duration_sec=10.0)

    def on_range(self, msg):
        self.pipeline.on_range(seconds(msg.header.stamp), msg.range, msg.min_range, msg.max_range,
                               time.monotonic())

    def on_image(self, msg):
        # Instant d'arrivée, pris avant la détection : sa durée n'est pas un silence de la pose.
        received = time.monotonic()
        bgr = image_to_bgr(msg.encoding, msg.width, msg.height, msg.step, msg.data)
        if bgr is None:
            self.get_logger().warning(f"Image ignorée (encodage {msg.encoding}, rgb8 ou bgr8 "
                                      f"attendu)", once=True)
            return
        detections = []
        if self.detector is not None:
            try:
                detections = self.detector.detect(bgr)
            except (ValueError, cv2.error) as error:
                self.get_logger().error(f"Détection impossible : {error}",
                                        throttle_duration_sec=10.0)

        stamp = seconds(msg.header.stamp)
        self.publish(self.pipeline.on_image(stamp, bgr, detections, received))
        profile, located = self.pipeline.profile, self.pipeline.located
        since = self.pipeline.first_stamp if located is None else located
        if profile.pose_topic and stamp - since > 10.0:
            self.get_logger().warning(f"Aucune image située depuis 10 s : vérifier la pose sur "
                                      f"{profile.pose_topic} et son horloge",
                                      throttle_duration_sec=10.0)
        if profile.camera_info_required and self.pipeline.intrinsics is None:
            self.get_logger().warning(f"Aucune calibration reçue sur {profile.camera_info_topic} : "
                                      f"alertes sans position", throttle_duration_sec=10.0)
        if self.pipeline.size_mismatch:
            self.get_logger().warning(
                f"CameraInfo calibré en {self.pipeline.calibrated_size}, image en "
                f"{(msg.width, msg.height)} : refaire la calibration à cette résolution",
                throttle_duration_sec=10.0)
        self.annotate(msg, bgr, detections)

    def annotate(self, msg, bgr, detections):
        # La vignette sera peut-être découpée plus tard : on dessine sur une copie.
        bgr = bgr.copy()
        for d in detections:
            x1, y1, x2, y2 = map(int, d.box)
            color = (0, 255, 0) if self.targets[d.target].alert else (0, 200, 255)
            cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
            cv2.putText(bgr, f"{d.target} {100 * d.score:.0f}%", (x1, y1 - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding="rgb8",
                    step=3 * msg.width)
        # array.array : avec des bytes, rclpy vérifie chaque octet en Python (très lent).
        out.data = array.array("B", bgr[:, :, ::-1].tobytes())
        self.image_pub.publish(out)

    def publish(self, raised):
        """Annonce les nouvelles alertes sur /alerts et met les envois dus en boîte d'envoi."""
        for alert in raised:
            position = alert["position"]
            where = "position inconnue" if position is None \
                else f"en ({position[0]:.1f}, {position[1]:.1f})"
            message = {"id": alert["uuid"], "drone_id": self.drone_id, "target": alert["target"],
                       "status": "pending", "score": alert["score"],
                       "position": None if position is None else dict(zip("xyz", position)),
                       "sightings": alert["sightings"], "stamp": alert["stamp"]}
            self.alert_pub.publish(String(data=json.dumps(message)))
            self.get_logger().info(f"Alerte : {alert['target']}, {where}")
        self.send_due()

    def send_due(self, now=None):
        for record in self.pipeline.dedup.due(time.monotonic() if now is None else now):
            target = record["target"]
            class_id = self.class_names.index(target) if target in self.class_names else None
            if not self.uplink.send_alert(alert_payload(self.drone_id, record, class_id)):
                self.pipeline.dedup.retry(record["uuid"])

    def heartbeat(self):
        self.send_due()
        self.uplink.set_status(self.pipeline.status(
            self.drone_id, time.monotonic(), self.detector is not None, len(self.uplink.outbox)))


def main():
    rclpy.init()
    node = None
    try:
        try:
            node = AlertNode()
        except (OSError, ValueError) as error:
            # Erreur de configuration : un message lisible, pas une pile d'appels.
            rclpy.logging.get_logger("alerts").fatal(f"Nœud d'alerte non démarré : {error}")
            raise SystemExit(1)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.send_due(float("inf"))  # les mises à jour en attente vont sur disque
            node.uplink.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
