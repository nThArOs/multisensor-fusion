"""Patrouille du drone en simulation légère : déplace le modèle caméra et publie sa pose.

Pour le monde de spawn_targets.py seulement, sans physique de vol : le modèle est téléporté le
long d'un circuit en ratissage, à une vitesse moyenne mesurée en temps de simulation.

Gazebo applique un déplacement avant que « gz service » ne réponde : on annonce donc chaque saut
(frame_id « moving »), puis le drone reste immobile hold_s secondes avec sa pose publiée. Les
images prises pendant un saut ne sont ainsi jamais situées avec une mauvaise pose.
"""
import subprocess
import threading

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from perception_alerts.geometry import MOVING, pitch_yaw_quat, route_pose
from perception_alerts.pose_noise import PoseNoise, turn

# x0, y0, x1, y1, ... : trois bandes espacées de 20 m le long de la ville, puis retour au départ.
DEFAULT_ROUTE = [-30.0, -20.0, 95.0, -20.0, 95.0, 0.0, -30.0, 0.0, -30.0, 20.0, 95.0, 20.0]


class PatrolNode(Node):
    def __init__(self):
        super().__init__("patrol")
        param = lambda name, default: self.declare_parameter(name, default).value
        flat = param("waypoints", DEFAULT_ROUTE)
        if len(flat) < 4 or len(flat) % 2:
            raise ValueError("waypoints : au moins deux points, sous la forme x0, y0, x1, y1, ...")
        self.route = list(zip(flat[::2], flat[1::2]))
        self.speed = param("speed", 4.0)
        self.altitude = param("altitude", 18.0)
        self.pitch = param("pitch", 0.8)
        self.service = f"/world/{param('world_name', 'fusion_world')}/set_pose"
        self.model = param("model_name", "camera_drone")
        self.hold = param("hold_s", 1.0)  # à 5 images/s, assez pour min_sightings

        # La pose publiée est celle que mesureraient les capteurs ; la vraie va sur pose_truth.
        self.noise = PoseNoise(param("gnss", "standard"), param("heading_deg", 3.0),
                               seed=param("noise_seed", 1))

        self.pose = None  # dernière pose acceptée par Gazebo, None pendant un saut
        self.lock = threading.Lock()  # la minuterie ne doit pas republier une pose périmée
        self.pub = self.create_publisher(PoseStamped, "/drone/pose", 10)
        self.truth_pub = self.create_publisher(PoseStamped, "/drone/pose_truth", 10)
        # La pose est republiée entre deux déplacements : le modèle reste immobile entre-temps.
        self.create_timer(0.05, self.publish)
        self.stop = threading.Event()
        # Chaque appel « gz service » lance un processus : il a son fil, hors de l'exécuteur.
        self.thread = threading.Thread(target=self.fly, daemon=True)
        self.thread.start()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def fly(self):
        start = None  # instant de simulation du premier déplacement réussi
        arrived = None
        while not self.stop.wait(0.05):
            now = self.now()
            if now == 0.0:
                continue  # pas encore de /clock
            if arrived is not None and 0.0 <= now - arrived < self.hold:
                continue
            elapsed = 0.0 if start is None else now - start
            x, y, yaw = route_pose(self.route, self.speed * elapsed)
            orientation = pitch_yaw_quat(self.pitch, yaw)
            self.announce_move()
            if self.move(x, y, orientation):
                self.stop.wait(0.1)  # le temps que le rendu suive
                start = now if start is None else start
                arrived = self.now()
                with self.lock:
                    self.pose = (x, y, orientation)
            else:
                self.get_logger().warning(f"{self.service} : pas de réponse",
                                          throttle_duration_sec=5.0)

    def announce_move(self):
        msg = PoseStamped()
        msg.header.frame_id = MOVING
        with self.lock:
            self.pose = None
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)

    def move(self, x, y, orientation):
        qx, qy, qz, qw = orientation
        request = (f'name: "{self.model}", position: {{x: {x}, y: {y}, z: {self.altitude}}}, '
                   f"orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}")
        try:
            result = subprocess.run(
                ["gz", "service", "-s", self.service, "--reqtype", "gz.msgs.Pose", "--reptype",
                 "gz.msgs.Boolean", "--timeout", "2000", "--req", request],
                capture_output=True, text=True, timeout=5.0)
        except (OSError, subprocess.TimeoutExpired):
            return False
        return "data: true" in result.stdout

    def publish(self):
        with self.lock:
            self.publish_pose()

    def publish_pose(self):
        if self.pose is None:
            return
        x, y, orientation = self.pose
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.z = float(self.altitude)
        o = msg.pose.orientation
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        o.x, o.y, o.z, o.w = orientation
        self.truth_pub.publish(msg)
        dx, dy, heading = self.noise.at(self.now())
        msg.pose.position.x, msg.pose.position.y = float(x + dx), float(y + dy)
        o.x, o.y, o.z, o.w = turn(heading, orientation)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = PatrolNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop.set()
            node.thread.join(timeout=6.0)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
