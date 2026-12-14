"""Traitement à bord, sans ROS : santé des capteurs, situation des images, alertes.

Deux horloges : « stamp » est l'horodatage des messages (simulation ou capteur) ; « now » est
l'horloge monotone de la machine, pour savoir depuis quand une entrée se tait.
"""
import bisect
import math

import cv2
import numpy as np

from perception_alerts import geometry
from perception_alerts.dedup import Sighting, crop_around, encode_jpeg


RANGE_HORIZON_S = 10.0  # mesures de distance gardées, comme les poses


def image_to_bgr(encoding, width, height, step, data):
    """Octets d'un sensor_msgs/Image rgb8 ou bgr8 -> image BGR (copie), ou None si inexploitable."""
    if encoding not in ("rgb8", "bgr8") or not width or not height or step < 3 * width \
            or len(data) != height * step:
        return None
    rows = np.frombuffer(data, np.uint8).reshape(height, step)
    image = rows[:, :3 * width].reshape(height, width, 3)
    return image[:, :, ::-1].copy() if encoding == "rgb8" else image.copy()


class Pipeline:
    def __init__(self, profile, targets, dedup, max_range=80.0):
        self.profile, self.targets, self.dedup, self.max_range = profile, targets, dedup, max_range
        self.camera_xyz = np.array(profile.camera_xyz)
        self.camera_rotation = geometry.rpy_matrix(*profile.camera_rpy)
        self.poses = geometry.PoseBuffer()
        self.intrinsics = None  # de CameraInfo, sinon déduits de horizontal_fov
        self.distortion, self.distortion_model = (), ""
        self.calibrated_size = (0, 0)  # (largeur, hauteur) de CameraInfo ; 0 : non précisée
        self.size_mismatch = False
        self.rangefinder_rotation = geometry.rpy_matrix(*profile.rangefinder_rpy)
        self.ranges = []           # (stamp, distance) valides, par stamp croissant
        self.range_missed = False  # la dernière image située l'a été sans télémètre
        self.arrivals = {}      # entrée -> instant « now » du dernier message
        self.last_pose = None   # (position, lacet)
        self.pending = None     # (stamp, image, détections) en attente de la pose suivante
        self.first_stamp = None
        self.located = None     # stamp de la dernière image située

    def on_intrinsics(self, intrinsics, now, distortion=(), model="", size=(0, 0)):
        """(fx, fy, cx, cy) et distorsion d'un CameraInfo. False s'il est inexploitable.

        Un pilote non calibré publie des zéros : ce message ne compte pas comme reçu.
        """
        distortion = tuple(float(v) for v in distortion)
        if not any(distortion):
            distortion = ()
        if not all(map(math.isfinite, (*intrinsics, *distortion))) \
                or intrinsics[0] <= 0 or intrinsics[1] <= 0 \
                or (distortion
                    and len(distortion) not in geometry.DISTORTION_MODELS.get(model, ())):
            return False
        self.arrivals["camera_info"] = now
        self.intrinsics = tuple(intrinsics)
        self.distortion, self.distortion_model = distortion, model
        self.calibrated_size = tuple(size)
        return True

    def on_range(self, stamp, value, min_range, max_range, now):
        """Mesure du télémètre ; hors de [min_range, max_range] (REP 117 : ±inf), ignorée."""
        if not (math.isfinite(value) and min_range <= value <= max_range):
            return
        self.arrivals["rangefinder"] = now
        if self.ranges and stamp < self.ranges[-1][0]:  # horloge relancée
            self.ranges.clear()
        self.ranges.append((stamp, float(value)))
        while self.ranges[0][0] < stamp - RANGE_HORIZON_S:
            del self.ranges[0]

    def _range_at(self, stamp):
        """Distance la plus proche dans le temps de stamp, ou None au-delà de timeout_s."""
        i = bisect.bisect_left(self.ranges, (stamp,))
        near = self.ranges[max(i - 1, 0):i + 1]
        if not near:
            return None
        when, value = min(near, key=lambda r: abs(r[0] - stamp))
        return value if abs(when - stamp) <= self.profile.rangefinder_timeout_s else None

    def _camera_model(self, width, height):
        """(intrinsèques, distorsion) pour cette image ; (None, ()) s'il ne faut pas situer."""
        self.size_mismatch = self.intrinsics is not None and any(self.calibrated_size) \
            and self.calibrated_size != (width, height)
        if self.intrinsics is not None and not self.size_mismatch:
            return self.intrinsics, self.distortion
        if self.profile.camera_info_required:
            return None, ()
        return geometry.intrinsics_from_fov(width, height, self.profile.horizontal_fov), ()

    def on_pose(self, stamp, position, quaternion, now):
        """position None : le porteur annonce un déplacement. Renvoie les alertes levées."""
        self.arrivals["pose"] = now
        self.poses.add(stamp, position, quaternion)
        if position is not None:
            self.last_pose = (tuple(map(float, position)), geometry.yaw_of(quaternion))
        return self._locate()

    def _pose_lost(self, stamp, now):
        """Vrai s'il ne faut plus attendre de pose pour situer cette image."""
        timeout = self.profile.pose_timeout_s
        if self.poses.latest is None:
            return stamp - self.first_stamp > timeout
        age = stamp - self.poses.latest
        # Saut annoncé : le porteur sait que sa pose manque, on attend plus longtemps avant de
        # lever des alertes sans position sur des images prises en mouvement.
        if self.poses.poses[-1] is None:
            return age > 5 * timeout
        # Des poses qui arrivent encore mais en retard (détection lente) ne sont pas perdues.
        quiet = now - self.arrivals["pose"]
        return age > 5 * timeout or (age > timeout and quiet > timeout)

    def on_image(self, stamp, bgr, detections, now):
        """Renvoie les alertes levées."""
        self.arrivals["camera"] = now
        if self.first_stamp is None or stamp < self.first_stamp:
            self.first_stamp = stamp
        if self.profile.pose_topic is None or self._pose_lost(stamp, now):
            self.pending = None
            return self._raise(stamp, None, bgr, detections)
        self.pending = (stamp, bgr, detections)
        return self._locate()

    def _locate(self):
        """Situe l'image en attente dès qu'une pose au moins aussi récente qu'elle est connue."""
        if self.pending is None or self.poses.latest is None \
                or self.pending[0] > self.poses.latest:
            return []
        (stamp, bgr, detections), self.pending = self.pending, None
        pose = self.poses.at(stamp)
        if pose is None:  # image prise pendant un déplacement
            return []
        self.located = stamp
        return self._raise(stamp, pose, bgr, detections)

    def _raise(self, stamp, pose, bgr, detections):
        """pose None : la position des cibles reste inconnue."""
        if pose is not None:
            intrinsics, distortion = self._camera_model(bgr.shape[1], bgr.shape[0])
            if intrinsics is None:
                pose = None  # calibration exigée et absente : mieux vaut aucune position
        if pose is not None:
            position, quaternion = pose
            world_R_carrier = geometry.quat_matrix(quaternion)
            camera_position = position + world_R_carrier @ self.camera_xyz
            camera_rotation = world_R_carrier @ self.camera_rotation
            ground_z = 0.0  # sans télémètre : sol plat à l'origine du monde
            if self.profile.rangefinder_topic is not None:
                value = self._range_at(stamp)
                measured = None if value is None else geometry.ground_height(
                    value, position, world_R_carrier, np.array(self.profile.rangefinder_xyz),
                    self.rangefinder_rotation)
                self.range_missed = measured is None
                if measured is not None:
                    ground_z = measured

        sightings = []
        for d in detections:
            target = self.targets[d.target]
            if not target.alert:
                continue
            x1, y1, x2, y2 = d.box
            point = None
            if pose is not None:
                u, v = (x1 + x2) / 2, (y1 + y2) / 2
                if distortion:
                    u, v = geometry.undistort_pixel(u, v, intrinsics, distortion,
                                                    self.distortion_model)
                point = geometry.pixel_to_plane(u, v, intrinsics, camera_position,
                                                camera_rotation,
                                                ground_z + target.center_height_m,
                                                self.max_range)
                if point is None:
                    continue  # au-dessus de l'horizon ou trop loin
                point = tuple(point)
            crop, box = crop_around(bgr, d.box)
            frame = bgr.copy()
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 3)
            sightings.append(Sighting(d.target, d.score, point, crop, box, encode_jpeg(frame)))
        return self.dedup.add_frame(stamp, sightings)

    def health(self, now):
        """{entrée: 'ok', 'stale' ou 'absent'}. Absent : désactivée ou jamais reçue."""
        profile = self.profile
        inputs = {
            "camera": (profile.image_topic, profile.camera_timeout_s),
            "camera_info": (profile.camera_info_topic, profile.camera_info_timeout_s),
            "pose": (profile.pose_topic, profile.pose_timeout_s),
        }
        # Facultatif : n'apparaît que déclaré, pour ne pas l'annoncer « absent » partout.
        if profile.rangefinder_topic is not None:
            inputs["rangefinder"] = (profile.rangefinder_topic, profile.rangefinder_timeout_s)
        # Reçue mais inutilisée (autre horloge, autre résolution) : ne pas l'annoncer « ok ».
        unused = {"rangefinder": self.range_missed, "camera_info": self.size_mismatch}
        health = {}
        for name, (topic, timeout) in inputs.items():
            if topic is None or name not in self.arrivals:
                health[name] = "absent"
            else:
                fresh = now - self.arrivals[name] <= timeout and not unused.get(name)
                health[name] = "ok" if fresh else "stale"
        return health

    def status(self, drone_id, now, detector_ok, pending_uploads):
        """Battement de coeur, message de POST /api/v1/status."""
        health = self.health(now)
        position, yaw = None, None
        if health["pose"] == "ok" and self.last_pose is not None:
            position = dict(zip("xyz", self.last_pose[0]))
            yaw = self.last_pose[1]
        return {"drone_id": drone_id, "position": position, "yaw": yaw, "sensors": health,
                "detector": "ok" if detector_ok else "absent",
                "pending_uploads": pending_uploads}
