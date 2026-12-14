"""Projection d'un pixel sur le sol, pose du porteur à l'instant d'une image, circuit.

Repère caméra « corps », comme Gazebo : x devant, y à gauche, z en haut.
"""
import bisect
import math

import cv2
import numpy as np

# Au-delà de 45 degrés de la verticale, le télémètre vise un sol trop éloigné du drone.
MIN_BEAM_DOWN = math.cos(math.radians(45))

# Nombres de coefficients acceptés par OpenCV pour chaque modèle de CameraInfo.
DISTORTION_MODELS = {"plumb_bob": (4, 5), "rational_polynomial": (8, 12, 14), "equidistant": (4,)}

# frame_id d'une PoseStamped qui annonce un déplacement : la pose n'est plus connue à partir de là.
MOVING = "moving"


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(q):
    """Quaternion (x, y, z, w) -> matrice de rotation."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pitch_yaw_quat(pitch, yaw):
    """Quaternion (x, y, z, w) d'un lacet suivi d'un tangage (positif vers le bas)."""
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (-sp * sy, sp * cy, cp * sy, cp * cy)


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def intrinsics_from_fov(width, height, horizontal_fov):
    """(fx, fy, cx, cy) d'un sténopé à pixels carrés."""
    f = 0.5 * width / math.tan(0.5 * horizontal_fov)
    return f, f, 0.5 * width, 0.5 * height


def undistort_pixel(u, v, intrinsics, distortion, model):
    """Pixel (u, v) de l'image brute -> pixel du sténopé sans distorsion de mêmes intrinsèques."""
    fx, fy, cx, cy = intrinsics
    matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    point = np.array([[[u, v]]], float)
    lens = cv2.fisheye if model == "equidistant" else cv2
    return tuple(lens.undistortPoints(point, matrix, np.array(distortion, float), P=matrix)[0, 0])


def ground_height(range_m, position, world_R_carrier, sensor_xyz, sensor_rotation):
    """Altitude monde du sol touché par le télémètre, ou None s'il vise trop loin de la verticale.

    Le faisceau est l'axe x du capteur, comme le veut sensor_msgs/Range.
    """
    direction = world_R_carrier @ sensor_rotation[:, 0]
    if direction[2] > -MIN_BEAM_DOWN:
        return None
    origin = np.asarray(position, float) + world_R_carrier @ sensor_xyz
    return float(origin[2] + range_m * direction[2])


def pixel_to_plane(u, v, intrinsics, position, rotation, plane_z, max_range):
    """Point (x, y, z) du plan horizontal vu au pixel (u, v), ou None.

    position et rotation sont celles de la caméra dans le monde (world_T_camera). None si le
    rayon ne descend pas, ne rencontre pas le plan ou le rencontre au-delà de max_range.
    """
    fx, fy, cx, cy = intrinsics
    ray = rotation @ np.array([1.0, (cx - u) / fx, (cy - v) / fy])
    ray /= np.linalg.norm(ray)
    if ray[2] > -1e-6:
        return None
    distance = (plane_z - position[2]) / ray[2]
    if not 0.0 < distance <= max_range:
        return None
    return np.asarray(position, float) + distance * ray


def slerp(q0, q1, alpha):
    dot = float(np.dot(q0, q1))
    if dot < 0:  # q et -q sont la même rotation : on prend l'arc le plus court
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = q0 + alpha * (q1 - q0)
    else:
        angle = math.acos(dot)
        q = math.sin((1 - alpha) * angle) * q0 + math.sin(alpha * angle) * q1
    return q / np.linalg.norm(q)


class PoseBuffer:
    """Poses récentes du porteur, interrogées à l'horodatage d'une image."""

    def __init__(self, horizon_s=10.0, max_gap_s=0.5):
        self.horizon_s, self.max_gap_s = horizon_s, max_gap_s
        self.stamps, self.poses = [], []

    @property
    def latest(self):
        """Horodatage le plus récent reçu, ou None."""
        return self.stamps[-1] if self.stamps else None

    def add(self, stamp, position, quaternion):
        """position None : le porteur se déplace, sa pose est inconnue jusqu'à la suivante."""
        pose = None if position is None else (np.asarray(position, float),
                                              np.asarray(quaternion, float))
        if self.stamps and stamp <= self.stamps[-1]:
            if stamp == self.stamps[-1]:
                if pose is None:
                    self.poses[-1] = None
                return
            # Un recul de l'horloge (simulation relancée) rend l'historique caduc.
            self.stamps.clear()
            self.poses.clear()
        self.stamps.append(stamp)
        self.poses.append(pose)
        while self.stamps[0] < stamp - self.horizon_s:
            del self.stamps[0], self.poses[0]

    def at(self, stamp):
        """(position, quaternion) à l'instant demandé, ou None si la pose n'est pas connue."""
        if not self.stamps:
            return None
        i = bisect.bisect_right(self.stamps, stamp)
        if i == 0 or i == len(self.stamps):
            end = 0 if i == 0 else -1
            return self.poses[end] if abs(stamp - self.stamps[end]) <= self.max_gap_s else None
        before, after = self.stamps[i - 1], self.stamps[i]
        if self.poses[i - 1] is None:
            return None
        if self.poses[i] is None:  # immobile jusqu'à l'annonce du déplacement
            return self.poses[i - 1] if stamp - before <= self.max_gap_s else None
        if after - before > 2 * self.max_gap_s:
            return None
        alpha = (stamp - before) / (after - before)
        (p0, q0), (p1, q1) = self.poses[i - 1], self.poses[i]
        return p0 + alpha * (p1 - p0), slerp(q0, q1, alpha)


def route_pose(waypoints, distance):
    """(x, y, cap) après `distance` mètres sur le circuit fermé passant par les points."""
    legs = [(a, b, math.dist(a, b)) for a, b in zip(waypoints, waypoints[1:] + waypoints[:1])]
    legs = [leg for leg in legs if leg[2] > 0]
    if not legs:
        raise ValueError("il faut au moins deux points distincts")
    distance %= sum(length for _, _, length in legs)
    for (x0, y0), (x1, y1), length in legs:
        if distance <= length:
            break
        distance -= length
    alpha = min(distance / length, 1.0)
    return x0 + alpha * (x1 - x0), y0 + alpha * (y1 - y0), math.atan2(y1 - y0, x1 - x0)
