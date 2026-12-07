# Helpers for finding ArUco tags and turning them into robot poses.

import math

import cv2
import numpy as np


def make_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        return cv2.aruco.ArucoDetector(dictionary)

    class OldDetector:
        def detectMarkers(self, gray):
            return cv2.aruco.detectMarkers(gray, dictionary)

    return OldDetector()


def find_tags(frame, detector, camera_matrix, distortion, marker_size):
    """Return (tag id, position, facing) for each tag, in the camera's optical frame."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    found = []
    if ids is None:
        return found

    # Tag corners in the tag's own frame. ArUco order: top left, top right,
    # bottom right, bottom left.
    half = marker_size / 2
    square = np.array([[-half, half, 0.0], [half, half, 0.0],
                       [half, -half, 0.0], [-half, -half, 0.0]])

    ids = ids.flatten()
    for index in range(len(ids)):
        image_points = corners[index].reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(square, image_points, camera_matrix, distortion,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        rotation, _ = cv2.Rodrigues(rvec)
        facing = rotation[:, 2]
        found.append((int(ids[index]), tvec.flatten(), facing))
    return found


def rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    u = np.array([q[0], q[1], q[2]])
    t = 2.0 * np.cross(u, v)
    return v + q[3] * t + np.cross(u, t)


def to_base(position, facing, transform):
    """Move a tag from the camera frame into base_link. Returns (x, y, yaw)."""
    r = transform.transform.rotation
    t = transform.transform.translation
    q = (r.x, r.y, r.z, r.w)
    point = rotate(q, position) + np.array([t.x, t.y, t.z])
    normal = rotate(q, facing)
    return float(point[0]), float(point[1]), math.atan2(normal[1], normal[0])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def robot_pose_from_tag(tag_map, tag_base):
    """Where the robot is on the map, given where the tag is on the map
    and where the tag is relative to the robot."""
    map_x, map_y, map_yaw = tag_map
    base_x, base_y, base_yaw = tag_base
    yaw = map_yaw - base_yaw
    x = map_x - (math.cos(yaw) * base_x - math.sin(yaw) * base_y)
    y = map_y - (math.sin(yaw) * base_x + math.cos(yaw) * base_y)
    return x, y, wrap(yaw)


def tag_map_pose(robot_map, tag_base):
    """Where the tag is on the map, given where the robot is on the map
    and where the tag is relative to the robot."""
    robot_x, robot_y, robot_yaw = robot_map
    base_x, base_y, base_yaw = tag_base
    x = robot_x + math.cos(robot_yaw) * base_x - math.sin(robot_yaw) * base_y
    y = robot_y + math.sin(robot_yaw) * base_x + math.cos(robot_yaw) * base_y
    return x, y, wrap(robot_yaw + base_yaw)


def average(poses):
    """Average a list of (x, y, yaw). Angles are averaged with sin/cos so
    that 179 and -179 degrees average to 180, not 0."""
    total_x = 0.0
    total_y = 0.0
    total_sin = 0.0
    total_cos = 0.0
    for x, y, yaw in poses:
        total_x += x
        total_y += y
        total_sin += math.sin(yaw)
        total_cos += math.cos(yaw)
    count = len(poses)
    return total_x / count, total_y / count, math.atan2(total_sin, total_cos)
