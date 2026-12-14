"""ArUco detection for the OpenCV shipped with ROS Humble (4.5) and for newer versions."""

from collections import namedtuple

import cv2
import numpy as np

Marker = namedtuple('Marker', 'id cx cy side')


def make_detector():
    """Return a function image -> (corners, ids, rejected) for DICT_ARUCO_ORIGINAL."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV >= 4.7
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return detector.detectMarkers
    parameters = cv2.aruco.DetectorParameters_create()
    return lambda image: cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)


def find_markers(detect, image):
    """Markers in a BGR or grey image, the biggest (closest) first."""
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect(gray)
    markers = []
    if ids is not None:
        for c, marker_id in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2)
            side = float(np.mean(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)))
            cx, cy = pts.mean(axis=0)
            markers.append(Marker(int(marker_id), float(cx), float(cy), side))
    return sorted(markers, key=lambda m: m.side, reverse=True)


def image_to_bgr(msg):
    """sensor_msgs Image (rgb8, bgr8 or mono8) or CompressedImage to a BGR array."""
    if hasattr(msg, 'format'):
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f'cannot decode a {msg.format!r} image')
        return image
    channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
    if channels is None:
        raise ValueError(f'unsupported image encoding {msg.encoding!r}')
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'mono8':
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    return image.copy()


def draw_marker(image, marker):
    """Green circle and ID around a marker, as in the assignment 1 slides."""
    out = image.copy()
    cx, cy = int(marker.cx), int(marker.cy)
    r = max(5, int(marker.side / 1.4))
    cv2.circle(out, (cx, cy), r, (0, 255, 0), 3)
    cv2.putText(out, f'id {marker.id}', (cx - r, cy - r - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
    return out
