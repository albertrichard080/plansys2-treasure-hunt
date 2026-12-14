import cv2
import numpy as np
import pytest

from treasure_hunter.aruco import find_markers, image_to_bgr, make_detector


def marker_image(marker_id, size=80):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, size)
    return cv2.aruco.drawMarker(dictionary, marker_id, size)


@pytest.mark.parametrize('marker_id', [1, 2, 3, 4])
def test_detects_the_four_hunt_markers(marker_id):
    image = np.full((240, 320), 255, np.uint8)
    image[80:160, 120:200] = marker_image(marker_id)
    markers = find_markers(make_detector(), image)
    assert [m.id for m in markers] == [marker_id]
    assert markers[0].cx == pytest.approx(160, abs=1)
    assert markers[0].side == pytest.approx(80, abs=2)


def test_biggest_marker_first():
    image = np.full((240, 400), 255, np.uint8)
    image[20:60, 20:60] = marker_image(4, 40)
    image[100:200, 200:300] = marker_image(2, 100)
    assert [m.id for m in find_markers(make_detector(), image)] == [2, 4]


class Msg:
    def __init__(self, image, encoding):
        self.height, self.width = image.shape[:2]
        self.encoding = encoding
        self.step = image.strides[0]
        self.data = image.tobytes()


def test_rgb_image_is_converted_to_bgr():
    rgb = np.zeros((4, 6, 3), np.uint8)
    rgb[..., 0] = 255
    assert image_to_bgr(Msg(rgb, 'rgb8'))[0, 0].tolist() == [0, 0, 255]
