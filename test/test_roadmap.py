import math
import os

import pytest

from treasure_hunter.geometry import Roadmap, normalize, ramp

HERE = os.path.dirname(__file__)
ROADMAP = os.path.join(HERE, '..', 'config', 'treasure_world_roadmap.yaml')
LOCATIONS = {'start': (0.0, -2.0), 'a': (-6.0, -6.0), 'b': (6.0, 6.0),
             'c': (6.0, -6.0), 'd': (-6.0, 6.0)}
# walls of treasure_world.sdf as segments (end points) and half thickness
WALLS = [
    ((-10, 10), (10, 10), 0.15), ((-10, -10), (10, -10), 0.15),
    ((10, -10), (10, 10), 0.15), ((-10, -10), (-10, 10), 0.15),
    ((-4, 0), (4, 0), 0.15),
    ((3, 3.76747), (3, 9.76747), 0.15),
    ((-1.0469 - 2 * math.cos(0.6), -8.58647 - 2 * math.sin(0.6)),
     (-1.0469 + 2 * math.cos(0.6), -8.58647 + 2 * math.sin(0.6)), 0.125),
]


def point_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def segment_segment(a, b, c, d):
    def side(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
        return 0.0
    return min(point_segment(a, c, d), point_segment(b, c, d),
               point_segment(c, a, b), point_segment(d, a, b))


@pytest.fixture
def roadmap(tmp_path):
    locations = tmp_path / 'locations.yaml'
    locations.write_text(''.join(f'{n}: {{x: {x}, y: {y}}}\n' for n, (x, y) in LOCATIONS.items()))
    return Roadmap.from_files(str(locations), ROADMAP)


def test_every_segment_keeps_away_from_the_walls(roadmap):
    for a in roadmap.neighbours:
        for b in roadmap.neighbours[a]:
            pa, pb = roadmap.points[a], roadmap.points[b]
            clearance = min(segment_segment(pa, pb, s, e) - half for s, e, half in WALLS)
            assert clearance > 1.0, f'{a}-{b} passes {clearance:.2f} m from a wall'


def test_every_location_reaches_every_other(roadmap):
    for start in LOCATIONS:
        for goal in LOCATIONS:
            route = roadmap.path(start, goal)
            assert route[0] == start and route[-1] == goal


def test_route_around_the_wall_between_b_and_d(roadmap):
    assert roadmap.path('b', 'd') == ['b', 'ne', 'nw', 'd']


def test_without_edges_everything_is_connected():
    roadmap = Roadmap({'start': (0, 0), 'a': (1, 0), 'b': (2, 2)})
    assert roadmap.path('start', 'b') == ['start', 'b']
    assert roadmap.path('start', 'x') is None


def test_ramp_and_normalize():
    assert ramp(0.0, 0.4, 0.5, 1.0, 0.05) == pytest.approx(0.025)
    assert ramp(0.4, 0.0, 0.5, 1.0, 0.05) == pytest.approx(0.35)
    assert normalize(3 * math.pi) == pytest.approx(math.pi)
