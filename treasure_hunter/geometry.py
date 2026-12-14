"""Plane geometry for the navigation and search actions."""

import heapq
import math

import yaml


def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def ramp(current, target, accel, decel, dt):
    """Move current toward target by at most accel*dt when speeding up, decel*dt otherwise."""
    speeding_up = abs(target) > abs(current) and target * current >= 0.0
    step = (accel if speeding_up else decel) * dt
    return current + max(-step, min(step, target - current))


def load_locations(path):
    """Read a locations file ({name: {x: .., y: ..}}); names are returned in lower case."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    return {str(name).lower(): (float(p['x']), float(p['y'])) for name, p in data.items()}


class Roadmap:
    """
    Named points and the straight segments the robot may drive along.

    With no edges every pair of points is connected, which is what we want on an
    open floor like the lab. In treasure_world the inner walls are in the way, so
    the roadmap file adds a few waypoints and lists the free segments.
    """

    def __init__(self, points, edges=None):
        self.points = dict(points)
        names = list(self.points)
        if edges:
            self.neighbours = {name: set() for name in names}
            for a, b in edges:
                if a not in self.points or b not in self.points:
                    raise ValueError(f'roadmap edge {a}-{b} uses an unknown point')
                self.neighbours[a].add(b)
                self.neighbours[b].add(a)
        else:
            self.neighbours = {name: set(names) - {name} for name in names}

    @classmethod
    def from_files(cls, locations_file, roadmap_file=''):
        points = load_locations(locations_file)
        edges = []
        if roadmap_file:
            with open(roadmap_file) as f:
                data = yaml.safe_load(f) or {}
            for name, p in (data.get('waypoints') or {}).items():
                points[str(name).lower()] = (float(p['x']), float(p['y']))
            edges = [(str(a).lower(), str(b).lower()) for a, b in data.get('edges') or []]
        return cls(points, edges)

    def distance(self, a, b):
        (xa, ya), (xb, yb) = self.points[a], self.points[b]
        return math.hypot(xb - xa, yb - ya)

    def path(self, start, goal):
        """Shortest list of point names from start to goal (both included), or None."""
        if start not in self.points or goal not in self.points:
            return None
        best = {start: 0.0}
        previous = {}
        queue = [(0.0, start)]
        while queue:
            cost, name = heapq.heappop(queue)
            if name == goal:
                route = [goal]
                while route[-1] != start:
                    route.append(previous[route[-1]])
                return route[::-1]
            if cost > best[name]:
                continue
            for other in self.neighbours[name]:
                new_cost = cost + self.distance(name, other)
                if new_cost < best.get(other, math.inf):
                    best[other] = new_cost
                    previous[other] = name
                    heapq.heappush(queue, (new_cost, other))
        return None

    def nearest(self, x, y, among=None):
        names = among if among is not None else self.points
        return min(names, key=lambda n: math.hypot(self.points[n][0] - x, self.points[n][1] - y))
