"""move_to ?r ?from ?to: drive along the roadmap with a go-to-point controller."""

import math
import time

from plansys2_support_py.ActionExecutorClient import ActionExecutorClient
from rclpy.parameter import Parameter

from treasure_hunter.geometry import normalize


class MoveTo(ActionExecutorClient):

    def __init__(self, robot, roadmap):
        super().__init__('move_to_action', 0.05,
                         parameter_overrides=[Parameter('action_name', value='move_to')])
        self.robot = robot
        self.roadmap = roadmap
        tuning = {
            'max_speed': 0.4,           # m/s
            'max_turn': 0.8,            # rad/s
            'heading_gain': 1.5,
            'turn_in_place_error': 0.5,  # rad, above this the robot turns before moving
            'goal_tolerance': 0.15,     # m
            'waypoint_tolerance': 0.3,  # m, intermediate waypoints are not stopped at
            'stop_distance': 0.45,      # m, obstacle in front: wait
            'blocked_timeout': 20.0,    # s
        }
        for name, value in tuning.items():
            self.declare_parameter(name, value)
        self.waypoints = None

    def on_activate(self, state):
        self.waypoints = None
        return super().on_activate(state)

    def on_deactivate(self, state):
        self.robot.stop()
        return super().on_deactivate(state)

    def param(self, name):
        return self.get_parameter(name).value

    def plan_route(self):
        _, origin, goal = self.current_arguments
        names = self.roadmap.path(origin, goal)
        if names is None:
            self.fail(f'no route from {origin} to {goal}')
            return
        x, y, _ = self.robot.pose
        self.waypoints = [(n, self.roadmap.points[n]) for n in names[1:]]
        ox, oy = self.roadmap.points[origin]
        if math.hypot(ox - x, oy - y) > 0.6:
            # not where the plan thinks (e.g. after a failed move): go back to it first
            self.waypoints.insert(0, (origin, (ox, oy)))
        self.index = 0
        points = [(x, y)] + [p for _, p in self.waypoints]
        self.length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        self.started = time.monotonic()
        self.deadline = self.started + 30.0 + 3.0 * self.length / self.param('max_speed')
        self.blocked_since = None
        self.last_feedback = 0.0
        self.get_logger().info(f'Route {origin} -> {goal}: {" -> ".join(names)} '
                               f'({self.length:.1f} m)')

    def fail(self, reason):
        self.robot.stop()
        self.get_logger().error(f'move_to failed: {reason}')
        self.finish(False, 0.0, reason)
        self.waypoints = None

    def do_work(self):
        if self.robot.pose_age() > self.robot.sensor_timeout:
            self.robot.stop()
            self.get_logger().warning('Waiting for odometry', throttle_duration_sec=5.0)
            return
        if self.waypoints is None:
            self.plan_route()
            if self.waypoints is None:
                return
        now = time.monotonic()
        if now > self.deadline:
            self.fail('took too long')
            return

        x, y, yaw = self.robot.pose
        name, (tx, ty) = self.waypoints[self.index]
        last = self.index == len(self.waypoints) - 1
        distance = math.hypot(tx - x, ty - y)
        tolerance = self.param('goal_tolerance') if last else self.param('waypoint_tolerance')
        if distance < tolerance:
            if last:
                self.robot.stop()
                self.get_logger().info(f'Reached {name}')
                self.finish(True, 1.0, f'reached {name}')
                self.waypoints = None
                return
            self.index += 1
            return

        error = normalize(math.atan2(ty - y, tx - x) - yaw)
        max_speed = self.param('max_speed')
        speed = min(max_speed, 0.8 * distance) if last else max_speed
        speed = max(speed, 0.05) * max(0.0, 1.0 - abs(error) / self.param('turn_in_place_error'))
        turn = max(-self.param('max_turn'), min(self.param('max_turn'),
                                                self.param('heading_gain') * error))

        if speed > 0.0 and self.robot.clearance() < self.param('stop_distance'):
            speed = 0.0
            self.blocked_since = self.blocked_since or now
            self.get_logger().warning('Obstacle in front, waiting', throttle_duration_sec=3.0)
            if now - self.blocked_since > self.param('blocked_timeout'):
                self.fail('path blocked')
                return
        else:
            self.blocked_since = None
        self.robot.set_velocity(speed, turn)

        if now - self.last_feedback > 0.5:
            self.last_feedback = now
            left = distance + sum(math.dist(a, b) for a, b in zip(
                [p for _, p in self.waypoints[self.index:]],
                [p for _, p in self.waypoints[self.index + 1:]]))
            done = 1.0 - left / self.length if self.length > 0 else 1.0
            self.send_feedback(max(0.0, min(0.99, done)), f'towards {name}')
