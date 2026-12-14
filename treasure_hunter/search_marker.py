"""search_marker ?r ?l: turn in place until a marker is seen, centre it, remember its ID."""

import math
import time

from plansys2_support_py.ActionExecutorClient import ActionExecutorClient
from rclpy.parameter import Parameter

from treasure_hunter.geometry import normalize


class SearchMarker(ActionExecutorClient):

    def __init__(self, robot):
        super().__init__('search_marker_action', 0.05,
                         parameter_overrides=[Parameter('action_name', value='search_marker')])
        self.robot = robot
        tuning = {
            'turn_speed': 0.5,          # rad/s while looking around
            'centre_gain': 0.8,         # rad/s for a marker at the image border
            'max_centre_turn': 0.35,    # rad/s
            'min_centre_turn': 0.08,    # rad/s, slower than this the ROSbot does not turn
            'centre_tolerance': 0.06,   # fraction of the image half width
            'min_marker_side': 12.0,    # px, smaller ones are too far to be this location's
            'confirm_frames': 3,        # frames in a row with the same ID
            'max_turn_angle': 7.0,      # rad, a bit more than a full turn
        }
        for name, value in tuning.items():
            self.declare_parameter(name, value)
        self.reset()

    def reset(self):
        self.phase = 'turning'
        self.turned = 0.0
        self.last_yaw = None
        self.candidate = None
        self.count = 0
        self.centred = 0
        self.last_seq = None
        self.last_seen = None

    def on_activate(self, state):
        self.reset()
        return super().on_activate(state)

    def on_deactivate(self, state):
        self.robot.stop()
        return super().on_deactivate(state)

    def param(self, name):
        return self.get_parameter(name).value

    def do_work(self):
        robot = self.robot
        if max(robot.pose_age(), robot.frame_age()) > robot.sensor_timeout:
            robot.stop()
            self.get_logger().warning('Waiting for odometry and camera', throttle_duration_sec=5.0)
            return
        yaw = robot.pose[2]
        if self.last_yaw is not None:
            self.turned += abs(normalize(yaw - self.last_yaw))
        self.last_yaw = yaw

        new_frame = robot.frame_seq != self.last_seq
        self.last_seq = robot.frame_seq
        here = self.current_arguments[1]
        markers = [m for m in robot.markers if m.side >= self.param('min_marker_side')
                   and robot.marker_location.get(m.id, here) == here]

        if self.phase == 'turning':
            if new_frame:
                if markers and markers[0].id == self.candidate:
                    self.count += 1
                elif markers:
                    self.candidate, self.count = markers[0].id, 1
                else:
                    self.candidate, self.count = None, 0
            if self.count >= self.param('confirm_frames'):
                self.phase = 'centring'
                self.last_seen = time.monotonic()
                self.get_logger().info(f'Marker {self.candidate} in view, centring it')
            elif self.turned > self.param('max_turn_angle'):
                robot.stop()
                self.get_logger().error('No marker found after a full turn')
                self.finish(False, 0.0, 'no marker found')
                return
            else:
                # slow down once something is in view, so it is not lost while confirming
                speed = self.param('turn_speed') * (0.5 if self.candidate is not None else 1.0)
                robot.set_velocity(0.0, speed)
                self.send_feedback(min(0.9, self.turned / (2 * math.pi)), 'looking around')
            return

        marker = next((m for m in markers if m.id == self.candidate), None)
        now = time.monotonic()
        if marker is None:
            robot.stop()
            if now - self.last_seen > 1.5:
                self.get_logger().warning(f'Lost marker {self.candidate}, looking again')
                self.phase, self.candidate, self.count = 'turning', None, 0
            return
        self.last_seen = now
        half_width = robot.frame.shape[1] / 2.0
        error = (marker.cx - half_width) / half_width
        if abs(error) < self.param('centre_tolerance'):
            robot.stop()
            if new_frame:
                self.centred += 1
            if self.centred >= 2:
                robot.markers_at[self.current_arguments[1]] = marker.id
                robot.publish_marker_image(marker)
                self.get_logger().info(
                    f'Marker {marker.id} found at {self.current_arguments[1]} '
                    f'({marker.side:.0f} px)')
                self.finish(True, 1.0, f'marker {marker.id}')
            return
        self.centred = 0
        limit = self.param('max_centre_turn')
        turn = max(-limit, min(limit, -self.param('centre_gain') * error))
        turn = math.copysign(max(abs(turn), self.param('min_centre_turn')), turn)
        robot.set_velocity(0.0, turn)
