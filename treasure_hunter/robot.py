"""
Sensors and velocity commands of the robot, shared by the action executors.

The pose is odometry turned into the frame of locations.yaml: the robot starts in
the 'start' location with yaw start_yaw, and everything is measured from the first
odometry message. This works in Gazebo and on the ROSbot, whose odometry does not
start from zero when the hunt starts.
"""

import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan

from treasure_hunter.aruco import draw_marker, find_markers, image_to_bgr, make_detector
from treasure_hunter.geometry import load_locations, normalize, ramp, yaw_from_quaternion


class RobotInterface(Node):

    def __init__(self):
        super().__init__('robot_interface')
        defaults = {
            'odom_topic': '/odometry/filtered',
            'cmd_vel_topic': '/cmd_vel',
            'image_topic': '/camera/image',
            'image_transport': 'raw',
            'scan_topic': '/scan',
            'use_scan': True,
            'marker_image_topic': '/marker_image',
            'locations_file': '',
            'start_location': 'start',
            'start_yaw': 0.0,
            # scan angle pointing forward: 0 for the erl1 robot, pi on the ROSbot
            'scan_front_angle': 0.0,
            'scan_front_half_width': 0.4,
            'max_linear_accel': 0.5,
            'max_linear_decel': 1.0,
            'max_angular_accel': 1.5,
            'max_angular_decel': 2.5,
            # odometry or camera older than this stops the robot (Wi-Fi gaps on the ROSbot)
            'sensor_timeout': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}

        self.locations = load_locations(self.p['locations_file'])
        sx, sy = self.locations[self.p['start_location']]
        self.start = (sx, sy, float(self.p['start_yaw']))
        self.sensor_timeout = float(self.p['sensor_timeout'])
        self.odom_origin = None
        self.pose = None            # (x, y, yaw) in the locations frame
        self.pose_time = None
        self.front_clearance = math.inf
        self.scan_time = None
        self.markers = []           # markers of the last camera frame, biggest first
        self.frame = None
        self.frame_seq = 0
        self.frame_time = None
        self.markers_at = {}        # location -> ID of the marker found there
        self.marker_location = {}   # ID -> location, as the oracle said

        self.target = (0.0, 0.0)
        self.target_time = 0.0
        self.command = (0.0, 0.0)
        self.last_tick = time.monotonic()
        self.idle_since = None
        self.detect = make_detector()

        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_vel_topic'], 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'treasure_hunter/pose', 10)
        self.marker_image_pub = self.create_publisher(Image, self.p['marker_image_topic'], 10)
        self.create_subscription(Odometry, self.p['odom_topic'], self.on_odom,
                                 qos_profile_sensor_data)
        if self.p['use_scan']:
            self.create_subscription(LaserScan, self.p['scan_topic'], self.on_scan,
                                     qos_profile_sensor_data)
        if self.p['image_transport'] == 'compressed':
            image_topic = self.p['image_topic'].rstrip('/') + '/compressed'
            self.create_subscription(CompressedImage, image_topic, self.on_image,
                                     qos_profile_sensor_data)
        else:
            image_topic = self.p['image_topic']
            self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.create_timer(0.05, self.publish_command)
        self.get_logger().info(
            f'Odometry {self.p["odom_topic"]}, camera {image_topic}, '
            f'scan {self.p["scan_topic"] if self.p["use_scan"] else "off"}, '
            f'commands {self.p["cmd_vel_topic"]}')

    # sensors

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if self.odom_origin is None:
            self.odom_origin = (p.x, p.y, yaw)
        ox, oy, oyaw = self.odom_origin
        # displacement since the start, in the robot frame at the start
        dx, dy = p.x - ox, p.y - oy
        fx = math.cos(oyaw) * dx + math.sin(oyaw) * dy
        fy = -math.sin(oyaw) * dx + math.cos(oyaw) * dy
        sx, sy, syaw = self.start
        x = sx + math.cos(syaw) * fx - math.sin(syaw) * fy
        y = sy + math.sin(syaw) * fx + math.cos(syaw) * fy
        self.pose = (x, y, normalize(syaw + yaw - oyaw))
        self.pose_time = time.monotonic()

        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'locations'
        out.pose.position.x, out.pose.position.y = x, y
        out.pose.orientation.z = math.sin(self.pose[2] / 2.0)
        out.pose.orientation.w = math.cos(self.pose[2] / 2.0)
        self.pose_pub.publish(out)

    def on_scan(self, msg):
        front = float(self.p['scan_front_angle'])
        half = float(self.p['scan_front_half_width'])
        closest = math.inf
        for i, r in enumerate(msg.ranges):
            if not msg.range_min <= r <= msg.range_max:
                continue
            if abs(normalize(msg.angle_min + i * msg.angle_increment - front)) <= half:
                closest = min(closest, r)
        self.front_clearance = closest
        self.scan_time = time.monotonic()

    def on_image(self, msg):
        try:
            image = image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        self.markers = find_markers(self.detect, image)
        self.frame = image
        self.frame_seq += 1
        self.frame_time = time.monotonic()

    def pose_age(self):
        return math.inf if self.pose_time is None else time.monotonic() - self.pose_time

    def frame_age(self):
        return math.inf if self.frame_time is None else time.monotonic() - self.frame_time

    def clearance(self):
        """Free distance in front of the robot; inf without a recent scan."""
        if self.scan_time is None or time.monotonic() - self.scan_time > 1.0:
            return math.inf
        return self.front_clearance

    def publish_marker_image(self, marker):
        if self.frame is None:
            return
        image = draw_marker(self.frame, marker)
        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'camera'
        out.height, out.width = image.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = image.tobytes()
        self.marker_image_pub.publish(out)

    # velocity

    def set_velocity(self, linear, angular):
        """Wanted velocity; it has to be repeated, after 0.3 s without it the robot stops."""
        self.target = (float(linear), float(angular))
        self.target_time = time.monotonic()

    def stop(self):
        self.set_velocity(0.0, 0.0)

    def halt(self):
        """Zero velocity at once, when the process ends (Gazebo keeps the last command)."""
        for _ in range(3):
            self.cmd_pub.publish(Twist())

    def publish_command(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.1)
        self.last_tick = now
        v, w = self.target if now - self.target_time < 0.3 else (0.0, 0.0)
        cv, cw = self.command
        cv = ramp(cv, v, self.p['max_linear_accel'], self.p['max_linear_decel'], dt)
        cw = ramp(cw, w, self.p['max_angular_accel'], self.p['max_angular_decel'], dt)
        self.command = (cv, cw)
        # keep sending zeros for a second after stopping, then stay quiet (teleop works)
        if cv == 0.0 and cw == 0.0 and v == 0.0 and w == 0.0:
            self.idle_since = self.idle_since or now
            if now - self.idle_since > 1.0:
                return
        else:
            self.idle_since = None
        twist = Twist()
        twist.linear.x, twist.angular.z = cv, cw
        self.cmd_pub.publish(twist)
