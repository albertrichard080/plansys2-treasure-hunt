"""
All the action executors in one process, sharing the robot interface.

They share the odometry, the camera and the velocity publisher, and the ID of
the marker found by search_marker is read by the actions that ask the oracle.
"""

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from treasure_hunter.geometry import Roadmap
from treasure_hunter.move_to import MoveTo
from treasure_hunter.oracle_actions import ClaimTreasure, PickKey, ReadClue
from treasure_hunter.robot import RobotInterface
from treasure_hunter.search_marker import SearchMarker
from treasure_hunter.signals import interrupt_on_signals


def main(args=None):
    # Ctrl+C is handled here, so that a last zero velocity can still be sent
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    interrupt_on_signals()
    robot = RobotInterface()
    robot.declare_parameter('roadmap_file', '')
    roadmap = Roadmap.from_files(robot.p['locations_file'],
                                 robot.get_parameter('roadmap_file').value)
    actions = [
        MoveTo(robot, roadmap),
        SearchMarker(robot),
        ReadClue(robot, robot.locations),
        PickKey(robot),
        ClaimTreasure(robot),
    ]
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(robot)
    for action in actions:
        executor.add_node(action)
        action.trigger_configure()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        robot.halt()
        executor.shutdown(timeout_sec=2.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
