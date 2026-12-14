"""
Mission controller: plan for the treasure, explore when that is not possible yet.

loop:
    plan (treasure_found): if there is a plan, execute it and stop
    otherwise read the clues known but not read yet: (clue_read l) for every
    (target l) without (clue_read l); none left means the hunt cannot be completed
The knowledge base grows while exploring, because read_clue adds what the oracle says.
"""

import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from plansys2_msgs.action import ExecutePlan
from plansys2_support_py.DomainExpertClient import DomainExpertClient
from plansys2_support_py.ExecutorClient import ExecutorClient
from plansys2_support_py.Parser import Parser
from plansys2_support_py.PlannerClient import PlannerClient
from plansys2_support_py.ProblemExpertClient import ProblemExpertClient
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from treasure_hunter.geometry import load_locations
from treasure_hunter.signals import interrupt_on_signals

TREASURE_GOAL = '(and (treasure_found))'


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')
        self.declare_parameter('locations_file', '')
        self.declare_parameter('robot_name', 'rosbot')
        self.declare_parameter('start_location', 'start')
        self.declare_parameter('first_clue', 'a')
        self.declare_parameter('max_failures', 3)
        self.robot = self.get_parameter('robot_name').value
        self.locations = load_locations(self.get_parameter('locations_file').value)
        self.pose = None
        self.create_subscription(PoseStamped, 'treasure_hunter/pose', self.on_pose, 10)

        self.domain_expert = DomainExpertClient(self)
        self.problem_expert = ProblemExpertClient(self)
        self.planner = PlannerClient(self)
        self.plan_executor = ExecutorClient(self)

    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y)

    # knowledge base

    def add_fact(self, fact):
        self.problem_expert.add_problem_predicate(Parser.node_from_string_predicate(fact))

    def remove_fact(self, fact):
        self.problem_expert.remove_problem_predicate(Parser.node_from_string_predicate(fact))

    def facts(self):
        return [Parser.node_to_string(p) for p in self.problem_expert.get_problem_predicates()]

    def locations_with(self, predicate):
        found = set()
        for p in self.problem_expert.get_problem_predicates():
            if p.name == predicate:
                found.add(p.parameters[-1].name)
        return found

    def init_knowledge(self):
        self.problem_expert.clear_problem_knowledge()
        self.problem_expert.add_problem_instance(Parser.param_from_string(self.robot, 'robot'))
        for name in self.locations:
            self.problem_expert.add_problem_instance(Parser.param_from_string(name, 'location'))
        start = self.get_parameter('start_location').value
        first = self.get_parameter('first_clue').value.lower()
        for fact in [f'(robot_at {self.robot} {start})', f'(robot_free {self.robot})',
                     f'(target {first})']:
            self.add_fact(fact)
        self.get_logger().info(f'Initial state: {" ".join(self.facts())}')

    def repair_after_failure(self):
        """Make the knowledge base usable again after an action failed half way."""
        facts = self.facts()
        self.add_fact(f'(robot_free {self.robot})')
        # the marker has to be searched again, also if the failed action came after it
        for fact in facts:
            if fact.startswith('(marker_in_view '):
                self.remove_fact(fact)
        if not any(f.startswith('(robot_at ') for f in facts):
            # a move was interrupted: the robot is where its odometry says
            names = [n for n in self.locations]
            if self.pose is not None:
                x, y = self.pose
                here = min(names, key=lambda n: math.hypot(self.locations[n][0] - x,
                                                           self.locations[n][1] - y))
            else:
                here = self.get_parameter('start_location').value
            self.add_fact(f'(robot_at {self.robot} {here})')
            self.get_logger().warning(f'Robot placed at the closest location, {here}')

    # planning

    def plan_for(self, goal):
        self.problem_expert.add_problem_goal(Parser.tree_from_string(goal))
        return self.planner.get_plan(self.domain_expert.get_domain(),
                                     self.problem_expert.get_problem())

    def execute(self, plan):
        lines = [f'  {item.time:6.2f}: {item.action}  [{item.duration:.0f}]'
                 for item in plan.items]
        self.get_logger().info('Plan:\n' + '\n'.join(lines))
        if not self.plan_executor.start_plan_execution(plan):
            return False
        while rclpy.ok() and self.plan_executor.execute_and_check_plan(verbose=False):
            time.sleep(0.2)
        result = self.plan_executor.get_result()
        if result is None:
            return False
        for status in result.action_execution_status:
            if status.status == status.FAILED:
                self.get_logger().error(
                    f'{status.action_full_name} failed: {status.message_status}')
        return result.result == ExecutePlan.Result.SUCCESS

    def run(self):
        self.init_knowledge()
        failures = 0
        max_failures = self.get_parameter('max_failures').value
        round_number = 0
        while rclpy.ok():
            round_number += 1
            targets = self.locations_with('target')
            read = self.locations_with('clue_read')
            self.get_logger().info(f'Round {round_number}: clues known {sorted(targets)}, '
                                   f'read {sorted(read)}')
            plan = self.plan_for(TREASURE_GOAL)
            if plan is not None:
                self.get_logger().info('The treasure can be reached: executing the final plan')
                goal = TREASURE_GOAL
            else:
                unread = sorted(targets - read)
                if not unread:
                    self.get_logger().error('No plan for the treasure and no clue left to read: '
                                            'the hunt cannot be completed')
                    return False
                goal = '(and ' + ' '.join(f'(clue_read {loc})' for loc in unread) + ')'
                self.get_logger().info(f'Not enough information yet, exploring: {goal}')
                plan = self.plan_for(goal)
                if plan is None:
                    self.get_logger().error(f'No plan for {goal}')
                    return False
            if self.execute(plan):
                if goal == TREASURE_GOAL:
                    self.get_logger().info('Treasure found! The hunt is over.')
                    return True
                continue
            failures += 1
            self.get_logger().error(f'Plan failed ({failures}/{max_failures})')
            if failures >= max_failures:
                return False
            self.repair_after_failure()
        return False

    def destroy_node(self):
        for client in (self.domain_expert, self.problem_expert, self.planner, self.plan_executor):
            client.destroy()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    interrupt_on_signals()
    node = MissionController()
    # the pose subscription is served in the background while run() plans and waits
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(timeout_sec=2.0)
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
