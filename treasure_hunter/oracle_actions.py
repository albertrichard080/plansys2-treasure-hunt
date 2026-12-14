"""read_clue, pick_key and claim_treasure: they all ask the oracle about the marker seen here."""

import time

from plansys2_support_py.ActionExecutorClient import ActionExecutorClient
from plansys2_support_py.Parser import Parser
from plansys2_support_py.ProblemExpertClient import ProblemExpertClient
from rclpy.parameter import Parameter
from treasure_hunt_interfaces.srv import GetClue

from treasure_hunter.knowledge import facts_from_clue, locations_in


class OracleAction(ActionExecutorClient):

    def __init__(self, action, robot):
        super().__init__(f'{action}_action', 0.1,
                         parameter_overrides=[Parameter('action_name', value=action)])
        self.robot = robot
        self.client = self.create_client(GetClue, '/get_clue')
        self.future = None

    def on_activate(self, state):
        self.future = None
        self.asked_at = time.monotonic()
        return super().on_activate(state)

    def do_work(self):
        location = self.current_arguments[1]
        if self.future is None:
            marker_id = self.robot.markers_at.get(location)
            if marker_id is None:
                self.fail(f'no marker was found at {location}')
                return
            if not self.client.service_is_ready():
                if time.monotonic() - self.asked_at > 10.0:
                    self.fail('the oracle (/get_clue) is not running')
                return
            self.marker_id = marker_id
            self.asked_at = time.monotonic()
            self.future = self.client.call_async(GetClue.Request(marker_id=marker_id))
            return
        if not self.future.done():
            if time.monotonic() - self.asked_at > 10.0:
                self.fail('no answer from the oracle')
            return
        answer = self.future.result()
        self.future = None
        if not answer.valid:
            self.fail(f'marker {self.marker_id} is not part of the hunt')
            return
        self.robot.marker_location[self.marker_id] = answer.location.strip().lower()
        if answer.location.strip().lower() != location:
            # the marker of another location was centred: search_marker skips it next time
            self.robot.markers_at.pop(location, None)
            self.fail(f'marker {self.marker_id} belongs to {answer.location}, not {location}')
        else:
            self.answered(location, answer)

    def answered(self, location, answer):
        raise NotImplementedError

    def fail(self, reason):
        self.get_logger().error(f'{self.get_action_name()} failed: {reason}')
        self.finish(False, 0.0, reason)

    def get_action_name(self):
        return self.action_managed


class ReadClue(OracleAction):

    def __init__(self, robot, locations):
        super().__init__('read_clue', robot)
        self.locations = set(locations)
        self.problem_expert = ProblemExpertClient(self)

    def answered(self, location, answer):
        self.get_logger().info(f'Clue at {location} (marker {self.marker_id}): '
                               f'"{answer.description}"')
        for fact in facts_from_clue(answer, location):
            unknown = [loc for loc in locations_in(fact) if loc not in self.locations]
            if unknown:
                self.get_logger().error(f'{fact}: {unknown} not in the locations file, skipped')
                continue
            node = Parser.node_from_string_predicate(fact)
            if self.problem_expert.exist_problem_predicate(node):
                continue
            if self.problem_expert.add_problem_predicate(node):
                self.get_logger().info(f'  new fact {fact}')
            else:
                self.get_logger().error(f'  could not add {fact}')
        self.finish(True, 1.0, answer.description)


class PickKey(OracleAction):

    def __init__(self, robot):
        super().__init__('pick_key', robot)

    def answered(self, location, answer):
        if not answer.key_here:
            self.fail(f'the oracle says the key is not at {location}')
            return
        self.get_logger().info(f'Key picked up at {location}')
        self.finish(True, 1.0, 'key picked up')


class ClaimTreasure(OracleAction):

    def __init__(self, robot):
        super().__init__('claim_treasure', robot)

    def answered(self, location, answer):
        if not answer.treasure_here:
            self.fail(f'the oracle says the treasure is not at {location}')
            return
        self.get_logger().info(f'Treasure claimed at {location}!')
        self.finish(True, 1.0, 'treasure claimed')
