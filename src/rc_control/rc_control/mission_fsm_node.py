"""Isolated fake demo. Never publishes a robot velocity or calls Nav2."""
from collections import deque
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rc_interfaces.msg import MissionStatus
from std_srvs.srv import Trigger

from .states import MissionFSM, State

GLOBAL = ['valid_external', 'global_goal_accepted', 'global_nav_succeeded', 'stop_confirmed']
PRECISE = ['valid_local', 'precise_goal_accepted', 'precise_nav_succeeded', 'stop_confirmed']
SCENARIOS = {
    'normal': GLOBAL + PRECISE + ['verify_passed'],
    'already_in_range': GLOBAL + ['local_in_tolerance', 'verify_passed'],
    'local_failure': GLOBAL + ['local_failed'],
    'global_nav_failure': ['valid_external', 'global_goal_accepted', 'nav_failed'],
    'precise_nav_failure': GLOBAL + ['valid_local', 'precise_goal_accepted', 'nav_failed'],
    'verification_failure': GLOBAL + PRECISE + ['verify_failed'],
    'local_timeout': GLOBAL + ['timeout'],
    'stop_timeout': GLOBAL[:-1] + ['timeout'],
}

class FakeMissionNode(Node):
    def __init__(self):
        super().__init__('fake_mission_fsm')
        self.declare_parameter('scenario', 'normal')
        scenario = self.get_parameter('scenario').value
        if scenario not in SCENARIOS:
            raise ValueError(f'unknown scenario: {scenario}')
        self.scenario = scenario
        self.fsm = MissionFSM()
        self.fsm.handle('checks_ok')  # fake evidence only
        self.mission_id = ''
        self.events = deque()
        self.pub = self.create_publisher(MissionStatus, '/rc_car/fake/status', 5)
        self.create_service(Trigger, '/rc_car/fake/start', self.start)
        self.create_service(Trigger, '/rc_car/fake/stop', self.stop)
        self.create_service(Trigger, '/rc_car/fake/reset', self.reset)
        self.create_timer(1.0, self.tick)
        self.get_logger().info('FAKE ONLY: no robot commands; waiting for fake/start')

    def start(self, _req, res):
        res.success = self.fsm.handle('start')
        if res.success:
            self.mission_id = str(uuid4())
            self.events = deque(SCENARIOS[self.scenario])
        res.message = self.fsm.state.value
        return res

    def stop(self, _req, res):
        self.events.clear()
        self.fsm.handle('stop')
        res.success = True
        res.message = 'Fake FSM stopped; not a hardware stop'
        return res

    def reset(self, _req, res):
        res.success = self.fsm.handle('reset')
        if res.success:
            self.events.clear()
            self.mission_id = ''
            self.fsm.handle('checks_ok')
        res.message = self.fsm.state.value
        return res

    def tick(self):
        if self.events:
            previous = self.fsm.state
            event = self.events.popleft()
            if not self.fsm.handle(event):
                self.events.clear()
                self.fsm.handle('fault')
            self.get_logger().info(f'{previous.value} -> {self.fsm.state.value}')
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mission_id = self.mission_id
        msg.state = self.fsm.state.value
        msg.requested_mode = self.fsm.requested_mode
        msg.control_mode = 'STOP'
        msg.motion_allowed = False
        msg.motion_id = ''  # Fake events never own a live Nav2 goal.
        msg.target_detected = False  # Synthetic events are not sensor evidence.
        msg.error_code = self.fsm.error
        msg.message = 'FAKE ONLY; requested mode=' + self.fsm.requested_mode
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FakeMissionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
