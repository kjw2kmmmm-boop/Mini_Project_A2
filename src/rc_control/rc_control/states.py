"""Pure two-stage mission FSM; no ROS or device access."""
from enum import Enum

class State(str, Enum):
    CHECKING = 'CHECKING'
    READY = 'READY'
    WAIT_EXTERNAL = 'WAIT_EXTERNAL'
    PLAN_GLOBAL = 'PLAN_GLOBAL'
    NAV_GLOBAL = 'NAV_GLOBAL'
    STOP_GLOBAL = 'STOP_GLOBAL'
    ACQUIRE_LOCAL = 'ACQUIRE_LOCAL'
    PLAN_PRECISE = 'PLAN_PRECISE'
    NAV_PRECISE = 'NAV_PRECISE'
    STOP_PRECISE = 'STOP_PRECISE'
    VERIFY = 'VERIFY'
    DONE = 'DONE'
    STOPPED = 'STOPPED'

TRANSITIONS = {
    (State.CHECKING, 'checks_ok'): State.READY,
    (State.READY, 'start'): State.WAIT_EXTERNAL,
    (State.WAIT_EXTERNAL, 'valid_external'): State.PLAN_GLOBAL,
    (State.PLAN_GLOBAL, 'global_goal_accepted'): State.NAV_GLOBAL,
    (State.NAV_GLOBAL, 'global_nav_succeeded'): State.STOP_GLOBAL,
    (State.STOP_GLOBAL, 'stop_confirmed'): State.ACQUIRE_LOCAL,
    (State.ACQUIRE_LOCAL, 'valid_local'): State.PLAN_PRECISE,
    (State.ACQUIRE_LOCAL, 'local_in_tolerance'): State.VERIFY,
    (State.PLAN_PRECISE, 'precise_goal_accepted'): State.NAV_PRECISE,
    (State.NAV_PRECISE, 'precise_nav_succeeded'): State.STOP_PRECISE,
    (State.STOP_PRECISE, 'stop_confirmed'): State.VERIFY,
    (State.VERIFY, 'verify_passed'): State.DONE,
    (State.STOPPED, 'reset'): State.CHECKING,
    (State.DONE, 'reset'): State.CHECKING,
}
FAULTS = {
    'stop': 'STOP_REQUESTED',
    'fault': 'INTERNAL_ERROR',
    'timeout': 'TIMEOUT',
    'nav_failed': 'NAV_FAILED',
    'nav_rejected': 'NAV_REJECTED',
    'no_safe_approach': 'NO_SAFE_APPROACH',
    'local_failed': 'TARGET_LOST',
    'range_invalid': 'RANGE_INVALID',
    'verify_failed': 'VERIFY_FAILED',
    'control_lost': 'CONTROL_LOST',
    'cancelled': 'CANCELLED',
}

class MissionFSM:
    def __init__(self):
        self.state = State.CHECKING
        self.error = ''

    def handle(self, event):
        if event in FAULTS:
            if self.state == State.STOPPED:
                return False
            self.state = State.STOPPED
            self.error = FAULTS[event]
            return True
        next_state = TRANSITIONS.get((self.state, event))
        if next_state is None:
            return False
        self.state = next_state
        if event == 'reset':
            self.error = ''
        return True

    @property
    def requested_mode(self):
        # An abstract request, not an actual movement permit.
        return 'NAV' if self.state in (State.NAV_GLOBAL, State.NAV_PRECISE) else 'STOP'
