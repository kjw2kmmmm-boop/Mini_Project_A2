"""Pure mission state machine. No device access."""
from enum import Enum

class State(str, Enum):
    CHECKING = 'CHECKING'
    READY = 'READY'
    WAIT_EXTERNAL = 'WAIT_EXTERNAL'
    NAVIGATING = 'NAVIGATING'
    ACQUIRING = 'ACQUIRING'
    FOLLOWING = 'FOLLOWING'
    LOST_HOLD = 'LOST_HOLD'
    FINISHING = 'FINISHING'
    DONE = 'DONE'
    STOPPED = 'STOPPED'

TRANSITIONS = {
    (State.CHECKING, 'checks_ok'): State.READY,
    (State.READY, 'start'): State.WAIT_EXTERNAL,
    (State.WAIT_EXTERNAL, 'valid_external'): State.NAVIGATING,
    (State.NAVIGATING, 'nav_succeeded'): State.ACQUIRING,
    (State.ACQUIRING, 'valid_local'): State.FOLLOWING,
    (State.FOLLOWING, 'target_lost'): State.LOST_HOLD,
    (State.LOST_HOLD, 'valid_local'): State.FOLLOWING,
    (State.FOLLOWING, 'distance_reached'): State.FINISHING,
    (State.FINISHING, 'stop_confirmed'): State.DONE,
    (State.STOPPED, 'reset'): State.CHECKING,
    (State.DONE, 'reset'): State.CHECKING,
}

class MissionFSM:
    def __init__(self):
        self.state = State.CHECKING
        self.error = ''

    def handle(self, event):
        if event in {'stop', 'fault', 'timeout', 'nav_failed'}:
            if self.state == State.STOPPED:
                return False
            self.state = State.STOPPED
            self.error = event.upper()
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
        # Only an abstract request. Actual velocity arbitration is separate.
        return {State.NAVIGATING: 'NAV', State.FOLLOWING: 'FOLLOW'}.get(
            self.state, 'STOP')
