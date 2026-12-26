"""V3 target selection and tracking policy; no ROS or motor access.

A decision is a request, not a permission. Caller must validate Costmap,
action lifecycle, actual stop evidence and safety gate before execution.
"""
from dataclasses import dataclass
from math import dist, isfinite
from .contracts import fresh

@dataclass(frozen=True)
class Observation:
    xy: tuple
    stamp: float
    confidence: float

@dataclass(frozen=True)
class Intent:
    kind: str
    target: tuple | None = None
    source: str = ''

class FollowPolicy:
    def __init__(self, stop_distance=1., resume_margin=.3, lost_timeout=2.,
                 update_min=.3, update_period=1., confidence=.5):
        values = (stop_distance, resume_margin, lost_timeout, update_min, update_period)
        if not all(isfinite(v) and v > 0 for v in values) or not 0 <= confidence <= 1:
            raise ValueError('invalid follow configuration')
        self.stop_distance, self.resume_margin, self.timeout, self.update_min, self.period = values
        self.confidence = confidence
        self.reset()

    def reset(self):
        self.webcam = self.oakd = self.last_seen = None
        self.last_goal = None
        self.last_send = -float('inf')
        self.holding = False
        self.search = 'idle'
        self.state = 'WAIT_EXTERNAL'

    def observe(self, source, obs, now):
        if source not in ('webcam', 'oakd'):
            raise ValueError('unknown source')
        if obs is None or not fresh(obs.stamp, now, self.timeout) or not (
            len(obs.xy) == 2 and all(isfinite(v) for v in obs.xy)
            and self.confidence <= obs.confidence <= 1
        ):
            return False  # tolerate dropped detections only within original stamp age
        old = getattr(self, source)
        if old is not None and obs.stamp <= old.stamp:
            return False
        setattr(self, source, obs)
        return True

    def step(self, now, robot_xy, *, started, global_done, task_idle, stopped,
             safety_ok, nav_failed=False):
        if self.state == 'STOPPED':
            return Intent('STOP')
        if nav_failed or not safety_ok:
            self.state = 'STOPPED'
            return Intent('STOP')
        if not started:
            return Intent('STOP')
        if robot_xy is None or len(robot_xy) != 2 or not all(isfinite(v) for v in robot_xy):
            self.state = 'STOPPED'
            return Intent('STOP')
        # Phase 1 requires external map observation; only after confirmed arrival
        # and stop can OAK-D become the preferred continuous source.
        if self.state in ('WAIT_EXTERNAL', 'NAV_GLOBAL', 'STOP_GLOBAL'):
            if self.state == 'NAV_GLOBAL' and not global_done:
                if not self.webcam or not fresh(self.webcam.stamp, now, self.timeout):
                    self.state = 'STOPPED'
                    return Intent('STOP')
                return Intent('WAIT')
            if self.state == 'NAV_GLOBAL':
                self.state = 'STOP_GLOBAL'
            if self.state == 'STOP_GLOBAL':
                if not task_idle or not stopped:
                    return Intent('STOP')
                self.state = 'FOLLOW'
            else:
                if not self.webcam or not fresh(self.webcam.stamp, now, self.timeout):
                    return Intent('WAIT')
                if not task_idle or not stopped:
                    return Intent('STOP')
                self.last_seen = self.webcam
                if dist(robot_xy, self.webcam.xy) <= self.stop_distance:
                    self.state = 'FOLLOW'
                else:
                    self.state = 'NAV_GLOBAL'
                    return Intent('GLOBAL', self.webcam.xy, 'webcam')
        source, obs = next(((s, o) for s, o in (('oakd', self.oakd), ('webcam', self.webcam))
                            if o is not None and fresh(o.stamp, now, self.timeout)), ('', None))
        if obs is None:
            if self.last_seen is None:
                return Intent('STOP')
            self.state = 'SEARCH'
            if not task_idle or not stopped:
                return Intent('CANCEL' if self.search == 'idle' else 'WAIT')
            if self.search == 'idle':
                self.search = 'goto'
                if dist(robot_xy, self.last_seen.xy) > self.stop_distance + self.resume_margin:
                    return Intent('SEARCH_GOTO', self.last_seen.xy)
            if self.search == 'goto':
                self.search = 'spin'
                return Intent('SPIN')
            self.search = 'waiting'
            self.state = 'WAIT_REACQUIRE'
            return Intent('STOP')
        self.last_seen = obs
        if self.search != 'idle':
            if not task_idle or not stopped:
                return Intent('CANCEL')
            self.search, self.last_goal = 'idle', None
        distance = dist(robot_xy, obs.xy)
        limit = self.stop_distance + (self.resume_margin if self.holding else 0.)
        if distance <= limit:
            self.holding, self.state, self.last_goal = True, 'HOLD', None
            return Intent('STOP' if task_idle else 'CANCEL')
        self.holding, self.state = False, 'FOLLOW'
        changed = self.last_goal is None or dist(self.last_goal, obs.xy) > self.update_min
        if changed and now - self.last_send >= self.period:
            if not task_idle or not stopped:
                return Intent('CANCEL')
            self.last_goal, self.last_send = obs.xy, now
            return Intent('FOLLOW', obs.xy, source)
        return Intent('WAIT')
