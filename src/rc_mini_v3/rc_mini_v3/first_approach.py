"""Webcam approach geometry and bounded asynchronous Nav2 planner probe.

OccupancyGrid costmap: -1 unknown, 99 inscribed, 100 lethal.
No motion commands are issued by this module.
"""
import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def finite_xy(p):
    return len(p) >= 2 and all(math.isfinite(v) for v in p[:2])


class Grid:
    def __init__(self, msg):
        info = msg.info
        self.res = float(info.resolution)
        self.w, self.h = int(info.width), int(info.height)
        p, q = info.origin.position, info.origin.orientation
        self.origin = (p.x, p.y)
        self.yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.data = msg.data
        if (not finite_xy(self.origin) or not math.isfinite(self.yaw)
                or not math.isfinite(self.res) or self.res <= 0 or self.w <= 0
                or self.h <= 0 or len(self.data) != self.w * self.h):
            raise ValueError('invalid costmap')
        # 스냅샷의 원점 자세는 고정: 모든 후보/경로 셀 조회에서 회전값을 재사용한다.
        self._cos, self._sin = math.cos(self.yaw), math.sin(self.yaw)

    def local(self, p):
        dx, dy = p[0]-self.origin[0], p[1]-self.origin[1]
        c, s = self._cos, self._sin
        return (c*dx+s*dy, -s*dx+c*dy)

    def cell(self, p):
        x, y = self.local(p)
        return math.floor(x/self.res), math.floor(y/self.res)

    def cost(self, x, y):
        if not (0 <= x < self.w and 0 <= y < self.h):
            return -1
        # OccupancyGrid는 행 우선 저장이며, 범위 밖/unknown은 통과시키지 않는다.
        # Nav2 PyCostmap2D의 Costmap(uint8)과 비용 스케일/메시지 구조가 다르다.
        return self.data[y*self.w+x]

    def clear(self, cell, threshold):
        c = self.cost(*cell)
        return 0 <= c < threshold

    def disk_clear(self, point, radius):
        """Conservative circumscribed footprint, including cells intersecting the disk."""
        if not finite_xy(point):
            return False
        x, y = self.local(point)
        r = self.res
        # 원에 닿는 모든 셀을 검사하되 반복 계산을 루프 밖으로 이동한다.
        radius_sq = radius*radius
        rows = range(math.floor((y-radius)/r), math.floor((y+radius)/r)+1)
        for i in range(math.floor((x-radius)/r), math.floor((x+radius)/r)+1):
            dx = max(i*r-x, 0., x-(i+1)*r)
            for j in rows:
                dy = max(j*r-y, 0., y-(j+1)*r)
                if dx*dx+dy*dy <= radius_sq and not self.clear((i,j), 100):
                    return False
        # 중심 셀은 기존과 동일하게 inscribed(99)도 허용하지 않는다.
        return self.clear((math.floor(x/r), math.floor(y/r)), 99)

    def line_clear(self, a, b, threshold=100):
        """Grid traversal with corner supercover; inflation alone is not a wall."""
        if not (finite_xy(a) and finite_xy(b)):
            return False
        ax, ay = (v/self.res for v in self.local(a))
        bx, by = (v/self.res for v in self.local(b))
        x, y, tx, ty = math.floor(ax), math.floor(ay), math.floor(bx), math.floor(by)
        if not self.clear((x,y), threshold) or not self.clear((tx,ty), threshold):
            return False
        dx, dy = bx-ax, by-ay
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        vx = ((x+1-ax) if dx > 0 else (ax-x))/abs(dx) if dx else math.inf
        vy = ((y+1-ay) if dy > 0 else (ay-y))/abs(dy) if dy else math.inf
        stepx = 1/abs(dx) if dx else math.inf
        stepy = 1/abs(dy) if dy else math.inf
        while (x,y) != (tx,ty):
            # A coordinate already in the endpoint cell must not cross its far boundary.
            nx, ny = (vx if x != tx else math.inf), (vy if y != ty else math.inf)
            # 격자 모서리를 지나면 양옆 셀도 확인해 대각선 틈 통과를 막는다.
            if abs(nx-ny) <= 1e-10:
                if not self.clear((x+sx,y), threshold) or not self.clear((x,y+sy), threshold):
                    return False
                x, y = x+sx, y+sy
                vx, vy = vx+stepx, vy+stepy
            elif nx < ny:
                x, vx = x+sx, vx+stepx
            else:
                y, vy = y+sy, vy+stepy
            if not self.clear((x,y), threshold):
                return False
        return True


def candidates(robot, car, radius, dummies, clearance):
    """Exactly 12 candidates; prefer smaller angular deviation, then dummy clearance."""
    if not (finite_xy(robot) and finite_xy(car)):
        return []
    # RC카 중심 정지거리 원 위에서 로봇 방향부터 좌우로 후보를 만든다.
    base = math.atan2(robot[1]-car[1], robot[0]-car[0])
    result = []
    for deg in (0,30,60,90,120,150,180):
        group = []
        for off in ((deg,) if deg in (0,180) else (deg,-deg)):
            a = base+math.radians(off)
            x, y = car[0]+radius*math.cos(a), car[1]+radius*math.sin(a)
            gap = min((math.dist((x,y), d) for d in dummies), default=math.inf)
            if gap >= clearance:
                group.append((gap, (x,y,math.atan2(car[1]-y,car[0]-x))))
        result.extend(p for _,p in sorted(group, key=lambda item: -item[0]))
    return result


def valid_goal(grid, goal, car, dummies, clearance, footprint):
    return (grid is not None and finite_xy(goal) and finite_xy(car)
            and all(math.dist(goal[:2], d) >= clearance for d in dummies)
            and grid.disk_clear(goal[:2], footprint)
            and grid.line_clear(goal[:2], car))


def segment_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length_sq = dx*dx+dy*dy
    t = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length_sq)) if length_sq else 0.
    return math.dist(point,(a[0]+t*dx,a[1]+t*dy))


def valid_path(grid, path, goal, car, dummies, clearance, footprint, end_tol, robot):
    if not path or not all(finite_xy(p) for p in path):
        return False
    # Planner 성공만으로 주행을 승인하지 않는다. 시작/끝, 셀, RC카·더미 이격거리 재검증.
    end = path[-1]
    segments = list(zip(path,path[1:])) or [(path[0],path[0])]
    return (math.dist(path[0], robot) <= .3
            and math.dist(end, goal[:2]) <= end_tol
            and valid_goal(grid, end, car, dummies, clearance, footprint)
            and grid.clear(grid.cell(path[0]), 99)
            and all(grid.line_clear(a,b,99) for a,b in segments)
            # The low RC car may not appear in the laser costmap.
            and all(segment_distance(car,a,b) >= footprint+.20 for a,b in segments)
            and all(segment_distance(d,a,b) >= footprint+.15
                    for d in dummies for a,b in segments))


class PlannerProbe:
    """One independent in-flight action. Never overwrite Navigator's action state."""
    def __init__(self, node):
        # Nav2 공식 ComputePathToPose 액션을 직접 비동기 호출한다.
        # BasicNavigator.getPath()는 진행 중인 Navigator의 작업 상태를 바꾸고
        # 응답을 기다리므로, V3에서는 독립 클라이언트로 취소·만료를 관리한다.
        self.client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.send = self.handle = self.result = None
        self.deadline = 0.
        self.discard = self.cancel_sent = False
        self.faulted = False

    @property
    def busy(self):
        return self.send is not None or self.result is not None

    def abort(self):
        if self.busy:
            self.discard = True

    def start(self, goal, timeout):
        if self.faulted or self.busy or not self.client.server_is_ready():
            return False
        msg = ComputePathToPose.Goal()
        msg.goal = goal
        msg.use_start = False  # Planner uses current robot pose.
        msg.planner_id = 'GridBased'
        try:
            self.send = self.client.send_goal_async(msg)
        except Exception:
            self.faulted = True
            return False
        self.deadline = time.monotonic()+timeout
        self.discard = self.cancel_sent = False
        return True

    def poll(self):
        """Return (done, path or None), draining a cancelled/late request before reuse."""
        if not self.busy:
            return False, None
        # 제한 시간을 넘겼거나 목표가 바뀌면 늦은 결과를 폐기하고 액션 종료까지 기다린다.
        if time.monotonic() > self.deadline:
            self.discard = True
        try:
            if self.send is not None:
                if not self.send.done():
                    return False, None
                self.handle = self.send.result()
                self.send = None
                if not self.handle.accepted:
                    self.handle = None
                    return True, None
                self.result = self.handle.get_result_async()
            if self.discard and not self.cancel_sent:
                self.handle.cancel_goal_async()
                self.cancel_sent = True
            if not self.result.done():
                return False, None
            reply = self.result.result()
            path = reply.result.path
            ok = (not self.discard and reply.status == GoalStatus.STATUS_SUCCEEDED
                  and reply.result.error_code == 0 and path.header.frame_id == 'map'
                  and all(p.header.frame_id in ('', 'map') for p in path.poses))
            points = [(p.pose.position.x,p.pose.position.y) for p in path.poses] if ok else None
            self.handle = self.result = None
            return True, points
        except Exception:
            # An unknown outstanding planner action must not trigger a movement.
            self.faulted = True
            self.abort()
            if self.result is not None and not self.result.done():
                return False, None
            self.send = self.handle = self.result = None
            return True, None


class WebcamApproach:
    """Select a fixed-radius webcam goal without blocking the follower loop."""
    def __init__(self, node, param):
        self.node = node
        self.footprint = float(param('first_approach_footprint_radius_m', .21))
        self.max_age = float(param('first_approach_costmap_max_age_sec', 2.5))
        self.timeout = float(param('first_approach_planner_timeout_sec', 2.0))
        self.end_tol = float(param('first_approach_path_endpoint_tol_m', .10))
        if not all(math.isfinite(x) and x > 0 for x in (self.footprint,self.max_age,self.timeout,self.end_tol)):
            raise ValueError('invalid first-approach parameters')
        self.snapshot = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub = node.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.on_map, qos)
        self.probe = PlannerProbe(node)
        self.target = self.pending = self.approved = self.approved_target = None
        self.queue = []
        self.retry_at = 0.
        self.reason = "waiting for costmap"

    def on_map(self, msg):
        try:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            if msg.header.frame_id == self.node.map_frame:
                self.snapshot = (Grid(msg), stamp, time.monotonic())
            else:
                self.snapshot = None
        except (ValueError, TypeError, OverflowError):
            self.snapshot = None

    # ROS 원본 시각과 monotonic 수신 경과시간을 모두 검사한다.
    def grid(self, now):
        sample = self.snapshot
        if sample and -0.2 <= now-sample[1] <= self.max_age and time.monotonic()-sample[2] <= self.max_age:
            return sample[0]
        return None

    def reset(self):
        self.probe.abort()
        self.probe.poll()
        self.target = self.pending = self.approved = self.approved_target = None
        self.queue = []
        self.retry_at = 0.

    def retain(self, now, goal, car, dummies, threshold):
        grid = self.grid(now)
        return (goal is not None and goal == self.approved and self.approved_target is not None
                and math.dist(car,self.approved_target) <= threshold
                and valid_goal(grid,goal,car,dummies,self.node.dummy_clearance_m,self.footprint))

    def select(self, now, robot, car, dummies):
        """후보 선정→비동기 경로 계산→재검증을 분리하여 승인된 목표만 반환한다."""
        grid = self.grid(now)
        clearance = self.node.dummy_clearance_m
        delta = self.node.goal_update_min_m
        if grid is None:
            self.reset()
            self.reason = "global costmap missing, invalid or stale"
            return None
        if self.target is None or math.dist(car,self.target) > delta:
            self.probe.abort()
            self.pending = None
            self.target = car
            self.queue = candidates(robot,car,self.node.stop_distance_m,dummies,clearance)
            self.retry_at = 0.
        done, path = self.probe.poll()
        if done:
            goal, self.pending = self.pending, None
            if (goal is not None and valid_goal(grid,goal,car,dummies,clearance,self.footprint)
                    and valid_path(grid,path,goal,car,dummies,clearance,self.footprint,self.end_tol,robot)):
                self.approved, self.approved_target = goal, self.target
                self.queue = []
                return goal
        if self.probe.busy:
            self.reason = "waiting for planner result or cancellation"
            return None
        while self.queue:
            goal = self.queue.pop(0)
            if not valid_goal(grid,goal,car,dummies,clearance,self.footprint):
                continue
            pose = self.node.navigator.getPoseStamped(goal[:2],math.degrees(goal[2]))
            if self.probe.start(pose,self.timeout):
                self.pending = goal
                self.reason = "checking Nav2 path"
            else:
                self.queue.insert(0,goal)
                self.reason = "planner unavailable or faulted"
            return None
        self.reason = "no validated approach candidate; retrying"
        if now >= self.retry_at:
            self.retry_at = now + self.node.goal_update_period_sec
            self.target = car
            self.queue = candidates(robot,car,self.node.stop_distance_m,dummies,clearance)
        return None
