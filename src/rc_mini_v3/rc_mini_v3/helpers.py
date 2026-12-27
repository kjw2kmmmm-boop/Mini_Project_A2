"""amr_controller 가 쓰는 계산 함수. ROS 없이 동작해서 pytest로 바로 시험한다.

- OAK-D: YOLO 박스 고르기, 박스 가운데 depth, 픽셀 → 카메라 3D (강사 3_3 코드와 같은 식)
- 접근: RC카 앞 목표점, 가까우면 멈춤 / 멀어지면 다시 출발
- 2차 탐색: RC카를 놓쳤을 때 다음에 할 일 (마지막으로 본 곳으로 가기 → 한 바퀴 돌기 → 멈춰 기다리기)

v2 에 있던 웹캠 함수(호모그래피, 등록 구역)는 뺐다. 웹캠은 김건영님 rc_vision_node 가 맡는다.
"""
import math

import numpy as np


def best_box(result, class_name, conf_min):
    """YOLO 결과 한 장에서 class_name 중 신뢰도가 가장 높은 박스 (x1, y1, x2, y2, conf). 없으면 None."""
    best = None
    for box in result.boxes:
        conf = float(box.conf[0])
        if result.names[int(box.cls[0])] != class_name or conf < conf_min:
            continue
        if best is None or conf > best[4]:
            x1, y1, x2, y2 = (int(value) for value in box.xyxy[0].tolist())
            best = (x1, y1, x2, y2, conf)
    return best


def depth_to_metres(image, encoding):
    """기존 V3 RGB-D 콜백의 거리 단위 변환을 독립 계산 함수로 분리한다.

    16UC1은 mm, 32FC1은 이미 m. 원본 CvBridge 배열은 건드리지 않고 float32로 변환한다.
    기존 콜백의 인코딩별 처리(다른 인코딩 포함)를 그대로 유지한다.
    """
    depth = image.astype(np.float32)
    if encoding == '16UC1':
        depth /= 1000.0
    return depth


def box_depth_m(depth_m, box, roi_fraction, min_m, max_m, min_count=20, min_ratio=0.3):
    """박스 가운데 roi_fraction 크기 영역의 depth(m) 중앙값. 유효한 값이 min_count 개나 min_ratio 비율에 못 미치면 None.

    강사 코드는 박스 가운데 한 픽셀을 쓰는데, 한 픽셀은 0(측정 실패)이 자주 나와서 가운데 영역의 중앙값을 쓴다.
    :param depth_m: depth 영상 (m 단위 float 배열). 0, NaN, inf 는 측정 실패
    :param box: (x1, y1, x2, y2, ...) depth 영상 기준 px
    """
    x1, y1, x2, y2 = box[:4]
    center_u, center_v = (x1 + x2) / 2, (y1 + y2) / 2
    half_w = max(1, int((x2 - x1) * roi_fraction / 2))
    half_h = max(1, int((y2 - y1) * roi_fraction / 2))
    roi = depth_m[max(0, int(center_v) - half_h):int(center_v) + half_h + 1,
                  max(0, int(center_u) - half_w):int(center_u) + half_w + 1]
    valid = roi[(roi > min_m) & (roi < max_m)]
    # [12-24 수정] 유효 픽셀 기준을 5개 → 20개 이상이면서 영역의 30 % 이상으로 올렸다.
    # 이유: RC카가 멀면 맞는 거리값은 max_m 을 넘어 버려지고, 잘못된 짧은 값 몇 개만 남아 거리로 쓰일 수 있다.
    # 20개, 30 % 는 팀 거리 시험 코드(OAKD_ROS_Depth_Test 의 sample_box)와 같은 값이다.
    # Boolean indexing은 독립 배열을 생성한다. 중앙값 정렬에 이 배열을 재사용해
    # NumPy의 추가 복사를 줄여도 원본 depth 영상과 다음 프레임은 변하지 않는다.
    return float(np.median(valid, overwrite_input=True)) if valid.size >= max(min_count, min_ratio * roi.size) else None


def pixel_to_camera(u, v, z, k):
    """픽셀 (u, v) 와 거리 z(m) → 카메라 광학 좌표 (X, Y, Z) m. k 는 3x3 내부값 (강사 3_3 코드와 같은 식)."""
    # pinhole 역투영: 광학 좌표계의 z는 카메라 전방 거리(m).
    fx, fy, cx, cy = k[0][0], k[1][1], k[0][2], k[1][2]
    return (u - cx) * z / fx, (v - cy) * z / fy, z


def approach_pose(robot_xy, car_xy, stop_distance_m, obstacles=None, obstacle_clearance_m=0.65):
    """RC카에서 stop_distance_m 떨어진 목표점과, 그 점에서 RC카를 보는 방향 → (x, y, yaw_rad).

    라이다가 낮은 RC카를 못 봐서 RC카 자리를 그대로 목표로 주면 Nav2가 RC카에 부딪힐 수 있다. 그래서 앞에 세운다.
    obstacles(더미 좌표 목록)가 정면 목표점을 가로막으면 RC카 기준 좌/우로 각도를 틀어 가장 가까운 빈 점을 고른다.
    """
    base = math.atan2(robot_xy[1] - car_xy[1], robot_xy[0] - car_xy[0])

    def _candidate(angle_from_car):
        gx = car_xy[0] + stop_distance_m * math.cos(angle_from_car)
        gy = car_xy[1] + stop_distance_m * math.sin(angle_from_car)
        if stop_distance_m <= 0.0:
            yaw = math.atan2(car_xy[1] - robot_xy[1], car_xy[0] - robot_xy[0])
        else:
            yaw = math.atan2(car_xy[1] - gy, car_xy[0] - gx)
        return gx, gy, yaw

    if not obstacles:
        return _candidate(base)

    for deg in (0, 30, 60, 90, 120, 150, 180):
        offsets = (0,) if deg in (0, 180) else (deg, -deg)
        clear = []
        for off in offsets:
            cand = _candidate(base + math.radians(off))
            clearance = min(math.dist(cand[:2], obs) for obs in obstacles)
            if clearance >= obstacle_clearance_m:
                clear.append((clearance, cand))
        if clear:
            return max(clear, key=lambda item: item[0])[1]
    # No clearance-compliant pose: do not send a knowingly blocked goal.
    return None


def approach_step(robot_xy, car_xy, holding, stop_distance_m, resume_margin_m,
                  obstacles=None, obstacle_clearance_m=0.65):
    """접근 한 단계 판단 → (holding, goal). goal 이 None 이면 목표를 보내지 않는다.

    - RC카와 stop_distance_m 안이면 멈춰 기다린다 (holding=True).
    - 기다리는 중에는 stop_distance_m + resume_margin_m 보다 멀어져야 다시 간다 (경계에서 멈춤·출발 반복 방지).
    """
    distance = math.dist(robot_xy, car_xy)
    if distance <= stop_distance_m + (resume_margin_m if holding else 0.0):
        return True, None
    return False, approach_pose(robot_xy, car_xy, stop_distance_m, obstacles, obstacle_clearance_m)


def goal_changed(goal, last_goal, min_change_m):
    """새 목표점이 지난 목표점에서 min_change_m 넘게 바뀌었으면 True (지난 목표가 없어도 True)."""
    return last_goal is None or math.dist(goal[:2], last_goal[:2]) > min_change_m


def search_step(state, task_done, far_from_last):
    """2차 탐색 한 단계 → (할 일, 다음 상태). 할 일은 None, 'goto'(마지막으로 본 곳 앞으로), 'spin'(한 바퀴).

    상태: 'start'(막 놓침) → 'going'(마지막으로 본 곳으로 가는 중) → 'spinning'(제자리 회전) → 'waiting'(멈춰 웹캠 대기)
    - 진행 중인 Nav2 일(이동·회전)이 있으면 끝날 때까지 기다린다. 놓치기 직전의 목표가 곧 마지막으로 본 곳 앞이다.
    - 마지막으로 본 곳까지 가는 것은 한 번만 한다. 못 가도(Nav2 실패) 그 자리에서 돈다 (같은 목표 무한 반복 방지).
    - 한 바퀴 돌아도 못 찾으면 'waiting' 에서 멈춘다. RC카가 다시 보이면 부르는 쪽이 탐색을 끝낸다.
    :param task_done: Nav2 일이 없거나 끝났으면 True
    :param far_from_last: 로봇이 마지막으로 본 곳 앞(정지 거리 + 여유)보다 멀면 True
    """
    if state == 'waiting' or not task_done:
        return None, state
    if state == 'spinning':
        return None, 'waiting'
    if state == 'start' and far_from_last:
        return 'goto', 'going'
    return 'spin', 'spinning'


def search_spin_rad(robot_pose, last_xy, spin_rad, last_pixel_x=None, image_width=None):
    """마지막으로 본 위치가 로봇 기준 왼쪽이면 +spin_rad(반시계), 오른쪽이면 -spin_rad(시계)를 반환한다."""
    if last_pixel_x is not None and image_width:
        return abs(spin_rad) if last_pixel_x < image_width / 2.0 else -abs(spin_rad)
    rx, ry, robot_yaw = robot_pose
    target_yaw = math.atan2(last_xy[1] - ry, last_xy[0] - rx)
    diff = math.remainder(target_yaw - robot_yaw, math.tau)
    return -abs(spin_rad) if diff < 0.0 else abs(spin_rad)
