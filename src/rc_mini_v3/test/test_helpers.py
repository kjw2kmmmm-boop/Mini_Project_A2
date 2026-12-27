"""helpers.py 계산 함수 시험 (ROS 없이). 실행: python3 -m pytest src/rc_mini_v3/test -q"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from rc_mini_v3.helpers import (approach_pose, approach_step, best_box, box_depth_m, goal_changed,
                                pixel_to_camera, search_spin_rad, search_step)


def _result(boxes, names):
    """ultralytics 결과처럼 생긴 가짜 객체."""
    return SimpleNamespace(names=names, boxes=[
        SimpleNamespace(cls=np.array([cls]), conf=np.array([conf]), xyxy=np.array([xyxy], float))
        for cls, conf, xyxy in boxes])


def test_best_box_picks_target_class_with_highest_confidence():
    result = _result([(0, 0.99, (0, 0, 5, 5)), (1, 0.6, (1, 1, 9, 9)), (1, 0.8, (2, 2, 8, 8))],
                     {0: 'dummy', 1: 'rc_car'})
    assert best_box(result, 'rc_car', 0.5) == (2, 2, 8, 8, pytest.approx(0.8))
    assert best_box(result, 'rc_car', 0.9) is None


def test_box_depth_uses_center_median_and_ignores_invalid():
    depth = np.zeros((100, 100), np.float32)
    depth[40:61, 40:61] = 1.5
    depth[50, 50] = 0.0  # 측정 실패 픽셀
    assert box_depth_m(depth, (20, 20, 80, 80), 0.3, 0.2, 5.0) == pytest.approx(1.5)
    assert box_depth_m(np.zeros((100, 100), np.float32), (20, 20, 80, 80), 0.3, 0.2, 5.0) is None
    assert box_depth_m(np.full((100, 100), np.nan, np.float32), (20, 20, 80, 80), 0.3, 0.2, 5.0) is None


def test_box_depth_rejects_few_valid_pixels():
    depth = np.full((100, 100), 5.9, np.float32)  # 5 m 밖 RC카: 맞는 값은 모두 범위 밖
    depth[48:52, 45:55] = 2.5                     # 잘못된 짧은 값 40개 (가운데 영역의 11 %)
    assert box_depth_m(depth, (20, 20, 80, 80), 0.3, 0.2, 5.0) is None


def test_pixel_to_camera():
    k = [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]]
    assert pixel_to_camera(320, 240, 2.0, k) == (0.0, 0.0, 2.0)
    assert pixel_to_camera(420, 140, 2.0, k) == pytest.approx((0.4, -0.4, 2.0))


def test_approach_pose_stops_in_front_and_faces_car():
    assert approach_pose((0.0, 0.0), (2.0, 0.0), 0.7) == pytest.approx((1.3, 0.0, 0.0))
    assert approach_pose((0.0, 0.0), (0.0, 3.0), 1.0) == pytest.approx((0.0, 2.0, math.pi / 2))
    assert approach_pose((0.0, 0.0), (0.0, 3.0), 0.0)[2] == pytest.approx(math.pi / 2)
    assert approach_pose((1.0, 1.0), (0.0, 0.0), 0.0)[2] == pytest.approx(-3 * math.pi / 4)


def test_approach_step_stops_near_and_resumes_with_margin():
    holding, goal = approach_step((0, 0), (2.0, 0), False, 0.7, 0.3)
    assert not holding and goal == pytest.approx((1.3, 0.0, 0.0))
    assert approach_step((0, 0), (0.6, 0), False, 0.7, 0.3) == (True, None)  # 가까움 → 멈춤
    assert approach_step((0, 0), (0.9, 0), True, 0.7, 0.3) == (True, None)   # 아직 1.0 m 안
    holding, goal = approach_step((0, 0), (1.1, 0), True, 0.7, 0.3)          # 멀어짐 → 다시 출발
    assert not holding and goal is not None


def test_goal_changed():
    assert goal_changed((1.0, 1.0, 0.0), None, 0.3)
    assert not goal_changed((1.1, 1.0, 0.0), (1.0, 1.0, 0.0), 0.3)
    assert goal_changed((1.5, 1.0, 0.0), (1.0, 1.0, 0.0), 0.3)


def test_search_waits_for_running_nav2_task():
    # 놓치기 직전 목표(마지막으로 본 곳 앞)로 가는 중이면 끝날 때까지 기다린다
    assert search_step('start', False, True) == (None, 'start')
    assert search_step('spinning', False, False) == (None, 'spinning')


def test_search_goes_to_last_seen_then_spins_then_waits():
    assert search_step('start', True, True) == ('goto', 'going')       # 멀면 마지막으로 본 곳 앞으로
    assert search_step('going', True, True) == ('spin', 'spinning')    # 못 가도 한 번만 가고 그 자리에서 돈다
    assert search_step('spinning', True, False) == (None, 'waiting')   # 한 바퀴 돌아도 못 찾음
    assert search_step('waiting', True, True) == (None, 'waiting')     # 웹캠에서 다시 보일 때까지 멈춤


def test_search_spins_at_once_when_already_near():
    assert search_step('start', True, False) == ('spin', 'spinning')


def test_search_spin_rad_chooses_left_or_right():
    assert search_spin_rad((0.0, 0.0, 0.0), (1.0, 1.0), 6.28) == pytest.approx(6.28)
    assert search_spin_rad((0.0, 0.0, 0.0), (1.0, -1.0), 6.28) == pytest.approx(-6.28)
    assert search_spin_rad((0.0, 0.0, 0.0), (1.0, -1.0), 6.28, last_pixel_x=100, image_width=640) == pytest.approx(6.28)
    assert search_spin_rad((0.0, 0.0, 0.0), (1.0, 1.0), 6.28, last_pixel_x=500, image_width=640) == pytest.approx(-6.28)


def test_approach_pose_shifts_around_blocking_dummy():
    # 로봇 (0, 0), RC카 (2.0, 0), 더미가 정면 0.9m 지점 (1.1, 0.05)에 있을 때
    gx, gy, yaw = approach_pose((0.0, 0.0), (2.0, 0.0), 0.9, obstacles=[(1.1, 0.05)], obstacle_clearance_m=0.65)
    assert math.dist((gx, gy), (2.0, 0.0)) == pytest.approx(0.9)
    assert math.dist((gx, gy), (1.1, 0.05)) >= 0.65
    # 더미가 위(+y) 쪽에 살짝 치우쳐 있으므로 아래(-y) 쪽으로 우회해야 함
    assert gy < 0.0
    # 목표점에서 RC카를 바라보는 방향이어야 함
    assert yaw == pytest.approx(math.atan2(0.0 - gy, 2.0 - gx))


def test_all_dummy_candidates_blocked_returns_no_goal():
    assert approach_pose((0.0, 0.0), (2.0, 0.0), 0.9,
                         obstacles=[(2.0, 0.0)], obstacle_clearance_m=1.0) is None
