"""V3 team RGB-D measurement helpers (selected functions)."""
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
    return float(np.median(valid)) if valid.size >= max(min_count, min_ratio * roi.size) else None


def pixel_to_camera(u, v, z, k):
    """픽셀 (u, v) 와 거리 z(m) → 카메라 광학 좌표 (X, Y, Z) m. k 는 3x3 내부값 (강사 3_3 코드와 같은 식)."""
    fx, fy, cx, cy = k[0][0], k[1][1], k[0][2], k[1][2]
    return (u - cx) * z / fx, (v - cy) * z / fy, z
