"""Independent LOCAL image-bottom-left calibration; never a SLAM map.
Save separately from webcam_floor/P1 calibration. Not used by the live node by default.
"""
import argparse
import os
import cv2
import numpy as np

parser = argparse.ArgumentParser(description='Independent image-bottom-left local calibration')
parser.add_argument('--camera-id', type=int, default=3)
parser.add_argument('--output', default='~/.ros/rc_vision/homography_bottom_left.npy')
args = parser.parse_args()
SAVE_PATH = os.path.abspath(os.path.expanduser(args.output))
if os.path.basename(SAVE_PATH) == 'homography.npy' or not SAVE_PATH.endswith('.npy'):
    raise SystemExit('Use a separate *_bottom_left.npy file, not the P1 calibration file')
os.makedirs(os.path.dirname(SAVE_PATH), exist_ok=True)
frame_height = 480

# 1단계용 임시 기준 좌표 (1m x 1m 정사각형)
TEMP_WORLD_PTS = np.array([
    [0.0, 0.0],  # 1번: 두 막대가 만나는 안쪽 교차점
    [1.0, 0.0],  # 2번: 가로 막대 오른쪽 끝 (우측 벽)
    [1.0, 1.0],  # 3번: 뒤쪽 벽과 우측 벽이 만나는 구석 모서리
    [0.0, 1.0],  # 4번: 세로 막대 위쪽 끝 (뒤쪽 벽)
], dtype=np.float32)

clicked_pts = []
H_final = None
hover_xy = (0, 0)

def pixel_to_meter(px, py, H):
    pt = np.array([[[px, py]]], dtype=np.float32)
    world_pt = cv2.perspectiveTransform(pt, H)[0][0]
    return float(world_pt[0]), float(world_pt[1])

def mouse_callback(event, x, y, flags, param):
    global H_final, hover_xy
    hover_xy = (x, y)

    if event == cv2.EVENT_LBUTTONDOWN:
        if len(clicked_pts) < 4:
            clicked_pts.append([x, y])
            print(f"✅ 점 {len(clicked_pts)} 입력됨: 픽셀({x}, {y})")

            if len(clicked_pts) == 4:
                src_pts = np.array(clicked_pts, dtype=np.float32)
                if not cv2.isContourConvex(src_pts.reshape(-1, 1, 2)):
                    clicked_pts.clear()
                    print('Invalid quadrilateral; select the four points again')
                    return
                H_temp, _ = cv2.findHomography(src_pts, TEMP_WORLD_PTS)
                if H_temp is None or not np.isfinite(H_temp).all() or np.linalg.matrix_rank(H_temp) != 3:
                    clicked_pts.clear()
                    print('Invalid homography; select the four points again')
                    return

                # Actual image bottom-left pixel becomes the local origin, not map origin.
                bl_x, bl_y = pixel_to_meter(0, frame_height - 1, H_temp)
                T_shift = np.array([
                    [1.0, 0.0, -bl_x],
                    [0.0, 1.0, -bl_y],
                    [0.0, 0.0,  1.0]
                ], dtype=np.float64)

                H_final = T_shift @ H_temp
                np.save(SAVE_PATH, H_final)

                origin_x, origin_y = pixel_to_meter(0, frame_height - 1, H_final)
                _, top_wall_y = pixel_to_meter(clicked_pts[3][0], clicked_pts[3][1], H_final)

                print("\n🎉 캘리브레이션 및 원점 변환 완료!")
                print(f" - 저장 위치: {SAVE_PATH}")
                print(f" - 좌측 하단 픽셀(0, {frame_height - 1}) 검증 -> X={origin_x:.3f}m, Y={origin_y:.3f}m")
                print(f" - 뒤쪽 벽(4번 점)까지의 Y거리 -> {top_wall_y:.3f}m")
                print("이제 마우스를 움직이거나 클릭하면 좌측 하단 기준(m) 좌표가 표시됩니다. ('r': 초기화, 'q': 종료)\n")
        else:
            wx, wy = pixel_to_meter(x, y, H_final)
            print(f"📍 클릭 픽셀({x}, {y}) -> X = {wx:.3f} m, Y = {wy:.3f} m")

# Local diagnostic camera; select the actual device explicitly.
CAM_IDX = args.camera_id
cap = cv2.VideoCapture(CAM_IDX)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

if not cap.isOpened():
    print(f"❌ /dev/video{CAM_IDX} 카메라를 열 수 없습니다. 치즈(Cheese) 앱이 켜져 있다면 종료해 주세요.")
    exit()

print(f"✅ /dev/video{CAM_IDX} 카메라 연결 완료!")

WINDOW_NAME = f"Floor Calibration (/dev/video{CAM_IDX})"
cv2.namedWindow(WINDOW_NAME)
cv2.setMouseCallback(WINDOW_NAME, mouse_callback)

guide_msgs = [
    "Click 1: Inner corner (where 2 sticks meet)",
    "Click 2: Right end of horizontal stick (right wall)",
    "Click 3: Top-right wall corner",
    "Click 4: Top end of vertical stick (back wall)"
]

while True:
    ret, frame = cap.read()
    if not ret:
        print("❌ 프레임을 읽어오지 못했습니다.")
        break

    if frame.shape[0] != frame_height:
        frame_height = frame.shape[0]
        clicked_pts.clear()
        H_final = None
    # Display the actual local bottom-left pixel (not the SLAM origin).
    cv2.circle(frame, (0, frame_height - 1), 8, (0, 255, 255), -1)
    cv2.putText(frame, "LOCAL Origin (0.00m, 0.00m)", (10, max(15, frame_height - 12)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

    # 클릭한 기준점 표시
    for i, pt in enumerate(clicked_pts):
        cv2.circle(frame, tuple(pt), 5, (0, 0, 255), -1)
        cv2.putText(frame, f"P{i+1}", (pt[0] + 6, pt[1] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    if len(clicked_pts) == 4:
        pts_poly = np.array(clicked_pts, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(frame, [pts_poly], isClosed=True, color=(255, 200, 0), thickness=2)

    # 안내 문구 및 커서 미터(m) 좌표 표시
    if len(clicked_pts) < 4:
        msg = guide_msgs[len(clicked_pts)]
        color = (0, 200, 255)
    else:
        mx, my = pixel_to_meter(hover_xy[0], hover_xy[1], H_final)
        msg = f"Cursor: X={mx:.2f}m, Y={my:.2f}m  (Reset: 'r' | Quit: 'q')"
        color = (0, 255, 0)

        cursor_label = f"({mx:.2f}m, {my:.2f}m)"
        tx = min(hover_xy[0] + 12, 470)
        ty = max(hover_xy[1] - 10, 55)
        cv2.putText(frame, cursor_label, (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, cursor_label, (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)

    cv2.putText(frame, msg, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(frame, msg, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2, cv2.LINE_AA)

    cv2.imshow(WINDOW_NAME, frame)

    key = cv2.waitKey(1) & 0xFF
    if key in (ord("q"), 27):
        break
    elif key == ord("r"):
        clicked_pts.clear()
        H_final = None
        print("🔄 기준점을 초기화했습니다. 1번 점부터 다시 클릭해 주세요.")

cap.release()
cv2.destroyAllWindows()