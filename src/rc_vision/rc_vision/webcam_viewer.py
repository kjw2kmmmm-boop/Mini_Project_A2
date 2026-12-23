import os
import cv2
from ultralytics import YOLO

# 1. 전환할 모델 목록 (경로가 존재하는 모델만 자동으로 불러옵니다)
MODEL_LIST = [
    ("yolo26n", "/home/hv-02/Mini_Project_A2/docs/runs/detect/runs/detect/rc_box_v1/weights/best.pt"),
    ("yolo26s", "/home/hv-02/Mini_Project_A2/docs/runs/benchmark/yolo26s/weights/best.pt"),
    ("yolo11n", "/home/hv-02/Mini_Project_A2/docs/runs/benchmark/yolo11n/weights/best.pt"),
    ("yolov8n", "/home/hv-02/Mini_Project_A2/docs/runs/benchmark/yolov8n/weights/best.pt"),
]

# 실제로 파일이 존재하는 모델만 필터링
available_models = [(name, path) for name, path in MODEL_LIST if os.path.exists(path)]
if not available_models:
    print("❌ 지정된 경로에 모델 파일(.pt)이 없습니다. 경로를 확인해 주세요.")
    exit()

# 시작 모델 설정 (yolov8n이 있으면 기본 선택, 없으면 첫 번째 모델 선택)
current_model_idx = next((i for i, (name, _) in enumerate(available_models) if name == "yolov8n"), 0)
current_model_name, current_model_path = available_models[current_model_idx]
model = YOLO(current_model_path)

# 2. 웹캠 연결 (640x480 해상도 고정)
cap = cv2.VideoCapture(2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

if not cap.isOpened():
    print("❌ 웹캠을 열 수 없습니다. 연결 상태나 장치 번호(/dev/video*)를 확인해 주세요.")
    exit()

# 3. 창 및 트랙바(토글/슬라이더) 생성
WINDOW_NAME = "YOLO Real-time Detection"
cv2.namedWindow(WINDOW_NAME)

def nothing(x):
    pass

# Model 트랙바 (0 ~ 모델 개수-1)
if len(available_models) > 1:
    cv2.createTrackbar("Model", WINDOW_NAME, current_model_idx, len(available_models) - 1, nothing)

# Conf 트랙바 (0 ~ 100 -> 실제 적용 시 0.00 ~ 1.00, 초기값 50 = 0.50)
cv2.createTrackbar("Conf (%)", WINDOW_NAME, 50, 100, nothing)

print("✅ 웹캠 뷰어 시작")
print(" - 상단 슬라이더로 모델 및 Conf(%) 실시간 조절 가능")
print(" - 키보드 숫자키(1~4)로도 모델 즉시 전환 가능 / 종료: 'q' 또는 'ESC'")
for idx, (name, _) in enumerate(available_models):
    print(f"   [{idx + 1}] {name}")

while True:
    ret, frame = cap.read()
    if not ret:
        print("❌ 프레임을 읽어오지 못했습니다.")
        break

    # 트랙바에서 현재 설정값 읽기
    conf_val = max(cv2.getTrackbarPos("Conf (%)", WINDOW_NAME) / 100.0, 0.01)
    if len(available_models) > 1:
        selected_idx = cv2.getTrackbarPos("Model", WINDOW_NAME)
        if selected_idx != current_model_idx:
            current_model_idx = selected_idx
            current_model_name, current_model_path = available_models[current_model_idx]
            print(f"🔄 모델 전환 중: {current_model_name}")
            model = YOLO(current_model_path)

    # 4. YOLO 실시간 추론
    results = model.predict(frame, conf=conf_val, imgsz=640, device=0, verbose=False)
    annotated_frame = results[0].plot()

    # 5. 화면 좌측 상단에 현재 모델명과 Conf 값 표시
    info_text = f"Model: {current_model_name} | Conf: {conf_val:.2f}"
    cv2.putText(annotated_frame, info_text, (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(annotated_frame, info_text, (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)

    cv2.imshow(WINDOW_NAME, annotated_frame)

    # 키보드 입력 처리 ('q'/ESC 종료, 숫자키 1~4 모델 전환)
    key = cv2.waitKey(1) & 0xFF
    if key == ord("q") or key == 27:
        break
    elif ord("1") <= key <= ord("9"):
        num_idx = key - ord("1")
        if num_idx < len(available_models) and num_idx != current_model_idx:
            if len(available_models) > 1:
                cv2.setTrackbarPos("Model", WINDOW_NAME, num_idx)

cap.release()
cv2.destroyAllWindows()
