from ultralytics import YOLO
import torch

existing_models = {
    "yolo26n": "/home/hv-02/Mini_Project_A2/docs/runs/detect/runs/detect/rc_box_v1/weights/best.pt"
}

models_to_train = [
    "yolo26s.pt",
    "yolo11n.pt",
    "yolov8n.pt"
]

BENCHMARK_DIR = "/home/hv-02/Mini_Project_A2/docs/runs/benchmark"
DATA_YAML = "/home/hv-02/Mini_Project_A2/docs/A_2.v1i.yolov8/data.yaml"

common_args = {
    "data": DATA_YAML,
    "device": 0,
    "epochs": 100,
    "patience": 20,
    "imgsz": 640,
    "batch": 16,
    "cache": True,
    "workers": 4,
    "optimizer": "AdamW",
    "lr0": 0.001,
    "cos_lr": True,
    "close_mosaic": 10,
    "degrees": 0.0,
    "flipud": 0.0,
    "hsv_v": 0.2,
    "seed": 42,
    "project": BENCHMARK_DIR
}

results_summary = []

# 1. 기존 yolo26n 검증
for name, weight_path in existing_models.items():
    print(f"\n📊 기존 [{name}] 모델 성능 측정 중...")
    model = YOLO(weight_path)
    metrics = model.val(data=DATA_YAML, imgsz=640, device=0, project=BENCHMARK_DIR, name=f"{name}_val")
    results_summary.append({
        "model": name,
        "mAP50": metrics.box.map50,
        "mAP50-95": metrics.box.map,
        "precision": metrics.box.mp,
        "recall": metrics.box.mr,
        "speed_ms": metrics.speed["inference"]
    })
    del model
    torch.cuda.empty_cache()

# 2. 나머지 3개 모델 학습 및 검증
for model_name in models_to_train:
    run_name = model_name.replace(".pt", "")
    print(f"\n{'='*50}\n🚀 [{run_name}] 학습을 시작합니다...\n{'='*50}\n")
    
    model = YOLO(model_name)
    model.train(name=run_name, **common_args)
    
    best_model = YOLO(f"{BENCHMARK_DIR}/{run_name}/weights/best.pt")
    metrics = best_model.val(data=DATA_YAML, imgsz=640, device=0, project=BENCHMARK_DIR, name=f"{run_name}_val")
    
    results_summary.append({
        "model": run_name,
        "mAP50": metrics.box.map50,
        "mAP50-95": metrics.box.map,
        "precision": metrics.box.mp,
        "recall": metrics.box.mr,
        "speed_ms": metrics.speed["inference"]
    })
    del model, best_model
    torch.cuda.empty_cache()

# 3. 최종 성능 비교표 출력 및 파일 저장
lines = [
    "=" * 78,
    f"{'Model':<12} | {'mAP50':<8} | {'mAP50-95':<10} | {'Precision':<10} | {'Recall':<8} | {'Speed(ms)':<10}",
    "-" * 78
]
for r in results_summary:
    lines.append(
        f"{r['model']:<12} | {r['mAP50']:.4f}   | {r['mAP50-95']:.4f}     | "
        f"{r['precision']:.4f}     | {r['recall']:.4f}   | {r['speed_ms']:.2f} ms"
    )
lines.append("=" * 78)

report = "\n".join(lines)
print(f"\n{report}\n")

with open(f"{BENCHMARK_DIR}/benchmark_result.txt", "w") as f:
    f.write(report + "\n")
print(f"✅ 비교표 저장 완료: {BENCHMARK_DIR}/benchmark_result.txt")
