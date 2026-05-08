from ultralytics import YOLO
from datetime import datetime
import os

# ============================================================
# 설정: 학습할 때마다 여기만 바꾸면 됨
# ------------------------------------------------------------
# OBB  학습: project_folder="dobby6", data_subdir="train1", MODE="obb"
# Pose 학습: project_folder="dobby6", data_subdir="train2", MODE="pose"
# ============================================================
project_folder = "dobby6"
data_subdir    = "train2"   # train1 = OBB 1300장 / train2 = Keypoint 60장
MODE           = "pose"     # "obb" or "pose"
# ============================================================

DOOBE_DIR  = "/home/kimd/doobE/src/vision_duck/vision_duck"
DUCK_DIR   = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTPUT_DIR = os.path.join(DUCK_DIR, project_folder)

timestamp  = datetime.now().strftime("%Y%m%d_%H%M%S")
train_name = f"train_{MODE}_{timestamp}"
val_name   = f"val_{MODE}_{timestamp}"

if MODE == "obb":
    base_model = os.path.join(DOOBE_DIR, "yolov8n-obb.pt")
elif MODE == "pose":
    base_model = os.path.join(DOOBE_DIR, "yolov8m-pose.pt")
else:
    raise ValueError(f"MODE는 'obb' 또는 'pose' 만 가능: {MODE}")

data_yaml_path = os.path.join(DOOBE_DIR, project_folder, data_subdir, "data.yaml")

print(f"MODE      : {MODE}")
print(f"모델      : {base_model}")
print(f"데이터    : {data_yaml_path}")
print(f"출력 폴더 : {os.path.join(OUTPUT_DIR, train_name)}")

model = YOLO(base_model)

model.train(
    data=data_yaml_path,
    epochs=150,
    imgsz=640,
    batch=8,
    patience=30,
    project=OUTPUT_DIR,
    name=train_name,
    degrees=90.0,   # 회전 (공구 어느 각도든 대응)
    scale=0.3,      # 크기 변화
    fliplr=0.5,     # 좌우 반전
    hsv_h=0.015,
    hsv_s=0.7,
    hsv_v=0.4,
    translate=0.1,
    mosaic=0.0,     # 소규모 데이터에선 비활성화
    mixup=0.0,
    copy_paste=0.0,
)

model.val(
    project=OUTPUT_DIR,
    name=val_name
)

print(f"\nTrain 결과: {os.path.join(OUTPUT_DIR, train_name)}")
print(f"Val 결과  : {os.path.join(OUTPUT_DIR, val_name)}")
