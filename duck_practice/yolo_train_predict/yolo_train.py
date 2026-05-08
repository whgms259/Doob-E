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
data_subdir    = "train1"   # train1 = OBB 1300장 / train2 = Keypoint 50장
MODE           = "obb"      # "obb" or "pose"
# ============================================================

VISION_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTPUT_DIR = os.path.join(VISION_DIR, project_folder)

timestamp  = datetime.now().strftime("%Y%m%d_%H%M%S")
train_name = f"train_{MODE}_{timestamp}"
val_name   = f"val_{MODE}_{timestamp}"

if MODE == "obb":
    base_model = os.path.join(VISION_DIR, "yolov8n-obb.pt")
elif MODE == "pose":
    base_model = os.path.join(VISION_DIR, "yolov8n-pose.pt")
else:
    raise ValueError(f"MODE는 'obb' 또는 'pose' 만 가능: {MODE}")

data_yaml_path = os.path.join(OUTPUT_DIR, data_subdir, "data.yaml")

print(f"MODE      : {MODE}")
print(f"모델      : {base_model}")
print(f"데이터    : {data_yaml_path}")
print(f"출력 폴더 : {os.path.join(OUTPUT_DIR, train_name)}")

model = YOLO(base_model)

model.train(
    data=data_yaml_path,
    epochs=100,
    imgsz=640,
    batch=8,
    patience=20,
    project=OUTPUT_DIR,
    name=train_name
)

model.val(
    project=OUTPUT_DIR,
    name=val_name
)

print(f"\nTrain 결과: {os.path.join(OUTPUT_DIR, train_name)}")
print(f"Val 결과  : {os.path.join(OUTPUT_DIR, val_name)}")
