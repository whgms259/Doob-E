from ultralytics import YOLO
from datetime import datetime
import os

VISION_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTPUT_DIR = os.path.join(VISION_DIR, "dobby6")
DATA_YAML  = os.path.join(OUTPUT_DIR, "train1", "data.yaml")
BASE_MODEL = os.path.join(VISION_DIR, "yolov8m-obb.pt")

timestamp  = datetime.now().strftime("%Y%m%d_%H%M%S")
train_name = f"train_obb_{timestamp}"
val_name   = f"val_obb_{timestamp}"

print(f"모델      : {BASE_MODEL}")
print(f"데이터    : {DATA_YAML}")
print(f"출력 폴더 : {os.path.join(OUTPUT_DIR, train_name)}")

model = YOLO(BASE_MODEL)

model.train(
    data=DATA_YAML,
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
