# Doob-E

Doosan Robotics Clean up Robot Doobby aka Doob-E lol

---

## 📦 HIG 브랜치에 추가된 내용

이 브랜치(`HIG`)에는 YOLOv8-OBB 객체 탐지 모델 학습 결과 두 세트가 포함되어 있습니다.

### 1. `src/vision_duck/vision_duck/Doob-E/` — yolov8n-obb (nano)

학습 데이터셋과 nano 모델 학습 결과.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8n-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | **0.984** |
| mAP@0.5-0.95 | **0.899** |
| 학습 시간 | ≈ 15분 |
| 모델 가중치 위치 | `Doob-E/train_20260506_105139/weights/best.pt` (~6 MB) |

### 2. `src/vision_duck/vision_duck/Doob-E1/` — yolov8m-obb (medium)

학습 데이터셋과 medium 모델 학습 결과.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8m-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | **0.985** |
| mAP@0.5-0.95 | **0.911** |
| 학습 시간 | ≈ 45분 |
| 모델 가중치 위치 | `Doob-E1/train_20260506_113001/weights/best.pt` (~51 MB) |

---

## 📂 폴더 구조 (HIG 브랜치)

```
src/vision_duck/vision_duck/
├── Doob-E/                              # nano 모델 데이터셋 + 학습 결과
│   ├── data.yaml                        # 클래스 18개 정의
│   ├── train/  valid/  test/            # 데이터셋 (이미지 + 라벨)
│   ├── train_20260506_105139/           # 학습 산출물
│   │   ├── weights/best.pt              # 최고 성능 가중치
│   │   ├── results.csv                  # epoch별 지표
│   │   ├── results.png                  # 학습 곡선
│   │   ├── confusion_matrix.png
│   │   └── BoxPR_curve.png
│   └── val_20260506_105139/             # 검증 산출물
│
└── Doob-E1/                             # medium 모델 데이터셋 + 학습 결과
    ├── data.yaml
    ├── train/  valid/  test/
    ├── train_20260506_113001/
    │   ├── weights/best.pt
    │   └── (동일한 산출물 구조)
    └── val_20260506_113001/
```

---

## 🏷️ 인식 가능한 객체 18 종

부품 (색상 × 형태):
- `01_B_C_N`, `02_B_H_N`, `03_B_R_N` — Blue 계열
- `04_G_C_N`, `05_G_H_N`, `06_G_R_N` — Green 계열
- `07_R_C_N`, `08_R_H_N`, `09_R_R_N` — Red 계열
- `10_B_Z_B`, `11_G_Z_B`, `12_R_Z_B` — Z 형태

손/공구:
- `13_HAND` — 사람 손
- `Box-end`, `Driver`, `Hammer`, `Monkey`, `Pliers` — 공구류

---

## 🚀 모델 사용법 (간단 예시)

```python
from ultralytics import YOLO

# nano 모델 (빠름)
model = YOLO("src/vision_duck/vision_duck/Doob-E/train_20260506_105139/weights/best.pt")

# 또는 medium 모델 (정확)
model = YOLO("src/vision_duck/vision_duck/Doob-E1/train_20260506_113001/weights/best.pt")

# 추론
results = model.predict(source="image.jpg", conf=0.25)
```

---

## ⚠️ 알려진 약점 (다음 학습 시 보강 필요)

| 클래스 | mAP@0.5 (medium) | 비고 |
|---|---:|---|
| Driver | 0.951 | 가장 약함 — 데이터 다양성 부족 |
| Box-end | 0.965 | False Positive 7% (이전 18% 에서 개선) |
| 08_R_H_N | 0.970 | R 계열 형태 혼동 |
| 13_HAND | — | 데이터 44 인스턴스로 절대량 부족 |
