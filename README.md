# Doob-E

Doosan Robotics Clean up Robot Doobby aka Doob-E lol

---

## 📦 HIG 브랜치에 추가된 내용

이 브랜치(`HIG`)에는 YOLOv8-OBB 객체 탐지 모델 학습 결과 **세 세트** 가 포함되어 있습니다.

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

### 3. `src/vision_duck/vision_duck/Doob-E2/` — yolov8m-obb + 13_HAND 데이터 보강 ⭐

Doob-E1 데이터셋에 **13_HAND 인스턴스를 약 60개 추가** (44 → 104) 한 후 재학습한 결과.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8m-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | 0.982 |
| **mAP@0.5-0.95** | **0.914 (3회 중 최고)** |
| **13_HAND mAP@0.5** | **0.995 (3회 중 최고)** |
| 학습 시간 | ≈ 49분 |
| 모델 가중치 위치 | `Doob-E2/train_20260506_150831/weights/best.pt` (~51 MB) |

**개선 사항:**
- ✅ 13_HAND 정확도 0.96 → 0.98 (데이터 보강 효과 입증)
- ✅ mAP@0.5-0.95 박스 정밀도 0.911 → 0.914

**부작용 (다음 학습 시 개선 필요):**
- ⚠️ Monkey mAP@0.5: 0.976 → 0.960 (HAND 와 시각적 경합)
- ⚠️ Hammer FP 비율: 10% → 13% (학습마다 악화 추세)

---

## 📊 3회 학습 결과 비교

| 지표 | 첫번째 (n) | 두번째 (m) | 세번째 (m+HAND) |
|---|---:|---:|---:|
| mAP@0.5 | 0.984 | **0.985** | 0.982 |
| mAP@0.5-0.95 | 0.899 | 0.911 | **0.914** |
| 13_HAND mAP@0.5 | 0.987 | 0.990 | **0.995** |
| Driver mAP@0.5 | 0.948 | 0.951 | 0.948 |
| Monkey mAP@0.5 | 0.982 | 0.976 | 0.960 |
| Box-end FP | 18% | 7% | 6% |
| Hammer FP | 4% | 10% | 13% |
| 학습 시간 | 15분 | 45분 | 49분 |

> **요약:** 모델 키우기(n→m) 는 박스 정밀도와 Box-end FP 를 크게 개선했고, 13_HAND 데이터 보강은 해당 클래스를 도약시켰지만 Monkey 후퇴라는 부작용도 동반.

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
├── Doob-E1/                             # medium 모델 데이터셋 + 학습 결과
│   ├── data.yaml
│   ├── train/  valid/  test/
│   ├── train_20260506_113001/
│   │   ├── weights/best.pt
│   │   └── (동일한 산출물 구조)
│   └── val_20260506_113001/
│
└── Doob-E2/                             # medium + HAND 보강 데이터셋 ⭐
    ├── data.yaml
    ├── train/  valid/  test/            # 13_HAND 60장 추가됨
    ├── train_20260506_150831/
    │   ├── weights/best.pt              # 박스 정밀도 최고
    │   └── (동일한 산출물 구조)
    └── val_20260506_150831/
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

# 1. nano 모델 (빠름, 6MB)
model = YOLO("src/vision_duck/vision_duck/Doob-E/train_20260506_105139/weights/best.pt")

# 2. medium 모델 (정확, 51MB)
model = YOLO("src/vision_duck/vision_duck/Doob-E1/train_20260506_113001/weights/best.pt")

# 3. medium + HAND 보강 (HAND 인식 최강, 51MB) ⭐ 권장
model = YOLO("src/vision_duck/vision_duck/Doob-E2/train_20260506_150831/weights/best.pt")

# 추론
results = model.predict(source="image.jpg", conf=0.25)
```

용도별 추천:
- 실시간 추론 (로봇·임베디드) → **Doob-E (nano)**
- 일반 정확도 우선 → **Doob-E1 (medium)**
- 손 인식 비중이 큰 작업 → **Doob-E2 (m + HAND)** ⭐

---

## ⚠️ 알려진 약점 (다음 학습 시 보강 필요)

| 클래스 | mAP@0.5 | 비고 |
|---|---:|---|
| **Driver** | 0.948 | 3회 학습 모두 변동 없음 — 데이터 다양성 부족 |
| **Monkey** | 0.960 | 세번째에서 후퇴 — HAND 와 시각적 경합 |
| **Hammer** | (FP=13%) | 3회 연속 FP 악화 (4% → 10% → 13%) — 라벨 정제 필요 |
| 08_R_H_N | 0.964 | R 계열 형태 혼동 |
| 09_R_R_N | 0.967 | R 계열 |
| Box-end | 0.967 | 미세한 약점 (FP 는 18% → 6% 로 크게 개선) |

### 다음 학습 권장 방향
1. **Driver, Monkey, Hammer 동시 데이터 보강** (단일 클래스 보강 시 부작용 확인됨)
2. **Hammer 라벨 무결성 점검** (FP 가 학습마다 증가 = 데이터 자체 문제 시사)
3. Monkey + HAND 가 함께 등장하는 이미지 추가 (시각 경합 해소)
4. `imgsz` 640 → 832 또는 960 으로 증가 (세부 검출력 향상)
