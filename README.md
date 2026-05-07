# Doob-E

Doosan Robotics Clean up Robot Doobby aka Doob-E lol

---

## 📦 HIG 브랜치에 추가된 내용

이 브랜치(`HIG`)에는 YOLOv8-OBB 객체 탐지 모델 학습 결과 **여섯 세트** 가 포함되어 있습니다 (5번째는 데이터셋 이상으로 폐기 처리).

### 1. `src/vision_duck/vision_duck/Doob-E/` — yolov8n-obb (nano) [1번째]

학습 데이터셋과 nano 모델 학습 결과.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8n-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | **0.984** |
| mAP@0.5-0.95 | **0.899** |
| 학습 시간 | ≈ 15분 |
| 모델 가중치 위치 | `Doob-E/train_20260506_105139/weights/best.pt` (~6 MB) |

### 2. `src/vision_duck/vision_duck/Doob-E1/` — yolov8m-obb (medium) [2번째]

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8m-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | **0.985** |
| mAP@0.5-0.95 | **0.911** |
| 학습 시간 | ≈ 45분 |
| 모델 가중치 위치 | `Doob-E1/train_20260506_113001/weights/best.pt` (~51 MB) |

### 3. `src/vision_duck/vision_duck/Doob-E2/` — yolov8m-obb + 13_HAND 데이터 보강 [3번째]

Doob-E1 데이터셋에 **13_HAND 인스턴스를 약 60개 추가** (44 → 104) 한 후 재학습.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8m-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | 0.982 |
| **mAP@0.5-0.95** | **0.914 (정점)** |
| **13_HAND mAP@0.5** | **0.995** |
| 학습 시간 | ≈ 49분 |
| 모델 가중치 위치 | `Doob-E2/train_20260506_150831/weights/best.pt` (~51 MB) |

### 4. `src/vision_duck/vision_duck/Doob-E3/` — yolov8m-obb + 회전 증강 [4번째]

Doob-E2 데이터셋에 **시계/반시계/180°/-15~15° 회전 증강 (2배)** 적용.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8m-obb (사전학습) |
| Epoch | 100 |
| mAP@0.5 | 0.983 |
| mAP@0.5-0.95 | 0.911 |
| **Driver mAP@0.5** | **0.958 (4회 학습 만에 첫 개선)** |
| 학습 시간 | ≈ 77분 |
| 모델 가중치 위치 | `Doob-E3/train_20260506_165745/weights/best.pt` (~51 MB) |

### 5. ~~`src/vision_duck/vision_duck/Doob-E4/`~~ — **폐기 처리** [5번째]

> ⚠️ **이 학습은 데이터셋 이상 (의도치 않게 33 클래스 포함) 으로 폐기 처리되었습니다. 이력 보존을 위해 파일은 유지되지만 운영에 사용하지 마세요.**

| 항목 | 값 |
|---|---|
| 의도 | -15~15° 회전 + 상하좌우 반전 증강 (3배) |
| 실제 결과 | 데이터셋에 18 신규 클래스가 의도치 않게 포함 → 33 클래스로 학습 |
| mAP@0.5 | 0.860 (평균 희석 효과) |
| 모델 가중치 위치 | `Doob-E4/train_20260506_210133/weights/best.pt` (~51 MB, 사용 비권장) |

### 6. `src/vision_duck/vision_duck/Doob-E5/` — yolov8m-obb + 회전+반전+블러 증강 [6번째] ⭐ 최신

Doob-E2 데이터셋에 **-15~15° 회전 + 상하좌우 반전 + 3px 블러 증강 (3배)** 적용.

| 항목 | 값 |
|---|---|
| 베이스 모델 | yolov8m-obb (사전학습) |
| Epoch | 76 / 100 (조기 종료, patience=20) |
| **mAP@0.5** | **0.984** |
| **Best mAP@0.5** | **0.988 (e22, 6회 학습 정점)** |
| mAP@0.5-0.95 | 0.903 |
| **Box-end mAP@0.5** | **0.994 (4회 학습 천장 돌파)** |
| **Driver mAP@0.5** | **0.993 (4회 학습 천장 돌파)** |
| **13_HAND mAP@0.5** | **0.995 (회복)** |
| 13_HAND/Z 계열/R 계열 FP | **0** |
| 학습 시간 | ≈ 129분 |
| 모델 가중치 위치 | `Doob-E5/train_20260507_102647/weights/best.pt` (~51 MB) |

**핵심 성과:**
- ✅ **Box-end 0.961 → 0.994 (+0.033)** — 1~4회 학습 동안 0.95~0.97 천장에 갇혀있던 클래스 마침내 돌파
- ✅ **Driver 0.958 → 0.993 (+0.035)** — 마찬가지로 천장 돌파
- ✅ **13_HAND 0.984 → 0.995** 회복 + FP=0
- ✅ **Box-end FP 9% → 4%**

**부작용 (다음 학습 시 개선 필요):**
- ⚠️ Hammer mAP@0.5: 0.994 → 0.959 (블러 증강의 미세 텍스처 손상 가설)
- ⚠️ Monkey FP: 11% → 17% (4회·6회 연속 악화 — 라벨 시스템적 문제 가능성)
- ⚠️ 03_B_R_N FP: ~0 → 17% (블러로 형태 모호화)
- ⚠️ Driver FP: 4% → 12% (mAP 는 개선됐지만 FP 동반 증가)

---

## 📊 6회 학습 결과 비교

| 지표 | 1회 (n) | 2회 (m) | 3회 (m+H) | 4회 (m+회전2×) | ~~5회 (폐기)~~ | **6회 (m+증강3×)** |
|---|---:|---:|---:|---:|---:|---:|
| 최종 mAP@0.5 | 0.984 | **0.985** | 0.982 | 0.983 | ~~0.860~~ | **0.984** |
| Best mAP@0.5 | 0.985 | 0.987 | 0.987 | 0.986 | ~~0.862~~ | **0.988** |
| mAP@0.5-0.95 | 0.899 | 0.911 | **0.914** | 0.911 | ~~0.786~~ | 0.903 |
| Box-end mAP@0.5 | 0.967 | 0.965 | 0.967 | 0.961 | ~~-~~ | **0.994** |
| Driver mAP@0.5 | 0.948 | 0.951 | 0.948 | 0.958 | ~~-~~ | **0.993** |
| Hammer mAP@0.5 | **0.994** | 0.992 | 0.992 | **0.994** | ~~-~~ | 0.959 |
| 13_HAND mAP@0.5 | 0.987 | 0.990 | **0.995** | 0.984 | ~~-~~ | **0.995** |
| Box-end FP | 18% | 7% | 6% | 9% | ~~-~~ | **4%** |
| Hammer FP | **4%** | 10% | 13% | 12% | ~~-~~ | 8% |
| Monkey FP | **3%** | 5% | 4% | 11% | ~~-~~ | 17% |
| 학습 시간 | 15분 | 45분 | 49분 | 77분 | ~~114분~~ | 129분 |
| 종료 epoch | 100 | 100 | 100 | 100 | ~~100~~ | 76 (조기) |

> **요약:** 모델 키우기(n→m), HAND 보강, 회전 증강 까지는 mAP@0.5 0.982~0.985 천장에 갇혀 있었으나, **6회 (회전+반전+블러 3배)** 에 마침내 Box-end·Driver 가 0.99+ 진입하며 Best mAP@0.5=0.988 정점 달성. 다만 Hammer 가 새 약점, Monkey FP 는 4·6회 연속 악화.

---

## 📂 폴더 구조 (HIG 브랜치)

```
src/vision_duck/vision_duck/
├── Doob-E/                              # 1번째: nano 모델
│   ├── data.yaml                        # 클래스 18개 정의
│   ├── train/  valid/  test/            # 데이터셋
│   ├── train_20260506_105139/           # 학습 산출물
│   │   ├── weights/best.pt              # 최고 성능 가중치
│   │   ├── results.csv                  # epoch별 지표
│   │   ├── results.png                  # 학습 곡선
│   │   ├── confusion_matrix.png
│   │   └── BoxPR_curve.png
│   └── val_20260506_105139/             # 검증 산출물
│
├── Doob-E1/                             # 2번째: medium 모델
│   └── ... (동일한 구조)
│
├── Doob-E2/                             # 3번째: medium + HAND 보강 ⭐
│   └── ...
│
├── Doob-E3/                             # 4번째: medium + 회전 증강 (2배)
│   └── ...
│
├── Doob-E4/                             # 5번째 ⚠️ 폐기 (데이터셋 이상)
│   └── ...
│
└── Doob-E5/                             # 6번째: medium + 회전+반전+블러 (3배) ⭐ 최신
    ├── data.yaml
    ├── train/  valid/  test/            # 증강 적용된 train (3배)
    ├── train_20260507_102647/
    │   ├── weights/best.pt              # Box-end·Driver 천장 돌파 모델
    │   └── (동일한 산출물 구조)
    └── val_20260507_102647/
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

# 3. medium + HAND 보강 (mAP@0.5-0.95 정점, 51MB)
model = YOLO("src/vision_duck/vision_duck/Doob-E2/train_20260506_150831/weights/best.pt")

# 4. medium + 회전 증강 (Driver 첫 개선, 51MB)
model = YOLO("src/vision_duck/vision_duck/Doob-E3/train_20260506_165745/weights/best.pt")

# 6. medium + 회전+반전+블러 (공구 인식 최강, 51MB) ⭐ 최신 권장
model = YOLO("src/vision_duck/vision_duck/Doob-E5/train_20260507_102647/weights/best.pt")

# 추론
results = model.predict(source="image.jpg", conf=0.25)
```

용도별 추천:
- **실시간 추론 (로봇·임베디드)** → Doob-E (nano, 1번째)
- **mAP@0.5-0.95 박스 정밀도 우선** → Doob-E2 (3번째)
- **Hammer 인식 우선** → Doob-E (1번째) 또는 Doob-E3 (4번째)
- **공구 인식 (Box-end·Driver) 우선** → **Doob-E5 (6번째) ⭐**
- **HAND 인식 우선** → Doob-E2 (3번째) 또는 Doob-E5 (6번째)
- **종합 균형 (최신)** → **Doob-E5 (6번째) ⭐**

---

## ⚠️ 알려진 약점 (다음 학습 시 보강 필요, 6번째 기준)

| 클래스 | mAP@0.5 | FP | 비고 |
|---|---:|---:|---|
| **Hammer** | **0.959** | 8% | **6회 신규 최약점** — 블러 증강의 부작용 가설 (텍스처 손상) |
| 08_R_H_N | 0.963 | 4% | R 계열 형태 혼동 (지속) |
| Monkey | 0.971 | **17%** | **FP 4·6회 연속 악화** — 라벨 시스템적 문제 가능성 |
| 09_R_R_N | 0.977 | 0% | R 계열 |
| Pliers | 0.984 | 4% | 안정 |
| **03_B_R_N** | 0.994 | **17%** | **mAP 좋지만 FP 신규 급증** (블러 부작용) |
| **01_B_C_N** | 0.993 | 12% | FP 신규 등장 |
| **Driver** | 0.993 | 12% | mAP 천장 돌파했지만 FP 동반 증가 |

### 일곱번째 학습 권장 방향
1. **블러 강도 약화 (3px → 1px 또는 50% 확률 적용)** — Hammer 보호
2. **patience 20 → 30~40** — close_mosaic 단계 도달 보장 (6회는 e76 조기 종료로 못 봄)
3. **`cos_lr=True`** — 정체 방지
4. **Monkey 라벨 무결성 점검** (4·6회 연속 FP 악화 = 데이터 자체 문제 시사)
5. **`imgsz` 640 → 832** — mAP@0.5-0.95 천장 (0.914) 돌파 시도
6. 03_B_R_N · 01_B_C_N FP 케이스 진단 (블러 부작용 확인)

---

## 📝 학습 분석 자료

각 학습의 상세 분석은 `~/교육 시도/` 디렉터리 (저장소 외부) 의 `교육 분석.md`, `추천 전략.md`, 그리고 통합된 `비교 분석.md` 를 참고하세요.
