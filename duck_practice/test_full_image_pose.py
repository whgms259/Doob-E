"""Two-model pipeline: OBB (full image) + Pose (full image) → IoU match.

전략:
  1. OBB 모델 → 전체 이미지에서 너트/볼트/공구 탐지
  2. Pose 모델 → 전체 이미지에서 공구 키포인트 탐지
  3. OBB 공구 ↔ Pose 공구를 IoU로 매칭 → 방향 확정
  크롭 없음 → Box-end/겹침 실패 제거

Usage:
    python test_full_image_pose.py [--images 50] [--save] [--conf-obb 0.25] [--conf-pose 0.25]
"""
import argparse
import math
import os
import random
import sys
from pathlib import Path

import cv2
import numpy as np

_DUCK = Path(__file__).parent
OBB_MODEL_PATH  = str(_DUCK / "train_obb_20260507_161000/weights/best.pt")
POSE_MODEL_PATH = str(_DUCK / "dobby6/train_pose_20260508_153449/weights/best.pt")
TRAIN2_ROOT     = Path("/home/kimd/doobE/src/vision_duck/vision_duck/dobby6/train2")

KP_COLOURS = [
    (0, 0, 255),    # kp0 — 꼬리 (빨강)
    (0, 165, 255),  # kp1
    (0, 255, 255),  # kp2
    (0, 255, 0),    # kp3 — 머리 (초록)
]
TOOL_UPPER = {"BOX-END", "BOXEND", "BOX_END", "DRIVER", "HAMMER", "MONKEY", "PLIERS"}


# ── helpers ───────────────────────────────────────────────────────────────────

def _is_tool(name: str) -> bool:
    u = name.upper().strip()
    if u in TOOL_UPPER:
        return True
    parts = u.split("_")
    # sungyu compound type=T
    if len(parts) == 3 and parts[2] == "T":
        return True
    if len(parts) >= 2 and parts[0].isdigit():
        rest = "_".join(parts[1:])
        if rest in TOOL_UPPER:
            return True
        rp = rest.split("_")
        if len(rp) == 3 and rp[2] == "T":
            return True
    return False


def _iou(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2) -> float:
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    if inter == 0:
        return 0.0
    ua = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
    return inter / ua if ua > 0 else 0.0


def _pose_yaw(kps_xy: np.ndarray):
    if kps_xy is None or len(kps_xy) < 4:
        return None
    kp0, kp3 = kps_xy[0], kps_xy[3]
    if np.any(np.isnan([kp0, kp3])):
        return None
    dx, dy = float(kp3[0] - kp0[0]), float(kp3[1] - kp0[1])
    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
        return None
    return math.degrees(math.atan2(dy, dx))


def _draw_arrow(img, kp0, kp3, color=(255, 0, 255), thickness=3):
    cv2.arrowedLine(img,
                    (int(kp0[0]), int(kp0[1])),
                    (int(kp3[0]), int(kp3[1])),
                    color, thickness, tipLength=0.3)


def load_models():
    from ultralytics import YOLO
    print(f"OBB  모델: {OBB_MODEL_PATH}")
    print(f"Pose 모델: {POSE_MODEL_PATH}")
    return YOLO(OBB_MODEL_PATH), YOLO(POSE_MODEL_PATH)


# ── core pipeline ─────────────────────────────────────────────────────────────

def run_on_image(img: np.ndarray, obb_model, pose_model,
                 conf_obb: float = 0.25, conf_pose: float = 0.25):

    vis = img.copy()
    H, W = img.shape[:2]

    # ── Step 1: OBB 전체 이미지 ──────────────────────────────────────────────
    obb_res = obb_model.predict(img, conf=conf_obb, verbose=False)[0]
    obb_dets = []

    if obb_res.obb is not None and len(obb_res.obb) > 0:
        for i in range(len(obb_res.obb)):
            cls_id = int(obb_res.obb.cls[i].item())
            name   = obb_res.names[cls_id]
            conf   = float(obb_res.obb.conf[i].item())
            xywhr  = obb_res.obb.xywhr[i].cpu().numpy()
            cx, cy, bw, bh, ar = xywhr
            x1 = max(0, int(cx - bw / 2)); y1 = max(0, int(cy - bh / 2))
            x2 = min(W, int(cx + bw / 2)); y2 = min(H, int(cy + bh / 2))
            obb_dets.append(dict(name=name, conf=conf,
                                 x1=x1, y1=y1, x2=x2, y2=y2,
                                 is_tool=_is_tool(name),
                                 yaw=None, pose_ok=False, kps=None))
    elif obb_res.boxes is not None and len(obb_res.boxes) > 0:
        for i in range(len(obb_res.boxes)):
            cls_id = int(obb_res.boxes.cls[i].item())
            name   = obb_res.names[cls_id]
            conf   = float(obb_res.boxes.conf[i].item())
            x1, y1, x2, y2 = map(int, obb_res.boxes.xyxy[i].cpu().numpy())
            obb_dets.append(dict(name=name, conf=conf,
                                 x1=x1, y1=y1, x2=x2, y2=y2,
                                 is_tool=_is_tool(name),
                                 yaw=None, pose_ok=False, kps=None))

    # ── Step 2: Pose 전체 이미지 ─────────────────────────────────────────────
    pose_res = pose_model.predict(img, conf=conf_pose, verbose=False)[0]
    pose_dets = []  # (x1,y1,x2,y2, kps_xy, kps_conf, conf)

    if pose_res.keypoints is not None and len(pose_res.keypoints) > 0:
        for i in range(len(pose_res.keypoints)):
            if pose_res.boxes is None:
                continue
            px1, py1, px2, py2 = map(int, pose_res.boxes.xyxy[i].cpu().numpy())
            pc   = float(pose_res.boxes.conf[i].item())
            kps  = pose_res.keypoints.xy[i].cpu().numpy()      # (4,2)
            kpsc = (pose_res.keypoints.conf[i].cpu().numpy()
                    if pose_res.keypoints.conf is not None else np.ones(4))
            pose_dets.append((px1, py1, px2, py2, kps, kpsc, pc))

    # ── Step 3: OBB 공구 ↔ Pose 매칭 (IoU 기반) ─────────────────────────────
    used_pose = set()
    for det in obb_dets:
        if not det["is_tool"]:
            continue
        best_iou, best_idx = 0.0, -1
        for pi, (px1, py1, px2, py2, *_) in enumerate(pose_dets):
            if pi in used_pose:
                continue
            iou = _iou(det["x1"], det["y1"], det["x2"], det["y2"],
                       px1, py1, px2, py2)
            if iou > best_iou:
                best_iou, best_idx = iou, pi
        if best_idx >= 0 and best_iou > 0.1:
            px1, py1, px2, py2, kps, kpsc, _ = pose_dets[best_idx]
            used_pose.add(best_idx)
            yaw = _pose_yaw(kps)
            det["yaw"]    = yaw
            det["pose_ok"] = yaw is not None
            det["kps"]     = kps
            det["kpsc"]    = kpsc

    # 매칭 안 된 Pose 탐지 → OBB에 없는 공구 추가
    for pi, (px1, py1, px2, py2, kps, kpsc, pc) in enumerate(pose_dets):
        if pi in used_pose:
            continue
        yaw = _pose_yaw(kps)
        obb_dets.append(dict(name="tool(?)", conf=pc,
                             x1=px1, y1=py1, x2=px2, y2=py2,
                             is_tool=True, yaw=yaw,
                             pose_ok=(yaw is not None),
                             kps=kps, kpsc=kpsc))

    # ── Step 4: 시각화 ───────────────────────────────────────────────────────
    for det in obb_dets:
        x1, y1, x2, y2 = det["x1"], det["y1"], det["x2"], det["y2"]
        color = (0, 200, 0) if not det["is_tool"] else (200, 100, 0)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)

        label = f"{det['name']} {det['conf']:.2f}"
        if det["is_tool"] and det["pose_ok"]:
            label += f"  yaw={det['yaw']:.1f}°"
        elif det["is_tool"]:
            label += "  pose=FAIL"

        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        cv2.rectangle(vis, (x1, y1 - th - 6), (x1 + tw + 4, y1), color, -1)
        cv2.putText(vis, label, (x1 + 2, y1 - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)

        if det["is_tool"] and det.get("kps") is not None:
            kps  = det["kps"]
            kpsc = det.get("kpsc", np.ones(4))
            for ki, (kp, kc) in enumerate(zip(kps, kpsc)):
                if kc < 0.1:
                    continue
                cv2.circle(vis, (int(kp[0]), int(kp[1])), 6, KP_COLOURS[ki], -1)
                cv2.putText(vis, str(ki), (int(kp[0]) + 7, int(kp[1]) + 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, KP_COLOURS[ki], 1)
            if det["pose_ok"]:
                _draw_arrow(vis, kps[0], kps[3])

    n_tools  = sum(1 for d in obb_dets if d["is_tool"])
    n_ok     = sum(1 for d in obb_dets if d["is_tool"] and d["pose_ok"])
    n_other  = len(obb_dets) - n_tools
    summary  = (f"Detected: {len(obb_dets)} | "
                f"{n_other} nut/bolt | "
                f"{n_tools} tool (pose OK: {n_ok}/{n_tools})")
    cv2.putText(vis, summary, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(vis, summary, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 1)
    stats = {"n_tools": n_tools, "n_ok": n_ok, "n_other": n_other}
    return vis, stats


# ── main ──────────────────────────────────────────────────────────────────────

def collect_images(n: int) -> list[Path]:
    """train2 전체(test+valid+train)에서 n장 샘플링."""
    all_imgs = []
    for split in ("test", "valid", "train"):
        d = TRAIN2_ROOT / split / "images"
        if d.exists():
            all_imgs += list(d.glob("*.jpg")) + list(d.glob("*.png"))
    random.seed(42)
    random.shuffle(all_imgs)
    return all_imgs[:n]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--images",   type=int,   default=50)
    parser.add_argument("--save",     action="store_true")
    parser.add_argument("--conf-obb", type=float, default=0.25)
    parser.add_argument("--conf-pose",type=float, default=0.25)
    args = parser.parse_args()

    imgs = collect_images(args.images)
    print(f"총 {len(imgs)}장 테스트 (train2 전체에서 샘플링)")

    save_dir = None
    if args.save:
        save_dir = Path("test_results/full_image_pose")
        save_dir.mkdir(parents=True, exist_ok=True)
        print(f"저장 경로: {save_dir}/")

    obb_model, pose_model = load_models()
    print("모델 로드 완료. 아무 키 = 다음, q = 종료\n")

    total_tools = total_ok = total_nuts = 0
    for idx, img_path in enumerate(imgs):
        img = cv2.imread(str(img_path))
        if img is None:
            continue

        vis, stats = run_on_image(img, obb_model, pose_model,
                                  conf_obb=args.conf_obb, conf_pose=args.conf_pose)
        total_tools += stats["n_tools"]
        total_ok    += stats["n_ok"]
        total_nuts  += stats["n_other"]

        print(f"[{idx+1}/{len(imgs)}] {img_path.name} | "
              f"너트/볼트:{stats['n_other']} 공구:{stats['n_tools']} "
              f"(pose OK {stats['n_ok']}/{stats['n_tools']})")

        if save_dir:
            cv2.imwrite(str(save_dir / img_path.name), vis)

    print(f"\n=== 전체 결과 ({len(imgs)}장) ===")
    print(f"너트/볼트 총 탐지: {total_nuts}개")
    print(f"공구 총 탐지:      {total_tools}개")
    if total_tools:
        print(f"Pose 성공률:       {total_ok}/{total_tools} "
              f"({100*total_ok/total_tools:.1f}%)")


if __name__ == "__main__":
    main()
