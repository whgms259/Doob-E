"""Test script: OBB detection → pose keypoint direction pipeline on train2/test images.

Usage:
    python test_pose_pipeline.py [--split test|valid|train] [--save]

Results are displayed with cv2.imshow (press any key for next, 'q' to quit).
With --save, annotated images are written to ./test_results/.
"""
import argparse
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

# ── model paths ───────────────────────────────────────────────────────────────
_DUCK = Path(__file__).parent
OBB_MODEL_PATH  = str(_DUCK / "train_obb_20260507_161000/weights/best.pt")
POSE_MODEL_PATH = str(_DUCK / "dobby6/train_pose_20260508_153449/weights/best.pt")

TRAIN2_ROOT = Path(
    "/home/kimd/doobE/src/vision_duck/vision_duck/dobby6/train2"
)

POSE_CLASS_NAMES = ["Box-end", "Driver", "Hammer", "Monkey", "Pliers"]
TOOL_CATEGORIES  = {"box-end", "box_end", "driver", "hammer", "monkey", "pliers"}

# colours per class (BGR)
KP_COLOURS = [
    (0, 0, 255),    # kp0 — tail  (red)
    (0, 165, 255),  # kp1
    (0, 255, 255),  # kp2
    (0, 255, 0),    # kp3 — head (green)
]


# ── helpers ───────────────────────────────────────────────────────────────────

def load_models():
    from ultralytics import YOLO
    print(f"Loading OBB  model: {OBB_MODEL_PATH}")
    obb_model  = YOLO(OBB_MODEL_PATH)
    print(f"Loading Pose model: {POSE_MODEL_PATH}")
    pose_model = YOLO(POSE_MODEL_PATH)
    return obb_model, pose_model


def _is_tool(class_name: str) -> bool:
    """Return True if the OBB class label represents a tool."""
    upper = class_name.upper().strip()
    # OBB model tool labels: Box-end, Driver, Hammer, Monkey, Pliers
    tool_tokens = {"BOX-END", "BOXEND", "BOX_END", "DRIVER", "HAMMER", "MONKEY", "PLIERS"}
    if upper in tool_tokens:
        return True
    # Also check via sungyu compound (type code T)
    parts = upper.split("_")
    if len(parts) == 3 and parts[2] == "T":
        return True
    # Strip leading numeric prefix like "13_"
    if len(parts) >= 2 and parts[0].isdigit():
        rest = "_".join(parts[1:])
        rest_parts = rest.split("_")
        if len(rest_parts) == 3 and rest_parts[2] == "T":
            return True
        if rest in tool_tokens:
            return True
    return False


def _pose_yaw(keypoints_xy: np.ndarray) -> float | None:
    """kp0→kp3 direction vector → gripper yaw (deg, -180..180)."""
    if keypoints_xy is None or len(keypoints_xy) < 4:
        return None
    kp0 = keypoints_xy[0]
    kp3 = keypoints_xy[3]
    if np.any(np.isnan([kp0, kp3])):
        return None
    dx = float(kp3[0] - kp0[0])
    dy = float(kp3[1] - kp0[1])
    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
        return None
    return math.degrees(math.atan2(dy, dx))


def _draw_arrow(img, kp0, kp3, color=(255, 0, 255), thickness=3):
    """Draw a direction arrow from kp0 to kp3."""
    p0 = (int(kp0[0]), int(kp0[1]))
    p3 = (int(kp3[0]), int(kp3[1]))
    cv2.arrowedLine(img, p0, p3, color, thickness, tipLength=0.3)


def run_on_image(img_path: Path, obb_model, pose_model,
                 conf_obb: float = 0.25, conf_pose: float = 0.25,
                 pad: int = 20) -> np.ndarray:
    """Run full pipeline on one image, return annotated frame."""
    img = cv2.imread(str(img_path))
    if img is None:
        print(f"  [WARN] cannot read {img_path}")
        return np.zeros((480, 640, 3), dtype=np.uint8)

    vis = img.copy()
    h, w = img.shape[:2]

    # ── Step 1: OBB detection ─────────────────────────────────────────────────
    obb_results = obb_model.predict(img, conf=conf_obb, verbose=False)
    result = obb_results[0]

    detections = []  # list of dicts

    if result.obb is not None and len(result.obb) > 0:
        obb_data = result.obb
        for i in range(len(obb_data)):
            cls_id    = int(obb_data.cls[i].item())
            class_name = result.names[cls_id]
            conf_val  = float(obb_data.conf[i].item())
            # xywhr: cx, cy, bw, bh, angle_rad
            xywhr = obb_data.xywhr[i].cpu().numpy()
            cx, cy, bw, bh, angle_rad = xywhr
            angle_deg = math.degrees(angle_rad)
            x1 = max(0, int(cx - bw / 2))
            y1 = max(0, int(cy - bh / 2))
            x2 = min(w, int(cx + bw / 2))
            y2 = min(h, int(cy + bh / 2))
            detections.append({
                "class_name": class_name,
                "conf": conf_val,
                "cx": cx, "cy": cy,
                "bw": bw, "bh": bh,
                "x1": x1, "y1": y1, "x2": x2, "y2": y2,
                "angle_deg": angle_deg,
                "angle_rad": angle_rad,
                "is_tool": _is_tool(class_name),
                "yaw": None,
                "pose_ok": False,
            })
    elif result.boxes is not None and len(result.boxes) > 0:
        # fallback: regular boxes
        for i in range(len(result.boxes)):
            cls_id     = int(result.boxes.cls[i].item())
            class_name = result.names[cls_id]
            conf_val   = float(result.boxes.conf[i].item())
            xyxy = result.boxes.xyxy[i].cpu().numpy()
            x1, y1, x2, y2 = map(int, xyxy)
            cx = (x1 + x2) / 2
            cy = (y1 + y2) / 2
            detections.append({
                "class_name": class_name,
                "conf": conf_val,
                "cx": cx, "cy": cy,
                "x1": x1, "y1": y1, "x2": x2, "y2": y2,
                "angle_deg": None,
                "is_tool": _is_tool(class_name),
                "yaw": None,
                "pose_ok": False,
            })

    # ── Step 2: Pose for tools (rotated crop) ────────────────────────────────
    tool_dets = [d for d in detections if d["is_tool"]]
    for det in tool_dets:
        cx_d, cy_d = det["cx"], det["cy"]
        angle_rad_d = det.get("angle_rad", 0.0) or 0.0
        bw_d = det.get("bw") or (det["x2"] - det["x1"])
        bh_d = det.get("bh") or (det["y2"] - det["y1"])

        # Rotate image so OBB is axis-aligned (negate angle to undo rotation)
        M = cv2.getRotationMatrix2D(
            (float(cx_d), float(cy_d)), -math.degrees(angle_rad_d), 1.0
        )
        img_rot = cv2.warpAffine(img, M, (w, h), borderMode=cv2.BORDER_REPLICATE)

        x1c = max(0, int(cx_d - bw_d / 2 - pad))
        y1c = max(0, int(cy_d - bh_d / 2 - pad))
        x2c = min(w, int(cx_d + bw_d / 2 + pad))
        y2c = min(h, int(cy_d + bh_d / 2 + pad))
        crop = img_rot[y1c:y2c, x1c:x2c]
        if crop.size == 0:
            continue

        pose_results = pose_model.predict(crop, conf=conf_pose, verbose=False)
        pr = pose_results[0]
        if pr.keypoints is None or len(pr.keypoints) == 0:
            continue

        best_idx = int(pr.boxes.conf.argmax().item()) if pr.boxes is not None else 0
        kps_xy = pr.keypoints.xy[best_idx].cpu().numpy()  # (4, 2) in crop space
        kps_conf = (pr.keypoints.conf[best_idx].cpu().numpy()
                    if pr.keypoints.conf is not None else np.ones(4))

        # crop space → rotated-image space → original image space
        kps_in_rot = kps_xy.copy()
        kps_in_rot[:, 0] += x1c
        kps_in_rot[:, 1] += y1c
        M_inv = cv2.invertAffineTransform(M)
        pts = kps_in_rot.reshape(-1, 1, 2).astype(np.float32)
        kps_global = cv2.transform(pts, M_inv).reshape(-1, 2)

        yaw = _pose_yaw(kps_global)
        det["yaw"] = yaw
        det["pose_ok"] = yaw is not None
        det["keypoints_xy"] = kps_global
        det["keypoints_conf"] = kps_conf

    # ── Step 3: Visualise ─────────────────────────────────────────────────────
    for det in detections:
        x1, y1, x2, y2 = det["x1"], det["y1"], det["x2"], det["y2"]
        color = (0, 200, 0) if not det["is_tool"] else (200, 100, 0)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)

        label = f"{det['class_name']} {det['conf']:.2f}"
        if det["is_tool"] and det["pose_ok"]:
            label += f"  yaw={det['yaw']:.1f}°"
        elif det["is_tool"]:
            label += "  pose=FAIL"

        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.rectangle(vis, (x1, y1 - th - 6), (x1 + tw + 4, y1), color, -1)
        cv2.putText(vis, label, (x1 + 2, y1 - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

        # draw keypoints + arrow for tools
        if det["is_tool"] and det.get("keypoints_xy") is not None:
            kps = det["keypoints_xy"]
            kcs = det.get("keypoints_conf", np.ones(4))
            for ki, (kp, kc) in enumerate(zip(kps, kcs)):
                if kc < 0.1:
                    continue
                kx, ky = int(kp[0]), int(kp[1])
                cv2.circle(vis, (kx, ky), 6, KP_COLOURS[ki], -1)
                cv2.putText(vis, str(ki), (kx + 7, ky + 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            KP_COLOURS[ki], 1)
            if det["pose_ok"]:
                _draw_arrow(vis, kps[0], kps[3])

    # summary text
    n_tools = sum(1 for d in detections if d["is_tool"])
    n_pose_ok = sum(1 for d in detections if d["is_tool"] and d["pose_ok"])
    n_other = len(detections) - n_tools
    summary = (f"Detected: {len(detections)} total | "
               f"{n_other} nut/bolt | "
               f"{n_tools} tool (pose OK: {n_pose_ok}/{n_tools})")
    cv2.putText(vis, summary, (8, 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(vis, summary, (8, 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 1)

    return vis


# ── main ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", default="test",
                        choices=["test", "valid", "train"],
                        help="Dataset split to evaluate")
    parser.add_argument("--save", action="store_true",
                        help="Save annotated images to ./test_results/")
    parser.add_argument("--conf-obb",  type=float, default=0.25)
    parser.add_argument("--conf-pose", type=float, default=0.25)
    args = parser.parse_args()

    img_dir = TRAIN2_ROOT / args.split / "images"
    if not img_dir.exists():
        sys.exit(f"Image dir not found: {img_dir}")

    images = sorted(img_dir.glob("*.jpg")) + sorted(img_dir.glob("*.png"))
    if not images:
        sys.exit(f"No images found in {img_dir}")

    print(f"Split: {args.split}  |  {len(images)} images")

    save_dir = None
    if args.save:
        save_dir = Path("test_results") / args.split
        save_dir.mkdir(parents=True, exist_ok=True)
        print(f"Saving results to {save_dir}/")

    obb_model, pose_model = load_models()
    print("Models loaded. Press any key for next image, 'q' to quit.\n")

    cv2.namedWindow("Pipeline Test", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Pipeline Test", 1280, 720)

    for idx, img_path in enumerate(images):
        print(f"[{idx+1}/{len(images)}] {img_path.name}")
        vis = run_on_image(img_path, obb_model, pose_model,
                           conf_obb=args.conf_obb,
                           conf_pose=args.conf_pose)

        if save_dir:
            out_path = save_dir / img_path.name
            cv2.imwrite(str(out_path), vis)
            print(f"  saved → {out_path}")

        cv2.imshow("Pipeline Test", vis)
        key = cv2.waitKey(0) & 0xFF
        if key == ord("q"):
            print("Quit.")
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
