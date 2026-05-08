#!/usr/bin/env python3
"""Standalone OBB + Pose detection test (no ROS, no robot).

Loads both trained models, runs inference on dataset test images, applies
the same OBB↔Pose IoU merge logic that vision_node uses, then saves
annotated images so you can visually verify:
  - OBB classification + rotated bbox + angle for ALL objects
  - Keypoint overlay + grasp point + direction arrow for tools
  - Nuts/bolts unchanged

Usage:
  python3 test_detection.py                          # scan default test dirs
  python3 test_detection.py <image_or_dir>           # custom path
  python3 test_detection.py --output /tmp/myviz      # custom output dir

Defaults to scanning Doob-E6-Object/test + Doob-E6-Keypoint/test, writing
annotated images to /tmp/detection_test/.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import cv2

# Make the project's vision_node modules importable for keypoint_utils
PROJ_ROOT = Path(__file__).parent.resolve()
sys.path.insert(0, str(PROJ_ROOT / "vision_node"))
sys.path.insert(0, str(PROJ_ROOT / "common"))

from vision_node.keypoint_utils import derive_tool_grasp           # noqa: E402

OBB_MODEL  = PROJ_ROOT / "vision_node/vision_node/models/obb_best.pt"
POSE_MODEL = PROJ_ROOT / "vision_node/vision_node/models/pose_best.pt"

DEFAULT_INPUTS = [
    PROJ_ROOT / "Doob-E6-Object/test/images",
    PROJ_ROOT / "Doob-E6-Keypoint/test/images",
]
DEFAULT_OUTPUT = Path("/tmp/detection_test")
IOU_THRESHOLD  = 0.3
KPT_VIS_THRESHOLD = 0.5

# Tool name normalization (mirrors vision_node._normalize_tool_name)
TOOL_NAME_MAP = {
    "hammer": "hammer", "driver": "driver", "monkey": "monkey",
    "pliers": "plier",  "plier": "plier",
    "box-end": "box_end", "boxend": "box_end", "box_end": "box_end",
}

# Per-tool keypoint colors (BGR)
KPT_COLORS = [(0,0,255), (0,255,0), (255,100,0), (0,255,255)]   # k0..k3


def _to_np_arr(value):
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return value


def _norm_name(label):
    if not label:
        return ""
    base = label.lower().strip().replace("-", "_").replace(" ", "_")
    # strip leading numeric prefix like "01_"
    parts = base.split("_", 1)
    if parts[0].isdigit() and len(parts) > 1:
        base = parts[1]
    return TOOL_NAME_MAP.get(base, base)


def _is_tool_name(name):
    return name in {"hammer", "driver", "monkey", "plier", "box_end"}


def _bbox_iou(a, b):
    iw = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    ih = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = iw * ih
    union = max(0, a[2]-a[0]) * max(0, a[3]-a[1]) + max(0, b[2]-b[0]) * max(0, b[3]-b[1]) - inter
    return inter / union if union > 0 else 0.0


def run_obb(model, image):
    """Returns list of dicts with class_name, x1..y2, confidence, points (4x2), angle_deg."""
    results = model(image, verbose=False)
    out = []
    for r in results:
        obb = getattr(r, "obb", None)
        if obb is None:
            continue
        for box in obb:
            cls_idx = int(_to_np_arr(box.cls)[0]) if hasattr(box.cls, "__len__") else int(_to_np_arr(box.cls))
            conf = float(_to_np_arr(box.conf)[0]) if hasattr(box.conf, "__len__") else float(_to_np_arr(box.conf))
            cls_name = r.names[cls_idx]
            points = None
            angle_deg = None
            if hasattr(box, "xyxyxyxy"):
                points = _to_np_arr(box.xyxyxyxy[0]).reshape(-1, 2)
            if hasattr(box, "xywhr"):
                xywhr = _to_np_arr(box.xywhr[0])
                import math
                angle_deg = math.degrees(float(xywhr[4]))
            if points is not None:
                x1, y1 = points.min(axis=0)
                x2, y2 = points.max(axis=0)
            else:
                x1, y1, x2, y2 = (float(v) for v in _to_np_arr(box.xyxy[0]))
                points = None
            out.append({
                "class_name": cls_name,
                "norm_name": _norm_name(cls_name),
                "x1": float(x1), "y1": float(y1), "x2": float(x2), "y2": float(y2),
                "confidence": conf,
                "points": points,            # numpy 4x2 (rotated polygon) or None
                "angle_deg": angle_deg,
            })
    return out


def run_pose(model, image):
    """Returns list of dicts with class_name, bbox, keypoints (Nx{x,y,v})."""
    results = model(image, verbose=False)
    out = []
    for r in results:
        boxes = getattr(r, "boxes", None)
        kp = getattr(r, "keypoints", None)
        if boxes is None or kp is None:
            continue
        kp_xy = _to_np_arr(kp.xy)
        kp_conf = _to_np_arr(kp.conf) if hasattr(kp, "conf") else None
        for i, box in enumerate(boxes):
            cls_idx = int(_to_np_arr(box.cls)[0]) if hasattr(box.cls, "__len__") else int(_to_np_arr(box.cls))
            conf = float(_to_np_arr(box.conf)[0]) if hasattr(box.conf, "__len__") else float(_to_np_arr(box.conf))
            cls_name = r.names[cls_idx]
            x1, y1, x2, y2 = (float(v) for v in _to_np_arr(box.xyxy[0]))
            kpts = []
            if i < len(kp_xy):
                for j, (kx, ky) in enumerate(kp_xy[i]):
                    kv = float(kp_conf[i][j]) if (kp_conf is not None and i < len(kp_conf)) else 1.0
                    kpts.append({"x": float(kx), "y": float(ky), "v": kv})
            out.append({
                "class_name": cls_name,
                "norm_name": _norm_name(cls_name),
                "x1": x1, "y1": y1, "x2": x2, "y2": y2,
                "confidence": conf,
                "keypoints": kpts,
            })
    return out


def merge_pose_into_obb(obb_dets, pose_dets):
    """IoU + class-name based matching. Mirrors VisionNode._merge_pose_into_obb."""
    used = [False] * len(pose_dets)
    # Process tools sorted by OBB confidence (highest first)
    indexed = list(enumerate(obb_dets))
    tool_order = sorted(
        (i for i, d in indexed if _is_tool_name(d["norm_name"])),
        key=lambda i: -obb_dets[i]["confidence"],
    )
    for i in tool_order:
        od = obb_dets[i]
        a_box = (od["x1"], od["y1"], od["x2"], od["y2"])
        best_j, best_iou = -1, 0.0
        for j, pd in enumerate(pose_dets):
            if used[j] or pd["norm_name"] != od["norm_name"]:
                continue
            iou = _bbox_iou(a_box, (pd["x1"], pd["y1"], pd["x2"], pd["y2"]))
            if iou > best_iou:
                best_iou, best_j = iou, j
        if best_j >= 0 and best_iou >= IOU_THRESHOLD:
            used[best_j] = True
            obb_dets[i]["keypoints"] = pose_dets[best_j]["keypoints"]
            obb_dets[i]["pose_iou"] = round(best_iou, 3)
    unmatched = [pd for j, pd in enumerate(pose_dets) if not used[j]]
    return obb_dets, unmatched


def annotate(image, detections, unmatched_pose):
    """Draw OBB boxes, keypoints, direction arrow, grasp point. Returns annotated image."""
    img = image.copy()
    h, w = img.shape[:2]

    for det in detections:
        is_tool = _is_tool_name(det["norm_name"])
        # OBB rotated polygon (or axis-aligned fallback)
        if det.get("points") is not None:
            import numpy as np
            pts = det["points"].astype(int)
            color = (0, 200, 255) if is_tool else (200, 200, 200)
            cv2.polylines(img, [pts], True, color, 2)
        else:
            cv2.rectangle(img, (int(det["x1"]), int(det["y1"])),
                          (int(det["x2"]), int(det["y2"])), (200, 200, 200), 1)

        # Label
        label = f"{det['norm_name']} {det['confidence']:.2f}"
        if det.get("angle_deg") is not None:
            label += f" ang={det['angle_deg']:+.1f}"
        if det.get("pose_iou"):
            label += f" iou={det['pose_iou']}"
        cv2.putText(img, label, (int(det["x1"]), max(int(det["y1"]) - 6, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # Keypoints + direction + grasp (tools with matched pose)
        kpts = det.get("keypoints")
        if kpts:
            for k_i, k in enumerate(kpts):
                if k["v"] < KPT_VIS_THRESHOLD:
                    continue
                px, py = int(k["x"]), int(k["y"])
                cv2.circle(img, (px, py), 7, KPT_COLORS[k_i], -1)
                cv2.circle(img, (px, py), 7, (0, 0, 0), 1)
                cv2.putText(img, str(k_i), (px - 4, py + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 2)
            # Direction + grasp via keypoint_utils
            masked = [{"x": k["x"], "y": k["y"], "v": (k["v"] if k["v"] >= KPT_VIS_THRESHOLD else 0)} for k in kpts]
            derived = derive_tool_grasp(det["norm_name"], masked)
            if derived:
                sp = derived["direction_start_pixel"]
                ep = derived["direction_end_pixel"]
                gp = derived["grasp_pixel"]
                # Direction arrow (start → end). Magenta.
                cv2.arrowedLine(img, (int(sp["x"]), int(sp["y"])),
                                (int(ep["x"]), int(ep["y"])),
                                (255, 0, 255), 3, tipLength=0.18)
                # Grasp point — white star + black outline
                cv2.drawMarker(img, (int(gp["x"]), int(gp["y"])),
                               (255, 255, 255), cv2.MARKER_STAR, 22, 3)
                cv2.drawMarker(img, (int(gp["x"]), int(gp["y"])),
                               (0, 0, 0), cv2.MARKER_STAR, 22, 1)
                cv2.putText(img, f"orient={derived['image_orientation_deg']:+.1f}",
                            (int(gp["x"]) + 12, int(gp["y"]) + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 2)

    # Unmatched pose detections — draw cyan dashed-style box (axis-aligned only)
    for pd in unmatched_pose:
        cv2.rectangle(img, (int(pd["x1"]), int(pd["y1"])),
                      (int(pd["x2"]), int(pd["y2"])), (255, 255, 0), 2)
        cv2.putText(img, f"POSE-only:{pd['norm_name']} {pd['confidence']:.2f}",
                    (int(pd["x1"]), max(int(pd["y1"]) - 6, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        for k_i, k in enumerate(pd.get("keypoints") or []):
            if k["v"] < KPT_VIS_THRESHOLD:
                continue
            cv2.circle(img, (int(k["x"]), int(k["y"])), 5, KPT_COLORS[k_i], -1)

    # Legend (top-left corner)
    legend = [
        "OBB box: orange=tool, gray=nut/bolt",
        "Cyan box: pose-only (OBB missed)",
        "kpt0=red kpt1=green kpt2=blue kpt3=yellow",
        "magenta arrow: handle->tip direction",
        "white star: grasp point",
    ]
    for i, line in enumerate(legend):
        cv2.putText(img, line, (8, 18 + i * 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 2)
        cv2.putText(img, line, (8, 18 + i * 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    return img


def collect_inputs(arg):
    paths = []
    if arg:
        p = Path(arg)
        if p.is_dir():
            paths.extend(sorted(p.glob("*.jpg")) + sorted(p.glob("*.png")))
        elif p.is_file():
            paths.append(p)
    else:
        for d in DEFAULT_INPUTS:
            if d.is_dir():
                paths.extend(sorted(d.glob("*.jpg")))
    return paths


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input", nargs="?", help="image file or directory (default: dataset test dirs)")
    ap.add_argument("--output", "-o", default=str(DEFAULT_OUTPUT), help="output directory for annotated images")
    args = ap.parse_args()

    if not OBB_MODEL.exists():
        sys.exit(f"OBB model not found: {OBB_MODEL}")
    if not POSE_MODEL.exists():
        sys.exit(f"Pose model not found: {POSE_MODEL}")

    out_dir = Path(args.output)
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"Loading models...")
    from ultralytics import YOLO
    obb_model  = YOLO(str(OBB_MODEL))
    pose_model = YOLO(str(POSE_MODEL))

    images = collect_inputs(args.input)
    if not images:
        sys.exit("No images found.")
    print(f"Processing {len(images)} image(s) → {out_dir}")

    for img_path in images:
        img = cv2.imread(str(img_path))
        if img is None:
            print(f"  skip (read fail): {img_path.name}")
            continue
        obb_dets  = run_obb(obb_model, img)
        pose_dets = run_pose(pose_model, img)
        merged, unmatched = merge_pose_into_obb(obb_dets, pose_dets)

        # Console summary
        tools = [d for d in merged if _is_tool_name(d["norm_name"])]
        non_tools = [d for d in merged if not _is_tool_name(d["norm_name"])]
        matched_tools = [d for d in tools if d.get("keypoints")]
        print(f"\n{img_path.name}")
        print(f"  OBB: {len(merged)} ({len(non_tools)} non-tool, {len(tools)} tool)")
        print(f"  Pose: {len(pose_dets)} (matched {len(matched_tools)}, unmatched {len(unmatched)})")
        for d in tools:
            tag = "+kpts" if d.get("keypoints") else "OBB-only"
            print(f"    tool {d['norm_name']:8s} conf={d['confidence']:.2f} ang={d.get('angle_deg', 0):+.1f}° [{tag}]")
        for d in unmatched:
            print(f"    pose-only {d['norm_name']:8s} conf={d['confidence']:.2f}")

        annotated = annotate(img, merged, unmatched)
        out_path = out_dir / img_path.name
        cv2.imwrite(str(out_path), annotated)

    print(f"\nDone. {len(images)} annotated image(s) in {out_dir}/")


if __name__ == "__main__":
    main()
