"""
DooB-E 객체 탐지 파이프라인

전략:
  1. OBB 모델 (전체 이미지) → 너트 / 볼트 / 공구 탐지
  2. Pose 모델 (전체 이미지) → 공구 방향(yaw) 탐지
  3. OBB 공구 ↔ Pose 공구를 IoU 매칭 → 방향 확정

실행 방법:
  # 이미지 폴더 테스트
  python3 pipeline.py --source ./images

  # train2 전체에서 N장 샘플링
  python3 pipeline.py --train2 --images 50

  # RealSense 실시간
  python3 pipeline.py --camera

  공통 옵션:
    --save          결과 이미지 저장 (./pipeline_results/)
    --conf-obb 0.25
    --conf-pose 0.25
"""
import argparse
import math
import os
import random
import sys
from pathlib import Path

import cv2
import numpy as np

# ── 경로 설정 ─────────────────────────────────────────────────────────────────
_DUCK = Path(__file__).parent

OBB_MODEL_PATH  = str(_DUCK / "train_obb_20260507_161000/weights/best.pt")
POSE_MODEL_PATH = str(_DUCK / "dobby6/train_pose_20260508_153449/weights/best.pt")
TRAIN2_ROOT     = Path("/home/kimd/doobE/src/vision_duck/vision_duck/dobby6/train2")

# ── 시각화 색상 ───────────────────────────────────────────────────────────────
COL_TOOL   = (200, 100,   0)   # 공구 — 파란빛 갈색
COL_NUT    = (  0, 200,   0)   # 너트 — 초록
COL_BOLT   = (  0, 200, 200)   # 볼트 — 노란빛 초록
COL_OTHER  = (180, 180, 180)   # 기타
KP_COLOURS = [
    (  0,   0, 255),   # kp0 꼬리 (빨강)
    (  0, 165, 255),   # kp1
    (  0, 255, 255),   # kp2
    (  0, 255,   0),   # kp3 머리 (초록)
]

# ── 라벨 분류 ─────────────────────────────────────────────────────────────────
_TOOL_UPPER = {"BOX-END","BOXEND","BOX_END","DRIVER","HAMMER","MONKEY","PLIERS"}

def _classify(name: str) -> str:
    """클래스명 → 'tool' / 'nut' / 'bolt' / 'other'"""
    u = name.upper().strip()
    # 공구 직접 이름
    if u in _TOOL_UPPER:
        return "tool"
    parts = u.split("_")
    # sungyu compound: 01_R_H_N → parts after strip numeric prefix
    if parts[0].isdigit():
        parts = parts[1:]
    if len(parts) == 3:
        t = parts[2]
        if t == "T": return "tool"
        if t == "N": return "nut"
        if t == "B": return "bolt"
    return "other"


# ── 수학 유틸 ─────────────────────────────────────────────────────────────────
def _iou(ax1,ay1,ax2,ay2, bx1,by1,bx2,by2) -> float:
    ix1,iy1 = max(ax1,bx1), max(ay1,by1)
    ix2,iy2 = min(ax2,bx2), min(ay2,by2)
    inter = max(0,ix2-ix1)*max(0,iy2-iy1)
    if inter == 0: return 0.0
    ua = (ax2-ax1)*(ay2-ay1)+(bx2-bx1)*(by2-by1)-inter
    return inter/ua if ua > 0 else 0.0


def _pose_yaw(kps: np.ndarray):
    """kp0→kp3 방향벡터 → yaw(deg). 실패 시 None."""
    if kps is None or len(kps) < 4: return None
    kp0, kp3 = kps[0], kps[3]
    if np.any(np.isnan([kp0, kp3])): return None
    dx, dy = float(kp3[0]-kp0[0]), float(kp3[1]-kp0[1])
    if abs(dx)<1e-3 and abs(dy)<1e-3: return None
    return round(math.degrees(math.atan2(dy, dx)), 1)


# ── 모델 로드 ─────────────────────────────────────────────────────────────────
def load_models(obb_path=OBB_MODEL_PATH, pose_path=POSE_MODEL_PATH):
    from ultralytics import YOLO
    print(f"[모델] OBB  : {obb_path}")
    print(f"[모델] Pose : {pose_path}")
    return YOLO(obb_path), YOLO(pose_path)


# ── 핵심 파이프라인 ───────────────────────────────────────────────────────────
def detect(img: np.ndarray, obb_model, pose_model,
           conf_obb=0.25, conf_pose=0.25) -> list[dict]:
    """
    이미지 한 장에 대한 전체 파이프라인 실행.
    반환: list of dict {
        class_name, category, conf,
        x1,y1,x2,y2,          # 화면 좌표
        yaw,                   # 공구만 — 방향(deg), 실패 시 None
        pose_ok,               # 공구만
        keypoints,             # 공구만 — np.ndarray (4,2)
    }
    """
    H, W = img.shape[:2]

    # ── Step 1: OBB 전체 이미지 ──────────────────────────────────────────────
    obb_res = obb_model.predict(img, conf=conf_obb, verbose=False)[0]
    dets = []

    if obb_res.obb is not None and len(obb_res.obb) > 0:
        for i in range(len(obb_res.obb)):
            cls_id = int(obb_res.obb.cls[i].item())
            name   = obb_res.names[cls_id]
            conf   = float(obb_res.obb.conf[i].item())
            cx,cy,bw,bh,_ = obb_res.obb.xywhr[i].cpu().numpy()
            x1 = max(0,int(cx-bw/2)); y1 = max(0,int(cy-bh/2))
            x2 = min(W,int(cx+bw/2)); y2 = min(H,int(cy+bh/2))
            cat = _classify(name)
            if cat == "other": continue  # HAND 등 제외
            dets.append(dict(class_name=name, category=cat, conf=conf,
                             x1=x1,y1=y1,x2=x2,y2=y2,
                             yaw=None, pose_ok=False, keypoints=None))
    elif obb_res.boxes is not None and len(obb_res.boxes) > 0:
        for i in range(len(obb_res.boxes)):
            cls_id = int(obb_res.boxes.cls[i].item())
            name   = obb_res.names[cls_id]
            conf   = float(obb_res.boxes.conf[i].item())
            x1,y1,x2,y2 = map(int, obb_res.boxes.xyxy[i].cpu().numpy())
            cat = _classify(name)
            if cat == "other": continue
            dets.append(dict(class_name=name, category=cat, conf=conf,
                             x1=x1,y1=y1,x2=x2,y2=y2,
                             yaw=None, pose_ok=False, keypoints=None))

    # ── Step 2: Pose 전체 이미지 ─────────────────────────────────────────────
    pose_res = pose_model.predict(img, conf=conf_pose, verbose=False)[0]
    pose_pool = []   # (x1,y1,x2,y2, kps, conf)

    if pose_res.keypoints is not None and len(pose_res.keypoints) > 0:
        for i in range(len(pose_res.keypoints)):
            if pose_res.boxes is None: continue
            px1,py1,px2,py2 = map(int, pose_res.boxes.xyxy[i].cpu().numpy())
            pc  = float(pose_res.boxes.conf[i].item())
            kps = pose_res.keypoints.xy[i].cpu().numpy()   # (4,2)
            pose_pool.append((px1,py1,px2,py2,kps,pc))

    # ── Step 3: OBB 공구 ↔ Pose IoU 매칭 ────────────────────────────────────
    used = set()
    for det in dets:
        if det["category"] != "tool": continue
        best_iou, best_idx = 0.0, -1
        for pi,(px1,py1,px2,py2,*_) in enumerate(pose_pool):
            if pi in used: continue
            iou = _iou(det["x1"],det["y1"],det["x2"],det["y2"],
                       px1,py1,px2,py2)
            if iou > best_iou:
                best_iou, best_idx = iou, pi
        if best_idx >= 0 and best_iou > 0.1:
            used.add(best_idx)
            _,_,_,_, kps, _ = pose_pool[best_idx]
            yaw = _pose_yaw(kps)
            det["yaw"]      = yaw
            det["pose_ok"]  = yaw is not None
            det["keypoints"]= kps

    return dets


# ── 시각화 ───────────────────────────────────────────────────────────────────
def visualize(img: np.ndarray, dets: list[dict]) -> np.ndarray:
    vis = img.copy()

    for det in dets:
        x1,y1,x2,y2 = det["x1"],det["y1"],det["x2"],det["y2"]
        cat  = det["category"]
        col  = COL_TOOL if cat=="tool" else (COL_NUT if cat=="nut" else COL_BOLT)
        cv2.rectangle(vis, (x1,y1),(x2,y2), col, 2)

        label = f"{det['class_name']} {det['conf']:.2f}"
        if cat == "tool":
            label += f"  yaw={det['yaw']}°" if det["pose_ok"] else "  pose=FAIL"

        (tw,th),_ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        cv2.rectangle(vis,(x1,y1-th-6),(x1+tw+4,y1),col,-1)
        cv2.putText(vis, label,(x1+2,y1-3),
                    cv2.FONT_HERSHEY_SIMPLEX,0.52,(255,255,255),1)

        # 키포인트 + 화살표
        if cat=="tool" and det["keypoints"] is not None:
            kps = det["keypoints"]
            kpsc = np.ones(4)
            for ki,(kp,kc) in enumerate(zip(kps,kpsc)):
                if kc < 0.1: continue
                cv2.circle(vis,(int(kp[0]),int(kp[1])),6,KP_COLOURS[ki],-1)
                cv2.putText(vis,str(ki),(int(kp[0])+7,int(kp[1])+5),
                            cv2.FONT_HERSHEY_SIMPLEX,0.42,KP_COLOURS[ki],1)
            if det["pose_ok"]:
                cv2.arrowedLine(vis,
                    (int(kps[0][0]),int(kps[0][1])),
                    (int(kps[3][0]),int(kps[3][1])),
                    (255,0,255),3,tipLength=0.3)

    # 요약 텍스트
    n_nut  = sum(1 for d in dets if d["category"]=="nut")
    n_bolt = sum(1 for d in dets if d["category"]=="bolt")
    n_tool = sum(1 for d in dets if d["category"]=="tool")
    n_ok   = sum(1 for d in dets if d["category"]=="tool" and d["pose_ok"])
    summary = (f"nut:{n_nut}  bolt:{n_bolt}  "
               f"tool:{n_tool}(pose OK {n_ok}/{n_tool})")
    cv2.putText(vis,summary,(8,26),cv2.FONT_HERSHEY_SIMPLEX,0.62,(0,0,0),3)
    cv2.putText(vis,summary,(8,26),cv2.FONT_HERSHEY_SIMPLEX,0.62,(255,255,0),1)
    return vis


# ── 이미지 수집 ───────────────────────────────────────────────────────────────
def collect_images(source=None, use_train2=False, n=50) -> list[Path]:
    if source:
        p = Path(source)
        if p.is_file():
            return [p]
        imgs = sorted(p.glob("*.jpg"))+sorted(p.glob("*.png"))
        return imgs
    if use_train2:
        all_imgs = []
        for split in ("test","valid","train"):
            d = TRAIN2_ROOT/split/"images"
            if d.exists():
                all_imgs += list(d.glob("*.jpg"))+list(d.glob("*.png"))
        random.seed(42); random.shuffle(all_imgs)
        return all_imgs[:n]
    return []


# ── 메인 ─────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source",    help="이미지 파일 또는 폴더 경로")
    ap.add_argument("--train2",    action="store_true", help="train2에서 샘플링")
    ap.add_argument("--images",    type=int, default=50, help="train2 샘플 수")
    ap.add_argument("--camera",    action="store_true", help="RealSense 실시간")
    ap.add_argument("--save",      action="store_true", help="결과 저장")
    ap.add_argument("--no-show",   action="store_true", help="imshow 없이 저장만")
    ap.add_argument("--conf-obb",  type=float, default=0.25)
    ap.add_argument("--conf-pose", type=float, default=0.25)
    args = ap.parse_args()

    obb_model, pose_model = load_models()

    save_dir = None
    if args.save:
        save_dir = Path("pipeline_results")
        save_dir.mkdir(exist_ok=True)
        print(f"[저장] {save_dir}/")

    no_show = args.no_show
    if not no_show:
        cv2.namedWindow("DooB-E Pipeline", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("DooB-E Pipeline", 1280, 720)

    # ── 카메라 모드 ──────────────────────────────────────────────────────────
    if args.camera:
        import pyrealsense2 as rs
        pipe = rs.pipeline()
        cfg  = rs.config()
        cfg.enable_stream(rs.stream.color,640,480,rs.format.bgr8,30)
        pipe.start(cfg)
        print("[카메라] RealSense 시작. q=종료")
        try:
            while True:
                frames = pipe.wait_for_frames()
                color  = np.asanyarray(frames.get_color_frame().get_data())
                dets   = detect(color, obb_model, pose_model,
                                args.conf_obb, args.conf_pose)
                vis    = visualize(color, dets)
                cv2.imshow("DooB-E Pipeline", vis)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"): break
                if key == ord("s") and save_dir:
                    import time
                    cv2.imwrite(str(save_dir/f"frame_{int(time.time())}.jpg"),vis)
        finally:
            pipe.stop()

    # ── 이미지 모드 ──────────────────────────────────────────────────────────
    else:
        imgs = collect_images(args.source, args.train2, args.images)
        if not imgs:
            sys.exit("이미지를 찾을 수 없습니다. --source 또는 --train2 를 지정하세요.")

        print(f"[테스트] {len(imgs)}장")
        total = {"nut":0,"bolt":0,"tool":0,"pose_ok":0}

        for idx, img_path in enumerate(imgs):
            img = cv2.imread(str(img_path))
            if img is None: continue

            dets = detect(img, obb_model, pose_model,
                          args.conf_obb, args.conf_pose)
            vis  = visualize(img, dets)

            n_nut  = sum(1 for d in dets if d["category"]=="nut")
            n_bolt = sum(1 for d in dets if d["category"]=="bolt")
            n_tool = sum(1 for d in dets if d["category"]=="tool")
            n_ok   = sum(1 for d in dets if d["category"]=="tool" and d["pose_ok"])
            total["nut"]+=n_nut; total["bolt"]+=n_bolt
            total["tool"]+=n_tool; total["pose_ok"]+=n_ok

            print(f"[{idx+1:02d}/{len(imgs)}] {img_path.name:50s} "
                  f"nut={n_nut} bolt={n_bolt} "
                  f"tool={n_tool}(pose {n_ok}/{n_tool})")

            if save_dir:
                cv2.imwrite(str(save_dir/img_path.name), vis)

            if not no_show:
                cv2.imshow("DooB-E Pipeline", vis)
                if cv2.waitKey(0) & 0xFF == ord("q"):
                    break

        print(f"\n{'='*50}")
        print(f"너트  합계: {total['nut']}개")
        print(f"볼트  합계: {total['bolt']}개")
        print(f"공구  합계: {total['tool']}개")
        if total["tool"]:
            rate = 100*total["pose_ok"]/total["tool"]
            print(f"Pose 성공률: {total['pose_ok']}/{total['tool']} ({rate:.1f}%)")

    if not no_show:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
