"""
train3 폴더 50장 객체탐지 스크립트
pipeline.py의 detect / visualize 함수를 재사용.

실행:
    python3 pipeline2.py              # 화면 표시 (아무 키=다음, q=종료)
    python3 pipeline2.py --save       # 결과 저장 + 화면 표시
    python3 pipeline2.py --save --no-show  # 저장만 (헤드리스)
    python3 pipeline2.py --images 30  # 30장만
"""
import argparse
import random
import sys
from pathlib import Path

import cv2

import pipeline as pl   # detect, visualize, load_models

TRAIN3_DIR = Path(__file__).parent / "train3"
SAVE_DIR   = Path(__file__).parent / "train3_results"


def collect(n: int) -> list[Path]:
    imgs = sorted(TRAIN3_DIR.glob("*.jpg")) + sorted(TRAIN3_DIR.glob("*.png"))
    random.seed(42)
    random.shuffle(imgs)
    return imgs[:n]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images",    type=int,   default=50,  help="샘플 수 (기본 50)")
    ap.add_argument("--save",      action="store_true",     help="결과 이미지 저장")
    ap.add_argument("--no-show",   action="store_true",     help="imshow 없이 저장만")
    ap.add_argument("--conf-obb",  type=float, default=0.25)
    ap.add_argument("--conf-pose", type=float, default=0.25)
    args = ap.parse_args()

    imgs = collect(args.images)
    if not imgs:
        sys.exit(f"이미지 없음: {TRAIN3_DIR}")

    print(f"[train3] {len(imgs)}장 탐지 시작")

    save_dir = None
    if args.save:
        SAVE_DIR.mkdir(exist_ok=True)
        save_dir = SAVE_DIR
        print(f"[저장] {save_dir}/")

    no_show = args.no_show
    if not no_show:
        cv2.namedWindow("DooB-E train3", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("DooB-E train3", 1280, 720)

    obb_model, pose_model = pl.load_models()

    total = {"nut": 0, "bolt": 0, "tool": 0, "pose_ok": 0}

    for idx, img_path in enumerate(imgs):
        img = cv2.imread(str(img_path))
        if img is None:
            print(f"  [WARN] 읽기 실패: {img_path.name}")
            continue

        dets = pl.detect(img, obb_model, pose_model,
                         args.conf_obb, args.conf_pose)
        vis  = pl.visualize(img, dets)

        n_nut  = sum(1 for d in dets if d["category"] == "nut")
        n_bolt = sum(1 for d in dets if d["category"] == "bolt")
        n_tool = sum(1 for d in dets if d["category"] == "tool")
        n_ok   = sum(1 for d in dets if d["category"] == "tool" and d["pose_ok"])
        total["nut"]     += n_nut
        total["bolt"]    += n_bolt
        total["tool"]    += n_tool
        total["pose_ok"] += n_ok

        print(f"[{idx+1:02d}/{len(imgs)}] {img_path.name:55s} "
              f"nut={n_nut} bolt={n_bolt} tool={n_tool}(pose {n_ok}/{n_tool})")

        if save_dir:
            cv2.imwrite(str(save_dir / img_path.name), vis)

        if not no_show:
            cv2.imshow("DooB-E train3", vis)
            if cv2.waitKey(0) & 0xFF == ord("q"):
                break

    print(f"\n{'='*55}")
    print(f"너트  합계: {total['nut']}개")
    print(f"볼트  합계: {total['bolt']}개")
    print(f"공구  합계: {total['tool']}개")
    if total["tool"]:
        rate = 100 * total["pose_ok"] / total["tool"]
        print(f"Pose 성공률: {total['pose_ok']}/{total['tool']} ({rate:.1f}%)")

    if not no_show:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
