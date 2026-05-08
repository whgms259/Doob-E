import sys
import rclpy
import cv2
import os

sys.path.insert(0, "/home/kimd/doobE/src/vision_duck/vision_duck/Calibration_Tutorial")
from realsense import ImgNode

SAVE_DIR        = "/home/kimd/doobE/src/vision_duck/vision_duck/dobby4/train/images"
TARGET          = 50      # 목표 장수
MOTION_THRESH   = 30      # 움직임 감도 (낮을수록 민감, 높을수록 둔감)
MIN_INTERVAL    = 0.5     # 저장 후 최소 대기 시간 (연속 저장 방지)

os.makedirs(SAVE_DIR, exist_ok=True)

existing  = [int(os.path.splitext(f)[0]) for f in os.listdir(SAVE_DIR)
             if f.endswith(".jpg") and os.path.splitext(f)[0].isdigit()]
next_num  = max(existing) + 1 if existing else 1

rclpy.init()
img_node = ImgNode()

count      = 0
last_time  = 0.0
prev_gray  = None

print(f"저장 경로: {SAVE_DIR}")
print(f"움직임 감지 시 자동 저장 | 목표: {TARGET}장")
print("S: 수동 저장 | Q: 종료")

while True:
    rclpy.spin_once(img_node, timeout_sec=0.1)
    color_frame = img_node.get_color_frame()

    if color_frame is None:
        continue

    gray = cv2.cvtColor(color_frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (21, 21), 0)

    save = False
    now  = cv2.getTickCount() / cv2.getTickFrequency()

    if prev_gray is not None:
        diff     = cv2.absdiff(prev_gray, gray)
        _, thresh = cv2.threshold(diff, 25, 255, cv2.THRESH_BINARY)
        motion   = cv2.countNonZero(thresh)

        if motion > MOTION_THRESH * 100 and (now - last_time) >= MIN_INTERVAL:
            save = True

    prev_gray = gray

    display = color_frame.copy()
    cv2.putText(display, f"저장: {count}/{TARGET}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    cv2.imshow("Capture", display)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('s'):
        save = True
    elif key == ord('q'):
        break

    if save:
        filename = os.path.join(SAVE_DIR, f"{next_num:04d}.jpg")
        cv2.imwrite(filename, color_frame)
        count    += 1
        next_num += 1
        last_time = now
        print(f"[{count}/{TARGET}] 저장: {os.path.basename(filename)}")

        if count >= TARGET:
            print("목표 장수 도달, 종료합니다.")
            break

cv2.destroyAllWindows()
img_node.destroy_node()
rclpy.shutdown()
print(f"총 {count}장 저장 완료: {SAVE_DIR}")
