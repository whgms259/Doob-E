import sys
import rclpy
import cv2
from ultralytics import YOLO

sys.path.insert(0, "/home/kimd/doobE/src/vision_duck/vision_duck/Calibration_Tutorial")
from realsense import ImgNode

model_path = "/home/kimd/doobE/src/vision_duck/vision_duck/dobby2/train_20260501_203352/weights/best.pt"
model = YOLO(model_path)

rclpy.init()
img_node = ImgNode()

print("실시간 예측 시작 (종료: Q 키 누르기)")

while True:
    rclpy.spin_once(img_node, timeout_sec=0.1)

    color_frame = img_node.get_color_frame()
    depth_frame = img_node.get_depth_frame()

    if color_frame is None or depth_frame is None:
        continue

    results = model.predict(source=color_frame, conf=0.25, verbose=False)
    boxes   = results[0].boxes
    classes = results[0].names
    display = color_frame.copy()

    for box in boxes:
        cls_id = int(box.cls[0])
        conf   = float(box.conf[0]) * 100
        x1, y1, x2, y2 = map(int, box.xyxy[0])

        cx, cy   = (x1 + x2) // 2, (y1 + y2) // 2
        depth_mm = depth_frame[cy, cx]

        label = f"{classes[cls_id]} {conf:.1f}% | {depth_mm}mm"

        cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)
        cv2.putText(display, label, (x1, y1 - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    cv2.imshow("YOLO Predict", display)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cv2.destroyAllWindows()
img_node.destroy_node()
rclpy.shutdown()
print("예측 종료")
