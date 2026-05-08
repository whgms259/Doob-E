import sys
import os
import glob

sys.path.insert(0, "/home/kimd/doobE/src/vision_duck/vision_duck/Calibration_Tutorial")

import rclpy
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from ultralytics import YOLO
from onrobot import RG
from realsense import ImgNode

import DR_init

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY    = 80
ACC         = 120

DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

GRIPPER_NAME     = "rg2"
TOOLCHARGER_IP   = "192.168.1.1"
TOOLCHARGER_PORT = "502"

VISION_DIR  = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GRIPPER2CAM = os.path.join(VISION_DIR, "Calibration_Tutorial", "T_gripper2camera.npy")

_candidates = sorted(glob.glob(os.path.join(VISION_DIR, "dobby6", "train_*", "weights", "best.pt")))
MODEL_PATH  = _candidates[-1]

CONF_THRESHOLD   = 0.5
DETECT_FRAMES    = 5
NO_DETECT_FRAMES = 20

ORIGIN_POS = [459.99, -30.0, 445.90, 87.55, 179.97, 85.15]

TASK_SEQUENCE = [
    # Step 1~4: Red
    ("R_T_N", [313.760, -372.880, 323.730, 128.510, 175.190, 132.700]),
    ("R_R_N", [313.760, -435.860, 323.780, 128.510, 175.200, 132.700]),
    ("R_H_N", [313.780, -499.590, 323.750, 128.520, 175.190, 132.700]),
    ("R_C_N", [313.740, -561.900, 323.830, 128.530, 175.190, 132.710]),
    # Step 5~8: Blue
    ("B_T_N", [225.510, -374.670, 323.740, 128.510, 175.190, 132.700]),
    ("B_R_N", [225.530, -434.350, 323.740, 128.510, 175.190, 132.700]),
    ("B_H_N", [225.540, -505.040, 323.770, 128.520, 175.190, 132.710]),
    ("B_C_N", [225.530, -558.250, 323.740, 128.510, 175.190, 132.700]),
    # Step 9~12: Green
    ("G_T_N", [139.020, -374.810, 323.740, 128.510, 175.190, 132.700]),
    ("G_R_N", [139.070, -433.010, 323.740, 128.520, 175.190, 132.700]),
    ("G_H_N", [139.040, -497.060, 323.760, 128.520, 175.190, 132.710]),
    ("G_C_N", [139.040, -557.580, 323.770, 128.540, 175.190, 132.720]),
    # Step 13~16: Yellow
    ("Y_T_N", [ 54.210, -369.490, 323.740, 128.520, 175.190, 132.700]),
    ("Y_R_N", [ 54.210, -424.450, 323.720, 128.500, 175.180, 132.680]),
    ("Y_H_N", [ 54.220, -495.340, 323.730, 128.510, 175.190, 132.690]),
    ("Y_C_N", [ 54.220, -555.880, 323.740, 128.510, 175.190, 132.690]),
]

# ---- DSR 모듈 레벨 설정 ----
rclpy.init()
dsr_node = rclpy.create_node("yolo_sort_dsr", namespace=ROBOT_ID)
DR_init.__dsr__node = dsr_node

from DSR_ROBOT2 import get_current_posx, movej, movel, wait, DR_MV_MOD_REL
from DR_common2 import posx

gripper = RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT)
# ----------------------------


class YoloSortNode:
    def __init__(self):
        self.img_node    = ImgNode()
        self.model       = YOLO(MODEL_PATH)
        self.gripper2cam = np.load(GRIPPER2CAM)

        print("카메라 intrinsics 수신 대기 중...")
        while self.img_node.get_camera_intrinsic() is None:
            rclpy.spin_once(self.img_node, timeout_sec=0.5)
        self.intrinsics = self.img_node.get_camera_intrinsic()
        print("카메라 intrinsics 수신 완료")

        print(f"모델 로드 완료: {MODEL_PATH}")
        print(f"클래스 목록: {self.model.names}")

    def get_robot_pose_matrix(self, x, y, z, rx, ry, rz):
        R = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3]  = [x, y, z]
        return T

    def pixel_to_robot(self, cx, cy, depth_frame):
        z = float(depth_frame[cy, cx])
        if z == 0:
            return None

        intr  = self.intrinsics
        cam_x = (cx - intr["ppx"]) * z / intr["fx"]
        cam_y = (cy - intr["ppy"]) * z / intr["fy"]

        coord        = np.array([cam_x, cam_y, z, 1.0])
        base2gripper = self.get_robot_pose_matrix(*get_current_posx()[0])
        base2cam     = base2gripper @ self.gripper2cam
        robot_coord  = base2cam @ coord

        return robot_coord[:3]

    def pick_and_drop(self, robot_pos, drop_pos):
        x, y, z     = robot_pos
        current_pos = get_current_posx()[0]
        pick_pos    = posx([x, y, z, current_pos[3], current_pos[4], current_pos[5]])

        movel(pick_pos, vel=VELOCITY, acc=ACC)
        movel(posx([0, 0, -20, 0, 0, 0]), vel=VELOCITY, acc=ACC, mod=DR_MV_MOD_REL)

        gripper.close_gripper()
        wait(1)

        movel(posx([0, 0, 20, 0, 0, 0]), vel=VELOCITY, acc=ACC, mod=DR_MV_MOD_REL)
        drop_high = drop_pos[:2] + [drop_pos[2] + 30] + drop_pos[3:]
        movej(posx(drop_high), vel=VELOCITY, acc=ACC)
        movel(posx(drop_pos), vel=VELOCITY, acc=ACC)

        gripper.open_gripper()
        wait(1)

        movej(posx(ORIGIN_POS), vel=VELOCITY, acc=ACC)

    def _collect_all(self, class_name, drop_pos):
        """Returns True if at least one object was picked, False if none detected."""
        detect_count    = 0
        no_detect_count = 0
        picked          = False

        while no_detect_count < NO_DETECT_FRAMES:
            rclpy.spin_once(self.img_node, timeout_sec=0.1)
            color_frame = self.img_node.get_color_frame()
            depth_frame = self.img_node.get_depth_frame()

            if color_frame is None or depth_frame is None:
                continue

            results      = self.model.predict(source=color_frame, conf=CONF_THRESHOLD, verbose=False)
            obbs         = results[0].obb
            if obbs is None or len(obbs) == 0:
                no_detect_count += 1
                detect_count     = 0
                display = color_frame.copy()
                status = (f"[{class_name}]  감지: 0/{DETECT_FRAMES}"
                          f"  미감지: {no_detect_count}/{NO_DETECT_FRAMES}")
                cv2.putText(display, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                cv2.imshow("YOLO Sort", display)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    raise KeyboardInterrupt
                continue

            target_obbs = [o for o in obbs if self.model.names[int(o.cls[0])] == class_name]

            display = color_frame.copy()
            for o in obbs:
                name      = self.model.names[int(o.cls[0])]
                box_color = (0, 255, 0) if name == class_name else (160, 160, 160)
                corners   = o.xyxyxyxy[0].cpu().numpy().reshape(4, 2).astype(int)
                cv2.polylines(display, [corners], True, box_color, 2)
                x1, y1   = corners.min(axis=0)
                cv2.putText(display, f"{name} {float(o.conf[0])*100:.1f}%",
                            (x1, max(y1 - 8, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1)

            if target_obbs:
                no_detect_count = 0
                detect_count   += 1

                if detect_count >= DETECT_FRAMES:
                    best   = max(target_obbs, key=lambda o: float(o.conf[0]))
                    cx     = int(float(best.xywhr[0][0]))
                    cy     = int(float(best.xywhr[0][1]))
                    cv2.circle(display, (cx, cy), 8, (0, 0, 255), -1)

                    robot_pos = self.pixel_to_robot(cx, cy, depth_frame)
                    if robot_pos is not None:
                        print(f"  집기: {class_name} @ {np.round(robot_pos, 2)}")
                        cv2.imshow("YOLO Sort", display)
                        cv2.waitKey(1)
                        self.pick_and_drop(robot_pos, drop_pos)
                        picked       = True
                        detect_count = 0
                    else:
                        detect_count = 0
            else:
                no_detect_count += 1
                detect_count     = 0

            status = (f"[{class_name}]  감지: {detect_count}/{DETECT_FRAMES}"
                      f"  미감지: {no_detect_count}/{NO_DETECT_FRAMES}")
            cv2.putText(display, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            cv2.imshow("YOLO Sort", display)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                raise KeyboardInterrupt

        print(f"  {class_name} 수집 완료")
        return picked

    def run(self):
        movel(posx(ORIGIN_POS), vel=VELOCITY, acc=ACC)
        gripper.open_gripper()

        round_num = 1
        while True:
            print(f"\n========== 라운드 {round_num} 시작 ==========")
            picked_this_round = False

            for class_name, drop_pos in TASK_SEQUENCE:
                print(f"\n=== {class_name} 수집 시작 ===")
                if self._collect_all(class_name, drop_pos):
                    picked_this_round = True

            if not picked_this_round:
                print(f"\n라운드 {round_num}: 감지된 물체 없음 → 작업 종료")
                break

            print(f"\n라운드 {round_num} 완료, 다음 라운드 진행...")
            round_num += 1

        movel(posx(ORIGIN_POS), vel=VELOCITY, acc=ACC)
        print("\n모든 작업 완료")
        cv2.destroyAllWindows()


def main():
    try:
        node = YoloSortNode()
        node.run()
    except KeyboardInterrupt:
        print("종료")
    finally:
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
