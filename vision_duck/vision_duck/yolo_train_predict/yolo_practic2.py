import sys
import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from ultralytics import YOLO
from onrobot import RG

sys.path.insert(0, "/home/kimd/doobE/src/vision_duck/vision_duck/Calibration_Tutorial")
from realsense import ImgNode

import DR_init

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY    = 40
ACC         = 60

DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

GRIPPER_NAME     = "rg2"
TOOLCHARGER_IP   = "192.168.1.1"
TOOLCHARGER_PORT = "502"

MODEL_PATH     = "/home/kimd/doobE/src/vision_duck/vision_duck/dobby2/train_20260501_203352/weights/best.pt"
GRIPPER2CAM    = "/home/kimd/doobE/src/vision_duck/vision_duck/Calibration_Tutorial/T_gripper2camera.npy"
CONF_THRESHOLD = 0.5
DETECT_FRAMES  = 5

J_READY  = [0, 0, 90, 0, 90, 0]
DROP_POS = [400, 0, 300, 0, 180, 0]  # 내려놓을 위치 (필요시 수정)


class YoloPickNode(Node):
    def __init__(self):
        super().__init__("yolo_pick_node", namespace=ROBOT_ID)
        DR_init.__dsr__node = self

        from DSR_ROBOT2 import get_current_posx, movej, movel, wait, DR_MV_MOD_REL
        from DR_common2 import posx, posj

        self.get_current_posx = get_current_posx
        self.movej  = movej
        self.movel  = movel
        self.wait   = wait
        self.posx   = posx
        self.posj   = posj
        self.DR_MV_MOD_REL = DR_MV_MOD_REL

        self.img_node    = ImgNode()
        self.model       = YOLO(MODEL_PATH)
        self.gripper     = RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT)
        self.gripper2cam = np.load(GRIPPER2CAM)

        rclpy.spin_once(self.img_node, timeout_sec=1.0)
        self.intrinsics = self.img_node.get_camera_intrinsic()

        self.movej(self.posj(J_READY), vel=VELOCITY, acc=ACC)
        self.gripper.open_gripper()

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
        base2gripper = self.get_robot_pose_matrix(*self.get_current_posx()[0])
        base2cam     = base2gripper @ self.gripper2cam
        robot_coord  = base2cam @ coord

        return robot_coord[:3]

    def pick_and_drop(self, x, y, z):
        current_pos = self.get_current_posx()[0]
        pick_pos    = self.posx([x, y, z, current_pos[3], current_pos[4], current_pos[5]])

        self.movel(pick_pos, vel=VELOCITY, acc=ACC)
        self.movel(self.posx([0, 0, -20, 0, 0, 0]), vel=VELOCITY, acc=ACC, mod=self.DR_MV_MOD_REL)

        self.gripper.close_gripper()
        self.wait(1)

        self.movel(self.posx([0, 0, 20, 0, 0, 0]), vel=VELOCITY, acc=ACC, mod=self.DR_MV_MOD_REL)
        self.movel(self.posx(DROP_POS), vel=VELOCITY, acc=ACC)

        self.gripper.open_gripper()
        self.wait(1)

        self.movej(self.posj(J_READY), vel=VELOCITY, acc=ACC)

    def run(self):
        detect_count = 0
        print("YOLO 픽앤플레이스 시작 (종료: Q)")

        while True:
            rclpy.spin_once(self.img_node, timeout_sec=0.1)
            color_frame = self.img_node.get_color_frame()
            depth_frame = self.img_node.get_depth_frame()

            if color_frame is None or depth_frame is None:
                continue

            results  = self.model.predict(source=color_frame, conf=CONF_THRESHOLD, verbose=False)
            boxes    = results[0].boxes
            display  = color_frame.copy()
            best_box = None

            if len(boxes) > 0:
                best_idx = int(boxes.conf.argmax())
                best_box = boxes[best_idx]

            for box in boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                conf  = float(box.conf[0]) * 100
                cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(display, f"bolt {conf:.1f}%", (x1, y1 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            if best_box is not None:
                detect_count += 1
                if detect_count >= DETECT_FRAMES:
                    x1, y1, x2, y2 = map(int, best_box.xyxy[0])
                    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                    cv2.circle(display, (cx, cy), 8, (0, 0, 255), -1)

                    robot_pos = self.pixel_to_robot(cx, cy, depth_frame)
                    if robot_pos is not None:
                        print(f"집기 실행: {robot_pos}")
                        self.pick_and_drop(*robot_pos)
                        detect_count = 0
            else:
                detect_count = 0

            cv2.putText(display, f"감지: {detect_count}/{DETECT_FRAMES}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
            cv2.imshow("YOLO Pick & Place", display)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        cv2.destroyAllWindows()


def main():
    rclpy.init()
    try:
        node = YoloPickNode()
        node.run()
    except KeyboardInterrupt:
        print("종료")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
