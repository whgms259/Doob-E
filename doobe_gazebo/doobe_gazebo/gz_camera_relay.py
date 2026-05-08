#!/usr/bin/env python3
# v1.0 | 2026.05.04 | Gazebo 카메라 토픽 → robot_web 기대 토픽 relay
#   color      : /d435i/color/image_raw      → /camera/camera/color/image_raw
#   depth      : /d435i/depth/image_raw      → /camera/camera/aligned_depth_to_color/image_raw
#                (float32 m → uint16 mm 변환, server.py 호환)
#   camera_info: /d435i/color/camera_info    → /camera/camera/color/camera_info

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class GzCameraRelay(Node):
    def __init__(self):
        super().__init__("gz_camera_relay")

        self.create_subscription(Image, "/d435i/color/image_raw", self._on_color, 10)
        self._color_pub = self.create_publisher(Image, "/camera/camera/color/image_raw", 10)

        self.create_subscription(Image, "/d435i/depth/image_raw", self._on_depth, 10)
        self._depth_pub = self.create_publisher(
            Image, "/camera/camera/aligned_depth_to_color/image_raw", 10
        )

        self.create_subscription(CameraInfo, "/d435i/color/camera_info", self._on_info, 10)
        self._info_pub = self.create_publisher(
            CameraInfo, "/camera/camera/color/camera_info", 10
        )

        self.get_logger().info("gz_camera_relay 시작")

    def _on_color(self, msg: Image):
        self._color_pub.publish(msg)

    def _on_info(self, msg: CameraInfo):
        self._info_pub.publish(msg)

    def _on_depth(self, msg: Image):
        # Gazebo depth: 32FC1 float32 meters → uint16 millimeters (server.py 호환)
        try:
            arr = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(
                msg.height, msg.width
            )
            # Gazebo는 측정 불가 영역(out-of-range, 카메라 frustum 밖)을 NaN/Inf로
            # 보냄. .clip()은 NaN을 그대로 두고 .astype(uint16)이 0으로 변환 →
            # server.py의 get_depth_at 필터(patch > 0)에서 제외 → "no depth, dropping".
            # 명시적으로 NaN/Inf를 0으로 변환해 뒤 단계가 일관되게 "값 없음"으로 처리.
            arr = np.nan_to_num(arr, nan=0.0, posinf=0.0, neginf=0.0)
            arr_mm = (arr * 1000.0).clip(0, 65535).astype(np.uint16)

            out = Image()
            out.header = msg.header
            out.height = msg.height
            out.width = msg.width
            out.encoding = "16UC1"
            out.is_bigendian = 0
            out.step = msg.width * 2
            out.data = arr_mm.tobytes()
            self._depth_pub.publish(out)
        except Exception as exc:
            self.get_logger().warn(f"depth 변환 실패: {exc}")


def main():
    rclpy.init()
    node = GzCameraRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
