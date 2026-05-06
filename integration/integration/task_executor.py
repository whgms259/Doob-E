#!/usr/bin/env python3
"""
task_executor.py

/system/command 수신 → vision 데이터에서 대상 물체 선택 → pick/place 실행 → /robot/status 발행
"""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from coord_transform import cam_to_base_mm
from motion import go_home, pick, place

VISION_WAIT_SEC = 5.0   # vision 데이터 대기 최대 시간


class TaskExecutor(Node):
    def __init__(self):
        super().__init__("task_executor")

        self.create_subscription(String, "/system/command", self._on_command, 10)
        self.create_subscription(String, "/vision/detected_objects", self._on_vision, 10)
        self._status_pub = self.create_publisher(String, "/robot/status", 10)

        self._vision_data = None
        self._vision_lock = threading.Lock()
        self._busy = False

    # ------------------------------------------------------------------ #
    # 토픽 콜백
    # ------------------------------------------------------------------ #

    def _on_vision(self, msg):
        with self._vision_lock:
            try:
                self._vision_data = json.loads(msg.data)
            except json.JSONDecodeError as e:
                self.get_logger().warn(f"vision JSON parse error: {e}")

    def _on_command(self, msg):
        if self._busy:
            self.get_logger().warn("이미 작업 중입니다. 명령 무시.")
            return
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f"command JSON parse error: {e}")
            return

        threading.Thread(target=self._execute, args=(command,), daemon=True).start()

    # ------------------------------------------------------------------ #
    # 내부 유틸
    # ------------------------------------------------------------------ #

    def _get_vision(self):
        with self._vision_lock:
            return self._vision_data

    def _publish_status(self, state: str, command: dict,
                        step: int = 0, total: int = 0,
                        message: str = "", target_id: str = None):
        payload = {
            "topic": "/robot/status",
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "state": state,
            "current_target_id": target_id,
            "task_progress": {"current": step, "total": total},
            "message": message,
            "raw_text": command.get("raw_text", ""),
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _select_objects(self, command: dict, vision: dict) -> list:
        """vision 목록에서 command targets에 해당하는 물체만 반환."""
        targets = set(command.get("targets", []))
        return [o for o in vision.get("objects", []) if o.get("category") in targets]

    def _get_destination(self, obj: dict, command: dict) -> str | None:
        """물체의 shape/color 기준으로 목적지 key 반환."""
        # tool 카테고리는 destinations["tool"]로 고정
        if obj.get("category") == "tool":
            return (command.get("destinations") or {}).get("tool", "toolbox_main")

        criteria = command.get("primary_criteria")
        destinations = command.get("destinations") or {}

        if criteria == "shape":
            return destinations.get(obj.get("shape"))
        if criteria == "color":
            return destinations.get(obj.get("color"))
        return None

    # ------------------------------------------------------------------ #
    # 실행 루프
    # ------------------------------------------------------------------ #

    def _execute(self, command: dict):
        self._busy = True
        action = command.get("action")

        try:
            if action == "stop":
                self._publish_status("stopped", command, message="작업 중지")
                go_home()
                return

            # vision 데이터 대기
            vision = None
            deadline = time.time() + VISION_WAIT_SEC
            while time.time() < deadline:
                vision = self._get_vision()
                if vision:
                    break
                time.sleep(0.1)

            if not vision:
                self._publish_status("error", command, message="vision 데이터 수신 실패")
                return

            target_objects = self._select_objects(command, vision)

            if not target_objects:
                self._publish_status("done", command, message="대상 물체 없음")
                return

            total = len(target_objects)
            self._publish_status("executing", command, step=0, total=total, message="작업 시작")

            for i, obj in enumerate(target_objects):
                dest_key = self._get_destination(obj, command)
                if dest_key is None:
                    self.get_logger().warn(f"{obj.get('id')} 목적지 없음, 건너뜀")
                    continue

                label = obj.get("name") or f"{obj.get('color', '')} {obj.get('category', '')}".strip()
                self._publish_status(
                    "moving", command,
                    step=i + 1, total=total,
                    message=f"{label} → {dest_key} 이동 중",
                    target_id=obj.get("id"),
                )

                x_mm, y_mm, z_mm = cam_to_base_mm(obj["coordinates"])
                pick(x_mm, y_mm, z_mm)
                place(dest_key)

            go_home()
            self._publish_status("done", command, step=total, total=total, message="작업 완료")

        except Exception as e:
            self.get_logger().error(f"실행 오류: {e}")
            self._publish_status("error", command, message=str(e))
        finally:
            self._busy = False


def main():
    rclpy.init()
    node = TaskExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
