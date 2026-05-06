#!/usr/bin/env python3
# v1.1 | 2026.05.06 | /robot/target_candidate + /robot/sort_task 구독 추가
#
# integration/task_executor.py와 동일한 ROS2 토픽 인터페이스.
# DRL SDK(motion.py) → gz_motion.py, gripper → no-op 으로 대체.
# coord_transform은 동일 로직 인라인 (calibration 행렬은 단위행렬, 추후 교체 가능).

import json
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from doobe_gazebo import gz_motion

VISION_WAIT_SEC = 5.0

# camera_link → robot base 변환 행렬 (단위행렬 = 미보정)
# 실제 캘리브레이션 행렬로 교체 시 여기서 수정
T_CAM_TO_BASE: np.ndarray = np.eye(4)


def _cam_to_base_mm(pos_m: dict) -> tuple:
    p = np.array([pos_m["x"], pos_m["y"], pos_m["z"], 1.0])
    r = T_CAM_TO_BASE @ p
    return float(r[0] * 1000), float(r[1] * 1000), float(r[2] * 1000)


def _scale_to_mm(coords: dict, unit: str) -> tuple:
    scale = {"m": 1000.0, "meter": 1000.0, "meters": 1000.0, "cm": 10.0}.get(
        str(unit or "mm").lower(), 1.0)
    return (
        float(coords.get("x", 0)) * scale,
        float(coords.get("y", 0)) * scale,
        float(coords.get("z", 0)) * scale,
    )


class GzTaskExecutor(Node):
    def __init__(self):
        super().__init__("gz_task_executor")

        self.create_subscription(String, "/system/command",        self._on_command,          10)
        self.create_subscription(String, "/vision/detected_objects", self._on_vision,          10)
        self.create_subscription(String, "/robot/target_candidate", self._on_target_candidate, 10)
        self.create_subscription(String, "/robot/sort_task",        self._on_sort_task,        10)
        self._status_pub = self.create_publisher(String, "/robot/status", 10)

        self._vision_data = None
        self._vision_lock = threading.Lock()
        self._busy = False

        gz_motion.init(self)
        self.get_logger().info("gz_task_executor 시작")

    # ------------------------------------------------------------------ #
    # 토픽 콜백
    # ------------------------------------------------------------------ #

    def _on_vision(self, msg: String):
        with self._vision_lock:
            try:
                self._vision_data = json.loads(msg.data)
            except json.JSONDecodeError as exc:
                self.get_logger().warn(f"vision JSON 파싱 오류: {exc}")

    def _on_command(self, msg: String):
        if self._busy:
            self.get_logger().warn("이미 작업 중입니다. 명령 무시.")
            return
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f"command JSON 파싱 오류: {exc}")
            return
        threading.Thread(target=self._execute, args=(command,), daemon=True).start()

    # ------------------------------------------------------------------ #
    # 새 토픽 콜백 (server.py sh_integration_catch 버전)
    # ------------------------------------------------------------------ #

    def _on_target_candidate(self, msg: String):
        """server.py가 발행하는 단일 pick 명령을 받아 gz_motion.pick 호출."""
        if self._busy:
            self.get_logger().warn("이미 작업 중. target_candidate 무시.")
            return
        try:
            candidate = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f"target_candidate JSON 파싱 오류: {exc}")
            return
        threading.Thread(target=self._execute_pick, args=(candidate,), daemon=True).start()

    def _execute_pick(self, candidate: dict):
        self._busy = True
        object_id = candidate.get("object_id", "unknown")
        cmd_stub = {"raw_text": candidate.get("raw_text", ""),
                    "command_id": candidate.get("command_id")}
        try:
            self._publish_status("executing", cmd_stub, step=0, total=1,
                                 message=f"{object_id} pick 시작", target_id=object_id)
            x_mm, y_mm, z_mm = self._extract_coords_mm(candidate)
            self.get_logger().info(f"[pick] {object_id}: ({x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}) mm")
            gz_motion.pick(x_mm, y_mm, z_mm)
            gz_motion.go_home()
            self._publish_status("done", cmd_stub, step=1, total=1,
                                 message=f"{object_id} pick 완료", target_id=object_id)
        except Exception as exc:
            self.get_logger().error(f"pick 실행 오류: {exc}")
            self._publish_status("error", cmd_stub, message=str(exc))
        finally:
            self._busy = False

    def _on_sort_task(self, msg: String):
        """server.py가 발행하는 sort 명령 묶음을 받아 pick/place 반복 실행."""
        if self._busy:
            self.get_logger().warn("이미 작업 중. sort_task 무시.")
            return
        try:
            task = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f"sort_task JSON 파싱 오류: {exc}")
            return
        threading.Thread(target=self._execute_sort_task, args=(task,), daemon=True).start()

    def _execute_sort_task(self, task: dict):
        self._busy = True
        command = task.get("command") or {}
        objects = (task.get("vision") or {}).get("objects") or []
        total = len(objects)
        try:
            self._publish_status("executing", command, step=0, total=total, message="정리 시작")
            for i, obj in enumerate(objects):
                dest_key = self._get_destination(obj, command)
                if dest_key is None:
                    self.get_logger().warn(f"{obj.get('id')} 목적지 없음, 건너뜀")
                    continue
                label = obj.get("name") or \
                        f"{obj.get('color', '')} {obj.get('category', '')}".strip()
                self._publish_status("moving", command, step=i + 1, total=total,
                                     message=f"{label} → {dest_key}",
                                     target_id=obj.get("id"))
                x_mm, y_mm, z_mm = self._extract_coords_mm(obj)
                self.get_logger().info(
                    f"[sort] {label}: ({x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}) mm → {dest_key}")
                gz_motion.pick(x_mm, y_mm, z_mm)
                gz_motion.place(dest_key)
            gz_motion.go_home()
            self._publish_status("done", command, step=total, total=total, message="정리 완료")
        except Exception as exc:
            self.get_logger().error(f"sort 실행 오류: {exc}")
            self._publish_status("error", command, message=str(exc))
        finally:
            self._busy = False

    def _extract_coords_mm(self, data: dict) -> tuple:
        """robot_base_coordinates 우선, 없으면 camera_coordinates 변환."""
        rbc = data.get("robot_base_coordinates")
        if rbc:
            unit = data.get("robot_base_unit") or data.get("coordinate_unit") or "mm"
            return _scale_to_mm(rbc, unit)
        cc = data.get("camera_coordinates") or data.get("coordinates")
        if cc:
            unit = data.get("camera_unit") or data.get("coordinate_unit") or "m"
            return _cam_to_base_mm(cc) if unit in ("m", "meter", "meters") \
                   else _scale_to_mm(cc, unit)
        return (0.0, 0.0, 0.0)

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
        targets = set(command.get("targets", []))
        return [o for o in vision.get("objects", []) if o.get("category") in targets]

    def _get_destination(self, obj: dict, command: dict):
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
                gz_motion.go_home()
                return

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

                coords = obj.get("coordinates") or {}
                x_mm, y_mm, z_mm = _cam_to_base_mm(coords)
                gz_motion.pick(x_mm, y_mm, z_mm)
                gz_motion.place(dest_key)

            gz_motion.go_home()
            self._publish_status("done", command, step=total, total=total, message="작업 완료")

        except Exception as exc:
            self.get_logger().error(f"실행 오류: {exc}")
            self._publish_status("error", command, message=str(exc))
        finally:
            self._busy = False


def main():
    rclpy.init()
    node = GzTaskExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
