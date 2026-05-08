#!/usr/bin/env python3
import json
import os
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from scipy.spatial.transform import Rotation
from std_msgs.msg import String

from common.coord_transform import coordinates_to_mm, transform_camera_to_base
from common.doobe_node import DoobENode
from common.object_selector import (
    object_is_excluded,
    object_matches_selector,
    parse_exclude_entry,
)

SIM_MODE = os.environ.get("ROBOT_SIM_MODE", "").lower() == "gazebo"
SIM_CAMERA_FRAME = os.environ.get("ROBOT_SIM_CAMERA_FRAME", "d435i_color_optical_frame")
SIM_GRIPPER_FRAME = os.environ.get("ROBOT_SIM_GRIPPER_FRAME", "attach_link")


ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")
DRY_RUN = os.environ.get("ROBOT_SORT_DRY_RUN", "1").lower() not in {"0", "false", "no", "off"}
EXECUTE_SORT = os.environ.get("ROBOT_EXECUTE_SORT", "0").lower() in {"1", "true", "yes", "on"}
VELOCITY = float(os.environ.get("ROBOT_SORT_VEL", "30.0"))
ACCEL = float(os.environ.get("ROBOT_SORT_ACC", "30.0"))
PICK_VELOCITY = float(os.environ.get("ROBOT_SORT_PICK_VEL", "12.0"))
PICK_ACCEL = float(os.environ.get("ROBOT_SORT_PICK_ACC", "12.0"))
PICK_DESCEND_MM = float(os.environ.get("ROBOT_SORT_PICK_DESCEND_MM", "-20.0"))
PICK_DESCEND_MM_BY_CATEGORY = {
    "nut": float(os.environ.get("ROBOT_SORT_PICK_DESCEND_MM_NUT", str(PICK_DESCEND_MM))),
    "bolt": float(os.environ.get("ROBOT_SORT_PICK_DESCEND_MM_BOLT", str(PICK_DESCEND_MM))),
    "tool": float(os.environ.get("ROBOT_SORT_PICK_DESCEND_MM_TOOL", str(PICK_DESCEND_MM))),
}
PICK_LIFT_MM = float(os.environ.get("ROBOT_SORT_PICK_LIFT_MM", "20.0"))
DROP_APPROACH_MM = float(os.environ.get("ROBOT_SORT_DROP_APPROACH_MM", "30.0"))
_ORIGIN_DEFAULT = (
    "367.93,6.11,234.42,-117.40,179.97,-27.39"  # sim attach_link HOME pose
    if SIM_MODE else
    "459.99,-30.0,445.90,87.55,179.97,85.15"    # real flange
)
ORIGIN_POS = [
    float(value)
    for value in os.environ.get("ROBOT_SORT_ORIGIN_POS", _ORIGIN_DEFAULT).split(",")
]
BIN_POSITIONS_JSON = os.environ.get("ROBOT_BIN_POSITIONS_JSON", "")
FIREBASE_KEY_PATH = os.environ.get(
    "ROBOT_FIREBASE_KEY",
    os.path.join(os.path.dirname(__file__), "serviceAccountKey.json"),
)
FIREBASE_DB_URL = os.environ.get(
    "ROBOT_FIREBASE_DB_URL",
    "https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app",
)
# Default: workspace-internal calibration (src/calibration/T_gripper2camera.npy).
# Override with ROBOT_GRIPPER_TO_CAMERA env when using a different calibration.
_DEFAULT_CALIB_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "calibration", "T_gripper2camera.npy")
)
GRIPPER_TO_CAMERA_PATH = os.environ.get("ROBOT_GRIPPER_TO_CAMERA", _DEFAULT_CALIB_PATH)
SIM_DROP_Z_OFFSET_MM = float(os.environ.get("ROBOT_SORT_SIM_DROP_Z_OFFSET_MM", "-185.0"))
# PICK_Z_OFFSET_MM: pick_pose의 z를 vision z 위로 이만큼 올림. SIM 환경에서
# attach_link가 fingertip보다 위에 있어 그리퍼가 정확히 객체에 닿도록 보정.
# action_node의 ROBOT_PICK_Z_OFFSET_MM과 동일 컨벤션. default 0.0이면 보정 없음
# (real-robot baseline 동작 유지). doobe_gazebo.launch.py가 SIM에서 15.0으로 override.
PICK_Z_OFFSET_MM = float(os.environ.get("ROBOT_SORT_PICK_Z_OFFSET_MM", "0.0"))


COLOR_CODE = {"red": "R", "blue": "B", "green": "G"}
SHAPE_CODE = {"square": "R", "hexagon": "H", "cross": "C"}
TOOL_CODE = {
    "hammer": "H",
    "box_end": "B",
    "box-end": "B",
    "box_end_wrench": "B",
    "wrench": "B",
    "monkey": "M",
    "monkey_wrench": "M",
    "plier": "P",
    "pliers": "P",
    "driver": "D",
    "screwdriver": "D",
}
def now_iso():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def summarize_plan_items(items):
    summary = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
    for item in items or []:
        category = (item.get("object") or {}).get("category") or "unknown"
        if category not in summary:
            summary[category] = 0
        summary[category] += 1
        summary["total"] += 1
    return summary


def build_item_label(obj):
    category = obj.get("category")
    color = obj.get("color")
    shape = obj.get("shape")
    color_code = COLOR_CODE.get(color)
    if category == "bolt" and color_code:
        return f"{color_code}_Z_B"
    if category == "nut" and color_code:
        shape_code = SHAPE_CODE.get(shape)
        if shape_code:
            return f"{color_code}_{shape_code}_N"
    if category == "tool":
        return TOOL_CODE.get(str(obj.get("name") or "").lower())
    return None


def load_bin_positions_from_json(path):
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if isinstance(payload, dict) and "bin_positions" in payload:
        payload = payload["bin_positions"]
    if isinstance(payload, list):
        return {
            str(item["item"]): [item["x"], item["y"], item["z"], item["a"], item["b"], item["c"]]
            for item in payload
            if item and item.get("item")
        }
    if isinstance(payload, dict):
        return {
            str(key): value
            for key, value in payload.items()
            if isinstance(value, list) and len(value) >= 6
        }
    raise ValueError(f"unsupported bin json format: {path}")


def load_bin_positions_from_firebase():
    import firebase_admin
    from firebase_admin import credentials, db

    if not Path(FIREBASE_KEY_PATH).exists():
        raise FileNotFoundError(FIREBASE_KEY_PATH)
    if not firebase_admin._apps:
        firebase_admin.initialize_app(credentials.Certificate(FIREBASE_KEY_PATH), {"databaseURL": FIREBASE_DB_URL})

    process = db.reference("factory_operations/prosess1").get()
    if isinstance(process, list):
        steps = [value for value in process if value is not None]
    elif isinstance(process, dict):
        steps = [value for key, value in sorted(process.items(), key=lambda item: int(item[0])) if value is not None]
    else:
        return {}

    return {
        step["item"]: [step["x"], step["y"], step["z"], step["a"], step["b"], step["c"]]
        for step in steps
        if step.get("item")
    }


def load_bin_positions():
    if BIN_POSITIONS_JSON:
        return load_bin_positions_from_json(BIN_POSITIONS_JSON), f"json:{BIN_POSITIONS_JSON}"
    return load_bin_positions_from_firebase(), f"firebase:{FIREBASE_DB_URL}"


def load_dsr_api(node):
    try:
        if SIM_MODE:
            import sim_dsr_shim as api
            return {
                # sim_dsr_shim defines DR_MV_MOD_REL="rel" sentinel and posx()
                # as drop-in replacements for DR_common2/DSR_ROBOT2 — yun verified.
                "DR_MV_MOD_REL": api.DR_MV_MOD_REL,
                "get_current_posx": api.get_current_posx,
                "movel": api.movel,
                "mwait": api.mwait,
                "posx": api.posx,
            }, None
        import DR_init
        DR_init.__dsr__id = ROBOT_ID
        DR_init.__dsr__model = ROBOT_MODEL
        DR_init.__dsr__node = node
        from DSR_ROBOT2 import DR_MV_MOD_REL, get_current_posx, movel, mwait
        from DR_common2 import posx
        return {
            "DR_MV_MOD_REL": DR_MV_MOD_REL,
            "get_current_posx": get_current_posx,
            "movel": movel,
            "mwait": mwait,
            "posx": posx,
        }, None
    except Exception as exc:
        return None, str(exc)


def load_gripper():
    try:
        if SIM_MODE:
            from sim_gripper import RG
        else:
            from robot_control.onrobot import RG
        name = os.environ.get("ROBOT_GRIPPER_NAME", "rg2")
        ip = os.environ.get("ROBOT_TOOLCHARGER_IP", "192.168.1.1")
        port = os.environ.get("ROBOT_TOOLCHARGER_PORT", "502")
        return RG(name, ip, port), None
    except Exception as exc:
        return None, str(exc)


class RobotSortNode(DoobENode):
    def __init__(self):
        # SIM_MODE: namespace'd node listens on global /tf, /tf_static via remap.
        # Required so get_gripper_to_camera() TF lookup matches Gazebo's global
        # topic. cli_args=None keeps existing behaviour for real-robot mode.
        sim_cli_args = (
            ["--ros-args", "-r", "tf:=/tf", "-r", "tf_static:=/tf_static"]
            if SIM_MODE else None
        )
        super().__init__("robot_sort_node", namespace=ROBOT_ID, cli_args=sim_cli_args)
        if SIM_MODE:
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self.status_pub = self.create_publisher(String, "/robot/status", 10)
        self.create_subscription(String, "/robot/sort_task", self.on_sort_task, 10)
        # Mid-sort fresh-detection round-trip: sort_node sends a request once it
        # is back at HOME between items, server responds with a one-shot YOLO
        # frame on /vision/refresh_response. Coords for the remaining plan items
        # get re-resolved from this fresh frame so any object that was bumped
        # during the previous pick (or shifted due to gripper-ground contact)
        # gets corrected before the robot dives for it.
        self.refresh_request_pub = self.create_publisher(String, "/robot/refresh_vision_request", 10)
        self.create_subscription(String, "/vision/refresh_response", self.on_refresh_response, 10)
        self._latest_refresh_vision = None
        self._refresh_lock = threading.Lock()
        self.pending_tasks = []
        self._abort_requested = False
        # ReentrantCallbackGroup: STOP callback runs concurrently with motion thread
        # so /system/command action='stop' is processed even while a long blocking
        # movel() is in progress (single-threaded executor would queue it until motion ends).
        self._stop_callback_group = ReentrantCallbackGroup()
        self.create_json_subscription(
            "/system/command",
            self.on_system_command,
            callback_group=self._stop_callback_group,
        )
        if SIM_MODE:
            try:
                import sim_dsr_shim as _shim
                _shim.clear_cancel()
            except Exception:
                pass
        self.dsr_api, self.dsr_error = load_dsr_api(self)
        self.gripper, self.gripper_error = load_gripper()
        try:
            self.bin_positions, source = load_bin_positions()
            self.bin_error = None
            self.get_logger().info(f"Loaded bin positions from {source}: {list(self.bin_positions.keys())}")
        except Exception as exc:
            self.bin_positions = {}
            self.bin_error = str(exc)
            self.get_logger().warn(f"Bin positions unavailable: {self.bin_error}")

        sim_info = (
            f" SIM_MODE=gazebo frames={SIM_GRIPPER_FRAME}->{SIM_CAMERA_FRAME}"
            if SIM_MODE else ""
        )
        self.get_logger().info(
            f"Listening on /robot/sort_task. DRY_RUN={DRY_RUN} EXECUTE_SORT={EXECUTE_SORT} "
            f"travel_vel={VELOCITY:.1f} travel_acc={ACCEL:.1f} pick_vel={PICK_VELOCITY:.1f} pick_acc={PICK_ACCEL:.1f}"
            f"{sim_info}"
        )
        if self.dsr_error:
            self.get_logger().warn(f"DSR API unavailable: {self.dsr_error}")
        if self.gripper_error:
            self.get_logger().warn(f"Gripper unavailable: {self.gripper_error}")
        self.get_logger().info(f"Calibration: {GRIPPER_TO_CAMERA_PATH}")
        # Warm the gripper->camera cache once at startup to avoid blocking spin.
        if SIM_MODE:
            try:
                self.get_gripper_to_camera()
            except Exception as exc:
                self.get_logger().error(
                    f"SIM_MODE TF warmup failed (will retry on first sort task): {exc}"
                )

    def publish_status(self, **payload):
        message = {
            "topic": "/robot/status",
            "timestamp": now_iso(),
            **payload,
        }
        msg = String()
        msg.data = json.dumps(message, ensure_ascii=False)
        self.status_pub.publish(msg)

    def on_system_command(self, payload: dict):
        """/system/command JSON already decoded by create_json_subscription.

        action=='stop': set abort flag and (SIM_MODE) call cancel_motion().
        Other actions are ignored here.
        """
        if payload.get("action") == "stop":
            self.get_logger().info("STOP 명령 수신 — 진행 중인 정리 작업 중단 요청")
            self._abort_requested = True
            if SIM_MODE:
                try:
                    import sim_dsr_shim
                    sim_dsr_shim.cancel_motion()
                    self.get_logger().info("sim_dsr_shim.cancel_motion() called")
                except Exception as exc:
                    self.get_logger().warn(f"sim cancel 호출 실패: {exc}")

    def _abort_cleanup(self, raw_text: str = ""):
        """Post-abort: open gripper + return to ORIGIN_POS + clear batch queue + publish idle, reset flag.

        Calls sim_dsr_shim.clear_cancel() so next sort is not blocked.
        ORIGIN_POS (static global) is used as HOME for sort node.
        pending_tasks.clear() ensures the entire batch is cancelled, not just current item.
        """
        self.get_logger().info("Abort cleanup: open gripper + return to ORIGIN_POS + clear batch queue")
        if SIM_MODE:
            try:
                import sim_dsr_shim
                sim_dsr_shim.clear_cancel()
            except Exception:
                pass
        if self.gripper:
            try:
                self.open_gripper()
            except Exception as exc:
                self.get_logger().warn(f"abort cleanup open_gripper 실패: {exc}")
        try:
            self.move_linear(ORIGIN_POS)
        except Exception as exc:
            self.get_logger().error(f"abort ORIGIN_POS 복귀 실패: {exc}")
        self.pending_tasks.clear()
        self._abort_requested = False
        self.publish_status(
            state="idle",
            message="STOP — sort 중단, ORIGIN_POS 복귀 완료",
            raw_text=raw_text,
            task_progress={"current": 0, "total": 1},
        )

    def on_sort_task(self, msg):
        try:
            task = json.loads(msg.data)
            command = task.get("command") or {}
            self.pending_tasks.append(task)
            self.get_logger().info(f"Received sort task: {command.get('command_id')} queue={len(self.pending_tasks)}")
        except Exception as exc:
            self.get_logger().error(f"Invalid sort task: {exc}")

    def get_gripper_to_camera(self):
        """Return 4x4 gripper->camera transform (translation in mm). Cached.

        SIM_MODE: TF lookup SIM_GRIPPER_FRAME -> SIM_CAMERA_FRAME (URDF static).
        Real mode: load .npy from GRIPPER_TO_CAMERA_PATH (hand-eye calibration).
        """
        if hasattr(self, "_gripper_to_camera_cache"):
            return self._gripper_to_camera_cache

        if SIM_MODE:
            deadline = time.monotonic() + 10.0
            last_exc = None
            while time.monotonic() < deadline:
                try:
                    tf = self._tf_buffer.lookup_transform(
                        SIM_GRIPPER_FRAME,
                        SIM_CAMERA_FRAME,
                        rclpy.time.Time(),
                        timeout=Duration(seconds=0.5),
                    )
                    t = tf.transform.translation
                    r = tf.transform.rotation
                    M = np.eye(4)
                    R_mat = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
                    M[:3, :3] = R_mat
                    M[:3, 3] = [t.x * 1000, t.y * 1000, t.z * 1000]  # m -> mm
                    self._gripper_to_camera_cache = M
                    self.get_logger().info(
                        f"sim gripper->camera (TF {SIM_GRIPPER_FRAME}->{SIM_CAMERA_FRAME}):\n"
                        f"  translation_mm = ({M[0,3]:7.1f}, {M[1,3]:7.1f}, {M[2,3]:7.1f})\n"
                        f"  quaternion(xyzw) = ({r.x:.4f}, {r.y:.4f}, {r.z:.4f}, {r.w:.4f})"
                    )
                    return M
                except Exception as exc:
                    last_exc = exc
                    # spin_once instead of time.sleep so that TF subscription callbacks
                    # actually fire while we wait -- critical when called from __init__
                    # warmup before main()'s spin loop has started.
                    rclpy.spin_once(self, timeout_sec=0.3)
            raise RuntimeError(
                f"TF lookup {SIM_GRIPPER_FRAME}->{SIM_CAMERA_FRAME} timeout: {last_exc}"
            )

        if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
            raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
        self._gripper_to_camera_cache = np.load(GRIPPER_TO_CAMERA_PATH)
        return self._gripper_to_camera_cache

    def filter_objects(self, vision, command):
        raw_targets = command.get("targets") or ["nut", "bolt", "tool"]
        targets = [parse_exclude_entry(t) for t in raw_targets]
        targets = [t for t in targets if t]
        exclude = command.get("exclude") or []
        all_objects = vision.get("objects") or []
        filtered = [
            obj for obj in all_objects
            if any(object_matches_selector(obj, sel) for sel in targets)
            and not object_is_excluded(obj, exclude)
        ]
        self.get_logger().info(
            f"[filter_objects] raw_targets={raw_targets} "
            f"selectors={targets} "
            f"vision_count={len(all_objects)} "
            f"vision_summary={[(o.get('id'), o.get('category'), o.get('name')) for o in all_objects]} "
            f"filtered_count={len(filtered)}"
        )
        return filtered

    def get_current_pose(self):
        if not self.dsr_api:
            raise RuntimeError(self.dsr_error or "DSR API unavailable")
        return list(self.dsr_api["get_current_posx"]()[0])

    def get_robot_base_coordinates(self, obj):
        base_coords = obj.get("robot_base_coordinates")
        base_unit = obj.get("robot_base_unit") or "mm"
        if not base_coords:
            preview = obj.get("target_pose_preview") or {}
            base_coords = preview.get("robot_base_coordinates")
            base_unit = preview.get("robot_base_unit") or base_unit
        if base_coords:
            return coordinates_to_mm(base_coords, base_unit), "robot_base_coordinates"

        camera_coords = obj.get("camera_coordinates") or obj.get("coordinates")
        camera_unit = obj.get("camera_unit") or obj.get("coordinate_unit") or "mm"
        if not camera_coords:
            raise ValueError("missing camera_coordinates")
        robot_pose = self.get_current_pose()
        if SIM_MODE:
            gripper_to_camera = self.get_gripper_to_camera()
        else:
            if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
                raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
            gripper_to_camera = GRIPPER_TO_CAMERA_PATH
        return transform_camera_to_base(camera_coords, robot_pose, gripper_to_camera, camera_unit), "camera_to_base"

    def resolve_plan(self, task):
        command = task.get("command") or {}
        vision = task.get("vision") or {}
        objects = self.filter_objects(vision, command)
        self.get_logger().info(f"[resolve_plan] command={command.get('command_id')} targets={command.get('targets')} -> {len(objects)} objs to process")
        plan = []
        errors = []
        for obj in objects:
            self.get_logger().info(f"[resolve] {obj.get('id')} cat={obj.get('category')} name={obj.get('name')} color={obj.get('color')} shape={obj.get('shape')}")
            item_label = build_item_label(obj)
            self.get_logger().info(f"[resolve] {obj.get('id')} item_label={item_label}")
            drop_pose = self.bin_positions.get(item_label) if item_label else None
            self.get_logger().info(f"[resolve] {obj.get('id')} drop_pose={'present' if drop_pose else 'MISSING'}")
            if not item_label:
                errors.append((obj, "label_mapping_failed"))
                continue
            if not drop_pose:
                errors.append((obj, f"bin_not_found:{item_label}"))
                continue
            try:
                coords_mm, coordinate_source = self.get_robot_base_coordinates(obj)
                self.get_logger().info(f"[resolve] {obj.get('id')} base_coords={coords_mm} via {coordinate_source}")
            except Exception as exc:
                self.get_logger().info(f"[resolve] {obj.get('id')} base_transform FAILED: {exc}")
                errors.append((obj, f"base_transform_failed:{exc}"))
                continue
            yaw_offset = obj.get("grasp_yaw_offset_deg")
            try:
                yaw_offset_val = float(yaw_offset) if yaw_offset is not None else 0.0
            except (TypeError, ValueError):
                yaw_offset_val = 0.0
            pick_rz = ORIGIN_POS[5] + yaw_offset_val
            pick_pose = [
                coords_mm["x"],
                coords_mm["y"],
                coords_mm["z"] + PICK_Z_OFFSET_MM,
                ORIGIN_POS[3],
                ORIGIN_POS[4],
                pick_rz,
            ]
            if yaw_offset_val:
                self.get_logger().info(
                    f"OBB yaw applied: {obj.get('id')} offset={yaw_offset_val:+.1f}° "
                    f"rz={ORIGIN_POS[5]:.2f}→{pick_rz:.2f}"
                )
            drop_pose_adjusted = [float(value) for value in drop_pose[:6]]
            if SIM_MODE:
                # Firebase z is real-flange reference; sim attach_link needs offset
                drop_pose_adjusted[2] += SIM_DROP_Z_OFFSET_MM
            plan.append({
                "object": obj,
                "item_label": item_label,
                "coordinate_source": coordinate_source,
                "pick_pose": pick_pose,
                "drop_pose": drop_pose_adjusted,
                "grasp_yaw_offset_deg": yaw_offset_val,
            })
        return plan, errors

    def move_linear(self, pose, relative=False, vel=None, acc=None):
        if not self.dsr_api:
            raise RuntimeError(self.dsr_error or "DSR API unavailable")
        posx = self.dsr_api["posx"]
        move_vel = VELOCITY if vel is None else vel
        move_acc = ACCEL if acc is None else acc
        if relative:
            self.dsr_api["movel"](posx(pose), vel=move_vel, acc=move_acc, mod=self.dsr_api["DR_MV_MOD_REL"])
        else:
            self.dsr_api["movel"](posx(pose), vel=move_vel, acc=move_acc)
        self.dsr_api["mwait"]()

    def close_gripper(self):
        if not self.gripper:
            raise RuntimeError(self.gripper_error or "gripper unavailable")
        self.gripper.close_gripper()
        time.sleep(0.8)

    def open_gripper(self):
        if not self.gripper:
            raise RuntimeError(self.gripper_error or "gripper unavailable")
        self.gripper.open_gripper()
        time.sleep(0.8)

    def on_refresh_response(self, msg):
        """server.py가 보낸 fresh YOLO frame 캐시. refresh_remaining_plan에서 timestamp로 freshness 판정."""
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._refresh_lock:
            self._latest_refresh_vision = payload

    def _match_object(self, old_obj, old_pick_pose, new_objects, max_dist_mm=80.0):
        """category+color+shape 일치 + base 좌표 거리 가장 가까운 detection 선택.

        max_dist_mm: 80mm 안에서만 매칭 — 너무 멀면 다른 객체로 간주, 보수적
        선택. 같은 종류 객체가 여러 개라도 거리로 명확히 구분 가능.
        """
        old_category = old_obj.get("category")
        old_color = old_obj.get("color")
        old_shape = old_obj.get("shape")
        best = None
        best_dist = max_dist_mm
        for obj in new_objects:
            if obj.get("category") != old_category:
                continue
            if old_color and obj.get("color") != old_color:
                continue
            if old_shape and obj.get("shape") != old_shape:
                continue
            try:
                coords, _ = self.get_robot_base_coordinates(obj)
            except Exception:
                continue
            dx = coords["x"] - old_pick_pose[0]
            dy = coords["y"] - old_pick_pose[1]
            dist = (dx * dx + dy * dy) ** 0.5
            if dist < best_dist:
                best = obj
                best_dist = dist
        return best

    def refresh_remaining_plan(self, plan, current_index, raw_text):
        """ORIGIN_POS 복귀 후 server에 fresh detection 요청 → 잔여 plan 좌표 갱신.

        current_index: 직전에 완료한 item의 1-based index. plan[current_index:]가
        아직 처리 안 한 잔여 — 이들의 pick_pose를 fresh frame 기준으로 update.

        DRY_RUN 또는 EXECUTE_SORT 꺼짐: 실제 모션 안 하므로 refresh 의미 없음, skip.
        """
        remaining = plan[current_index:]
        if not remaining:
            return
        if DRY_RUN or not EXECUTE_SORT:
            return

        # 1. 관측 자세로 복귀 (HOME — 카메라 시야 원복)
        self.move_linear(ORIGIN_POS)

        # 2. sort_observing 상태 발행 — UI에 재감지 시점 알림 (server YOLO는 pause-bypass라 별도 unpause 불필요)
        self.publish_status(
            state="sort_observing",
            current_target_id=None,
            message="잔여 객체 좌표 재감지 중",
            raw_text=raw_text,
            task_progress={"current": current_index, "total": len(plan)},
        )

        # 3. 직전 응답 timestamp 스냅샷 → 이후 들어오는 응답만 사용 (stale 캐시 무시)
        with self._refresh_lock:
            seen_before = self._latest_refresh_vision.get("timestamp") if self._latest_refresh_vision else None

        # 4. server에 단발 detection 요청
        req = String()
        req.data = json.dumps({"command_id": f"refresh_{int(time.time() * 1000)}"})
        self.refresh_request_pub.publish(req)

        # 5. fresh frame 도착 대기 (최대 1.5초)
        deadline = time.monotonic() + 1.5
        fresh = None
        while time.monotonic() < deadline:
            with self._refresh_lock:
                cur = self._latest_refresh_vision
            if cur and cur.get("timestamp") != seen_before:
                fresh = cur
                break
            time.sleep(0.05)

        if not fresh:
            self.get_logger().warn("Refresh: fresh vision 못 받음 — 기존 좌표 유지")
            return

        new_objects = fresh.get("objects") or []
        updated = 0
        for item in remaining:
            old_obj = item["object"]
            match = self._match_object(old_obj, item["pick_pose"], new_objects)
            if not match:
                continue
            try:
                new_coords, source = self.get_robot_base_coordinates(match)
            except Exception as exc:
                self.get_logger().warn(f"Refresh transform failed for {old_obj.get('id')}: {exc}")
                continue
            item["pick_pose"][0] = new_coords["x"]
            item["pick_pose"][1] = new_coords["y"]
            item["pick_pose"][2] = new_coords["z"] + PICK_Z_OFFSET_MM
            item["object"] = match
            item["coordinate_source"] = f"{source}+refresh"
            updated += 1
        self.get_logger().info(f"Refresh: {updated}/{len(remaining)} 좌표 갱신 (fresh objects={len(new_objects)})")

    def execute_plan_item(self, item, index, total, raw_text, plan):
        obj = item["object"]
        object_id = obj.get("id")
        item_label = item["item_label"]
        pick_pose = item["pick_pose"]
        drop_pose = item["drop_pose"]
        drop_high = drop_pose[:2] + [drop_pose[2] + DROP_APPROACH_MM] + drop_pose[3:]
        completed = index - 1
        category = obj.get("category")
        descend_mm = PICK_DESCEND_MM_BY_CATEGORY.get(category, PICK_DESCEND_MM)

        # remaining_summary: live remaining counts for the UI. While item N is
        # in-flight (ready/moving/picking/placing) we count it as still-pending;
        # after sort_item_done it drops out. Without this the UI relied on the
        # transient sort_item_done state which gets coalesced when the next
        # item's "moving" arrives immediately — counts never decrement.
        remaining_during = summarize_plan_items(plan[index - 1:])
        remaining_after = summarize_plan_items(plan[index:])

        preview = {
            "item_label": item_label,
            "coordinate_source": item.get("coordinate_source"),
            "pick_pose": pick_pose,
            "drop_pose": drop_pose,
            "drop_approach_pose": drop_high,
            "pick_descend_mm": descend_mm,
            "pick_lift_mm": PICK_LIFT_MM,
            "travel_vel": VELOCITY,
            "travel_acc": ACCEL,
            "pick_vel": PICK_VELOCITY,
            "pick_acc": PICK_ACCEL,
            "dry_run": DRY_RUN,
            "execute_sort": EXECUTE_SORT,
            "remaining_summary": remaining_during,
        }
        preview_done = {**preview, "remaining_summary": remaining_after}
        self.publish_status(
            state="sort_item_ready",
            current_target_id=object_id,
            message=f"{item_label} 정리 pose 준비 완료",
            raw_text=raw_text,
            target=obj,
            target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self.get_logger().info(f"Plan {index}/{total}: {object_id} {item_label} (category={category} descend={descend_mm}mm)")
        self.get_logger().info(f"Pick pose: {pick_pose}")
        self.get_logger().info(f"Drop pose: {drop_pose}")

        if DRY_RUN or not EXECUTE_SORT:
            self.get_logger().info("Sort dry-run: robot movement skipped.")
            return

        self.publish_status(state="moving", current_target_id=object_id, message=f"{item_label} 픽업 위치로 이동", raw_text=raw_text, target=obj, target_pose_preview=preview, task_progress={"current": completed, "total": total})
        self.move_linear(pick_pose)
        self.publish_status(state="picking", current_target_id=object_id, message=f"{item_label} 집는 중", raw_text=raw_text, target=obj, target_pose_preview=preview, task_progress={"current": completed, "total": total})
        self.move_linear([0, 0, descend_mm, 0, 0, 0], relative=True, vel=PICK_VELOCITY, acc=PICK_ACCEL)
        self.close_gripper()
        self.move_linear([0, 0, PICK_LIFT_MM, 0, 0, 0], relative=True, vel=PICK_VELOCITY, acc=PICK_ACCEL)
        self.publish_status(state="moving", current_target_id=object_id, message=f"{item_label} 드롭 위치로 이동", raw_text=raw_text, target=obj, target_pose_preview=preview, task_progress={"current": completed, "total": total})
        self.move_linear(drop_high)
        self.move_linear(drop_pose)
        self.publish_status(state="placing", current_target_id=object_id, message=f"{item_label} 슬롯에 놓는 중", raw_text=raw_text, target=obj, target_pose_preview=preview, task_progress={"current": completed, "total": total})
        self.open_gripper()
        self.publish_status(state="sort_item_done", current_target_id=object_id, message=f"{item_label} 정리 완료", raw_text=raw_text, target=obj, target_pose_preview=preview_done, task_progress={"current": index, "total": total})

    def process_next_task(self):
        if not self.pending_tasks:
            return
        task = self.pending_tasks.pop(0)
        if self._abort_requested:
            # Stale flag reset — STOP이 motion 도중이 아니라 idle 시점에 들어왔으면
            # sim_dsr_shim.cancel_motion()이 no-op이라 _abort_cleanup이 영영 호출 안 됨 →
            # 다음 사용자 명령이 abort_cleanup 경로로 잘못 들어가 무시되는 회귀.
            # 새 task가 도착했다는 건 사용자가 새 작업을 원한다는 뜻 — 이미 idle이므로
            # cleanup 불필요, flag만 reset하고 정상 처리.
            self.get_logger().info("Stale abort flag — resetting and processing new task")
            self._abort_requested = False
            if SIM_MODE:
                try:
                    import sim_dsr_shim
                    sim_dsr_shim.clear_cancel()
                except Exception:
                    pass
        command = task.get("command") or {}
        raw_text = command.get("raw_text", "")
        command_id = command.get("command_id")
        try:
            if command.get("action") == "stop":
                self.publish_status(state="idle", current_target_id=None, message="정지 명령을 받았습니다.", raw_text=raw_text, task_progress={"current": 0, "total": 0})
                return
            if self.bin_error:
                raise RuntimeError(f"bin positions unavailable: {self.bin_error}")

            plan, errors = self.resolve_plan(task)
            for obj, reason in errors:
                self.get_logger().warn(f"Skipping {obj.get('id')}: {reason}")
            total = len(plan)
            initial_summary = summarize_plan_items(plan)
            self.publish_status(
                state="sorting",
                current_target_id=None,
                message=f"정리 작업 시작: 대상 {total}개",
                raw_text=raw_text,
                target_pose_preview={"remaining_summary": initial_summary},
                task_progress={"current": 0, "total": total},
            )
            if not plan:
                self.publish_status(state="idle", current_target_id=None, message="정리할 대상이 없습니다.", raw_text=raw_text, task_progress={"current": 0, "total": 0})
                return

            if not DRY_RUN and EXECUTE_SORT:
                self.move_linear(ORIGIN_POS)
                self.open_gripper()

            for index, item in enumerate(plan, start=1):
                if self._abort_requested:
                    self._abort_cleanup(raw_text=raw_text)
                    return
                # Re-detect coords for remaining items before each non-first pick.
                # The first item uses the original frozen snapshot (sort kickoff).
                # For subsequent items: gripper may have bumped neighboring objects
                # during the previous pick, or ground contact shifted them. Refresh
                # ensures plan[index-1:] coordinates reflect the *current* scene.
                if index > 1:
                    self.refresh_remaining_plan(plan, index - 1, raw_text)
                    if self._abort_requested:
                        self._abort_cleanup(raw_text=raw_text)
                        return
                try:
                    self.execute_plan_item(item, index, total, raw_text, plan)
                except Exception as item_exc:
                    is_cancel = self._abort_requested
                    if SIM_MODE and not is_cancel:
                        try:
                            import sim_dsr_shim
                            if isinstance(item_exc, sim_dsr_shim.CancelledError):
                                is_cancel = True
                        except Exception:
                            pass
                    if is_cancel:
                        self._abort_cleanup(raw_text=raw_text)
                        return
                    raise

            zero_summary = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
            if not DRY_RUN and EXECUTE_SORT:
                self.publish_status(state="moving", current_target_id=None, message="원점으로 복귀", raw_text=raw_text, target_pose_preview={"remaining_summary": zero_summary}, task_progress={"current": total, "total": total})
                self.move_linear(ORIGIN_POS)
            self.publish_status(state="idle", current_target_id=None, message="정리 작업 완료", raw_text=raw_text, target_pose_preview={"remaining_summary": zero_summary}, task_progress={"current": total, "total": total})
            self.get_logger().info(f"Sort task complete: {command_id}")
        except Exception as exc:
            self.get_logger().error(f"Sort task failed: {exc}")
            self.publish_status(
                state="error",
                current_target_id=None,
                message=f"정리 작업 실패: {exc}",
                raw_text=raw_text,
                task_progress={"current": 0, "total": 0},
            )


def main(args=None):
    rclpy.init(args=args)
    node = RobotSortNode()
    # MultiThreadedExecutor + ReentrantCallbackGroup on /system/command lets the STOP
    # callback fire while a long blocking movel() / batch loop is in progress. Without
    # this, single-threaded spin would queue STOP until the entire batch finishes —
    # making mid-batch abort impossible. num_threads=2 is enough: motion thread plus
    # one for callback processing.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            time.sleep(0.05)
            node.process_next_task()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
