#!/usr/bin/env python3
import json
import os
import threading
import time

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


ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")
DRY_RUN = os.environ.get("ROBOT_ACTION_DRY_RUN", "1").lower() not in {"0", "false", "no", "off"}
ENABLE_PICK = os.environ.get("ROBOT_ENABLE_PICK", "0").lower() in {"1", "true", "yes", "on"}
APPROACH_OFFSET_MM = float(os.environ.get("ROBOT_APPROACH_OFFSET_MM", "100.0"))
APPROACH_VELOCITY = float(os.environ.get("ROBOT_APPROACH_VEL", "20.0"))
APPROACH_ACCEL = float(os.environ.get("ROBOT_APPROACH_ACC", "20.0"))
PICK_Z_OFFSET_MM = float(os.environ.get("ROBOT_PICK_Z_OFFSET_MM", "-30.0"))
PICK_VELOCITY = float(os.environ.get("ROBOT_PICK_VEL", "10.0"))
PICK_ACCEL = float(os.environ.get("ROBOT_PICK_ACC", "10.0"))
GRIPPER_ENABLED = os.environ.get("ROBOT_GRIPPER_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
GRIPPER_NAME = os.environ.get("ROBOT_GRIPPER_NAME", "rg2")
TOOLCHARGER_IP = os.environ.get("ROBOT_TOOLCHARGER_IP", "192.168.1.1")
TOOLCHARGER_PORT = os.environ.get("ROBOT_TOOLCHARGER_PORT", "502")
# Default: workspace-internal calibration (src/calibration/T_gripper2camera.npy).
# Override with ROBOT_GRIPPER_TO_CAMERA env when using a different calibration.
_DEFAULT_CALIB_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "calibration", "T_gripper2camera.npy")
)
GRIPPER_TO_CAMERA_PATH = os.environ.get("ROBOT_GRIPPER_TO_CAMERA", _DEFAULT_CALIB_PATH)
SIM_MODE = os.environ.get("ROBOT_SIM_MODE", "").lower() == "gazebo"
SIM_CAMERA_FRAME = os.environ.get("ROBOT_SIM_CAMERA_FRAME", "d435i_color_optical_frame")
SIM_GRIPPER_FRAME = os.environ.get("ROBOT_SIM_GRIPPER_FRAME", "attach_link")
ENABLE_PLACE = os.environ.get("ROBOT_ENABLE_PLACE", "0").lower() in {"1", "true", "yes", "on"}
PLACE_X_MM = float(os.environ.get("ROBOT_PLACE_X_MM", "300.0"))
PLACE_Y_MM = float(os.environ.get("ROBOT_PLACE_Y_MM", "-200.0"))
PLACE_Z_MM = float(os.environ.get("ROBOT_PLACE_Z_MM", "30.0"))
PLACE_APPROACH_OFFSET_MM = float(os.environ.get("ROBOT_PLACE_APPROACH_OFFSET_MM", "100.0"))
PLACE_VELOCITY = float(os.environ.get("ROBOT_PLACE_VEL", "20.0"))
PLACE_ACCEL = float(os.environ.get("ROBOT_PLACE_ACC", "20.0"))


def make_approach_pose(base_coords, robot_pose):
    return [
        float(base_coords["x"]),
        float(base_coords["y"]),
        float(base_coords["z"]) + APPROACH_OFFSET_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def make_pick_pose(base_coords, robot_pose):
    return [
        float(base_coords["x"]),
        float(base_coords["y"]),
        float(base_coords["z"]) + PICK_Z_OFFSET_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def make_place_pose(robot_pose):
    """Place position where the gripper releases the object — fixed drop zone from env."""
    return [
        PLACE_X_MM,
        PLACE_Y_MM,
        PLACE_Z_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def make_place_approach_pose(robot_pose):
    """Safe pose above place_pose — vertical descent start point."""
    return [
        PLACE_X_MM,
        PLACE_Y_MM,
        PLACE_Z_MM + PLACE_APPROACH_OFFSET_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def load_dsr_api(node):
    try:
        if SIM_MODE:
            import sim_dsr_shim as api
            return {
                "get_current_posx": api.get_current_posx,
                "movel": api.movel,
                "mwait": api.mwait,
            }, None
        import DR_init
        DR_init.__dsr__id = ROBOT_ID
        DR_init.__dsr__model = ROBOT_MODEL
        DR_init.__dsr__node = node
        from DSR_ROBOT2 import get_current_posx, movel, mwait
        return {
            "get_current_posx": get_current_posx,
            "movel": movel,
            "mwait": mwait,
        }, None
    except Exception as exc:
        return None, str(exc)


class RobotActionNode(DoobENode):
    def __init__(self):
        # SIM_MODE: namespace 안에서도 글로벌 /tf, /tf_static을 listen하도록 remap.
        # 그래야 get_gripper_to_camera()의 TF lookup이 Gazebo가 발행하는
        # 전역 토픽과 매칭됨. cli_args=None이면 기존 동작 그대로.
        sim_cli_args = (
            ["--ros-args", "-r", "tf:=/tf", "-r", "tf_static:=/tf_static"]
            if SIM_MODE else None
        )
        super().__init__("robot_action_node", namespace=ROBOT_ID, cli_args=sim_cli_args)
        if SIM_MODE:
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self.status_pub = self.create_publisher(String, "/robot/status", 10)
        self.create_subscription(String, "/robot/target_candidate", self.on_target_candidate, 10)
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
        self.gripper, self.gripper_error = self.load_gripper()
        self.pending_candidates = []
        sim_info = (
            f" SIM_MODE=gazebo frames={SIM_GRIPPER_FRAME}→{SIM_CAMERA_FRAME}"
            if SIM_MODE else ""
        )
        self.get_logger().info(
            f"Listening on /robot/target_candidate. DRY_RUN={DRY_RUN} ENABLE_PICK={ENABLE_PICK}"
            f" ENABLE_PLACE={ENABLE_PLACE}{sim_info}"
        )
        self.get_logger().info(f"Calibration: {GRIPPER_TO_CAMERA_PATH}")
        self.get_logger().info(
            f"Approach: offset={APPROACH_OFFSET_MM:.1f}mm vel={APPROACH_VELOCITY:.1f} acc={APPROACH_ACCEL:.1f} | "
            f"Pick: z_offset={PICK_Z_OFFSET_MM:.1f}mm vel={PICK_VELOCITY:.1f} acc={PICK_ACCEL:.1f}"
        )
        if self.dsr_error:
            self.get_logger().warn(f"DSR API unavailable: {self.dsr_error}")
        if self.gripper_error:
            self.get_logger().warn(f"Gripper unavailable: {self.gripper_error}")
        # Warm the gripper→camera cache once at startup to avoid blocking spin.
        if SIM_MODE:
            try:
                self.get_gripper_to_camera()
            except Exception as exc:
                self.get_logger().error(
                    f"SIM_MODE TF warmup failed (will retry on first candidate): {exc}"
                )
        # HOME pose snapshot — captured from first candidate's robot_pose, used by
        # _abort_cleanup HOME return and post-place HOME return.
        self._home_pose = None
        env_home = os.environ.get("ROBOT_HOME_POSE", "").strip()
        if env_home:
            try:
                self._home_pose = [float(v) for v in env_home.split(",")]
                self.get_logger().info(f"HOME pose from env: {self._home_pose}")
            except Exception as exc:
                self.get_logger().warn(f"ROBOT_HOME_POSE 파싱 실패, 첫 호출 시점 자동 캡처: {exc}")

    def load_gripper(self):
        if not GRIPPER_ENABLED:
            return None, "gripper disabled by ROBOT_GRIPPER_ENABLED"
        try:
            if SIM_MODE:
                from sim_gripper import RG
            else:
                from robot_control.onrobot import RG
            return RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT), None
        except Exception as exc:
            return None, str(exc)

    def get_gripper_to_camera(self):
        """Return 4×4 gripper→camera transform (translation in mm). Cached.

        SIM_MODE: TF lookup SIM_GRIPPER_FRAME → SIM_CAMERA_FRAME (URDF static).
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
                    M[:3, 3] = [t.x * 1000, t.y * 1000, t.z * 1000]  # m → mm
                    self._gripper_to_camera_cache = M
                    self.get_logger().info(
                        f"sim gripper→camera (TF {SIM_GRIPPER_FRAME}→{SIM_CAMERA_FRAME}):\n"
                        f"  translation_mm = ({M[0,3]:7.1f}, {M[1,3]:7.1f}, {M[2,3]:7.1f})\n"
                        f"  quaternion(xyzw) = ({r.x:.4f}, {r.y:.4f}, {r.z:.4f}, {r.w:.4f})\n"
                        f"  rotation =\n"
                        f"    [{R_mat[0,0]:6.3f} {R_mat[0,1]:6.3f} {R_mat[0,2]:6.3f}]\n"
                        f"    [{R_mat[1,0]:6.3f} {R_mat[1,1]:6.3f} {R_mat[1,2]:6.3f}]\n"
                        f"    [{R_mat[2,0]:6.3f} {R_mat[2,1]:6.3f} {R_mat[2,2]:6.3f}]"
                    )
                    return M
                except Exception as exc:
                    last_exc = exc
                    # spin_once instead of time.sleep so that TF subscription callbacks
                    # actually fire while we wait — critical when this is called from
                    # __init__ warmup (before main()'s spin loop has started). Falls
                    # back gracefully when called mid-loop too (re-entrant spin_once
                    # only drains the queue, no harm).
                    rclpy.spin_once(self, timeout_sec=0.3)
            raise RuntimeError(
                f"TF lookup {SIM_GRIPPER_FRAME}→{SIM_CAMERA_FRAME} timeout: {last_exc}"
            )

        if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
            raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
        self._gripper_to_camera_cache = np.load(GRIPPER_TO_CAMERA_PATH)
        return self._gripper_to_camera_cache

    def publish_status(self, **payload):
        message = {
            "topic": "/robot/status",
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            **payload,
        }
        msg = String()
        msg.data = json.dumps(message, ensure_ascii=False)
        self.status_pub.publish(msg)

    def get_current_pose(self):
        if not self.dsr_api:
            raise RuntimeError(self.dsr_error or "DSR API unavailable")
        return list(self.dsr_api["get_current_posx"]()[0])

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

    def on_target_candidate(self, msg):
        try:
            candidate = json.loads(msg.data)
            object_id = candidate.get("object_id")
            self.get_logger().info(f"Received target candidate: {object_id}")
            self.pending_candidates.append(candidate)
        except Exception as exc:
            self.get_logger().error(f"Invalid target candidate: {exc}")

    def on_system_command(self, payload: dict):
        """/system/command JSON already decoded by create_json_subscription.

        action=='stop': set abort flag and (SIM_MODE) call cancel_motion().
        Other actions are handled by target_selector — ignored here.
        """
        if payload.get("action") == "stop":
            self.get_logger().info("STOP 명령 수신 — 진행 중인 동작 중단 요청")
            self._abort_requested = True
            if SIM_MODE:
                try:
                    import sim_dsr_shim
                    sim_dsr_shim.cancel_motion()
                    self.get_logger().info("sim_dsr_shim.cancel_motion() called")
                except Exception as exc:
                    self.get_logger().warn(f"sim cancel 호출 실패: {exc}")

    def _abort_cleanup(self, raw_text: str = ""):
        """Post-abort: open gripper + return to HOME + publish idle status, reset flag.

        Calls sim_dsr_shim.clear_cancel() so next pick is not blocked.
        """
        self.get_logger().info("Abort cleanup: open gripper + return to HOME")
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
        # HOME return (only if _home_pose captured AND dsr_api available)
        if self._home_pose is not None and self.dsr_api:
            try:
                self.dsr_api["movel"](self._home_pose, vel=APPROACH_VELOCITY, acc=APPROACH_ACCEL)
                self.dsr_api["mwait"]()
            except Exception as exc:
                self.get_logger().error(f"abort HOME 복귀 실패: {exc}")
        self._abort_requested = False
        self.publish_status(
            state="idle",
            current_target_id=None,
            message="STOP — 동작 중단, HOME 복귀 완료." if self._home_pose else "STOP 명령 수신 — 현재 동작을 중단합니다",
            raw_text=raw_text,
            task_progress={"current": 0, "total": 1},
        )

    def process_next_candidate(self):
        if not self.pending_candidates:
            return

        candidate = self.pending_candidates.pop(0)
        # Stale flag reset — STOP이 motion 도중이 아니라 idle 시점에 들어왔으면
        # sim_dsr_shim.cancel_motion()이 no-op이라 _abort_cleanup이 영영 호출 안 됨 →
        # 다음 사용자 명령이 abort_cleanup 경로로 잘못 들어가 무시되는 회귀.
        # 새 candidate가 도착했다는 건 사용자가 새 작업을 원한다는 뜻 — 이미 idle이므로
        # cleanup 불필요, flag만 reset하고 정상 처리.
        if self._abort_requested:
            self.get_logger().info("Stale abort flag — resetting and processing new candidate")
            self._abort_requested = False
            if SIM_MODE:
                try:
                    import sim_dsr_shim
                    sim_dsr_shim.clear_cancel()
                except Exception:
                    pass
        try:
            object_id = candidate.get("object_id")
            camera_coords = candidate.get("camera_coordinates")
            camera_unit = candidate.get("camera_unit") or candidate.get("coordinate_unit") or "mm"
            robot_base_coords = candidate.get("robot_base_coordinates")
            robot_base_unit = candidate.get("robot_base_unit") or candidate.get("coordinate_unit") or "mm"
            robot_pose = self.get_current_pose()
            # HOME pose auto-capture — snapshot from first candidate's pose.
            # Used for post-place HOME return and _abort_cleanup HOME return.
            if self._home_pose is None:
                self._home_pose = list(robot_pose)
                self.get_logger().info(f"HOME pose snapshot (first candidate): {self._home_pose}")
            if robot_base_coords:
                base_coords = coordinates_to_mm(robot_base_coords, robot_base_unit)
                source = "robot_base_coordinates"
            else:
                if not camera_coords:
                    raise ValueError("target candidate has no camera_coordinates or robot_base_coordinates")
                if SIM_MODE:
                    gripper_to_camera = self.get_gripper_to_camera()
                else:
                    if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
                        raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
                    gripper_to_camera = GRIPPER_TO_CAMERA_PATH
                base_coords = transform_camera_to_base(camera_coords, robot_pose, gripper_to_camera, camera_unit)
                source = "camera_coordinates"
            approach_pose = make_approach_pose(base_coords, robot_pose)
            pick_pose = make_pick_pose(base_coords, robot_pose)
            self.get_logger().info(f"Target: {object_id}")
            self.get_logger().info(f"Coordinate source: {source}")
            if camera_coords:
                self.get_logger().info(f"Camera XYZ({camera_unit}): {camera_coords}")
            self.get_logger().info(f"Robot pose(mm): {robot_pose}")
            self.get_logger().info(f"Robot Base XYZ(mm): {base_coords}")
            self.get_logger().info(f"Approach pose(mm,deg): {approach_pose}")
            self.get_logger().info(f"Pick pose(mm,deg): {pick_pose}")

            self.publish_status(
                state="approach_pose_ready",
                current_target_id=object_id,
                message=f"{object_id} approach pose 준비 완료. DRY_RUN={DRY_RUN}",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview={
                    **candidate,
                    "robot_pose": robot_pose,
                    "robot_base_coordinates": base_coords,
                    "robot_base_unit": "mm",
                    "approach_pose": approach_pose,
                    "approach_offset_mm": APPROACH_OFFSET_MM,
                    "pick_pose": pick_pose,
                    "pick_z_offset_mm": PICK_Z_OFFSET_MM,
                    "enable_pick": ENABLE_PICK,
                    "dry_run": DRY_RUN,
                },
                task_progress={"current": 0, "total": 1},
            )

            if DRY_RUN:
                self.get_logger().info("DRY_RUN enabled: robot movement skipped.")
                return

            self.publish_status(
                state="moving_approach",
                current_target_id=object_id,
                message=f"{object_id} approach pose로 저속 이동 중입니다.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview={
                    **candidate,
                    "robot_pose": robot_pose,
                    "robot_base_coordinates": base_coords,
                    "robot_base_unit": "mm",
                    "approach_pose": approach_pose,
                    "approach_offset_mm": APPROACH_OFFSET_MM,
                    "pick_pose": pick_pose,
                    "pick_z_offset_mm": PICK_Z_OFFSET_MM,
                    "enable_pick": ENABLE_PICK,
                    "dry_run": DRY_RUN,
                },
                task_progress={"current": 0, "total": 1},
            )
            self.dsr_api["movel"](approach_pose, vel=APPROACH_VELOCITY, acc=APPROACH_ACCEL)
            self.dsr_api["mwait"]()
            self.publish_status(
                state="approach_reached",
                current_target_id=object_id,
                message=f"{object_id} approach pose 도착. Pick 동작은 아직 비활성화 상태입니다.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview={
                    **candidate,
                    "robot_pose": robot_pose,
                    "robot_base_coordinates": base_coords,
                    "robot_base_unit": "mm",
                    "approach_pose": approach_pose,
                    "approach_offset_mm": APPROACH_OFFSET_MM,
                    "pick_pose": pick_pose,
                    "pick_z_offset_mm": PICK_Z_OFFSET_MM,
                    "enable_pick": ENABLE_PICK,
                    "dry_run": DRY_RUN,
                },
                task_progress={"current": 1, "total": 1},
            )

            if not ENABLE_PICK:
                self.get_logger().info("ROBOT_ENABLE_PICK is off: stopping at approach pose.")
                return

            self.publish_status(
                state="picking",
                current_target_id=object_id,
                message=f"{object_id} pick pose로 내려가 그리퍼를 닫습니다.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview={
                    **candidate,
                    "robot_pose": robot_pose,
                    "robot_base_coordinates": base_coords,
                    "robot_base_unit": "mm",
                    "approach_pose": approach_pose,
                    "approach_offset_mm": APPROACH_OFFSET_MM,
                    "pick_pose": pick_pose,
                    "pick_z_offset_mm": PICK_Z_OFFSET_MM,
                    "enable_pick": ENABLE_PICK,
                    "dry_run": DRY_RUN,
                },
                task_progress={"current": 1, "total": 3},
            )
            self.dsr_api["movel"](pick_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL)
            self.dsr_api["mwait"]()
            self.close_gripper()
            self.dsr_api["movel"](approach_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL)
            self.dsr_api["mwait"]()

            total_steps = 6 if ENABLE_PLACE else 3
            self.publish_status(
                state="picked",
                current_target_id=object_id,
                message=f"{object_id} 집기 완료, place 단계로 진행합니다." if ENABLE_PLACE
                        else f"{object_id} 집기 동작 완료. 현재 approach pose에서 대기 중입니다.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview={
                    **candidate,
                    "robot_pose": robot_pose,
                    "robot_base_coordinates": base_coords,
                    "robot_base_unit": "mm",
                    "approach_pose": approach_pose,
                    "approach_offset_mm": APPROACH_OFFSET_MM,
                    "pick_pose": pick_pose,
                    "pick_z_offset_mm": PICK_Z_OFFSET_MM,
                    "enable_pick": ENABLE_PICK,
                    "enable_place": ENABLE_PLACE,
                    "dry_run": DRY_RUN,
                },
                task_progress={"current": 3, "total": total_steps},
            )

            if not ENABLE_PLACE:
                self.get_logger().info("ROBOT_ENABLE_PLACE is off: stopping at approach pose with object held.")
                return

            # ── Place sequence ────────────────────────────────────────────
            place_approach = make_place_approach_pose(robot_pose)
            place_pose = make_place_pose(robot_pose)
            self.get_logger().info(f"Place approach pose(mm,deg): {place_approach}")
            self.get_logger().info(f"Place pose(mm,deg): {place_pose}")

            place_preview = {
                **candidate,
                "robot_pose": robot_pose,
                "robot_base_coordinates": base_coords,
                "robot_base_unit": "mm",
                "approach_pose": approach_pose,
                "pick_pose": pick_pose,
                "place_approach_pose": place_approach,
                "place_pose": place_pose,
                "place_approach_offset_mm": PLACE_APPROACH_OFFSET_MM,
                "enable_pick": ENABLE_PICK,
                "enable_place": ENABLE_PLACE,
                "dry_run": DRY_RUN,
            }

            self.publish_status(
                state="moving_place",
                current_target_id=object_id,
                message=f"{object_id} place 위치로 이동 중입니다.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview=place_preview,
                task_progress={"current": 4, "total": total_steps},
            )
            self.dsr_api["movel"](place_approach, vel=PLACE_VELOCITY, acc=PLACE_ACCEL)
            self.dsr_api["mwait"]()

            self.publish_status(
                state="placing",
                current_target_id=object_id,
                message=f"{object_id} place pose로 강하 후 그리퍼를 엽니다.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview=place_preview,
                task_progress={"current": 5, "total": total_steps},
            )
            self.dsr_api["movel"](place_pose, vel=PLACE_VELOCITY, acc=PLACE_ACCEL)
            self.dsr_api["mwait"]()
            self.open_gripper()
            self.dsr_api["movel"](place_approach, vel=PLACE_VELOCITY, acc=PLACE_ACCEL)
            self.dsr_api["mwait"]()

            self.publish_status(
                state="placed",
                current_target_id=object_id,
                message=f"{object_id} place 완료.",
                raw_text=candidate.get("raw_text", ""),
                target=candidate,
                target_pose_preview=place_preview,
                task_progress={"current": total_steps, "total": total_steps},
            )

            # HOME return — so camera can see messy_place again for next cycle.
            if self._home_pose is not None:
                self.get_logger().info(f"Returning to HOME: {self._home_pose}")
                self.dsr_api["movel"](self._home_pose, vel=APPROACH_VELOCITY, acc=APPROACH_ACCEL)
                self.dsr_api["mwait"]()

            self.publish_status(
                state="idle",
                current_target_id=None,
                message="HOME 복귀 완료, 다음 명령 대기.",
                raw_text=candidate.get("raw_text", ""),
                task_progress={"current": 0, "total": 0},
            )
        except Exception as exc:
            _is_cancel = self._abort_requested
            if SIM_MODE and not _is_cancel:
                try:
                    import sim_dsr_shim
                    if isinstance(exc, sim_dsr_shim.CancelledError):
                        _is_cancel = True
                except Exception:
                    pass
            if _is_cancel:
                self._abort_cleanup(candidate.get("raw_text", ""))
                return
            self.get_logger().error(f"Target candidate handling failed: {exc}")
            self.publish_status(
                state="target_pose_error",
                current_target_id=None,
                message=f"target pose 변환 실패: {exc}",
                task_progress={"current": 0, "total": 1},
            )


def main(args=None):
    rclpy.init(args=args)
    node = RobotActionNode()
    # MultiThreadedExecutor + ReentrantCallbackGroup on /system/command lets the STOP
    # callback fire while a long blocking movel() is in progress. Without this, single-
    # threaded spin would queue STOP until the entire candidate sequence finishes —
    # making mid-motion abort impossible. num_threads=2 is enough: motion thread plus
    # one for callback processing.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            time.sleep(0.05)
            node.process_next_candidate()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
