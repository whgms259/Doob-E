#!/usr/bin/env python3
# v1.5 | 2026.05.06 17:07 | place 시퀀스 추가 — pick 후 목적지로 이동해 그리퍼 open
import json
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import String


SIM_MODE = os.environ.get("ROBOT_SIM_MODE", "").lower() == "gazebo"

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
ENABLE_PLACE = os.environ.get("ROBOT_ENABLE_PLACE", "1").lower() in {"1", "true", "yes", "on"}
PLACE_X_MM = float(os.environ.get("ROBOT_PLACE_X_MM", "300.0"))
PLACE_Y_MM = float(os.environ.get("ROBOT_PLACE_Y_MM", "-200.0"))
PLACE_Z_MM = float(os.environ.get("ROBOT_PLACE_Z_MM", "30.0"))
PLACE_APPROACH_OFFSET_MM = float(os.environ.get("ROBOT_PLACE_APPROACH_OFFSET_MM", "100.0"))
PLACE_VELOCITY = float(os.environ.get("ROBOT_PLACE_VEL", "20.0"))
PLACE_ACCEL = float(os.environ.get("ROBOT_PLACE_ACC", "20.0"))
GRIPPER_ENABLED = os.environ.get("ROBOT_GRIPPER_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
GRIPPER_NAME = os.environ.get("ROBOT_GRIPPER_NAME", "rg2")
TOOLCHARGER_IP = os.environ.get("ROBOT_TOOLCHARGER_IP", "192.168.1.1")
TOOLCHARGER_PORT = os.environ.get("ROBOT_TOOLCHARGER_PORT", "502")
GRIPPER_TO_CAMERA_PATH = os.environ.get(
    "ROBOT_GRIPPER_TO_CAMERA",
    "/home/rokey/corecode/Calibration_Tutorial/T_gripper2camera.npy",
)


def get_robot_pose_matrix(x, y, z, rx, ry, rz):
    rotation = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = [x, y, z]
    return transform


def transform_camera_to_base(camera_coords, robot_pose, gripper_to_camera, coordinate_unit="mm"):
    """gripper_to_camera: 4x4 numpy matrix (translation in mm)."""
    if isinstance(gripper_to_camera, str):
        # Backward compat: caller passed a .npy path
        gripper_to_camera = np.load(gripper_to_camera)
    camera_coords = coordinates_to_mm(camera_coords, coordinate_unit)
    camera_coord_mm = np.array([
        float(camera_coords["x"]),
        float(camera_coords["y"]),
        float(camera_coords["z"]),
        1.0,
    ])
    base_to_gripper = get_robot_pose_matrix(*robot_pose)
    base_to_camera = base_to_gripper @ gripper_to_camera
    base_coord_mm = base_to_camera @ camera_coord_mm

    # 디버그 — 변환 단계별 매트릭스 (transform 정합성 검증용)
    print(f"[transform_camera_to_base] input camera_coord(mm) = "
          f"({camera_coord_mm[0]:7.1f}, {camera_coord_mm[1]:7.1f}, {camera_coord_mm[2]:7.1f})")
    print(f"[transform_camera_to_base] base_to_gripper translation = "
          f"({base_to_gripper[0,3]:7.1f}, {base_to_gripper[1,3]:7.1f}, {base_to_gripper[2,3]:7.1f})")
    print(f"[transform_camera_to_base] base_to_gripper R =\n"
          f"  [{base_to_gripper[0,0]:6.3f} {base_to_gripper[0,1]:6.3f} {base_to_gripper[0,2]:6.3f}]\n"
          f"  [{base_to_gripper[1,0]:6.3f} {base_to_gripper[1,1]:6.3f} {base_to_gripper[1,2]:6.3f}]\n"
          f"  [{base_to_gripper[2,0]:6.3f} {base_to_gripper[2,1]:6.3f} {base_to_gripper[2,2]:6.3f}]")
    print(f"[transform_camera_to_base] base_to_camera translation = "
          f"({base_to_camera[0,3]:7.1f}, {base_to_camera[1,3]:7.1f}, {base_to_camera[2,3]:7.1f})")
    print(f"[transform_camera_to_base] result base_coord(mm) = "
          f"({base_coord_mm[0]:7.1f}, {base_coord_mm[1]:7.1f}, {base_coord_mm[2]:7.1f})")

    return {
        "x": round(float(base_coord_mm[0]), 3),
        "y": round(float(base_coord_mm[1]), 3),
        "z": round(float(base_coord_mm[2]), 3),
    }


def coordinate_unit_scale(unit):
    normalized = str(unit or "mm").lower()
    if normalized in {"m", "meter", "meters"}:
        return 1000.0
    if normalized in {"cm", "centimeter", "centimeters"}:
        return 10.0
    return 1.0


def coordinates_to_mm(coords, unit="mm"):
    scale = coordinate_unit_scale(unit)
    return {
        "x": float(coords["x"]) * scale,
        "y": float(coords["y"]) * scale,
        "z": float(coords["z"]) * scale,
    }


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
    """그리퍼가 너트를 release할 위치 — 환경변수로 정의되는 고정 drop zone."""
    return [
        PLACE_X_MM,
        PLACE_Y_MM,
        PLACE_Z_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def make_place_approach_pose(robot_pose):
    """place_pose 위쪽 안전 자세 — 수직 강하 시작점."""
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


class RobotActionNode(Node):
    def __init__(self):
        # Namespace를 쓰면 TransformListener가 /<ns>/tf로 구독하는데
        # robot_state_publisher는 글로벌 /tf로 publish하므로 둘이 안 만남.
        # tf, tf_static을 절대 경로로 remap해 글로벌 토픽을 듣도록.
        super().__init__(
            "robot_action_node",
            namespace=ROBOT_ID,
            cli_args=["--ros-args", "-r", "tf:=/tf", "-r", "tf_static:=/tf_static"],
        )
        # TF buffer/listener를 __init__에서 미리 생성 — 노드가 spin할 때마다
        # 백그라운드로 TF 메시지가 누적되어 lookup 시점엔 이미 데이터 보유.
        # (process_next_candidate 내에서 만들면 lookup 폴링이 spin을 막아 영영 못 받음)
        if SIM_MODE:
            import tf2_ros
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self.status_pub = self.create_publisher(String, "/robot/status", 10)
        self.create_subscription(String, "/robot/target_candidate", self.on_target_candidate, 10)
        self.dsr_api, self.dsr_error = load_dsr_api(self)
        self.gripper, self.gripper_error = self.load_gripper()
        self.pending_candidates = []
        self.get_logger().info(f"Listening on /robot/target_candidate. DRY_RUN={DRY_RUN} ENABLE_PICK={ENABLE_PICK}")
        self.get_logger().info(f"Calibration: {GRIPPER_TO_CAMERA_PATH}")
        self.get_logger().info(
            f"Approach: offset={APPROACH_OFFSET_MM:.1f}mm vel={APPROACH_VELOCITY:.1f} acc={APPROACH_ACCEL:.1f} | "
            f"Pick: z_offset={PICK_Z_OFFSET_MM:.1f}mm vel={PICK_VELOCITY:.1f} acc={PICK_ACCEL:.1f}"
        )
        if self.dsr_error:
            self.get_logger().warn(f"DSR API unavailable: {self.dsr_error}")
        if self.gripper_error:
            self.get_logger().warn(f"Gripper unavailable: {self.gripper_error}")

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
        """Return 4x4 gripper→camera transform (translation in mm). Cached.

        SIM_MODE: TF lookup link_6 → d435i_color_optical_frame (URDF static).
        Else: load .npy from GRIPPER_TO_CAMERA_PATH (real-robot hand-eye calibration).
        """
        if hasattr(self, "_gripper_to_camera_cache"):
            return self._gripper_to_camera_cache

        if SIM_MODE:
            target_frame = os.environ.get("ROBOT_SIM_CAMERA_FRAME", "d435i_color_optical_frame")
            # gripper frame = TCP convention (matches sim_dsr_shim TIP_LINK=attach_link)
            source_frame = os.environ.get("ROBOT_SIM_GRIPPER_FRAME", "attach_link")
            deadline = time.monotonic() + 10.0
            last_exc = None
            while time.monotonic() < deadline:
                try:
                    tf = self._tf_buffer.lookup_transform(
                        source_frame, target_frame, rclpy.time.Time(),
                        timeout=rclpy.duration.Duration(seconds=0.5),
                    )
                    t = tf.transform.translation
                    r = tf.transform.rotation
                    M = np.eye(4)
                    R_mat = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
                    M[:3, :3] = R_mat
                    M[:3, 3] = [t.x * 1000, t.y * 1000, t.z * 1000]  # m → mm
                    self._gripper_to_camera_cache = M
                    self.get_logger().info(
                        f"sim gripper→camera (TF {source_frame}→{target_frame}):\n"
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
                    time.sleep(0.3)
            raise RuntimeError(
                f"TF lookup {source_frame}→{target_frame} timeout: {last_exc}"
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

    def process_next_candidate(self):
        if not self.pending_candidates:
            return

        candidate = self.pending_candidates.pop(0)
        try:
            object_id = candidate.get("object_id")
            camera_coords = candidate.get("camera_coordinates")
            camera_unit = candidate.get("camera_unit") or candidate.get("coordinate_unit") or "mm"
            robot_base_coords = candidate.get("robot_base_coordinates")
            robot_base_unit = candidate.get("robot_base_unit") or candidate.get("coordinate_unit") or "mm"
            robot_pose = self.get_current_pose()
            if robot_base_coords:
                base_coords = coordinates_to_mm(robot_base_coords, robot_base_unit)
                source = "robot_base_coordinates"
            else:
                if not camera_coords:
                    raise ValueError("target candidate has no camera_coordinates or robot_base_coordinates")
                gripper_to_camera = self.get_gripper_to_camera()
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

            # ── Place 시퀀스 ─────────────────────────────────────────────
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
        except Exception as exc:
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
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.process_next_candidate()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
