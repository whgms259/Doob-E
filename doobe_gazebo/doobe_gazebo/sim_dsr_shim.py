#!/usr/bin/env python3
# v1.6 | 2026.05.06 19:00 | cancel_motion / CancelledError 추가 — 외부 abort 신호로 movel 즉시 중단

"""Mock for DSR_ROBOT2 (movel, mwait, get_current_posx).

Drop-in replacement when ROBOT_SIM_MODE=gazebo (Phase 3 wiring).

API contract (matches real DSR_ROBOT2):
- get_current_posx() → ([x_mm, y_mm, z_mm, rx, ry, rz_deg], sol_idx)
                       where rx/ry/rz are ZYZ Euler degrees (intrinsic).
- movel(target, vel=, acc=, ref=) → blocking. target [x,y,z,rx,ry,rz].
                                     vel = TCP speed mm/s. ref ignored (DR_BASE).
- mwait() → no-op (movel is synchronous).

Internal:
- TIP_LINK = "link_6" (matches real robot's reported flange position)
- /gz/robot_description (transient_local) → urdf_parser_py → manual KDL chain build
- /gz/joint_states → background subscription, latest joint state cached
- IK: PyKDL.ChainIkSolverPos_LMA (current joints used as seed)
- Output: smooth linear joint interpolation on /gz/dsr_position_controller/commands
"""

import atexit
import math
import os
import threading
import time
from typing import Optional

import PyKDL
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from urdf_parser_py.urdf import URDF


ROBOT_DESCRIPTION_TOPIC = os.environ.get("SIM_DSR_ROBOT_DESC", "/gz/robot_description")
JOINT_STATES_TOPIC      = os.environ.get("SIM_DSR_JOINT_STATES", "/gz/joint_states")
CONTROLLER_TOPIC        = os.environ.get("SIM_DSR_CONTROLLER",   "/gz/dsr_position_controller/commands")
BASE_LINK               = os.environ.get("SIM_DSR_BASE_LINK", "world")
TIP_LINK                = os.environ.get("SIM_DSR_TIP_LINK",  "attach_link")
JOINT_NAMES             = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

# robot_sort_node 호환 — DR_common2.posx / DR_MV_MOD_REL 대체
DR_MV_MOD_REL = "rel"  # sentinel; sim_dsr_shim.movel이 이 값을 보면 상대 모션 처리


def posx(pose):
    """DR_common2.posx 대체 — sim에선 list 그대로 movel에 전달."""
    return list(pose)


# Abort/Cancel 메커니즘 — UI/외부에서 stop 버튼 눌러 진행 중인 movel 중단
_cancel_event = threading.Event()


class CancelledError(Exception):
    """movel이 cancel_motion()으로 중단됐을 때 raise."""
    pass


def cancel_motion():
    """진행 중인 movel을 즉시 중단하라는 신호. _send_smooth가 다음 step에서 감지해 raise."""
    _cancel_event.set()


def clear_cancel():
    """다음 정상 motion 시작 전 abort 플래그 해제. 호출자가 cleanup 후 호출."""
    _cancel_event.clear()


def is_cancel_requested():
    return _cancel_event.is_set()

INTERP_STEPS_PER_SEC = 30    # control rate of smooth interpolation (Hz)
MIN_DURATION_SEC     = 1.0   # floor on movel duration (avoid jerky tiny moves)
DEFAULT_VEL_MM_S     = 50.0  # if vel arg is 0 or missing
SETTLE_TOLERANCE_RAD = 0.0005 # ~0.03°/joint; ~1mm TCP error budget on M0609
SETTLE_TIMEOUT_SEC   = 3.0    # max wait for joints to converge to target


# ─── Module-level state ───────────────────────────────────────────────
_lock = threading.Lock()
_node:           Optional[Node] = None
_executor:       Optional[SingleThreadedExecutor] = None
_executor_thread: Optional[threading.Thread] = None
_chain:          Optional[PyKDL.Chain] = None
_fk_solver:      Optional[PyKDL.ChainFkSolverPos_recursive] = None
_ik_solver:      Optional[PyKDL.ChainIkSolverPos_LMA] = None
_pub = None
_current_joints: Optional[list] = None


# ─── URDF → KDL chain conversion ─────────────────────────────────────
def _urdf_origin_to_kdl(origin) -> PyKDL.Frame:
    """URDF <origin xyz rpy> → KDL Frame (parent → joint frame transform)."""
    if origin is None:
        return PyKDL.Frame()
    xyz = origin.xyz or [0.0, 0.0, 0.0]
    rpy = origin.rpy or [0.0, 0.0, 0.0]
    return PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))


def _urdf_joint_to_kdl(joint, parent_to_joint: PyKDL.Frame) -> PyKDL.Joint:
    """URDF joint → KDL Joint with origin/axis encoded in PARENT frame.

    For a revolute joint with URDF origin (R_origin, p_origin) and local axis a:
      - KDL Joint origin = p_origin (point through which axis passes)
      - KDL Joint axis   = R_origin · a (axis direction expressed in parent frame)
      - Segment frame_to_tip = full URDF origin (R_origin, p_origin)

    With this, segment.pose(q) = R_global(axis, q) · R_origin (rotation),
    p_origin (translation) — exactly matching URDF semantics
    child_in_parent = joint.origin · R_local_axis(q).
    """
    if joint.type == "fixed":
        return PyKDL.Joint(joint.name, PyKDL.Joint.Fixed)

    axis_local = joint.axis or [1.0, 0.0, 0.0]
    axis_in_parent = parent_to_joint.M * PyKDL.Vector(*axis_local)

    if joint.type in ("revolute", "continuous"):
        return PyKDL.Joint(
            joint.name,
            parent_to_joint.p,
            axis_in_parent,
            PyKDL.Joint.RotAxis,
        )
    if joint.type == "prismatic":
        return PyKDL.Joint(
            joint.name,
            parent_to_joint.p,
            axis_in_parent,
            PyKDL.Joint.TransAxis,
        )
    return PyKDL.Joint(joint.name, PyKDL.Joint.Fixed)


def _build_kdl_chain(urdf_str: str, base_link: str, tip_link: str) -> PyKDL.Chain:
    """Walk URDF chain from base_link → tip_link, build PyKDL.Chain manually.

    (Standalone replacement for kdl_parser_py.urdf.treeFromString since the
    Python package is not in the ROS2 Humble apt repository.)
    """
    robot = URDF.from_xml_string(urdf_str)
    chain_path = robot.get_chain(base_link, tip_link)
    # chain_path = [link, joint, link, joint, ..., link]
    if len(chain_path) < 3 or len(chain_path) % 2 != 1:
        raise RuntimeError(f"Unexpected chain path: {chain_path}")

    kdl_chain = PyKDL.Chain()
    for i in range(1, len(chain_path), 2):
        joint_name  = chain_path[i]
        child_name  = chain_path[i + 1]
        joint       = robot.joint_map[joint_name]
        parent_to_joint = _urdf_origin_to_kdl(joint.origin)
        kdl_joint = _urdf_joint_to_kdl(joint, parent_to_joint)
        kdl_chain.addSegment(PyKDL.Segment(child_name, kdl_joint, parent_to_joint))

    return kdl_chain


# ─── Rotation conversion (DSR ZYZ Euler ↔ KDL Rotation) ──────────────
def _zyz_deg_to_kdl_rotation(rx_deg: float, ry_deg: float, rz_deg: float) -> PyKDL.Rotation:
    return PyKDL.Rotation.EulerZYZ(
        math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg)
    )


def _kdl_rotation_to_zyz_deg(R: PyKDL.Rotation) -> tuple:
    a, b, c = R.GetEulerZYZ()
    return math.degrees(a), math.degrees(b), math.degrees(c)


# ─── ROS2 plumbing ────────────────────────────────────────────────────
def _on_joint_state(msg: JointState):
    global _current_joints
    name_to_pos = dict(zip(msg.name, msg.position))
    joints = [name_to_pos.get(n) for n in JOINT_NAMES]
    if any(j is None for j in joints):
        return
    with _lock:
        _current_joints = list(joints)


def _fetch_robot_description(timeout_sec: float = 10.0) -> str:
    """One-shot subscription to transient_local /robot_description."""
    qos = QoSProfile(
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )
    received = {"data": None}
    event = threading.Event()

    def cb(msg):
        received["data"] = msg.data
        event.set()

    sub = _node.create_subscription(String, ROBOT_DESCRIPTION_TOPIC, cb, qos)
    if not event.wait(timeout=timeout_sec):
        _node.destroy_subscription(sub)
        raise RuntimeError(f"Timeout waiting for {ROBOT_DESCRIPTION_TOPIC}")
    _node.destroy_subscription(sub)
    return received["data"]


def _wait_for_joint_state(timeout: float = 5.0) -> list:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        with _lock:
            if _current_joints is not None:
                return list(_current_joints)
        time.sleep(0.05)
    raise RuntimeError(f"Timeout waiting for {JOINT_STATES_TOPIC}")


def _send_smooth(target_joints: list, total_time: float):
    start = _wait_for_joint_state()
    steps = max(2, int(total_time * INTERP_STEPS_PER_SEC))
    step_sleep = total_time / steps
    for i in range(1, steps + 1):
        # 외부 abort 신호 감지 시 즉시 중단 (현재 위치에서 정지)
        if _cancel_event.is_set():
            if _node is not None:
                _node.get_logger().warn(
                    f"_send_smooth: cancelled at step {i}/{steps} (target unreached)"
                )
            raise CancelledError("motion cancelled mid-trajectory")
        t = i / steps
        interp = [s + (g - s) * t for s, g in zip(start, target_joints)]
        msg = Float64MultiArray()
        msg.data = [float(j) for j in interp]
        _pub.publish(msg)
        time.sleep(step_sleep)

    # Wait for the controller to actually reach the commanded position.
    # ForwardCommandController has tracking lag; without this wait, the next
    # get_current_posx() reads a still-moving joint state.
    deadline = time.monotonic() + SETTLE_TIMEOUT_SEC
    err = float("inf")
    while time.monotonic() < deadline:
        with _lock:
            cur = list(_current_joints) if _current_joints else None
        if cur is not None:
            err = max(abs(c - t) for c, t in zip(cur, target_joints))
            if err < SETTLE_TOLERANCE_RAD:
                # One more joint_state cycle to make sure subscriber has
                # the absolute latest position — eliminates last few mm of error
                time.sleep(0.05)
                return
        time.sleep(0.02)
    if _node is not None:
        _node.get_logger().warn(
            f"_send_smooth: did not converge within {SETTLE_TIMEOUT_SEC}s "
            f"(max joint err = {err:.4f} rad)"
        )


# ─── Lazy initialization ──────────────────────────────────────────────
def _init():
    global _node, _executor, _executor_thread
    global _chain, _fk_solver, _ik_solver, _pub

    with _lock:
        if _node is not None:
            return

        if not rclpy.ok():
            rclpy.init()

        _node = Node("sim_dsr_shim")
        _pub = _node.create_publisher(Float64MultiArray, CONTROLLER_TOPIC, 10)
        _node.create_subscription(JointState, JOINT_STATES_TOPIC, _on_joint_state, 10)

        _executor = SingleThreadedExecutor()
        _executor.add_node(_node)
        _executor_thread = threading.Thread(target=_executor.spin, daemon=True)
        _executor_thread.start()

    # Outside lock — these may take time / call back into rclpy
    urdf_str = _fetch_robot_description()
    chain = _build_kdl_chain(urdf_str, BASE_LINK, TIP_LINK)
    if chain.getNrOfJoints() != 6:
        raise RuntimeError(
            f"Expected 6-joint chain, got {chain.getNrOfJoints()} for "
            f"{BASE_LINK}→{TIP_LINK}"
        )

    with _lock:
        _chain     = chain
        _fk_solver = PyKDL.ChainFkSolverPos_recursive(_chain)
        _ik_solver = PyKDL.ChainIkSolverPos_LMA(_chain)

    _node.get_logger().info(
        f"sim_dsr_shim ready: chain {BASE_LINK}→{TIP_LINK}, "
        f"{chain.getNrOfJoints()} joints, "
        f"{chain.getNrOfSegments()} segments"
    )


# ─── Public API (mimics DSR_ROBOT2) ──────────────────────────────────
def get_current_posx():
    """FK current joint state → ZYZ Euler representation.

    Returns: ([x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg], sol_idx)
    sol_idx is always 0 in this mock.
    """
    _init()
    joints = _wait_for_joint_state()

    q = PyKDL.JntArray(6)
    for i, j in enumerate(joints):
        q[i] = j
    frame = PyKDL.Frame()
    _fk_solver.JntToCart(q, frame)

    x_mm = frame.p[0] * 1000.0
    y_mm = frame.p[1] * 1000.0
    z_mm = frame.p[2] * 1000.0
    rx, ry, rz = _kdl_rotation_to_zyz_deg(frame.M)
    return ([x_mm, y_mm, z_mm, rx, ry, rz], 0)


def movel(target, vel=DEFAULT_VEL_MM_S, acc=None, ref=None, mod=None, **_kwargs):
    """IK to target pose → smooth joint trajectory (blocking).

    target: [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg] (ZYZ intrinsic)
    vel   : TCP linear speed mm/s (used to estimate motion duration)
    acc   : ignored (smooth interpolation handles ramp)
    ref   : ignored (DR_BASE only supported)
    mod   : DR_MV_MOD_REL이면 target을 현재 pose 기준 상대 오프셋으로 처리
    """
    _init()
    if _cancel_event.is_set():
        # 직전 cancel이 cleanup으로 clear 안 됐을 수 있음 — 이번 movel은 raise로 거부
        raise CancelledError("movel rejected: cancel flag still set (caller must call clear_cancel())")
    if len(target) < 6:
        raise ValueError(f"movel target needs 6 values, got {len(target)}")

    x_mm, y_mm, z_mm, rx, ry, rz = (float(v) for v in target[:6])

    # 상대 모션 처리 — 현재 pose에 더한 절대 좌표 계산.
    # 회전은 SO(3)에서 행렬곱으로 합성 — ZYZ 각도 덧셈은 ry≈180° 짐벌락에서
    # FK readback이 α/γ를 다른 분할로 반환하면 같은 물리 자세인데 ZYZ 표현이
    # 점프해 후속 IK seed를 오염시킴. 행렬곱은 특이점 무관하게 정확.
    if mod == DR_MV_MOD_REL:
        current = _wait_for_joint_state()
        q = PyKDL.JntArray(6)
        for i, j in enumerate(current):
            q[i] = j
        cur_frame = PyKDL.Frame()
        _fk_solver.JntToCart(q, cur_frame)
        x_mm += cur_frame.p[0] * 1000.0
        y_mm += cur_frame.p[1] * 1000.0
        z_mm += cur_frame.p[2] * 1000.0
        target_R = cur_frame.M * _zyz_deg_to_kdl_rotation(rx, ry, rz)
        # 로그용 ZYZ readback (target_frame엔 target_R 그대로 사용)
        rx, ry, rz = _kdl_rotation_to_zyz_deg(target_R)
    else:
        target_R = _zyz_deg_to_kdl_rotation(rx, ry, rz)

    target_frame = PyKDL.Frame(
        target_R,
        PyKDL.Vector(x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0),
    )

    current = _wait_for_joint_state()
    q_init = PyKDL.JntArray(6)
    for i, j in enumerate(current):
        q_init[i] = j

    q_target = PyKDL.JntArray(6)
    rc = _ik_solver.CartToJnt(q_init, target_frame, q_target)
    if rc < 0:
        raise RuntimeError(
            f"IK failed (rc={rc}) for target=[{x_mm:.1f},{y_mm:.1f},{z_mm:.1f},"
            f"{rx:.1f},{ry:.1f},{rz:.1f}]"
        )

    target_joints = [q_target[i] for i in range(6)]

    # Duration estimate: TCP travel distance / vel
    fk_now = PyKDL.Frame()
    _fk_solver.JntToCart(q_init, fk_now)
    travel_mm = (target_frame.p - fk_now.p).Norm() * 1000.0
    v = float(vel) if vel and vel > 0 else DEFAULT_VEL_MM_S
    duration = max(MIN_DURATION_SEC, travel_mm / v)

    _node.get_logger().info(
        f"movel → ({x_mm:.1f},{y_mm:.1f},{z_mm:.1f}, "
        f"{rx:.1f},{ry:.1f},{rz:.1f})  travel={travel_mm:.1f}mm  "
        f"vel={v:.1f}mm/s  dur={duration:.2f}s"
    )

    _send_smooth(target_joints, duration)


def mwait(*_args, **_kwargs):
    """No-op: movel is synchronous in this shim."""
    pass


def _shutdown():
    """atexit cleanup — stop spin thread, destroy node, shut down rclpy.

    Without this, the daemon spin thread keeps trying to access rclpy after
    Python starts tearing down → "terminate called without an active exception"
    + core dump on exit.
    """
    global _executor, _executor_thread, _node
    try:
        if _executor is not None:
            _executor.shutdown()  # signals spin loop to exit
        if _executor_thread is not None:
            _executor_thread.join(timeout=1.0)
        if _node is not None:
            _node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass


atexit.register(_shutdown)


# ─── Convenience for direct script testing ──────────────────────────
def _selftest():
    """Manual smoke test: print current TCP, do a small movel."""
    _init()
    pos, _ = get_current_posx()
    print(f"current TCP: x={pos[0]:.1f} y={pos[1]:.1f} z={pos[2]:.1f}  "
          f"rx={pos[3]:.1f} ry={pos[4]:.1f} rz={pos[5]:.1f}")


if __name__ == "__main__":
    _selftest()
