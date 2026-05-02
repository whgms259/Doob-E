from DSR_ROBOT2 import *  # noqa: F401, F403  — Doosan DRL SDK
from gripper import gripper_close, gripper_open

# 미리 티칭된 박스 목적지 (robot base 기준, mm / deg)
# posx(x, y, z, rx, ry, rz)
DESTINATIONS: dict[str, object] = {
    "box_A":        posx(300,  200, 50, 0, 180, 0),
    "box_B":        posx(300,    0, 50, 0, 180, 0),
    "box_C":        posx(300, -200, 50, 0, 180, 0),
    "box_D":        posx(400,  200, 50, 0, 180, 0),
    "toolbox_main": posx(400, -200, 50, 0, 180, 0),
}

APPROACH_OFFSET_MM = 60   # 목표 지점 위 접근 높이
VEL_FAST  = 50
VEL_SLOW  = 20
ACC_FAST  = 50
ACC_SLOW  = 20


def pick(x_mm: float, y_mm: float, z_mm: float,
         rx: float = 0, ry: float = 180, rz: float = 0) -> None:
    """지정 좌표에서 물체 집기."""
    approach = posx(x_mm, y_mm, z_mm + APPROACH_OFFSET_MM, rx, ry, rz)
    target   = posx(x_mm, y_mm, z_mm, rx, ry, rz)

    movel(approach, vel=VEL_FAST, acc=ACC_FAST)
    movel(target,   vel=VEL_SLOW, acc=ACC_SLOW)
    gripper_close()
    wait(0.5)
    movel(approach, vel=VEL_FAST, acc=ACC_FAST)


def place(destination_key: str) -> None:
    """미리 티칭된 목적지에 물체 내려놓기."""
    dest = DESTINATIONS.get(destination_key)
    if dest is None:
        raise ValueError(f"Unknown destination: {destination_key}")

    x, y, z, rx, ry, rz = dest[0], dest[1], dest[2], dest[3], dest[4], dest[5]
    approach = posx(x, y, z + APPROACH_OFFSET_MM, rx, ry, rz)
    target   = posx(x, y, z, rx, ry, rz)

    movel(approach, vel=VEL_FAST, acc=ACC_FAST)
    movel(target,   vel=VEL_SLOW, acc=ACC_SLOW)
    gripper_open()
    wait(0.5)
    movel(approach, vel=VEL_FAST, acc=ACC_FAST)


def go_home() -> None:
    """홈 포지션으로 복귀."""
    movej([0, 0, 90, 0, 90, 0], vel=30, acc=30)
