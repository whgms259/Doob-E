import numpy as np

# 캘리브레이션 결과로 채울 것
# camera_link 기준 → robot base 기준 변환 (4x4 homogeneous matrix)
T_CAM_TO_BASE: np.ndarray = np.eye(4)  # TODO: 실제 캘리브레이션 행렬로 교체


def cam_to_base_mm(pos_m: dict) -> tuple[float, float, float]:
    """
    camera_link 기준 좌표 (meter) → robot base 기준 좌표 (mm)

    Args:
        pos_m: {"x": float, "y": float, "z": float}  # camera frame, meter 단위

    Returns:
        (x_mm, y_mm, z_mm) in robot base frame
    """
    p = np.array([pos_m["x"], pos_m["y"], pos_m["z"], 1.0])
    result = T_CAM_TO_BASE @ p
    return float(result[0] * 1000), float(result[1] * 1000), float(result[2] * 1000)
