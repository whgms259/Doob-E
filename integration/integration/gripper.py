"""
OnRobot RG2 그리퍼 Modbus TCP 제어 모듈

레지스터 주소는 OnRobot RG2 User Manual 기준:
  https://onrobot.com/sites/default/files/documents/Datasheet_RG2_v1.0.pdf
  Holding registers (FC03/FC06 사용)
"""

from pymodbus.client import ModbusTcpClient

# TODO: Compute Box 실제 IP로 교체
GRIPPER_IP   = "192.168.1.1"
GRIPPER_PORT = 502
SLAVE_ID     = 65   # OnRobot RG2 기본 slave ID

# Holding register 주소 (OnRobot RG2)
REG_CTRL     = 0x0000  # 제어: 0x0001=grip, 0x0000=idle/stop
REG_FORCE    = 0x0001  # 목표 힘 (단위: 1/10 N, 최대 400 = 40N)
REG_WIDTH    = 0x0002  # 목표 너비 (단위: 1/10 mm, 최대 1100 = 110mm)

# Input register 주소 (읽기 전용)
IREG_STATUS  = 0x0000  # bit0: grip_detected, bit3: busy

FORCE_DEFAULT_01N = 150   # 15N
WIDTH_OPEN_01MM   = 1100  # 110mm (완전 열림)
WIDTH_CLOSED_01MM = 0     # 완전 닫힘


def _write(client: ModbusTcpClient, register: int, value: int) -> None:
    client.write_register(register, value, slave=SLAVE_ID)


def gripper_open() -> None:
    with ModbusTcpClient(GRIPPER_IP, port=GRIPPER_PORT) as client:
        _write(client, REG_FORCE, FORCE_DEFAULT_01N)
        _write(client, REG_WIDTH, WIDTH_OPEN_01MM)
        _write(client, REG_CTRL,  0x0001)


def gripper_close(force_01n: int = FORCE_DEFAULT_01N) -> None:
    with ModbusTcpClient(GRIPPER_IP, port=GRIPPER_PORT) as client:
        _write(client, REG_FORCE, force_01n)
        _write(client, REG_WIDTH, WIDTH_CLOSED_01MM)
        _write(client, REG_CTRL,  0x0001)


def gripper_status() -> dict:
    """grip_detected, busy 상태 반환."""
    with ModbusTcpClient(GRIPPER_IP, port=GRIPPER_PORT) as client:
        result = client.read_input_registers(IREG_STATUS, count=1, slave=SLAVE_ID)
    status = result.registers[0]
    return {
        "grip_detected": bool(status & 0x0001),
        "busy":          bool(status & 0x0008),
    }
