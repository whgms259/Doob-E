"""RG2 그리퍼용 TCP / Tool 등록 + 활성화.

가상 모드 (emulator) 에서는 TCP/Tool 이 비어있어 movel 좌표가 flange (link_6)
기준이 됨 → 그리퍼가 바닥 밑으로 들어가는 현상 발생.
실재 로봇은 티치펜던트로 미리 등록돼 있어 정상 동작.
이 모듈은 process 스크립트 시작 시 호출돼 가상 모드도 동일한 TCP 를 갖도록 한다.

📌 값 수정 위치 — 실재 로봇 사양과 다르면 아래 RG2_* 상수만 고치면 됨.

   실재 로봇의 현재 등록값 확인:
       from DSR_ROBOT2 import get_tcp, get_tool
       print(get_tcp())   → ('이름', [x,y,z,a,b,c])
       print(get_tool())  → ('이름', weight, [cogx,cogy,cogz], [ix,iy,iz,ixy,ixz,iyz])
"""

# ─── OnRobot RG2 표준 사양 (datasheet 기반) ─────────────────────────────
RG2_TOOL_NAME = 'rg2_tool'
RG2_TCP_NAME  = 'rg2_tcp'

# 무게 (kg)
RG2_WEIGHT    = 0.78

# Center of Gravity — flange 기준 [x, y, z] (mm)
#   본체 + 모터 하우징 무게 중심. 약 z+68mm.
RG2_COG       = [0.0, 0.0, 68.0]

# 관성 모멘트 [Ixx, Iyy, Izz, Ixy, Ixz, Iyz] (kg·m²)
#   소형 그리퍼 → 작은 값. 정밀 제어 안 쓰면 0 도 무방.
RG2_INERTIA   = [0.0009, 0.0009, 0.0006, 0.0, 0.0, 0.0]

# TCP 위치 — flange 기준 [x, y, z, a, b, c] (mm, deg)
#   URDF 의 rg2_tcp 는 rg2_base_link 에서 z+216mm 에 정의돼 있고,
#   rg2_base_link 자체가 link_6 와 같은 위치이므로 flange→TCP = z+216mm.
RG2_TCP_POS   = [0.0, 0.0, 228.0, 0.0, 0.0, 0.0]


_setup_done = False   # 한 프로세스 내에서 중복 호출 방지
_movel_wrapped = False   # 가상 모드 movel monkey-patch 완료 여부


def _is_virtual_mode():
    """Firebase order_config/virtual_mode 조회 (실패 시 False)."""
    try:
        import firebase_admin as _fa
        from firebase_admin import credentials as _cr, db as _db
        if not _fa._apps:
            _JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config', 'serviceAccountKey.json')
            _URL  = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'
            _fa.initialize_app(_cr.Certificate(_JSON), {'databaseURL': _URL})
        return bool(_db.reference('order_config/virtual_mode').get())
    except Exception:
        return False


def install_virtual_movel_compensation(verbose=True):
    """가상 모드일 때 DSR_ROBOT2.movel 을 monkey-patch 해서
    target [x,y,z,a,b,c] (= TCP 좌표) → flange 좌표로 변환 후 호출.
    실재 모드는 no-op."""
    global _movel_wrapped
    if _movel_wrapped:
        return
    if not _is_virtual_mode():
        if verbose:
            print("ℹ️ 실재 모드 — movel 보정 스킵")
        _movel_wrapped = True
        return
    try:
        import DSR_ROBOT2
    except Exception as e:
        if verbose:
            print(f"⚠️ DSR_ROBOT2 임포트 실패 — movel 보정 스킵: {e}")
        return

    _orig_movel = DSR_ROBOT2.movel

    def _movel_with_tcp_compensation(pos, *args, **kwargs):
        """target 의 [x,y,z] 에 -RG2_TCP_POS[2] * flange_Z_in_world 를 더해
        emulator 가 flange 를 그 위치로 옮기면 그리퍼 끝이 원래 target 에 도달."""
        try:
            # pos 추출 — posx 객체 또는 list/tuple
            raw = None
            if hasattr(pos, '_data'):
                raw = list(pos._data)
            elif isinstance(pos, (list, tuple)):
                raw = list(pos)
            if raw is not None and len(raw) >= 6:
                comp = tcp_pose_to_flange_pose(raw)
                # posx 객체였으면 새 posx 로 만들어 보내고 아니면 list 그대로
                if hasattr(pos, '_data'):
                    try:
                        from DSR_ROBOT2 import posx
                        pos = posx(comp)
                    except Exception:
                        pos = comp
                else:
                    pos = comp
        except Exception as e:
            print(f"⚠️ movel 보정 실패 (원본 호출): {e}")
        return _orig_movel(pos, *args, **kwargs)

    DSR_ROBOT2.movel = _movel_with_tcp_compensation
    _movel_wrapped = True
    if verbose:
        print(f"✅ 가상 모드 movel 보정 활성화 (TCP_z={RG2_TCP_POS[2]}mm)")


# ─── 가상 모드 TCP 좌표 보정 헬퍼 ─────────────────────────────────────
# 가상 emulator 가 set_tcp 를 motion/표시 양쪽에서 무시하므로,
# get_current_posx() 가 flange (link_6) 위치를 반환함 → 그리퍼 끝 위치를
# 직접 계산해서 표시용으로 변환해야 함.
#
# Doosan posx 회전 표현은 ZYZ Euler (intrinsic, deg).
# flange Z 축 방향 (in world) = R * [0,0,1] = [cos(a)sin(b), sin(a)sin(b), cos(b)]
# TCP 위치 (in world) = flange 위치 + RG2_TCP_POS[2] * 위 벡터

def flange_pose_to_tcp_pose(pose):
    """[x,y,z,a,b,c] (flange 좌표, deg) → [x,y,z,a,b,c] (TCP 좌표, deg)
       회전은 그대로, 위치만 RG2 길이만큼 flange Z 방향으로 이동."""
    if not pose or len(pose) < 6:
        return pose
    import math
    try:
        x, y, z, a, b, c = [float(v) for v in pose[:6]]
        ar, br = math.radians(a), math.radians(b)
        sb, cb = math.sin(br), math.cos(br)
        ca, sa = math.cos(ar), math.sin(ar)
        L = float(RG2_TCP_POS[2])   # 228
        # flange Z 방향 (in world)
        ux, uy, uz = ca * sb, sa * sb, cb
        return [x + L*ux, y + L*uy, z + L*uz, a, b, c]
    except Exception:
        return pose


def tcp_pose_to_flange_pose(pose):
    """역변환 — movel target (TCP 기준) → emulator 에 보낼 flange target."""
    if not pose or len(pose) < 6:
        return pose
    import math
    try:
        x, y, z, a, b, c = [float(v) for v in pose[:6]]
        ar, br = math.radians(a), math.radians(b)
        sb, cb = math.sin(br), math.cos(br)
        ca, sa = math.cos(ar), math.sin(ar)
        L = float(RG2_TCP_POS[2])
        ux, uy, uz = ca * sb, sa * sb, cb
        return [x - L*ux, y - L*uy, z - L*uz, a, b, c]
    except Exception:
        return pose


def setup_rg2_tool_tcp(verbose=True):
    """RG2 tool/tcp 를 등록하고 활성화.
    ⚠ 중요: 실재 모드에선 set_tool/set_tcp 를 절대 호출하지 않는다.
       기존 좌표는 teach pendant 의 TCP 설정으로 티칭됐기 때문에,
       여기서 TCP 를 바꾸면 'flange 가 228mm 위로 올라가는' 부작용 발생.
    가상 모드에서도 set_tcp 활성화는 생략 (URDF + Manager_3dview 의 표시 보정으로
    충분). 등록만 해두고 motion 보정은 monkey-patch 로 처리.
    """
    global _setup_done
    if _setup_done:
        return True
    try:
        from DSR_ROBOT2 import (
            add_tcp, add_tool, get_tcp, get_tool,
        )
    except Exception as e:
        if verbose:
            print(f"⚠️ DSR_ROBOT2 임포트 실패 — TCP 설정 스킵: {e}")
        return False

    # 실재 모드면 어떤 TCP/Tool 호출도 안 함 (티치펜던트 설정 보존)
    if not _is_virtual_mode():
        if verbose:
            print("ℹ️ 실재 모드 — 기존 TCP/Tool 유지 (teach pendant 설정 사용)")
        _setup_done = True
        return True

    # 가상 모드 — 등록만 해 둠 (활성화는 안 함, 좌표 기준 변경 X)
    try:
        add_tool(RG2_TOOL_NAME, RG2_WEIGHT, RG2_COG, RG2_INERTIA)
    except Exception:
        pass
    try:
        add_tcp(RG2_TCP_NAME, RG2_TCP_POS)
    except Exception:
        pass

    _setup_done = True
    if verbose:
        print("✅ 가상 모드 — RG2 TCP/Tool 등록만 완료 (set_tcp 미활성, 좌표 기준 그대로)")

    # ※ install_virtual_movel_compensation() 도 호출하지 않음.
    #   기존 좌표가 flange-frame 이므로 보정도 불필요.
    return True
