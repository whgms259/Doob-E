"""ROS2 entry_point 래퍼 — runpy 로 각 스크립트의 __main__ 블록 실행.

원본 파일들은 `if __name__ == "__main__":` 블록만 있고 별도 main() 함수가 없으므로
runpy.run_path 로 그대로 실행한다. 이 방식의 이점:
  • 소스 파일을 전혀 수정하지 않음 (직접 실행 호환 유지)
  • sys.path 에 패키지 디렉토리 자동 추가 → \"from Manage_rename import ...\"
    같은 sibling import 도 그대로 동작

사용:
    ros2 run manage2 manage_view        ← Manage_view.py 실행
    ros2 run manage2 manage_save        ← Manage_save.py 실행
    ros2 run manage2 codi123            ← Manage2_codi123.py 실행
    ...
"""
import os
import runpy
import sys


def _run(script_name):
    pkg_dir = os.path.dirname(os.path.abspath(__file__))
    if pkg_dir not in sys.path:
        sys.path.insert(0, pkg_dir)
    script = os.path.join(pkg_dir, script_name)
    if not os.path.exists(script):
        raise FileNotFoundError(f"스크립트 없음: {script}")
    runpy.run_path(script, run_name='__main__')


# ─── 통합 UI ──────────────────────────────────────────────────────────────
def view():           _run('Manage_view.py')
def view2():          _run('Manage_view2.py')

# ─── 개별 탭/도구 ─────────────────────────────────────────────────────────
def controll():       _run('Manage_rename.py')   # 호환용 — Manage_controll → Manage_rename 으로 이름 변경됨
def rename():         _run('Manage_rename.py')
def renamed2():       _run('Manage_renamed2.py')
def jog():            _run('Manage_jog.py')
def jog_stt():        _run('Manage_jog_stt.py')
def jog_kivy():       _run('Manage_jog_KIVY.py')
def save():           _run('Manage_save.py')
def threed():         _run('Manage_3dview.py')
def order():          _run('Manage_order.py')

# ─── 좌표 뷰어 / 시퀀스 런처 ───────────────────────────────────────────────
def codi123():        _run('Manage2_codi123.py')
def codi_all():       _run('Manage_codi_all.py')
def codi_launcher():  _run('codi_code1.py')

# ─── 그리퍼 단독 도구 ─────────────────────────────────────────────────────
def gripper():        _run('gripper_open.py')
def gripper_test():   _run('modbus_griper_test.py')
