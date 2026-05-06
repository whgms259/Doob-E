"""
manage_view.py — ManagerUi.py 와 동일한 QTabWidget 방식

실행 시 기본으로 '🎛 공정 이름 수정' (Manage_rename) 가 표시되고,
상단 탭 버튼을 클릭하면 해당 UI 로 창 내용이 전환됨.
"""

import sys
import os
import threading

import rclpy
import DR_init
import firebase_admin
from firebase_admin import credentials, db
from rclpy.executors import MultiThreadedExecutor

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QTabWidget, QLabel,
)
from PySide6.QtCore import Qt
from PySide6.QtGui import QFont

# ── 경로 자동 설정 ─────────────────────────────────────────────────────────────
# 현재 파일(Manage_view.py)이 위치한 디렉토리를 기준으로 설정
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

# ── 모듈 Import ────────────────────────────────────────────────────────────────
from Manage_rename    import DessertRobotUI
# Manage_renamed2 제거됨 — 백업/복원 기능을 Manage_rename 으로 통합
from Manage_jog       import RobotJoystickMonitorUI, RobotLiveSubscriber
from Manage_jog_stt   import JogSTTUI
from Manage_jog_KIVY  import MobileJogBridgeUI
# Manage_act 제거됨 — '공정 실행 엔진' 탭은 비활성화
from Manage_save      import RobotTeachingUI
from Manage_codi_all  import CodiAllUI
from Manage_codi_exe  import CodiCodeLauncher

# ── 공통 상수 ─────────────────────────────────────────────────────────────────
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"

# [수정] JSON 키 경로를 상대 경로로 자동 계산 (config 폴더 안의 파일)
JSON_KEY    = os.path.join(_THIS_DIR, 'config', 'serviceAccountKey.json')

DB_URL      = ('https://bingsu-robot-8ee64-default-rtdb'
               '.asia-southeast1.firebasedatabase.app')


# ══════════════════════════════════════════════════════════════════════════════
# Main 창 — ManagerUi.py 와 동일한 QTabWidget 구조
# ══════════════════════════════════════════════════════════════════════════════
class ManageViewWindow(QMainWindow):
    def __init__(self, dsr_node):
        super().__init__()
        self.setWindowTitle("🤖 Rokey 관리 - 두산로봇 제어 시스템")
        self.resize(1280, 1060)
        
        # 한글 깨짐 방지를 위한 기본 폰트 설정 (나눔고딕)
        self.setFont(QFont("NanumGothic", 10))

        tabs = QTabWidget()
        tabs.setTabPosition(QTabWidget.North)
        tabs.setStyleSheet(
            "QTabBar::tab {"
            "  height: 42px; min-width: 200px;"
            "  font-size: 14px; font-weight: bold;"
            "  padding: 6px 14px; }"
            " QTabBar::tab:selected {"
            "  background: #2874A6; color: white; }"
        )
        self.setCentralWidget(tabs)

        # 탭 생성 — 실패 시 에러 라벨로 대체해 전체가 멈추지 않게 함
        # Manage_act (공정 실행 엔진) 탭은 제외됨
        # Manage_renamed2 (step 일괄 입력) 탭 제거 — 백업/복원은 Manage_rename 에 통합
        specs = [
            ("🎛  공정 이름 수정",   lambda: DessertRobotUI()),
            ("🕹  조이스틱 컨트롤",   lambda: RobotJoystickMonitorUI(dsr_node)),
            ("🎤  STT 조그",          lambda: JogSTTUI()),
            ("💾  티칭 / 저장",       lambda: RobotTeachingUI()),
            ("📐  좌표 뷰어 (전체 1~40)", lambda: CodiAllUI()),
            ("▶  코디 실행 (codi_code 런처)", lambda: CodiCodeLauncher()),
            ("📱  모바일 조그 모니터 (Kivy)", lambda: MobileJogBridgeUI()),
        ]
        
        for label, factory in specs:
            try:
                w = factory()
                tabs.addTab(w, label)
                print(f"✅ 탭 로드 성공: {label}")
            except Exception as e:
                print(f"❌ 탭 로드 실패 [{label}]: {e}")
                err = QLabel(f"⚠️ {label} 로드 실패:\n\n{e}")
                err.setAlignment(Qt.AlignCenter)
                err.setStyleSheet("color: #C0392B; font-size: 13px; padding: 20px;")
                err.setWordWrap(True)
                tabs.addTab(err, label)

        # 기본으로 '자동 공정 제어' (첫 번째 탭) 표시
        tabs.setCurrentIndex(0)


# ── 진입점 ────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    # 1. 파일 존재 여부 최종 확인
    if not os.path.exists(JSON_KEY):
        print(f"\nCritical Error: Firebase key file not found at:\n{JSON_KEY}\n")
        sys.exit(1)

    # 2. ROS2 초기화 + INFO 로그 차단 (DSR2 의 'Service is not available...' 등)
    # rclpy.init() 전에 환경변수 설정해야 적용됨.
    os.environ.setdefault('RCUTILS_LOGGING_USE_STDOUT', '1')
    os.environ.setdefault('RCUTILS_CONSOLE_OUTPUT_FORMAT',
                          '[{severity}] {name}: {message}')
    rclpy.init()
    # rclpy / 모든 자식 logger 의 default 레벨을 WARN 으로 — INFO 이하 차단
    try:
        from rclpy.logging import LoggingSeverity, set_logger_level
        # 'rcl' 은 rclpy 내부 로깅의 root 이름
        for name in ('rcl', 'rclpy', 'rclcpp'):
            try: set_logger_level(name, LoggingSeverity.WARN)
            except Exception: pass
    except Exception:
        pass

    # 3. Firebase 초기화
    if not firebase_admin._apps:
        try:
            firebase_admin.initialize_app(
                credentials.Certificate(JSON_KEY),
                {'databaseURL': DB_URL})
            print("🔥 Firebase 연결 성공")
        except Exception as e:
            print(f"🔥 Firebase 초기화 실패: {e}")

    # 4. ROS2 노드 설정
    robot_live_ref = db.reference('robot_live_data')
    ros_node       = RobotLiveSubscriber(robot_live_ref)

    dsr_node = rclpy.create_node("manage_view_dsr_node", namespace=ROBOT_ID)

    # 노드 logger 레벨 WARN 으로 — DSR2 service client 의 'Service is not
    # available, waiting...' INFO 로그 차단 (스팸 방지)
    try:
        from rclpy.logging import LoggingSeverity
        dsr_node.get_logger().set_level(LoggingSeverity.WARN)
    except Exception:
        pass

    # DR_init 글로벌 설정
    DR_init.__dsr__id    = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    DR_init.__dsr__node  = dsr_node

    # 5. 멀티스레드 Executor 실행 (GUI와 ROS 통신 병행)
    executor = MultiThreadedExecutor()
    executor.add_node(ros_node)
    threading.Thread(target=executor.spin, daemon=True).start()

    # 6. GUI 실행
    app    = QApplication(sys.argv)
    window = ManageViewWindow(dsr_node)
    window.show()

    try:
        sys.exit(app.exec())
    except KeyboardInterrupt:
        print("\n프로그램 종료 중...")
    finally:
        rclpy.shutdown()