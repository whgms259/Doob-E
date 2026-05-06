"""KIVY1 main.py — Doosan M0609 로봇 모바일 조그 앱

폰 → Firebase REST API (PUT /mobile_jog/command) → PC bridge → 로봇 movel/jog
폰 ← Firebase REST API (GET /robot_live_data) ← PC (DSR2 → robot_live_data 발행)

Firebase 서비스 계정 키는 폰에 두지 않음 (보안). REST API + 공개 DB rules 사용.

화면:
  • 조그   : TCP/관절 6축 + 그리퍼 + 정지 + 속도
  • 프리셋 : 공정 1~40 선택 → 스텝 버튼 (이동 / 저장 토글)
  • 터치판 : 좌상/우하 좌표 + Z 설정 → 사각형 터치 드래그로 movel
"""
import json
import os
import sys
import threading
import time
import traceback

# requests 가 있으면 사용 (Android SSL 안정적), 없으면 urllib 으로 fallback
try:
    import requests
    _HTTP = 'requests'
except ImportError:
    import urllib.request
    _HTTP = 'urllib'

# certifi CA 번들이 있으면 SSL 인증에 사용 (Android 권장)
try:
    import certifi
    _CA_BUNDLE = certifi.where()
except ImportError:
    _CA_BUNDLE = None

# 모든 import / Kivy 로드 자체가 실패할 수 있음 → 최상위 try
try:
    from kivy.app import App
    from kivy.clock import Clock
    from kivy.uix.boxlayout import BoxLayout
    from kivy.uix.button import Button
    from kivy.uix.gridlayout import GridLayout
    from kivy.uix.label import Label
    from kivy.uix.slider import Slider
    from kivy.uix.spinner import Spinner
    from kivy.uix.screenmanager import ScreenManager, Screen
    from kivy.uix.scrollview import ScrollView
    from kivy.uix.textinput import TextInput
    from kivy.uix.widget import Widget
    from kivy.graphics import Color, Rectangle, Line, Ellipse
    from kivy.logger import Logger
    from kivy.core.text import LabelBase
    Logger.info(f"M0609Jog: HTTP backend = {_HTTP}, CA bundle = {_CA_BUNDLE}")
except Exception as _e:
    sys.stderr.write(f"FATAL: kivy import 실패: {_e!r}\n")
    sys.stderr.write(traceback.format_exc())
    raise

# ─── 한글 폰트 등록 (NanumGothic.ttf 가 같은 폴더에 있어야 함) ──────────────
def _register_korean_font():
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, 'NanumGothic.ttf'),
        os.path.join(here, 'NanumBarunGothic.ttf'),
        '/system/fonts/NotoSansKR-Regular.ttf',
        '/system/fonts/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/nanum/NanumGothic.ttf',
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                LabelBase.register(name='Korean', fn_regular=path)
                LabelBase.register(name='Roboto', fn_regular=path)
                Logger.info(f"M0609Jog: 한글 폰트 등록됨 → {path}")
                return path
            except Exception as e:
                Logger.warning(f"M0609Jog: 폰트 등록 실패 ({path}): {e}")
    Logger.warning("M0609Jog: 한글 폰트 못 찾음 — 한글 깨질 수 있음")
    return None

_register_korean_font()

# ─── 설정 ────────────────────────────────────────────────────────────────────
DB_URL = "https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app"
CMD_PATH  = "/mobile_jog/command"
STAT_PATH = "/mobile_jog/status"
LIVE_PATH = "/robot_live_data"
FAC_PATH  = "/factory_operations"   # prosessN/{idx} 트리

KOR_FONT = 'Korean'

# 공정별 기본 스텝 수 (Firebase 조회 실패 시 fallback)
DEFAULT_MAX_STEPS = {1: 38}   # 1공정 = 38, 그 외는 query 결과 사용

# 터치판 드래그 throttle (ms) — 너무 자주 보내면 Firebase 부하 + 로봇 큐 폭주
TOUCHPAD_SEND_MS = 250

# ─── Firebase REST 헬퍼 ─────────────────────────────────────────────────────
def fb_put(path, data, timeout=5.0):
    url = f"{DB_URL}{path}.json"
    if _HTTP == 'requests':
        kwargs = {'timeout': timeout, 'json': data}
        if _CA_BUNDLE:
            kwargs['verify'] = _CA_BUNDLE
        r = requests.put(url, **kwargs)
        r.raise_for_status()
        return r.content
    else:
        body = json.dumps(data).encode("utf-8")
        req = urllib.request.Request(
            url, data=body, method="PUT",
            headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.read()


def fb_get(path, timeout=5.0):
    url = f"{DB_URL}{path}.json"
    if _HTTP == 'requests':
        kwargs = {'timeout': timeout}
        if _CA_BUNDLE:
            kwargs['verify'] = _CA_BUNDLE
        r = requests.get(url, **kwargs)
        r.raise_for_status()
        return r.json()
    else:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            text = resp.read().decode("utf-8")
            return json.loads(text)


# ═════════════════════════════════════════════════════════════════════════════
# 공통: 명령 송신 (모든 Screen 에서 사용)
# ═════════════════════════════════════════════════════════════════════════════
def send_async(cmd, status_text, on_status):
    """Firebase 에 cmd PUT (백그라운드 thread). on_status(text, color) 콜백."""
    ts_str = time.strftime("%H:%M:%S")
    Clock.schedule_once(
        lambda dt: on_status(
            f"📤 [{ts_str}] 송신 중: {status_text}", (1, 0.95, 0.6, 1)), 0)

    def _run():
        try:
            fb_put(CMD_PATH, cmd)
            Clock.schedule_once(
                lambda dt: on_status(
                    f"✅ [{ts_str}] Firebase 전송: {status_text}",
                    (0.7, 1, 0.7, 1)), 0)
        except Exception as e:
            Clock.schedule_once(
                lambda dt: on_status(
                    f"❌ [{ts_str}] 송신 실패: {e}",
                    (1, 0.6, 0.6, 1)), 0)
    threading.Thread(target=_run, daemon=True).start()


# ═════════════════════════════════════════════════════════════════════════════
# 네비게이션 바 — 모든 화면 상단에 추가
# ═════════════════════════════════════════════════════════════════════════════
def _make_nav_bar(sm, current):
    """current = 'jog' | 'preset' | 'touch'"""
    bar = BoxLayout(orientation='horizontal', size_hint_y=None,
                    height='44dp', spacing=4)
    for key, label in (('jog', '🕹  조그'),
                       ('preset', '📋  프리셋'),
                       ('touch', '🟦  터치판')):
        btn = Button(text=label, font_name=KOR_FONT, font_size='14sp',
                     bold=(key == current),
                     background_color=(0.3, 0.6, 0.85, 1) if key == current
                                      else (0.5, 0.5, 0.55, 1))
        btn.bind(on_press=lambda b, k=key: setattr(sm, 'current', k))
        bar.add_widget(btn)
    return bar


# ═════════════════════════════════════════════════════════════════════════════
# Screen 1: 조그
# ═════════════════════════════════════════════════════════════════════════════
class JogScreen(Screen):
    def __init__(self, sm, **kw):
        super().__init__(name='jog', **kw)
        self.sm = sm
        root = BoxLayout(orientation='vertical', padding=8, spacing=6)

        root.add_widget(_make_nav_bar(sm, 'jog'))

        self.lbl_live = Label(
            text="🔌 Firebase 연결 중...",
            size_hint_y=0.20,
            halign="left", valign="top",
            font_name=KOR_FONT, font_size="13sp",
            color=(0.85, 0.95, 1.0, 1))
        self.lbl_live.bind(size=self.lbl_live.setter("text_size"))
        root.add_widget(self.lbl_live)

        self.lbl_cmd_status = Label(
            text="대기 중 — 버튼을 눌러 명령 전송",
            size_hint_y=0.07,
            halign="center", valign="middle",
            font_name=KOR_FONT, font_size="13sp",
            color=(1, 1, 0.7, 1))
        self.lbl_cmd_status.bind(size=self.lbl_cmd_status.setter("text_size"))
        root.add_widget(self.lbl_cmd_status)

        # 속도
        speed_row = BoxLayout(orientation="horizontal", size_hint_y=0.07, spacing=4)
        speed_row.add_widget(Label(text="속도", size_hint_x=0.15,
                                    font_name=KOR_FONT, font_size="12sp"))
        self.speed_slider = Slider(min=5, max=100, value=20, step=5)
        self.speed_slider.bind(value=self._on_speed_changed)
        speed_row.add_widget(self.speed_slider)
        self.lbl_speed = Label(text="20", size_hint_x=0.15,
                                font_name=KOR_FONT, font_size="14sp")
        speed_row.add_widget(self.lbl_speed)
        root.add_widget(speed_row)

        # TCP
        root.add_widget(Label(text="TCP 조그 (X/Y/Z/A/B/C)",
                               size_hint_y=0.04,
                               font_name=KOR_FONT, font_size="12sp"))
        tcp_grid = GridLayout(cols=6, rows=2, size_hint_y=0.18, spacing=4)
        for sign, label_pre in ((-1, "−"), (1, "+")):
            for axis in ("X", "Y", "Z", "A", "B", "C"):
                btn = Button(text=f"{label_pre}{axis}",
                             font_name=KOR_FONT, font_size="14sp",
                             background_color=(0.6, 0.7, 0.9, 1) if sign > 0
                                              else (0.9, 0.6, 0.6, 1))
                btn.bind(on_press=lambda b, a=axis, s=sign:
                         self._send_jog("tcp", a, s))
                tcp_grid.add_widget(btn)
        root.add_widget(tcp_grid)

        # 관절
        root.add_widget(Label(text="관절 조그 (J1~J6)",
                               size_hint_y=0.04,
                               font_name=KOR_FONT, font_size="12sp"))
        joint_grid = GridLayout(cols=6, rows=2, size_hint_y=0.18, spacing=4)
        for sign, label_pre in ((-1, "−"), (1, "+")):
            for j in ("J1", "J2", "J3", "J4", "J5", "J6"):
                btn = Button(text=f"{label_pre}{j}",
                             font_name=KOR_FONT, font_size="14sp",
                             background_color=(0.6, 0.9, 0.7, 1) if sign > 0
                                              else (0.95, 0.75, 0.55, 1))
                btn.bind(on_press=lambda b, ax=j, s=sign:
                         self._send_jog("joint", ax, s))
                joint_grid.add_widget(btn)
        root.add_widget(joint_grid)

        # 그리퍼 + 정지
        ctrl_row = BoxLayout(orientation="horizontal", size_hint_y=0.10, spacing=4)
        btn_open = Button(text="OPEN", font_name=KOR_FONT, font_size="16sp",
                          background_color=(0.3, 0.8, 0.3, 1))
        btn_open.bind(on_press=lambda b: self._send_gripper("open"))
        btn_close = Button(text="CLOSE", font_name=KOR_FONT, font_size="16sp",
                           background_color=(0.95, 0.55, 0.2, 1))
        btn_close.bind(on_press=lambda b: self._send_gripper("close"))
        btn_stop = Button(text="STOP", font_name=KOR_FONT, font_size="16sp",
                          background_color=(0.85, 0.15, 0.15, 1), bold=True)
        btn_stop.bind(on_press=lambda b: self._send_stop())
        ctrl_row.add_widget(btn_open)
        ctrl_row.add_widget(btn_close)
        ctrl_row.add_widget(btn_stop)
        root.add_widget(ctrl_row)

        self.add_widget(root)

        # 폴링
        Clock.schedule_interval(self._poll_live, 1.0)
        Clock.schedule_interval(self._poll_status, 1.0)

    def _on_speed_changed(self, instance, value):
        self.lbl_speed.text = f"{int(value)}"

    def _set_status(self, text, color):
        self.lbl_cmd_status.text = text
        self.lbl_cmd_status.color = color

    def _send_jog(self, kind, axis, direction):
        cmd = {"ts": time.time(), "action": "jog",
               "kind": kind, "axis": axis, "direction": direction,
               "velocity": float(self.speed_slider.value)}
        send_async(cmd, f"jog {kind}/{axis} dir={direction}", self._set_status)

    def _send_gripper(self, gripper_action):
        cmd = {"ts": time.time(), "action": "gripper",
               "gripper_action": gripper_action}
        send_async(cmd, f"gripper {gripper_action}", self._set_status)

    def _send_stop(self):
        cmd = {"ts": time.time(), "action": "stop"}
        send_async(cmd, "STOP", self._set_status)

    def _poll_live(self, dt):
        def _run():
            try:
                data = fb_get(LIVE_PATH)
                if isinstance(data, dict):
                    txt = (
                        f"📍 라이브 로봇 좌표\n"
                        f"  X={data.get('x','-')}  Y={data.get('y','-')}  Z={data.get('z','-')}\n"
                        f"  A={data.get('a','-')}  B={data.get('b','-')}  C={data.get('c','-')}\n"
                        f"  J1={data.get('j1','-')}  J2={data.get('j2','-')}  J3={data.get('j3','-')}\n"
                        f"  J4={data.get('j4','-')}  J5={data.get('j5','-')}  J6={data.get('j6','-')}")
                    Clock.schedule_once(lambda dt: setattr(self.lbl_live, 'text', txt), 0)
                else:
                    Clock.schedule_once(lambda dt: setattr(
                        self.lbl_live, 'text',
                        "📍 라이브 데이터 없음 — PC manage_jog 실행 필요"), 0)
            except Exception as e:
                Clock.schedule_once(lambda dt: setattr(
                    self.lbl_live, 'text', f"⚠ 라이브 폴 실패: {e}"), 0)
        threading.Thread(target=_run, daemon=True).start()

    def _poll_status(self, dt):
        def _run():
            try:
                stat = fb_get(STAT_PATH)
                if isinstance(stat, dict):
                    res = stat.get('result', '')
                    msg = stat.get('msg', '')
                    s_ts = stat.get('ts', 0)
                    if not s_ts:
                        return
                    if time.time() - s_ts < 5.0:
                        ts_str = time.strftime("%H:%M:%S", time.localtime(s_ts))
                        if res == 'ok':
                            text = f"✅ [{ts_str}] PC 처리: {msg}"
                            color = (0.7, 1, 0.7, 1)
                        else:
                            text = f"❌ [{ts_str}] PC 오류: {msg}"
                            color = (1, 0.6, 0.6, 1)
                        Clock.schedule_once(
                            lambda dt: self._set_status(text, color), 0)
            except Exception:
                pass
        threading.Thread(target=_run, daemon=True).start()


# ═════════════════════════════════════════════════════════════════════════════
# Screen 2: 프리셋 — 공정 선택 + 스텝별 이동/저장
# ═════════════════════════════════════════════════════════════════════════════
class PresetScreen(Screen):
    def __init__(self, sm, **kw):
        super().__init__(name='preset', **kw)
        self.sm = sm
        self.proc_n = 1
        self.mode = 'move'   # 'move' or 'save'
        self.max_step = DEFAULT_MAX_STEPS.get(1, 1)

        root = BoxLayout(orientation='vertical', padding=8, spacing=6)
        root.add_widget(_make_nav_bar(sm, 'preset'))

        # 상단 컨트롤 행
        ctrl = BoxLayout(orientation='horizontal', size_hint_y=None,
                         height='48dp', spacing=6)

        ctrl.add_widget(Label(text="공정", size_hint_x=0.12,
                              font_name=KOR_FONT, font_size='14sp'))
        self.spinner = Spinner(
            text='1',
            values=[str(i) for i in range(1, 41)],
            size_hint_x=0.18,
            font_name=KOR_FONT, font_size='14sp')
        self.spinner.bind(text=self._on_proc_changed)
        ctrl.add_widget(self.spinner)

        self.btn_mode = Button(
            text='이동 모드', font_name=KOR_FONT, font_size='14sp',
            size_hint_x=0.25,
            background_color=(0.3, 0.6, 0.85, 1))
        self.btn_mode.bind(on_press=self._toggle_mode)
        ctrl.add_widget(self.btn_mode)

        self.btn_refresh = Button(
            text='🔄 새로고침', font_name=KOR_FONT, font_size='13sp',
            size_hint_x=0.20)
        self.btn_refresh.bind(on_press=lambda b: self._reload_steps())
        ctrl.add_widget(self.btn_refresh)

        self.lbl_count = Label(text='—', size_hint_x=0.25,
                               font_name=KOR_FONT, font_size='12sp',
                               halign='center', valign='middle')
        self.lbl_count.bind(size=self.lbl_count.setter('text_size'))
        ctrl.add_widget(self.lbl_count)

        root.add_widget(ctrl)

        # 상태 라벨
        self.lbl_status = Label(
            text="공정과 스텝을 선택하세요. 모드를 토글해 이동/저장 전환.",
            size_hint_y=None, height='36dp',
            halign='center', valign='middle',
            font_name=KOR_FONT, font_size='13sp',
            color=(1, 1, 0.7, 1))
        self.lbl_status.bind(size=self.lbl_status.setter('text_size'))
        root.add_widget(self.lbl_status)

        # 스텝 버튼 영역 (스크롤 가능)
        self.scroll = ScrollView(size_hint=(1, 1))
        self.step_grid = GridLayout(cols=5, spacing=4, padding=4,
                                     size_hint_y=None)
        self.step_grid.bind(minimum_height=self.step_grid.setter('height'))
        self.scroll.add_widget(self.step_grid)
        root.add_widget(self.scroll)

        self.add_widget(root)

        # 초기 로드 — Spinner 가 init 후 늦게 안정화되므로 schedule
        Clock.schedule_once(lambda dt: self._reload_steps(), 0.5)

    def _on_proc_changed(self, instance, value):
        try:
            self.proc_n = int(value)
        except ValueError:
            self.proc_n = 1
        self._reload_steps()

    def _toggle_mode(self, instance):
        if self.mode == 'move':
            self.mode = 'save'
            self.btn_mode.text = '저장 모드 ⚠'
            self.btn_mode.background_color = (0.85, 0.3, 0.3, 1)
            self.lbl_status.text = "⚠ 저장 모드: 스텝 누르면 현재 자세를 그 스텝에 덮어씀"
            self.lbl_status.color = (1, 0.7, 0.5, 1)
        else:
            self.mode = 'move'
            self.btn_mode.text = '이동 모드'
            self.btn_mode.background_color = (0.3, 0.6, 0.85, 1)
            self.lbl_status.text = "이동 모드: 스텝 누르면 그 스텝 좌표로 movel"
            self.lbl_status.color = (1, 1, 0.7, 1)

    def _reload_steps(self):
        """Firebase 에서 prosess{N} 의 step 개수를 조회 → 버튼 그리드 재구성."""
        self.lbl_count.text = "조회 중..."
        proc_n = self.proc_n

        def _run():
            count = None
            keys_sorted = []
            try:
                data = fb_get(f"{FAC_PATH}/prosess{proc_n}")
                if isinstance(data, dict):
                    int_keys = []
                    for k in data.keys():
                        try:
                            int_keys.append(int(k))
                        except (TypeError, ValueError):
                            pass
                    if int_keys:
                        keys_sorted = sorted(int_keys)
                        count = max(int_keys) + 1   # 0-based → step1~step{count}
            except Exception as e:
                Logger.warning(f"M0609Jog: prosess{proc_n} 조회 실패: {e}")

            if count is None:
                count = DEFAULT_MAX_STEPS.get(proc_n, 1)

            Clock.schedule_once(
                lambda dt: self._rebuild_buttons(count, keys_sorted), 0)

        threading.Thread(target=_run, daemon=True).start()

    def _rebuild_buttons(self, count, existing_keys):
        self.max_step = count
        existing = set(existing_keys)
        self.lbl_count.text = f"prosess{self.proc_n} • {count} 스텝"
        self.step_grid.clear_widgets()

        # 각 스텝 = step_m (1-based UI). DB 인덱스 = step_m - 1
        for step_m in range(1, count + 1):
            db_idx = step_m - 1
            saved = db_idx in existing
            color = (0.4, 0.7, 0.5, 1) if saved else (0.6, 0.6, 0.6, 1)
            btn = Button(
                text=f"S{step_m}" + ("●" if saved else ""),
                font_name=KOR_FONT, font_size='14sp',
                size_hint_y=None, height='52dp',
                background_color=color)
            btn.bind(on_press=lambda b, m=step_m: self._on_step_pressed(m))
            self.step_grid.add_widget(btn)

    def _on_step_pressed(self, step_m):
        if self.mode == 'move':
            cmd = {"ts": time.time(), "action": "preset",
                   "proc_n": self.proc_n, "step_m": step_m}
            send_async(cmd,
                       f"preset prosess{self.proc_n}.step{step_m}",
                       self._set_status)
        else:
            cmd = {"ts": time.time(), "action": "save_step",
                   "proc_n": self.proc_n, "step_m": step_m}
            send_async(cmd,
                       f"💾 save prosess{self.proc_n}.step{step_m}",
                       self._set_status)
            # 저장 후 잠시 뒤 그리드 새로고침 (저장된 표시)
            Clock.schedule_once(lambda dt: self._reload_steps(), 1.5)

    def _set_status(self, text, color):
        self.lbl_status.text = text
        self.lbl_status.color = color


# ═════════════════════════════════════════════════════════════════════════════
# Screen 3: 터치판 — 좌상/우하 좌표 + Z 로 사각형 만들고 드래그로 movel
# ═════════════════════════════════════════════════════════════════════════════
class TouchPad(Widget):
    """드래그 위치를 (x_min~x_max, y_min~y_max) 로 매핑해 콜백 호출.

    그리드(5×5 셀) + 3×3 좌표 라벨로 화면 위치 ↔ 로봇 좌표 매핑을 시각화.
    """

    GRID_LINES = 4   # 각 축 내부 라인 (4 → 5×5 셀)
    LABEL_GRID = 3   # 3×3 좌표 라벨

    def __init__(self, on_drag, **kw):
        super().__init__(**kw)
        self.on_drag = on_drag
        self.last_send_t = 0.0
        self.touch_active = False

        # 매핑 범위 (X1, Y1) = 좌상단(화면 위쪽), (X2, Y2) = 우하단(화면 아래쪽)
        self.x1 = 400.0
        self.y1 = 200.0
        self.x2 = 600.0
        self.y2 = -200.0

        with self.canvas:
            self._bg_color = Color(0.15, 0.18, 0.25, 1)
            self._bg = Rectangle(pos=self.pos, size=self.size)
            self._grid_color = Color(0.32, 0.5, 0.7, 0.55)
            self._grid_lines = [Line(points=[0, 0, 0, 0], width=1)
                                 for _ in range(self.GRID_LINES * 2)]
            self._border_color = Color(0.4, 0.7, 1.0, 1)
            self._border = Line(rectangle=(*self.pos, *self.size), width=2)
            self._cursor_color = Color(1.0, 0.9, 0.2, 1)
            self._cursor = Ellipse(pos=(-100, -100), size=(20, 20))

        # 3×3 좌표 라벨 (모서리 + 변중점 + 중심) — 로봇 (X, Y) 표기
        self._coord_labels = []
        for _ in range(self.LABEL_GRID * self.LABEL_GRID):
            lbl = Label(text='', font_size='10sp', font_name=KOR_FONT,
                        color=(0.85, 0.95, 1.0, 0.9),
                        size_hint=(None, None), size=(82, 20),
                        halign='center', valign='middle')
            lbl.bind(size=lbl.setter('text_size'))
            self.add_widget(lbl)
            self._coord_labels.append(lbl)

        self.bind(pos=self._redraw, size=self._redraw)

    def set_range(self, x1, y1, x2, y2):
        self.x1, self.y1 = float(x1), float(y1)
        self.x2, self.y2 = float(x2), float(y2)
        self._redraw()

    def _redraw(self, *_):
        x, y, w, h = self.x, self.y, self.width, self.height
        self._bg.pos = (x, y)
        self._bg.size = (w, h)
        self._border.rectangle = (x, y, w, h)

        # 내부 그리드 라인
        n = self.GRID_LINES
        for i in range(n):
            t = (i + 1) / (n + 1)
            xx = x + w * t
            self._grid_lines[i].points = [xx, y, xx, y + h]
            yy = y + h * t
            self._grid_lines[n + i].points = [x, yy, x + w, yy]

        # 3×3 좌표 라벨 — fx 0..1=좌→우, fy 0..1=위→아래(=y1→y2)
        m = self.LABEL_GRID
        for r in range(m):
            for c in range(m):
                lbl = self._coord_labels[r * m + c]
                fx = c / (m - 1)
                fy = r / (m - 1)
                rx = self.x1 + (self.x2 - self.x1) * fx
                ry = self.y1 + (self.y2 - self.y1) * fy
                lbl.text = f"({int(rx)},{int(ry)})"
                # 화면 위치 — top row 가 시각적으로 위(y+h)
                px_x = x + w * fx
                px_y = y + h * (1 - fy)
                lw, lh = lbl.size
                # 가로 정렬: 좌→안쪽패딩, 중→중앙, 우→안쪽패딩
                if c == 0:        lx = px_x + 3
                elif c == m - 1:  lx = px_x - lw - 3
                else:             lx = px_x - lw / 2
                # 세로 정렬: 위→아래쪽패딩(라벨이 위 변 안쪽), 중→중앙, 아래→위쪽패딩
                if r == 0:        ly = px_y - lh - 3
                elif r == m - 1:  ly = px_y + 3
                else:             ly = px_y - lh / 2
                lbl.pos = (lx, ly)

    def _local_to_robot(self, lx, ly):
        """패드 내부 좌표 (lx, ly: 0~width, 0~height) → 로봇 (X, Y)."""
        w = max(self.width, 1)
        h = max(self.height, 1)
        # 좌상단(화면): lx=0,        ly=h    → (x1, y1)
        # 우하단(화면): lx=w,        ly=0    → (x2, y2)
        fx = lx / w                      # 0..1 가로
        fy = (h - ly) / h                # 0..1 세로 (위가 0)
        rx = self.x1 + (self.x2 - self.x1) * fx
        ry = self.y1 + (self.y2 - self.y1) * fy
        return rx, ry

    def _move_cursor(self, tx, ty):
        cs = 20
        self._cursor.pos = (tx - cs / 2, ty - cs / 2)

    def on_touch_down(self, touch):
        if not self.collide_point(*touch.pos):
            return False
        self.touch_active = True
        self._handle_touch(touch, force=True)
        return True

    def on_touch_move(self, touch):
        if not self.touch_active:
            return False
        if not self.collide_point(*touch.pos):
            return False
        self._handle_touch(touch, force=False)
        return True

    def on_touch_up(self, touch):
        self.touch_active = False
        return False

    def _handle_touch(self, touch, force):
        # 패드 안 위치
        lx = touch.x - self.x
        ly = touch.y - self.y
        self._move_cursor(touch.x, touch.y)
        rx, ry = self._local_to_robot(lx, ly)
        now = time.time()
        if not force and (now - self.last_send_t) * 1000 < TOUCHPAD_SEND_MS:
            return
        self.last_send_t = now
        self.on_drag(rx, ry)


class TouchpadScreen(Screen):
    def __init__(self, sm, **kw):
        super().__init__(name='touch', **kw)
        self.sm = sm

        root = BoxLayout(orientation='vertical', padding=8, spacing=6)
        root.add_widget(_make_nav_bar(sm, 'touch'))

        # 좌표 입력 행 1: 좌상단 (X1, Y1)
        row1 = BoxLayout(orientation='horizontal', size_hint_y=None,
                         height='44dp', spacing=4)
        row1.add_widget(Label(text="좌상단", size_hint_x=0.22,
                              font_name=KOR_FONT, font_size='13sp'))
        row1.add_widget(Label(text="X1", size_hint_x=0.08,
                              font_name=KOR_FONT))
        self.in_x1 = TextInput(text='400', multiline=False, input_filter='float',
                                size_hint_x=0.27, font_name=KOR_FONT)
        row1.add_widget(self.in_x1)
        row1.add_widget(Label(text="Y1", size_hint_x=0.08,
                              font_name=KOR_FONT))
        self.in_y1 = TextInput(text='200', multiline=False, input_filter='float',
                                size_hint_x=0.27, font_name=KOR_FONT)
        row1.add_widget(self.in_y1)
        root.add_widget(row1)

        # 좌표 입력 행 2: 우하단 (X2, Y2) + 적용 버튼
        row2 = BoxLayout(orientation='horizontal', size_hint_y=None,
                         height='44dp', spacing=4)
        row2.add_widget(Label(text="우하단", size_hint_x=0.22,
                              font_name=KOR_FONT, font_size='13sp'))
        row2.add_widget(Label(text="X2", size_hint_x=0.08,
                              font_name=KOR_FONT))
        self.in_x2 = TextInput(text='600', multiline=False, input_filter='float',
                                size_hint_x=0.20, font_name=KOR_FONT)
        row2.add_widget(self.in_x2)
        row2.add_widget(Label(text="Y2", size_hint_x=0.08,
                              font_name=KOR_FONT))
        self.in_y2 = TextInput(text='-200', multiline=False, input_filter='float',
                                size_hint_x=0.20, font_name=KOR_FONT)
        row2.add_widget(self.in_y2)
        btn_apply = Button(text='✅ 적용', font_name=KOR_FONT, font_size='14sp',
                           size_hint_x=0.22,
                           background_color=(0.3, 0.7, 0.4, 1))
        btn_apply.bind(on_press=lambda b: self._apply_range())
        row2.add_widget(btn_apply)
        root.add_widget(row2)

        # 속도 + 활성 토글
        row3 = BoxLayout(orientation='horizontal', size_hint_y=None,
                         height='44dp', spacing=4)
        row3.add_widget(Label(text="속도", size_hint_x=0.12,
                              font_name=KOR_FONT, font_size='13sp'))
        self.speed_slider = Slider(min=20, max=150, value=60, step=10,
                                    size_hint_x=0.45)
        self.speed_slider.bind(value=lambda s, v:
                               setattr(self.lbl_speed, 'text', f"{int(v)}"))
        row3.add_widget(self.speed_slider)
        self.lbl_speed = Label(text='60', size_hint_x=0.10,
                                font_name=KOR_FONT, font_size='14sp')
        row3.add_widget(self.lbl_speed)

        self.btn_active = Button(
            text='🔒 비활성', font_name=KOR_FONT, font_size='13sp',
            size_hint_x=0.33,
            background_color=(0.5, 0.5, 0.55, 1))
        self.btn_active.bind(on_press=self._toggle_active)
        self.is_active = False
        row3.add_widget(self.btn_active)
        root.add_widget(row3)

        # C 축 (말단 회전) — 좌우 슬라이더
        row_c = BoxLayout(orientation='horizontal', size_hint_y=None,
                          height='44dp', spacing=4)
        row_c.add_widget(Label(text='C 회전', size_hint_x=0.12,
                                font_name=KOR_FONT, font_size='13sp',
                                bold=True, color=(1, 0.85, 0.95, 1)))
        row_c.add_widget(Label(text='−180°', size_hint_x=0.10,
                                font_name=KOR_FONT, font_size='11sp',
                                color=(0.7, 0.7, 0.7, 1)))
        self.c_slider = Slider(min=-180, max=180, value=0, step=1,
                                size_hint_x=0.50)
        self.c_slider.bind(value=lambda s, v:
                            setattr(self.lbl_c_val, 'text', f'{int(v)}°'))
        row_c.add_widget(self.c_slider)
        row_c.add_widget(Label(text='+180°', size_hint_x=0.10,
                                font_name=KOR_FONT, font_size='11sp',
                                color=(0.7, 0.7, 0.7, 1)))
        self.lbl_c_val = Label(text='0°', size_hint_x=0.10,
                                font_name=KOR_FONT, font_size='14sp',
                                bold=True, color=(1, 0.85, 0.95, 1))
        row_c.add_widget(self.lbl_c_val)
        btn_c_zero = Button(text='0', font_name=KOR_FONT, font_size='13sp',
                             size_hint_x=0.08,
                             background_color=(0.5, 0.55, 0.7, 1))
        btn_c_zero.bind(on_press=lambda b: setattr(self.c_slider, 'value', 0))
        row_c.add_widget(btn_c_zero)
        root.add_widget(row_c)

        # 상태 라벨
        self.lbl_status = Label(
            text="좌표를 입력하고 [적용] 후 [활성화] 해야 드래그가 명령을 보냅니다.",
            size_hint_y=None, height='36dp',
            halign='center', valign='middle',
            font_name=KOR_FONT, font_size='12sp',
            color=(1, 1, 0.7, 1))
        self.lbl_status.bind(size=self.lbl_status.setter('text_size'))
        root.add_widget(self.lbl_status)

        # 터치판 본체 + Z 세로 슬라이더 (오른쪽)
        center_box = BoxLayout(orientation='horizontal',
                                size_hint=(1, 1), spacing=6)
        self.pad = TouchPad(on_drag=self._on_drag)
        center_box.add_widget(self.pad)

        # Z 세로 슬라이더 영역
        z_box = BoxLayout(orientation='vertical',
                          size_hint_x=None, width='80dp', spacing=4,
                          padding=(0, 4))
        z_box.add_widget(Label(text='Z',
                                size_hint_y=None, height='22dp',
                                font_name=KOR_FONT, font_size='15sp',
                                bold=True, color=(1, 0.95, 0.6, 1)))
        self.lbl_z_val = Label(text='100',
                                size_hint_y=None, height='28dp',
                                font_name=KOR_FONT, font_size='15sp',
                                color=(1, 0.95, 0.6, 1))
        z_box.add_widget(self.lbl_z_val)
        self.z_slider = Slider(min=20, max=400, value=100, step=5,
                                orientation='vertical',
                                size_hint_y=1)
        self.z_slider.bind(value=lambda s, v:
                            setattr(self.lbl_z_val, 'text', f'{int(v)}'))
        z_box.add_widget(self.z_slider)
        z_box.add_widget(Label(text='mm',
                                size_hint_y=None, height='20dp',
                                font_name=KOR_FONT, font_size='10sp',
                                color=(0.7, 0.8, 0.9, 1)))
        center_box.add_widget(z_box)
        root.add_widget(center_box)

        # 그리퍼 + STOP 행 (하단)
        gripper_row = BoxLayout(orientation='horizontal',
                                 size_hint_y=None, height='56dp', spacing=4)
        btn_open = Button(text='🟢 OPEN', font_name=KOR_FONT, font_size='17sp',
                           bold=True,
                           background_color=(0.3, 0.8, 0.3, 1))
        btn_open.bind(on_press=lambda b: self._send_gripper('open'))
        btn_close = Button(text='🟠 CLOSE', font_name=KOR_FONT, font_size='17sp',
                            bold=True,
                            background_color=(0.95, 0.55, 0.2, 1))
        btn_close.bind(on_press=lambda b: self._send_gripper('close'))
        btn_stop = Button(text='⛔ STOP', font_name=KOR_FONT, font_size='17sp',
                           bold=True,
                           background_color=(0.85, 0.15, 0.15, 1))
        btn_stop.bind(on_press=lambda b: self._send_stop())
        gripper_row.add_widget(btn_open)
        gripper_row.add_widget(btn_close)
        gripper_row.add_widget(btn_stop)
        root.add_widget(gripper_row)

        self.add_widget(root)

    def _toggle_active(self, instance):
        self.is_active = not self.is_active
        if self.is_active:
            self.btn_active.text = '🟢 활성'
            self.btn_active.background_color = (0.3, 0.7, 0.4, 1)
            self.lbl_status.text = "🟢 활성 — 패드 드래그 시 로봇 이동"
            self.lbl_status.color = (0.7, 1, 0.7, 1)
        else:
            self.btn_active.text = '🔒 비활성'
            self.btn_active.background_color = (0.5, 0.5, 0.55, 1)
            self.lbl_status.text = "🔒 비활성 — 드래그해도 명령 보내지 않음"
            self.lbl_status.color = (1, 1, 0.7, 1)

    def _apply_range(self):
        try:
            x1 = float(self.in_x1.text)
            y1 = float(self.in_y1.text)
            x2 = float(self.in_x2.text)
            y2 = float(self.in_y2.text)
        except ValueError:
            self.lbl_status.text = "❌ 좌표 입력 오류 — 숫자만"
            self.lbl_status.color = (1, 0.6, 0.6, 1)
            return
        self.pad.set_range(x1, y1, x2, y2)
        self.lbl_status.text = (f"✅ 범위 적용: ({x1:.0f},{y1:.0f}) ↔ "
                                f"({x2:.0f},{y2:.0f})")
        self.lbl_status.color = (0.7, 1, 0.7, 1)

    def _on_drag(self, rx, ry):
        if not self.is_active:
            return
        z = float(self.z_slider.value)
        c = float(self.c_slider.value)
        cmd = {"ts": time.time(), "action": "move_xy",
               "x": round(rx, 2), "y": round(ry, 2), "z": round(z, 2),
               "c": round(c, 2),
               "velocity": float(self.speed_slider.value)}
        send_async(cmd,
                   f"move_xy ({rx:.1f}, {ry:.1f}, z={z:.0f}, c={c:.0f}°)",
                   self._set_status)

    def _send_gripper(self, gripper_action):
        cmd = {"ts": time.time(), "action": "gripper",
               "gripper_action": gripper_action}
        send_async(cmd, f"gripper {gripper_action}", self._set_status)

    def _send_stop(self):
        cmd = {"ts": time.time(), "action": "stop"}
        send_async(cmd, "STOP", self._set_status)

    def _set_status(self, text, color):
        self.lbl_status.text = text
        self.lbl_status.color = color


# ═════════════════════════════════════════════════════════════════════════════
# 앱 진입점
# ═════════════════════════════════════════════════════════════════════════════
class JogApp(App):
    title = "M0609 모바일 조그"

    def build(self):
        try:
            return self._build_safe()
        except Exception as e:
            err_text = f"앱 빌드 실패:\n\n{type(e).__name__}: {e}\n\n{traceback.format_exc()}"
            try: Logger.exception("M0609Jog: build failed")
            except Exception: pass
            sys.stderr.write(err_text + "\n")
            err_box = BoxLayout(orientation='vertical')
            err_lbl = Label(text=err_text, halign='left', valign='top',
                             font_size='12sp', color=(1, 0.3, 0.3, 1))
            err_lbl.bind(size=err_lbl.setter('text_size'))
            err_box.add_widget(err_lbl)
            return err_box

    def _build_safe(self):
        sm = ScreenManager()
        sm.add_widget(JogScreen(sm))
        sm.add_widget(PresetScreen(sm))
        sm.add_widget(TouchpadScreen(sm))
        sm.current = 'jog'
        return sm


if __name__ == "__main__":
    try:
        JogApp().run()
    except Exception as _exc:
        sys.stderr.write(f"FATAL JogApp 종료: {_exc!r}\n")
        sys.stderr.write(traceback.format_exc())
        raise
