"""M0609 HMI (모니터링 + 동작 제어).

메뉴: 대시보드 / 제어 / 모니터링 / 분석(실행 기록·알람·로그) / 설정
항상 보이는 것: 상태 띠(맨 위), 제어 바(비상정지 포함), 최근 로그(맨 아래)
구조: View(이 파일) <-signal/slot-> 워커(QThread: ros_worker) <-> M0609
"""
import html
import signal
import sys
import time
from datetime import datetime

from PyQt5.QtCore import QMetaObject, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QDoubleValidator
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel,
    QLineEdit, QListWidget, QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar,
    QPushButton, QScrollArea, QSlider, QStackedWidget, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
)

from config import (
    FORCE_PLOT_MAX_N, JOG_REFRESH_MS, JOG_REQUIRES_MANUAL, JOG_SPEED_DEFAULT, JOG_SPEED_MAX,
    JOG_SPEED_MIN, JOINT_LIMITS, LATENCY_PLOT_MAX_MS, MOVE_REQUIRES_AUTO, MOVE_SPEED_DEFAULT,
    MOVE_SPEED_MAX, MOVE_SPEED_MIN, RELOCK_S, RX_TIMEOUT, SOURCES,
)
from theme import (
    ALARM_STATES, GREEN, INK, MUTED, RED, STATE_HINT, STYLE, band_qss, state_style,
)
from widgets import JointPanel, Led, TrendPlot, OFF

BAND_GREEN, BAND_RED = "#4CC9F0", "#FF7A7A"     # 짙은 회색 띠 위에서 읽히는 색

from ros_worker import RosWorker as RobotWorker
from gripper import GripperReader
from runs_page import RunsPage

PAGE_ANALYSIS = 3          # 분석 화면(실행 기록 + 알람·로그). 알람이 쌓이면 이 메뉴에 빨간 숫자가 붙는다
TAB_RUNS, TAB_LOG = 0, 1
FILTERS = ["전체", "명령 이력", "INFO", "WARN", "ERROR"]
LOG_COLOR = {"INFO": INK, "WARN": "#8A5A00", "ERROR": RED}


def paper(layout_cls=QVBoxLayout, margins=(20, 16, 20, 16), spacing=0):
    f = QFrame(); f.setObjectName("paper")
    lay = layout_cls(f); lay.setContentsMargins(*margins); lay.setSpacing(spacing)
    return f, lay


def label(text, obj=None, wrap=False):
    l = QLabel(text)
    if obj:
        l.setObjectName(obj)
    l.setWordWrap(wrap)
    return l


def h_rule():
    line = QFrame(); line.setObjectName("rule"); line.setFixedHeight(1)
    return line


def button(text, kind=None, name=None, tip=None):
    b = QPushButton(text)
    if kind:
        b.setProperty("kind", kind)
    if name:
        b.setObjectName(name)
    if tip:
        b.setToolTip(tip)
    return b


class SegChoice(QWidget):
    """드롭다운 대신 쓰는 선택 버튼 묶음. currentIndex()/currentIndexChanged 는 QComboBox 와 같다."""
    currentIndexChanged = pyqtSignal(int)

    def __init__(self, names):
        super().__init__()
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(6)
        self._group = QButtonGroup(self); self._group.setExclusive(True)
        for i, n in enumerate(names):
            b = button(n, "seg"); b.setCheckable(True); b.setChecked(i == 0)
            self._group.addButton(b, i); lay.addWidget(b)
        self._group.buttonClicked[int].connect(self.currentIndexChanged.emit)

    def currentIndex(self):
        return self._group.checkedId()


def make_slider(lo, hi, value):
    s = QSlider(Qt.Horizontal)
    s.setRange(lo, hi); s.setValue(value)
    return s


class MainWindow(QMainWindow):
    # View -> Worker 명령 (스레드 사이를 큐로 안전하게 전달)
    req_pause = pyqtSignal()
    req_resume = pyqtSignal()
    req_stop = pyqtSignal()
    req_servo = pyqtSignal()
    req_estop = pyqtSignal()
    req_estop_reset = pyqtSignal()
    req_mode = pyqtSignal(str)
    req_home = pyqtSignal(int)
    req_jog = pyqtSignal(int, int, int)         # 관절(0~5), 방향(+1/-1), 속도(%)
    req_jog_task = pyqtSignal(int, int, int)    # 축(0~2 = X,Y,Z), 방향, 속도(%)
    req_jog_stop = pyqtSignal()
    req_move_joint = pyqtSignal(list, int)
    req_move_linear = pyqtSignal(float, float, float, int)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("M0609 HMI")
        self.resize(1280, 860)
        self.setStyleSheet(STYLE)
        self._state = None
        self._mode = None                # 로봇에서 처음 받을 때까지 모름
        self._last = None               # 마지막으로 받은 데이터
        self._dirty = False             # 사용자가 입력칸을 고쳤으면 True (자동 채우기를 멈춘다)
        self._move_sent_at = None       # 이동 명령을 보낸 시각 (이동이 끝날 때까지 입력칸을 다시 채우지 않는다)
        self._seen_moving = False
        self._need_fill = True          # 입력칸을 현재 값으로 한 번 채워야 하면 True (처음, 이동이 끝난 뒤, 방식을 바꿀 때)
        self._last_rx = None
        self._locked = True
        self._jogging = None            # ("J"|"T", 축, 방향)
        self._logs = []
        self._alarm_unseen = 0
        self._collision = False
        self._build_ui()
        self._apply_state("NO_DATA")
        self._start_worker()
        self._start_gripper()

        self._tick = QTimer(self); self._tick.timeout.connect(self._on_tick); self._tick.start(500)
        self._jog_timer = QTimer(self); self._jog_timer.timeout.connect(self._send_jog)
        self._relock_timer = QTimer(self); self._relock_timer.setSingleShot(True)
        self._relock_timer.timeout.connect(lambda: self.btn_lock.setChecked(False))
        self._update_controls()

    # ================= 화면 =================
    def _build_ui(self):
        central = QWidget(); self.setCentralWidget(central)
        root = QVBoxLayout(central); root.setContentsMargins(0, 0, 0, 0); root.setSpacing(0)
        root.addWidget(self._band())

        body = QHBoxLayout(); body.setContentsMargins(0, 16, 18, 14); body.setSpacing(16)
        self.menu = QListWidget(); self.menu.setObjectName("nav")
        self.menu.addItems(["대시보드", "제어", "모니터링", "분석", "설정"])
        self.menu.currentRowChanged.connect(self._on_page)
        body.addWidget(self.menu)
        self.pages = QStackedWidget()
        for page in (self._dashboard_page(), self._control_page(), self._monitor_page(),
                     self._analysis_page(), self._settings_page()):
            self.pages.addWidget(page)
        body.addWidget(self.pages, 1)
        root.addLayout(body, 1)

        root.addWidget(self._control_bar())
        self.log_mini = QPlainTextEdit(); self.log_mini.setReadOnly(True); self.log_mini.setFixedHeight(84)
        lw = QHBoxLayout(); lw.setContentsMargins(18, 12, 18, 12); lw.addWidget(self.log_mini)
        root.addLayout(lw)
        self.menu.setCurrentRow(0)

    def _band(self):
        """상단 상태 띠. 로봇 상태가 가장 크게 보이는 곳. 비상정지면 붉은색이 우선한다."""
        f = QFrame(); f.setObjectName("band"); f.setFixedHeight(92)
        lay = QHBoxLayout(f); lay.setContentsMargins(28, 0, 28, 0); lay.setSpacing(0)
        left = QVBoxLayout(); left.setSpacing(0)
        self.lbl_state = QLabel(); self.lbl_state.setObjectName("bandState")
        self.lbl_sub = QLabel("M0609"); self.lbl_sub.setObjectName("bandSub")
        left.addStretch(); left.addWidget(self.lbl_state); left.addWidget(self.lbl_sub); left.addStretch()
        lay.addLayout(left); lay.addStretch()
        self.lbl_rate = QLabel("-- Hz"); self.lbl_rate.setObjectName("clock")
        self.conn = QLabel("연결 끊김")
        self._set_conn_style(False)
        self.clock = QLabel("--:--:--"); self.clock.setObjectName("clock")
        lay.addWidget(self.lbl_rate); lay.addSpacing(28); lay.addWidget(self.conn)
        lay.addSpacing(28); lay.addWidget(self.clock)
        self.band = f
        return f

    # ---------- 대시보드 ----------
    def _dashboard_page(self):
        page = QWidget(); lay = QHBoxLayout(page); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(16)
        left = QVBoxLayout(); left.setSpacing(16)

        prog, pl = paper(margins=(20, 14, 20, 16), spacing=8)
        top = QHBoxLayout()
        top.addWidget(label("이동 진행", "head")); top.addStretch()
        self.lbl_progress = label("진행 중인 이동 없음", "cap"); top.addWidget(self.lbl_progress)
        pl.addLayout(top)
        self.bar_progress = QProgressBar(); self.bar_progress.setRange(0, 100)
        self.bar_progress.setTextVisible(False)
        pl.addWidget(self.bar_progress)
        left.addWidget(prog)
        self.joint_panel = JointPanel()
        left.addWidget(self.joint_panel, 1)
        lay.addLayout(left, 1)

        col = QVBoxLayout()
        f, g = paper(QGridLayout, margins=(20, 12, 20, 12))
        g.setHorizontalSpacing(8); g.setVerticalSpacing(0); f.setFixedWidth(270)
        self.lbl_tcp = [QLabel("--") for _ in range(6)]
        self.lbl_speed, self.lbl_ang = QLabel("--"), QLabel("--")
        self.lbl_mode = QLabel("--")
        r = 0

        def head(text):
            nonlocal r
            g.addWidget(label(text, "head"), r, 0, 1, 2); g.setRowMinimumHeight(r, 30); r += 1

        def row(name, val, rule=True):
            nonlocal r
            val.setObjectName("value"); val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            g.addWidget(label(name, "cap"), r, 0); g.addWidget(val, r, 1); g.setRowMinimumHeight(r, 34); r += 1
            if rule:
                g.addWidget(h_rule(), r, 0, 1, 2); r += 1

        head("TCP 위치")
        for i, (n, u) in enumerate(zip(["X", "Y", "Z", "Rx", "Ry", "Rz"], ["mm"] * 3 + ["°"] * 3)):
            row(f"{n} ({u})", self.lbl_tcp[i], rule=i < 5)
        g.setRowMinimumHeight(r, 12); r += 1
        head("움직임")
        row("선속도", self.lbl_speed); row("각속도", self.lbl_ang)
        row("모드", self.lbl_mode)
        g.setRowMinimumHeight(r, 12); r += 1
        head("그리퍼 (RG2)")
        self.lbl_gw, self.lbl_gs = QLabel("--"), QLabel("--")
        row("폭", self.lbl_gw); row("상태", self.lbl_gs, rule=False)
        self.readout = f
        col.addWidget(f); col.addStretch()
        lay.addLayout(col)
        return page

    # ---------- 제어 ----------
    def _control_page(self):
        scroll = QScrollArea(); scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        inner = QWidget(); lay = QHBoxLayout(inner); lay.setContentsMargins(0, 0, 4, 0); lay.setSpacing(16)

        # 왼쪽: 방향 제어(조그). 버튼을 누르는 동안만 움직인다.
        jog, jl = paper(margins=(24, 18, 24, 18), spacing=6)
        jl.addWidget(label("방향 제어", "pageTitle"))
        jl.addWidget(label("버튼을 누르는 동안만 움직이고, 떼면 멈춥니다.", "pageHint", wrap=True))
        jl.addSpacing(6)
        self.jog_btns, self.jog_vals, self.task_vals = [], [], []
        sp = QHBoxLayout()
        self.lbl_jog_speed = label("", "head")
        self.slider = make_slider(JOG_SPEED_MIN, JOG_SPEED_MAX, JOG_SPEED_DEFAULT)
        self.slider.valueChanged.connect(lambda v: self.lbl_jog_speed.setText(f"조그 속도 {v}%"))
        self.lbl_jog_speed.setText(f"조그 속도 {JOG_SPEED_DEFAULT}%")
        sp.addWidget(self.lbl_jog_speed); sp.addSpacing(16); sp.addWidget(self.slider, 1)
        jl.addLayout(sp); jl.addSpacing(8)
        jl.addWidget(label("관절", "head"))
        jl.addLayout(self._jog_grid([f"J{i + 1}" for i in range(6)], "J", self.jog_vals))
        jl.addSpacing(8); jl.addWidget(h_rule()); jl.addSpacing(8)
        jl.addWidget(label("직교 (TCP 방향, mm)", "head"))
        jl.addLayout(self._jog_grid(list("XYZ"), "T", self.task_vals))
        jl.addStretch()
        lay.addWidget(jog, 1)

        # 오른쪽: 목표 이동. 숫자 입력이 메인이고, 슬라이더는 보조다. 슬라이더는 놓는 순간 그 값으로 이동한다.
        mv, ml = paper(margins=(28, 20, 28, 20), spacing=8)
        ml.addWidget(label("목표 이동", "pageTitle"))
        ml.addWidget(label("숫자를 입력하고 Enter 를 누르거나, 슬라이더를 끌었다 놓으면 그 위치로 이동합니다. "
                           "관절은 도(°), 직선은 mm 입니다.", "pageHint", wrap=True))
        ml.addSpacing(6)
        ml.addWidget(label("이동 방식", "cap"))
        self.cmb_move = SegChoice(["관절 (J1~J6)", "직선 (X, Y, Z)"])
        ml.addWidget(self.cmb_move)
        self.move_stack = QStackedWidget()
        self.move_stack.setStyleSheet("QStackedWidget, QStackedWidget > QWidget { background: transparent; }")
        self.edit_j = [QLineEdit("0") for _ in range(6)]
        self.edit_t = [QLineEdit("0") for _ in range(3)]
        for ed in self.edit_j + self.edit_t:
            v = QDoubleValidator(-9999, 9999, 2); v.setNotation(QDoubleValidator.StandardNotation)
            ed.setValidator(v); ed.setAlignment(Qt.AlignRight)
            ed.setMinimumWidth(110); ed.setMinimumHeight(34)
        self.sliders = []
        task_ranges = [(-900, 900), (-900, 900), (-300, 1200)]
        for stack_page, edits, names, ranges in (
                (QWidget(), self.edit_j, [f"J{i + 1}" for i in range(6)], [(-l, l) for l in JOINT_LIMITS]),
                (QWidget(), self.edit_t, ["X", "Y", "Z"], task_ranges)):
            g = QGridLayout(stack_page); g.setContentsMargins(0, 6, 0, 6); g.setHorizontalSpacing(12); g.setVerticalSpacing(10)
            g.setColumnStretch(2, 1)
            for i, (n, ed, (lo, hi)) in enumerate(zip(names, edits, ranges)):
                sl = QSlider(Qt.Horizontal); sl.setRange(int(lo * 10), int(hi * 10)); sl.setValue(0)
                sl.setFocusPolicy(Qt.ClickFocus)
                self.sliders.append(sl)
                ed.textChanged.connect(lambda t, sl=sl: self._edit_to_slider(sl, t))
                sl.sliderPressed.connect(self._mark_dirty)
                sl.valueChanged.connect(lambda v, ed=ed, sl=sl: sl.isSliderDown() and ed.setText(f"{v / 10:.1f}"))
                sl.sliderReleased.connect(self._slider_released)                # 놓는 순간 이동
                g.addWidget(label(n, "head"), i, 0); g.addWidget(ed, i, 1); g.addWidget(sl, i, 2)
            self.move_stack.addWidget(stack_page)
        self.cmb_move.currentIndexChanged.connect(self.move_stack.setCurrentIndex)
        self.cmb_move.currentIndexChanged.connect(lambda _i: (self._mark_clean(), self._auto_fill()))
        ml.addWidget(self.move_stack)
        sp2 = QHBoxLayout()
        self.lbl_move_speed = label("", "head")
        self.move_slider = make_slider(MOVE_SPEED_MIN, MOVE_SPEED_MAX, MOVE_SPEED_DEFAULT)
        self.move_slider.valueChanged.connect(lambda v: self.lbl_move_speed.setText(f"이동 속도 {v}%"))
        self.lbl_move_speed.setText(f"이동 속도 {MOVE_SPEED_DEFAULT}%")
        sp2.addWidget(self.lbl_move_speed); sp2.addSpacing(12); sp2.addWidget(self.move_slider, 1)
        ml.addSpacing(6); ml.addLayout(sp2); ml.addSpacing(6)
        row_b = QHBoxLayout()
        self.btn_goto = button("이동 시작", "go", tip="입력한 위치로 바로 이동합니다 (Enter 도 같음)")
        self.btn_goto.clicked.connect(self._go_to)
        row_b.addWidget(self.btn_goto)
        ml.addLayout(row_b)
        for ed in self.edit_j + self.edit_t:
            ed.returnPressed.connect(self.btn_goto.click)     # 숫자 입력 후 Enter 로 이동
            ed.textEdited.connect(self._mark_dirty)
            ed.textEdited.connect(lambda _t: self._relock_timer.isActive() and self._relock_timer.start(RELOCK_S * 1000))
        ml.addStretch()
        mv.setMinimumWidth(520)
        lay.addWidget(mv, 1)
        scroll.setWidget(inner)
        return scroll

    def _slider_released(self):
        if getattr(self, "_can_move_ui", False):
            self.btn_goto.click()
            return
        if self._locked:
            why = "잠금을 먼저 푸세요"
        elif self._state != "STANDBY":
            why = f"로봇이 대기(STANDBY) 상태가 아닙니다 (현재 {self._state})"
        else:
            why = "지금은 이동할 수 없습니다"
        self.add_log("WARN", f"이동하지 않았습니다: {why}")
        self._mark_clean()                       # 끈 값은 버리고 현재 위치로 되돌린다
        self._auto_fill()

    def _edit_to_slider(self, sl, text):
        """숫자칸을 고치거나 자동으로 채워지면 슬라이더도 따라간다 (이동 명령은 보내지 않는다)."""
        try:
            v = int(round(float(text.replace(",", ".")) * 10))
        except ValueError:
            return
        sl.blockSignals(True)
        sl.setValue(max(sl.minimum(), min(sl.maximum(), v)))
        sl.blockSignals(False)

    def _jog_grid(self, names, kind, value_list):
        """이름, −, +, 현재값 한 묶음을 2열로 배치한다."""
        g = QGridLayout(); g.setHorizontalSpacing(28); g.setVerticalSpacing(8)
        for i, name in enumerate(names):
            row = QHBoxLayout(); row.setSpacing(8)
            n = label(name, "head"); n.setFixedWidth(26)
            minus, plus = button("−", name="jog"), button("+", name="jog")
            for b, d in ((minus, -1), (plus, +1)):
                b.pressed.connect(lambda k=kind, i=i, d=d: self._jog_press(k, i, d))
                b.released.connect(self._jog_release)
                self.jog_btns.append(b)
            val = label("--", "value"); val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setMinimumWidth(0)
            value_list.append(val)
            row.addWidget(n); row.addWidget(minus); row.addWidget(plus); row.addWidget(val, 1)
            g.addLayout(row, i // 2, i % 2)
        return g

    # ---------- 모니터링 ----------
    def _flow_panel(self):
        """어떤 토픽·서비스에서 데이터를 받아 어디에 쓰는지 보여 주는 표."""
        f, fl = paper(QGridLayout, margins=(20, 10, 20, 10))
        fl.setHorizontalSpacing(14); fl.setVerticalSpacing(0)
        for c, t in enumerate(("", "수신 대상", "종류", "주기", "마지막 수신", "시간 초과", "화면에서 쓰는 곳")):
            fl.addWidget(label(t, "cap"), 0, c)
        self.flow_rows = {}
        for i, (key, kind, name, use) in enumerate(SOURCES, start=1):
            led = Led()
            hz, age, fail = label("--", "value"), label("--", "value"), label("--", "value")
            for w in (hz, age, fail):
                w.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            fl.addWidget(led, i, 0)
            fl.addWidget(label(name, "cap"), i, 1); fl.addWidget(label(kind, "cap"), i, 2)
            fl.addWidget(hz, i, 3); fl.addWidget(age, i, 4); fl.addWidget(fail, i, 5)
            fl.addWidget(label(use, "cap"), i, 6)
            fl.setRowMinimumHeight(i, 26)
            self.flow_rows[key] = (led, hz, age, fail)
        self._grip_flow = {"n": 0, "fail": 0, "last": None, "t0": time.monotonic()}
        fl.setColumnStretch(6, 1)
        return f

    def _update_flow(self, sources):
        for s in sources or []:
            row = self.flow_rows.get(s["key"])
            if row is None:
                continue
            led, hz, age, fail = row
            a = s["age"]
            led.set_color(GREEN if a is not None and a < 5.0 else RED)
            hz.setText("--" if s["hz"] is None else f"{s['hz']:.1f} Hz")
            age.setText("없음" if a is None else f"{a:.1f}초 전")
            fail.setText(str(s["fail"]) if s["fail"] else "0")

    def _monitor_page(self):
        page = QWidget(); lay = QHBoxLayout(page); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(16)
        g = QGridLayout(); g.setSpacing(16)
        self.plot_speed = TrendPlot("TCP 선속도", "mm/s", ymin=0, ymax=1000, decimals=0)
        self.plot_force = TrendPlot("TCP 외력", "N", ymin=0, ymax=FORCE_PLOT_MAX_N)
        self.plot_lat = TrendPlot("통신 지연", "ms", ymin=0, ymax=LATENCY_PLOT_MAX_MS)
        g.addWidget(self.plot_speed, 0, 0); g.addWidget(self.plot_force, 0, 1)
        self.plot_ext = TrendPlot("관절 외부 토크", "Nm", names=[f"J{i + 1}" for i in range(6)])
        g.addWidget(self.plot_lat, 1, 0); g.addWidget(self.plot_ext, 1, 1)
        g.addWidget(self._flow_panel(), 2, 0, 1, 2)
        g.setRowStretch(0, 1); g.setRowStretch(1, 1)
        lay.addLayout(g, 1)

        f, sg = paper(QGridLayout, margins=(20, 12, 20, 12)); f.setFixedWidth(290)
        sg.setHorizontalSpacing(8); sg.setVerticalSpacing(0)
        r = 0

        def head(text):
            nonlocal r
            sg.addWidget(label(text, "head"), r, 0, 1, 3); sg.setRowMinimumHeight(r, 30); r += 1

        def led_row(name, rule=True):
            nonlocal r
            led, txt = Led(), label("--", "value")
            txt.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            sg.addWidget(label(name, "cap"), r, 0); sg.addWidget(led, r, 1); sg.addWidget(txt, r, 2)
            sg.setRowMinimumHeight(r, 34); r += 1
            if rule:
                sg.addWidget(h_rule(), r, 0, 1, 3); r += 1
            return led, txt

        def val_row(name, rule=True):
            nonlocal r
            txt = label("--", "value"); txt.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            sg.addWidget(label(name, "cap"), r, 0); sg.addWidget(txt, r, 1, 1, 2)
            sg.setRowMinimumHeight(r, 34); r += 1
            if rule:
                sg.addWidget(h_rule(), r, 0, 1, 3); r += 1
            return txt

        head("통신")
        self.led_ros, self.t_ros = led_row("ROS2 토픽")
        self.led_ctrl, self.t_ctrl = led_row("컨트롤러")
        self.led_grip, self.t_grip = led_row("그리퍼 (RG2)")
        self.t_hz = val_row("수신 주기")
        self.t_lat = val_row("지연")
        self.t_loss = val_row("손실률", rule=False)
        sg.setRowMinimumHeight(r, 16); r += 1
        head("안전")
        self.led_estop, self.t_estop = led_row("비상정지")
        self.led_coll, self.t_coll = led_row("충돌 감지")
        self.t_limit = val_row("속도 제한", rule=False)
        self.t_limit.setStyleSheet("font-size:13px;")
        self.t_limit.setText(f"조그 {JOG_SPEED_MAX}% · 이동 {MOVE_SPEED_MAX}% 이하")
        self.status_panel = f
        col = QVBoxLayout(); col.addWidget(f); col.addStretch()
        lay.addLayout(col)
        return page

    # ---------- 알람·로그 ----------
    # ---------- 분석: 과거 데이터(실행 기록)와 알람·로그를 한 화면 안의 탭으로 ----------
    def _analysis_page(self):
        self.analysis_tabs = QTabWidget()
        self.analysis_tabs.addTab(RunsPage(), "실행 기록")
        self.analysis_tabs.addTab(self._log_page(), "알람·로그")
        self.analysis_tabs.currentChanged.connect(self._on_analysis_tab)
        return self.analysis_tabs

    def _alarm_visible(self):
        return self.menu.currentRow() == PAGE_ANALYSIS and self.analysis_tabs.currentIndex() == TAB_LOG

    def _on_analysis_tab(self, _):
        if self._alarm_visible():
            self._alarm_unseen = 0
            self._update_nav_badge()

    def _log_page(self):
        f, lay = paper(margins=(24, 18, 24, 18), spacing=10)
        top = QHBoxLayout()
        top.addWidget(label("알람·로그", "pageTitle")); top.addStretch()
        top.addWidget(label("보기", "cap")); top.addSpacing(8)
        self.cmb_filter = QComboBox(); self.cmb_filter.addItems(FILTERS)
        self.cmb_filter.currentIndexChanged.connect(self._render_log)
        top.addWidget(self.cmb_filter)
        lay.addLayout(top)
        lay.addWidget(label("ERROR 는 비상정지, 보호 정지, 충돌, 수신 끊김처럼 바로 확인해야 하는 일입니다. "
                            "프로그램을 끄면 기록은 사라집니다.", "pageHint", wrap=True))
        self.log_view = QTextEdit(); self.log_view.setReadOnly(True)
        lay.addWidget(self.log_view, 1)
        return f

    # ---------- 설정 ----------
    def _settings_page(self):
        f, lay = paper(margins=(28, 24, 28, 24), spacing=8)
        lay.addWidget(label("설정 항목이 없습니다", "pageTitle"))
        lay.addWidget(label("ROS2 토픽 이름과 경고 기준값은 실제 로봇을 연결한 뒤 여기서 정합니다.", "pageHint", wrap=True))
        lay.addStretch()
        return f

    # ---------- 제어 바 (비상정지는 항상 보이고, 잠금과 무관하게 눌린다) ----------
    def _control_bar(self):
        f = QFrame(); f.setObjectName("ctrlbar")
        lay = QHBoxLayout(f); lay.setContentsMargins(18, 12, 18, 12); lay.setSpacing(10)
        self.btn_lock = button("잠금 해제", name="lock", tip="제어 버튼을 쓰려면 먼저 잠금을 푸세요")
        self.btn_lock.setCheckable(True); self.btn_lock.toggled.connect(self._on_lock)
        self.btn_manual = button("수동", "seg", "segL"); self.btn_auto = button("자동", "seg", "segR")
        grp = QButtonGroup(self)
        for b, m in ((self.btn_manual, "MANUAL"), (self.btn_auto, "AUTO")):
            b.setCheckable(True); grp.addButton(b)
            b.clicked.connect(lambda _=False, mode=m: self._command(lambda: self.req_mode.emit(mode)))
        self.btn_servo = button("서보 켜기")
        self.btn_pause = button("일시정지", "warn")
        self.btn_resume = button("재개", "go")
        self.btn_stop = button("정지")
        self.btn_home = button("홈 위치로", "outline", tip="잠금을 풀고 대기 상태일 때 누를 수 있습니다")
        self.btn_estop = button("비상정지", "danger", "estop",
                                tip="소프트웨어 정지입니다. 물리 비상정지 스위치를 대신하지 않습니다")
        self.btn_servo.clicked.connect(lambda: self._command(self.req_servo.emit))
        self.btn_pause.clicked.connect(lambda: self._command(self.req_pause.emit))
        self.btn_resume.clicked.connect(lambda: self._command(self.req_resume.emit))
        self.btn_stop.clicked.connect(lambda: self._command(self.req_stop.emit))
        self.btn_home.clicked.connect(self._confirm_home)
        self.btn_estop.clicked.connect(self._estop_clicked)
        lay.addWidget(self.btn_lock); lay.addSpacing(8)
        lay.addWidget(self.btn_manual); lay.addWidget(self.btn_auto); lay.addSpacing(8)
        for b in (self.btn_servo, self.btn_pause, self.btn_resume, self.btn_stop):
            lay.addWidget(b)
        lay.addStretch(); lay.addWidget(self.btn_home); lay.addSpacing(8); lay.addWidget(self.btn_estop)
        return f

    # ================= 제어 동작 =================
    def _command(self, emit):
        self._relock_timer.start(RELOCK_S * 1000)       # 조작할 때마다 자동 잠금 시간을 늘린다
        emit()

    def _confirm(self, title, text, ok_text):
        box = QMessageBox(self)
        box.setWindowTitle(title); box.setText(text)
        go = box.addButton(ok_text, QMessageBox.AcceptRole)
        cancel = box.addButton("취소", QMessageBox.RejectRole)
        box.setDefaultButton(cancel)
        box.exec_()
        return box.clickedButton() is go

    def _confirm_home(self):
        if self._confirm("홈 위치로 이동", "로봇이 홈 위치로 움직입니다.\n주변에 사람이나 장애물이 없는지 확인하세요.", "이동"):
            self._command(lambda: self.req_home.emit(self.move_slider.value()))

    def _estop_clicked(self):
        self._jog_release()
        if self._state == "EMERGENCY_STOP":
            self.req_estop_reset.emit()
        else:
            self.req_estop.emit()

    def _on_lock(self, unlocked):
        self._locked = not unlocked
        self.btn_lock.setText("다시 잠그기" if unlocked else "잠금 해제")
        if unlocked:
            self._relock_timer.start(RELOCK_S * 1000)
            self.add_log("INFO", "제어 잠금 해제")
        else:
            self._relock_timer.stop()
            self._jog_release()
            self.add_log("INFO", "제어 잠김")
        self._update_controls()

    def _jog_press(self, kind, idx, direction):
        self._jogging = (kind, idx, direction)
        self._send_jog()
        self._jog_timer.start(JOG_REFRESH_MS)
        self._update_controls()

    def _send_jog(self):
        if self._jogging:
            self._relock_timer.start(RELOCK_S * 1000)
            kind, idx, d = self._jogging
            (self.req_jog if kind == "J" else self.req_jog_task).emit(idx, d, self.slider.value())

    def _jog_release(self):
        if self._jogging:
            self._jogging = None
            self._jog_timer.stop()
            self.req_jog_stop.emit()
            self._update_controls()

    def _mark_clean(self):
        self._dirty = False
        self._need_fill = True

    def _mark_dirty(self, _t=None):
        self._dirty = True

    def _auto_fill(self):
        """입력칸을 로봇의 현재 값으로 계속 맞춘다. 사용자가 고치기 시작하면 멈춘다."""
        if not self._need_fill or self._dirty or not self._last:
            return
        if self._move_sent_at is not None:
            # 이동을 보낸 직후에는 아직 옛 위치다. 움직였다가 멈추면(또는 3초 안에 안 움직이면) 채운다
            done = self._seen_moving and self._state == "STANDBY"
            if not done and time.monotonic() - self._move_sent_at < 3.0:
                return
            self._move_sent_at = None
        elif self._state not in ("STANDBY", "NO_DATA", "SAFE_OFF", "SAFE_OFF2"):
            return
        edits = self.edit_j + self.edit_t
        if any(ed.hasFocus() for ed in edits):
            return
        if self.cmb_move.currentIndex() == 1 and not any(self._last["tcp"][:3]):
            return                                      # TCP 값을 아직 못 받았다
        self._fill_current()

    def _fill_current(self):
        self._dirty = False
        self._need_fill = False
        if not self._last:
            return
        vals = self._last["joints"] if self.cmb_move.currentIndex() == 0 else self._last["tcp"][:3]
        for ed, v in zip(self.edit_j if self.cmb_move.currentIndex() == 0 else self.edit_t, vals):
            ed.setText(f"{v:.1f}")

    def _go_to(self):
        use_joint = self.cmb_move.currentIndex() == 0
        edits = self.edit_j if use_joint else self.edit_t
        try:
            vals = [float(e.text().replace(",", ".")) for e in edits]
        except ValueError:
            self.add_log("WARN", "입력칸에 숫자가 아닌 값이 있습니다")
            return
        if use_joint:
            for i, v in enumerate(vals):
                if abs(v) > JOINT_LIMITS[i]:
                    self.add_log("WARN", f"J{i + 1} 입력값이 가동 범위(±{JOINT_LIMITS[i]}°)를 벗어났습니다")
                    return
        pct = self.move_slider.value()
        self._dirty = False
        self._need_fill = True                  # 이동이 끝나 값이 안정되면 입력칸을 새 위치로 한 번 채운다
        self._move_sent_at, self._seen_moving = time.monotonic(), False
        if use_joint:
            self._command(lambda: self.req_move_joint.emit(vals, pct))
        else:
            self._command(lambda: self.req_move_linear.emit(vals[0], vals[1], vals[2], pct))

    def _update_controls(self):
        """잠금, 모드, 로봇 상태에 따라 누를 수 있는 버튼만 켠다. 비상정지는 항상 켜 둔다."""
        st = self._state
        ok = not self._locked and st not in (None, "NO_DATA")
        idle = st == "STANDBY"
        can_move = ok and idle and (self._mode == "AUTO" or not MOVE_REQUIRES_AUTO)
        self.btn_servo.setEnabled(ok and st in ("SAFE_OFF", "SAFE_OFF2", "SAFE_STOP", "SAFE_STOP2"))
        self.btn_pause.setEnabled(ok and st == "MOVING")
        self.btn_resume.setEnabled(ok and st == "PAUSED")
        self.btn_stop.setEnabled(ok and st in ("MOVING", "PAUSED"))
        self.btn_home.setEnabled(can_move)
        self.btn_goto.setEnabled(can_move)
        self._can_move_ui = can_move             # 슬라이더는 항상 끌 수 있고, 놓을 때 이동 가능 여부를 본다
        for b in (self.btn_manual, self.btn_auto):
            b.setEnabled(ok and st not in ("MOVING", "PAUSED"))
        jog_ok = ok and (self._mode == "MANUAL" or not JOG_REQUIRES_MANUAL) and (idle or self._jogging is not None)
        for b in self.jog_btns:
            b.setEnabled(jog_ok)
        self.slider.setEnabled(ok)
        self.move_slider.setEnabled(ok)
        active = st == "EMERGENCY_STOP"
        self.btn_estop.setText("비상정지 해제" if active else "비상정지")
        self.btn_estop.setProperty("active", "true" if active else "false")
        self.btn_estop.style().unpolish(self.btn_estop); self.btn_estop.style().polish(self.btn_estop)

    # ================= 로그 =================
    def add_log(self, level, msg, kind="event"):
        ts = datetime.now().strftime("%H:%M:%S")
        self._logs.append((ts, level, kind, msg))
        del self._logs[:-1000]
        tag = "› " if kind == "command" else ""
        lvl = "" if level == "INFO" else f"[{level}] "
        self.log_mini.appendPlainText(f"{ts}  {lvl}{tag}{msg}")
        if self._matches(level, kind):
            self.log_view.append(self._html(ts, level, kind, msg))
        if level == "ERROR" and not self._alarm_visible():
            self._alarm_unseen += 1
            self._update_nav_badge()

    def _matches(self, level, kind):
        f = self.cmb_filter.currentText()
        return f == "전체" or (f == "명령 이력" and kind == "command") or f == level

    def _html(self, ts, level, kind, msg):
        weight = "700" if level == "ERROR" else "400"
        tag = "› " if kind == "command" else ""
        return (f'<span style="color:{LOG_COLOR[level]};font-weight:{weight}">'
                f'{ts}&nbsp;&nbsp;{"" if level == "INFO" else "[" + level + "]&nbsp;"}{tag}{html.escape(msg)}</span>')

    def _render_log(self):
        self.log_view.clear()
        for ts, level, kind, msg in self._logs:
            if self._matches(level, kind):
                self.log_view.append(self._html(ts, level, kind, msg))

    def _on_page(self, row):
        self.pages.setCurrentIndex(row)
        if self._alarm_visible():
            self._alarm_unseen = 0
            self._update_nav_badge()

    def _update_nav_badge(self):
        item = self.menu.item(PAGE_ANALYSIS)
        n = self._alarm_unseen
        item.setText(f"분석  ({n})" if n else "분석")
        item.setForeground(QColor(RED) if n else QColor(MUTED))

    # ================= 워커 =================
    def _start_worker(self):
        self.worker_thread = QThread(self)
        self.worker = RobotWorker()
        self.worker.moveToThread(self.worker_thread)
        self.worker_thread.started.connect(self.worker.start_polling)
        self.worker_thread.finished.connect(self.worker.stop_polling)
        self.worker.data_received.connect(self._on_data)
        self.worker.connection_changed.connect(self._on_conn)
        self.worker.log.connect(lambda level, kind, msg: self.add_log(level, msg, kind))
        for sig, slot in ((self.req_pause, "pause"), (self.req_resume, "resume"), (self.req_stop, "stop"),
                          (self.req_servo, "servo_on"), (self.req_estop, "estop"),
                          (self.req_estop_reset, "reset_estop"), (self.req_mode, "set_mode"),
                          (self.req_home, "go_home"), (self.req_jog, "jog"),
                          (self.req_jog_task, "jog_task"), (self.req_jog_stop, "jog_stop"),
                          (self.req_move_joint, "move_joint"), (self.req_move_linear, "move_linear")):
            sig.connect(getattr(self.worker, slot))
        self.worker_thread.start()

    def _start_gripper(self):
        """RG2 상태를 읽기 전용으로 1초마다 읽는다 (별도 스레드, 로봇 제어 경로와 무관)."""
        self._grip_prev = None             # (연결, 잡음) 이전 값. 바뀔 때만 로그에 남긴다
        self.grip_thread = QThread(self)
        self.grip = GripperReader()
        self.grip.moveToThread(self.grip_thread)
        self.grip_thread.started.connect(self.grip.start)
        self.grip.reading.connect(self._on_gripper)
        self.grip_thread.start()

    def _on_gripper(self, r):
        ok, gripped = r["ok"], r["gripped"]
        gf, now = self._grip_flow, time.monotonic()
        if ok:
            gf["n"] += 1; gf["last"] = now
        else:
            gf["fail"] += 1
        self._update_flow([{"key": "gripper_modbus", "n": gf["n"], "fail": gf["fail"],
                            "hz": gf["n"] / max(now - gf["t0"], 1.0),
                            "age": None if gf["last"] is None else now - gf["last"]}])
        self._set_led(self.led_grip, self.t_grip, ok, "연결됨", "끊김")
        if ok:
            self.lbl_gw.setText(f"{r['width']:.1f} mm")
            text = "동작 중" if r["busy"] else ("물체 잡음" if gripped else "빈손")
            self.lbl_gs.setText(text)
            self.lbl_gs.setStyleSheet(f"color: {GREEN if gripped else INK}; font-weight: 700;")
        else:
            self.lbl_gw.setText("--"); self.lbl_gs.setText("--"); self.lbl_gs.setStyleSheet("")
        cur = (ok, gripped if ok else None)
        if cur != self._grip_prev:
            if self._grip_prev is None or cur[0] != self._grip_prev[0]:
                if ok:
                    self.add_log("INFO", "그리퍼(RG2) 연결됨")
                else:
                    self.add_log("WARN", f"그리퍼(RG2) 읽기 실패: {r['error']}")
            elif ok:
                self.add_log("INFO", "그리퍼: 물체를 잡음" if gripped else "그리퍼: 물체를 놓음")
            self._grip_prev = cur

    def _set_conn_style(self, ok):
        # 상단 띠 배경이 짙은 회색이라 대시보드보다 밝은 초록/빨강을 쓴다
        self.conn.setStyleSheet(f"color: {BAND_GREEN if ok else BAND_RED}; font-weight: 700;")

    def _on_conn(self, ok):
        self.conn.setText("● 연결됨" if ok else "연결 끊김")
        self._set_conn_style(ok)

    def _apply_state(self, key):
        """상태가 바뀔 때만 띠 색과 문구를 갈아 끼운다."""
        prev, self._state = self._state, key
        name, bg, fg = state_style(key)
        self.band.setStyleSheet(band_qss(bg, fg))
        self.lbl_state.setText(name)
        self.lbl_sub.setText(STATE_HINT.get(key, "M0609"))
        stale = key == "NO_DATA"
        self._on_conn(not stale)
        self.joint_panel.set_stale(stale)
        self.readout.setEnabled(not stale)
        self.status_panel.setEnabled(not stale)
        if stale:
            self._jog_release()
            for led, txt in ((self.led_ros, self.t_ros), (self.led_ctrl, self.t_ctrl), (self.led_grip, self.t_grip),
                             (self.led_estop, self.t_estop), (self.led_coll, self.t_coll)):
                led.set_color(OFF); txt.setText("--"); txt.setStyleSheet("")
        if prev is not None:
            level = "ERROR" if key in ALARM_STATES else ("WARN" if key == "PAUSED" else "INFO")
            self.add_log(level, f"상태: {name}")
        self._update_controls()

    def _set_led(self, led, txt, good, good_text, bad_text):
        led.set_color(GREEN if good else RED)
        txt.setText(good_text if good else bad_text)
        txt.setStyleSheet(f"color: {GREEN if good else RED}; font-weight: 700;")

    def _on_data(self, d):
        now = time.monotonic()
        self._last, self._last_rx = d, now
        key = "PAUSED" if d.get("paused") and d["state"] == "MOVING" else d["state"]
        if key != self._state:
            self._apply_state(key)
        if key == "MOVING":
            self._seen_moving = True
        self._auto_fill()

        mode = d.get("mode", "MANUAL")
        if mode != self._mode:
            self._mode = mode
            (self.btn_auto if mode == "AUTO" else self.btn_manual).setChecked(True)
            self._update_controls()
        self.lbl_mode.setText("자동" if mode == "AUTO" else "수동")

        # 충돌 감지: 새로 감지되는 순간 한 번만 알람으로 남긴다
        coll = bool(d.get("collision"))
        if coll and not self._collision:
            self.add_log("ERROR", "충돌 감지")
        self._collision = coll
        self.lbl_sub.setText("충돌 감지 · 잠금을 풀고 ‘서보 켜기’로 복구하세요" if coll and key.startswith("SAFE_STOP")
                             else STATE_HINT.get(key, "M0609"))

        # 대시보드
        self.joint_panel.set_values(d["joints"])
        for lbl, v in zip(self.lbl_tcp, d["tcp"]):
            lbl.setText(f"{v:+.1f}")
        self.lbl_speed.setText("--" if d["tcp_speed"] is None else f"{d['tcp_speed']:.0f} mm/s")
        self.lbl_ang.setText("--" if d["ang_speed"] is None else f"{d['ang_speed']:.1f} °/s")
        prog = d.get("progress")
        self.bar_progress.setValue(int(prog or 0))
        self.lbl_progress.setText("진행 중인 이동 없음" if prog is None
                                  else ("이동 완료" if prog >= 100 else f"이동 중 {prog:.0f}%"))

        # 제어 페이지의 현재값
        for lbl, v in zip(self.jog_vals, d["joints"]):
            lbl.setText(f"{v:+.1f}°")
        for lbl, v in zip(self.task_vals, d["tcp"][:3]):
            lbl.setText(f"{v:+.0f}")

        # 통신: 모두 컨트롤러와 실제로 주고받은 값이다 (상태 조회 왕복 시간, 조회 시간 초과 비율, 토픽 수신 횟수)
        lat, loss, hz = d.get("latency_ms"), d.get("loss_pct"), d.get("topic_hz")
        link = d.get("link", {})
        self._set_led(self.led_ros, self.t_ros, link.get("ros2"), "연결됨", "끊김")
        self._set_led(self.led_ctrl, self.t_ctrl, link.get("controller"), "연결됨", "끊김")
        self.t_lat.setText("--" if lat is None else f"{lat:.1f} ms")
        self.t_loss.setText("--" if loss is None else f"{loss:.1f} %")
        hz_txt = "-- Hz" if hz is None else f"{hz:.0f} Hz"
        self.lbl_rate.setText(hz_txt); self.t_hz.setText(hz_txt)

        self._update_flow(d.get("sources"))

        # 안전
        self._set_led(self.led_estop, self.t_estop, key != "EMERGENCY_STOP", "정상", "발동")
        self._set_led(self.led_coll, self.t_coll, not coll, "정상", "감지")

        # 그래프: 값이 있을 때만 그린다
        if d["force"] is not None:
            self.plot_force.push((sum(v * v for v in d["force"])) ** 0.5)
        if d.get("ext_torque") is not None:
            for i, v in enumerate(d["ext_torque"]):
                self.plot_ext.push(v, i)
        if d["tcp_speed"] is not None:
            self.plot_speed.push(d["tcp_speed"])
        if lat is not None:
            self.plot_lat.push(lat)

    def _on_tick(self):
        self.clock.setText(datetime.now().strftime("%H:%M:%S"))
        if (self._last_rx is not None and self._state != "NO_DATA"
                and time.monotonic() - self._last_rx > RX_TIMEOUT):
            self._apply_state("NO_DATA")

    def closeEvent(self, e):
        # 워커 스레드의 이벤트 루프가 살아 있을 때 정리 슬롯을 실행해 끝날 때까지 기다린다
        # (동작 정지 -> 노드 정리). 스레드를 먼저 끝내면 정지 명령이 나가지 않는다.
        if self.worker_thread.isRunning():
            QMetaObject.invokeMethod(self.worker, "shutdown", Qt.BlockingQueuedConnection)
        QMetaObject.invokeMethod(self.grip, "stop", Qt.BlockingQueuedConnection)
        self.grip_thread.quit(); self.grip_thread.wait(1500)
        self.worker_thread.quit()
        if not self.worker_thread.wait(2000):
            self.worker_thread.terminate()
            self.worker_thread.wait(500)
        super().closeEvent(e)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    # 터미널의 Ctrl+C / kill(SIGTERM) 도 창 닫기와 같은 정리 절차를 거치게 한다
    signal.signal(signal.SIGINT, lambda *_: win.close())
    signal.signal(signal.SIGTERM, lambda *_: win.close())
    _sig_timer = QTimer(); _sig_timer.start(200); _sig_timer.timeout.connect(lambda: None)  # 파이썬이 시그널을 처리할 틈
    sys.exit(app.exec_())
