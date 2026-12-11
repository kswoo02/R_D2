"""색, 상태 표, Qt 스타일시트."""

# 판넬 회색 / 종이 / 잉크 / 구분선 / 보조 글자
PANEL, PAPER, INK, RULE, MUTED = "#D8DAD4", "#ECEDE8", "#1C2024", "#A7AAA2", "#5E645F"
GRAY, GREEN, AMBER, RED = "#4B5158", "#1E7F4F", "#D9A400", "#B3261E"
LIGHT = "#F1F2EE"

# 로봇 상태 -> (한글, 띠 배경, 띠 글자)
STATES = {
    "INITIALIZING":   ("초기화 중", GRAY, LIGHT),
    "STANDBY":        ("대기", GRAY, LIGHT),
    "MOVING":         ("동작 중", GREEN, "#FFFFFF"),
    "SAFE_OFF":       ("서보 꺼짐", GRAY, LIGHT),
    "SAFE_OFF2":      ("서보 꺼짐", GRAY, LIGHT),
    "TEACHING":       ("티칭", AMBER, INK),
    "SAFE_STOP":      ("보호 정지", AMBER, INK),
    "SAFE_STOP2":     ("보호 정지", AMBER, INK),
    "EMERGENCY_STOP": ("비상정지", RED, "#FFFFFF"),
    "HOMMING":        ("홈 이동 중", GREEN, "#FFFFFF"),
    "RECOVERY":       ("복구 중", AMBER, INK),
    "NOT_READY":      ("준비 안 됨", GRAY, LIGHT),
    "PAUSED":         ("일시정지", AMBER, INK),
    "NO_DATA":        ("수신 끊김", "#2B2F34", LIGHT),
}
# 알람으로 취급하는 상태 (로그에 ERROR 로 남긴다)
ALARM_STATES = {"EMERGENCY_STOP", "SAFE_STOP", "SAFE_STOP2", "NO_DATA"}

# 상태 띠 아래 줄: 무슨 일인지, 무엇을 하면 되는지
STATE_HINT = {
    "EMERGENCY_STOP": "비상정지 발동 · 원인을 없앤 뒤 ‘비상정지 해제’를 누르세요",
    "SAFE_STOP": "보호 정지 · 잠금을 풀고 ‘서보 켜기’로 복구하세요",
    "SAFE_STOP2": "보호 정지 · 잠금을 풀고 ‘서보 켜기’로 복구하세요",
    "SAFE_OFF": "서보 꺼짐 · 잠금을 풀고 ‘서보 켜기’를 누르세요",
    "SAFE_OFF2": "서보 꺼짐 · 잠금을 풀고 ‘서보 켜기’를 누르세요",
    "NO_DATA": "M0609 데이터가 오지 않습니다 · ROS2 연결을 확인하세요",
}


def state_style(key):
    return STATES.get(key, (key, GRAY, LIGHT))


def band_qss(bg, fg):
    """상태 띠 전체를 상태색으로 칠한다."""
    return f"#band {{ background: {bg}; }} #band QLabel {{ color: {fg}; }}"


STYLE = f"""
* {{ font-family: "Noto Sans CJK KR"; }}
QMainWindow, QWidget {{ background: {PANEL}; color: {INK}; font-size: 14px; }}
QLabel {{ background: transparent; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollArea > QWidget > QWidget {{ background: transparent; }}
QToolTip {{ background: {INK}; color: white; border: none; padding: 4px 8px; }}

#bandState {{ font-size: 36px; font-weight: 900; }}
#bandSub   {{ font-size: 14px; }}
#clock, #value {{ font-family: "DejaVu Sans Mono"; font-weight: 700; }}
#clock {{ font-size: 15px; }}
#value {{ font-size: 19px; }}
#value:disabled {{ color: #8A8F88; }}
#cap {{ color: {MUTED}; font-size: 13px; }}
#head {{ font-size: 13px; font-weight: 700; }}

#nav {{ background: transparent; border: none; outline: none; min-width: 140px; max-width: 140px; }}
#nav::item {{ padding: 14px 14px; border-left: 4px solid transparent; color: {MUTED}; }}
#nav::item:hover {{ color: {INK}; }}
#nav::item:selected {{ border-left: 4px solid {INK}; background: {PAPER}; color: {INK}; font-weight: 700; }}

#paper {{ background: {PAPER}; border: 1px solid {RULE}; border-radius: 3px; }}
#rule  {{ background: #C4C7BF; }}
#pageTitle {{ font-size: 20px; font-weight: 700; }}
#pageHint  {{ color: {MUTED}; font-size: 14px; }}

#ctrlbar {{ background: #C9CBC4; border-top: 1px solid {RULE}; }}

QPushButton {{ border: none; border-radius: 4px; padding: 0 22px; min-height: 52px;
               font-size: 15px; font-weight: 700; background: #3A3F45; color: white; }}
QPushButton:pressed {{ background: #23272B; }}
QPushButton[kind="warn"] {{ background: {AMBER}; color: {INK}; }}
QPushButton[kind="go"] {{ background: {GREEN}; }}
QPushButton[kind="outline"] {{ background: transparent; color: {INK}; border: 2px solid {INK}; }}
QPushButton[kind="danger"] {{ background: {RED}; border: 3px solid {INK}; font-size: 17px;
                              padding: 0 28px; min-height: 58px; }}
QPushButton[kind="danger"]:pressed {{ background: #8F1D17; }}
QPushButton[kind="danger"][active="true"] {{ background: white; color: {RED}; border: 3px solid {RED}; }}
QPushButton[kind="seg"] {{ background: transparent; color: {INK}; border: 2px solid {INK};
                           border-radius: 0; padding: 0 20px; }}
QPushButton[kind="seg"]:checked {{ background: {INK}; color: white; }}
#segL {{ border-top-left-radius: 4px; border-bottom-left-radius: 4px; }}
#segR {{ border-top-right-radius: 4px; border-bottom-right-radius: 4px; border-left-width: 0; }}
#lock:checked {{ background: {AMBER}; color: {INK}; }}
#jog {{ min-width: 70px; min-height: 42px; font-size: 20px; padding: 0 10px; }}
#jog:pressed {{ background: {GREEN}; }}
QPushButton:disabled {{ background: #BFC2BA; color: #8A8F88; border-color: #BFC2BA; }}
QPushButton[kind="seg"]:disabled {{ background: transparent; color: #8A8F88; border-color: #A3A79F; }}
QPushButton[kind="seg"]:checked:disabled {{ background: #8A8F88; color: {PANEL}; }}

QSlider::groove:horizontal {{ height: 6px; background: #C4C7BF; border-radius: 3px; }}
QSlider::sub-page:horizontal {{ background: {INK}; border-radius: 3px; }}
QSlider::handle:horizontal {{ width: 24px; height: 24px; margin: -9px 0; background: {INK}; border-radius: 12px; }}
QSlider::handle:horizontal:disabled {{ background: #8A8F88; }}
QSlider::sub-page:horizontal:disabled {{ background: #A3A79F; }}

QProgressBar {{ border: none; border-radius: 6px; background: #D3D5CE; max-height: 12px; min-height: 12px; }}
QProgressBar::chunk {{ background: {INK}; border-radius: 6px; }}

QLineEdit, QComboBox {{ background: {PAPER}; border: 1px solid {RULE}; border-radius: 3px; padding: 7px 10px;
                        font-family: "DejaVu Sans Mono"; font-size: 15px; selection-background-color: {INK}; }}
QLineEdit:focus, QComboBox:focus {{ border: 2px solid {INK}; padding: 6px 9px; }}
QLineEdit:disabled, QComboBox:disabled {{ color: #8A8F88; background: #E1E2DC; }}
QComboBox {{ font-family: "Noto Sans CJK KR"; font-size: 14px; min-width: 120px; }}
QComboBox QAbstractItemView {{ background: {PAPER}; border: 1px solid {RULE}; selection-background-color: {INK};
                               selection-color: white; outline: none; }}

QPlainTextEdit, QTextEdit {{ background: {PAPER}; border: 1px solid {RULE}; border-radius: 3px; padding: 4px 8px;
                  font-family: "DejaVu Sans Mono"; font-size: 12px; color: #3A3F45; }}
"""
