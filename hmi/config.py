"""화면과 워커가 함께 쓰는 상수."""

# 관절 가동 범위 [deg]. 제품 사양서로 확인해서 맞출 것 (J3만 좁다고 알려져 있음).
JOINT_LIMITS = [360, 360, 150, 360, 360, 360]
# 홈 자세 [deg]. 두산 기본 홈 자세로 알려진 값이며, 현장 기준으로 확인할 것.
HOME_POSE = [0, 0, 90, 0, 90, 0]

RX_TIMEOUT = 1.0          # 이 시간(초) 동안 데이터가 없으면 '수신 끊김'

JOG_SPEED_MIN, JOG_SPEED_MAX, JOG_SPEED_DEFAULT = 5, 50, 10   # 조그 속도 [%]
JOG_REFRESH_MS = 200      # 버튼을 누르는 동안 이 주기로 조그 명령을 다시 보낸다
JOG_DEADMAN_S = 0.6       # 이 시간 동안 조그 명령이 없으면 워커가 스스로 멈춘다
RELOCK_S = 60             # 제어 잠금 해제 후 이 시간(초)이 지나면 다시 잠금

MOVE_SPEED_MIN, MOVE_SPEED_MAX, MOVE_SPEED_DEFAULT = 5, 50, 20  # 목표 이동 속도 [%]

# 모드 규칙 (실제 컨트롤러 동작과 다르면 여기서 끈다)
JOG_REQUIRES_MANUAL = False   # True 면 조그는 수동 모드에서만 (False: 모드와 무관하게 시도)
MOVE_REQUIRES_AUTO = False    # True 면 홈/목표 이동은 자동 모드에서만 (False: 모드와 무관하게 시도)

FORCE_PLOT_MAX_N = 120        # 외력 그래프 위쪽 끝 [N]
LATENCY_PLOT_MAX_MS = 200     # 지연 그래프 위쪽 끝 [ms]

# RG2 그리퍼 (Compute Box, 읽기 전용 모니터). labter/key_move.py 와 같은 값
RG_IP, RG_PORT, RG_UNIT = "192.168.1.1", 502, 65
RG_POLL_MS = 1000         # 그리퍼 상태를 읽는 주기 [ms]

# 통신 상태 화면의 "데이터 흐름" 표: (키, 종류, 이름, 화면에서 쓰는 곳). 키는 ros_worker 의 수신 기록 이름과 같다.
SOURCES = [
    ("joint_states",         "토픽",   "/dsr01/joint_states",                   "연결 표시, 수신 주기"),
    ("gripper_modbus",       "Modbus", "RG2 Compute Box (읽기 전용)",           "그리퍼 표시등, 폭·잡음 상태"),
    ("gripper_joint_states", "토픽",   "/dsr01/gripper_joint_states",           "(화면에서 안 씀, 수신 확인용)"),
    ("onrobot_joint_states", "토픽",   "/onrobot_joint_states",                 "(화면에서 안 씀, 수신 확인용)"),
    ("error",                "토픽",   "/dsr01/error",                          "알람·로그 (컨트롤러 오류)"),
    ("robot_disconnection",  "토픽",   "/dsr01/robot_disconnection",            "알람·로그 (로봇 연결 끊김)"),
    ("labter_run",           "토픽",   "/labter/run",                           "(화면에서 안 씀, labter 실행 신호 확인용)"),
    ("state",                "서비스", "system/get_robot_state",                "로봇 상태, 지연, 손실률"),
    ("get_mode",             "서비스", "system/get_robot_mode",                 "수동/자동 모드"),
    ("posj",                 "서비스", "aux_control/get_current_posj",          "관절각, 각속도"),
    ("posx",                 "서비스", "aux_control/get_current_posx",          "TCP 위치, 선속도"),
    ("force",                "서비스", "aux_control/get_tool_force",            "TCP 외력"),
    ("ext_torque",           "서비스", "aux_control/get_external_torque",       "관절 외부 토크 그래프"),
    ("joint_torque",         "서비스", "aux_control/get_joint_torque",          "(화면에서 안 씀, 값만 수신)"),
]
SOURCE_NAMES = [s[0] for s in SOURCES if s[0] != "gripper_modbus"]   # 워커가 세는 것. Modbus 는 main.py 가 센다
