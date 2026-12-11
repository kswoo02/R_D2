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
LATENCY_PLOT_MAX_MS = 50      # 지연 그래프 위쪽 끝 [ms]

# RG2 그리퍼 (Compute Box, 읽기 전용 모니터). labter/key_move.py 와 같은 값
RG_IP, RG_PORT, RG_UNIT = "192.168.1.1", 502, 65
RG_POLL_MS = 1000         # 그리퍼 상태를 읽는 주기 [ms]
