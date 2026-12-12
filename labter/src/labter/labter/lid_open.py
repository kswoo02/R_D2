# ============================================================
# lid_open: 뚜껑을 왼쪽으로 돌려 열기 -> 뚜껑 내려놓기 -> 통으로 돌아가 옆에서 잡기 -> 위로 올리기
#           (통을 잡은 채 끝남)
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
# !! 통이 헛돌지 않게 잡아 주되, 위로는 빠지는 받침이어야 함 (마지막에 통을 들어 올림) !!
#
# [준비] 터미널 1 (key_move 는 Q 로 끄고 할 것)
#   unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
#   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
#   source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
#   sodreal        (가상 로봇은 sodvir, 이때 그리퍼는 움직이지 않음)
#
#   (디스커버리 서버를 쓰는 설정으로 sodreal 을 켰다면 터미널 2 도 그 설정과 똑같이 할 것. 다르면 "기다리는 중" 만 나옴)
#
# [실행] 터미널 2 (위의 unset, export, source 세 줄을 먼저 입력)
#   ros2 run labter lid_open         동작마다 Enter 를 눌러야 진행 (처음에는 이걸로)
#   ros2 run labter lid_open auto    처음에 Enter 한 번만 누르고 끝까지 진행
#   뒤에 번호를 붙이면 그 자리의 뚜껑 (lid_open 2, lid_open 2 auto). 안 붙이면 1번
# [놓는 곳만] 뚜껑 놓는 위치로 가기만 함. 그리퍼는 건드리지 않음. 실제 로봇에서도 되고, 동작마다 Enter
#   ros2 run labter lid_open go=place
# [뚜껑 다시 잡기] 놓아 둔 뚜껑을 같은 자리에서 잡아 들고 물러남 (뚜껑을 잡은 채 끝남)
#   ros2 run labter lid_open go=pick
# [뚜껑 닫기] 놓아 둔 뚜껑을 잡아 통 위로 가져가 내려놓고, 순응제어로 살짝 누르면서
#              왼쪽으로 돌려 나사산이 맞는 곳을 찾고(뚜껑이 툭 내려앉음) 오른쪽으로 돌려 잠근 뒤
#              그리퍼를 열고 위로 올라감. 덜 잠긴 것 같으면 놓기 전에 물어봄
#   ros2 run labter lid_open go=close    이미 뚜껑을 잡고 있으면 잡는 동작은 건너뜀
# [한 번에] 뚜껑 열기 -> 내려놓기 -> 다시 잡기 -> 닫고 잠그기 -> 그리퍼 열고 위로 (통은 잡지 않음)
#   ros2 run labter lid_open go=all      뒤에 auto 를 붙이면 처음 Enter 한 번만
# [속도] speed=1 이 기본, speed=1.5, speed=2 처럼 배율로 올림 (0.3 ~ 3). 뚜껑/통에 닿는 동작은 최대 1.5배까지만
#   ros2 run labter lid_open 1 speed=1.5
# [일부만] 가상 로봇(sodvir)에서만 됨. 고른 단계의 시작 자세로 바로 간 뒤 그 단계만 실행
#   ros2 run labter lid_open step=7          7번 단계만
#   ros2 run labter lid_open step=5-8 auto   5~8번 단계를 이어서
#   뚜껑 열기     1 시작좌표  2 벌리기  3 물러난 위쪽  4 뚜껑 위  5 내려가기  6 잡기  7 돌리기  8 올리기
#   내려놓기      9 뒤로 물러나기  10 놓을 자리 쪽으로  11 놓을 자리 위  12 내려놓기  13 놓기
#                14 빈손으로 올라와 물러나기  15 그리퍼 다 벌리기
#   통 잡기      16 시작좌표  17 통 위로 이동  18 그리퍼 벌리기  19 내려가기  20 통 잡기  21 위로 들기
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 것은 놓지 않음)
# [기록] 실행할 때마다 화면 내용이 ~/ws_cobot_pjt/R_D2/labter/run_logs 에 저장됨 (파일 이름 끝: 완료 / 중단 / 오류, 전체 목록은 all_runs.log)
# [끝난 뒤] 통을 손으로 받치고 key_move 의 H 로 놓기. 놓기 전에는 다시 실행되지 않음
# ============================================================
import contextlib
import math
import re
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

# 로봇 설정(DR_init), 그리퍼, 정지 명령은 slot_move 것을 그대로 씀
from labter import collision
from labter.key_move import ELBOW_MAX, ELBOW_MIN, KeyMove, posx_to_tf
from labter.run_log import Log, phase
from labter.slot_move import GRIP_FORCE as BODY_FORCE
from labter.slot_move import OPEN_FORCE, ROBOT_ID, START_J, TCP, TOOL, Gripper, stop_robot

# --- 뚜껑 자리 (key_move 에서 딴 "내려와서 잡는 곳" 의 좌표와 관절값) ---
# 다른 뚜껑은 여기에 번호와 잡는 곳만 추가하면 됨. 위에서 대기하는 곳은 WAIT_UP 으로 자동 계산
LIDS = {
    1: ([576.73, -219.56, 204.26, 45.79, 179.56, -112.06],
        [-21.73, 38.80, 39.01, 180.24, -102.02, 0.71]),
}
WAIT_UP = 60.0         # 대기 높이: 잡는 곳에서 이만큼 위 (mm). 모든 자리 공통

# --- 뚜껑 내려놓는 곳 (key_move 에서 딴 값). 놓은 뚜껑을 다시 잡을 때(go=pick)도 같은 곳을 씀 ---
PLACE_X = [723.25, -71.21, 20.44, 122.66, -177.32, -51.45]
PLACE_J = [-5.23, 58.48, 31.34, -2.37, 88.54, -179.18]
PLACE_UP = 55.0        # 놓을 자리 바로 위 (mm). 팔이 다 펴지는 곳이라 70 이 한계
PLACE_BACK, PLACE_HIGH = 200.0, 225.0   # 놓을 자리로 비스듬히 들어가기 시작하는 곳: 로봇 쪽, 위로 (mm)
PLACE_GAP = 15.0       # 뚜껑을 놓을 때 잡은 폭보다 더 벌리는 양 (mm)

# --- 뚜껑 닫는 곳 (key_move 에서 딴 값): 통 위 / 내려가서 돌리기 시작하는 곳 ---
CLOSE_UP_X = [574.18, -218.87, 244.83, 123.78, -177.26, -50.32]
CLOSE_UP_J = [-20.68, 38.04, 33.45, -1.86, 106.28, -195.14]
CLOSE_X = [573.88, -218.76, 214.69, 124.22, -177.23, -49.86]
CLOSE_J = [-20.70, 36.12, 41.58, -1.81, 100.04, -194.93]
CLOSE_TURN = 390.0     # 오른쪽으로 돌리는 최대 각도 (deg). 그 전에 다 잠기면 멈춤
CLOSED_Z = 3.0         # 열기 전에 잡았던 높이보다 이만큼(mm) 안으로 내려와야 닫힌 것으로 봄
STALL_TURN, STALL_MM = 60.0, 0.3   # 이 각도를 도는 동안 이만큼(mm)도 안 내려가면 더 잠기지 않는 것으로 봄
TAP_WIDTH = 10.0       # 윗부분을 누를 때 손가락 폭 (mm). 0 으로 오므리면 손가락끼리 부딪혀 충돌 알람이 남
TAP_N, TAP_LOW = 15.0, 5.0   # 누르는 힘 (N). 25 에서는 충돌 알람이 났음 / 잡는 높이보다 이만큼 위(mm)까지 내려가도 안 닿으면 뚜껑이 없는 것
TAP_VEL, TAP_UP = 10.0, 8.0  # 누르러 내려가는 속도 (mm/s). 20 에서는 충돌 알람이 났음 / 누르고 다시 올라오는 높이 (mm)
TAP_R, TAP_POINTS = 10.0, 6  # 가운데를 누른 뒤, 이 반지름(mm)의 작은 원을 따라 이만큼 나눠 누름 (뚜껑 반지름은 29 쯤)
CLOSE_GRIP = 40.0      # 닫을 뚜껑을 잡는 힘 (N, RG2 최대 40). 약하면 누르며 돌릴 때 손가락이 뚜껑을 타고 미끄러져 내려감
TIGHT_NM = 1.5         # 돌리는 힘이 이만큼(Nm) 늘면 다 잠긴 것으로 보고 멈춤 (헛돌 때 0.4 Nm 나왔음)
PRESS_N = 10.0         # 돌리는 동안 아래로 누르는 힘 (N). 나사산이 안 물리면 조금씩 올림
CLOSE_STIFF = [1500.0, 1500.0, 3000.0, 200.0, 200.0, 100.0]   # 순응제어 강성 (N/m, Nm/rad). X, Y 가 무르면 뚜껑이 통에 맞춰짐
DROP_MAX, RISE_MAX = 20.0, 10.0   # 누르며 돌리는 동안 이보다 내려가거나 올라가면 오류로 멈춤 (mm)
POLL = 0.1             # 돌리는 동안 힘을 읽는 간격 (s). 너무 빠르면 dsr_controller2 가 막힐 수 있음

# --- 통 잡는 곳 (key_move 에서 딴 값): 번호별 (통 위 좌표, 관절값, 잡는 좌표, 관절값) ---
# 그리퍼를 옆으로 눕힌 채 통 위에서 바로 내려가 잡음. 없는 번호는 뚜껑 내려놓기(15번)까지만 함
# 관절값은 딴 값과 손끝 자세는 같고 손목만 반대로 꺾은 것 (J4 - 180, J5 부호 반대, J6 - 180).
# 딴 값(J4 = 312) 그대로면 시작좌표에서 갈 때 그리퍼가 통 옆을 스칠 수 있음
# 1번 X 는 딴 값(577)에서 잘 안 잡혀 570.68 로 바꿈. 관절값도 그 X 에 맞게 계산한 것
BODIES = {
    1: ([570.68, -225.02, 268.11, 177.85, -89.70, -90.31],
        [-42.58, 10.46, 127.07, 131.26, 59.15, -59.86],
        [570.68, -225.13, 100.93, 177.85, -89.70, -90.31],
        [-42.62, 37.57, 130.96, 139.18, 81.44, -82.98]),
}
BODY_HIGH = 45.0       # 눕힌 그리퍼로 통 위에 갈 때는 딴 "통 위" 보다 이만큼 더 높게 간 뒤 내려옴 (mm)

# --- 바꿔 쓰는 값 ---
TURN = 360.0           # 푸는 각도 (deg). 덜 풀리면 늘리고, 일찍 풀리면 줄임
PITCH = 3.0            # 열면서 한 바퀴에 팔이 스스로 올라가는 높이 (mm). 나머지는 뚜껑이 팔을 밀어 올림 (실제로는 7.3 mm 올라옴).
                       # 7.3 으로 올렸을 때 통이 옆으로 밀려 멈춘 적이 있어 3 으로 되돌림
GRIP_FORCE = 25.0      # 뚜껑 잡는 힘 (N, RG2 최대 40). 미끄러지면 올리고, 찌그러지거나 밀려나면 내림
# 잡아서 열 때까지 쓰는 순응제어 강성 (N/m, Nm/rad). X, Y 가 무르면 통을 미는 대신 팔이 뚜껑을 따라감
OPEN_STIFF = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
SHIFT_MAX = 8.0        # 잡거나 열면서 팔이 옆으로 이보다 밀리면 오류로 멈춤 (mm)
# 잘 열릴 때는 0.5 Nm, 3 N, 옆으로 1.8 mm 였음. 이보다 커지면 어긋난 것으로 보고, 제자리로 되돌려 놓았다가 다시 잡고 돌림
OPEN_NM, OPEN_N, OPEN_SIDE = 3.0, 12.0, 5.0    # 돌리는 힘(Nm), 미는 힘(N), 옆으로 밀린 거리(mm)
OPEN_TRY = 3           # 열기를 다시 해 보는 것까지 합친 최대 횟수
BACK_N, BACK_SIDE = 40.0, 15.0   # 제자리로 되돌리는 중에 이보다 커지면 바로 오류로 멈춤 (N, mm)
LID_CLOSE = 50.0       # 뚜껑을 잡을 때 이 폭(mm)까지만 오므림 (뚜껑은 58 쯤). 뚜껑이 없을 때 손가락끼리 맞닿아 충돌 알람이 나는 것을 막음
GRIP_TRY = 3           # 뚜껑이 안 잡히면 벌렸다 다시 잡아 보는 최대 횟수
HOLD_CHECK, HOLD_GAP = 2.0, 3.0  # 여는 동안 이 간격(s)마다 잘 잡고 있는지 봄. 폭이 잡았을 때와 이만큼(mm) 다르면 놓친 것
# 뚜껑을 든 채 내려갈 때(놓을 자리, 통 위)는 순응제어로 천천히 내려가다가, 무언가에 닿으면 충돌 알람이 나기 전에 멈춤
DOWN_STIFF = [1000.0, 1000.0, 1000.0, 200.0, 200.0, 200.0]
DOWN_VEL, DOWN_N, DOWN_GAP = 10.0, 10.0, 6.0   # 속도(mm/s), 닿은 것으로 보는 힘(N), 목표까지 이만큼(mm) 안에서 닿으면 정상
OPEN_WIDTH = 110.0     # 잡기 전에 벌리는 폭 (110 = RG2 최대)
TURN_VEL = 20          # 돌리는 속도 (deg/s)
VIA_BACK, VIA_UP = 150.0, 50.0   # 뚜껑 위로 가기 전에 거치는 곳: 로봇 쪽으로 이만큼, 위로 이만큼 (mm)
VEL_J, ACC_J = 20, 20  # 관절 이동 (deg/s)
FAST, SLOW = 60, 20    # 직선 이동 (mm/s). SLOW 는 내려가고 올라올 때
SPEED_MAX, SLOW_MAX = 3.0, 1.5   # speed= 배율의 최대값: 빈 공간 이동 / 닿는 동작(SLOW, TURN_VEL)
J3_MAX = 133.0         # J3 이 이보다 접히는 자리는 거부 (실제 로봇은 약 135 에서 안 움직임)
J6_MIN = -340.0        # J6 이 이보다 더 돌아가는 TURN 은 거부 (로봇 한계 -360)
SIM_TCP = [0.0, 0.0, 207.24, 0.0, 0.0, 0.0]   # 가상 로봇에만 등록하는 TCP (길이는 딴 좌표에서 역산한 값)
MAX_GAP = 5.0          # 딴 좌표와 관절값 계산의 허용 차이 (mm). 실제 로봇은 보정값 때문에 2~3 mm 다름
SAFE_Z = 500.0         # 그리퍼가 누워 있을 때, 시작좌표로 가기 전에 똑바로 올라가는 높이 (mm). 이보다 낮으면 통을 칠 수 있음
UPRIGHT = 150.0        # 자세 B 의 크기가 이보다 작으면 그리퍼가 누운 것으로 봄 (180 = 똑바로 아래, 통을 옆에서 잡을 때 90). 손으로 옮기면 10도쯤 기울 수 있음
NEAR = 200.0           # 시작할 때 뚜껑에서 이 거리(mm) 안이면 먼저 위로 빠짐


def same_pose(j):
    """J4 가 180 근처면, 손끝 자세는 같고 손목만 반대로 꺾인 관절값으로 바꿈.
    딴 값(J4=180)대로 가면 시작좌표(J4=0)에서 손목이 반 바퀴 뒤집히며 그리퍼가 크게 휘둘러짐.
    이 값은 J4=0 근처라 그럴 일이 없고, J6 이 +180 에서 시작해 왼쪽(-)으로 돌릴 여유도 생김"""
    if abs(j[3]) <= 90:
        return list(j)
    turn = math.copysign(180.0, j[3])
    j6 = j[5] + (180.0 if j[5] < 90.0 else -180.0)
    return [j[0], j[1], j[2], j[3] - turn, -j[4], j6]


def add_sim_tcp(node):
    """가상 로봇은 켤 때마다 비어 있으므로 툴과 TCP 를 등록함. 실제 로봇에는 절대 쓰지 않음"""
    from dsr_msgs2.srv import ConfigCreateTcp, ConfigCreateTool
    for srv, name, req in (
            (ConfigCreateTcp, "tcp/config_create_tcp", ConfigCreateTcp.Request(name=TCP, pos=SIM_TCP)),
            (ConfigCreateTool, "tool/config_create_tool",
             ConfigCreateTool.Request(name=TOOL, weight=1.0, cog=[0.0, 0.0, 50.0], inertia=[0.0] * 6))):
        cli = node.create_client(srv, "dsr_controller2/" + name)
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"가상 로봇에 {name} 서비스가 없음")
        # 이미 등록돼 있으면 실패로 나오는데 그래도 됨. 값이 다르면 뒤의 좌표 확인에서 걸림
        rclpy.spin_until_future_complete(node, cli.call_async(req), timeout_sec=5.0)


def run(node, lid, auto, part, speed, go):
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_state, dr._ros2_set_current_tool, dr._ros2_set_current_tcp,
              dr._ros2_movej, dr._ros2_movel, dr._ros2_ikin, dr._ros2_check_motion):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    if dr.get_robot_state() != 1:
        raise RuntimeError("로봇이 대기 상태가 아님: 펜던트 확인")
    system = dr.get_robot_system()
    if system not in (0, 1):
        raise RuntimeError("실제 로봇인지 가상 로봇인지 확인하지 못함")
    real = system == 0
    if real and part:
        raise RuntimeError("step= 은 가상 로봇(sodvir)에서만 됨")

    # 이미 무언가를 잡고 있으면 그리퍼를 벌릴 때 떨어뜨리므로 시작하지 않음
    rg = Gripper()
    holding = bool(real and rg.status() & rg.GRIPPED and rg.width() > 10.0)     # 10 아래면 빈손으로 맞닿은 것
    if holding and go == "close":
        # 옆으로 누워 있으면 뚜껑이 아니라 통을 잡은 것
        if abs(float(dr.get_current_posx(dr.DR_BASE)[0][4])) < 150:
            raise RuntimeError("그리퍼가 누운 채 무언가를 잡고 있음 (통?): key_move 의 H 로 놓고 다시 실행")
    elif holding and go != "place":
        raise RuntimeError("그리퍼가 무언가를 잡고 있음: key_move 의 H 로 놓고 다시 실행")

    # 툴/TCP 는 수동 모드(0)에서만 설정됨
    dr.set_robot_mode(0)
    if not real:
        add_sim_tcp(node)
    ok = dr.set_tool(TOOL) == 0
    ok = dr.set_tcp(TCP) == 0 and ok
    ok = dr.set_robot_mode(1) == 0 and ok
    if not ok:
        raise RuntimeError("툴/TCP/자동 모드 설정 실패")

    # 관절값과 좌표가 서로 맞는지 확인 (TCP 가 다르면 여기서 걸림)
    grip_x, grip_j = LIDS[lid][0], same_pose(LIDS[lid][1])
    f = dr.fkin(posj(grip_j), dr.DR_BASE)
    gap = max(abs(f[i] - grip_x[i]) for i in range(3))
    pairs = [(PLACE_J, PLACE_X), (CLOSE_UP_J, CLOSE_UP_X), (CLOSE_J, CLOSE_X)]
    if lid in BODIES:
        body_top, body_top_j, body, body_j = BODIES[lid]
        pairs += [(body_top_j, body_top), (body_j, body)]
    for j, x in pairs:
        f = dr.fkin(posj(j), dr.DR_BASE)
        gap = max([gap] + [abs(f[i] - x[i]) for i in range(3)])
    print(f"{lid}번 좌표와 관절값 차이 {gap:.1f} mm (허용 {MAX_GAP:g})", flush=True)
    if gap > MAX_GAP:
        raise RuntimeError(f"{lid}번 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")

    def solve(x, near, limit, what):
        """좌표 x 의 관절값. near 와 같은 팔 모양으로 풀고, limit(deg) 보다 다르면 오류"""
        sol = dr.get_solution_space(posj(near))
        q = [float(v) for v in dr.ikin(posx(x), int(sol), dr.DR_BASE)]
        q = [v + 360.0 * round((n - v) / 360.0) for v, n in zip(q, near)]
        if max(abs(v - n) for v, n in zip(q, near)) > limit:
            raise RuntimeError(f"{what}의 관절값이 이상함: {q}")
        if abs(q[2]) > J3_MAX:
            raise RuntimeError(f"{what}: 로봇에 너무 가까워 팔이 다 접힘 (J3 {q[2]:.0f}도)")
        return q

    # 대기하는 곳: 잡는 곳 바로 위. 팔이 다 펴져서 못 가는 자리면 여기서 오류가 남
    above_x = grip_x[:2] + [grip_x[2] + WAIT_UP] + grip_x[3:]
    above_j = solve(above_x, grip_j, 60, "대기하는 곳")

    # 거치는 곳: 뚜껑 위에서 로봇 쪽으로 물러난 높은 곳. 시작좌표가 뚜껑 위보다 낮아서 여기를 거쳐 감
    r = math.hypot(above_x[0], above_x[1])
    via_x = [above_x[0] * (1 - VIA_BACK / r), above_x[1] * (1 - VIA_BACK / r), above_x[2] + VIA_UP] + above_x[3:]
    via_j = solve(via_x, above_j, 60, "거치는 곳")

    # 돌리기: J6 만 왼쪽(위에서 볼 때 반시계, J6 -)으로 돌리고, 나사산만큼만 나머지 관절로 같이 올라감
    # 직선 이동(movel)은 180도 넘게 돌릴 수 없어서 관절 이동으로 함
    rise = PITCH * TURN / 360.0
    if TURN <= 0 or not 0 <= rise <= 20:
        raise RuntimeError(f"TURN={TURN:g}, PITCH={PITCH:g} 는 쓸 수 없음")
    def turned(j, turn=-TURN):
        """관절값 j 에서 J6 만 turn 도 돌리고 (- 왼쪽으로 풀기, + 오른쪽으로 잠그기) 나사산만큼 오르내린 관절값.
        좌표가 아니라 관절값에서 계산해야, 위의 보정값 차이만큼 뚜껑을 옆으로 미는 일이 없음"""
        x = [float(v) for v in dr.fkin(posj(j), dr.DR_BASE)]
        q = solve(x[:2] + [x[2] - PITCH * turn / 360.0] + x[3:], j, 15, "돌린 뒤")
        q[5] += turn
        if abs(q[5]) > -J6_MIN:
            raise RuntimeError(f"{turn:g}도 돌리면 J6 이 {q[5]:.0f}도까지 가서 안 됨")
        return q

    turned_j = turned(grip_j)   # 움직이기 전에 미리 확인

    # 뚜껑 놓을 자리: 멀어서 바로 위로는 조금밖에 못 올라감. 로봇 쪽 위에서 비스듬히 들어감
    r = math.hypot(PLACE_X[0], PLACE_X[1])
    place_up = PLACE_X[:2] + [PLACE_X[2] + PLACE_UP] + PLACE_X[3:]
    place_via = [PLACE_X[0] * (1 - PLACE_BACK / r), PLACE_X[1] * (1 - PLACE_BACK / r),
                 PLACE_X[2] + PLACE_HIGH] + PLACE_X[3:]
    place_up_j = solve(place_up, PLACE_J, 30, "놓을 자리 위")
    place_via_j = solve(place_via, PLACE_J, 60, "놓을 자리 앞")

    # 뚜껑 닫기: 통 위로 갈 때도 로봇 쪽 위(여는 동작과 같은 곳)를 거쳐 감
    close_via_x = via_x[:3] + CLOSE_UP_X[3:]
    close_via_j = solve(close_via_x, CLOSE_UP_J, 60, "닫는 곳 앞")

    if lid in BODIES:
        body_high = body_top[:2] + [body_top[2] + BODY_HIGH] + body_top[3:]
        body_high_j = solve(body_high, body_top_j, 45, "통 위 높은 곳")

    def moving():
        """움직이는 중인지. 출발 직후에 움직이는데도 0(멈춤)으로 나온 적이 있어, 연달아 4번 0 이어야 멈춘 것으로 봄"""
        for i in range(4):
            if i:
                time.sleep(0.1)
            if dr.check_motion() != 0:
                return True
        return False

    def arrive(read, target, limit, what):
        """목표에 왔는지 확인. 아직 움직이는 중이면 멈출 때까지 더 기다림"""
        now = read()
        while True:
            left = max(abs(a - b) for a, b in zip(now, target))
            if left <= limit:
                return
            time.sleep(0.4)
            before, now = now, read()
            if max(abs(a - b) for a, b in zip(now, before)) < 0.1:
                raise RuntimeError(f"목표 {what}에 도착하지 못함 ({left:.1f} 남음): 다른 PC 가 멈췄는지 확인")

    def finish(what):
        # 비동기로 보내고 끝나기를 기다림: 그래야 Ctrl+C 의 정지 명령이 바로 먹음
        time.sleep(0.2)
        while moving():
            time.sleep(0.05)
        time.sleep(0.3)
        if collision.check(node, dr, what):
            return False   # 충돌 등으로 멈췄다가 복구함: 같은 목표를 다시 보내야 함
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    def send_done(send, what):
        # 보내고 끝날 때까지 기다림. 멈췄다가 복구했으면 같은 목표를 다시 보냄
        collision.check(node, dr, what)
        if send() != 0:
            raise RuntimeError(f"{what} 실패")
        while not finish(what):
            if send() != 0:
                raise RuntimeError(f"{what} 실패")

    def scaled(vel):
        return vel * (min(speed, SLOW_MAX) if vel == SLOW else speed)

    def joint(target, vel=VEL_J, k=speed):
        send_done(lambda: dr.amovej(posj(target), vel=vel * k, acc=ACC_J * k), "관절 이동")
        arrive(lambda: [float(v) for v in dr.get_current_posj()], target, 0.5, "관절값")

    def where():
        return [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]

    def line(target, vel):
        vel = scaled(vel)
        send_done(lambda: dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE), "직선 이동")
        arrive(lambda: where()[:3], target[:3], 1.0, "좌표")

    def rise_to(z, vel=FAST):
        """지금 자세 그대로 똑바로 위로. z 까지 팔이 안 닿으면 닿는 데까지만"""
        now = where()
        while z > now[2] + 1.0:
            flange = posx_to_tf(now[:2] + [z] + now[3:])
            flange[:3, 3] -= flange[:3, 2] * SIM_TCP[2]
            if ELBOW_MIN < KeyMove.elbow(flange) < ELBOW_MAX:
                line(now[:2] + [z] + now[3:], vel)
                return
            z -= 10.0

    def to_start():
        # 어디에 있든 먼저 위로 빠진 뒤 시작좌표로 감 (옆으로 치지 않게)
        now = where()
        to_lid = math.hypot(now[0] - grip_x[0], now[1] - grip_x[1])
        to_place = math.hypot(now[0] - PLACE_X[0], now[1] - PLACE_X[1])
        if abs(now[4]) < UPRIGHT:
            # 그리퍼가 누워 있음 (통을 잡던 자세 등). 시작좌표로 가며 그리퍼가 휘둘러지므로 충분히 높이 올라가야 함
            rise_to(SAFE_Z)
            low = where()[2]
            if low < SAFE_Z - 50 and to_lid < 400:
                raise RuntimeError(f"통 근처인데 {low:.0f} mm 까지밖에 못 올라감: key_move 로 통에서 멀리 뺀 뒤 다시 실행")
        elif to_place < NEAR and to_place < to_lid:
            # 놓는 자리와 뚜껑 자리는 220 mm 거리라 둘 다 가까울 수 있음: 더 가까운 쪽 길로 빠짐
            rise_to(place_up[2], SLOW)
            line(place_via[:3] + now[3:], FAST)
        elif to_lid < NEAR:
            rise_to(above_x[2], SLOW)
            line(via_x[:3] + now[3:], FAST)
        else:
            rise_to(above_x[2])
        joint(START_J)

    held = [0.0]
    shift = [0.0, 0.0]     # 뚜껑을 잡을 때 팔이 따라간 거리 (X, Y)

    from dsr_msgs2.srv import MoveStop
    stop = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    for c in (stop, dr._ros2_task_compliance_ctrl, dr._ros2_set_desired_force, dr._ros2_release_force,
              dr._ros2_release_compliance_ctrl, dr._ros2_get_tool_force):
        if not c.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"서비스가 없음: {c.srv_name}")

    def force():
        """베이스 기준 힘 3개(N)와 토크 3개(Nm)"""
        f = dr.get_tool_force(dr.DR_BASE)
        if not isinstance(f, (list, tuple)) or len(f) < 6:
            raise RuntimeError("힘 값을 읽지 못함")
        return [float(v) for v in f]

    def rest_force():
        fs = [force() for _ in range(5)]
        return [sum(v) / len(fs) for v in zip(*fs)]

    def j6():
        return float(dr.get_current_posj()[5])

    def halt():
        rclpy.spin_until_future_complete(node, stop.call_async(MoveStop.Request(stop_mode=2)), timeout_sec=2.0)
        t0 = time.monotonic()
        while dr.check_motion() != 0:
            if time.monotonic() - t0 > 3.0:
                raise RuntimeError("로봇이 멈추지 않음: 비상정지")
            time.sleep(POLL)

    def unsoft():
        # 힘 제어 단계 중에 멈췄다가 복구한 뒤: 남아 있을 수 있는 누르는 힘·순응제어를 끄고 단계를 다시 함
        dr.release_force(0.3)
        time.sleep(0.4)
        dr.release_compliance_ctrl()
        time.sleep(0.3)

    @contextlib.contextmanager
    def soft(stiff, press=0.0):
        """with 안에서만 순응제어. press(N) 가 있으면 아래로 누름. 오류나 Ctrl+C 여도 나갈 때 반드시 끔"""
        pressed = released = False
        try:
            if dr.task_compliance_ctrl(stiff, 0.5) != 0:
                raise RuntimeError("순응제어를 켜지 못함")
            time.sleep(0.6)
            if press:
                # 힘 제어는 순응제어를 켠 뒤, 로봇이 멈춰 있을 때만 걸림. 좌표는 베이스 기준이라 -Z 가 아래
                pressed = True
                if dr.set_desired_force([0.0, 0.0, -press, 0.0, 0.0, 0.0], [0, 0, 1, 0, 0, 0], 0.5, dr.DR_FC_MOD_REL) != 0:
                    raise RuntimeError("누르는 힘을 걸지 못함")
            yield
        finally:
            try:
                halt()         # 움직이는 중에는 안 꺼지므로 먼저 멈춤
            finally:
                ok = not pressed or dr.release_force(0.3) == 0
                time.sleep(0.4)
                released = dr.release_compliance_ctrl() == 0 and ok
                time.sleep(0.3)
                if not released:
                    print("!! 순응제어를 끄지 못함: 펜던트 확인 !!", flush=True)
        if not released:
            raise RuntimeError("순응제어를 끄지 못해 잡은 채 멈춤")

    def turn(total, done, every, rise=0.0):
        """순응제어 중에 total 도 돌림 (- 왼쪽, + 오른쪽). done() 이 True 면 거기서 멈추고 True. rise: 같이 올라가는 높이 (mm).
        순응제어 중에는 관절 이동이 안 되고 직선 이동은 한 번에 180도까지라, 직선 이동으로 90도씩 나눠 돌림"""
        k = min(speed, SLOW_MAX)
        left = abs(total)
        while left > 0.5:
            part_turn = math.copysign(min(90.0, left), total)
            before = j6()
            up = rise * abs(part_turn / total)      # 툴 Z 는 아래를 보므로 - 가 위
            if dr.amovel(posx([0.0, 0.0, -up, 0.0, 0.0, part_turn]), vel=[SLOW, TURN_VEL * k],
                         acc=[SLOW, ACC_J * k], ref=dr.DR_TOOL, mod=dr.DR_MV_MOD_REL) != 0:
                raise RuntimeError("돌리는 동작 실패")
            time.sleep(0.2)
            while moving():
                if done():
                    halt()
                    return True
                time.sleep(every)
            if dr.get_robot_state() != 1:
                raise RuntimeError("돌리는 중 로봇이 멈춤: 펜던트 알람 확인")
            if abs(j6() - before - part_turn) > 10.0:
                raise RuntimeError(f"{part_turn:g}도 돌리려 했는데 {j6() - before:.0f}도 돌아감")
            left -= abs(part_turn)
        return False

    def open_first():
        if real:
            # 최대 폭 근처에서 끝에 닿는 것은 정상, 훨씬 덜 벌어졌을 때만 오류
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm")

    def grip():
        if real:
            if not rg.move(LID_CLOSE, CLOSE_GRIP):
                raise RuntimeError(f"뚜껑을 잡지 못함 (폭 {rg.width():.1f} mm): 그 자리에 뚜껑이 있는지 확인")
            held[0] = rg.width()
            print(f"   잡음: 폭 {held[0]:.1f} mm")

    def still_held():
        if real:
            w = rg.width()
            if not rg.status() & rg.GRIPPED or abs(w - held[0]) > HOLD_GAP:
                raise RuntimeError(f"잡은 것을 놓침 (폭 {held[0]:.1f} -> {w:.1f} mm)")

    def show_force(what):
        """힘이 튄 원인을 찾으려는 기록: 빈손인데도 전과 다르면 통이 아니라 힘 계산이나 툴 설정 문제"""
        f, q = rest_force(), dr.get_current_posj()
        print(f"   [{what}] 힘 {f[0]:+.1f} {f[1]:+.1f} {f[2]:+.1f} N, 토크 {f[3]:+.1f} {f[4]:+.1f} {f[5]:+.1f} Nm, "
              f"관절 {' '.join(f'{float(v):.1f}' for v in q)}", flush=True)

    def slipped():
        """잡은 뚜껑을 놓쳤는지"""
        return real and (not rg.status() & rg.GRIPPED or abs(rg.width() - held[0]) > HOLD_GAP)

    def grip_soft(a, power=GRIP_FORCE):
        """순응제어 중에 닫혀 있는 뚜껑 잡기. 한쪽 손가락이 먼저 닿으면 통을 미는 대신 팔이 따라감. 안 잡히면 벌렸다 다시 잡음"""
        b = where()
        if math.hypot(b[0] - a[0], b[1] - a[1]) > 3.0:
            raise RuntimeError("잡기 전인데 팔이 옆으로 흐름: 툴 무게 설정 확인")
        for n in range(1, GRIP_TRY + 1):
            ok = not real or rg.move(LID_CLOSE, power)
            if real:
                held[0] = rg.width()
                print(f"   {'잡음' if ok else '안 잡힘'}: 폭 {held[0]:.1f} mm", flush=True)
            time.sleep(0.5)
            if ok and not slipped():
                break
            if n == GRIP_TRY:
                raise RuntimeError(f"{n}번 해도 뚜껑이 안 잡힘")
            print(f"   벌렸다가 다시 잡음 ({n + 1}/{GRIP_TRY})", flush=True)
            open_first()
            time.sleep(0.5)
        b = where()
        shift[0], shift[1] = b[0] - a[0], b[1] - a[1]
        print(f"   뚜껑을 따라 옆으로 X {shift[0]:+.1f}, Y {shift[1]:+.1f} mm 움직임", flush=True)
        if math.hypot(*shift) > SHIFT_MAX:
            raise RuntimeError("뚜껑이 너무 치우쳐 있음: 통 위치 확인")
        return b

    def twist():
        """뚜껑을 잡고 왼쪽으로 돌려 열기. 순응제어는 잡기 전에 한 번만 켜서 다 열 때까지 그대로 둠. 잘 열릴 때보다 힘이 커지거나 옆으로 밀리면 어긋난 것이므로,
        돌린 만큼 되돌려 제자리로 간 뒤, 놓았다가 다시 잡고 처음부터 돌림. 놓쳤을 때도 다시 잡음"""
        for n in range(1, OPEN_TRY + 1):
            why = open_once(n)
            if not why:
                still_held()
                return
            if n == OPEN_TRY:
                raise RuntimeError(f"{n}번 해도 안 열림 ({why}): 통과 뚜껑이 똑바른지 확인 (뚜껑을 잡은 채일 수 있음)")
            go_back()

    def open_once(n):
        """한 번 열어 봄. 다 열면 None. 어긋나면 되돌려 놓고 그 이유를 돌려줌 (마지막 번에는 되돌리지 않음)"""
        j0, rest = j6(), []
        lost, checked = [False], [0.0]
        top, over, count, why, path = [0.0, 0.0, 0.0], [0], [0], [None], []

        def read():
            """(돌리는 힘, 미는 힘, 옆으로 밀린 거리 또는 None)"""
            f = force()
            push, mz, side = math.dist(f[:3], rest[:3]), abs(f[5] - rest[5]), None
            count[0] += 1
            if count[0] % 3 == 0:
                b = where()
                side = math.hypot(b[0] - a[0], b[1] - a[1])
                path.append((j0 - j6(), mz, push, b[2] - a[2], side))
            return mz, push, side

        def watch():
            if time.monotonic() - checked[0] > HOLD_CHECK:
                checked[0] = time.monotonic()
                if slipped():
                    lost[0], why[0] = True, "뚜껑을 놓침"
                    return True
            mz, push, side = read()
            top[0], top[1], top[2] = max(top[0], mz), max(top[1], push), max(top[2], side or 0.0)
            over[0] = over[0] + 1 if mz > OPEN_NM or push > OPEN_N else 0     # 순간적으로 튀는 값은 무시
            if over[0] >= 2:
                why[0] = f"힘이 커짐 {mz:.1f} Nm, {push:.0f} N"
            elif side and side > OPEN_SIDE:
                why[0] = f"옆으로 {side:.1f} mm 밀림"
            return why[0] is not None

        def watch_back():
            mz, push, side = read()
            if push > BACK_N or (side or 0.0) > BACK_SIDE:
                raise RuntimeError(f"제자리로 되돌리다 걸림 ({push:.0f} N): 통 확인 (뚜껑을 잡은 채임)")
            over[0] = over[0] + 1 if mz > TIGHT_NM else 0
            return len(path) > 3 and over[0] >= 3      # 다시 잠겨서 뻑뻑해지면 거기까지

        def show():
            last = None
            for deg, mz, push, up, side in path:
                if last is None or abs(deg - last) >= 30:
                    last = deg
                    print(f"      {deg:4.0f}도: {mz:.1f} Nm, {push:.0f} N, 위로 {up:+.1f} mm, 옆으로 {side:.1f} mm")
            path.clear()

        show_force("잡기 전 빈손")
        start = where()
        with soft(OPEN_STIFF):
            a = grip_soft(start)
            rest[:] = rest_force()
            checked[0] = time.monotonic()
            try:
                turn(-TURN, watch, POLL, rise)
            finally:
                b = where()
                print(f"   왼쪽으로 {j0 - j6():.0f}도 돌림, 돌리는 힘 최대 {top[0]:.1f} Nm, 미는 힘 최대 {top[1]:.0f} N, "
                      f"위로 {b[2] - a[2]:.1f} mm, 옆으로 최대 {top[2]:.1f} mm", flush=True)
                show()
            if lost[0]:
                print("   !! 뚜껑을 놓침: 처음부터 다시 잡음", flush=True)
            elif why[0] and n < OPEN_TRY:
                show_force("어긋나 멈춘 곳")
                back = j0 - j6()
                print(f"   !! 어긋남 ({why[0]}): {back:.0f}도 되돌려 제자리로 감", flush=True)
                over[0] = 0
                if back > 1.0:
                    turn(back, watch_back, POLL, -PITCH * back / 360.0)
                b = where()
                print(f"   되돌림: 남은 각도 {j0 - j6():.0f}도, 높이 {b[2] - a[2]:+.1f} mm, "
                      f"옆으로 {math.hypot(b[0] - a[0], b[1] - a[1]):.1f} mm", flush=True)
        return why[0]

    def go_back(high_j=above_j):
        """뚜껑을 놓고 위로 빠졌다가, 처음 잡던 자리로 다시 내려감"""
        open_first()
        now = where()
        line(now[:2] + [above_x[2]] + now[3:], SLOW)
        joint(high_j)
        line(above_x, SLOW)
        if not auto:
            input("   통과 뚜껑이 똑바른지 확인  - Enter 를 누르면 다시 잡음 (Ctrl+C = 멈춤)")
        line(grip_x, SLOW)

    def lift():
        # 반드시 지금(돌린 뒤) 자세 그대로 위로만. above_x 로 가면 손목이 되돌아가 뚜껑이 다시 잠길 수 있음
        now = where()
        line(now[:2] + [above_x[2]] + now[3:], SLOW)
        still_held()

    def carry(move, *a):
        move(*a)
        still_held()

    def down(target):
        """뚜껑을 든 채 순응제어로 천천히 내려감. 일찍 닿으면 멈추고 물어봄"""
        still_held()
        hit, over = None, 0
        with soft(DOWN_STIFF):
            rest = rest_force()
            if dr.amovel(posx(target), vel=DOWN_VEL, acc=DOWN_VEL, ref=dr.DR_BASE) != 0:
                raise RuntimeError("내려가는 동작 실패")
            time.sleep(0.2)
            while moving():
                push = math.dist(force()[:3], rest[:3])
                over = over + 1 if push > DOWN_N else 0     # 순간적으로 튀는 값은 무시
                if over >= 2:
                    halt()
                    hit = push
                    break
                time.sleep(POLL)
            if dr.get_robot_state() != 1:
                raise RuntimeError("내려가는 중 로봇이 멈춤: 펜던트 알람 확인")
            gap = where()[2] - target[2]
        print(f"   {f'{hit:.0f} N 으로 닿아서 멈춤' if hit else '끝까지 내려감'} (목표보다 {gap:+.1f} mm)", flush=True)
        still_held()
        if gap > DOWN_GAP:
            input("   !! 목표보다 높은 곳에서 멈춤. 통이나 그리퍼가 닿았는지 확인 !!  "
                  "여기서 다음 단계로 가도 되면 Enter, 아니면 Ctrl+C (잡은 채 멈춤)")

    def back_with_lid():
        line(via_x[:3] + where()[3:], SLOW)

    def let_go():
        if real:
            rg.move(min(110.0, held[0] + PLACE_GAP), OPEN_FORCE)
            print(f"   놓음: 폭 {rg.width():.1f} mm")

    def leave_lid():
        line(place_up, SLOW)
        line(place_via, FAST)

    def grip_body():
        if real:
            if not rg.move(0.0, BODY_FORCE):
                raise RuntimeError("통을 잡지 못함")
            print(f"   잡음: 폭 {rg.width():.1f} mm")

    def to_body():
        joint(body_high_j)
        line(body_top, FAST)

    def tighten():
        """오른쪽으로 한 번만 잠금. 반복하지 않고 결과만 알려 줌"""
        why, gap = tighten_once()
        if why != "손가락이 뚜껑에서 미끄러짐" and gap <= CLOSED_Z:
            print(f"   닫힌 높이까지 내려옴 ({gap:+.1f} mm)", flush=True)
        else:
            print(f"   !! 덜 닫혔을 수 있음 ({why}, 닫힌 높이보다 {gap:+.1f} mm): 뚜껑을 눈으로 확인 !!", flush=True)

    def tap():
        """뚜껑을 놓고 위로 올라가, 손가락을 오므려 윗부분의 가운데와 작은 원 둘레를 TAP_N 으로 조금씩 누르고 다시 올라옴"""
        open_first()
        now = where()
        line(now[:2] + [above_x[2]] + now[3:], SLOW)
        joint(spun(above_j))
        line(above_x, SLOW)
        if real:
            rg.move(TAP_WIDTH, OPEN_FORCE)
        low, tops = grip_x[2] + TAP_LOW, []
        with soft(DOWN_STIFF):
            rest = rest_force()

            def go_to(dx, dy, z, touch):
                """뚜껑 가운데에서 dx, dy 떨어진 곳의 높이 z 로 감. touch 면 닿는 순간 멈추고 그 높이를 돌려줌 (안 닿으면 None)"""
                over = 0
                if dr.amovel(posx([grip_x[0] + dx, grip_x[1] + dy, z] + grip_x[3:]), vel=TAP_VEL, acc=TAP_VEL,
                             ref=dr.DR_BASE) != 0:
                    raise RuntimeError("윗부분을 누르는 동작 실패: 펜던트 알람 확인")
                time.sleep(0.2)
                while moving():
                    if touch:
                        over = over + 1 if math.dist(force()[:3], rest[:3]) > TAP_N else 0
                        if over >= 2:
                            halt()
                            time.sleep(0.3)
                            if dr.get_robot_state() != 1:
                                raise RuntimeError("윗부분을 누르다 로봇이 멈춤: 펜던트 알람 확인 (TAP_N 을 낮추세요)")
                            return where()[2]
                    time.sleep(POLL)
                if dr.get_robot_state() != 1:
                    raise RuntimeError("윗부분을 누르다 로봇이 멈춤: 펜던트 알람 확인")
                return None

            spots = [(0.0, 0.0)] + [(TAP_R * math.cos(2 * math.pi * k / TAP_POINTS), TAP_R * math.sin(2 * math.pi * k / TAP_POINTS))
                                    for k in range(TAP_POINTS)]
            for n, (dx, dy) in enumerate(spots, 1):
                if tops:
                    go_to(dx, dy, tops[0] + TAP_UP, False)      # 떨어진 채로 옆으로 옮김
                top = go_to(dx, dy, low, True)
                if top is None:
                    if real:
                        raise RuntimeError("뚜껑 윗면에 닿지 않음: 통 위에 뚜껑이 있는지 확인")
                    top = low
                tops.append(top)
                print(f"   누르기 {n}/{len(spots)} (X {dx:+.0f}, Y {dy:+.0f}): 윗면 {top:.1f} mm", flush=True)
                go_to(dx, dy, tops[0] + TAP_UP, False)
            go_to(0.0, 0.0, above_x[2], False)

    def grab_again():
        """톡톡 친 뒤, 주신 닫는 자리로 다시 내려가 뚜껑을 잡음"""
        open_first()
        joint(CLOSE_UP_J)
        line(CLOSE_X, SLOW)
        start = where()
        with soft(OPEN_STIFF):
            grip_soft(start, CLOSE_GRIP)

    def tighten_once():
        """순응제어로 아래로 살짝 누르면서 오른쪽으로 돌려 잠금. 닫혔는지는 열기 전에 뚜껑을 잡았던 높이까지 내려왔는지로 봄."""
        z0, closed_z = where()[2], grip_x[2]

        def check_z():
            z = where()[2]
            if z < z0 - DROP_MAX:
                raise RuntimeError(f"{z0 - z:.0f} mm 나 내려감: 통이 없거나 뚜껑이 어긋난 것 같음")
            if z > z0 + RISE_MAX:
                raise RuntimeError(f"{z - z0:.0f} mm 올라감: 누르는 방향이나 나사산 확인")
            return z

        def settle():
            """뚜껑이 더 내려가지 않을 때까지 기다림 (최대 5초)"""
            zs = []
            while len(zs) < 50:
                time.sleep(POLL)
                zs.append(check_z())
                if len(zs) >= 15 and max(zs[-6:]) - min(zs[-6:]) < 0.2:
                    return zs[-1]
            raise RuntimeError("뚜껑이 통에 닿지 않고 계속 움직임")

        def screw():
            """오른쪽으로 돌림. (멈춘 이유, 닫힌 높이까지 남은 mm) 를 돌려줌"""
            start, z1, mz0 = j6(), check_z(), rest_force()[5]
            path, tight, top, count, why = [(0.0, z1)], [0], [0.0], [0], ["끝까지 돌림"]

            def stop_here():
                mz = abs(force()[5] - mz0)
                top[0] = max(top[0], mz)
                tight[0] = tight[0] + 1 if mz > TIGHT_NM else 0     # 순간적으로 튀는 값은 무시
                if tight[0] >= 2:
                    why[0] = "뻑뻑해짐"
                    return True
                count[0] += 1
                if count[0] % 4 == 0:
                    a, z = j6() - start, check_z()
                    path.append((a, z))
                    if z < closed_z - CLOSED_Z or (count[0] % 8 == 0 and slipped()):
                        why[0] = "손가락이 뚜껑에서 미끄러짐"
                        return True
                    old = [v for b, v in path if b <= a - STALL_TURN]
                    # 덜 내려온 높이에서는 나사산을 만날 때까지 한 바퀴를 기다림
                    going = z - closed_z <= CLOSED_Z or a > 360.0
                    if going and old and old[-1] - z < STALL_MM:
                        why[0] = "더 안 내려감"
                        return True
                return False

            turn(min(CLOSE_TURN, -J6_MIN - 5.0 - start), stop_here, POLL)
            z2, last = check_z(), None
            for a, z in path:
                if last is None or a - last >= 30:
                    last = a
                    print(f"      {a:4.0f}도: 닫힌 높이보다 {z - closed_z:+.1f} mm")
            print(f"   오른쪽으로 {j6() - start:.0f}도 돌림: {why[0]}, 돌리는 힘 최대 {top[0]:.1f} Nm, "
                  f"{z1 - z2:.1f} mm 내려감 (닫힌 높이보다 {z2 - closed_z:+.1f} mm)", flush=True)
            return why[0], z2 - closed_z

        fz0 = rest_force()[2]
        with soft(CLOSE_STIFF, PRESS_N):
            z = settle()
            print(f"   {PRESS_N:g} N 으로 누름: {z0 - z:.1f} mm 내려감, 실제 힘 변화 {rest_force()[2] - fz0:+.1f} N "
                  f"(닫힌 높이보다 {z - closed_z:+.1f} mm)", flush=True)
            why, gap = screw()
            if slipped():
                why = "손가락이 뚜껑에서 미끄러짐"

        return why, gap

    def spun(j):
        return j[:5] + [j[5] - TURN]

    # (이름, 동작, 그 단계가 시작될 때의 관절값: step= 으로 중간부터 할 때 씀)
    steps = [
        ("위로 빠진 뒤 시작좌표로 이동", to_start, None),
        (f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first, START_J),
        ("뚜껑에서 로봇 쪽으로 물러난 위쪽으로 이동", lambda: joint(via_j), START_J),
        ("뚜껑 위로 이동", lambda: line(above_x, FAST), via_j),
        (f"{above_x[2] - grip_x[2]:.0f} mm 내려가기", lambda: line(grip_x, SLOW), above_j),
        (f"순응제어로 뚜껑을 잡고 바로 왼쪽으로 {TURN:g}도 돌리기 (J6 {grip_j[5]:.0f} -> {turned_j[5]:.0f}, {rise:.1f} mm 같이 올라감)", twist, grip_j),
        ("뚜껑을 잡은 채 위로 올리기", lift, turned_j),
        ("뚜껑을 든 채 로봇 쪽으로 물러나기", lambda: carry(back_with_lid), spun(above_j)),
        ("뚜껑 놓을 자리 쪽으로 이동", lambda: carry(joint, place_via_j), spun(via_j)),
        ("놓을 자리 위로 비스듬히 이동", lambda: carry(line, place_up, FAST), place_via_j),
        (f"{PLACE_UP:g} mm 내려놓기 (닿으면 멈춤)", lambda: down(PLACE_X), place_up_j),
        ("뚜껑 놓기", let_go, PLACE_J),
        ("빈손으로 올라와 로봇 쪽으로 물러나기", leave_lid, PLACE_J),
        (f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first, place_via_j),
    ]
    opening = list(steps)      # 열어서 내려놓고 그리퍼를 벌리는 데까지 (go=all 에서 씀)
    if lid in BODIES:
        steps += [
            ("시작좌표로 이동", lambda: joint(START_J), place_via_j),
            ("통 위로 이동 (그리퍼를 옆으로 눕힘)", to_body, START_J),
            (f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first, body_top_j),
            (f"{body_top[2] - body[2]:.0f} mm 내려가기", lambda: line(body, SLOW), body_top_j),
            ("통 잡기", grip_body, body_j),
            (f"통을 {body_top[2] - body[2]:.0f} mm 들기", lambda: carry(line, body_top, SLOW), body_j),
        ]
    else:
        print(f"{lid}번은 통 잡는 좌표가 없어서 뚜껑 내려놓기까지만 함", flush=True)
    if go in ("pick", "close", "all"):
        steps = [
            ("위로 빠진 뒤 시작좌표로 이동", to_start, None),
            (f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first, START_J),
            ("놓아 둔 뚜껑 쪽으로 이동", lambda: joint(place_via_j), START_J),
            (f"뚜껑 {PLACE_UP:g} mm 위로 이동", lambda: line(place_up, FAST), place_via_j),
            (f"{PLACE_UP:g} mm 내려가기", lambda: line(PLACE_X, SLOW), place_up_j),
            ("뚜껑 잡기", grip, PLACE_J),
            (f"뚜껑을 {PLACE_UP:g} mm 들기", lambda: carry(line, place_up, SLOW), PLACE_J),
            ("뚜껑을 든 채 로봇 쪽 위로 물러나기", lambda: carry(line, place_via, FAST), place_up_j),
        ]
        if go == "all":
            steps = opening + steps[2:]      # 이미 놓을 자리 앞에서 그리퍼를 벌리고 있음
        if go in ("close", "all"):
            if holding:
                held[0] = rg.width()
                steps = steps[:1]      # 이미 뚜껑을 잡고 있음
            steps += [
                ("뚜껑을 들고 통 쪽으로 이동", lambda: carry(joint, close_via_j), place_via_j),
                ("통 위로 이동", lambda: carry(line, CLOSE_UP_X, FAST), close_via_j),
                (f"{CLOSE_UP_X[2] - CLOSE_X[2]:.0f} mm 내려가기 (닿으면 멈춤)", lambda: down(CLOSE_X), CLOSE_UP_J),
                (f"뚜껑을 통 위에 놓고 올라가, 손가락을 오므려 윗부분을 가운데와 둘레 {TAP_POINTS}곳 누르기", tap, CLOSE_J),
                ("다시 내려가 뚜껑 잡기", grab_again, spun(above_j)),
                (f"{PRESS_N:g} N 으로 누르며 오른쪽으로 최대 {CLOSE_TURN:g}도 돌려 잠그기", tighten, CLOSE_J),
                ("그리퍼 열기", let_go, CLOSE_J),
                ("위로 올라가기", lambda: rise_to(via_x[2], SLOW), CLOSE_J),
            ]
    elif go == "place":
        steps = [
            ("위로 빠진 뒤 시작좌표로 이동", to_start, None),
            ("뚜껑 놓을 자리 쪽으로 이동", lambda: joint(place_via_j), START_J),
            (f"놓을 자리 {PLACE_UP:g} mm 위로 이동", lambda: line(place_up, FAST), place_via_j),
            (f"{PLACE_UP:g} mm 내려가기 (그 자리에 뚜껑이 있으면 누르지 말 것)", lambda: line(PLACE_X, SLOW), place_up_j),
        ]
    print(f"\n{'실제 로봇' if real else '가상 로봇 (그리퍼는 안 움직임)'} | {dict(place='뚜껑 놓는 곳으로 가기', pick='놓아 둔 뚜껑 잡기', close='뚜껑 닫기', all=f'{lid}번 뚜껑 열고 놓았다가 다시 닫기').get(go, f'{lid}번 뚜껑 열고 통 들기')} | 속도 {speed:g}배 | Ctrl+C = 멈춤")
    first, last = part or (1, len(steps))
    if last > len(steps) or first > last:
        raise RuntimeError(f"step 은 1~{len(steps)}")
    if first > 1:
        input(f"[준비] 시작좌표로 갔다가 {first}번 단계의 시작 자세로 이동  - Enter 를 누르면 진행")
        to_start()
        joint(steps[first - 1][2], 60)
    for i, (name, action, _) in enumerate(steps, 1):
        if not first <= i <= last:
            continue
        if not auto or i == 1:
            input(f"[{i}/{len(steps)}] {name}  - Enter 를 누르면 진행")
        else:
            print(f"[{i}/{len(steps)}] {name}", flush=True)
        phase(f"{i}/{len(steps)} {name}")      # 관절값 기록의 줄마다 붙음 (Enter 를 누른 뒤, 동작 직전)
        collision.step(node, dr, name, action, after=unsoft)
    phase("")
    holding = real and rg.status() & rg.GRIPPED
    if go == "place":
        print("완료: 뚜껑 놓는 곳 도착", flush=True)
        return
    print(f"완료: {'뚜껑' if go else '통'}을 잡고 있음. 손으로 받치고 key_move 의 H 로 놓으세요" if holding else "완료", flush=True)


def main():
    args = sys.argv[1:]
    auto = "auto" in args
    part = None
    for a in [a for a in args if a.startswith("step=")]:
        m = re.fullmatch(r"step=(\d+)(?:-(\d+))?", a)
        if not m or int(m[1]) < 1 or int(m[2] or m[1]) < int(m[1]):
            sys.exit("쓰는 법: step=7 또는 step=5-8")
        part = (int(m[1]), int(m[2] or m[1]))
    speed = 1.0
    for a in [a for a in args if a.startswith("speed=")]:
        try:
            speed = float(a[6:])
        except ValueError:
            speed = 0.0
        if not 0.3 <= speed <= SPEED_MAX:
            sys.exit(f"쓰는 법: speed=1.5 (0.3~{SPEED_MAX:g})")
    go = next((a[3:] for a in args if a.startswith("go=")), None)
    if go:
        if go not in ("place", "pick", "close", "all"):
            sys.exit("쓰는 법: go=place (놓는 곳으로 가기만) / go=pick (놓아 둔 뚜껑 잡기) / go=close (뚜껑 닫기) / go=all (열고 놓았다가 다시 닫기)")
        if part or (auto and go == "place"):
            sys.exit("go= 는 step= 과 같이 쓸 수 없고, go=place 는 auto 도 안 됨")
        args = [a for a in args if not a.startswith("go=")]
    num = [a for a in args if a != "auto" and not a.startswith(("step=", "speed="))] or ["1"]
    if len(num) != 1 or not num[0].isdigit() or int(num[0]) not in LIDS:
        sys.exit(f"쓰는 법: lid_open [번호] [speed=1.5] [step=5-8] [auto]   (있는 번호: {', '.join(map(str, LIDS))})")
    lid = int(num[0])

    log = Log("lid_open")
    log.note(f"설정: PRESS_N={PRESS_N:g} TIGHT_NM={TIGHT_NM:g} CLOSE_X=주신좌표 CLOSE_TURN={CLOSE_TURN:g} CLOSED_Z={CLOSED_Z:g} PITCH={PITCH:g} PLACE_UP={PLACE_UP:g} GRIP_FORCE={GRIP_FORCE:g} CLOSE_GRIP={CLOSE_GRIP:g} OPEN_NM={OPEN_NM:g} OPEN_N={OPEN_N:g} OPEN_SIDE={OPEN_SIDE:g} TURN={TURN:g}")
    result = "오류"

    # Ctrl+C 때 통신이 먼저 끊기면 정지 명령을 못 보내므로, 신호 처리를 직접 함
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("lid_open", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    code = 1
    try:
        run(node, lid, auto, part, speed, go)
        code, result = 0, "완료"
    except (KeyboardInterrupt, EOFError):
        result = "중단"
        print("\n중단", flush=True)
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        log.error(e)
        stop_robot(node)
    finally:
        log.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
