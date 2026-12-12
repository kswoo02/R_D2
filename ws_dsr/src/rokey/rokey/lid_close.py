# -*- coding: utf-8 -*-
# ============================================================
# lid_close: 뚜껑 놓는 곳(PLACE_X)에 놓아 둔 뚜껑을 잡아 빈 통 위로 가져가 내려놓고,
#            윗부분을 톡톡 눌러 바로 앉힌 뒤 다시 잡고, 순응제어로 살짝 누르며 오른쪽으로 돌려 잠금
#            -> 그리퍼 열고 위로 올라감
# (labter 의 lid_open go=close 를 그대로 옮긴 것. labter 에서 가져오던 시작좌표, TCP, 그리퍼, 정지 명령은
#  pour_move 것을 쓰고, 위로 빠질 때 팔꿈치 검사(key_move) 대신 ikin 으로 갈 수 있는지 확인함)
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (준비는 pour_move 와 같음)
#   ros2 run rokey lid_close            동작마다 Enter
#   ros2 run rokey lid_close auto       처음 Enter 한 번만
#   ros2 run rokey lid_close speed=1.5  빈 공간 이동 속도 배율 (0.3 ~ 3, 닿는 동작은 최대 1.5)
# [가상 로봇] 닿는 동작(닿으면 멈추며 내려가기, 윗부분 누르기, 누르며 돌려 잠그기)은 힘을 느낄 수 없어서
#             건너뛰고 그 자리까지 이동만 함. 경로 확인용
# [기록] rokey/logs/lid_runs.csv, lid_steps.csv
# ============================================================
import contextlib
import datetime
import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from rokey import collision, run_signal

from rokey.pour_move import (
    OPEN_FORCE, ROBOT_ID, START_J, TCP, TCP_SIM, TCP_SIM_POS, TOOL, Gripper, RunLog, append_csv, r2, stop_robot)

# --- 뚜껑 자리 (lid_open 의 LIDS 1번: 열 때 내려와서 잡는 곳). 닫을 때 위로 가는 길과 닫힌 높이를 여기서 정함 ---
LID_X = [576.73, -219.56, 204.26, 45.79, 179.56, -112.06]
LID_J = [-21.73, 38.80, 39.01, 180.24, -102.02, 0.71]
WAIT_UP = 60.0         # 대기 높이: 잡는 곳에서 이만큼 위 (mm)

# --- 뚜껑 내려놓는 곳 (key_move 에서 딴 값) ---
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
TAP_N, TAP_LOW = 15.0, 5.0   # 누르는 힘 (N) / 잡는 높이보다 이만큼 위(mm)까지 내려가도 안 닿으면 뚜껑이 없는 것
TAP_VEL, TAP_UP = 10.0, 8.0  # 누르러 내려가는 속도 (mm/s) / 누르고 다시 올라오는 높이 (mm)
TAP_R, TAP_POINTS = 10.0, 6  # 가운데를 누른 뒤, 이 반지름(mm)의 작은 원을 따라 이만큼 나눠 누름
CLOSE_GRIP = 40.0      # 닫을 뚜껑을 잡는 힘 (N, RG2 최대 40)
TIGHT_NM = 1.5         # 돌리는 힘이 이만큼(Nm) 늘면 다 잠긴 것으로 보고 멈춤
PRESS_N = 10.0         # 돌리는 동안 아래로 누르는 힘 (N)
CLOSE_STIFF = [1500.0, 1500.0, 3000.0, 200.0, 200.0, 100.0]   # 순응제어 강성 (N/m, Nm/rad)
DROP_MAX, RISE_MAX = 20.0, 10.0   # 누르며 돌리는 동안 이보다 내려가거나 올라가면 오류로 멈춤 (mm)
POLL = 0.1             # 돌리는 동안 힘을 읽는 간격 (s)

# --- 그 밖의 값 (lid_open 과 같음) ---
TURN = 360.0           # 열 때 푼 각도 (deg). 윗부분을 누르러 갈 때의 손목 각도 계산에 씀
OPEN_STIFF = [1000.0, 1000.0, 500.0, 200.0, 200.0, 200.0]
SHIFT_MAX = 8.0        # 잡으면서 팔이 옆으로 이보다 밀리면 오류로 멈춤 (mm)
LID_CLOSE = 50.0       # 뚜껑을 잡을 때 이 폭(mm)까지만 오므림 (뚜껑은 58 쯤)
GRIP_TRY = 3           # 뚜껑이 안 잡히면 벌렸다 다시 잡아 보는 최대 횟수
HOLD_GAP = 3.0         # 폭이 잡았을 때와 이만큼(mm) 다르면 놓친 것
DOWN_STIFF = [1000.0, 1000.0, 1000.0, 200.0, 200.0, 200.0]
DOWN_VEL, DOWN_N, DOWN_GAP = 10.0, 10.0, 6.0   # 속도(mm/s), 닿은 것으로 보는 힘(N), 목표까지 이만큼(mm) 안에서 닿으면 정상
OPEN_WIDTH = 110.0
VIA_BACK, VIA_UP = 150.0, 50.0   # 뚜껑 위로 가기 전에 거치는 곳: 로봇 쪽으로 이만큼, 위로 이만큼 (mm)
VEL_J, ACC_J = 20, 20  # 관절 이동 (deg/s)
FAST, SLOW = 60, 20    # 직선 이동 (mm/s)
SPEED_MAX, SLOW_MAX = 3.0, 1.5
J3_MAX = 133.0
J3_MIN = 15.0  # 팔꿈치가 다 펴지면(J3 0도) 특이점 구역이라 제어기가 직선 이동을 중간에 멈춤 -> 이만큼은 굽힌 채로
MAX_GAP = 5.0          # 딴 좌표와 관절값 계산의 허용 차이 (mm). 실제 로봇은 보정값 때문에 2~3 mm 다름
SAFE_Z = 500.0         # 그리퍼가 누워 있을 때, 시작좌표로 가기 전에 똑바로 올라가는 높이 (mm)
UPRIGHT = 150.0        # 자세 B 의 크기가 이보다 작으면 그리퍼가 누운 것으로 봄
NEAR = 200.0           # 시작할 때 뚜껑에서 이 거리(mm) 안이면 먼저 위로 빠짐


def same_pose(j):
    """J4 가 180 근처면, 손끝 자세는 같고 손목만 반대로 꺾인 관절값으로 바꿈 (lid_open 과 같음)"""
    if abs(j[3]) <= 90:
        return list(j)
    turn = math.copysign(180.0, j[3])
    j6 = j[5] + (180.0 if j[5] < 90.0 else -180.0)
    return [j[0], j[1], j[2], j[3] - turn, -j[4], j6]


def run(node, auto, log, speed=1.0):
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_state, dr._ros2_set_current_tool, dr._ros2_set_current_tcp,
              dr._ros2_movej, dr._ros2_movel, dr._ros2_ikin, dr._ros2_fkin, dr._ros2_check_motion,
              dr._ros2_get_current_posj, dr._ros2_get_current_posx):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    for _ in range(15):
        state = dr.get_robot_state()
        if state == 1:
            break
        time.sleep(0.2)
    else:
        raise RuntimeError(f"로봇이 대기 상태가 아님 (상태 {state}): 펜던트 확인")
    system = dr.get_robot_system()
    if system not in (0, 1):
        raise RuntimeError("실제 로봇인지 가상 로봇인지 확인하지 못함")
    real = system == 0
    log.mode = "실제" if real else "가상"

    rg = Gripper()
    holding = bool(real and rg.status() & rg.GRIPPED and rg.width() > 10.0)     # 10 아래면 빈손으로 맞닿은 것
    if holding and abs(float(dr.get_current_posx(dr.DR_BASE)[0][4])) < UPRIGHT:
        raise RuntimeError("그리퍼가 누운 채 무언가를 잡고 있음 (통?): 놓고 다시 실행")

    # 툴/TCP 는 수동 모드(0)에서만 설정됨. 가상 로봇은 pour_move 와 같은 가상용 TCP 를 등록해서 씀
    tcp = TCP
    dr.set_robot_mode(0)
    if not real:
        for c in (dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
            while not c.wait_for_service(timeout_sec=2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        dr.del_tcp(TCP_SIM)
        if dr.add_tcp(TCP_SIM, TCP_SIM_POS) != 0:
            dr.set_robot_mode(1)
            raise RuntimeError(f"가상 로봇 TCP {TCP_SIM} 등록 실패")
        tcp = TCP_SIM
    for attempt in range(3):
        failed = [n for n, ok in (("툴", dr.set_tool(TOOL) == 0), ("TCP", dr.set_tcp(tcp) == 0),
                                  ("자동 모드", dr.set_robot_mode(1) == 0)) if not ok]
        if not failed:
            break
        print(f"   !! {', '.join(failed)} 설정 실패 -> 다시 시도 ({attempt + 1}/2)", flush=True)
        time.sleep(1.0)
        dr.set_robot_mode(0)
    else:
        raise RuntimeError(f"{', '.join(failed)} 설정 실패")

    # 관절값과 좌표가 서로 맞는지 확인 (TCP 가 다르면 여기서 걸림)
    grip_x, grip_j = LID_X, same_pose(LID_J)
    gap = 0.0
    for j, x in ((grip_j, grip_x), (PLACE_J, PLACE_X), (CLOSE_UP_J, CLOSE_UP_X), (CLOSE_J, CLOSE_X)):
        f = dr.fkin(posj(j), dr.DR_BASE)
        gap = max([gap] + [abs(f[i] - x[i]) for i in range(3)])
    print(f"뚜껑 좌표와 관절값 차이 {gap:.1f} mm (허용 {MAX_GAP:g})", flush=True)
    if gap > MAX_GAP:
        raise RuntimeError(f"뚜껑 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")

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

    above_x = grip_x[:2] + [grip_x[2] + WAIT_UP] + grip_x[3:]
    above_j = solve(above_x, grip_j, 60, "대기하는 곳")
    r = math.hypot(above_x[0], above_x[1])
    via_x = [above_x[0] * (1 - VIA_BACK / r), above_x[1] * (1 - VIA_BACK / r), above_x[2] + VIA_UP] + above_x[3:]
    solve(via_x, above_j, 60, "거치는 곳")

    r = math.hypot(PLACE_X[0], PLACE_X[1])
    place_up = PLACE_X[:2] + [PLACE_X[2] + PLACE_UP] + PLACE_X[3:]
    place_via = [PLACE_X[0] * (1 - PLACE_BACK / r), PLACE_X[1] * (1 - PLACE_BACK / r),
                 PLACE_X[2] + PLACE_HIGH] + PLACE_X[3:]
    place_up_j = solve(place_up, PLACE_J, 30, "놓을 자리 위")
    place_via_j = solve(place_via, PLACE_J, 60, "놓을 자리 앞")

    close_via_x = via_x[:3] + CLOSE_UP_X[3:]
    close_via_j = solve(close_via_x, CLOSE_UP_J, 60, "닫는 곳 앞")

    def moving():
        """움직이는 중인지. 연달아 4번 0 이어야 멈춘 것으로 봄"""
        for i in range(4):
            if i:
                time.sleep(0.1)
            if dr.check_motion() != 0:
                return True
        return False

    def arrive(read, target, limit, what):
        now = read()
        while True:
            left = max(abs(a - b) for a, b in zip(now, target))
            if left <= limit:
                return left
            time.sleep(0.4)
            before, now = now, read()
            if max(abs(a - b) for a, b in zip(now, before)) < 0.1:
                raise RuntimeError(f"목표 {what}에 도착하지 못함 ({left:.1f} 남음)")

    def finish(what):
        time.sleep(0.2)
        while moving():
            time.sleep(0.05)
        time.sleep(0.3)
        if collision.check(node, dr, what):
            return False   # 충돌 등으로 멈췄다가 복구함: 같은 목표를 다시 보내야 함
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    def scaled(vel):
        return vel * (min(speed, SLOW_MAX) if vel == SLOW else speed)

    def resend(send, read, target, limit, what):
        """보내고 끝날 때까지 기다린 뒤 도착 확인. 알람 없이 목표 앞에서 멈추면 같은 목표를 최대 2번 다시 보냄
        (pour_move 와 같은 처리. 가상 로봇에서 자주, 실제 로봇에서도 가끔 있음)"""
        for attempt in range(3):
            collision.check(node, dr, what)
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            while not finish(what):   # 멈췄다가 복구했으면 같은 목표를 다시 보냄 (재시도 횟수에 안 셈)
                if send() != 0:
                    raise RuntimeError(f"{what} 실패")
            try:
                return arrive(read, target, limit, what)
            except RuntimeError:
                if attempt == 2:
                    raise
                left = max(abs(a - b) for a, b in zip(read(), target))
                print(f"   !! 목표 {left:.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄 ({attempt + 1}/2)", flush=True)
                if log.cur:
                    log.cur["retry"] += 1

    def joint(target, vel=VEL_J, k=speed):
        left = resend(lambda: dr.amovej(posj(target), vel=vel * k, acc=ACC_J * k),
                      lambda: [float(v) for v in dr.get_current_posj()], target, 0.5 if real else 1.0, "관절 이동")
        if log.cur:
            log.cur["jerr"] = left

    def where():
        return [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]

    def line(target, vel):
        vel = scaled(vel)
        left = resend(lambda: dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE),
                      lambda: where()[:3], target[:3], 1.0 if real else 2.0, "직선 이동")
        if log.cur:
            log.cur["pos"], log.cur["rot"] = left, 0.0

    def reachable(x):
        """지금 팔 모양으로 x 에 갈 수 있는지 (lid_open 의 팔꿈치 검사 대신 ikin -> fkin 으로 확인)"""
        now = [float(v) for v in dr.get_current_posj()]
        try:
            q = solve(x, now, 90, "위쪽")
        except RuntimeError:
            return False
        if abs(q[2]) < J3_MIN:
            return False
        back = dr.fkin(posj(q), dr.DR_BASE)
        return max(abs(back[i] - x[i]) for i in range(3)) < 1.0

    def rise_to(z, vel=FAST):
        """지금 자세 그대로 똑바로 위로. z 까지 팔이 안 닿으면 닿는 데까지만"""
        now = where()
        while z > now[2] + 1.0:
            if reachable(now[:2] + [z] + now[3:]):
                line(now[:2] + [z] + now[3:], vel)
                return
            z -= 10.0

    def to_start():
        # 어디에 있든 먼저 위로 빠진 뒤 시작좌표로 감 (옆으로 치지 않게)
        now = where()
        to_lid = math.hypot(now[0] - grip_x[0], now[1] - grip_x[1])
        to_place = math.hypot(now[0] - PLACE_X[0], now[1] - PLACE_X[1])
        if abs(now[4]) < UPRIGHT:
            rise_to(SAFE_Z)
            low = where()[2]
            if low < SAFE_Z - 50 and to_lid < 400:
                raise RuntimeError(f"통 근처인데 {low:.0f} mm 까지밖에 못 올라감: 통에서 멀리 뺀 뒤 다시 실행")
        elif to_place < NEAR and to_place < to_lid:
            rise_to(place_up[2], SLOW)
            line(place_via[:3] + now[3:], FAST)
        elif to_lid < NEAR:
            rise_to(above_x[2], SLOW)
            line(via_x[:3] + now[3:], FAST)
        else:
            rise_to(above_x[2])
        joint(START_J)

    held = [0.0]

    from dsr_msgs2.srv import MoveStop
    stop = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    for c in (stop, dr._ros2_task_compliance_ctrl, dr._ros2_set_desired_force, dr._ros2_release_force,
              dr._ros2_release_compliance_ctrl, dr._ros2_get_tool_force):
        if not c.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"서비스가 없음: {c.srv_name}")

    def force():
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

    @contextlib.contextmanager
    def soft(stiff, press=0.0):
        """with 안에서만 순응제어. press(N) 가 있으면 아래로 누름. 오류나 Ctrl+C 여도 나갈 때 반드시 끔"""
        pressed = released = False
        try:
            if dr.task_compliance_ctrl(stiff, 0.5) != 0:
                raise RuntimeError("순응제어를 켜지 못함")
            time.sleep(0.6)
            if press:
                pressed = True
                if dr.set_desired_force([0.0, 0.0, -press, 0.0, 0.0, 0.0], [0, 0, 1, 0, 0, 0], 0.5,
                                        dr.DR_FC_MOD_REL) != 0:
                    raise RuntimeError("누르는 힘을 걸지 못함")
            yield
        finally:
            try:
                halt()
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
        """순응제어 중에 total 도 돌림 (- 왼쪽, + 오른쪽). done() 이 True 면 거기서 멈추고 True.
        순응제어 중에는 관절 이동이 안 되고 직선 이동은 한 번에 180도까지라, 직선 이동으로 90도씩 나눠 돌림"""
        k = min(speed, SLOW_MAX)
        left = abs(total)
        while left > 0.5:
            part_turn = math.copysign(min(90.0, left), total)
            before = j6()
            up = rise * abs(part_turn / total)
            if dr.amovel(posx([0.0, 0.0, -up, 0.0, 0.0, part_turn]), vel=[SLOW, 20 * k],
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
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm")
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def grip():
        if real:
            if not rg.move(LID_CLOSE, CLOSE_GRIP):
                raise RuntimeError(f"뚜껑을 잡지 못함 (폭 {rg.width():.1f} mm): 그 자리에 뚜껑이 있는지 확인")
            held[0] = rg.width()
            print(f"   잡음: 폭 {held[0]:.1f} mm")
            if log.cur:
                log.cur["width"] = log.grip["뚜껑"] = held[0]
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def slipped():
        return real and (not rg.status() & rg.GRIPPED or abs(rg.width() - held[0]) > HOLD_GAP)

    def still_held():
        if real:
            w = rg.width()
            if not rg.status() & rg.GRIPPED or abs(w - held[0]) > HOLD_GAP:
                raise RuntimeError(f"잡은 것을 놓침 (폭 {held[0]:.1f} -> {w:.1f} mm)")

    def grip_soft(a, power):
        """순응제어 중에 뚜껑 잡기. 한쪽 손가락이 먼저 닿으면 통을 미는 대신 팔이 따라감. 안 잡히면 벌렸다 다시 잡음"""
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
        shift = (b[0] - a[0], b[1] - a[1])
        print(f"   뚜껑을 따라 옆으로 X {shift[0]:+.1f}, Y {shift[1]:+.1f} mm 움직임", flush=True)
        if math.hypot(*shift) > SHIFT_MAX:
            raise RuntimeError("뚜껑이 너무 치우쳐 있음: 통 위치 확인")
        return b

    def carry(move, *a):
        move(*a)
        still_held()

    def down(target):
        """뚜껑을 든 채 순응제어로 천천히 내려감. 일찍 닿으면 멈추고 물어봄"""
        still_held()
        if not real:
            print("   (가상 로봇: 닿는지 느낄 수 없어 그냥 내려감)")
            line(target, SLOW)
            return
        hit, over = None, 0
        with soft(DOWN_STIFF):
            rest = rest_force()
            if dr.amovel(posx(target), vel=DOWN_VEL, acc=DOWN_VEL, ref=dr.DR_BASE) != 0:
                raise RuntimeError("내려가는 동작 실패")
            time.sleep(0.2)
            while moving():
                push = math.dist(force()[:3], rest[:3])
                over = over + 1 if push > DOWN_N else 0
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

    def let_go():
        if real:
            rg.move(min(110.0, held[0] + PLACE_GAP), OPEN_FORCE)
            w = rg.width()
            print(f"   놓음: 폭 {w:.1f} mm")
            if log.cur:
                log.cur["width"] = log.release["뚜껑"] = w
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def spun(j):
        return j[:5] + [j[5] - TURN]

    def tap():
        """뚜껑을 놓고 위로 올라가, 손가락을 오므려 윗부분의 가운데와 작은 원 둘레를 TAP_N 으로 조금씩 누르고 다시 올라옴"""
        open_first()
        now = where()
        line(now[:2] + [above_x[2]] + now[3:], SLOW)
        joint(spun(above_j))
        line(above_x, SLOW)
        if not real:
            print("   (가상 로봇: 누르기 건너뜀)")
            return
        rg.move(TAP_WIDTH, OPEN_FORCE)
        low, tops = grip_x[2] + TAP_LOW, []
        with soft(DOWN_STIFF):
            rest = rest_force()

            def go_to(dx, dy, z, touch):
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

            spots = [(0.0, 0.0)] + [(TAP_R * math.cos(2 * math.pi * k / TAP_POINTS),
                                     TAP_R * math.sin(2 * math.pi * k / TAP_POINTS)) for k in range(TAP_POINTS)]
            for n, (dx, dy) in enumerate(spots, 1):
                if tops:
                    go_to(dx, dy, tops[0] + TAP_UP, False)
                top = go_to(dx, dy, low, True)
                if top is None:
                    raise RuntimeError("뚜껑 윗면에 닿지 않음: 통 위에 뚜껑이 있는지 확인")
                tops.append(top)
                print(f"   누르기 {n}/{len(spots)} (X {dx:+.0f}, Y {dy:+.0f}): 윗면 {top:.1f} mm", flush=True)
                go_to(dx, dy, tops[0] + TAP_UP, False)
            go_to(0.0, 0.0, above_x[2], False)

    def grab_again():
        """톡톡 친 뒤, 닫는 자리로 다시 내려가 뚜껑을 잡음"""
        open_first()
        joint(CLOSE_UP_J)
        line(CLOSE_X, SLOW)
        if not real:
            print("   (가상 로봇: 잡기 건너뜀)")
            return
        start = where()
        with soft(OPEN_STIFF):
            grip_soft(start, CLOSE_GRIP)

    def tighten():
        """오른쪽으로 한 번만 잠금. 반복하지 않고 결과만 알려 줌"""
        if not real:
            print("   (가상 로봇: 누르며 돌리기 건너뜀)")
            return
        why, gap = tighten_once()
        if why != "손가락이 뚜껑에서 미끄러짐" and gap <= CLOSED_Z:
            print(f"   닫힌 높이까지 내려옴 ({gap:+.1f} mm)", flush=True)
        else:
            print(f"   !! 덜 닫혔을 수 있음 ({why}, 닫힌 높이보다 {gap:+.1f} mm): 뚜껑을 눈으로 확인 !!", flush=True)
        log.lid_gap, log.lid_why = gap, why

    def tighten_once():
        """순응제어로 아래로 살짝 누르면서 오른쪽으로 돌려 잠금. 닫혔는지는 열기 전에 뚜껑을 잡았던 높이까지 내려왔는지로 봄"""
        z0, closed_z = where()[2], grip_x[2]

        def check_z():
            z = where()[2]
            if z < z0 - DROP_MAX:
                raise RuntimeError(f"{z0 - z:.0f} mm 나 내려감: 통이 없거나 뚜껑이 어긋난 것 같음")
            if z > z0 + RISE_MAX:
                raise RuntimeError(f"{z - z0:.0f} mm 올라감: 누르는 방향이나 나사산 확인")
            return z

        def settle():
            zs = []
            while len(zs) < 50:
                time.sleep(POLL)
                zs.append(check_z())
                if len(zs) >= 15 and max(zs[-6:]) - min(zs[-6:]) < 0.2:
                    return zs[-1]
            raise RuntimeError("뚜껑이 통에 닿지 않고 계속 움직임")

        def screw():
            start, z1, mz0 = j6(), check_z(), rest_force()[5]
            path, tight, top, count, why = [(0.0, z1)], [0], [0.0], [0], ["끝까지 돌림"]

            def stop_here():
                mz = abs(force()[5] - mz0)
                top[0] = max(top[0], mz)
                tight[0] = tight[0] + 1 if mz > TIGHT_NM else 0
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
                    going = z - closed_z <= CLOSED_Z or a > 360.0
                    if going and old and old[-1] - z < STALL_MM:
                        why[0] = "더 안 내려감"
                        return True
                return False

            turn(min(CLOSE_TURN, 340.0 - 5.0 - start), stop_here, POLL)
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

    def unsoft():
        # 힘 제어 단계 중에 멈췄다가 복구한 뒤: 남아 있을 수 있는 누르는 힘·순응제어를 끄고 단계를 다시 함
        dr.release_force(0.3)
        time.sleep(0.4)
        dr.release_compliance_ctrl()
        time.sleep(0.3)

    # lid_open 의 go=close 와 같은 순서 (이미 뚜껑을 잡고 있으면 잡는 동작은 건너뜀)
    steps = [("", "준비", "위로 빠진 뒤 시작좌표로 이동", to_start)]
    if holding:
        held[0] = rg.width()
        print(f"이미 뚜껑을 잡고 있음 (폭 {held[0]:.1f} mm): 잡는 동작은 건너뜀", flush=True)
    else:
        steps += [
            ("", "준비", f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first),
            ("뚜껑", "잡기", "놓아 둔 뚜껑 쪽으로 이동", lambda: joint(place_via_j)),
            ("뚜껑", "잡기", f"뚜껑 {PLACE_UP:g} mm 위로 이동", lambda: line(place_up, FAST)),
            ("뚜껑", "잡기", f"{PLACE_UP:g} mm 내려가기", lambda: line(PLACE_X, SLOW)),
            ("뚜껑", "잡기", "뚜껑 잡기", grip),
            ("뚜껑", "옮기기", f"뚜껑을 {PLACE_UP:g} mm 들기", lambda: carry(line, place_up, SLOW)),
            ("뚜껑", "옮기기", "뚜껑을 든 채 로봇 쪽 위로 물러나기", lambda: carry(line, place_via, FAST)),
        ]
    steps += [
        ("뚜껑", "옮기기", "뚜껑을 들고 통 쪽으로 이동", lambda: carry(joint, close_via_j)),
        ("뚜껑", "옮기기", "통 위로 이동", lambda: carry(line, CLOSE_UP_X, FAST)),
        ("뚜껑", "닫기", f"{CLOSE_UP_X[2] - CLOSE_X[2]:.0f} mm 내려가기 (닿으면 멈춤)", lambda: down(CLOSE_X)),
        ("뚜껑", "닫기", f"뚜껑을 통 위에 놓고 올라가, 손가락을 오므려 윗부분을 가운데와 둘레 {TAP_POINTS}곳 누르기", tap),
        ("뚜껑", "닫기", "다시 내려가 뚜껑 잡기", grab_again),
        ("뚜껑", "닫기", f"{PRESS_N:g} N 으로 누르며 오른쪽으로 최대 {CLOSE_TURN:g}도 돌려 잠그기", tighten),
        ("뚜껑", "놓기", "그리퍼 열기", let_go),
        ("뚜껑", "물러나기", "위로 올라가기", lambda: rise_to(via_x[2], SLOW)),
    ]
    print(f"\n{'실제 로봇' if real else '가상 로봇 (그리퍼, 닿는 동작은 건너뜀)'} | 뚜껑 닫기 | 속도 {speed:g}배 | Ctrl+C = 멈춤")
    for i, (who, kind, name, action) in enumerate(steps, 1):
        t_wait = time.monotonic()
        if not auto or i == 1:
            input(f"[{i}/{len(steps)}] {name}  - Enter 를 누르면 진행")
        else:
            print(f"[{i}/{len(steps)}] {name}", flush=True)
        log.begin(i, name, who, kind, time.monotonic() - t_wait)
        collision.step(node, dr, name, action, after=unsoft)
        log.end("완료", [float(v) for v in dr.get_current_posj()])
    print("완료: 뚜껑 닫음", flush=True)


def write_run(log, result, error, note, speed=1.0):
    per = lambda kind: sum(r[2] for r in log.rows if r[1] == kind)
    row = {"실행ID": log.id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
           "로봇": log.mode, "auto": int(log.auto), "결과": result, "오류/중단 내용": error,
           "끝낸 단계 수": len(log.rows), "전체 시간(s)": r2(time.monotonic() - log.t0),
           "로봇 동작 시간(s)": r2(sum(r[2] for r in log.rows)), "Enter 대기(s)": r2(sum(r[3] for r in log.rows)),
           "뚜껑 잡기(s)": r2(per("잡기")), "닫기(s)": r2(per("닫기")),
           "잡은 폭(mm)": r2(log.grip.get("뚜껑")), "놓은 폭(mm)": r2(log.release.get("뚜껑")),
           "닫힌 높이 차이(mm)": r2(getattr(log, "lid_gap", None)), "잠금 멈춘 이유": getattr(log, "lid_why", ""),
           "재시도 합계": sum(r[4] for r in log.rows), "최대 |J3|(deg)": r2(log.j3_max),
           "속도 배율": speed, "누르는 힘(N)": PRESS_N, "잠금 판정 토크(Nm)": TIGHT_NM, "메모": note}
    append_csv("lid_runs.csv", row)
    return row


def main():
    args = sys.argv[1:]
    speed = 1.0
    for a in [a for a in args if a.startswith("speed=")]:
        try:
            speed = float(a[6:])
        except ValueError:
            speed = 0.0
        if not 0.3 <= speed <= SPEED_MAX:
            sys.exit(f"쓰는 법: speed=1.5 (0.3~{SPEED_MAX:g})")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("lid_close", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    code = 1
    log = RunLog("auto" in args, prefix="lid_")
    sig = run_signal.RunSignal("lid_close").start()    # /labter/run 신호: 수집기가 그동안 녹화
    result, error = "오류", ""
    try:
        run(node, log.auto, log, speed)
        code, result = 0, "완료"
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        log.end(result)
        sig.stop(result)
        try:
            row = write_run(log, result, error, "", speed)
            print(f"기록: lid_runs.csv, lid_steps.csv  (전체 {row['전체 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
