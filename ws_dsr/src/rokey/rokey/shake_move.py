# -*- coding: utf-8 -*-
# ============================================================
# shake_move: 격자 (3,1) 의 빈 통을 위에서 똑바로 내려가 세워 잡기 -> 잡은 자세 그대로 섞는 곳(높은 곳)으로 이동
#             -> J6 으로 옆으로 기울여 섞기: 세운 자세에서 시계방향 160° -> 세움 -> 반시계방향 160° -> 세움, 이걸 2번 (빠르게)
#             -> 같은 자리에 위에서 똑바로 내려놓기 -> 시작좌표
# [길] 시작좌표는 TCP 가 병 입구보다 낮음(Z 219). 거기서 바로 통 위로 관절 이동하면 그리퍼가 빈 통을 스침
#      (모델 계산: 중간에 통과 겹침). 그래서 시작좌표에서 먼저 똑바로 올라간 뒤(START_UP_Z) 통 위 높은 곳(HIGH_Z)으로
#      관절 이동하고, 거기서 똑바로 내려감. 돌아올 때도 같은 길을 거꾸로.
#      움직이기 전에 모든 이동 구간에서 그리퍼(손가락, 몸통)가 병과 CLEAR mm 이상 떨어지는지 검사함
#      (잡으러 내려가는/놓고 올라오는 구간의 빈 통만 예외: 손가락을 다 벌려도 한쪽 약 23 mm)
# (좌표, 그리퍼, 안전 검사는 pour_move 것을 그대로 씀)
# !! 로봇과 그리퍼가 움직임. 빠르게 휘두르는 동작이 있음. 주변을 비우고 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [준비] 터미널 1 : pour_move 와 같음 (sodreal / 가상 로봇은 sodvir, 이때 그리퍼는 움직이지 않음)
# [실행] 터미널 2
#   ros2 run rokey shake_move            동작마다 Enter 를 눌러야 진행 (처음에는 이걸로)
#   ros2 run rokey shake_move auto       처음에 Enter 한 번만 누르고 끝까지 진행
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 물건은 놓지 않음)
# [기록] rokey/logs/shake_runs.csv (실행 1번당 1줄), shake_steps.csv (단계 1개당 1줄)
#
# [방향] 잡은 자세에서 그리퍼(툴 Z)는 +X(로봇 반대쪽)를 봄. J6 + 는 로봇 쪽에서 그리퍼 끝을 바라볼 때 시계방향
#        통 축은 툴 Y, 손가락은 툴 X 방향으로 벌어짐
# ============================================================
import datetime
import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from rokey import collision, run_signal

from rokey.pour_move import (
    A_J, A_X, ACC_J, FAST, GRIP_FORCE, JOINT_LIMIT, JOINT_TOL, JUMP_LIMIT, LIFT, OPEN_FORCE,
    OPEN_WIDTH, PATH_DEG, PATH_MM, POS_TOL, RELEASE_GAP, ROBOT_ID, ROT_TOL, SIM_JOINT_TOL, SIM_POS_TOL,
    B_X, MOUTH_Z, SLOW, START_J, STEP_JUMP, TCP, TCP_SIM, TCP_SIM_POS, TOOL, VEL_J, WRIST_MIN,
    Gripper, RunLog, append_csv, at, pos_gap, r2, rot_gap, rot_zyz, stop_robot)

# --- 빈 통 자리: 격자 (3,1) (lid_open 의 통 1번 자리). 높이와 그리퍼 각도는 pour_move 의 A/B 와 같음 ---
# A/B 처럼 -X 쪽 50 mm 앞에서 밀고 들어가면 몸통에 가까워 J3 136° (실제 로봇 한계 넘음).
# 그래서 LIFT(240 mm) 위에서 똑바로 내려가 잡고, 놓을 때도 똑바로 내려놓음 (lid_open 과 같은 방식)
BODY_X = [567.55, -228.62, A_X[2]] + A_X[3:]
# 잡는 곳의 J3 가 130.7° 라 이 프로그램만 J3 검사 한계를 132° 로 (실제 로봇: 131.4° 통과, 134.8° 거부)
LIMIT = JOINT_LIMIT[:2] + [132.0] + JOINT_LIMIT[3:]

# --- 섞는 곳: 잡은 자세 그대로 가는 TCP 위치 (mm) ---
# 통 바로 위에서 시작좌표 쪽으로 조금 옮긴 곳 (모델 계산: 가는 길 J3 120° 이하, |J5| 43° 이상).
# 높이 520 은 J6 160° 회전(통 끝이 TCP 에서 약 130 mm 까지 휘둘러짐) 때도 병 입구(Z 231)보다 한참 위
MIX_XYZ = [525.0, -200.0, 520.0]
HIGH_Z = 520.0         # 통 위 높은 곳: 시작좌표에서 여기로 관절 이동한 뒤 똑바로 내려감
START_UP_Z = 450.0     # 시작좌표에서 손목을 돌리기 전에 먼저 똑바로 올라가는 높이

TWIST_DEG = 160.0      # J6 을 돌리는 각도. 세운 자세에서 시계방향(+) 160 -> 세움 -> 반시계방향(-) 160 -> 세움
TWIST_REPEAT = 2       # 위 동작을 몇 번 할지
TWIST_VEL, TWIST_ACC = 220.0, 600.0   # J6 회전 속도 (deg/s, deg/s^2). M0609 J6 최대 225 deg/s (이전 150, 300)

# --- 부딪힘 검사 ---
CLEAR = 30.0           # 이동하는 동안 그리퍼(와 잡은 통)가 병과 이만큼(mm) 이상 떨어져야 함
BOTTLE_R = 31.65       # 병 몸통 반지름 (지름 63.3)
# 실제로 놓여 있는 병: A(0,0), B(1,0), 빈 통(3,1). 다른 칸에 병을 놓으면 여기에 추가할 것
BOTTLES = [A_X[:2], B_X[:2], BODY_X[:2]]


def gripper_points(width):
    """그리퍼 겉모양을 점으로 (툴 좌표, mm). 손가락: 툴 X 로 width 만큼 벌어짐, TCP 근처 -75~+10.
    몸통: 플랜지(-205)~-75, 단면 80 x 44. RG2 치수를 넉넉하게 잡은 값"""
    pts = [(s * (width / 2 + 6), y, z) for s in (-1, 1) for y in (-12, 0, 12) for z in range(-75, 11, 7)]
    pts += [(x, y, z) for x in (-40, -20, 0, 20, 40) for y in (-22, 22) for z in range(-200, -74, 15)]
    pts += [(x, y, z) for x in (-40, 40) for y in (-11, 0, 11) for z in range(-200, -74, 15)]
    return pts


def bottle_gap(p, xy):
    """점 p 와 병(xy 에 서 있는 반지름 BOTTLE_R, 위끝 MOUTH_Z 원기둥)의 거리 (mm, 안이면 0 이하)"""
    rho = math.hypot(p[0] - xy[0], p[1] - xy[1]) - BOTTLE_R
    dz = p[2] - MOUTH_Z
    return rho if dz <= 0 else math.hypot(max(rho, 0.0), dz)


def run(node, auto, log):
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_state, dr._ros2_get_robot_system, dr._ros2_set_current_tool,
              dr._ros2_set_current_tcp, dr._ros2_movej, dr._ros2_movel,
              dr._ros2_fkin, dr._ros2_ikin, dr._ros2_get_solution_space, dr._ros2_check_motion,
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
    real = dr.get_robot_system() == 0
    log.mode = "실제" if real else "가상"

    # 툴/TCP 는 수동 모드(0)에서만 설정됨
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
    print(f"툴 {TOOL} / TCP {tcp}", flush=True)

    f = dr.fkin(posj(A_J), dr.DR_BASE)
    gap = pos_gap(f, A_X)
    if gap > 2.0:
        raise RuntimeError(f"A 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")
    sol = int(dr.get_solution_space(posj(A_J)))

    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT, space=None):
        """target 의 관절값 (도달 불가, 관절 한계, 손목 특이점, 팔 모양이 바뀌면 오류).
        space: 팔 모양 (없으면 A 자리와 같은 모양)"""
        q = [float(v) for v in dr.ikin(posx(target), sol if space is None else space, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음: {[round(v, 1) for v in target]}")
        for k, (v, lim) in enumerate(zip(q, LIMIT), 1):
            if abs(v) > lim:
                raise RuntimeError(f"{name} 에 도달할 수 없음: J{k} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name} 이 손목 특이점 근처: J5 {q[4]:.1f}°")
        jump = max(abs(v - p) for v, p in zip(q, ref_j))
        if jump > jump_limit:
            raise RuntimeError(f"{name} 관절값이 기준과 {jump:.0f}° 다름 (팔 모양이 바뀜)")
        return q

    def path(p0, p1, ref_j, name, space=None):
        n = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        q = ref_j
        for i in range(n + 1):
            t = i / n
            q = solve([a + (b - a) * t for a, b in zip(p0, p1)], q, f"{name} ({t * 100:.0f}% 지점)",
                      STEP_JUMP if i else JUMP_LIMIT, space)
        return q

    # --- 자세 계산 ---
    mix = MIX_XYZ + A_X[3:]                                      # 잡은 자세 그대로
    up = at(BODY_X, 0, 0, LIFT)                                  # 통 위 LIFT
    high = BODY_X[:2] + [HIGH_Z] + BODY_X[3:]                    # 통 위 높은 곳
    start_x = [float(v) for v in dr.fkin(posj(START_J), dr.DR_BASE)]
    start_up = start_x[:2] + [START_UP_Z] + start_x[3:]          # 시작좌표에서 똑바로 올라간 곳

    def gap_at(x, width, skip_body):
        """자세 x 에서 그리퍼와 병 사이 최소 거리. skip_body: 빈 통은 빼고 봄 (잡고 있을 때, 잡으러 내려갈 때)"""
        r = rot_zyz(*x[3:6])
        pts = [[x[k] + sum(r[k][m] * p[m] for m in range(3)) for k in range(3)] for p in gripper_points(width)]
        best = (1e9, None)
        for n, xy in zip(("A", "B", "빈 통"), BOTTLES):
            if skip_body and n == "빈 통":
                continue
            d = min(bottle_gap(p, xy) for p in pts)
            if d < best[0]:
                best = (d, n)
        return best

    def check_clear(poses, width, skip_body, name):
        d, who = min(gap_at(x, width, skip_body) for x in poses)
        if d < CLEAR:
            raise RuntimeError(f"{name}: 그리퍼가 {who} 병과 {d:.0f} mm 까지 가까워짐 (기준 {CLEAR:g} mm)")
        return d

    def line_poses(p0, p1, n=12):
        return [[a + (b - a) * i / n for a, b in zip(p0, p1)] for i in range(n + 1)]

    def joint_poses(q0, q1, n=24):
        # 관절 이동은 관절값을 고르게 바꾸며 감 -> 중간 관절값을 fkin 해서 실제 지나가는 자세를 구함
        return [[float(v) for v in dr.fkin(posj([a + (b - a) * i / n for a, b in zip(q0, q1)]), dr.DR_BASE)]
                for i in range(n + 1)]

    print("경로 검사 중...", flush=True)
    t_check = time.monotonic()
    # 시작좌표는 그리퍼가 아래를 보는 다른 팔 모양 -> 그 모양 그대로 올라감
    start_up_j = path(start_x, start_up, START_J, "시작좌표 -> 위로", int(dr.get_solution_space(posj(START_J))))
    body_j = solve(BODY_X, A_J, "통 자리")
    up_j = path(BODY_X, up, body_j, f"통 자리 -> 위 {LIFT:g} mm")
    high_j = path(up, high, up_j, "통 위 -> 높은 곳")
    mix_j = path(high, mix, high_j, "통 위 높은 곳 -> 섞는 곳")
    twist_j = mix_j[:5] + [mix_j[5] + TWIST_DEG]      # 시계방향
    twist2_j = mix_j[:5] + [mix_j[5] - TWIST_DEG]     # 반시계방향
    for q6 in (twist_j[5], twist2_j[5]):
        if abs(q6) > LIMIT[5]:
            raise RuntimeError(f"J6 을 ±{TWIST_DEG:g}° 돌리면 {q6:.0f}° 로 한계를 넘음")
    # 부딪힘 검사 (빈손 = 다 벌린 폭, 잡았을 때 = 통 지름)
    gaps = [
        check_clear(line_poses(start_x, start_up), OPEN_WIDTH, False, "시작좌표 -> 위로"),
        check_clear(joint_poses(start_up_j, high_j), OPEN_WIDTH, False, "시작좌표 위 -> 통 위 높은 곳"),
        check_clear(line_poses(high, up), OPEN_WIDTH, False, "통 위 높은 곳 -> 통 위"),
        check_clear(line_poses(up, BODY_X), OPEN_WIDTH, True, "통 위 -> 잡는 곳 (빈 통 빼고)"),
        check_clear(line_poses(up, high) + line_poses(high, mix), 2 * BOTTLE_R, True, "통 들고 섞는 곳으로"),
        check_clear(joint_poses(high_j, start_up_j), OPEN_WIDTH, False, "통 위 높은 곳 -> 시작좌표 위"),
    ]
    log.check_s = time.monotonic() - t_check
    print(f"경로 검사 통과 | 병과 최소 간격 {min(gaps):.0f} mm (기준 {CLEAR:g}) | 섞는 곳 J {[round(v, 1) for v in mix_j]}",
          flush=True)

    # --- 움직이는 함수 (pour_move 와 같음) ---
    def finish(what):
        t0 = time.monotonic()
        while dr.check_motion() == 0 and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        done = 0
        while done < 3:
            done = done + 1 if dr.check_motion() == 0 else 0
            time.sleep(0.05)
        time.sleep(0.3)
        if collision.check(node, dr, what):
            return False   # 충돌 등으로 멈췄다가 복구함: 같은 목표를 다시 보내야 함
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    ptol, jtol = (POS_TOL, JOINT_TOL) if real else (SIM_POS_TOL, SIM_JOINT_TOL)

    def arrived(check, msg):
        t0 = time.monotonic()
        while not check():
            if dr.check_motion() != 0:
                t0 = time.monotonic()
            elif time.monotonic() - t0 > 3.0:
                raise RuntimeError(msg)
            time.sleep(0.1)

    def move(send, gap, tol, what, retry=True):
        for attempt in range(3 if retry else 1):
            if attempt and log.cur:
                log.cur["retry"] += 1
            collision.check(node, dr, what)
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            while not finish(what):   # 멈췄다가 복구했으면 같은 목표를 다시 보냄 (재시도 횟수에 안 셈)
                if send() != 0:
                    raise RuntimeError(f"{what} 실패")
            try:
                arrived(lambda: gap() <= tol, f"{what}: 목표에 도착하지 못함 (차이 {gap():.1f})")
                return
            except RuntimeError:
                if attempt == 2 or not retry:
                    raise
                print(f"   !! 목표 {gap():.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄 ({attempt + 1}/2)", flush=True)

    def now_j():
        return [float(v) for v in dr.get_current_posj()]

    def now_x():
        return dr.get_current_posx(dr.DR_BASE)[0]

    def joint(target, vel=VEL_J, acc=ACC_J):
        move(lambda: dr.amovej(posj(target), vel=vel, acc=acc),
             lambda: max(abs(a - b) for a, b in zip(now_j(), target)), jtol, "관절 이동")
        if log.cur:
            log.cur["jerr"] = max(abs(a - b) for a, b in zip(now_j(), target))

    def gap_to(target):
        x = now_x()
        return max(pos_gap(x, target), rot_gap(x, target) * ptol / ROT_TOL)

    def record(target):
        if log.cur:
            x = now_x()
            log.cur["pos"], log.cur["rot"] = pos_gap(x, target), rot_gap(x, target)

    def line(target, vel):
        move(lambda: dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE),
             lambda: gap_to(target), ptol, "직선 이동")
        record(target)

    rg, held = Gripper(), [0.0]

    def open_first():
        if real:
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다(오므라들다) 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm")
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def grip():
        if real:
            if not rg.move(0.0, GRIP_FORCE):
                raise RuntimeError("실린더를 잡지 못함")
            held[0] = rg.width()
            print(f"   잡음: 폭 {held[0]:.1f} mm")
            log.cur["width"] = log.grip["통"] = held[0]
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def still_held():
        if real and not rg.status() & rg.GRIPPED:
            raise RuntimeError("잡은 실린더를 놓침")

    def release():
        if real:
            rg.move(min(110.0, held[0] + RELEASE_GAP), OPEN_FORCE)
            w = rg.width()
            print(f"   놓음: 폭 {w:.1f} mm")
            log.cur["width"] = log.release["통"] = w
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def twist(target):
        joint(target, TWIST_VEL, TWIST_ACC)
        still_held()

    def carry(target, vel):
        line(target, vel)
        still_held()

    mixing = []
    for n in range(1, TWIST_REPEAT + 1):
        mixing += [
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] J6 시계방향 {TWIST_DEG:g}° ({TWIST_VEL:g}°/s)", lambda: twist(twist_j)),
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] 세운 자세로", lambda: twist(mix_j)),
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] J6 반시계방향 {TWIST_DEG:g}°", lambda: twist(twist2_j)),
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] 세운 자세로", lambda: twist(mix_j)),
        ]
    steps = [
        ("", "준비", "시작좌표로 이동", lambda: joint(START_J)),
        ("", "준비", f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first),
        ("통", "접근", f"시작좌표에서 똑바로 Z {START_UP_Z:g} 까지 올라가기", lambda: line(start_up, FAST)),
        ("통", "접근", f"통 위 높은 곳(Z {HIGH_Z:g})으로 이동 (그리퍼 방향 맞추기)", lambda: joint(high_j)),
        ("통", "접근", f"똑바로 통 위 {LIFT:g} mm 까지 내려가기", lambda: line(up, FAST)),
        ("통", "접근", f"똑바로 {LIFT:g} mm 내려가기", lambda: line(BODY_X, SLOW)),
        ("통", "잡기", "통 세워 잡기", grip),
        ("통", "옮기기", f"똑바로 {LIFT:g} mm 들기", lambda: carry(up, SLOW)),
        ("통", "옮기기", f"똑바로 통 위 높은 곳(Z {HIGH_Z:g})까지 들기", lambda: carry(high, FAST)),
        ("통", "옮기기", f"잡은 자세 그대로 섞는 곳으로 이동 {MIX_XYZ}", lambda: carry(mix, FAST)),
    ] + mixing + [
        ("통", "옮기기", "통 위 높은 곳으로 돌아가기", lambda: carry(high, FAST)),
        ("통", "옮기기", f"똑바로 통 위 {LIFT:g} mm 까지 내려가기", lambda: carry(up, FAST)),
        ("통", "내려놓기", f"똑바로 {LIFT:g} mm 내려놓기", lambda: line(BODY_X, SLOW)),
        ("통", "놓기", "그리퍼 놓기", release),
        ("통", "물러나기", f"빈손으로 똑바로 {LIFT:g} mm 올라오기", lambda: line(up, SLOW)),
        ("통", "물러나기", f"똑바로 통 위 높은 곳(Z {HIGH_Z:g})까지 올라오기", lambda: line(high, FAST)),
        ("", "복귀", f"시작좌표 위(Z {START_UP_Z:g})로 이동", lambda: joint(start_up_j)),
        ("", "복귀", "똑바로 내려와 시작좌표로", lambda: line(start_x, FAST)),
    ]
    print(f"\n{'실제 로봇' if real else '가상 로봇 (그리퍼는 안 움직임)'} | 섞는 곳 {MIX_XYZ} | Ctrl+C = 멈춤")
    for i, (bottle, kind, name, action) in enumerate(steps, 1):
        t_wait = time.monotonic()
        if not auto or i == 1:
            input(f"[{i}/{len(steps)}] {name}  - Enter 를 누르면 진행")
        else:
            print(f"[{i}/{len(steps)}] {name}", flush=True)
        log.begin(i, name, bottle, kind, time.monotonic() - t_wait)
        collision.step(node, dr, name, action)
        log.end("완료", now_j())
    print("완료", flush=True)


def write_run(log, result, error, note):
    total = time.monotonic() - log.t0
    per = lambda kind: sum(r[2] for r in log.rows if r[1] == kind)
    row = {"실행ID": log.id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
           "로봇": log.mode, "auto": int(log.auto), "결과": result, "오류/중단 내용": error,
           "끝낸 단계 수": len(log.rows), "전체 시간(s)": r2(total),
           "로봇 동작 시간(s)": r2(sum(r[2] for r in log.rows)), "Enter 대기(s)": r2(sum(r[3] for r in log.rows)),
           "경로 검사(s)": r2(log.check_s), "섞기 시간(s)": r2(per("섞기")),
           "잡은 폭(mm)": r2(log.grip.get("통")), "놓은 폭(mm)": r2(log.release.get("통")),
           "최대 위치 오차(mm)": r2(log.pos_max), "최대 자세 오차(deg)": r2(log.rot_max),
           "재시도 합계": sum(r[4] for r in log.rows), "최대 |J3|(deg)": r2(log.j3_max),
           "J6 회전(deg)": TWIST_DEG, "J6 속도(deg/s)": TWIST_VEL, "J6 가속도(deg/s^2)": TWIST_ACC,
           "섞기 횟수": TWIST_REPEAT, "섞는 곳": " ".join(f"{v:g}" for v in MIX_XYZ), "메모": note}
    append_csv("shake_runs.csv", row)
    return row


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("shake_move", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    code = 1
    log = RunLog("auto" in sys.argv[1:], prefix="shake_")
    sig = run_signal.RunSignal("shake_move").start()    # /labter/run 신호: 수집기가 그동안 녹화
    result, error = "오류", ""
    try:
        run(node, log.auto, log)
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
        note = ""
        if result == "완료":
            try:
                note = input("메모 (관찰한 것. 없으면 Enter): ").strip()
            except (KeyboardInterrupt, EOFError):
                pass
        try:
            row = write_run(log, result, error, note)
            print(f"기록: shake_runs.csv, shake_steps.csv  (전체 {row['전체 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
