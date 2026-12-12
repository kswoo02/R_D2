# -*- coding: utf-8 -*-
# ============================================================
# collision: 충돌로 로봇이 멈췄을 때 사람이 확인하고 Enter 를 누르면 복구해서 이어서 함
#   - 충돌 감지는 제어기가 함 (알람 7060 등). 제어기가 로봇을 세우면 상태가 서보 꺼짐(3)이나 안전 정지(5)가 됨
#   - 이 파일은 그 상태를 알아채고, Enter 를 받으면 서보 켜기/안전 정지 해제 -> 자동 모드로 되돌림
#     (labter key_move 의 복구 순서와 같음. 한계 위반(9, 10)은 관절을 되돌려야 해서 여기서 하지 않음)
#   - 그리퍼는 건드리지 않음 (잡은 병·뚜껑은 잡은 채 그대로)
#   - (labter 는 rokey 에 의존하지 않아서 rokey/rokey/collision.py 를 그대로 복사해 둠. 고칠 때 둘 다 고칠 것)
#   - pour_move, lid_close, shake_move, labter lid_open 이 같이 씀:
#       finish() 에서 멈춘 것을 알면 recover() 후 같은 목표를 다시 보냄 (이동 1개만 다시)
#       step() 은 이동이 아닌 동작(그리퍼, 힘 제어 등) 중에 멈춘 경우 그 단계를 처음부터 다시 함
# ============================================================
import time

import rclpy

STATES = {0: "초기화 중", 1: "대기", 2: "움직이는 중", 3: "서보 꺼짐", 4: "자유모드(티칭)", 5: "안전 정지",
          6: "비상정지", 7: "홈 이동 중", 8: "복구 모드", 9: "안전 정지(한계 위반)", 10: "서보 꺼짐(한계 위반)",
          15: "준비 안 됨"}
# 충돌 등으로 멈춘 상태 -> (set_robot_control 값, 하는 일). 6(비상정지)은 버튼을 풀면 3 이 됨
FIX = {3: (3, "서보 켜기"), 5: (2, "안전 정지 해제")}
STOPPED = set(FIX) | {6}
ALARMS = {7060: "충돌 감지"}
# 주의: full_process auto 는 "Enter 를 누르면 진행" 이 들어간 질문을 건너뜀. 여기 질문에는 그 말을 넣지 않음
ASK = "   주변을 확인했으면 Enter: 로봇을 복구하고 멈춘 동작을 이어서 함  (그만두려면 Ctrl+C, 잡은 채 멈춤)"

count = [0]   # 이번 실행에서 복구한 횟수


def _call(node, cli, req, timeout=3.0):
    if not cli.wait_for_service(timeout_sec=2.0):
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result() if fut.done() else None


def last_alarm(node):
    """마지막 알람 '번호 이름 내용'. 못 읽으면 '' (get_last_alarm 은 응답이 없으면 계속 기다려서 직접 부름)"""
    from dsr_msgs2.srv import GetLastAlarm
    r = _call(node, node.create_client(GetLastAlarm, "dsr_controller2/system/get_last_alarm"), GetLastAlarm.Request())
    if r is None:
        return ""
    a = r.log_alarm
    text = " ".join(p for p in a.param if p).strip()
    return f"알람 {a.index}" + (f" {ALARMS[a.index]}" if a.index in ALARMS else "") + (f" ({text})" if text else "")


def stopped(dr):
    return dr.get_robot_state() in STOPPED


def recover(node, dr, what):
    """멈춘 이유를 보여 주고, Enter 를 받으면 대기 상태 + 자동 모드로 되돌림. 안 되면 다시 Enter 를 기다림"""
    from dsr_msgs2.srv import SetRobotControl
    control = node.create_client(SetRobotControl, "dsr_controller2/system/set_robot_control")
    st = dr.get_robot_state()
    print(f"\n!! {what} 중 로봇이 멈춤: {STATES.get(st, st)}  {last_alarm(node)} !!\n"
          f"   충돌이면 사람·물건을 로봇에서 떼어 내세요. 그리퍼는 잡은 채 그대로 둠", flush=True)
    while True:
        input(ASK)
        for _ in range(4):
            st = dr.get_robot_state()
            if st == 1 or st not in FIX:
                break
            ctl, name = FIX[st]
            print(f"   {name}...", flush=True)
            _call(node, control, SetRobotControl.Request(robot_control=ctl))
            t0 = time.monotonic()
            while dr.get_robot_state() == st and time.monotonic() - t0 < 8.0:
                time.sleep(0.2)
        if st == 1:
            if dr.set_robot_mode(1) == 0:
                break
            print("   !! 자동 모드로 바꾸지 못함: 펜던트 확인 후 다시 Enter", flush=True)
        elif st == 6:
            print("   !! 비상정지 중: 비상정지 버튼을 돌려서 푼 뒤 다시 Enter", flush=True)
        else:
            print(f"   !! 복구하지 못함 (상태: {STATES.get(st, st)}): 펜던트에서 복구한 뒤 다시 Enter", flush=True)
    count[0] += 1
    print(f"   복구됨 (대기, 자동 모드). 이어서 함", flush=True)


def check(node, dr, what):
    """멈춰 있으면 복구. 멈춰 있었으면 True"""
    if stopped(dr):
        recover(node, dr, what)
        return True
    return False


def step(node, dr, name, action, after=None):
    """단계 실행. 그 사이 로봇이 멈춰 오류가 나면 복구한 뒤 단계를 처음부터 다시 함.
    로봇이 멈춘 것이 아닌 오류는 그대로 올림. after: 복구한 뒤 다시 하기 전에 부를 정리(순응제어 끄기 등)"""
    check(node, dr, name)
    while True:
        try:
            return action()
        except RuntimeError as e:
            if not stopped(dr):
                raise
            print(f"   ({e})", flush=True)
            recover(node, dr, name)
            if after:
                after()
            print(f"   [{name}] 이 단계를 처음부터 다시 함", flush=True)
