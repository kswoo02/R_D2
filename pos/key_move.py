# ============================================================
# key_move: 키보드로 로봇팔을 조금씩 움직이기
# !! 주의: 로봇이 움직임 !! 주변을 비우고, 비상정지 버튼에 손을 둘 것
# 스페이스바는 프로그램으로 멈추는 "급정지"임. 진짜 비상정지 버튼을 대신하지 못함
#
# [준비] 터미널 1: 로봇 연결 (서보가 켜짐)
#   unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
#   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
#   source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
#   sodreal
#   -> "Configured and activated dsr_controller2" 가 나올 때까지 대기
#
# [실행] 터미널 2 (이 터미널 창이 선택돼 있어야 키가 먹음, 영문 입력 상태로)
#   unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
#   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
#   source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
#   python3 ~/STAR/key_move.py
#
# [키] 톡 누르면 조금만 이동하고 멈춤. 누르고 있으면 부드럽게 계속 가고, 손을 떼면 멈춤
#   스페이스 : 급정지 + 잠금 (Enter 를 눌러야 다시 움직임)
#   0        : 지금 위치를 기준점으로 저장 (key_move_ref.json, 껐다 켜도 유지)
#   Tab      : 현재 좌표 + 기준점에서의 상대좌표 출력, 토픽 발행 (/dsr01/now_posj, /dsr01/now_posx)
#   W / S    : 앞 / 뒤      A / D : 왼쪽 / 오른쪽     R / F : 위 / 아래
#   U / J    : RX + / -     I / K : RY + / -          O / L : RZ + / -
#   1 ~ 6    : 관절 선택    + / - : 선택한 관절 회전
#   [ / ]    : 속도 낮추기 / 높이기 (0 ~ 100, 10씩. 0이면 움직이지 않음)
#   , / .    : 톡 눌렀을 때 이동량 줄이기 / 늘리기 (0.1, 0.2, 0.5, 1, 2, 5, 10, 20 mm)
#              0.5 이하는 정밀 단계: 빠르게 눌러도 누른 횟수만큼 가고, 누르고 있으면 한 칸씩 반복
#   G / H    : 그리퍼 오므리기 / 벌리기. 누르는 동안만 조금씩 움직이고, 떼면 그 폭에서 멈춤
#              물체를 잡으면 '잡음' 이 나오고 스스로 멈춤. GRIP_MAX 넘게는 벌어지지 않음
#   7 / 8    : 그리퍼가 한 번에 움직이는 양 줄이기 / 늘리기 (0.5, 1, 2, 5, 10 mm)
#   Z / X    : 빈손일 때 영점 / 잡아서 든 뒤 무게 측정
#   M        : 자유모드 준비 (이동 키 잠금 + 수동 모드). 로봇의 자유모드 버튼을 누른 채 손으로 밀고,
#              버튼을 놓고 멈춘 뒤 Tab 으로 좌표 확인. 손을 떼고 Enter 를 누르면 자동 모드로 복귀
#   Q        : 종료
#
# [무게 재는 법] 관절 힘으로 추정하는 값이라 저울보다 부정확함 (가벼운 블록은 참고용)
#   1. 블록 위 공중에서 빈손으로 멈춘 뒤 Z (영점)
#   2. 내려가서 G 로 잡고, 영점을 잡은 그 위치까지 다시 올라옴
#   3. 블록이 아무 데도 닿지 않게 멈춘 뒤 X. 여러 번 눌러 비교할 것
#
# [상대좌표 따는 법]
#   1. 시작점(블록 판 위 안전한 높이, 그리퍼가 똑바로 아래)으로 이동
#   2. 0 을 눌러 기준점 저장. 이때 나오는 movej(...) 줄을 코드 맨 앞에 복사
#   3. 이동키로 목표까지 이동 (가까워지면 , 로 이동량을, [ 로 속도를 줄여 맞춤)
#   4. 완전히 멈춘 뒤 Tab -> 나온 movel(...) 줄 중 하나를 코드에 복사
#   5. 다음 목표도 3~4 반복. 기준점은 그대로 유지됨
#   - 절대좌표 줄: 어디서 출발해도 같은 자리로 감
#   - 상대좌표 줄: "지금 위치에서 얼마나" 이므로 반드시 기준점에서 출발해야 맞음.
#     목표가 여러 개면 목표마다 기준점으로 돌아온 뒤 실행
#   - 베이스 기준: Z + 가 위쪽 / 툴 기준: Z + 가 그리퍼가 뻗은 쪽(아래를 보면 내려감)
#   - 목표로 바로 직선 이동하므로, 사이에 블록이 있으면 위로 간 뒤 내려가게 나눌 것
#
# [방향] 로봇을 마주 보고 선 사람 기준 (앞 = 로봇 쪽). 로봇 뒤에서 조작하면 FACING_ROBOT = False
# [속도] 100 일 때의 실제 속도는 아래 MAX_MM_S, MAX_DEG_S
# [제한] TCP 높이가 MIN_Z 아래로 가는 이동은 거부. TCP 끝만 검사하므로
#        그리퍼 몸통이나 팔이 부딪히는 것까지는 막지 못함
# ============================================================
import json
import os
import select
import socket
import struct
import sys
import termios
import time
import tty
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from dsr_msgs2.srv import (CheckMotion, GetCurrentPosx, GetRobotState, GetRobotSystem, GetToolForce, MoveJoint, MoveLine,
                           MoveStop, SetCtrlBoxDigitalOutput, SetCurrentTcp, SetCurrentTool, SetRobotMode)

# ===== 설정 =====
ROBOT_ID = "dsr01"
TOOL, TCP = "Tool Weight", "GripperDA_v1"
MIN_Z = 60.0             # TCP 최저 높이(mm)
MIN_R = 250.0            # 로봇 중심축에서 TCP 까지 최소 수평 거리(mm)
FACING_ROBOT = True      # True: 로봇을 마주 보고 섬 / False: 로봇 뒤에서 같은 방향을 봄
STEPS = [(0.1, 0.05), (0.2, 0.1), (0.5, 0.2),
         (1.0, 0.5), (2.0, 1.0), (5.0, 2.0), (10.0, 5.0), (20.0, 10.0)]  # 톡 눌렀을 때 이동량 (mm, deg)
START_STEP = 5                # 시작 이동량: STEPS[5] = 5mm
FINE_MM = 0.5                 # 이동량이 이 값 이하면 정밀 단계
WEIGH_SEC = 2.0               # 무게를 잴 때 힘을 평균 내는 시간(s)
FINE_QUEUE = 5                # 정밀 단계에서 움직이는 동안 모아 두는 누름 횟수 상한
MAX_MM_S, MAX_DEG_S = 100.0, 30.0  # 속도 100 일 때 직선(mm/s), 회전과 관절(deg/s)
START_SPEED = 40              # 시작 속도 (0 ~ 100)
ACC_L, ACC_R = 200.0, 60.0    # 가속: 직선(mm/s2), 회전과 관절(deg/s2)
HOLD_MM, HOLD_DEG = 100.0, 30.0  # 누르고 있을 때 한 번에 보내는 최대 거리. 프로그램이 죽어도 여기까지만 감
# 그리퍼 (OnRobot RG2, Compute Box 에 랜으로 직접 연결)
RG_IP, RG_PORT, RG_UNIT = "192.168.1.1", 502, 65
GRIP_STEPS = [0.5, 1.0, 2.0, 5.0, 10.0]   # 한 번에 움직이는 양(mm)
START_GRIP_STEP = 2           # 시작: GRIP_STEPS[2] = 2mm
GRIP_FORCE, OPEN_FORCE = 20.0, 10.0       # 오므릴 때 / 벌릴 때 힘(N), RG2 최대 40
GRIP_MAX = 50.0               # 이 폭(mm)보다 크게는 벌리지 않음 (옆 블록을 밀지 않게)

REF_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "key_move_ref.json")
JOINTS = [f"joint_{i}" for i in range(1, 7)]
BASE, FLANGE = "base_link", "link_6"
SIGN = -1 if FACING_ROBOT else 1
MOVES = {"w": (0, SIGN), "s": (0, -SIGN), "a": (1, SIGN), "d": (1, -SIGN), "r": (2, 1), "f": (2, -1)}
TURNS = {"u": (0, 1), "j": (0, -1), "i": (1, 1), "k": (1, -1), "o": (2, 1), "l": (2, -1)}
HELP = """
  스페이스: 급정지(잠금)   Enter: 잠금 해제   Q: 종료
  0: 기준점 저장   Tab: 좌표 + 기준점에서의 상대좌표
  W/S: 앞/뒤   A/D: 왼쪽/오른쪽   R/F: 위/아래
  U/J: RX +/-   I/K: RY +/-   O/L: RZ +/-
  1~6: 관절 선택   +/-: 관절 회전   [ / ]: 속도 -/+ (0~100)   , / .: 이동량 -/+
  G/H: 그리퍼 오므리기/벌리기 (누르는 동안만)   7/8: 그리퍼 이동량 -/+
  Z: 빈손 영점   X: 무게 측정
  M: 자유모드 준비 (손으로 밀기)   Enter: 자유모드 끝
  톡 누르면 조금만, 누르고 있으면 계속 이동 (손을 떼면 멈춤)"""


class Gripper:
    """Compute Box 와 Modbus TCP 로 통신. 폭은 손가락 끝 보정이 포함된 값(mm)"""
    BUSY, GRIPPED, LATCHED = 0x01, 0x02, 0x7C

    def ask(self, pdu):
        with socket.create_connection((RG_IP, RG_PORT), timeout=0.5) as s:
            s.settimeout(0.5)
            s.sendall(struct.pack(">HHHB", 1, 0, len(pdu) + 1, RG_UNIT) + pdu)
            head = self.recv(s, 8)
            if head[7] & 0x80:
                raise RuntimeError(f"그리퍼가 요청을 거부함 (코드 {self.recv(s, 1)[0]})")
            return self.recv(s, struct.unpack(">H", head[4:6])[0] - 2)

    @staticmethod
    def recv(s, n):
        data = b""
        while len(data) < n:
            part = s.recv(n - len(data))
            if not part:
                raise OSError("그리퍼 연결이 끊김")
            data += part
        return data

    def read(self, address):
        return struct.unpack(">H", self.ask(struct.pack(">BHH", 3, address, 1))[1:3])[0]

    def status(self):
        return self.read(268)

    def width(self):
        return self.read(275) / 10.0

    def move(self, width, force):
        self.ask(struct.pack(">BHHBHHH", 16, 0, 3, 6, int(round(force * 10)), int(round(width * 10)), 16))

    def stop(self):
        self.ask(struct.pack(">BHH", 6, 2, 8))


class Stopped(Exception):
    pass


class Quit(Exception):
    pass


def rot_axis(axis, q):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(q) * k + (1 - np.cos(q)) * k @ k


def tf(r, p):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, p
    return t


def posx_to_tf(p):  # mm, ZYZ deg
    a, b, c = np.radians(p[3:6])
    z, y = (0, 0, 1), (0, 1, 0)
    return tf(rot_axis(z, a) @ rot_axis(y, b) @ rot_axis(z, c), p[:3])


def tf_to_posx(t):
    r = t[:3, :3]
    b = np.arctan2(np.hypot(r[0, 2], r[1, 2]), r[2, 2])
    if np.sin(b) > 1e-4:
        a, c = np.arctan2(r[1, 2], r[0, 2]), np.arctan2(r[2, 1], -r[2, 0])
    else:
        a, c = np.arctan2(-r[0, 1], r[1, 1]), 0.0
    return [float(v) for v in (*t[:3, 3], *np.degrees([a, b, c]))]


def relative(ref, now):
    # 기준점 -> 현재. (베이스 기준 XYZ 차이, 툴 기준 posx, 두 자세의 각도 차이)
    t0, t1 = posx_to_tf(ref), posx_to_tf(now)
    rel = np.linalg.inv(t0) @ t1
    angle = float(np.degrees(np.arccos(np.clip((np.trace(rel[:3, :3]) - 1) / 2, -1, 1))))
    tool = tf_to_posx(rel)
    if angle < 0.1:
        tool[3:6] = [0.0, 0.0, 0.0]
    return [float(v) for v in t1[:3, 3] - t0[:3, 3]], tool, angle


def nums(values):
    return ", ".join(f"{round(float(v), 2) + 0.0:.2f}" for v in values)


def label(names, values, unit):
    return " | ".join(f"{n}: {round(float(v), 2) + 0.0:.2f} {unit}" for n, v in zip(names, values))


class KeyMove:
    def __init__(self, node, fd):
        self.node, self.fd = node, fd
        self.q, self.q_time, self.still_since = None, 0.0, time.monotonic()
        self.q_ref = None
        self.chain = None
        self.locked = False
        self.moving = False
        self.ref = self.load_ref()
        self.zero = None         # 빈손일 때 (Fz, posx)
        self.joint, self.step, self.speed = 0, START_STEP, START_SPEED
        self.last_key, self.last_time, self.repeat = None, 0.0, 0
        self.gap = 99.0
        self.collect, self.pending = None, 0   # 정밀 단계에서 이동 중에 더 누른 횟수
        self.goal = None         # 마지막 정밀 이동의 목표 (읽기 오차가 쌓이지 않게)
        self.blocked = False     # 누른 채로 한 번 멈췄으면, 손을 뗄 때까지 다시 움직이지 않음
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "robot_description", self.on_urdf, latched)
        node.create_subscription(JointState, "joint_states", self.on_joint, 10)
        self.pub_j = node.create_publisher(Float64MultiArray, "now_posj", 10)
        self.pub_x = node.create_publisher(Float64MultiArray, "now_posx", 10)
        p = "dsr_controller2/"
        self.mode = node.create_client(SetRobotMode, p + "system/set_robot_mode")
        self.state = node.create_client(GetRobotState, p + "system/get_robot_state")
        self.tool = node.create_client(SetCurrentTool, p + "tool/set_current_tool")
        self.tcp = node.create_client(SetCurrentTcp, p + "tcp/set_current_tcp")
        self.posx = node.create_client(GetCurrentPosx, p + "aux_control/get_current_posx")
        self.check = node.create_client(CheckMotion, p + "motion/check_motion")
        self.movel = node.create_client(MoveLine, p + "motion/move_line")
        self.movej = node.create_client(MoveJoint, p + "motion/move_joint")
        self.force = node.create_client(GetToolForce, p + "aux_control/get_tool_force")
        self.system = node.create_client(GetRobotSystem, p + "system/get_robot_system")
        self.rg, self.rg_step, self.rg_ready = Gripper(), START_GRIP_STEP, False
        self.rg_moving = False
        self.free, self.free_state, self.free_time = False, None, 0.0   # 자유모드(수동 모드) 상태
        self.out = node.create_client(SetCtrlBoxDigitalOutput, p + "io/set_ctrl_box_digital_output")
        self.stop_cli = node.create_client(MoveStop, p + "motion/move_stop")

    # ---------- 로봇 상태 ----------
    def on_urdf(self, msg):
        by_child = {j.find("child").get("link"): j for j in ET.fromstring(msg.data).findall("joint")}
        chain, link = [], FLANGE
        while link != BASE:
            j = by_child.get(link)
            if j is None:
                return
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            r, p, y = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            rm = rot_axis((0, 0, 1), y) @ rot_axis((0, 1, 0), p) @ rot_axis((1, 0, 0), r)
            ax = j.find("axis")
            axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else [1, 0, 0]
            idx = JOINTS.index(j.get("name")) if j.get("name") in JOINTS else None
            chain.insert(0, (tf(rm, np.array(xyz) * 1000.0), axis, idx))
            link = j.find("parent").get("link")
        self.chain = chain

    def on_joint(self, msg):
        if sorted(msg.name) != JOINTS:   # 그리퍼까지 합친 메시지는 제외
            return
        pos = dict(zip(msg.name, msg.position))
        q = np.array([pos[n] for n in JOINTS])
        now = time.monotonic()
        # 직전 값이 아니라 기준 자세와 비교: 아주 천천히 움직여도 '멈춤'으로 착각하지 않게
        if self.q_ref is None or np.max(np.abs(q - self.q_ref)) > 2e-4:
            self.still_since, self.q_ref = now, q
        self.q, self.q_time = q, now

    def flange(self, q):
        t = np.eye(4)
        for origin, axis, idx in self.chain:
            t = t @ origin
            if idx is not None:
                t = t @ tf(rot_axis(axis, q[idx]), [0, 0, 0])
        return t

    # ---------- 키 입력 ----------
    def read_key(self):
        # 스페이스와 Ctrl+C 는 언제나 최우선. 그 밖에는 한 종류의 키만 눌렸을 때만 인정
        if not select.select([self.fd], [], [], 0)[0]:
            return None
        data = os.read(self.fd, 1024)
        if not data:
            raise Quit
        if b" " in data:
            self.stop()
            raise Stopped
        if b"\x1b" in data or len(set(data)) != 1:   # 화살표, 한글, 붙여넣기 등은 무시
            return None
        if data[0] >= 128:
            return None
        key, now = chr(data[0]).lower(), time.monotonic()
        # 키보드 자동 반복(약 30ms 간격)인지 구분: 사람이 연타해도 이보다 빠를 수 없음
        self.gap = now - self.last_time if key == self.last_key else 99.0
        same = self.gap < 0.08
        self.repeat = self.repeat + len(data) if same else 1
        if not same:
            self.blocked = False
            if key == self.collect:
                self.pending = min(FINE_QUEUE, self.pending + 1)
        self.last_key, self.last_time = key, now
        return key

    def held(self, key):
        return self.last_key == key and self.repeat >= 3 and time.monotonic() - self.last_time < 0.12

    def pump(self, cond, timeout):
        # 기다리는 동안에도 스페이스/Q 는 바로 처리하고, 다른 키는 버림 (명령이 쌓이지 않음)
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                return False
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if self.read_key() == "q":
                raise Quit
        return True

    def call(self, client, req, timeout=3.0):
        fut = client.call_async(req)
        if not self.pump(fut.done, timeout):
            raise RuntimeError(f"응답 없음: {client.srv_name}")
        return fut.result()

    # ---------- 정지 ----------
    def stop(self):
        # 이동 명령보다 먼저 도착하는 경우까지 막으려고, 멈춘 것이 확인될 때까지 반복해서 보냄
        self.locked = True
        if self.rg_moving:
            self.gripper_halt()
            self.rg_moving = False
        start, sent, ok = time.monotonic(), 0.0, False
        futs = []
        while time.monotonic() - start < 3.0:
            now = time.monotonic()
            if now - sent > 0.1:
                futs.append(self.stop_cli.call_async(MoveStop.Request(stop_mode=1)))  # DR_QSTOP
                sent = now
            rclpy.spin_once(self.node, timeout_sec=0.01)
            ok = any(f.done() and f.result() and f.result().success for f in futs)
            fresh = now - self.q_time < 0.5
            if now - start > 0.5 and ok and fresh and now - self.still_since > 0.2:
                break
        else:
            print("!! 정지를 확인하지 못함: 비상정지 버튼을 누르세요 !!", flush=True)
            return
        self.moving = False
        print("[급정지] 멈춤. 다시 움직이려면 Enter", flush=True)

    # ---------- 이동 ----------
    def wait_rest(self, timeout, least=0.2, still=0.1):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            idle = self.call(self.check, CheckMotion.Request()).status == 0
            if idle and time.monotonic() - t0 > least and time.monotonic() - self.still_since > still:
                return True
            self.pump(lambda: False, 0.03)
        return False

    def current(self):
        res = self.call(self.posx, GetCurrentPosx.Request(ref=0))
        if not res.success or not res.task_pos_info:
            raise RuntimeError("현재 좌표를 읽지 못함")
        return list(res.task_pos_info[0].data[:6])

    def ready(self):
        if self.locked:
            print("잠겨 있음: Enter 를 눌러 해제", flush=True)
            return False
        if self.q is None or time.monotonic() - self.q_time > 0.5:
            print("관절 값이 안 들어옴: 로봇 연결 확인", flush=True)
            return False
        st = self.call(self.state, GetRobotState.Request()).robot_state
        if st != 1 or self.call(self.check, CheckMotion.Request()).status != 0:
            print(f"로봇이 대기 상태가 아님 (state={st}): 다른 프로그램이나 펜던트 확인", flush=True)
            return False
        return True

    def allowed(self, now, targets, quiet=False):
        # 제한 밖으로 가는 이동은 거부. 이미 밖이면 돌아오는 방향만 허용
        for t in targets:
            if t[2] < MIN_Z and t[2] < now[2] - 0.01:
                if not quiet:
                    print(f"거부: 높이 Z {t[2]:.1f} < 최저 {MIN_Z:.0f} mm", flush=True)
                return False
            r0, r1 = np.hypot(now[0], now[1]), np.hypot(t[0], t[1])
            if r1 < MIN_R and r1 < r0 - 0.01:
                if not quiet:
                    print(f"거부: 로봇 중심에 너무 가까움 ({r1:.0f} < {MIN_R:.0f} mm)", flush=True)
                return False
        return True

    def run(self, client, req, name):
        self.moving = True
        if not self.call(client, req).success:
            raise RuntimeError("로봇이 이동 명령을 거부함")
        if not (self.wait_rest(30.0, 0.1, 0.05) if self.fine() else self.wait_rest(30.0)):
            self.stop()
            raise Stopped
        self.moving = False
        p = self.current()
        print(f"{name} -> {label('XYZ', p[:3], 'mm')}", flush=True)

    # ---------- 누르고 있을 때: 부드럽게 계속 이동 ----------
    def glide(self, key):
        # 멀리 있는 목표로 한 번에 이동시키고, 손을 떼면 멈춤. 계속 누르고 있으면 이어서 다음 목표로
        while self.held(key):
            if not self.ready():
                return
            now = self.current()
            base, tcp = posx_to_tf(now), np.linalg.inv(self.flange(self.q)) @ posx_to_tf(now)
            mm_s, deg_s = self.velocity()
            is_joint = key not in MOVES and key not in TURNS

            def pose(f):   # 목표까지 f(0~1) 만큼 간 자세
                m = base.copy()
                if key in MOVES:
                    m[MOVES[key][0], 3] += MOVES[key][1] * HOLD_MM * f
                elif key in TURNS:
                    axis, s = TURNS[key]
                    m[:3, :3] = rot_axis(np.eye(3)[axis], np.radians(s * HOLD_DEG * f)) @ m[:3, :3]
                else:
                    q = self.q.copy()
                    q[self.joint] += np.radians((-1 if key == "-" else 1) * HOLD_DEG * f)
                    m = self.flange(q) @ tcp
                return m

            if not is_joint and self.singular():
                print("특이점 근처: 숫자키와 +/- 로 관절을 먼저 움직이세요", flush=True)
                return
            # 제한(높이, 중심 거리)을 넘지 않는 곳까지만 목표로 잡음
            reach = 0.0
            for f in np.linspace(0.02, 1.0, 50):
                if not self.allowed(now, [pose(f)[:3, 3]], quiet=reach > 0):
                    break
                reach = float(f)
            if reach == 0.0:
                return
            self.moving = True
            if is_joint:
                pos = [0.0] * 6
                pos[self.joint] = (-1.0 if key == "-" else 1.0) * HOLD_DEG * reach
                res = self.call(self.movej, MoveJoint.Request(pos=pos, vel=deg_s, acc=ACC_R, mode=1, sync_type=1))
            else:
                target = tf_to_posx(pose(reach))
                if key in MOVES:
                    target[3:6] = [float(v) for v in now[3:6]]
                res = self.call(self.movel, MoveLine.Request(pos=target, vel=[mm_s, deg_s], acc=[ACC_L, ACC_R],
                                                             ref=0, mode=0, sync_type=1))
            if not res.success:
                raise RuntimeError("로봇이 이동 명령을 거부함")
            t0, arrived, fut = time.monotonic(), False, None
            while self.held(key):
                if time.monotonic() - self.q_time > 0.2:
                    print("관절 값이 끊김: 멈춤", flush=True)
                    break
                if not is_joint and self.singular():
                    print("특이점 근처: 멈춤", flush=True)
                    break
                # 목표 도착 확인. 답을 기다리는 동안에도 손을 뗐는지는 계속 검사
                if fut is None:
                    fut = self.check.call_async(CheckMotion.Request())
                elif fut.done():
                    idle = fut.result() is not None and fut.result().status == 0
                    if idle and time.monotonic() - t0 > 0.3 and time.monotonic() - self.still_since > 0.05:
                        arrived = True
                        break
                    fut = None
                self.pump(lambda: False, 0.02)
            if not arrived:
                self.halt()
                break
            self.moving = False
        p = self.current()
        print(f"멈춤 -> {label('XYZ', p[:3], 'mm')}", flush=True)

    def velocity(self):
        return MAX_MM_S * self.speed / 100.0, MAX_DEG_S * self.speed / 100.0

    def settings(self):
        v = self.velocity()
        s = STEPS[self.step]
        return f"속도: {self.speed} ({v[0]:.0f} mm/s, {v[1]:.0f} deg/s)   이동량: {s[0]:g} mm / {s[1]:g} deg"

    def singular(self):
        return bool(np.any(np.abs(np.degrees(self.q[[2, 4]])) < 10))

    def halt(self):
        # 손을 뗐을 때: 부드러운 정지를 보내고 멈춘 것을 확인. 안 멈추면 급정지
        t0, sent, futs = time.monotonic(), 0.0, []
        while time.monotonic() - t0 < 1.5:
            if time.monotonic() - sent > 0.1:
                futs.append(self.stop_cli.call_async(MoveStop.Request(stop_mode=2)))  # DR_SSTOP
                sent = time.monotonic()
            self.pump(lambda: False, 0.02)
            ok = any(f.done() and f.result() and f.result().success for f in futs)
            if ok and time.monotonic() - t0 > 0.25 and time.monotonic() - self.still_since > 0.1 \
                    and time.monotonic() - self.q_time < 0.5:
                if self.wait_rest(2.0):
                    self.moving = False
                    return
        self.stop()
        raise Stopped

    # ---------- 그리퍼 ----------
    def gripper_ready(self):
        # 처음 한 번: 실제 로봇인지 확인하고, 예전 방식의 출력 신호(1번, 2번)를 끔
        if self.locked:
            print("잠겨 있음: Enter 를 눌러 해제", flush=True)
            return False
        if not self.rg_ready:
            res = self.call(self.system, GetRobotSystem.Request())
            if not res.success or res.robot_system != 0:
                print("가상 로봇이라 그리퍼는 움직이지 않음", flush=True)
                return False
            for index in (1, 2):
                if not self.call(self.out, SetCtrlBoxDigitalOutput.Request(index=index, value=0)).success:
                    raise RuntimeError("출력 신호를 끄지 못함")
            self.rg_ready = True
        return True

    def gripper_ok(self, st):
        if st & Gripper.LATCHED:
            print("그리퍼 안전장치가 잠김: 손가락에 닿은 것을 떼고 그리퍼 전원을 껐다 켜야 함", flush=True)
            return False
        return True

    def gripper(self, key):
        # 한 칸씩 목표 폭을 보내고 도착을 기다림. 누르고 있으면 반복, 떼면 그 칸에서 끝
        if not self.gripper_ready():
            return
        close, sent, note = key == "g", False, ""
        try:
            while True:
                st = self.rg.status()
                if not self.gripper_ok(st):
                    return
                if st & Gripper.BUSY:
                    print("그리퍼가 움직이는 중: 잠시 뒤 다시 누르세요", flush=True)
                    return
                now, step = self.rg.width(), GRIP_STEPS[self.rg_step]
                if close:
                    target = max(0.0, now - step)
                else:
                    target = min(GRIP_MAX, now + step)
                    if target <= now + 0.05:
                        note = f" (최대 {GRIP_MAX:g} mm 제한)"
                        break
                if close and now <= 0.1:
                    note = " (완전히 닫힘)"
                    break
                sent = self.rg_moving = True
                self.rg.move(target, GRIP_FORCE if close else OPEN_FORCE)
                t0 = time.monotonic()
                while True:
                    self.pump(lambda: False, 0.03)
                    st = self.rg.status()
                    if st & Gripper.LATCHED or (not st & Gripper.BUSY and time.monotonic() - t0 > 0.08):
                        break
                    if time.monotonic() - t0 > 3.0:
                        raise RuntimeError("그리퍼가 멈추지 않음")
                sent = self.rg_moving = False
                if not self.gripper_ok(st):
                    return
                if st & Gripper.GRIPPED:
                    note = " - 잡음" if close else " - 벌리다가 무언가에 닿음: 더 벌리지 마세요"
                    break
                if not self.held(key):
                    break
            print(f"그리퍼 폭 {self.rg.width():.1f} mm{note}", flush=True)
        except OSError as e:
            raise RuntimeError(f"그리퍼와 통신 안 됨 ({RG_IP}): {e}")
        finally:
            if sent:                      # 움직이는 도중에 중단됨 (스페이스, Q, 오류)
                self.gripper_halt()
            self.rg_moving = False

    def gripper_halt(self):
        try:
            self.rg.stop()
        except (OSError, RuntimeError):
            print("!! 그리퍼 정지를 확인하지 못함 !!", flush=True)

    def fine(self):
        return STEPS[self.step][0] <= FINE_MM

    def fine_step(self, key):
        # 정밀 단계: 이동 중에 더 누른 횟수를 모아 다음에 한꺼번에 감. 스페이스를 누르면 모두 버림
        n = 1
        try:
            while n:
                self.collect, self.pending = key, 0
                if not (self.joint_step(-1 if key == "-" else 1, n) if key in ("+", "=", "-")
                        else self.task_step(key, n)):
                    return
                n = self.pending or (1 if self.held(key) else 0)
        finally:
            self.collect, self.pending = None, 0

    def start_pose(self):
        # 정밀 단계에서 직전 목표에 그대로 서 있으면, 읽은 값 대신 그 목표에서 이어서 계산
        now = self.current()
        if self.fine() and self.goal is not None:
            _, _, angle = relative(self.goal, now)
            if np.linalg.norm(np.subtract(self.goal[:3], now[:3])) < 0.1 and angle < 0.05:
                return list(self.goal)
        return now

    def task_step(self, key, n=1):
        if not self.ready():
            return False
        if self.singular():
            print("거부: J3 또는 J5 가 0도 근처(특이점). 숫자키와 +/- 로 관절을 먼저 움직이세요", flush=True)
            return False
        now = self.start_pose()
        t = posx_to_tf(now)
        mm, dg = (v * n for v in STEPS[self.step])
        mm_s, deg_s = self.velocity()
        if key in MOVES:
            axis, s = MOVES[key]
            t[axis, 3] += s * mm
            target = [*now]
            target[axis] += s * mm
            name = f"{'XYZ'[axis]} {s * mm:+g} mm"
        else:
            axis, s = TURNS[key]
            t[:3, :3] = rot_axis(np.eye(3)[axis], np.radians(s * dg)) @ t[:3, :3]
            target = tf_to_posx(t)
            name = f"R{'XYZ'[axis]} {s * dg:+g} deg"
        if not self.allowed(now, [target]):
            return False
        self.run(self.movel, MoveLine.Request(pos=[float(v) for v in target], vel=[mm_s, deg_s],
                                                  acc=[ACC_L, ACC_R],
                                                  ref=0, mode=0, sync_type=1), name)
        self.goal = list(target)
        return True

    def joint_step(self, s, n=1):
        if not self.ready():
            return False
        now = self.current()
        dg = s * n * STEPS[self.step][1]
        tcp = np.linalg.inv(self.flange(self.q)) @ posx_to_tf(now)
        ends = []
        for f in (0.25, 0.5, 0.75, 1.0):
            q = self.q.copy()
            q[self.joint] += np.radians(dg * f)
            ends.append((self.flange(q) @ tcp)[:3, 3])
        if not self.allowed(now, ends):
            return False
        else:
            pos = [0.0] * 6
            pos[self.joint] = float(dg)
            self.run(self.movej, MoveJoint.Request(pos=pos, vel=self.velocity()[1], acc=ACC_R, mode=1, sync_type=1),
                     f"J{self.joint + 1} {dg:+g} deg")
        self.goal = None
        return True

    def load_ref(self):
        try:
            with open(REF_FILE) as f:
                d = json.load(f)
            ref = {k: [float(v) for v in d[k]] for k in ("posj", "posx")}
            return ref if all(len(v) == 6 for v in ref.values()) else None
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def still(self):
        if self.q is None or time.monotonic() - self.q_time > 0.5:
            print("관절 값이 안 들어옴: 로봇 연결 확인", flush=True)
        elif not self.pump(lambda: time.monotonic() - self.still_since > 0.2, 1.0):
            print("로봇이 움직이는 중: 멈춘 뒤 다시 누르세요", flush=True)
        else:
            return True
        return False

    def save_ref(self):
        if not self.still():
            return
        self.ref = {"posj": [round(float(v), 3) for v in np.degrees(self.q)],
                    "posx": [round(float(v), 3) for v in self.current()]}
        try:
            with open(REF_FILE, "w") as f:
                json.dump(self.ref, f)
            print("기준점 저장함", flush=True)
        except OSError as e:
            print(f"기준점을 파일에 저장하지 못함 (이번 실행에서만 유지): {e}", flush=True)
        print("  [위치] " + label("XYZ", self.ref["posx"][:3], "mm"))
        print("  [자세] " + label("ABC", self.ref["posx"][3:6], "deg"))
        print(f"  [코드] movej(posj({nums(self.ref['posj'])}), vel=30, acc=30)", flush=True)

    def show(self):
        if not self.still():
            return
        p, j = self.current(), np.degrees(self.q).tolist()
        self.pub_j.publish(Float64MultiArray(data=j))
        self.pub_x.publish(Float64MultiArray(data=[float(v) for v in p]))
        print("  [관절] " + label([f"J{i}" for i in range(1, 7)], j, "deg"))
        print("  [위치] " + label("XYZ", p[:3], "mm"))
        print("  [자세] " + label("ABC", p[3:6], "deg"))
        print(f"  [절대] movel(posx({nums(p)}), vel=30, acc=60, ref=DR_BASE)")
        if self.ref is None:
            print("  [상대] 기준점 없음: 시작점에서 0 을 누르면 나옴", flush=True)
            return
        base, tool, angle = relative(self.ref["posx"], p)
        rel = "vel=30, acc=60, ref={}, mod=DR_MV_MOD_REL)"
        print("  [상대 베이스] " + label("XYZ", base, "mm"))
        if angle < 0.1:
            print(f"     movel(posx({nums(base)}, 0, 0, 0), " + rel.format("DR_BASE"))
        else:
            print(f"     그리퍼 방향이 기준점과 {angle:.1f}도 다름: 절대 또는 툴 기준 줄을 쓰세요")
        print("  [상대 툴] " + label("XYZ", tool[:3], "mm"))
        print(f"     movel(posx({nums(tool)}), " + rel.format("DR_TOOL"), flush=True)

    # ---------- 무게 ----------
    def read_fz(self):
        # 베이스 기준 Z 힘(N)을 WEIGH_SEC 동안 평균. (평균, 흔들림)
        self.pump(lambda: False, 0.5)          # 흔들림이 가라앉게
        vals, end = [], time.monotonic() + WEIGH_SEC
        while time.monotonic() < end:
            r = self.call(self.force, GetToolForce.Request(ref=0))
            if not r.success:
                raise RuntimeError("힘 값을 읽지 못함")
            vals.append(float(r.tool_force[2]))
            self.pump(lambda: False, 0.02)
        if time.monotonic() - self.still_since < WEIGH_SEC:
            raise RuntimeError("재는 동안 로봇이 움직임: 다시 하세요")
        return float(np.mean(vals)), float(np.std(vals))

    def set_zero(self):
        if not self.still():
            return
        print("영점 잡는 중... (빈손, 공중)", flush=True)
        fz, sd = self.read_fz()
        self.zero = (fz, self.current())
        print(f"영점 저장함 (흔들림 ±{sd / 9.81 * 1000:.0f} g). 잡고 이 위치로 돌아와 X 를 누르세요", flush=True)

    def weigh(self):
        if self.zero is None:
            print("영점 없음: 빈손으로 공중에서 Z 를 먼저 누르세요", flush=True)
            return
        if not self.still():
            return
        print("무게 재는 중...", flush=True)
        fz, sd = self.read_fz()
        f0, pose = self.zero
        n = f0 - fz                            # 무게는 아래로(-Z) 당김
        print(f"  [무게] {n / 9.81 * 1000:.0f} g ({n:.2f} N), 흔들림 ±{sd / 9.81 * 1000:.0f} g", flush=True)
        base, _, angle = relative(pose, self.current())
        if np.linalg.norm(base) > 5.0 or angle > 1.0:
            print(f"  주의: 영점 위치에서 {np.linalg.norm(base):.0f} mm, {angle:.1f}도 벗어남. 오차가 커질 수 있음", flush=True)
        if n < 0:
            print("  주의: 음수로 나옴. 블록이 어딘가에 닿았거나 측정 오차보다 가벼움", flush=True)

    # ---------- 실행 ----------
    def setup(self):
        for c in (self.stop_cli, self.mode, self.state, self.tool, self.tcp, self.posx,
                  self.check, self.movel, self.movej, self.out):
            while not self.pump(c.service_is_ready, 2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        if not self.pump(lambda: self.q is not None and self.chain is not None, 10.0):
            print("관절 값이나 로봇 모델이 안 들어옴: 로봇 연결 확인", flush=True)
            return False
        if self.call(self.state, GetRobotState.Request()).robot_state != 1:
            print("로봇이 대기 상태가 아님: 펜던트 확인", flush=True)
            return False
        # 툴/TCP 는 수동 모드(0)에서만 설정됨. 설정 후 자동 모드(1)로 복귀
        self.call(self.mode, SetRobotMode.Request(robot_mode=0))
        tool = self.call(self.tool, SetCurrentTool.Request(name=TOOL)).success
        tcp = self.call(self.tcp, SetCurrentTcp.Request(name=TCP)).success
        auto = self.call(self.mode, SetRobotMode.Request(robot_mode=1)).success
        print(f"tool={tool} tcp={tcp} auto_mode={auto}", flush=True)
        if not (tool and tcp and auto):
            print("설정 실패: 움직이지 않고 종료", flush=True)
        return tool and tcp and auto

    def handle(self, key):
        motion = key in MOVES or key in TURNS or key in ("+", "=", "-")
        if motion and self.speed == 0:
            if self.repeat < 2:
                print("속도가 0: ] 로 올리세요", flush=True)
            return
        if motion and self.fine():
            if self.repeat == 1 or self.held(key):
                self.fine_step(key)
            return
        if motion and self.repeat == 1 and self.gap < 0.8:
            # 같은 키가 곧바로 또 옴: 연타인지, 누르고 있어서 반복이 시작된 것인지 잠깐 확인
            self.pump(lambda: self.repeat >= 3 or self.last_key != key, 0.1)
        if key in "gh":
            if self.repeat == 1 or (self.held(key) and not self.blocked):
                self.blocked = self.repeat > 1
                self.gripper(key)
                self.blocked = self.repeat > 1   # 잡았거나 한계면, 손을 뗐다 다시 눌러야 움직임
            return
        if key in "78":
            if self.repeat == 1:
                self.rg_step = min(len(GRIP_STEPS) - 1, max(0, self.rg_step + (1 if key == "8" else -1)))
                print(f"그리퍼 이동량: {GRIP_STEPS[self.rg_step]:g} mm", flush=True)
            return
        if self.repeat >= 2:             # 키를 누르고 있는 중
            if motion and not self.blocked and self.held(key):
                self.blocked = True
                self.glide(key)
            return                       # 이동 외의 키는 누르고 있어도 한 번만
        if key in MOVES or key in TURNS:
            self.task_step(key)
        elif key in ("+", "=", "-"):
            self.joint_step(-1 if key == "-" else 1)
        elif key in "123456":
            self.joint = int(key) - 1
            print(f"관절 J{key} 선택", flush=True)
        elif key in "[]":
            self.speed = min(100, max(0, self.speed + (10 if key == "]" else -10)))
            print(self.settings(), flush=True)
        elif key == "z":
            self.set_zero()
        elif key == "x":
            self.weigh()
        elif key == "0":
            self.save_ref()
        elif key in ",.":
            self.step = min(len(STEPS) - 1, max(0, self.step + (1 if key == "." else -1)))
            print(self.settings(), flush=True)
        elif key == "\t":
            self.show()
        elif key in "\r\n":
            if self.free and not self.free_off():
                return
            if self.locked:
                self.locked = False
                print("잠금 해제", flush=True)
        elif key == "m":
            self.free_on()

    def free_on(self):
        if self.free:
            print("이미 자유모드 준비 상태 (끝내려면 손을 떼고 Enter)", flush=True)
            return
        if not self.ready():
            return
        self.locked = True
        if not self.call(self.mode, SetRobotMode.Request(robot_mode=0)).success:
            print("수동 모드로 바꾸지 못함 (Enter: 잠금 해제)", flush=True)
            return
        self.free, self.free_state, self.free_time = True, 1, time.monotonic()
        print("[자유모드 준비] 이동 키 잠김, 수동 모드. 팔을 받치고 로봇의 자유모드 버튼을 누른 채 미세요\n"
              "  Tab: 좌표   Enter: 끝내기 (손을 떼고 누를 것)", flush=True)

    def free_watch(self):
        # 버튼이 먹었는지 알 수 있게 로봇 상태가 바뀌면 표시
        if not self.free or time.monotonic() - self.free_time < 0.5:
            return
        self.free_time = time.monotonic()
        st = self.call(self.state, GetRobotState.Request()).robot_state
        if st != self.free_state:
            self.free_state = st
            name = {1: "대기", 2: "움직이는 중", 4: "자유모드(티칭) 작동 중"}.get(st, "정지/알람: 펜던트 확인")
            print(f"  로봇 상태 {st}: {name}", flush=True)

    def free_off(self):
        st = self.call(self.state, GetRobotState.Request()).robot_state
        if st != 1:
            print(f"아직 끝낼 수 없음 (state={st}): 자유모드 버튼을 놓고 멈춘 뒤 다시 Enter", flush=True)
            return False
        if not self.call(self.mode, SetRobotMode.Request(robot_mode=1)).success:
            print("자동 모드로 바꾸지 못함: 다시 Enter", flush=True)
            return False
        self.free = False
        print("[자유모드 끝] 자동 모드", flush=True)
        return True

    def loop(self):
        print(HELP)
        if self.ref:
            print("  [기준점] 저장된 값 사용: " + label("XYZ", self.ref["posx"][:3], "mm"))
        else:
            print("  [기준점] 없음 (시작점에서 0 을 누르세요)")
        print(f"  [시작] {self.settings()}\n", flush=True)
        while True:
            try:
                rclpy.spin_once(self.node, timeout_sec=0.01)
                self.free_watch()
                key = self.read_key()
                if key == "q":
                    return
                if key:
                    self.handle(key)
            except Stopped:
                pass
            except RuntimeError as e:
                print(f"오류: {e}", flush=True)
                if self.moving:
                    self.stop()


def main():
    if not sys.stdin.isatty():
        print("터미널에서 직접 실행해야 함")
        return
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 때도 정지 명령을 보내기 위해
    node = rclpy.create_node("rokey_key_move", namespace=ROBOT_ID)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    app = KeyMove(node, fd)
    try:
        tty.setcbreak(fd)
        if app.setup():
            app.loop()
    except (KeyboardInterrupt, Quit):
        pass
    except (Stopped, RuntimeError) as e:
        print(f"시작 중단 {e}", flush=True)
    finally:
        try:
            if app.moving:
                app.stop()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
