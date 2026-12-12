# -*- coding: utf-8 -*-
# ============================================================
# (2026-12-12 붓기 자세를 pour_move2 에서 시험한 값으로 바꿈: 경유점 POUR_ABOVE, POUR_X, TILT_DEG, J3 한계 132)
# pour_move: 시작좌표 -> A 자리 병 잡기 -> 빈 병(격자 3,1) 입구에 입구를 맞대고 기울여 붓기
#            -> A 자리에 다시 놓기 -> B 자리도 같은 동작 -> 시작좌표
# (slot_move.py 의 안전 구조를 그대로 쓰고 동작만 바꿈)
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [준비] 터미널 1 (key_move 는 Q 로 끄고 할 것)
#   unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
#   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
#   source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
#   sodreal        (가상 로봇은 sodvir. 이때 그리퍼는 움직이지 않고 잡기/놓기는 건너뜀)
#
# [실행] 터미널 2 (위의 unset, export, source 세 줄을 먼저 입력)
#   ros2 run rokey pour_move            동작마다 Enter 를 눌러야 진행 (처음에는 이걸로)
#   ros2 run rokey pour_move auto       Enter 없이 끝까지 진행 (출발 전 1초 알림, 무게만 입력)
#   -> 처음에는 sodvir(가상 로봇)로 끝까지 도는지 먼저 확인할 것
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 물건은 놓지 않음)
#
# [자리]  위에서 본 그림. 그리퍼는 +X 쪽을 보고, 격자 (i, j) 는 -Y 로 i*150, -X 로 j*150 mm
#   A = 격자 (0,0) Y +221.4  |  B = 격자 (1,0) Y +71.4 (A 바로 옆)  |  빈 병 = 격자 (3,1)
# [붓기]  병을 들고 그리퍼를 수평으로 POUR_YAW 만큼 돌린 뒤 (병은 둥글어서 그대로, 팔이 덜 접힘)
#   빈 병(깔때기) 옆 붓기 위치까지 세운 채로 가서 도착한 다음, 그 자리에서(잡은 점 고정) 천천히 TILT_DEG 까지 기울임.
#   붓기 위치는 TILT_DEG 에서 입구의 가장 낮은 점이 빈 병 입구 위 MOUTH_GAP 에 오도록 계산하고,
#   깔때기 높이(FUNNEL_DZ)와 실물 보정(POUR_DZ)만큼 Z 를 옮김
#   (병 모양: 길이 193mm, 입구 지름 50mm, 목 25mm, 몸통 63mm 로 부딪힘을 미리 계산해서 정한 값)
# [기록]  실행할 때마다 rokey/logs/ 에 쌓임 (엑셀에서 바로 열림)
#   runs.csv  : 실행 1번당 1줄 (결과, 전체/동작 시간, 병당 시간, 잡은 폭, 위치 오차, 사용한 설정값, 메모)
#   steps.csv : 단계 1개당 1줄 (단계 시간, 도착 오차, 재시도, 도착 관절값)
# ============================================================
import csv
import datetime
import math
import os
import socket
import struct
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from rokey import pour_db, run_signal

ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"
DR_init.__dsr__id, DR_init.__dsr__model = ROBOT_ID, ROBOT_MODEL
TOOL, TCP = "Tool Weight", "GripperDA_v1"
# 가상 로봇(sodvir)의 GripperDA_v1 은 그리퍼 길이가 빠져 있음(fkin 이 205mm 어긋남).
# 그래서 가상 로봇에서만 아래 TCP 를 새로 등록해서 씀. 값은 실제 로봇에서 딴 A_X / A_J 로 역산한
# 플랜지 기준 오프셋 (x, y, z mm, a, b, c deg). 실제 로봇에서는 쓰지 않음
TCP_SIM = "GripperDA_v1_sim"
TCP_SIM_POS = [2.22, -1.77, 205.46, 0.0, 0.0, 0.0]

# --- 좌표 (DR_BASE, TCP GripperDA_v1) ---
START_J = [0.00, 0.01, 90.01, 0.00, 90.00, 0.00]
A_X = [717.55, 221.38, 104.70, 178.07, -90.82, -89.55]    # 격자 (0,0)
A_J = [29.79, 43.12, 108.75, 35.43, -65.73, 74.41]
B_X = [717.55, 71.38, 104.70, 178.07, -90.82, -89.55]     # 격자 (1,0) = A 에서 -Y 150mm
# B 관절값은 실행할 때 A_J 와 같은 solution space 로 ikin 해서 구함
EMPTY_XY = [567.55, -228.62]   # 빈 병 = 격자 (3,1): 그 병을 A 와 같은 자세로 잡을 때의 TCP X, Y
MOUTH_Z = 230.95               # 병 입구 맨 위 Z (펜던트로 잰 값. 병은 박스에 꽂혀 바닥에서 떠 있음)

# --- 바꿔 쓰는 값 (mm, deg, s) ---
LIFT = 240.0           # 잡은 뒤 드는 높이. 들고 있는 병 바닥이 다른 병 입구보다 약 47mm 위
                       # (200 이면 다른 병 위를 2~8mm 차이로 지나감)
BACK = 50.0            # 자리에 들어가기 전/나온 뒤 -X 로 떨어지는 거리
                       # B(1,0) 는 몸통에 더 가까워 팔을 더 접음: B 앞 J3 = 50mm 126.7° / 60mm 128.3° / 100mm 134.6°(실제 NOT REACHABLE)
TURN_X, TURN_Z = 80.0, 250.0    # 그리퍼 방향을 돌리는 곳: 자리에서 이만큼 뒤, 이만큼 위 (앞 지점보다 30mm 뒤)
                                # 250/200 이면 B 쪽 J3 144.7° 로 실제 로봇에서 NOT REACHABLE
TILT_DEG = 123.88      # (J6 71.42 -> 195.30 로 돌린 값. 이전 117.94, 89.75, 88.16, 원본 120)
                       # 최종 기울기: 툴 Z축(그리퍼가 향한 축) 기준 회전. + 이면 병 입구가 -Y 쪽으로 넘어감
POUR_X = [600.92, -140.21, 273.02, 154.78, -87.85, -89.79]   # (key_move 로 딴 세운 자세, J [-1.56, 9.01, 130.26, 29.44, -55.45, 71.42])
                       # 이전 [595.56, -138.71, 270.40, 154.79, -87.73, -83.82], [617.49, -118.79, 230.35, 154.83, -87.77, -89.98], 그 전 [615.76, -114.01, 230.28, 154.83, -87.77, -86.85]
                       # 원본 [589.54, -136.80, 320.77, 164.03, -92.56, -90.04]. 붓기 위치 (펜던트에서 맞춘 세운 자세).
                       # 여기서 C 만 TILT_DEG 더해 그 자리에서 기울임. None 이면 아래 FUNNEL_DZ 등으로 계산
POUR_ABOVE = [615.73, -114.08, 372.28, 154.82, -87.72, -91.00]   # 붓기 위치 바로 위 경유점: 곧장 내려가면 통에 부딪혀서
                       # 여기로 먼저 간 뒤 똑바로 내려감. 돌아올 때도 여기를 거침. J [3.12, 0.26, 119.98, 45.03, -42.45, 51.26]
WEIGH_N, WEIGH_DT, WEIGH_SETTLE = 6, 0.2, 0.5   # 로봇 무게 측정: 읽는 횟수, 간격(s), 멈춘 뒤 기다림(s). 힘 서비스는 느리게 부름
TILT_HOLD = 2.0        # 기울인 채 유지하는 시간
POUR_YAW = -60.0       # 붓기 전에 그리퍼를 수평으로 돌리는 각도. 0 이면 J3 130~136° 로 실제 로봇 한계를 넘음
MOUTH_GAP = 3.0        # 들고 있는 병 입구의 가장 낮은 점 ~ 빈 병 입구 윗면 간격 (mm)
POUR_DZ = -20.0        # 붓는 좌표 전체를 Z 로 옮기는 양 (mm). 실물에서 보고 20mm 내림
                       # (재어 둔 입구 높이 MOUTH_Z 기준으로는 입구가 17mm 겹치는 값: 실물 기준으로 맞춘 것)
FUNNEL_DZ = 30.0       # 빈 병에 깔때기를 꽂아서 붓는 곳이 Z 로 이만큼 올라감 (mm)
MOUTH_SHIFT = 6.0      # 그 가장 낮은 점을 빈 병 중심에서 들고 있는 병 쪽으로 옮기는 양 (mm)
                       # 0~2 이면 95~100° 에서 들고 있는 병 어깨가 빈 병 입구에 걸려 간격을 못 지킴
MOUTH_R = 25.0         # 병 입구 반지름 (지름 50mm)
BOTTLE_DEPTH = 0.0     # 잡은 병의 중심이 TCP 에서 그리퍼가 향한 쪽으로 떨어진 거리 (mm). 병 중심이 TCP 와
                       # 같으면 0. 그리퍼를 돌려서 붓기 때문에 이 값이 틀리면 입구 위치가 그만큼 어긋남
POUR_DOWN = 40         # 경유점(POUR_ABOVE)에서 붓기 위치로 내려가는 직선 속도 (mm/s)
POUR_SLOW = 7          # 붓는(기울이기/되돌리기) 속도: 회전 deg/s, 직선 mm/s

OPEN_WIDTH = 110.0     # 잡기 전에 벌리는 폭 (110 = RG2 최대)
RELEASE_GAP = 10.0     # 놓을 때 잡은 폭보다 더 벌리는 양
GRIP_FORCE, OPEN_FORCE = 20.0, 10.0   # N
VEL_J, ACC_J = 30, 30  # 관절 이동 (deg/s)  (이전 20)
FAST, SLOW = 120, 50   # 직선 이동 (mm/s). SLOW 는 자리에 넣고 뺄 때, 내려놓을 때  (이전 80, 30)
CARRY = 120            # 병을 들고 옮길 때 (들기, 붓기 위치로, 자리 위로 돌아가기) 직선 속도 (mm/s)  (이전 50 -> 80)

RG_IP, RG_PORT, RG_UNIT = "192.168.1.1", 502, 65

POS_TOL, ROT_TOL = 1.0, 1.0   # 도착/도달 가능 판정: 위치 mm, 자세 deg
JOINT_TOL = 0.5               # 관절 이동 도착 판정 (deg)
SIM_POS_TOL, SIM_JOINT_TOL = 2.0, 1.0   # 가상 로봇만: 역산한 TCP 근사 때문에 ~1mm 어긋나게 멈춤 -> 완화
JUMP_LIMIT = 90.0             # 기준 관절값과 이보다 크게 다르면 팔 모양이 바뀐 것으로 보고 멈춤
PATH_MM, PATH_DEG = 50.0, 10.0  # 직선 경로 검사 간격: 이동 거리 50mm 또는 회전 10° 마다 중간 지점 검사
STEP_JUMP = 20.0              # 경로 검사에서 이웃한 중간 지점끼리 관절이 이보다 크게 바뀌면 (특이점/팔 모양 바뀜) 멈춤
WRIST_MIN = 10.0              # |J5| 가 이보다 작으면 손목 특이점 근처로 보고 멈춤
# 관절 한계 (deg, ±). URDF 는 J3 ±150 이지만 실제 로봇은 더 좁음:
# J3 131.4° 는 통과, 134.8° 부터 NOT REACHABLE -> 여유를 두고 130° 로 검사
# 지금 값으로 모든 경로의 J3 최대: B 127.7° (B 자리 앞 -> 자리 구간). 붓기 구간은 90.6° 이하
JOINT_LIMIT = [360.0, 360.0, 132.0, 360.0, 360.0, 360.0]   # 붓기 자세 J3 130.05 라서 132 (shake_move 와 같음, 원본 130)


LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "logs")   # 빌드 폴더 링크가 아닌 소스 폴더


def append_csv(name, row):
    """row(dict) 를 LOG_DIR/name 에 한 줄 추가. 새 파일이면 머리줄도 씀 (엑셀용 utf-8-sig)"""
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, name)
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="", encoding="utf-8-sig" if new else "utf-8") as fp:
        w = csv.DictWriter(fp, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def r2(v):
    return "" if v is None else round(v, 2)


class RunLog:
    """발표용 수치 기록. 단계는 끝날 때마다 바로 써서 중간에 멈춰도 남음"""

    def __init__(self, auto, prefix=""):
        self.prefix = prefix                   # 파일 이름 앞에 붙임 (다른 프로그램 기록과 나눔)
        self.id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.auto, self.t0 = auto, time.monotonic()
        self.mode, self.cur, self.rows = "", None, []
        self.grip, self.release = {}, {}       # 병 이름 -> 잡은 폭 / 놓은 폭
        self.pos_max, self.rot_max, self.j3_max = 0.0, 0.0, 0.0
        self.check_s = None                    # 경로 검사 시간
        self.robot_g = {}                      # 병 이름 -> 로봇 힘 센서로 어림한 무게 (g), X·Y·Z 힘 차이의 크기
        self.robot_gz = {}                     # 병 이름 -> 위아래(Z) 힘 차이만으로 어림한 무게 (g)
        self._zero = {}                        # 병 이름 -> 잡기 전 빈손 힘 [Fx, Fy, Fz]

    def begin(self, no, name, bottle, kind, wait_s):
        run_signal.phase(f"{self.prefix}{no} {name}")   # 수집기가 관절값 줄마다 단계 이름을 붙임
        self.cur = {"no": no, "name": name, "bottle": bottle, "kind": kind, "wait": wait_s,
                    "t": time.monotonic(), "retry": 0, "pos": None, "rot": None, "jerr": None, "width": None}

    def end(self, result="완료", q=None):
        c = self.cur
        if c is None:
            return
        self.cur = None
        dur = time.monotonic() - c["t"]
        if q:
            self.j3_max = max(self.j3_max, abs(q[2]))
        if c["pos"] is not None:
            self.pos_max, self.rot_max = max(self.pos_max, c["pos"]), max(self.rot_max, c["rot"])
        row = {"실행ID": self.id, "단계": c["no"], "병": c["bottle"], "구분": c["kind"], "단계 이름": c["name"],
               "결과": result, "동작 시간(s)": r2(dur), "Enter 대기(s)": r2(c["wait"]),
               "위치 오차(mm)": r2(c["pos"]), "자세 오차(deg)": r2(c["rot"]), "관절 오차(deg)": r2(c["jerr"]),
               "재시도": c["retry"], "그리퍼 폭(mm)": r2(c["width"])}
        row.update({f"J{k + 1}": (r2(q[k]) if q else "") for k in range(6)})
        self.rows.append((c["bottle"], c["kind"], dur, c["wait"], c["retry"]))
        append_csv(self.prefix + "steps.csv", row)

    def finish(self, result, error="", note=""):
        total = time.monotonic() - self.t0
        motion = sum(r[2] for r in self.rows)
        wait = sum(r[3] for r in self.rows)
        per = lambda b, kind=None: sum(r[2] for r in self.rows if r[0] == b and (kind is None or r[1] == kind))
        row = {"실행ID": self.id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
               "로봇": self.mode, "auto": int(self.auto), "결과": result, "오류/중단 내용": error,
               "끝낸 단계 수": len(self.rows),
               "전체 시간(s)": r2(total), "로봇 동작 시간(s)": r2(motion), "Enter 대기(s)": r2(wait),
               "경로 검사(s)": r2(self.check_s),
               "A 병 시간(s)": r2(per("A")), "B 병 시간(s)": r2(per("B")),
               "A 붓기 시간(s)": r2(per("A", "붓기")), "B 붓기 시간(s)": r2(per("B", "붓기")),
               "A 잡은 폭(mm)": r2(self.grip.get("A")), "B 잡은 폭(mm)": r2(self.grip.get("B")),
               "A 놓은 폭(mm)": r2(self.release.get("A")), "B 놓은 폭(mm)": r2(self.release.get("B")),
               "최대 위치 오차(mm)": r2(self.pos_max), "최대 자세 오차(deg)": r2(self.rot_max),
               "재시도 합계": sum(r[4] for r in self.rows), "최대 |J3|(deg)": r2(self.j3_max),
               "기울기(deg)": TILT_DEG, "붓기 속도(deg/s)": POUR_SLOW, "유지(s)": TILT_HOLD,
               "FAST(mm/s)": FAST, "SLOW(mm/s)": SLOW, "관절 속도(deg/s)": VEL_J,
               "붓기 위치": " ".join(f"{v:g}" for v in POUR_X) if POUR_X else "계산",
               "메모": note}
        append_csv("runs.csv", row)
        return row


class Gripper:
    BUSY, GRIPPED, LATCHED = 0x01, 0x02, 0x7C

    def ask(self, pdu):
        with socket.create_connection((RG_IP, RG_PORT), timeout=1.0) as s:
            s.settimeout(1.0)
            s.sendall(struct.pack(">HHHB", 1, 0, len(pdu) + 1, RG_UNIT) + pdu)
            head = self.recv(s, 8)
            if head[7] & 0x80:
                raise RuntimeError("그리퍼가 요청을 거부함")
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

    def width(self):
        return self.read(275) / 10.0

    def status(self):
        st = self.read(268)
        if st & self.LATCHED:
            raise RuntimeError("그리퍼 안전장치가 잠김: 그리퍼 전원을 껐다 켜야 함")
        return st

    def move(self, width, force):
        """폭(mm)까지 움직이고 멈출 때까지 기다림. 무언가를 잡았으면 True"""
        if self.status() & self.BUSY:
            raise RuntimeError("그리퍼가 이미 움직이는 중")
        self.ask(struct.pack(">BHHBHHH", 16, 0, 3, 6, int(round(force * 10)), int(round(width * 10)), 16))
        t0 = time.monotonic()
        try:
            while True:
                time.sleep(0.1)
                st = self.status()
                if not st & self.BUSY and time.monotonic() - t0 > 0.3:
                    return bool(st & self.GRIPPED)
                if time.monotonic() - t0 > 6.0:
                    raise RuntimeError("그리퍼가 멈추지 않음")
        except BaseException:
            self.ask(struct.pack(">BHH", 6, 2, 8))   # 정지
            raise


def at(p, dx=0.0, dy=0.0, dz=0.0):
    """좌표 p 에서 dx, dy, dz 만큼 옮긴 좌표 (자세는 그대로)"""
    return [p[0] + dx, p[1] + dy, p[2] + dz] + list(p[3:6])


def rot_zyz(a, b, c):
    """두산 자세 (A, B, C) = ZYZ 오일러각(deg) -> 회전행렬"""
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


def rot_gap(p, q):
    """두 좌표의 자세 차이 (deg). 오일러각 표현이 달라도 같은 자세면 0"""
    r1, r2 = rot_zyz(*p[3:6]), rot_zyz(*q[3:6])
    tr = sum(r1[k][i] * r2[k][i] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def pos_gap(p, q):
    return max(abs(p[i] - q[i]) for i in range(3))


def pour_poses():
    """붓기 위치(세운 채 도착하는 자세)와 기울인 자세 (TILT_DEG). 둘은 TCP 위치가 같고 자세만 다름.
    기울인 자세에서 입구의 가장 낮은 점이 빈 병 입구 위 MOUTH_GAP 에 오도록 TCP 를 정하고,
    깔때기 높이와 실물 보정만큼 Z 를 옮김.
    병 축은 TCP 를 지나고, 잡은 병 입구 맨 위는 TCP 에서 병 축을 따라 (MOUTH_Z - 잡는 높이) 만큼 위"""
    if POUR_X:
        return list(POUR_X), POUR_X[:5] + [POUR_X[5] + TILT_DEG]
    r0 = rot_zyz(A_X[3], A_X[4], A_X[5])
    up0 = r0[2]                                   # 세운 병의 축(위쪽)을 툴 좌표로 나타낸 것
    tz0 = [r0[0][2], r0[1][2]]                    # 잡을 때 툴 Z 방향 (X, Y)
    center = [EMPTY_XY[0] + BOTTLE_DEPTH * tz0[0], EMPTY_XY[1] + BOTTLE_DEPTH * tz0[1]]
    length = MOUTH_Z - A_X[2]                     # TCP ~ 입구 맨 위 (병 축 방향)
    a, b, c = A_X[3] + POUR_YAW, A_X[4], A_X[5]  # 수평으로 POUR_YAW 돌린 자세 (ZYZ 의 A 에 더하면 됨)
    r = rot_zyz(a, b, c + TILT_DEG)
    u = [sum(r[i][j] * up0[j] for j in range(3)) for i in range(3)]   # 기울인 병 축 (바닥 -> 입구)
    tz = [r[i][2] for i in range(3)]
    w = [u[2] * u[0], u[2] * u[1], u[2] * u[2] - 1.0]                # 입구 테두리에서 가장 낮은 쪽
    wn = math.sqrt(sum(v * v for v in w))
    w = [v / wn for v in w]
    hn = math.sqrt(u[0] * u[0] + u[1] * u[1])
    h = [-u[0] / hn, -u[1] / hn]                                     # 수평으로 입구 반대쪽 (병 몸통 쪽)
    low = [center[0] + MOUTH_SHIFT * h[0], center[1] + MOUTH_SHIFT * h[1], MOUTH_Z + MOUTH_GAP]
    mouth = [low[i] - MOUTH_R * w[i] for i in range(3)]              # 입구 중심
    tcp = [mouth[i] - length * u[i] - BOTTLE_DEPTH * tz[i] for i in range(3)]
    tcp[2] += POUR_DZ + FUNNEL_DZ
    # 모델 계산: J3 108.8° 이하, 옆 병과 59mm 이상, 30° 부터 입구가 깔때기 중심 26mm 안쪽 위에서 내려옴
    return [tcp[0], tcp[1], tcp[2], a, b, c], [tcp[0], tcp[1], tcp[2], a, b, c + TILT_DEG]


def run(node, auto, log, bottles="AB"):
    """bottles: 할 병 ("AB" = A 다음 B, "A" 나 "B" 하나만도 됨. pour_unit 이 하나만 씀)"""
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_state, dr._ros2_get_robot_system, dr._ros2_set_current_tool,
              dr._ros2_set_current_tcp, dr._ros2_movej, dr._ros2_movel, dr._ros2_fkin, dr._ros2_ikin,
              dr._ros2_get_solution_space, dr._ros2_check_motion,
              dr._ros2_get_current_posj, dr._ros2_get_current_posx):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    # 서비스가 막 연결된 직후 첫 응답이 틀릴 때가 있어 3 초 동안 다시 확인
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
    dsr_set_mode(node, 0)
    if not real:
        # 가상 로봇: 그리퍼 길이를 넣은 TCP 를 (다시) 등록해서 사용
        for c in (dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
            while not c.wait_for_service(timeout_sec=2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        dr.del_tcp(TCP_SIM)   # 이전 실행에서 등록한 것 정리 (없으면 실패해도 무시)
        if dr.add_tcp(TCP_SIM, TCP_SIM_POS) != 0:
            dsr_set_mode(node, 1)
            raise RuntimeError(f"가상 로봇 TCP {TCP_SIM} 등록 실패")
        tcp = TCP_SIM
    # 컨트롤러가 막 켜진 직후에는 첫 설정이 실패할 때가 있어 최대 3번 시도
    for attempt in range(3):
        failed = [n for n, ok in (("툴", dsr_set_tool(node, TOOL) == 0), ("TCP", dsr_set_tcp(node, tcp) == 0),
                                  ("자동 모드", dsr_set_mode(node, 1) == 0)) if not ok]
        if not failed:
            break
        print(f"   !! {', '.join(failed)} 설정 실패 -> 다시 시도 ({attempt + 1}/2)", flush=True)
        time.sleep(1.0)
        dsr_set_mode(node, 0)
    else:
        raise RuntimeError(f"{', '.join(failed)} 설정 실패")
    print(f"툴 {TOOL} / TCP {tcp}" + ("" if real else f" (가상 로봇 전용, 오프셋 {TCP_SIM_POS[:3]})"), flush=True)

    # 관절값과 좌표가 서로 맞는지 확인 (TCP 가 다르면 여기서 걸림)
    f = dr.fkin(posj(A_J), dr.DR_BASE)
    gap = pos_gap(f, A_X)
    if gap > 2.0:
        raise RuntimeError(f"A 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")

    sol = int(dr.get_solution_space(posj(A_J)))   # A 자리와 같은 팔 모양으로 계산

    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT):
        """target 의 관절값을 ikin 으로 구함. 도달 불가, 관절 한계, 손목 특이점,
        ref_j 와 팔 모양이 크게 다르면 오류.
        (ikin 은 도달 불가여도 실패를 알려주지 않으므로 fkin 으로 되돌려 확인)"""
        q = [float(v) for v in dr.ikin(posx(target), sol, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음 (ikin 결과가 목표와 다름): {[round(v, 1) for v in target]}")
        for k, (v, lim) in enumerate(zip(q, JOINT_LIMIT), 1):
            if abs(v) > lim:
                raise RuntimeError(f"{name} 에 도달할 수 없음: J{k} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음 "
                                   f"(관절값 {[round(x, 1) for x in q]})")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name} 이 손목 특이점 근처: J5 {q[4]:.1f}° (|J5| < {WRIST_MIN:g}°)")
        jump = max(abs(v - p) for v, p in zip(q, ref_j))
        if jump > jump_limit:
            raise RuntimeError(f"{name} 관절값이 기준과 {jump:.0f}° 다름 (팔 모양이 바뀜): {[round(v, 1) for v in q]}")
        return q

    def path(p0, p1, ref_j, name):
        """직선 이동 p0 -> p1 을 중간 지점까지 나눠 검사 (위치 + 자세 C 각을 같이 보간). 끝 관절값 반환"""
        n = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        q = ref_j
        for i in range(n + 1):
            t = i / n
            p = [a + (b - a) * t for a, b in zip(p0, p1)]
            q = solve(p, q, f"{name} ({t * 100:.0f}% 지점)", STEP_JUMP if i else JUMP_LIMIT)
        return q

    # B 관절값: A_J 와 같은 solution space 로 ikin, A_J 와 90° 넘게 다르면 멈춤
    B_J = solve(B_X, A_J, "B 자리")

    # 붓기: POUR_POS = 세운 채 도착하는 자세, POUR_TILT = 같은 TCP 에서 TILT_DEG 기울인 자세
    # 툴 Z축 기준 회전 = ZYZ 의 마지막 각(C)에 더한 자세, 수평 회전 = 첫 각(A)에 더한 자세
    POUR_POS, POUR_TILT = pour_poses()

    # 움직이기 전에 모든 목표 지점과 직선 경로의 중간 지점까지 검사
    # (관절 한계, 손목 특이점, 팔 모양 바뀜). 되돌아오는 경로는 같은 길이라 한 방향만 검사
    print("경로 검사 중...", flush=True)
    t_check = time.monotonic()
    turn_j = {}
    for name, P_X, P_J in (("A", A_X, A_J), ("B", B_X, B_J)):
        turn = at(P_X, -TURN_X, 0, TURN_Z)
        front, up = at(P_X, -BACK), at(P_X, 0, 0, LIFT)
        turn_j[name] = solve(turn, P_J, f"{name} 자리 뒤 위쪽")   # 관절 이동 목표
        q = path(turn, front, turn_j[name], f"{name} 뒤 위쪽 -> 앞")
        q = path(front, P_X, q, f"{name} 앞 -> 자리")
        q = path(P_X, up, q, f"{name} 자리 -> 위 {LIFT:g} mm")
        q = path(up, POUR_ABOVE, q, f"{name} 위 -> 붓기 위치 위")
        q = path(POUR_ABOVE, POUR_POS, q, "붓기 위치 위 -> 붓기 위치")
        q = path(POUR_POS, POUR_TILT, q, f"붓기 위치에서 {TILT_DEG:g}° 기울이기")
    print("경로 검사 통과", flush=True)
    log.check_s = time.monotonic() - t_check

    def finish(what):
        # 비동기로 보내고 끝나기를 기다림: 그래야 Ctrl+C 의 정지 명령이 바로 먹음
        # 긴 이동 중에 check_motion 이 잠깐 0(끝남)을 줄 때가 있어서 3번 연속 0 이어야 끝난 것으로 봄
        # PC 가 바쁘면 명령 후 출발이 늦음: 출발 전의 0 을 끝남으로 보지 않게 먼저 출발을 기다림 (최대 2 초)
        t0 = time.monotonic()
        while dr.check_motion() == 0 and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        done = 0
        while done < 3:
            done = done + 1 if dr.check_motion() == 0 else 0
            time.sleep(0.05)
        time.sleep(0.3)
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")

    ptol, jtol = (POS_TOL, JOINT_TOL) if real else (SIM_POS_TOL, SIM_JOINT_TOL)

    def arrived(check, msg):
        # 도착 확인. 아직 움직이는 중이면 최대 3초 더 기다린 뒤 판단
        t0 = time.monotonic()
        while not check():
            if dr.check_motion() != 0:
                t0 = time.monotonic()   # 아직 움직이는 중이면 계속 기다림 (다시 보내면 동작이 끊김)
            elif time.monotonic() - t0 > 3.0:
                raise RuntimeError(msg)
            time.sleep(0.1)

    def move(send, gap, tol, what):
        # 이동 명령을 보내고 도착 확인. 이동이 알람 없이 목표 앞에서 끝나는 경우가 있음
        # (가상 로봇: A 뒤 -> B 뒤 관절 이동이 매번 8.5° 앞, 직선 이동도 가끔 몇 mm 앞).
        # 같은 목표를 다시 보내면 도착하므로, 정상 상태로 멈춰 있으면 최대 2번 다시 보냄
        for attempt in range(3):
            if attempt and log.cur:
                log.cur["retry"] += 1
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            finish(what)
            try:
                arrived(lambda: gap() <= tol, f"{what}: 목표에 도착하지 못함 (차이 {gap():.1f})")
                return
            except RuntimeError:
                if attempt == 2:
                    raise
                print(f"   !! 목표 {gap():.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄 ({attempt + 1}/2)", flush=True)

    def joint(target):
        move(lambda: dr.amovej(posj(target), vel=VEL_J, acc=ACC_J),
             lambda: max(abs(a - b) for a, b in zip([float(v) for v in dr.get_current_posj()], target)),
             jtol, "관절 이동")
        if log.cur:
            log.cur["jerr"] = max(abs(a - b) for a, b in zip([float(v) for v in dr.get_current_posj()], target))

    def line(target, vel):
        """직선 이동 (BASE 기준, 자세 포함). vel 은 mm/s, 또는 [mm/s, deg/s]"""
        def gap():
            # 위치 mm 와 자세 deg 중 허용치 대비 더 많이 벗어난 쪽을 mm 단위로 환산
            now = dr.get_current_posx(dr.DR_BASE)[0]
            return max(pos_gap(now, target), rot_gap(now, target) * ptol / ROT_TOL)
        move(lambda: dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE), gap, ptol, "직선 이동")
        if log.cur:
            now = dr.get_current_posx(dr.DR_BASE)[0]
            log.cur["pos"], log.cur["rot"] = pos_gap(now, target), rot_gap(now, target)

    rg, held = Gripper(), [0.0]

    def open_first():
        if real:
            # 최대 폭 근처에서 끝에 닿는 것은 정상, 훨씬 덜 벌어졌을 때만 오류
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다(오므라들다) 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm")
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def grip():
        if real:
            if not rg.move(0.0, GRIP_FORCE):
                raise RuntimeError("물건을 잡지 못함")
            held[0] = rg.width()
            print(f"   잡음: 폭 {held[0]:.1f} mm")
            log.cur["width"] = log.grip[log.cur["bottle"]] = held[0]
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def release():
        if real:
            rg.move(min(110.0, held[0] + RELEASE_GAP), OPEN_FORCE)
            w = rg.width()
            print(f"   놓음: 폭 {w:.1f} mm")
            log.cur["width"] = log.release[log.cur["bottle"]] = w
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def tool_force():
        """멈춘 상태에서 WEIGH_N 번 읽은 베이스 기준 힘 [Fx, Fy, Fz] 평균 (N). 못 읽으면 None"""
        time.sleep(WEIGH_SETTLE)
        fs = []
        for _ in range(WEIGH_N):
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                if isinstance(f, (list, tuple)) and len(f) >= 3:
                    fs.append([float(v) for v in f[:3]])
            except Exception:
                pass
            time.sleep(WEIGH_DT)
        return [sum(v) / len(fs) for v in zip(*fs)] if fs else None

    def weigh_zero(name):
        """잡기 직전 (병을 감싼 채 아직 안 잡음): 빈손 힘을 기억"""
        if real:
            log._zero[name] = tool_force()

    def weigh(name):
        """든 직후 멈춘 상태에서 힘을 읽어, 빈손 때와의 차이로 무게를 어림. 실패해도 동작은 계속"""
        if not real:
            return
        zero, now = log._zero.get(name), tool_force()
        if zero is None or now is None:
            print("   로봇 무게 측정 실패 (힘 값을 못 읽음)", flush=True)
            return
        g = math.dist(now, zero) / 9.80665 * 1000.0          # X·Y·Z 차이를 합친 크기 (예전부터 쓰던 값)
        gz = abs(now[2] - zero[2]) / 9.80665 * 1000.0        # 위아래(Z) 차이만: 병 무게는 아래로만 걸림
        log.robot_g[name], log.robot_gz[name] = round(g, 1), round(gz, 1)
        print(f"   로봇이 잰 {name} 병 무게: 약 {g:.0f} g (XYZ), {gz:.0f} g (Z만) (힘 센서라 ±100~200 g 틀릴 수 있음)", flush=True)

    def tilt():
        # 붓기 위치에서 그 자리(잡은 점 고정)에서 천천히 TILT_DEG 까지 기울이기 -> 유지 -> 세우기
        line(POUR_TILT, [POUR_SLOW, POUR_SLOW])
        print(f"   {TILT_HOLD:g} 초 유지", flush=True)
        time.sleep(TILT_HOLD)
        line(POUR_POS, [POUR_SLOW, POUR_SLOW])

    def pick_and_pour(name, P_X):
        """자리 P 에서 잡기 -> 붓는 곳에서 기울였다 되돌리기 -> 같은 자리에 다시 놓기"""
        kinds = ["접근", "접근", "접근", "잡기", "옮기기", "옮기기", "옮기기", "붓기",
                 "옮기기", "옮기기", "내려놓기", "놓기", "물러나기", "물러나기"]
        return [(name, kind, n, a) for kind, (n, a) in zip(kinds, [
            (f"{name} 자리 뒤 위쪽에서 그리퍼 방향 맞추기", lambda: joint(turn_j[name])),
            (f"{name} 자리 앞으로 다가가기 (-X {BACK:g} mm)", lambda: line(at(P_X, -BACK), FAST)),
            (f"{name} 자리로 들어가기 (+X), 빈손 힘 재기", lambda: (line(at(P_X), SLOW), weigh_zero(name))),
            (f"{name} 잡기", grip),
            (f"그 자리에서 {LIFT:g} mm 들기, 무게 재기", lambda: (line(at(P_X, 0, 0, LIFT), CARRY), weigh(name))),
            ("붓기 위치 위로 가기 (세운 채, 통에 안 닿게)", lambda: line(POUR_ABOVE, CARRY)),
            (f"똑바로 {POUR_ABOVE[2] - POUR_POS[2]:.0f} mm 내려가 붓기 위치로", lambda: line(POUR_POS, POUR_DOWN)),
            (f"붓기: 그 자리에서 천천히 {TILT_DEG:g}° 까지 기울이기 -> {TILT_HOLD:g} 초 -> 세우기", tilt),
            ("똑바로 붓기 위치 위로 올라가기", lambda: line(POUR_ABOVE, SLOW)),
            (f"{name} 자리 위 {LIFT:g} mm 로 돌아가기 (그리퍼 방향 되돌리기)", lambda: line(at(P_X, 0, 0, LIFT), CARRY)),
            (f"{name} 자리로 내려놓기", lambda: line(at(P_X), SLOW)),
            (f"{name} 그리퍼 놓기", release),
            (f"빈손으로 {BACK:g} mm 빠지기 (-X)", lambda: line(at(P_X, -BACK), SLOW)),
            (f"{name} 자리 뒤 위쪽으로 물러나기", lambda: line(at(P_X, -TURN_X, 0, TURN_Z), FAST)),
        ])]

    steps = (
        [("", "준비", "시작좌표로 이동", lambda: joint(START_J)),
         ("", "준비", f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first)]
        + sum([pick_and_pour(b, {"A": A_X, "B": B_X}[b]) for b in bottles], [])
        + [("", "복귀", "시작좌표로 복귀", lambda: joint(START_J))]
    )
    print(f"\n{'실제 로봇' if real else '가상 로봇 (그리퍼는 안 움직임)'} | "
          f"A Y {A_X[1]:.1f}, B Y {B_X[1]:.1f} | "
          f"빈 병 ({EMPTY_XY[0]:.1f}, {EMPTY_XY[1]:.1f}) 입구 Z {MOUTH_Z:.2f} | Ctrl+C = 멈춤")
    print(f"B 관절값 {[round(v, 2) for v in B_J]}")
    for i, (bottle, kind, name, action) in enumerate(steps, 1):
        t_wait = time.monotonic()
        if auto and i == 1:
            # auto 는 Enter 없이 끝까지 감. 출발 전 1초만 알려 줌 (이때 Ctrl+C 로 취소)
            print("auto: 1초 뒤 출발 (Ctrl+C = 취소)", flush=True)
            time.sleep(1.0)
        if not auto:
            input(f"[{i}/{len(steps)}] {name}  - Enter 를 누르면 진행")
        else:
            print(f"[{i}/{len(steps)}] {name}", flush=True)
        log.begin(i, name, bottle, kind, time.monotonic() - t_wait)
        action()
        log.end("완료", [float(v) for v in dr.get_current_posj()])
    print("완료", flush=True)


def call_srv(node, client, req, name, timeout=3.0, tries=3):
    """서비스를 부르고 timeout 초 안에 응답이 없으면 다시 보냄 (성공 0, 실패 -1).
    DSR_ROBOT2 의 set_tool 등은 응답을 끝없이 기다려서, 컨트롤러가 응답을 못 보내면
    (로그: failed to send response ... (timeout)) 그대로 멈추므로 이것으로 대신 부름.
    tries 번 모두 응답이 없으면 RuntimeError."""
    for i in range(tries):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        if fut.done():
            res = fut.result()
            return 0 if (res is not None and res.success) else -1
        client.remove_pending_request(fut)
        if i + 1 < tries:
            print(f"   !! {name} 응답 없음 ({timeout:g} 초) -> 다시 보냄 ({i + 1}/{tries - 1})", flush=True)
    raise RuntimeError(f"{name}: 컨트롤러 응답 없음 ({tries} 번 x {timeout:g} 초)")


# 툴/TCP/모드 설정: 응답이 사라지면 DSR_ROBOT2 함수는 끝없이 멈추므로 call_srv 로 부름 (성공 0, 실패 -1)
def dsr_set_mode(node, m):
    import DSR_ROBOT2 as dr
    from dsr_msgs2.srv import SetRobotMode
    return call_srv(node, dr._ros2_set_robot_mode, SetRobotMode.Request(robot_mode=m), f"모드 {m} 설정")


def dsr_set_tool(node, name):
    import DSR_ROBOT2 as dr
    from dsr_msgs2.srv import SetCurrentTool
    return call_srv(node, dr._ros2_set_current_tool, SetCurrentTool.Request(name=name), "툴 설정")


def dsr_set_tcp(node, name):
    import DSR_ROBOT2 as dr
    from dsr_msgs2.srv import SetCurrentTcp
    return call_srv(node, dr._ros2_set_current_tcp, SetCurrentTcp.Request(name=name), "TCP 설정")


def stop_robot(node):
    from dsr_msgs2.srv import MoveStop
    cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if cli.wait_for_service(timeout_sec=1.0):
        fut = cli.call_async(MoveStop.Request(stop_mode=1))   # 1 = 급정지
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if fut.done() and fut.result().success:
            print("로봇 정지함", flush=True)
            return
    print("!! 정지를 확인하지 못함: 비상정지 버튼을 누르세요 !!", flush=True)


def main():
    # 무게는 묻지 않음 (2026-12-12 부터 무게 입력은 pour_unit 에서만). pour.db 에는 로봇이 잰 무게와 설정만 남김
    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    before = {}

    # Ctrl+C 때 통신이 먼저 끊기면 정지 명령을 못 보내므로, 신호 처리를 직접 함
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("pour_move", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    code = 1
    log = RunLog("auto" in sys.argv[1:])
    sig = run_signal.RunSignal("pour_move").start()    # /labter/run 신호: 수집기가 그동안 녹화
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
        log.end(result)              # 하다 멈춘 단계도 남김
        sig.stop(result)             # 동작이 끝났으니 녹화도 끝 (메모 입력 시간은 빼기)
        note, after = "", {}
        row = {}
        try:
            row = log.finish(result, error, note)
            print(f"기록: {LOG_DIR}/runs.csv, steps.csv  (전체 {row['전체 시간(s)']} s, "
                  f"로봇 동작 {row['로봇 동작 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        num = lambda v: v if isinstance(v, (int, float)) else None
        path, saved = pour_db.save(log.id, started_at, log.auto, result, error,
                                   num(row.get("전체 시간(s)")), num(row.get("로봇 동작 시간(s)")), before, after, note, TILT_DEG, POUR_SLOW, TILT_HOLD,
                                   log.robot_g.get("A"), log.robot_g.get("B"), CARRY,
                                   log.robot_gz.get("A"), log.robot_gz.get("B"))
        if path:
            show = lambda v: "-" if v is None else f"{v:g} g"
            print(f"무게 기록: {path}  (붓기 전 A {show(saved['a_before_g'])}, B {show(saved['b_before_g'])}, "
                  f"로봇이 잰 A {show(saved['a_robot_g'])}, B {show(saved['b_robot_g'])} / "
                  f"붓기 후 받는 병 {show(saved['recv_after_g'])}, 기울기 {TILT_DEG:g}도, 속도 {POUR_SLOW:g}도/s, 유지 {TILT_HOLD:g}s)", flush=True)
        else:
            print(f"무게 기록 실패: {saved}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
