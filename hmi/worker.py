"""M0609 통신 워커. UI 스레드와 분리되어 QThread 에서 동작한다.

[수신] data_received 로 넘기는 형식
    state, paused, mode      로봇 상태 이름(STATE_ 접두어 제외) / 일시정지 여부 / "MANUAL"|"AUTO"
    joints[6]                관절각 [deg]                 <- dsr_msgs2/RobotState.current_posj
    tcp[6]                   TCP 위치 [mm, deg]           <- current_posx
    tcp_speed, ang_speed     선속도 [mm/s] / 각속도 [deg/s]  <- current_velx, current_velj
    motor_temp[6]            모터 온도 [°C]               <- actual_mt
    force[3]                 TCP 외력 [N]                 <- RobotStateRt.external_tcp_force
    collision                충돌 감지 여부
    progress                 이동 진행률 0~100, 이동이 없으면 None
    link                     {"ros2","controller","gripper"} 연결 여부
    stamp, seq               통신 지연/손실 계산용 (송신 시각, 일련번호)

[명령] 아래 슬롯은 두산 ROS2 서비스와 대응한다. 실제 로봇을 붙일 때는 이 클래스를
같은 시그널/슬롯을 가진 ROS2 워커로 바꾸면 되고, 화면(main.py)은 그대로다.
    pause / resume / stop        -> MovePause / MoveResume / MoveStop
    estop / reset_estop          -> MoveStop(quick stop) / SetRobotControl(리셋)   (값은 두산 문서로 확인)
    servo_on                     -> SetRobotControl
    set_mode                     -> SetRobotMode
    jog(j, d, pct)               -> Jog
    jog_task(axis, d, pct)       -> JogMulti
    move_joint(pos, pct)         -> MoveJoint
    move_linear(x, y, z, pct)    -> MoveLine
    go_home(pct)                 -> MoveJoint(HOME_POSE)

지금은 시뮬레이션이다. 기구학(fk/ik)은 실제 M0609 와 다르고, 화면 동작을 확인하기 위한 값이다.
"""
import math
import random
import time

from PyQt5.QtCore import QObject, QTimer, pyqtSignal, pyqtSlot

from config import (HOME_POSE, JOG_DEADMAN_S, JOG_REQUIRES_MANUAL, JOINT_LIMITS,
                    MOVE_REQUIRES_AUTO)

PERIOD_MS = 200
JOINT_JOG_RATE = 60.0     # 관절 조그 100% 일 때 [deg/s]
MOVE_RATE = 90.0          # 목표 이동 100% 일 때 [deg/s]
TASK_JOG_MMPS = 250 * 1.73  # 직교 조그 100% 일 때 [mm/s] (JogMultiAxis.msg 설명 기준)


# ---------- 시뮬레이션 기구학 (실제와 다름) ----------
def fk(q):
    a = [math.radians(v) for v in q]
    return [450 * math.cos(a[0]) + 120 * math.sin(a[1]),
            450 * math.sin(a[0]),
            350 + 200 * math.sin(a[1]) + 100 * math.cos(a[2])]


def _inv3(m):
    (a, b, c), (d, e, f), (g, h, i) = m
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-9:
        return None
    return [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
            [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
            [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]


def ik(target, q0, iters=60):
    """TCP 위치(x,y,z)로 J1~J3 만 풀어서 (관절각, 오차[mm]) 를 돌려준다. 감쇠 최소제곱."""
    q = list(q0)
    lam2 = 20.0 ** 2
    err = 1e9
    for _ in range(iters):
        pos = fk(q)
        e = [target[k] - pos[k] for k in range(3)]
        err = math.sqrt(sum(v * v for v in e))
        if err < 0.3:
            break
        J = [[0.0] * 3 for _ in range(3)]
        for j in range(3):
            qp = list(q); qp[j] += math.degrees(1e-4)
            pp = fk(qp)
            for k in range(3):
                J[k][j] = (pp[k] - pos[k]) / 1e-4
        A = [[sum(J[r][k] * J[c][k] for k in range(3)) + (lam2 if r == c else 0) for c in range(3)] for r in range(3)]
        Ai = _inv3(A)
        if Ai is None:
            break
        y = [sum(Ai[r][c] * e[c] for c in range(3)) for r in range(3)]
        for j in range(3):
            q[j] += math.degrees(sum(J[k][j] * y[k] for k in range(3)))
    return q, err


class RobotWorker(QObject):
    IS_SIM = True

    connection_changed = pyqtSignal(bool)
    data_received = pyqtSignal(dict)
    log = pyqtSignal(str, str, str)       # (레벨 INFO/WARN/ERROR, 종류 event/command, 내용)

    def __init__(self):
        super().__init__()
        self._timer = None
        self._q = [float(v) for v in HOME_POSE]
        self._state = "SAFE_OFF"          # 시작은 서보 꺼짐: '서보 켜기'부터 해야 움직인다
        self._mode = "MANUAL"
        self._paused = False
        self._target = None
        self._rate = 0.0
        self._total = 0.0
        self._progress = None
        self._jog = None                  # ("J"|"T", 축, 방향, 속도%)
        self._jog_deadline = 0.0
        self._temp = 38.0
        self._collision = False
        self._spike = 0
        self._seq = 0

    def _log(self, level, msg, kind="event"):
        self.log.emit(level, kind, msg)

    # ---------- 수명 ----------
    @pyqtSlot()
    def start_polling(self):
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll)
        self._timer.start(PERIOD_MS)
        self.connection_changed.emit(True)
        self._log("INFO", "M0609 시뮬레이션 데이터 수신 시작")

    @pyqtSlot()
    def stop_polling(self):
        if self._timer:
            self._timer.stop()
            self._timer = None

    # ---------- 안전 ----------
    @pyqtSlot()
    def estop(self):
        self._target = None; self._jog = None; self._paused = False; self._progress = None
        self._state = "EMERGENCY_STOP"
        self._log("ERROR", "비상정지", "command")

    @pyqtSlot()
    def reset_estop(self):
        if self._state == "EMERGENCY_STOP":
            self._state = "SAFE_OFF"
            self._log("INFO", "비상정지 해제 · 서보를 다시 켜야 합니다", "command")

    @pyqtSlot()
    def sim_collision(self):
        """시뮬레이션 전용: 충돌이 난 것처럼 보호 정지시킨다."""
        if self._state in ("SAFE_OFF", "EMERGENCY_STOP"):
            return
        self._target = None; self._jog = None; self._paused = False; self._progress = None
        self._state = "SAFE_STOP"
        self._collision = True
        self._spike = 6

    @pyqtSlot()
    def servo_on(self):
        if self._state in ("SAFE_OFF", "SAFE_STOP"):
            self._state = "STANDBY"
            self._collision = False
            self._log("INFO", "서보 켜기", "command")
        else:
            self._log("WARN", "서보를 켤 수 있는 상태가 아닙니다")

    @pyqtSlot(str)
    def set_mode(self, mode):
        if self._state in ("MOVING",):
            self._log("WARN", "움직이는 동안에는 모드를 바꿀 수 없습니다")
            return
        self._mode = mode
        self._log("INFO", f"모드 변경: {'자동' if mode == 'AUTO' else '수동'}", "command")

    # ---------- 이동 ----------
    def _can_move(self):
        if self._state != "STANDBY":
            self._log("WARN", "이동은 대기 상태에서만 할 수 있습니다")
            return False
        if MOVE_REQUIRES_AUTO and self._mode != "AUTO":
            self._log("WARN", "이동은 자동 모드에서만 할 수 있습니다")
            return False
        return True

    def _begin_move(self, target, pct):
        diff = max(abs(t - c) for t, c in zip(target, self._q))
        if diff < 0.05:
            self._log("INFO", "이미 목표 위치입니다")
            return
        self._target = target
        self._rate = max(1.0, pct / 100 * MOVE_RATE)
        self._total = diff
        self._progress = 0.0
        self._state = "MOVING"

    @pyqtSlot(int)
    def go_home(self, pct):
        if self._can_move():
            self._log("INFO", f"홈 위치로 이동 ({pct}%)", "command")
            self._begin_move([float(v) for v in HOME_POSE], pct)

    @pyqtSlot(list, int)
    def move_joint(self, pos, pct):
        if not self._can_move():
            return
        for i, v in enumerate(pos):
            if abs(v) > JOINT_LIMITS[i]:
                self._log("WARN", f"J{i + 1} 목표가 가동 범위(±{JOINT_LIMITS[i]}°)를 벗어났습니다")
                return
        self._log("INFO", "관절 이동 " + ", ".join(f"{v:g}" for v in pos) + f" ({pct}%)", "command")
        self._begin_move([float(v) for v in pos], pct)

    @pyqtSlot(float, float, float, int)
    def move_linear(self, x, y, z, pct):
        if not self._can_move():
            return
        q, err = ik([x, y, z], self._q)
        if err > 2.0 or any(abs(q[i]) > JOINT_LIMITS[i] for i in range(3)):
            self._log("WARN", "시뮬레이션 기구학으로 도달할 수 없는 위치입니다")
            return
        self._log("INFO", f"직선 이동 X{x:g} Y{y:g} Z{z:g} ({pct}%)", "command")
        self._begin_move(q[:3] + self._q[3:], pct)

    # ---------- 조그 ----------
    def _can_jog(self):
        if JOG_REQUIRES_MANUAL and self._mode != "MANUAL":
            self._log("WARN", "조그는 수동 모드에서만 할 수 있습니다")
            return False
        if not (self._state == "STANDBY" or (self._state == "MOVING" and self._jog is not None)):
            self._log("WARN", "조그를 할 수 있는 상태가 아닙니다")
            return False
        return True

    def _start_jog(self, kind, axis, direction, pct, label):
        if not self._can_jog():
            return
        if self._jog is None:
            self._log("INFO", f"조그 {label} {'+' if direction > 0 else '-'} {pct}%", "command")
        self._jog = (kind, axis, direction, pct)
        self._jog_deadline = time.monotonic() + JOG_DEADMAN_S
        self._state = "MOVING"

    @pyqtSlot(int, int, int)
    def jog(self, joint, direction, pct):
        self._start_jog("J", joint, direction, pct, f"J{joint + 1}")

    @pyqtSlot(int, int, int)
    def jog_task(self, axis, direction, pct):
        self._start_jog("T", axis, direction, pct, "XYZ"[axis])

    @pyqtSlot()
    def jog_stop(self):
        if self._jog is not None:
            self._jog = None
            self._state = "STANDBY"
            self._log("INFO", "조그 정지")

    # ---------- 일시정지 / 정지 ----------
    @pyqtSlot()
    def pause(self):
        if self._state == "MOVING" and not self._paused:
            self._paused = True
            self._log("INFO", "일시정지", "command")

    @pyqtSlot()
    def resume(self):
        if self._paused:
            self._paused = False
            self._log("INFO", "재개", "command")

    @pyqtSlot()
    def stop(self):
        if self._state == "MOVING":
            self._target = None; self._jog = None; self._paused = False; self._progress = None
            self._state = "STANDBY"
            self._log("INFO", "정지", "command")

    # ---------- 주기 처리 ----------
    def _step(self, dt):
        if self._state != "MOVING" or self._paused:
            return
        if self._jog is not None:
            if time.monotonic() > self._jog_deadline:
                self._jog = None
                self._state = "STANDBY"
                self._log("WARN", "조그 신호가 끊겨 정지했습니다")
                return
            kind, axis, d, pct = self._jog
            if kind == "J":
                lim = JOINT_LIMITS[axis]
                self._q[axis] = max(-lim, min(lim, self._q[axis] + d * pct / 100 * JOINT_JOG_RATE * dt))
            else:
                tgt = fk(self._q)
                tgt[axis] += d * pct / 100 * TASK_JOG_MMPS * dt
                q, err = ik(tgt, self._q)
                if err > 1.0 or any(abs(q[i]) > JOINT_LIMITS[i] for i in range(3)):
                    self._jog = None
                    self._state = "STANDBY"
                    self._log("WARN", "더 갈 수 없는 위치라 조그를 멈췄습니다")
                else:
                    self._q[:3] = q[:3]
        elif self._target is not None:
            remain = max(abs(t - c) for t, c in zip(self._target, self._q))
            step = self._rate * dt
            if remain <= step:
                self._q = list(self._target)
                self._target = None
                self._progress = 100.0
                self._state = "STANDBY"
                self._log("INFO", "이동 완료")
            else:
                k = step / remain
                self._q = [c + (t - c) * k for t, c in zip(self._target, self._q)]
                self._progress = 100.0 * (1 - (remain - step) / self._total)

    @pyqtSlot()
    def _poll(self):
        dt = PERIOD_MS / 1000
        prev_q, prev_p = list(self._q), fk(self._q)
        self._step(dt)
        p = fk(self._q)
        lin = math.dist(p, prev_p) / dt
        ang = max(abs(a - b) for a, b in zip(self._q, prev_q)) / dt
        moving = self._state == "MOVING" and not self._paused
        self._temp = min(max(self._temp + (0.004 if moving else -0.002), 36.0), 52.0)
        fz = -90.0 if self._spike > 0 else random.gauss(0, 0.4)
        self._spike = max(0, self._spike - 1)
        force = [random.gauss(0, 0.4) + 0.01 * lin, random.gauss(0, 0.4), fz]
        self._seq += 1
        self.data_received.emit({
            "state": self._state, "paused": self._paused, "mode": self._mode,
            "joints": list(self._q),
            "tcp": p + [180 + self._q[3] * 0.2, self._q[4] - 90, self._q[5] * 0.5],
            "tcp_speed": lin, "ang_speed": ang,
            "motor_temp": [self._temp + i * 0.7 for i in range(6)],
            "force": force, "collision": self._collision,
            "progress": self._progress,
            "link": {"ros2": True, "controller": True, "gripper": True},
            "stamp": time.monotonic(), "seq": self._seq,
        })
