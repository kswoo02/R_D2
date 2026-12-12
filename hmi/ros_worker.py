"""M0609 실제 로봇 워커 (ROS2).

!! 이 PC 에서는 실행해 본 적이 없다. 메인 노트북에서 먼저 `sodvir`(가상 모드)로 확인하고
!! 그다음 `sodreal` 로 옮길 것. 처음에는 비상정지 버튼에 손을 둔다.

서비스/토픽 이름은 labter(key_move.py)가 실제로 쓰는 것을 따랐다.
    네임스페이스 dsr01, 컨트롤러 접두어 dsr_controller2/
    상태 조회   system/get_robot_state, system/get_robot_mode, aux_control/get_current_posx,
                aux_control/get_tool_force, 토픽 joint_states
    제어       system/set_robot_control, system/set_robot_mode, motion/move_joint, motion/move_line,
                motion/move_pause, motion/move_resume, motion/move_stop, motion/jog, motion/jog_multi

화면에서 값을 받지 못하는 것(0 또는 None 으로 채운다):
    progress    -> None (이동 진행률 없음)
    link.gripper -> gripper_joint_states 토픽이 1초 안에 들어오는지 (그리퍼 노드 동작 여부이며, 실제 그리퍼 하드웨어까지 확인하지는 않는다)
"""
import math
import os
import time

import rclpy
from PyQt5.QtCore import QObject, QTimer, pyqtSignal, pyqtSlot
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dsr_msgs2.msg import RobotDisconnection, RobotError
from dsr_msgs2.srv import (GetCurrentPosj, GetCurrentPosx, GetExternalTorque, GetJointTorque, GetRobotMode, GetRobotState, GetToolForce, Jog,
                           JogMulti, MoveJoint, MoveLine, MovePause, MoveResume, MoveStop,
                           SetRobotControl, SetRobotMode)

from run_tracker import RunTracker
from config import SOURCE_NAMES, HOME_POSE, JOG_DEADMAN_S, JOG_REQUIRES_MANUAL, MOVE_REQUIRES_AUTO

ROBOT_ID = "dsr01"
PERIOD_MS = 200
POS_QUERY_S = 0.25                 # 움직이는 동안 관절·TCP 위치 조회 간격 (응답이 5~15ms 라 부담이 적다). 멈춰 있을 때는 SLOW_QUERY_S
SLOW_QUERY_S = 1.0                 # 위치·힘·모드 조회 간격 (로봇에 묻는 서비스는 느리게)
CTRL_TIMEOUT_S = 3.0                # 컨트롤러 응답이 이만큼 없으면 '끊김'
CLIENT_RESET_S = 4.0               # 끊김이 이만큼 이어지면 서비스 클라이언트를 새로 만든다
SPIN_MS = 10                       # 수신 처리 주기
SPIN_BURST = 30                    # 한 번에 처리할 최대 이벤트 수
MOVE_RATE = 90.0                     # 목표 이동 100% 일 때 [deg/s]
LIN_RATE = 250.0                     # 직선 이동 100% 일 때 [mm/s]
# 번호는 dsr_common2 의 DRFC.py(STATE_*) 정의를 따른다
STATE_NAMES = {0: "INITIALIZING", 1: "STANDBY", 2: "MOVING", 3: "SAFE_OFF", 4: "TEACHING",
               5: "SAFE_STOP", 6: "EMERGENCY_STOP", 7: "HOMMING", 8: "RECOVERY",
               9: "SAFE_STOP2", 10: "SAFE_OFF2", 15: "NOT_READY"}


class RosWorker(QObject):
    connection_changed = pyqtSignal(bool)
    data_received = pyqtSignal(dict)
    log = pyqtSignal(str, str, str)       # (레벨 INFO/WARN/ERROR, 종류 event/command, 내용)

    def __init__(self):
        super().__init__()
        self._timer = None
        self._spin_timer = None
        self._ctrl_lost = None
        self._ctrl_warned = False
        self._slow_stamp = {}
        self._node = None
        self._clients = {}
        self._q = None                    # 실제 관절각 [deg]. get_current_posj 응답을 받기 전에는 None
        self._q_stamp = 0.0               # joint_states 토픽을 마지막으로 받은 시각 (연결 표시용)
        self._posj_stamp = 0.0            # get_current_posj 응답을 마지막으로 받은 시각
        self._posx_stamp = 0.0            # get_current_posx 응답을 마지막으로 받은 시각
        self._topic_n = 0                 # joint_states 메시지 수 (수신 주기 계산용)
        self._topic_hz = None
        self._topic_t = time.monotonic()
        self._rtt = None                  # 상태 조회 왕복 시간 [ms]
        # 데이터 흐름 표: 이름 -> 받은 횟수, 시간 초과 횟수, 마지막 수신 시각, 1초 구간 계수, 주기 [Hz]
        self._src = {k: {"n": 0, "fail": 0, "last": None, "win": 0, "hz": None} for k in SOURCE_NAMES}
        self._src_t = time.monotonic()
        self._results = []                # 최근 조회 결과 (1 = 응답, 0 = 시간 초과) → 손실률
        self._goal = None                 # 진행 중인 이동 목표 (진행률 계산용)
        self._g_stamp = 0.0
        self._runs = RunTracker()
        self._state = "NOT_READY"
        self._state_ok = False
        self._state_stamp = 0.0
        self._mode = "MANUAL"
        self._paused = False
        self._tcp = None                  # 실제 TCP [x,y,z,rx,ry,rz]. 응답을 받기 전에는 None
        self._force = None
        self._ext_torque = None           # 관절 6개 외부 토크 [Nm]. 응답을 받기 전에는 None
        self._joint_torque = None         # 관절 6개 토크 센서 값 [Nm]
        self._prev_tcp = None
        self._prev_tcp_t = 0.0
        self._prev_q = None
        self._prev_t = None
        self._lin = None                  # 속도는 위치 응답이 두 번 이상 와야 계산된다
        self._ang = None
        self._inflight = {}               # 이름 -> 아직 응답이 안 온 조회 요청
        self._jog_kind = None
        self._jog_deadline = 0.0
        self._seq = 0

    def _log(self, level, msg, kind="event"):
        self.log.emit(level, kind, msg)

    # ---------- 수명 ----------
    _CLIENT_SPECS = (
            ("state", GetRobotState, "system/get_robot_state"),
            ("get_mode", GetRobotMode, "system/get_robot_mode"),
            ("posx", GetCurrentPosx, "aux_control/get_current_posx"),
            ("posj", GetCurrentPosj, "aux_control/get_current_posj"),
            ("force", GetToolForce, "aux_control/get_tool_force"),
            ("ext_torque", GetExternalTorque, "aux_control/get_external_torque"),
            ("joint_torque", GetJointTorque, "aux_control/get_joint_torque"),
            ("control", SetRobotControl, "system/set_robot_control"),
            ("set_mode", SetRobotMode, "system/set_robot_mode"),
            ("movej", MoveJoint, "motion/move_joint"),
            ("movel", MoveLine, "motion/move_line"),
            ("pause", MovePause, "motion/move_pause"),
            ("resume", MoveResume, "motion/move_resume"),
            ("stop", MoveStop, "motion/move_stop"),
            ("jog", Jog, "motion/jog"),
            ("jog_multi", JogMulti, "motion/jog_multi"),
    )

    def _make_clients(self):
        p = "dsr_controller2/"
        self._clients = {key: self._node.create_client(typ, p + name)
                         for key, typ, name in self._CLIENT_SPECS}
        self._inflight = {}

    def _reset_clients(self):
        """응답 경로가 틀어져 컨트롤러 응답이 오지 않을 때 클라이언트를 새로 만든다."""
        for c in self._clients.values():
            self._node.destroy_client(c)
        self._make_clients()
        self._log("WARN", "컨트롤러 응답이 없어 서비스 연결을 다시 만듭니다")

    @pyqtSlot()
    def start_polling(self):
        if not rclpy.ok():
            # 슈퍼 클라이언트는 `ros2 topic list` 같은 조회용이다. 앱이 이 모드면 서비스 응답이
            # 연결되지 않아 컨트롤러가 끊긴 것으로 보이므로(.envrc 가 켜 둔다) 여기서 끈다.
            os.environ.pop("ROS_SUPER_CLIENT", None)
            rclpy.init()
        self._node = rclpy.create_node("hmi_worker", namespace=ROBOT_ID)
        self._node.create_subscription(JointState, "joint_states", self._on_joint, 10)
        self._node.create_subscription(JointState, "gripper_joint_states", self._on_gripper, 10)
        self._node.create_subscription(JointState, "/onrobot_joint_states", lambda m: self._note("onrobot_joint_states"), 10)
        self._node.create_subscription(RobotError, "error", self._on_error, 100)
        self._node.create_subscription(RobotDisconnection, "robot_disconnection", self._on_disconnection, 10)
        self._node.create_subscription(String, "/labter/run", self._on_run, 10)
        self._make_clients()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll)
        self._timer.start(PERIOD_MS)
        # 수신 처리 전용 타이머. spin_once 는 한 번에 이벤트 하나만 처리하므로
        # joint_states(약 100Hz)가 서비스 응답을 밀어내지 않게 자주, 여러 번 비운다.
        self._spin_timer = QTimer(self)
        self._spin_timer.timeout.connect(self._spin)
        self._spin_timer.start(SPIN_MS)
        self._log("INFO", "ROS2 노드 시작 · 컨트롤러 응답을 기다립니다")

    @pyqtSlot()
    def stop_polling(self):
        if self._spin_timer:
            self._spin_timer.stop()
            self._spin_timer = None
        if self._timer:
            self._timer.stop()
            self._timer = None
        if self._node is not None:
            self._send_jog_stop()
            self._node.destroy_node()
            self._node = None

    @pyqtSlot()
    def shutdown(self):
        """창을 닫을 때 호출. 움직이던 동작을 멈추고 노드를 정리한다. (서보는 끄지 않는다)"""
        if self._spin_timer:
            self._spin_timer.stop()
            self._spin_timer = None
        if self._timer:
            self._timer.stop()
            self._timer = None
        if self._node is None:
            return
        self._send_jog_stop()
        if self._state == "MOVING":
            r = MoveStop.Request(); r.stop_mode = 1       # DR_QSTOP
            self._log("INFO", "종료: 진행 중인 동작을 정지합니다", "command")
            self._call("stop", r, what="종료 정지")
        # 요청이 실제로 전송되도록 잠깐 돌려 준다
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            rclpy.spin_once(self._node, timeout_sec=0.02)
        self._node.destroy_node()
        self._node = None
        if rclpy.ok():
            rclpy.shutdown()

    def _note(self, key, ok=True):
        s = self._src.get(key)
        if s is None:
            return
        if ok:
            s["n"] += 1; s["win"] += 1; s["last"] = time.monotonic()
        else:
            s["fail"] += 1

    def _on_run(self, msg):
        self._note("labter_run")
        self._runs.on_message(msg.data)

    def _on_error(self, msg):
        self._note("error")
        lv = {1: "INFO", 2: "WARN", 3: "ERROR"}.get(msg.level, "WARN")
        text = " ".join(t for t in (msg.msg1, msg.msg2, msg.msg3) if t)
        self._log(lv, f"컨트롤러 오류 (그룹 {msg.group}, 코드 {msg.code}): {text}")

    def _on_disconnection(self, msg):
        self._note("robot_disconnection")
        self._log("ERROR", "컨트롤러가 로봇과의 연결 끊김을 알렸습니다")

    def _on_gripper(self, msg):
        self._g_stamp = time.monotonic()
        self._note("gripper_joint_states")

    def _on_joint(self, msg):
        # joint_states 값은 컨트롤러에서 갱신이 멈춰 있는 경우가 있어 화면 값으로 쓰지 않는다.
        # 연결 표시(토픽이 들어오는지)와 수신 주기에만 쓰고, 관절각은 get_current_posj 로 읽는다.
        self._q_stamp = time.monotonic()
        self._topic_n += 1
        self._note("joint_states")

    # ---------- 서비스 호출 (응답을 기다리지 않는다) ----------
    def _call(self, key, req, on_done=None, what=None):
        cli = self._clients.get(key)
        if cli is None or not cli.service_is_ready():
            if what:
                self._log("ERROR", f"{what}: 컨트롤러 서비스가 없습니다 (로봇 연결 확인)")
            return False
        fut = cli.call_async(req)

        def done(f):
            try:
                res = f.result()
            except Exception as e:                     # noqa: BLE001
                self._log("ERROR", f"{what or key}: 호출 실패 ({e})")
                return
            ok = getattr(res, "success", True)
            if what and not ok:
                self._log("ERROR", f"{what}: 컨트롤러가 거부했습니다 (상태 {self._state}, 모드 {self._mode})")
            if on_done:
                on_done(res)
        fut.add_done_callback(done)
        return True

    # ---------- 안전 ----------
    @pyqtSlot()
    def estop(self):
        # 소프트웨어 정지일 뿐이다. 물리 비상정지 스위치를 대신하지 않는다.
        self._send_jog_stop()
        self._goal = None
        r = MoveStop.Request(); r.stop_mode = 0           # DR_QSTOP_STO
        self._log("ERROR", "비상정지 (소프트웨어)", "command")
        self._call("stop", r, what="비상정지")

    @pyqtSlot()
    def reset_estop(self):
        r = SetRobotControl.Request(); r.robot_control = 2   # RESET_SAFET_STOP
        self._log("INFO", "비상정지 해제 요청", "command")
        self._call("control", r, what="비상정지 해제")

    @pyqtSlot()
    def servo_on(self):
        r = SetRobotControl.Request()
        r.robot_control = 3 if self._state in ("SAFE_OFF", "SAFE_OFF2") else 2   # RESET_SAFET_OFF / RESET_SAFET_STOP
        self._log("INFO", "서보 켜기", "command")
        self._call("control", r, what="서보 켜기")

    @pyqtSlot(str)
    def set_mode(self, mode):
        if self._state == "MOVING":
            self._log("WARN", "움직이는 동안에는 모드를 바꿀 수 없습니다")
            return
        r = SetRobotMode.Request(); r.robot_mode = 1 if mode == "AUTO" else 0
        self._log("INFO", f"모드 변경: {'자동' if mode == 'AUTO' else '수동'}", "command")
        self._call("set_mode", r, what="모드 변경")

    # ---------- 이동 ----------
    def _can_move(self):
        if self._state != "STANDBY":
            self._log("WARN", "이동은 대기 상태에서만 할 수 있습니다")
            return False
        if MOVE_REQUIRES_AUTO and self._mode != "AUTO":
            self._log("WARN", "이동은 자동 모드에서만 할 수 있습니다")
            return False
        return True

    def _movej(self, pos, pct):
        r = MoveJoint.Request()
        r.pos = [float(v) for v in pos]
        r.vel = max(1.0, pct / 100 * MOVE_RATE)
        r.acc = r.vel * 2
        r.time = 0.0; r.radius = 0.0; r.mode = 0; r.blend_type = 0
        r.sync_type = 1                                   # ASYNC: 응답을 기다리지 않고 바로 돌려받는다
        if self._call("movej", r, what="관절 이동") and self._q is not None:
            self._goal = {"kind": "J", "target": [float(v) for v in pos], "start": list(self._q),
                          "sent": time.monotonic(), "moved": False, "done_at": None}

    @pyqtSlot(int)
    def go_home(self, pct):
        if self._can_move():
            self._log("INFO", f"홈 위치로 이동 ({pct}%)", "command")
            self._movej(HOME_POSE, pct)

    @pyqtSlot(list, int)
    def move_joint(self, pos, pct):
        if self._can_move():
            self._log("INFO", "관절 이동 " + ", ".join(f"{v:g}" for v in pos) + f" ({pct}%)", "command")
            self._movej(pos, pct)

    @pyqtSlot(float, float, float, int)
    def move_linear(self, x, y, z, pct):
        if not self._can_move():
            return
        if self._tcp is None:
            self._log("WARN", "현재 TCP 값을 아직 받지 못해 직선 이동을 막았습니다 (자세를 알 수 없음)")
            return
        r = MoveLine.Request()
        r.pos = [x, y, z] + list(self._tcp[3:])           # 자세는 현재 값 유지
        r.vel = [max(1.0, pct / 100 * LIN_RATE), 60.0]
        r.acc = [r.vel[0] * 2, 120.0]
        r.time = 0.0; r.radius = 0.0; r.ref = 0; r.mode = 0; r.blend_type = 0; r.sync_type = 1
        self._log("INFO", f"직선 이동 X{x:g} Y{y:g} Z{z:g} ({pct}%)", "command")
        if self._call("movel", r, what="직선 이동"):
            self._goal = {"kind": "L", "target": [x, y, z], "start": list(self._tcp[:3]),
                          "sent": time.monotonic(), "moved": False, "done_at": None}

    # ---------- 조그 ----------
    def _can_jog(self):
        if JOG_REQUIRES_MANUAL and self._mode != "MANUAL":
            self._log("WARN", "조그는 수동 모드에서만 할 수 있습니다")
            return False
        if self._state not in ("STANDBY", "MOVING"):
            self._log("WARN", "조그를 할 수 있는 상태가 아닙니다")
            return False
        return True

    @pyqtSlot(int, int, int)
    def jog(self, joint, direction, pct):
        if not self._can_jog():
            return
        r = Jog.Request(); r.jog_axis = joint; r.move_reference = 0; r.speed = float(direction * pct)
        if self._jog_kind is None:
            self._log("INFO", f"조그 J{joint + 1} {'+' if direction > 0 else '-'} {pct}%", "command")
        self._jog_kind = "J"; self._jog_deadline = time.monotonic() + JOG_DEADMAN_S
        self._call("jog", r, what="조그")

    @pyqtSlot(int, int, int)
    def jog_task(self, axis, direction, pct):
        if not self._can_jog():
            return
        r = JogMulti.Request()
        r.jog_axis = [float(direction) if i == axis else 0.0 for i in range(6)]
        r.move_reference = 0; r.speed = float(pct)
        if self._jog_kind is None:
            self._log("INFO", f"조그 {'XYZ'[axis]} {'+' if direction > 0 else '-'} {pct}%", "command")
        self._jog_kind = "T"; self._jog_deadline = time.monotonic() + JOG_DEADMAN_S
        self._call("jog_multi", r, what="조그")

    def _send_jog_stop(self):
        kind, self._jog_kind = self._jog_kind, None
        if kind == "J":
            r = Jog.Request(); r.jog_axis = 0; r.move_reference = 0; r.speed = 0.0
            self._call("jog", r)
        elif kind == "T":
            r = JogMulti.Request(); r.jog_axis = [0.0] * 6; r.move_reference = 0; r.speed = 0.0
            self._call("jog_multi", r)

    @pyqtSlot()
    def jog_stop(self):
        if self._jog_kind is not None:
            self._send_jog_stop()
            self._log("INFO", "조그 정지")

    # ---------- 일시정지 / 정지 ----------
    @pyqtSlot()
    def pause(self):
        if self._state == "MOVING" and not self._paused:
            self._paused = True
            self._log("INFO", "일시정지", "command")
            self._call("pause", MovePause.Request(), what="일시정지")

    @pyqtSlot()
    def resume(self):
        if self._paused:
            self._paused = False
            self._log("INFO", "재개", "command")
            self._call("resume", MoveResume.Request(), what="재개")

    @pyqtSlot()
    def stop(self):
        if self._state == "MOVING":
            self._paused = False
            self._goal = None
            r = MoveStop.Request(); r.stop_mode = 1       # DR_QSTOP
            self._log("INFO", "정지", "command")
            self._call("stop", r, what="정지")

    # ---------- 주기 처리 ----------
    def _query(self, key, req, on_done):
        """이전 조회가 끝나지 않았으면 새로 보내지 않는다 (요청이 쌓이는 것을 막는다)."""
        if self._inflight.get(key):
            return
        self._inflight[key] = True
        t0 = time.monotonic()
        state = {"closed": False}

        def record(ok):
            self._results.append(1 if ok else 0)
            del self._results[:-200]

        def done(res):
            if state["closed"]:
                return
            state["closed"] = True
            self._inflight[key] = False
            ms = (time.monotonic() - t0) * 1000
            if key == "state":
                self._rtt = ms if self._rtt is None else 0.7 * self._rtt + 0.3 * ms
            record(True)
            self._note(key)
            on_done(res)

        def timeout():
            if not state["closed"]:
                state["closed"] = True
                self._inflight[key] = False
                record(False)
                self._note(key, False)
        if not self._call(key, req, done):
            self._inflight[key] = False
        else:
            # 응답이 영영 안 와도 다음 주기에 다시 시도할 수 있도록 시간 제한 (이 경우 손실로 센다)
            QTimer.singleShot(1500, timeout)

    def _spin(self):
        node = self._node
        if node is None:
            return
        for _ in range(SPIN_BURST):
            rclpy.spin_once(node, timeout_sec=0)

    def _progress(self, now):
        """진행 중인 이동의 진행률 [%]. 목표까지 남은 거리를 실제 위치로 계산한다. 이동이 없으면 None."""
        g = self._goal
        if g is None:
            return None
        if self._state == "MOVING":
            g["moved"] = True
        if g["done_at"] is not None:
            if now - g["done_at"] > 2.0:
                self._goal = None
                return None
            return 100.0
        if g["moved"] and self._state != "MOVING":
            g["done_at"] = now
            return 100.0
        if not g["moved"] and now - g["sent"] > 3.0:       # 보냈는데 움직이지 않았다
            self._goal = None
            return None
        if g["kind"] == "J":
            cur, tgt, st = self._q, g["target"], g["start"]
            total = max(abs(a - b) for a, b in zip(st, tgt))
            rem = max(abs(a - b) for a, b in zip(cur, tgt))
        else:
            cur, tgt, st = self._tcp[:3], g["target"], g["start"]
            total, rem = math.dist(st, tgt), math.dist(cur, tgt)
        if total < 0.5:
            return None
        return max(0.0, min(100.0, 100.0 * (1.0 - rem / total)))

    def _poll(self):
        now = time.monotonic()

        def on_state(res):
            new = STATE_NAMES.get(res.robot_state)
            if new is None:
                new = "NOT_READY"
                self._log("WARN", f"알 수 없는 로봇 상태 번호 {res.robot_state}")
            if new != self._state:
                self._log("INFO", f"로봇 상태: {self._state} → {new} ({res.robot_state})")
            self._state = new
            self._state_ok = True
            self._state_stamp = time.monotonic()

        def on_mode(res):
            self._mode = "AUTO" if res.robot_mode == 1 else "MANUAL"

        def on_posx(res):
            if res.success and res.task_pos_info:
                tcp = list(res.task_pos_info[0].data[:6])
                t = time.monotonic()
                # TCP 위치는 느리게(SLOW_QUERY_S) 갱신되므로 속도도 갱신될 때만 계산한다
                if self._prev_tcp is not None and t > self._prev_tcp_t:
                    self._lin = math.dist(tcp[:3], self._prev_tcp[:3]) / (t - self._prev_tcp_t)
                self._tcp, self._prev_tcp, self._prev_tcp_t = tcp, tcp, t
                self._posx_stamp = t

        def on_posj(res):
            if res.success:
                t = time.monotonic()
                q = [float(v) for v in res.pos[:6]]
                if self._prev_q is not None and t > self._prev_t:
                    self._ang = max(abs(a - b) for a, b in zip(q, self._prev_q)) / (t - self._prev_t)
                self._prev_q, self._prev_t = q, t
                self._q, self._posj_stamp = q, t

        def on_force(res):
            if res.success:
                self._force = list(res.tool_force[:3])

        def on_ext_torque(res):
            if res.success:
                self._ext_torque = [float(v) for v in res.ext_torque[:6]]

        def on_joint_torque(res):
            if res.success:
                self._joint_torque = [float(v) for v in res.jts[:6]]

        # dsr_controller2 의 서비스 콜백은 한 번에 하나씩 처리된다. 하나가 막히면 전부 멈추므로
        # 가벼운 상태 조회만 자주 보내고, 로봇에 묻는 조회(위치·힘·모드)는 느리게 보낸다.
        # 컨트롤러가 응답하지 않는 동안에는 상태 조회 하나만 보내 요청이 쌓이지 않게 한다.
        self._query("state", GetRobotState.Request(), on_state)
        if self._state_ok and now - self._state_stamp < CTRL_TIMEOUT_S:
            if now - self._slow_stamp.get("mode", 0.0) >= SLOW_QUERY_S:
                self._slow_stamp["mode"] = now
                self._query("get_mode", GetRobotMode.Request(), on_mode)
            pos_s = POS_QUERY_S if self._state == "MOVING" else SLOW_QUERY_S   # 움직일 때만 빠르게
            if now - self._slow_stamp.get("posx", 0.0) >= pos_s:
                self._slow_stamp["posx"] = now
                r = GetCurrentPosx.Request(); r.ref = 0
                self._query("posx", r, on_posx)
            if now - self._slow_stamp.get("posj", 0.0) >= pos_s:
                self._slow_stamp["posj"] = now
                self._query("posj", GetCurrentPosj.Request(), on_posj)
            if now - self._slow_stamp.get("force", 0.0) >= SLOW_QUERY_S:
                self._slow_stamp["force"] = now
                r = GetToolForce.Request(); r.ref = 0
                self._query("force", r, on_force)
            if now - self._slow_stamp.get("ext_torque", 0.0) >= SLOW_QUERY_S:
                self._slow_stamp["ext_torque"] = now
                self._query("ext_torque", GetExternalTorque.Request(), on_ext_torque)
            if now - self._slow_stamp.get("joint_torque", 0.0) >= SLOW_QUERY_S:
                self._slow_stamp["joint_torque"] = now
                self._query("joint_torque", GetJointTorque.Request(), on_joint_torque)

        # 조그 데드맨: 화면에서 0.2초마다 다시 보내므로 끊기면 스스로 멈춘다
        if self._jog_kind is not None and now > self._jog_deadline:
            self._send_jog_stop()
            self._log("WARN", "조그 신호가 끊겨 정지했습니다")

        if now - self._src_t >= 1.0:
            for s in self._src.values():
                s["hz"] = s["win"] / (now - self._src_t); s["win"] = 0
            self._src_t = now
        # 수신 주기: joint_states 토픽이 실제로 들어오는 횟수
        if now - self._topic_t >= 1.0:
            self._topic_hz = self._topic_n / (now - self._topic_t)
            self._topic_n, self._topic_t = 0, now

        joints_ok = now - self._q_stamp < 1.0
        ctrl_ok = self._state_ok and now - self._state_stamp < CTRL_TIMEOUT_S
        if ctrl_ok:
            self._ctrl_lost = None
        elif self._ctrl_lost is None:
            self._ctrl_lost = now
        elif now - self._ctrl_lost > CLIENT_RESET_S:
            self._ctrl_lost = now
            if self._clients["state"].service_is_ready():     # 서비스는 보이는데 응답만 없을 때
                self._reset_clients()
        # 연결 표시는 토픽(관절 값)이 들어오는지로 판단한다. 컨트롤러 서비스 응답은 따로 보고,
        # 응답이 없으면 로봇 상태를 알 수 없으니 "준비 안 됨"으로 두어 제어를 막는다.
        self.connection_changed.emit(joints_ok)
        if not joints_ok:
            self._state_ok = ctrl_ok
            return                                          # 수신 끊김은 화면이 타임아웃으로 판단한다
        if not ctrl_ok:
            self._state_ok = False
            self._state = "NOT_READY"
            # 시작 직후에는 서비스를 찾는 데 잠깐 걸리므로, 3초 넘게 응답이 없을 때만 알린다
            if not self._ctrl_warned and self._ctrl_lost is not None and now - self._ctrl_lost > 3.0:
                self._ctrl_warned = True
                self._log("WARN", "컨트롤러 서비스 응답이 없습니다. 관절 값만 표시하고 제어는 막습니다")
        else:
            self._ctrl_warned = False
        # 관절각과 TCP 는 컨트롤러가 실제로 알려 준 값만 화면에 보낸다. 아직 못 받았으면 보내지 않는다.
        if (self._q is None or self._tcp is None
                or now - self._posj_stamp > 3.0 or now - self._posx_stamp > 3.0):
            return
        self._seq += 1
        loss = (100.0 * (1 - sum(self._results) / len(self._results))) if self._results else None
        self.data_received.emit({
            "state": self._state, "paused": self._paused, "mode": self._mode,
            "joints": list(self._q), "tcp": list(self._tcp),
            "tcp_speed": self._lin, "ang_speed": self._ang,
            "force": list(self._force) if self._force is not None else None,
            "ext_torque": list(self._ext_torque) if self._ext_torque is not None else None,
            "joint_torque": list(self._joint_torque) if self._joint_torque is not None else None,
            "collision": self._state == "SAFE_STOP",
            "progress": self._progress(now),
            "latency_ms": self._rtt, "loss_pct": loss, "topic_hz": self._topic_hz,
            "link": {"ros2": joints_ok, "controller": ctrl_ok, "gripper": now - self._g_stamp < 1.0},
            "sources": [{"key": k, "hz": s["hz"], "n": s["n"], "fail": s["fail"],
                         "age": None if s["last"] is None else now - s["last"]}
                        for k, s in self._src.items()],
            "runs": self._runs.snapshot(),                 # 지금 도는 작업, 마지막 작업 (/labter/run 신호)
            "stamp": now, "seq": self._seq,
        })
