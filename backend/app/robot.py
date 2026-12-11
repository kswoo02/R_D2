"""랩퍼 로봇 드라이버. SimDriver 는 로봇 없이 화면 확인용, DsrDriver 는 실제 M0609 + RG2.

DsrDriver 는 ROS2 환경(sod)이 적용된 터미널에서만 import 가 된다.
"""
import threading
import time

import yaml

DO_CLOSE = (1, 0)   # (DO1, DO2) 쥐기. grip_test.py 와 같은 규칙.
DO_OPEN = (0, 1)    # 놓기


class Aborted(Exception):
    """비상정지/중단으로 동작이 끊겼다."""


class RobotError(Exception):
    pass


class SimDriver:
    """각 단계를 시간만 흘려 보낸다. 중단 신호에 즉시 반응한다."""
    name = "시뮬레이션"

    def __init__(self, step_seconds=3.4):  # 3D 화면의 동작 한 단계가 끝나는 시간에 맞춘다
        self.step_seconds = step_seconds
        self._abort = threading.Event()

    def connect(self):
        return True

    def is_connected(self):
        return True

    def prepare_run(self):
        self._abort.clear()

    def run_step(self, step):
        end = time.time() + self.step_seconds
        while time.time() < end:
            if self._abort.is_set():
                raise Aborted()
            time.sleep(0.05)

    def stop(self):
        self._abort.set()

    def close(self):
        pass


class DsrDriver:
    """두산 M0609 + RG2(DO 1,2). 이 PC 에서 DSR_ROBOT2 를 부르면 DDS 로 로봇 노트북에 전달된다."""
    name = "실제 로봇"
    ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"

    def __init__(self, poses_path):
        with open(poses_path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        self.poses = cfg["poses"]
        self.pour_cfg = cfg["pour"]
        self.shake_cfg = cfg["shake"]
        self.vel, self.acc = cfg["speed"]["vel"], cfg["speed"]["acc"]
        missing = [k for k, v in self.poses.items() if not v]
        if missing:
            raise RobotError("poses.yaml 에 좌표가 비어 있습니다: " + ", ".join(missing))
        self._abort = threading.Event()
        self._dsr = None
        self._connected = False

    # ---- 연결 ----
    def connect(self):
        import rclpy
        import DR_init
        DR_init.__dsr__id, DR_init.__dsr__model = self.ROBOT_ID, self.ROBOT_MODEL
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("labper_motion", namespace=self.ROBOT_ID)
        DR_init.__dsr__node = node
        import DSR_ROBOT2 as dsr
        from DR_common2 import posj
        self._dsr, self._posj = dsr, posj

        for client in (dsr._ros2_set_current_tool, dsr._ros2_set_current_tcp,
                       dsr._ros2_set_digital_output):
            if not client.wait_for_service(timeout_sec=5.0):
                raise RobotError(f"로봇 서비스에 연결되지 않습니다: {client.srv_name}")
        if dsr.get_robot_state() == -1:
            raise RobotError("로봇이 응답하지 않습니다 (get_robot_state = -1)")
        # 툴/TCP 는 수동 모드에서만 설정된다. 설정 뒤 자동 모드로 복귀.
        dsr.set_robot_mode(0)
        ok = dsr.set_tool("Tool Weight") == 0 and dsr.set_tcp("GripperDA_v1") == 0
        if not (dsr.set_robot_mode(1) == 0 and ok):
            raise RobotError("툴/TCP 설정 실패 (펜던트에 Tool Weight, GripperDA_v1 등록 필요)")
        self._start_stop_channel()
        self._connected = True
        return True

    def _start_stop_channel(self):
        """정지 전용 노드. 동작 스레드가 서비스 응답을 기다리는 중에도 정지 요청을 보낼 수 있다."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from dsr_msgs2.srv import MoveStop
        self._MoveStop = MoveStop
        self._stop_node = rclpy.create_node("labper_stop", namespace=self.ROBOT_ID)
        self._stop_cli = self._stop_node.create_client(MoveStop, "motion/move_stop")
        self._stop_exec = SingleThreadedExecutor()
        self._stop_exec.add_node(self._stop_node)
        threading.Thread(target=self._stop_exec.spin, daemon=True).start()

    def is_connected(self):
        if not self._connected:
            return False
        try:
            return self._dsr.get_robot_state() != -1
        except Exception:
            return False

    # ---- 동작 ----
    def prepare_run(self):
        self._abort.clear()

    def stop(self):
        self._abort.set()
        if self._stop_cli.service_is_ready():
            req = self._MoveStop.Request()
            req.stop_mode = 1   # DR_QSTOP
            self._stop_cli.call_async(req)

    def _check(self):
        if self._abort.is_set():
            raise Aborted()

    def _go(self, name, tweak=None):
        self._check()
        j = list(self.poses[name])
        if tweak:
            tweak(j)
        ret = self._dsr.movej(self._posj(j), vel=self.vel, acc=self.acc)
        self._check()
        if ret != 0:
            raise RobotError(f"이동 실패: {name} (ret={ret})")

    def _do(self, pair):
        self._check()
        for idx, val in ((1, 0), (2, 0), (1, pair[0]), (2, pair[1])):
            if self._dsr.set_digital_output(idx, val) != 0:
                raise RobotError(f"DO{idx} 설정 실패")
        time.sleep(1.0)

    def _hold(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self._check()
            time.sleep(0.05)

    def run_step(self, step):
        a, p = step["action"], step["params"]
        if a == "pick":
            r = p["reagent"]
            self._do(DO_OPEN)
            self._go(f"shelf_{r}_above")
            self._go(f"shelf_{r}_grasp")
            self._do(DO_CLOSE)
            self._go(f"shelf_{r}_above")
        elif a == "move_to_beaker":
            self._go("beaker_front_above")
            self._go("pour_ready")
        elif a == "pour":
            t = self.pour_cfg[p["amount"]]
            self._go("pour_ready", lambda j: j.__setitem__(5, j[5] + t["tilt_deg"]))
            self._hold(t["hold_s"])
            self._go("pour_ready")
        elif a == "put_back":
            r = p["reagent"]
            self._go("beaker_front_above")
            self._go(f"shelf_{r}_above")
            self._go(f"shelf_{r}_grasp")
            self._do(DO_OPEN)
            self._go(f"shelf_{r}_above")
        elif a == "pick_beaker":
            self._do(DO_OPEN)
            self._go("beaker_grasp_above")
            self._go("beaker_grasp")
            self._do(DO_CLOSE)
            self._go("beaker_grasp_above")
        elif a == "shake":
            amp, n = self.shake_cfg["amplitude_deg"], self.shake_cfg["cycles"]
            self._go("shake_center")
            for _ in range(n):
                self._go("shake_center", lambda j: j.__setitem__(5, j[5] + amp))
                self._go("shake_center", lambda j: j.__setitem__(5, j[5] - amp))
            self._go("shake_center")
        elif a == "place_beaker":
            self._go("beaker_grasp_above")
            self._go("beaker_grasp")
            self._do(DO_OPEN)
            self._go("beaker_grasp_above")
        elif a == "home":
            self._go("home")
        else:
            raise RobotError(f"알 수 없는 동작: {a}")

    def close(self):
        import rclpy
        try:
            self._stop_exec.shutdown()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
