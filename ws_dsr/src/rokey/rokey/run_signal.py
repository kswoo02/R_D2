# -*- coding: utf-8 -*-
"""실행 신호: 프로그램이 도는 동안 /labter/run 토픽으로 시작·진행·끝을 알림.
관제 PC 의 수집기(pm2 rd2-collector)가 이 신호를 듣고 그동안의 /dsr01/joint_states 를 저장해 MinIO 로 올림.
이 파일은 신호만 냄 (관절값 파일은 만들지 않음). labter/run_log.py 의 JointRecorder 와 같은 형식이라 수집기는 그대로 씀.
제어 노드와 따로 자기 ROS 컨텍스트·스레드를 써서 제어 spin 에 끼지 않음. 어떤 오류도 예외로 내지 않음 (로봇 동작이 막히면 안 됨).
끄려면 환경변수 LABTER_RECORD=0.

신호 (std_msgs/String, JSON): {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "result": 완료/중단/오류}
"""
import json
import os
import threading
import time

RUN_TOPIC = "/labter/run"
ALIVE_S = 1.0               # 실행 중 이 주기로 진행 신호를 보냄
DEFAULT_DOMAIN = 60         # 이 프로젝트의 ROS 도메인. 환경변수 ROS_DOMAIN_ID 가 없을 때만 씀

_current = None             # 지금 실행 중인 신호 (프로그램마다 하나)


def phase(name):
    """지금 하는 단계 이름을 알림. 신호가 없으면 아무 일도 안 함"""
    if _current:
        _current.phase = str(name)


class RunSignal:
    def __init__(self, name):
        self.name = name
        self.run_id = f"{time.strftime('%Y%m%d_%H%M%S')}_{os.getpid()}"
        self._phase = ""
        self._now = threading.Event()    # 단계가 바뀌면 진행 신호를 바로 내라는 표시
        self.result = "오류"
        self.error = ""
        self._stop = threading.Event()
        self._thread = None

    @property
    def phase(self):
        return self._phase

    @phase.setter
    def phase(self, name):
        self._phase = name
        self._now.set()

    def start(self):
        global _current
        if os.environ.get("LABTER_RECORD", "1") == "0":
            return self
        _current = self
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def _run(self):
        ctx = node = ex = None
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from std_msgs.msg import String
            ctx = Context()
            rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)),
                       signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 는 건드리지 않음
            node = rclpy.create_node("rokey_run_signal", context=ctx)
            # 늦게 붙은 구독자도 받도록 transient_local
            pub = node.create_publisher(String, RUN_TOPIC, QoSProfile(
                depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

            def announce(event, **extra):
                m = String()
                m.data = json.dumps({"run": self.run_id, "event": event, "name": self.name,
                                     "phase": self.phase, **extra}, ensure_ascii=False)
                pub.publish(m)
            announce("start")
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            alive = time.time() + ALIVE_S
            while not self._stop.is_set():
                ex.spin_once(timeout_sec=0.05)
                if self._now.is_set() or time.time() >= alive:
                    self._now.clear()
                    alive = time.time() + ALIVE_S
                    announce("alive")
            announce("end", result=self.result)
            end = time.time() + 0.5            # 끝 신호가 나갈 시간을 잠깐 줌
            while time.time() < end:
                ex.spin_once(timeout_sec=0.05)
        except Exception as e:
            self.error = f"실행 신호 중단: {e}"
        finally:
            for fn in (lambda: node and node.destroy_node(), lambda: ctx and ctx.shutdown()):
                try:
                    fn()
                except Exception:
                    pass

    def stop(self, result="오류"):
        """result: 완료, 중단, 오류"""
        global _current
        self.result = result
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        if _current is self:
            _current = None
