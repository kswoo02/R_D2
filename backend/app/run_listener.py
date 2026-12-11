"""실행 녹화(이 PC). 다른 PC 에서 labter 프로그램을 실행하면 /labter/run 토픽으로 시작·진행·끝을 알려 옴.
그동안만 /dsr01/joint_states 를 파일 하나에 쌓음: backend/data/runs/<run>_<이름>_<결과>.jsonl

신호 (std_msgs/String, JSON): {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "result": 완료/중단/오류}
 - alive 는 실행 중 2초마다 옴. start 를 놓쳐도 alive 로 시작함.
 - 신호가 timeout_s 동안 없으면 '끊김'으로 닫음. 다른 run 이 오면 앞의 것을 '끊김'으로 닫음.
RunRecorder 는 ROS 를 모르는 순수 로직이고, RunListener 가 ROS 구독 스레드를 맡음.
쓰기 오류는 삼킴 (녹화 때문에 로봇 동작이나 서버가 막히면 안 됨). 한 줄: {"t", "joints"[rad x6], "phase"}"""
import json
import os
import threading
import time

RUN_TOPIC = "/labter/run"
JOINT_TOPIC = "/dsr01/joint_states"
DEFAULT_DOMAIN = 60


class RunRecorder:
    def __init__(self, out_dir, timeout_s=10.0, hz=10, on_closed=None):
        self.on_closed = on_closed        # 파일이 닫히고 이름이 정해진 뒤 불림(경로). 업로드 연결용
        self.out_dir, self.timeout_s, self.period = out_dir, timeout_s, 1.0 / hz
        self.lock = threading.Lock()
        self._joints = None
        self._run = None          # {"id","name","phase","file","path","last","rows","next"}
        self.error = ""
        self.last_result = ""
        self.runs_done = 0

    def on_joint(self, joints, now=None):
        self._joints = list(joints)

    def on_message(self, msg, now=None):
        now = time.time() if now is None else now
        rid, ev = msg.get("run"), msg.get("event")
        if not rid:
            return
        with self.lock:
            if ev == "end":
                if self._run and self._run["id"] == rid:
                    self._close(msg.get("result") or "완료")
                return
            if self._run and self._run["id"] != rid:
                self._close("끊김")
            if not self._run:
                self._run = {"id": rid, "name": msg.get("name") or "run", "phase": "", "file": None,
                             "path": None, "last": now, "rows": 0, "next": 0.0}
            self._run["last"] = now
            self._run["phase"] = msg.get("phase") or ""

    def tick(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            r = self._run
            if not r:
                return
            if now - r["last"] > self.timeout_s:
                self._close("끊김")
                return
            if self._joints is None or now < r["next"]:
                return
            r["next"] = now + self.period
            try:
                if r["file"] is None:
                    os.makedirs(self.out_dir, exist_ok=True)
                    r["path"] = os.path.join(self.out_dir, f"{r['id']}_{r['name']}.jsonl")
                    r["file"] = open(r["path"], "w", encoding="utf-8", buffering=1)
                row = {"t": round(now, 3), "joints": [round(v, 5) for v in self._joints]}
                if r["phase"]:
                    row["phase"] = r["phase"]
                r["file"].write(json.dumps(row, ensure_ascii=False) + "\n")
                r["rows"] += 1
            except Exception as e:
                self.error = f"수집 실패: {e}"

    def _close(self, result):
        r, self._run = self._run, None
        if not r:
            return
        self.runs_done += 1
        self.last_result = f"{r['name']} {result} ({r['rows']}줄)"
        if r["file"]:
            try:
                r["file"].close()
                final = r["path"][:-6] + f"_{result}.jsonl"
                os.rename(r["path"], final)
                if self.on_closed:
                    self.on_closed(final)
            except Exception as e:
                self.error = f"파일 닫기 실패: {e}"

    def status(self):
        r = self._run
        return {"recording": bool(r), "name": r["name"] if r else "", "phase": r["phase"] if r else "",
                "rows": r["rows"] if r else 0, "runs_done": self.runs_done,
                "last": self.last_result, "error": self.error}


class RunListener:
    """ROS 구독 스레드. 서버와 별개의 컨텍스트라 DsrDriver 의 노드·executor 와 섞이지 않고, 서비스는 부르지 않음."""

    def __init__(self, recorder):
        self.rec = recorder
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        ctx = node = None
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)),
                       signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("labper_run_listener", context=ctx)
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, RUN_TOPIC, self._on_run, qos)
            node.create_subscription(JointState, JOINT_TOPIC, self._on_joint, 10)
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            while not self._stop.is_set():
                ex.spin_once(timeout_sec=0.05)
                self.rec.tick()
        except Exception as e:
            self.rec.error = f"수신 중단: {e}"
        finally:
            for fn in (lambda: node and node.destroy_node(), lambda: ctx and ctx.shutdown()):
                try:
                    fn()
                except Exception:
                    pass

    def _on_run(self, msg):
        try:
            self.rec.on_message(json.loads(msg.data))
        except Exception as e:
            self.rec.error = f"신호 해석 실패: {e}"

    def _on_joint(self, msg):
        if not any(msg.position):           # 전부 0 인 메시지는 다른 발행자의 기본값
            return
        pos = dict(zip(msg.name, msg.position))
        try:
            self.rec.on_joint([float(pos[f"joint_{i}"]) for i in range(1, 7)])
        except KeyError:
            pass

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
