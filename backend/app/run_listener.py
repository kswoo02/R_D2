"""실행 녹화(이 PC). 다른 PC 에서 labter 프로그램을 실행하면 /labter/run 토픽으로 시작·진행·끝을 알려 옴.
그동안만 /dsr01/joint_states 를 파일 하나에 쌓음: backend/data/runs/<run>_<이름>_<결과>.jsonl

신호 (std_msgs/String, JSON): {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "result": 완료/중단/오류}
 - alive 는 실행 중 2초마다 옴. start 를 놓쳐도 alive 로 시작함.
 - 신호가 timeout_s 동안 없으면 '끊김'으로 닫음. 다른 run 이 오면 앞의 것을 '끊김'으로 닫음.
RunRecorder 는 ROS 를 모르는 순수 로직이고, RunListener 가 ROS 구독 스레드를 맡음.
쓰기 오류는 삼킴 (녹화 때문에 로봇 동작이나 서버가 막히면 안 됨).
한 줄: {"t", "joints"[rad x6], "vel"[rad/s x6], "phase", 그리고 새로 읽었을 때만 "tcp"[mm,deg x6], "force"[x6], "ext"[Nm x6], "jt"[Nm x6]}
 vel 은 joint_states 토픽에서 그대로(부담 없음). tcp/force/ext/jt 는 dsr_controller2 서비스를 느리게 불러 얻는다 (ServicePoller).
 서비스 값은 RD2_RECORD_SERVICES=0 으로 끈다."""
import json
import os
import threading
import time

RUN_TOPIC = "/labter/run"
DROP_ABORTED = tuple(x for x in os.environ.get("RD2_DROP_ABORTED", "pour_move").split(",") if x)   # '중단'으로 끝나면 저장하지 않을 프로그램
IGNORE_NAMES = tuple(x for x in os.environ.get("RD2_IGNORE_RUNS", "key_move").split(",") if x)   # 저장하지 않을 프로그램(손으로 움직이는 것)
CTRL = "/dsr01/dsr_controller2/"
RUNNING_STATES = (1, 2)       # STANDBY, MOVING 일 때만 로봇에 묻는다 (보호 정지·비상정지·서보 꺼짐 중에는 묻지 않음)
JOINT_TOPIC = "/dsr01/joint_states"
DEFAULT_DOMAIN = 60


class RunRecorder:
    def __init__(self, out_dir, timeout_s=10.0, hz=10, on_closed=None):
        self.on_closed = on_closed        # 파일이 닫히고 이름이 정해진 뒤 불림(경로). 업로드 연결용
        self.out_dir, self.timeout_s, self.period = out_dir, timeout_s, 1.0 / hz
        self.lock = threading.Lock()
        self._joints = None
        self._vel = None
        self._extra = {}          # 종류 -> 값 (아직 파일에 안 쓴 새 값)
        self._run = None          # {"id","name","phase","file","path","last","rows","next"}
        self.error = ""
        self.last_result = ""
        self.runs_done = 0

    def on_joint(self, joints, now=None, vel=None):
        self._joints = list(joints)
        self._vel = list(vel) if vel is not None else None

    def on_extra(self, kind, values):
        """서비스로 읽은 값(tcp/force/ext/jt). 다음에 쓰는 줄에 한 번 실린다."""
        with self.lock:
            self._extra[kind] = [round(float(v), 3) for v in values]

    def on_message(self, msg, now=None):
        now = time.time() if now is None else now
        rid, ev = msg.get("run"), msg.get("event")
        if not rid or msg.get("name") in IGNORE_NAMES:
            return                                    # 무시하는 프로그램은 녹화 중인 다른 실행도 건드리지 않는다
        with self.lock:
            if ev == "end":
                if self._run and self._run["id"] == rid:
                    self._close(msg.get("result") or "완료")
                return
            if self._run and self._run["id"] != rid:
                self._close("끊김")
            if not self._run:
                self._extra = {}
                self._run = {"id": rid, "name": msg.get("name") or "run", "phase": "", "file": None,
                             "path": None, "last": now, "rows": 0, "next": 0.0, "started": now}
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
                if self._vel is not None:
                    row["vel"] = [round(v, 4) for v in self._vel]
                row.update(self._extra); self._extra = {}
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
        if r["file"] and result == "중단" and r["name"] in DROP_ABORTED:
            try:                                      # 도중에 멈춘 기록은 쓸모가 없어 남기지 않는다 (사용자 요청)
                r["file"].close()
                os.remove(r["path"])
                self.last_result += " - 저장 안 함"
            except Exception as e:
                self.error = f"중단 기록 삭제 실패: {e}"
            return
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
                "started": r["started"] if r else None,
                "rows": r["rows"] if r else 0, "runs_done": self.runs_done,
                "last": self.last_result, "error": self.error}


class ServicePoller:
    """실행 녹화 중에만, dsr_controller2 에 느리게 물어서 TCP 위치·외력·외부 토크·관절 토크를 모은다.

    컨트롤러는 서비스를 한 번에 하나씩 처리한다(하나가 막히면 정지·이동도 늦어진다). 그래서
      - 한 번에 요청 하나만 보낸다. 응답이 timeout_s 안에 안 오면 포기하고 backoff_s 동안 쉰다.
      - 가장 가벼운 get_robot_state 를 한 바퀴에 한 번 먼저 보내, STANDBY·MOVING 이 아니면(비상정지 등) 더 묻지 않는다.
      - 요청 사이를 period_s/4 띄운다 (값마다 대략 period_s 마다 갱신).
    send(kind, callback) 은 비동기로 요청하고, 응답이 오면 callback(kind, 값 목록 또는 None) 을 부른다. (ROS 를 모르게 둬서 시험하기 쉽다.)"""
    ORDER = ("state", "tcp", "force", "ext", "jt")

    def __init__(self, rec, send, period_s=1.0, timeout_s=2.0, backoff_s=5.0):
        self.rec, self.send = rec, send
        self.gap, self.timeout_s, self.backoff_s = period_s / 4.0, timeout_s, backoff_s
        self._i = 0
        self._inflight = None          # (종류, 보낸 시각)
        self._next = 0.0
        self._ok = False               # 마지막 상태 조회에서 움직여도 되는 상태였나
        self.sent = self.timeouts = 0

    def poll(self, now=None):
        now = time.time() if now is None else now
        if not self.rec.status()["recording"]:
            self._inflight, self._i, self._ok = None, 0, False
            return
        if self._inflight:
            if now - self._inflight[1] <= self.timeout_s:
                return
            self._inflight = None          # 응답이 없다: 더 보내지 않고 쉰다
            self.timeouts += 1
            self._next = now + self.backoff_s
            return
        if now < self._next:
            return
        kind = self.ORDER[self._i % len(self.ORDER)]
        if kind != "state" and not self._ok:
            self._i = 0; kind = "state"       # 상태가 정상이어야 다른 값을 묻는다
        self._i += 1
        self._inflight = (kind, now)
        self._next = now + self.gap
        self.sent += 1
        try:
            self.send(kind, self._done)
        except Exception as e:
            self._inflight = None
            self.rec.error = f"서비스 요청 실패: {e}"

    def _done(self, kind, values):
        if self._inflight and self._inflight[0] == kind:
            self._inflight = None
        if values is None:
            return
        if kind == "state":
            self._ok = bool(values) and int(values[0]) in RUNNING_STATES
        elif self._ok:
            self.rec.on_extra(kind, values)


class RunListener:
    """ROS 구독 스레드. 서버와 별개의 컨텍스트라 DsrDriver 의 노드·executor 와 섞이지 않는다.
    녹화 중에만 ServicePoller 로 서비스를 느리게 부른다 (RD2_RECORD_SERVICES=0 이면 안 부름)."""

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
            poller = self._make_poller(node)
            while not self._stop.is_set():
                ex.spin_once(timeout_sec=0.05)
                self.rec.tick()
                if poller:
                    poller.poll()
        except Exception as e:
            self.rec.error = f"수신 중단: {e}"
        finally:
            for fn in (lambda: node and node.destroy_node(), lambda: ctx and ctx.shutdown()):
                try:
                    fn()
                except Exception:
                    pass

    def _make_poller(self, node):
        if os.environ.get("RD2_RECORD_SERVICES", "1") == "0":
            return None
        try:
            from dsr_msgs2.srv import GetCurrentPosx, GetExternalTorque, GetJointTorque, GetRobotState, GetToolForce
        except Exception as e:
            self.rec.error = f"서비스 값 기록 끔(dsr_msgs2 없음): {e}"
            return None
        specs = {"state": (GetRobotState, "system/get_robot_state", lambda r: [r.robot_state] if r.success else None),
                 "tcp": (GetCurrentPosx, "aux_control/get_current_posx",
                         lambda r: list(r.task_pos_info[0].data[:6]) if r.success and r.task_pos_info else None),
                 "force": (GetToolForce, "aux_control/get_tool_force", lambda r: list(r.tool_force[:6]) if r.success else None),
                 "ext": (GetExternalTorque, "aux_control/get_external_torque", lambda r: list(r.ext_torque[:6]) if r.success else None),
                 "jt": (GetJointTorque, "aux_control/get_joint_torque", lambda r: list(r.jts[:6]) if r.success else None)}
        clients = {k: node.create_client(t, CTRL + name) for k, (t, name, _) in specs.items()}

        def send(kind, cb):
            typ, _, parse = specs[kind]
            cli = clients[kind]
            if not cli.service_is_ready():
                cb(kind, None); return
            req = typ.Request()
            if kind == "tcp":
                req.ref = 0
            elif kind == "force":
                req.ref = 0
            fut = cli.call_async(req)

            def done(f):
                try:
                    cb(kind, parse(f.result()))
                except Exception:
                    cb(kind, None)
            fut.add_done_callback(done)
        return ServicePoller(self.rec, send)

    def _on_run(self, msg):
        try:
            self.rec.on_message(json.loads(msg.data))
        except Exception as e:
            self.rec.error = f"신호 해석 실패: {e}"

    def _on_joint(self, msg):
        if not any(msg.position):           # 전부 0 인 메시지는 다른 발행자의 기본값
            return
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        try:
            names = [f"joint_{i}" for i in range(1, 7)]
            v = [float(vel[n]) for n in names] if all(n in vel for n in names) else None
            if v is not None and any(x != x for x in v):      # NaN 이면 버림
                v = None
            self.rec.on_joint([float(pos[n]) for n in names], vel=v)
        except KeyError:
            pass

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
