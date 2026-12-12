"""랩퍼 웹 서버. FastAPI + WebSocket, 로봇 동작은 별도 스레드에서 실행한다.

  (ROS2 환경 적용 터미널에서) python3 backend/app/server.py   — 항상 실제 로봇

비상정지는 소프트웨어 정지다. 물리 비상정지/펜던트에 손을 둔 상태에서만 실제 로봇을 쓴다.
"""
import argparse
import asyncio
import json
import os
import threading

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from collector import JointCollector
from run_listener import RunListener, RunRecorder
from run_status import read_status
from sequence import AMOUNTS, MODES, REAGENTS, build_steps
from robot import Aborted, DsrDriver, RobotError

HERE = os.path.dirname(os.path.abspath(__file__))
# 화면 파일은 저장소 루트의 frontend/ (환경변수 LABPER_FRONTEND 로 바꿀 수 있다)
GRID_JSON = os.path.abspath(os.path.join(HERE, "..", "..", "labter", "grid_coordinates.json"))   # 15cm 격자 좌표 (mm)
# 상시 관절값(.jsonl) 저장 폴더 (LABPER_DATA). 상시 녹화는 LABPER_COLLECT=1 일 때만
DATA_DIR = os.environ.get("LABPER_DATA") or os.path.abspath(os.path.join(HERE, "..", "data", "joint_states"))
# 실행 구간 녹화는 보통 따로 도는 collector_main.py(pm2)가 맡는다. 서버 안에서 같이 돌리려면 LABPER_RECORD_RUNS=1 (둘을 같이 켜면 파일이 두 번 쌓임)
RUNS_DIR = os.environ.get("LABPER_RUNS") or os.path.abspath(os.path.join(HERE, "..", "data", "runs"))
FRONTEND = os.environ.get("LABPER_FRONTEND") or os.path.abspath(os.path.join(HERE, "..", "..", "frontend"))


class Labper:
    """상태 한 덩어리. 화면에는 항상 snapshot() 전체를 보낸다."""

    def __init__(self, driver_factory, real):
        self.real = real
        self.driver_factory = driver_factory
        self.driver = None
        self.lock = threading.Lock()          # 로봇 호출 직렬화
        self.state = "connecting"             # connecting/disconnected/ready/running/estop/error
        self.message = "로봇에 연결하는 중"
        self.amounts = {k: "보통" for k, _ in REAGENTS}
        self.mode = "pour"
        self.current = -1                     # 실행 중인 단계 인덱스
        self.done = 0                         # 끝난 단계 수
        self.listeners = set()
        self.loop = None
        self._rebuild()

    def _rebuild(self):
        self.steps = build_steps(self.amounts, self.mode)

    def snapshot(self):
        return {
            "state": self.state, "message": self.message, "driver": getattr(self.driver, "name", ""),
            "real": self.real, "joints": self.joints(), "amounts": self.amounts, "mode": self.mode,
            "steps": self.steps, "current": self.current, "done": self.done,
            "reagents": [{"key": k, "name": n} for k, n in REAGENTS],
            "amount_options": list(AMOUNTS),
            "mode_options": [{"key": k, "name": n} for k, n in MODES.items()],
            "external": read_status(),     # 다른 프로그램(전체 과정 등)이 로봇을 움직이는 중이면 그 작업과 단계, 아니면 None
        }

    def joints(self):
        j = self.driver.joints() if self.driver and self.state != "connecting" else None
        return [round(v, 4) for v in j] if j else None

    def collect_source(self):
        """수집기가 10Hz 로 부른다. 로봇에 묻지 않고 이미 받아 둔 값과 현재 상태만 돌려준다."""
        return self.joints(), {"state": self.state, "step": self.current, "done": self.done}

    def stream_joints(self):
        """실제 로봇 모드에서 관절값을 화면에 10Hz 로 흘려 보낸다."""
        import time
        last_ext = None
        while True:
            time.sleep(0.1)
            ext = read_status()
            if self.listeners and ((self.real and self.driver) or ext != last_ext):    # 가상 로봇이면 관절값은 안 흘리고, 다른 작업의 진행 변화만 알린다
                self.publish()
            last_ext = ext

    def publish(self):
        if not self.loop:
            return
        data = json.dumps(self.snapshot(), ensure_ascii=False)
        for ws in list(self.listeners):
            asyncio.run_coroutine_threadsafe(self._send(ws, data), self.loop)

    async def _send(self, ws, data):
        try:
            await ws.send_text(data)
        except Exception:
            self.listeners.discard(ws)

    def _set(self, state, message):
        self.state, self.message = state, message
        self.publish()

    # ---- 연결 ----
    def connect_async(self):
        threading.Thread(target=self._connect, daemon=True).start()

    def _connect(self):
        self._set("connecting", "로봇에 연결하는 중")
        try:
            with self.lock:
                self.driver = self.driver_factory()
                self.driver.connect()
            self._set("ready", "준비 완료")
        except Exception as e:                   # 연결 실패는 화면에 이유를 보여준다
            self._set("disconnected", f"연결 실패: {e}")

    def watch_connection(self):
        """대기 중일 때만 연결 상태를 확인한다 (동작 중 서비스 호출과 겹치지 않게)."""
        import time
        while True:
            time.sleep(3)
            if self.state != "ready" or not self.lock.acquire(blocking=False):
                continue
            try:
                ok = self.driver.is_connected()
            finally:
                self.lock.release()
            if not ok and self.state == "ready":
                self._set("disconnected", "로봇이 응답하지 않습니다")

    # ---- 명령 ----
    def handle(self, cmd):
        t = cmd.get("type")
        if t == "set" and self.state in ("ready", "error"):
            a, m = cmd.get("amounts"), cmd.get("mode")
            if a:
                self.amounts.update({k: v for k, v in a.items() if k in self.amounts and v in AMOUNTS})
            if m in MODES:
                self.mode = m
            self._rebuild()
            self.current, self.done = -1, 0
            self.publish()
        elif t == "start" and self.state == "ready":
            if read_status():          # 다른 프로그램이 로봇을 움직이는 중이면 시작하지 않는다 (둘이 동시에 명령하면 위험)
                print("[server] 다른 작업이 로봇을 움직이는 중이라 시작 요청을 무시함", flush=True)
                return
            threading.Thread(target=self._run, daemon=True).start()
        elif t == "estop":
            self._estop()
        elif t == "reset":
            self._reset()

    def _run(self):
        self.current, self.done = -1, 0
        self._set("running", "동작 중")
        try:
            with self.lock:
                self.driver.prepare_run()
                for i, step in enumerate(self.steps):
                    self.current = i
                    self.publish()
                    self.driver.run_step(step)
                    self.done = i + 1
            self.current = -1
            self._set("ready", "혼합 완료")
        except Aborted:
            self._set("estop", "비상정지로 멈췄습니다")
        except RobotError as e:
            self._set("error", f"동작 실패: {e}")
        except Exception as e:
            self._set("error", f"오류: {e}")

    def _estop(self):
        if self.driver:
            self.driver.stop()
        if self.state != "running":                # 대기 중에 눌러도 잠금 상태로 둔다
            self._set("estop", "비상정지 상태")

    def _reset(self):
        if self.state == "running":
            return
        if self.state == "disconnected":
            self.connect_async()
            return
        self.current, self.done = -1, 0
        self._set("ready", "준비 완료")


def make_app(labper):
    app = FastAPI()

    @app.on_event("startup")
    async def _start():
        labper.loop = asyncio.get_running_loop()
        labper.connect_async()
        threading.Thread(target=labper.watch_connection, daemon=True).start()
        threading.Thread(target=labper.stream_joints, daemon=True).start()
        if labper.real:
            if os.environ.get("LABPER_COLLECT", "0") == "1":          # 상시 녹화는 기본 꺼짐 (실행 구간만 녹화하는 쪽이 기본)
                labper.collector = JointCollector(labper.collect_source, DATA_DIR)
                labper.collector.start()
        if os.environ.get("LABPER_RECORD_RUNS", "0") == "1":
            labper.run_recorder = RunRecorder(RUNS_DIR)
            labper.run_listener = RunListener(labper.run_recorder)
            labper.run_listener.start()

    @app.on_event("shutdown")
    async def _stop():
        if getattr(labper, "run_listener", None):
            labper.run_listener.stop()

    @app.websocket("/ws")
    async def ws(websocket: WebSocket):
        await websocket.accept()
        labper.listeners.add(websocket)
        await websocket.send_text(json.dumps(labper.snapshot(), ensure_ascii=False))
        try:
            while True:
                labper.handle(json.loads(await websocket.receive_text()))
        except WebSocketDisconnect:
            pass
        finally:
            labper.listeners.discard(websocket)

    @app.get("/api/collector")
    def collector_status():
        rec = getattr(labper, "run_recorder", None)
        return rec.status() if rec else {"recording": False, "error": "꺼짐"}

    @app.get("/api/grid")
    def grid():
        return FileResponse(GRID_JSON, media_type="application/json")

    app.mount("/", StaticFiles(directory=FRONTEND, html=True), name="static")
    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()
    factory = lambda: DsrDriver(os.path.join(HERE, "poses.yaml"))
    uvicorn.run(make_app(Labper(factory, True)), host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
