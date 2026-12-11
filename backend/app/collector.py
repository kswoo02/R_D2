"""관절값 수집기. 로봇에서 이미 들어와 있는 값(DsrDriver.joints, /dsr01/joint_states)을 10Hz 로 파일에 쌓는다.

로봇에 새로 묻지 않는다(dsr_controller2 서비스 호출 없음). 쓰기 오류는 삼키고 한 번만 알린다 —
수집이 실패해도 로봇 동작이 막히면 안 된다. 파일은 JSON 줄 단위(.jsonl)이고 rotate_s 마다 새로 연다.
한 줄: {"t": 유닉스 시각, "joints": [rad x6], "state": ..., "step": ..., "done": ...}
"""
import json
import os
import threading
import time


class JointCollector:
    def __init__(self, source, out_dir, hz=10, rotate_s=3600):
        """source() -> (joints 또는 None, 덧붙일 dict)."""
        self.source, self.out_dir, self.period, self.rotate_s = source, out_dir, 1.0 / hz, rotate_s
        self._f = None
        self._opened = 0.0
        self._warned = False
        self._stop = threading.Event()
        self._thread = None
        self.written = 0

    def tick(self, now=None):
        """한 번 읽어서 쓴다. 쓴 줄이 있으면 True."""
        now = time.time() if now is None else now
        try:
            joints, extra = self.source()
            if not joints:
                return False
            if self._f is None or now - self._opened >= self.rotate_s:
                self._rotate(now)
            row = {"t": round(now, 3), "joints": [round(v, 5) for v in joints], **extra}
            self._f.write(json.dumps(row, ensure_ascii=False) + "\n")
            self.written += 1
            return True
        except Exception as e:
            if not self._warned:
                self._warned = True
                print(f"[collector] 수집 실패(이후 조용히 건너뜀): {e}", flush=True)
            return False

    def _rotate(self, now):
        self._close_file()
        os.makedirs(self.out_dir, exist_ok=True)
        name = time.strftime("%Y%m%d_%H%M%S", time.localtime(now)) + ".jsonl"
        self._f = open(os.path.join(self.out_dir, name), "a", encoding="utf-8", buffering=1)
        self._opened = now

    def _close_file(self):
        if self._f:
            try:
                self._f.close()
            except Exception:
                pass
            self._f = None

    def start(self):
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while not self._stop.wait(self.period):
            self.tick()

    def close(self):
        self._stop.set()
        self._close_file()
