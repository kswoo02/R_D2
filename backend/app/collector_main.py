"""실행 구간 수집기 (이 PC, 상시). 다른 PC 의 labter 실행(/labter/run 신호)이 있는 동안만 관절값을 파일로 남긴다.

  pm2 로 상시 실행: pm2 start ecosystem.config.js   (설정은 저장소 루트의 ecosystem.config.js)
  손으로: backend/run_collector.sh

저장: backend/data/runs/<실행id>_<프로그램>_<결과>.jsonl  (LABPER_RUNS 로 폴더 변경)
웹 서버(server.py)와 따로 돈다: 서버가 꺼져 있어도 수집은 계속된다.
"""
import os
import signal
import threading
import time

from run_listener import RunListener, RunRecorder

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS_DIR = os.environ.get("LABPER_RUNS") or os.path.abspath(os.path.join(HERE, "..", "data", "runs"))


def main():
    rec = RunRecorder(RUNS_DIR)
    listener = RunListener(rec)
    listener.start()
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    print(f"[collector] 시작: /labter/run 을 기다림, 저장 폴더 {RUNS_DIR}", flush=True)
    last = None
    while not stop.wait(10):
        s = rec.status()
        line = (f"기록 중: {s['name']} {s['phase']} ({s['rows']}줄)" if s["recording"]
                else f"대기 중 (끝난 실행 {s['runs_done']}개, 마지막: {s['last'] or '-'})")
        if s["error"]:
            line += f" | 오류: {s['error']}"
        if line != last or s["recording"]:
            print(f"[collector] {line}", flush=True)
            last = line
    listener.stop()
    print("[collector] 종료", flush=True)


if __name__ == "__main__":
    main()
