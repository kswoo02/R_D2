"""실행 구간 수집기 (이 PC, 상시). 다른 PC 의 labter 실행(/labter/run 신호)이 있는 동안만 관절값을 파일로 남긴다.

  pm2 로 상시 실행: pm2 start ecosystem.config.js   (설정은 저장소 루트의 ecosystem.config.js)
  손으로: backend/run_collector.sh

저장: backend/data/runs/<실행id>_<프로그램>_<결과>.jsonl  (LABPER_RUNS 로 폴더 변경)
웹 서버(server.py)와 따로 돈다: 서버가 꺼져 있어도 수집은 계속된다.
"""
import os
import queue
import signal
import threading

from run_listener import RunListener, RunRecorder
from run_status import write_status
from uploader import Uploader, config_from_env

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS_DIR = os.environ.get("LABPER_RUNS") or os.path.abspath(os.path.join(HERE, "..", "data", "runs"))


def upload_worker(up, q, stop):
    """닫힌 파일을 MinIO 로 올린다 (수신 스레드를 막지 않게 따로). 못 올린 파일은 60초마다 다시 시도."""
    while not stop.is_set():
        try:
            path = q.get(timeout=60)
            if not up.upload(path):
                print(f"[collector] {up.error} (나중에 다시 시도)", flush=True)
            else:
                print(f"[collector] MinIO 업로드: {os.path.basename(path)}", flush=True)
        except queue.Empty:
            n = up.retry_pending()
            if n:
                print(f"[collector] 밀린 업로드 {n}개 올림", flush=True)


def main():
    stop = threading.Event()
    up = Uploader(RUNS_DIR, config_from_env())
    q = queue.Queue()
    rec = RunRecorder(RUNS_DIR, on_closed=q.put if up.enabled else None)
    listener = RunListener(rec)
    listener.start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    print(f"[collector] 시작: /labter/run 을 기다림, 저장 폴더 {RUNS_DIR}, MinIO 업로드 {'켜짐' if up.enabled else '꺼짐(RD2_S3_* 없음)'}", flush=True)
    if up.enabled:
        threading.Thread(target=upload_worker, args=(up, q, stop), daemon=True).start()
        for p in up.pending():            # 꺼져 있던 동안 못 올린 것
            q.put(p)
    def publish_status():                 # 웹 서버가 지금 도는 작업을 보여 줄 수 있게 1초마다 파일로 알림
        while not stop.wait(1.0):
            write_status(rec.status())
    threading.Thread(target=publish_status, daemon=True).start()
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
