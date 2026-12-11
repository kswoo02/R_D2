"""실행 기록: 화면에 나오는 글을 시각과 함께 labter/run_logs 에 저장함.
실행마다 파일 하나 (이름 끝이 완료 / 중단 / 오류), all_runs.log 에는 실행마다 한 줄.
파일을 못 써도 로봇 동작에는 영향이 없음"""
import os
import sys
import time
import traceback

LOG_DIR = os.path.expanduser("~/ws_cobot_pjt/R_D2/labter/run_logs")


class Log:
    def __init__(self, name):
        """여기서부터 화면에 나오는 글을 기록함. 끝날 때 close 를 부를 것"""
        self.screen, self.file, self.path = sys.stdout, None, None
        self.command, self.t0 = " ".join([name] + sys.argv[1:]), time.time()
        self.last_error = ""
        try:
            os.makedirs(LOG_DIR, exist_ok=True)
            self.path = os.path.join(LOG_DIR, time.strftime("%Y%m%d_%H%M%S") + f"_{name}_{os.getpid()}.log")
            self.file = open(self.path, "w", encoding="utf-8")
        except OSError as e:
            self.screen.write(f"기록 파일을 만들지 못함: {e}\n")
        self.note("실행: " + self.command)
        sys.stdout = self

    def note(self, text):
        """파일에만 남김"""
        if self.file and text.strip():
            try:
                self.file.write(time.strftime("%H:%M:%S ") + text.strip() + "\n")
                self.file.flush()
            except OSError:
                self.file = None

    def error(self, e):
        """오류 내용과 난 자리를 파일에 남김 (except 안에서 부를 것)"""
        self.last_error = " ".join(str(e).split())
        self.note(traceback.format_exc())

    def write(self, text):
        self.note(text)
        return self.screen.write(text)

    def flush(self):
        self.screen.flush()

    def __getattr__(self, name):
        return getattr(self.screen, name)

    def close(self, result):
        """result: 완료, 중단, 오류"""
        sys.stdout = self.screen
        if not self.file:
            return
        try:
            self.file.close()
            done = self.path[:-4] + f"_{result}.log"
            os.rename(self.path, done)
            with open(os.path.join(LOG_DIR, "all_runs.log"), "a", encoding="utf-8") as f:
                f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(self.t0))} | {result} | {self.command} | "
                        f"{time.time() - self.t0:.0f}초 | {self.last_error or '-'} | {os.path.basename(done)}\n")
            self.screen.write(f"기록: {done}\n")
        except OSError:
            pass
