"""끝난 실행 파일을 MinIO(R_D2 전용 서버)로 올린다. mcli 를 부르는 방식은 cn7-map 의 recorder 와 같다.

  키: runs/<YYYYMMDD>/<파일 이름>    (버킷 rd2-runs)
  올린 파일은 로컬에 그대로 두고 runs/.uploaded/<파일 이름> 표시만 남긴다. 실패하면 표시가 없어서 retry_pending 이 다시 올린다.
접속 정보는 환경변수(.env): RD2_S3_ENDPOINT, RD2_S3_BUCKET, RD2_S3_ACCESS_KEY, RD2_S3_SECRET_KEY. 없으면 업로드를 끈다.
비밀값은 명령줄이 아니라 mcli 의 환경변수 MC_HOST_<별칭> 으로만 넘긴다. 어떤 오류도 예외로 내보내지 않는다."""
import os
import re
import subprocess
from urllib.parse import quote, urlsplit

RESULTS = ("완료", "중단", "오류", "끊김")
MCLI = os.environ.get("RD2_MCLI") or os.path.expanduser("~/.cn7/minio/current/mcli")


def config_from_env():
    keys = ("RD2_S3_ENDPOINT", "RD2_S3_BUCKET", "RD2_S3_ACCESS_KEY", "RD2_S3_SECRET_KEY")
    v = [os.environ.get(k) for k in keys]
    return dict(zip(("endpoint", "bucket", "access", "secret"), v)) if all(v) else None


def _run(cmd, env):
    return subprocess.run(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60).returncode


class Uploader:
    def __init__(self, runs_dir, config, runner=_run):
        self.dir, self.cfg, self.runner = runs_dir, config, runner
        self.enabled = bool(config)
        self.error = ""
        self.uploaded = 0

    def _key(self, name):
        day = (re.match(r"(\d{8})_", name) or [None, "misc"])[1]
        return f"runs/{day}/{name}"

    def upload(self, path):
        if not self.enabled:
            return False
        name = os.path.basename(path)
        try:
            u = urlsplit(self.cfg["endpoint"])
            env = dict(os.environ)
            env["MC_HOST_rd2"] = f"{u.scheme}://{quote(self.cfg['access'], safe='')}:{quote(self.cfg['secret'], safe='')}@{u.netloc}"
            if self.runner([MCLI, "cp", "--quiet", path, f"rd2/{self.cfg['bucket']}/{self._key(name)}"], env) != 0:
                self.error = f"업로드 실패: {name}"
                return False
            os.makedirs(os.path.join(self.dir, ".uploaded"), exist_ok=True)
            open(os.path.join(self.dir, ".uploaded", name), "w").close()
            self.uploaded += 1
            self.error = ""
            return True
        except Exception as e:
            self.error = f"업로드 오류: {e}"
            return False

    def pending(self):
        """끝났는데(이름에 결과가 붙음) 아직 못 올린 파일."""
        if not self.enabled or not os.path.isdir(self.dir):
            return []
        done = set(os.listdir(os.path.join(self.dir, ".uploaded"))) if os.path.isdir(os.path.join(self.dir, ".uploaded")) else set()
        return sorted(os.path.join(self.dir, n) for n in os.listdir(self.dir)
                      if n.endswith(".jsonl") and n[:-6].rsplit("_", 1)[-1] in RESULTS and n not in done)

    def retry_pending(self):
        return sum(1 for p in self.pending() if self.upload(p))
