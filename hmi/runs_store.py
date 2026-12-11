"""MinIO(R_D2 전용 서버)에 올라간 실행 녹화를 읽는다. 읽기 전용이다 — 올리거나 지우지 않는다.

백엔드 업로더(backend/app/uploader.py)와 같은 방식으로 mcli 를 부른다.
  버킷 안 위치: runs/<YYYYMMDD>/<실행id>_<이름>_<결과>.jsonl
  한 줄: {"t": 유닉스 시각, "joints": [rad x6], "phase": 단계(없을 수도 있음)}
접속 정보는 환경변수 또는 저장소 .env 의 RD2_S3_ENDPOINT / BUCKET / ACCESS_KEY / SECRET_KEY.
비밀값은 명령줄에 싣지 않고 mcli 환경변수(MC_HOST_<별칭>)로만 넘기며, 오류 문구에도 넣지 않는다.
이 파일은 Qt 를 쓰지 않는다(시험하기 쉽게).
"""
import json
import math
import os
import re
import subprocess
from urllib.parse import quote, urlsplit

MCLI = os.environ.get("RD2_MCLI") or os.path.expanduser("~/.cn7/minio/current/mcli")
ENV_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".env")
KEYS = ("RD2_S3_ENDPOINT", "RD2_S3_BUCKET", "RD2_S3_ACCESS_KEY", "RD2_S3_SECRET_KEY")
MAX_BYTES = 20 * 1024 * 1024          # 이보다 큰 파일은 화면이 멈출 수 있어 열지 않는다
RESULTS = ("완료", "중단", "오류", "끊김")


class RunStoreError(Exception):
    """화면에 그대로 보여 줘도 되는 오류 문구만 담는다(비밀값 없음)."""


def read_env_file(path=ENV_FILE):
    out = {}
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith("#") and "=" in line:
                    k, v = line.split("=", 1)
                    out[k.strip()] = v.strip().strip('"').strip("'")
    except OSError:
        pass
    return out


def load_config(environ=None, env_file=ENV_FILE):
    """환경변수가 우선, 없으면 .env. 하나라도 없으면 None."""
    environ = os.environ if environ is None else environ
    file_vals = read_env_file(env_file)
    vals = [environ.get(k) or file_vals.get(k) for k in KEYS]
    return dict(zip(("endpoint", "bucket", "access", "secret"), vals)) if all(vals) else None


def parse_ls(text):
    """`mcli ls --recursive --json` 출력 -> 최근 것이 먼저인 실행 목록."""
    runs = []
    for line in text.splitlines():
        try:
            o = json.loads(line)
        except ValueError:
            continue
        key = o.get("key", "")
        if o.get("type") != "file" or not key.endswith(".jsonl"):
            continue
        name = key.rsplit("/", 1)[-1]
        stem = name[:-6]
        result = stem.rsplit("_", 1)[-1]
        m = re.match(r"(\d{8})", name)
        runs.append({"key": key, "name": name, "stem": stem, "size": int(o.get("size", 0)),
                     "day": m.group(1) if m else "",
                     "result": result if result in RESULTS else "진행 중/미완료",
                     "modified": o.get("lastModified", "")})
    runs.sort(key=lambda r: (r["day"], r["name"]), reverse=True)
    return runs


def parse_rows(text):
    """jsonl 본문 -> [{"t", "joints", "phase"}]. 깨진 줄은 건너뛴다."""
    rows = []
    for line in text.splitlines():
        try:
            o = json.loads(line)
            j = o["joints"]
            if len(j) == 6 and all(isinstance(v, (int, float)) for v in j):
                rows.append({"t": float(o["t"]), "joints": [float(v) for v in j], "phase": o.get("phase") or ""})
        except (ValueError, KeyError, TypeError):
            continue
    return rows


def summarize(rows):
    """시간(초), 줄 수, 관절별 최소·최대(도), 단계 순서."""
    if not rows:
        return {"rows": 0, "seconds": 0.0, "min": [], "max": [], "phases": []}
    deg = [[math.degrees(v) for v in r["joints"]] for r in rows]
    phases = []
    for r in rows:
        if r["phase"] and (not phases or phases[-1] != r["phase"]):
            phases.append(r["phase"])
    return {"rows": len(rows), "seconds": rows[-1]["t"] - rows[0]["t"],
            "min": [min(c) for c in zip(*deg)], "max": [max(c) for c in zip(*deg)], "phases": phases}


class RunStore:
    def __init__(self, cfg=None, runner=subprocess.run):
        self.cfg, self.runner = cfg if cfg is not None else load_config(), runner

    @property
    def enabled(self):
        return bool(self.cfg)

    def _call(self, *args, timeout=30):
        if not self.cfg:
            raise RunStoreError("MinIO 접속 정보가 없습니다 (.env 의 RD2_S3_* 를 확인하세요)")
        if not os.path.exists(MCLI):
            raise RunStoreError("mcli 를 찾지 못했습니다 (RD2_MCLI 또는 ~/.cn7/minio/current/mcli)")
        u = urlsplit(self.cfg["endpoint"])
        env = dict(os.environ)
        env["MC_HOST_rd2"] = f"{u.scheme}://{quote(self.cfg['access'], safe='')}:{quote(self.cfg['secret'], safe='')}@{u.netloc}"
        try:
            r = self.runner([MCLI, *args], env=env, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            raise RunStoreError("MinIO 응답이 없습니다 (시간 초과)")
        except OSError as e:
            raise RunStoreError(f"mcli 실행 실패: {e.strerror or e}")
        if r.returncode != 0:
            raise RunStoreError("MinIO 에 접속하지 못했습니다 (서버·접속 정보를 확인하세요)")
        return r.stdout

    def list_runs(self):
        return parse_ls(self._call("ls", "--recursive", "--json", f"rd2/{self.cfg['bucket']}"))   # 키는 버킷 기준(runs/...)

    def fetch(self, run):
        if run.get("size", 0) > MAX_BYTES:
            raise RunStoreError(f"파일이 너무 큽니다 ({run['size'] // 1024 // 1024} MB)")
        return parse_rows(self._call("cat", f"rd2/{self.cfg['bucket']}/{run['key']}", timeout=60))
