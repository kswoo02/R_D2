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
EXTRA_KEYS = ("vel", "tcp", "force", "ext", "jt")
RESULTS = ("완료", "중단", "오류", "끊김")
TEST_WORDS = ("테스트", "sig_test", "_key_move")     # 이름에 이게 들어 있으면 시험 기록으로 보고 목록에서 뺀다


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
        if "pour_move" in stem and result == "중단":     # 붓기를 도중에 멈춘 기록은 쓸모가 없어 숨긴다 (사용자 요청)
            continue
        if any(w in stem for w in TEST_WORDS):           # 시험용 기록은 목록에서 숨긴다 (MinIO 에서 지운 것은 아님)
            continue
        runs.append({"key": key, "name": name, "stem": stem, "size": int(o.get("size", 0)),
                     "day": m.group(1) if m else "",
                     "result": result if result in RESULTS else "진행 중/미완료",
                     "modified": o.get("lastModified", "")})
    runs.sort(key=lambda r: (r["day"], r["name"]), reverse=True)
    return runs


PROGRAM_NAMES = {"pour_move": "붓기", "lid_open": "뚜껑 열기", "slot_move": "슬롯 이동", "key_move": "키 이동", "pour": "붓기", "lid_close": "뚜껑 닫기", "full_process": "전체 과정", "sig_test": "신호 시험", "테스트": "시험"}


def describe(run):
    """파일 이름 -> 사람이 읽는 말. {"label": "슬롯 이동", "when": "12월 11일 21:29", "full": "2026-12-11 21:29:38"}
    이름은 <날짜>_<시각>_<(프로세스 번호)_><프로그램>_<결과> 모양이다. 모르는 모양이면 있는 그대로 둔다."""
    parts = run["stem"].split("_")
    if run["result"] in RESULTS:
        parts = parts[:-1]
    d, t = (parts[0], parts[1]) if len(parts) >= 2 and parts[0].isdigit() and parts[1].isdigit() else ("", "")
    body = parts[2:] if d else parts
    if body and body[0].isdigit() and len(body[0]) >= 3 and len(body) > 1:
        body = body[1:]                                  # 앞에 붙은 프로세스 번호
    name = "_".join(body)
    label = PROGRAM_NAMES.get(name) or name or run["stem"]
    if len(d) == 8 and len(t) >= 4:
        return {"label": label, "when": f"{int(d[4:6])}월 {int(d[6:8])}일 {t[:2]}:{t[2:4]}",
                "full": f"{d[:4]}-{d[4:6]}-{d[6:8]} {t[:2]}:{t[2:4]}:{t[4:6] or '00'}"}
    return {"label": label, "when": "", "full": ""}


def parse_rows(text):
    """jsonl 본문 -> [{"t", "joints", "phase"}]. 깨진 줄은 건너뛴다."""
    rows = []
    for line in text.splitlines():
        try:
            o = json.loads(line)
            j = o["joints"]
            if len(j) == 6 and all(isinstance(v, (int, float)) for v in j):
                row = {"t": float(o["t"]), "joints": [float(v) for v in j], "phase": o.get("phase") or ""}
                for k in EXTRA_KEYS:                      # 있을 때만: vel(rad/s), tcp(mm,deg), force, ext, jt
                    v = o.get(k)
                    if isinstance(v, list) and len(v) == 6 and all(isinstance(x, (int, float)) for x in v):
                        row[k] = [float(x) for x in v]
                rows.append(row)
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


# 통합 실행(full_process)은 붓기 -> 뚜껑 닫기 -> 섞기를 이어서 한다. 단계 이름이 붓기는 '9 설명', 뚜껑 닫기는 'lid_3 설명', 섞기는 'shake_2 설명'.
# 부분마다 번호가 1부터 다시 시작하므로 부분 번호 * 100 을 더한 값을 num 으로 써서 전체 순서가 이어지게 한다.
PART_BASE = {"open": -100, "": 0, "lid": 100, "shake": 200}
PART_LABEL = {"open": "뚜껑 열기", "": "붓기", "lid": "뚜껑 닫기", "shake": "섞기"}
PHASE_RE = re.compile(r"^\s*(?:(open|lid|shake)_)?(\d+)(?:\s*/\s*(\d+))?\s+(.*)$")
OPEN_RE = re.compile(r"^\s*open\s+(.*)$")             # 뚜껑 열기 부분은 번호 없이 'open 설명' 으로 온다


def split_phase_name(ph):
    """'lid_3 설명' -> ("lid", 3, 0, "설명"), '9/27 설명' -> ("", 9, 27, "설명"). 번호가 없으면 None."""
    m = PHASE_RE.match(ph or "")
    if m:
        return (m.group(1) or "", int(m.group(2)), int(m.group(3) or 0), m.group(4))
    o = OPEN_RE.match(ph or "")
    return ("open", 0, 0, o.group(1)) if o else None          # 단계 번호가 없으면 0


def phase_segments(rows):
    """줄들 -> 단계별 구간 [{"phase","num","total","text","t0","t1"}]. 단계 이름이 '6/28 설명' 꼴이면 번호·전체 수를 뽑는다.
    t0, t1 은 기록 시작부터 센 초. 단계 이름이 없는 줄(시작 전 등)은 구간으로 안 센다."""
    segs = []
    if not rows:
        return segs
    t_start, t_end = rows[0]["t"], rows[-1]["t"]
    for r in rows:
        ph = r["phase"]
        if not ph:
            continue
        if segs and segs[-1]["phase"] == ph:
            segs[-1]["t1"] = r["t"] - t_start
            continue
        if segs:
            segs[-1]["t1"] = r["t"] - t_start     # 앞 단계는 다음 단계가 시작할 때 끝난다
        sp = split_phase_name(ph)                                   # '9/17 설명', '9 설명', 'lid_3 설명' 을 읽는다
        segs.append({"phase": ph, "num": PART_BASE[sp[0]] + sp[1] if sp else len(segs) + 1, "numbered": bool(sp and sp[1]),
                     "part": sp[0] if sp else "", "step": sp[1] if sp else len(segs) + 1,
                     "total": sp[2] if sp else 0, "text": sp[3] if sp else ph,
                     "t0": r["t"] - t_start, "t1": t_end - t_start})
    if segs:
        segs[-1]["t1"] = t_end - t_start
    return segs


def average_profile(seg_lists):
    """여러 실행의 단계 구간 목록 -> {단계 번호: 평균 걸린 시간(초)}. 번호가 없는 단계는 뺀다."""
    acc = {}
    for segs in seg_lists:
        for g in segs:
            if g.get("numbered"):
                acc.setdefault(g["num"], []).append(g["t1"] - g["t0"])
    return {k: sum(v) / len(v) for k, v in acc.items()}


def remaining_seconds(profile, num, phase_elapsed):
    """지금 num 번째 단계에서 phase_elapsed 초 지났을 때 남은 시간 추정(초). 모르면 None."""
    if not profile or num not in profile:
        return None
    return max(profile[num] - phase_elapsed, 0.0) + sum(v for k, v in profile.items() if k > num)


def busiest_joint(s):
    """가장 많이 움직인(최대-최소) 관절 -> (번호 1~6, 변화 각도). 데이터 없으면 None."""
    if not s["rows"]:
        return None
    spans = [hi - lo for lo, hi in zip(s["min"], s["max"])]
    i = max(range(len(spans)), key=spans.__getitem__)
    return i + 1, spans[i]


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


def build_profile(store, name, n=3):
    """MinIO 의 같은 프로그램 완료 기록 최근 n 개로 단계별 평균 시간을 만든다 (느리다: 스레드에서 부를 것)."""
    runs = [r for r in store.list_runs() if r["result"] == "완료" and f"_{name}_" in r["stem"] + "_"][:n]
    return average_profile([phase_segments(store.fetch(r)) for r in runs])


def program_key(run):
    """실행 -> 프로그램 이름(pour_move 등). 파일 이름에서 날짜·시각·프로세스 번호·결과를 뺀 부분."""
    parts = run["stem"].split("_")
    if run["result"] in RESULTS:
        parts = parts[:-1]
    body = parts[2:] if len(parts) >= 3 and parts[0].isdigit() and parts[1].isdigit() else parts
    if len(body) > 1 and body[0].isdigit() and len(body[0]) >= 3:
        body = body[1:]
    return "_".join(body) or run["stem"]


def resample(rows, get, step=0.5):
    """실행 하나를 기록 시작부터 센 시간으로 step 초 간격에 맞춘다. get(row) -> 값 또는 None.
    값이 없는 구간은 직전 값을 이어 쓴다(그 값이 처음부터 없으면 None 이 아니라 건너뛴다). 반환: [(초, 값)]"""
    if not rows:
        return []
    t0 = rows[0]["t"]
    out, i, last, g = [], 0, None, 0.0
    end = rows[-1]["t"] - t0
    while g <= end + 1e-9:
        while i < len(rows) and rows[i]["t"] - t0 <= g + 1e-9:
            v = get(rows[i])
            if v is not None:
                last = v
            i += 1
        if last is not None:
            out.append((g, last))
        g += step
    return out


def trend_items(runs, cache, program):
    """프로그램 하나의 실행들을 오래된 것부터 [{"run","seconds","result"}] 로. cache: key -> rows (이미 읽은 것만 쓴다)."""
    sel = [r for r in runs if program_key(r) == program][:20]
    sel.reverse()
    return [{"run": r, "result": r["result"], "seconds": summarize(cache[r["key"]])["seconds"] if r["key"] in cache else None} for r in sel]


def phase_stats(rows, segs):
    """단계마다 [{"dur","fmax","vmax","travel"}]. fmax: TCP 외력 크기 최대(N, 힘 값이 없으면 None), vmax: 관절 속도 최대(°/s,
    속도가 없으면 None), travel: 관절이 움직인 각도 합(°)."""
    out = []
    if not rows:
        return out
    t0 = rows[0]["t"]
    for k, g in enumerate(segs):
        last = k == len(segs) - 1                      # 경계의 줄은 다음 단계 것이다 (마지막 단계만 끝을 포함)
        part = [r for r in rows if g["t0"] - 1e-9 <= r["t"] - t0 and (r["t"] - t0 <= g["t1"] + 1e-9 if last else r["t"] - t0 < g["t1"] - 1e-9)]
        forces = [math.sqrt(sum(x * x for x in r["force"][:3])) for r in part if "force" in r]
        vels = [max(abs(math.degrees(x)) for x in r["vel"]) for r in part if "vel" in r]
        travel = sum(sum(abs(math.degrees(b - a)) for a, b in zip(p["joints"], q["joints"])) for p, q in zip(part, part[1:]))
        out.append({"dur": g["t1"] - g["t0"], "fmax": max(forces) if forces else None,
                    "vmax": max(vels) if vels else None, "travel": travel})
    return out


def phase_baseline(items):
    """여러 실행의 (segs, stats) -> {단계 번호: {"n","dur":(평균,표준편차),"fmax":(평균,표준편차) 또는 None}}. 번호 없는 단계는 뺀다."""
    acc = {}
    for segs, stats in items:
        for g, st in zip(segs, stats):
            if g.get("numbered"):
                a = acc.setdefault(g["num"], {"dur": [], "fmax": []})
                a["dur"].append(st["dur"])
                if st["fmax"] is not None:
                    a["fmax"].append(st["fmax"])

    def ms(v):
        m = sum(v) / len(v)
        return m, math.sqrt(sum((x - m) ** 2 for x in v) / len(v))
    return {n: {"n": len(a["dur"]), "dur": ms(a["dur"]), "fmax": ms(a["fmax"]) if len(a["fmax"]) >= 2 else None} for n, a in acc.items()}


def phase_flags(segs, stats, base, min_runs=3):
    """이 실행의 단계가 평소와 다른지: {단계 순번(0부터): {"dur": 글 또는 None, "fmax": 글 또는 None}}.
    평소(평균)에서 표준편차의 2배, 그리고 시간은 2초·힘은 3N 이상 벗어났을 때만 표시한다 (조금 흔들리는 것은 넘긴다)."""
    flags = {}
    for i, (g, st) in enumerate(zip(segs, stats)):
        b = base.get(g["num"]) if g.get("numbered") else None
        if not b or b["n"] < min_runs:
            continue
        f = {}
        m, sd = b["dur"]
        if abs(st["dur"] - m) > max(2 * sd, 2.0):
            f["dur"] = f"평소 {m:.1f}초 (±{sd:.1f}) 보다 {'오래' if st['dur'] > m else '짧게'} 걸렸습니다"
        if st["fmax"] is not None and b["fmax"]:
            m, sd = b["fmax"]
            if st["fmax"] - m > max(2 * sd, 3.0):
                f["fmax"] = f"평소 최대 {m:.1f} N (±{sd:.1f}) 보다 큰 힘이 걸렸습니다"
        if f:
            flags[i] = f
    return flags
