"""지금 도는 작업(/labter/run 신호로 수집기가 아는 것)을 파일 하나로 웹 서버에 전한다.
수집기(collector_main, pm2 rd2-collector)와 웹 서버(server.py, rd2-backend)는 따로 도는 프로그램이라 파일로 주고받는다.
수집기가 1초마다 쓰고, 서버는 읽을 때 5초보다 오래된 것은 '없음'으로 본다 (수집기가 죽었을 때 낡은 값이 남지 않게)."""
import json
import os
import re
import time

HERE = os.path.dirname(os.path.abspath(__file__))
STATUS_PATH = os.environ.get("LABPER_RUN_STATUS") or os.path.abspath(os.path.join(HERE, "..", "data", "run_status.json"))
MAX_AGE_S = 5.0

NAMES = {"pour_move": "붓기", "lid_open": "뚜껑 열기", "lid_close": "뚜껑 닫기", "shake_move": "섞기",
         "full_process": "전체 과정", "slot_move": "슬롯 이동", "key_move": "키 이동"}
# 전체 과정(full_process)은 붓기 -> 뚜껑 닫기 -> 섞기. 단계 이름이 '9 설명' / 'lid_3 설명' / 'shake_2 설명' 꼴이다.
PART_LABEL = {"open": "뚜껑 열기", "": "붓기", "lid": "뚜껑 닫기", "shake": "섞기"}
_PHASE = re.compile(r"^\s*(?:(open|lid|shake)_)?(\d+)(?:\s*/\s*(\d+))?\s+(.*)$")
_OPEN = re.compile(r"^\s*open\s+(.*)$")            # 뚜껑 열기 부분은 번호 없이 'open 설명' 으로 온다


def describe(name, phase):
    """작업 이름, 단계 이름 -> {"label","part","step","total","text"}. 전체 과정이 아니면 part 는 None."""
    m = _PHASE.match(phase or "")
    out = {"label": NAMES.get(name, name or "작업"), "part": None, "step": None, "total": 0, "text": phase or ""}
    o = None if m else _OPEN.match(phase or "")
    if o:
        out["text"] = o.group(1)
        if name == "full_process":
            out["part"] = PART_LABEL["open"]
    if m:
        out["step"], out["total"], out["text"] = int(m.group(2)), int(m.group(3) or 0), m.group(4)
        if name == "full_process":
            out["part"] = PART_LABEL[m.group(1) or ""]
    return out


def write_status(status, path=None, now=None):
    """RunRecorder.status() -> 파일. 쓰는 도중에 읽히지 않게 임시 파일에 쓰고 바꾼다."""
    path = path or STATUS_PATH
    now = time.time() if now is None else now
    data = {"at": now, "running": bool(status.get("recording")), "name": status.get("name", ""),
            "phase": status.get("phase", ""), "started": status.get("started")}
    tmp = path + ".tmp"
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False)
        os.replace(tmp, path)
    except OSError:
        pass


def read_status(path=None, now=None):
    """도는 작업이 있으면 {"name","label","part","step","total","text","elapsed"}, 없거나 낡았으면 None."""
    path = path or STATUS_PATH
    now = time.time() if now is None else now
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    if not d.get("running") or now - float(d.get("at", 0)) > MAX_AGE_S:
        return None
    out = describe(d.get("name", ""), d.get("phase", ""))
    out["name"] = d.get("name", "")
    out["elapsed"] = round(now - d["started"], 1) if d.get("started") else None
    return out
