"""/labter/run 신호(JSON 문자열)로 지금 어떤 작업이 돌고 있는지 추적한다. ROS·Qt 를 모른다(시험하기 쉽게).

신호: {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "result": 완료/중단/오류}
 - alive 는 2초마다 온다. timeout_s 동안 신호가 없으면 '끊김'으로 닫는다. 다른 run 이 오면 앞의 것을 '끊김'으로 닫는다.
 - 단계 이름이 '9/17 설명' 꼴이면 번호(9)와 전체(17)를 뽑아 진행률을 낸다.
"""
import json
import re
import time

from runs_store import PART_BASE, PART_LABEL, split_phase_name

NAMES = {"pour_move": "붓기", "lid_open": "뚜껑 열기", "lid_close": "뚜껑 닫기", "shake_move": "섞기",
         "full_process": "전체 과정", "slot_move": "슬롯 이동", "key_move": "키 이동"}


def korean(name):
    return NAMES.get(name, name or "작업")


def split_phase(phase):
    """'9/17 설명' -> (9, 17, '설명'), '9 설명' -> (9, 0, '설명') (전체 수를 모르면 0). 번호가 없으면 (None, None, 원문)."""
    m = re.match(r"^\s*(\d+)(?:\s*/\s*(\d+))?\s+(.*)$", phase or "")
    return (int(m.group(1)), int(m.group(2) or 0), m.group(3)) if m else (None, None, phase or "")


class RunTracker:
    def __init__(self, timeout_s=10.0):
        self.timeout_s = timeout_s
        self.cur = None            # {"id","name","phase","t0","last"} (t0·last 는 monotonic)
        self.last = None           # {"name","result","at"(time.time)}

    def _close(self, result, now_wall):
        c, self.cur = self.cur, None
        if c:
            self.last = {"name": c["name"], "result": result, "at": now_wall}

    def on_message(self, text, now=None, wall=None):
        now = time.monotonic() if now is None else now
        wall = time.time() if wall is None else wall
        try:
            m = json.loads(text)
            rid, ev = m.get("run"), m.get("event")
        except (ValueError, AttributeError):
            return
        if not rid:
            return
        if ev == "end":
            if self.cur and self.cur["id"] == rid:
                self._close(m.get("result") or "완료", wall)
            return
        if self.cur and self.cur["id"] != rid:
            self._close("끊김", wall)
        if not self.cur:
            self.cur = {"id": rid, "name": m.get("name") or "", "phase": "", "t0": now, "last": now, "phase_t0": now}
        self.cur["last"] = now
        new_phase = m.get("phase") or self.cur["phase"] if ev == "alive" else (m.get("phase") or "")
        if new_phase != self.cur["phase"]:
            self.cur["phase_t0"] = now
        self.cur["phase"] = new_phase

    def snapshot(self, now=None, wall=None):
        """화면에 줄 값. {"cur": {...} 또는 None, "last": {...} 또는 None}"""
        now = time.monotonic() if now is None else now
        wall = time.time() if wall is None else wall
        if self.cur and now - self.cur["last"] > self.timeout_s:
            self._close("끊김", wall)
        cur = None
        if self.cur:
            num, total, text = split_phase(self.cur["phase"])
            sp = split_phase_name(self.cur["phase"])
            part = step = None
            if sp and sp[1] == 0 and sp[0] != "open":
                sp = None
            if sp:                                       # 통합 실행이면 지금 어느 부분(붓기·뚜껑 닫기·섞기)인지, 부분 안에서 몇 번째 단계인지
                step, text, total = sp[1], sp[3], sp[2]
                num = PART_BASE[sp[0]] + sp[1]           # 부분마다 번호가 1부터 다시 시작하므로 부분 순서를 더해 이어 붙인다
                if self.cur["name"] == "full_process":
                    part = PART_LABEL[sp[0]]
            cur = {"name": self.cur["name"], "label": korean(self.cur["name"]), "phase": self.cur["phase"],
                   "num": num, "total": total, "text": text, "part": part, "step": step, "elapsed": now - self.cur["t0"],
                   "phase_elapsed": now - self.cur["phase_t0"]}
        return {"cur": cur, "last": dict(self.last) if self.last else None}
