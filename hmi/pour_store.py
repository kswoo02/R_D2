"""붓기 실행 기록(SQLite, pour_move 가 남김)을 읽는다. 읽기 전용이다. Qt 를 쓰지 않는다(시험하기 쉽게).

파일: 저장소 backend/data/pour.db (RD2_POUR_DB 로 바꿀 수 있음). 표 pour_runs, 실행 1번에 1줄.
run_id 는 'YYYYMMDD_HHMMSS' 이고 MinIO 에 올라간 실행 기록 파일 이름의 앞 두 토막과 같다
(예: 20261212_122150_186489_pour_move_완료.jsonl <-> run_id 20261212_122150).
없거나 읽을 수 없으면 조용히 빈 결과를 돌려준다 (화면이 죽으면 안 됨).
"""
import os
import re
import sqlite3

DEFAULT_DB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "pour.db")


def db_path():
    return os.environ.get("RD2_POUR_DB") or os.path.abspath(DEFAULT_DB)


def run_id_of(stem):
    """실행 기록 이름(확장자·결과 뺀 것) -> pour.db 의 run_id. 모르는 모양이면 None."""
    m = re.match(r"^(\d{8}_\d{6})_", stem)
    return m.group(1) if m else None


def load_runs(path=None):
    """{run_id: {열 이름: 값}}. 파일이 없거나 깨졌으면 {}."""
    path = path or db_path()
    if not os.path.exists(path):
        return {}
    try:
        con = sqlite3.connect(f"file:{path}?mode=ro", uri=True, timeout=1.0)
        con.row_factory = sqlite3.Row
        try:
            return {r["run_id"]: dict(r) for r in con.execute("select * from pour_runs")}
        finally:
            con.close()
    except sqlite3.Error:
        return {}


def _diff(a, b):
    return None if a is None or b is None else a - b


def results(row):
    """붓기 결과 3개(g). 기록된 값이 있으면 그것을, 없으면 전후 무게로 계산한다. 계산할 수 없으면 None.
    -> {"a": A 병에서 나간 양, "b": B 병에서 나간 양, "recv": 받는 병이 늘어난 양}"""
    a = row.get("a_poured_g")
    b = row.get("b_poured_g")
    r = row.get("recv_gain_g")
    return {"a": a if a is not None else _diff(row.get("a_before_g"), row.get("a_after_g")),
            "b": b if b is not None else _diff(row.get("b_before_g"), row.get("b_after_g")),
            "recv": r if r is not None else _diff(row.get("recv_after_g"), row.get("recv_before_g"))}


def completed(rows):
    """load_runs() 결과 -> 완료된 실행 목록(시작 시각 순). 비교 화면용."""
    return sorted((r for r in rows.values() if r.get("result") == "완료"), key=lambda r: r.get("started_at") or "")


def by_speed(runs):
    """옮기는 속도(mm/s)별로 묶어 [(속도, 횟수, 움직인 시간 평균, 받는 병 평균)]. 값이 없으면 None."""
    groups = {}
    for r in runs:
        groups.setdefault(r.get("carry_speed"), []).append(r)
    def mean(rs_, k):
        v = [x[k] for x in rs_ if x.get(k) is not None]
        return sum(v) / len(v) if v else None
    return [(sp, len(g), mean(g, "motion_s"), mean(g, "recv_after_g"))
            for sp, g in sorted(groups.items(), key=lambda kv: (kv[0] is None, kv[0] or 0))]
