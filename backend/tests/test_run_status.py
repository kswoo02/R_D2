import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import run_status as rs  # noqa: E402


def test_describe_parts():
    assert rs.describe("full_process", "9 붓기: 기울이기") == {"label": "전체 과정", "part": "붓기", "step": 9, "total": 0, "text": "붓기: 기울이기"}
    d = rs.describe("full_process", "lid_3 뚜껑 잡기")
    assert (d["part"], d["step"], d["text"]) == ("뚜껑 닫기", 3, "뚜껑 잡기")
    assert rs.describe("full_process", "shake_2 흔들기")["part"] == "섞기"
    d = rs.describe("pour_move", "9/27 붓기")                        # 다른 작업이면 부분 이름 없음
    assert (d["label"], d["part"], d["step"], d["total"]) == ("붓기", None, 9, 27)
    assert rs.describe("lid_open", "")["step"] is None


def test_write_read_status(tmp_path):
    p = str(tmp_path / "s.json")
    rs.write_status({"recording": True, "name": "full_process", "phase": "lid_1 열기", "started": 100.0}, p, now=130.0)
    d = rs.read_status(p, now=132.0)
    assert d["label"] == "전체 과정" and d["part"] == "뚜껑 닫기" and d["step"] == 1 and d["elapsed"] == 32.0
    assert rs.read_status(p, now=140.0) is None                    # 5초 넘게 갱신 없음 = 수집기가 멈춤
    rs.write_status({"recording": False}, p, now=200.0)
    assert rs.read_status(p, now=200.5) is None                    # 도는 작업 없음
    assert rs.read_status(str(tmp_path / "none.json")) is None


def test_open_part_without_number():
    d = rs.describe("full_process", "open 뚜껑 열고 내려놓기")
    assert (d["part"], d["step"], d["text"]) == ("뚜껑 열기", None, "뚜껑 열고 내려놓기")
