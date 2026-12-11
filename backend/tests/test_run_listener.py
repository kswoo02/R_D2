import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from run_listener import RunRecorder  # noqa: E402

J = [0.1] * 6


def rows(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(x) for x in f]


def files(d):
    return sorted(os.listdir(d))


def test_run_is_recorded_from_start_to_end(tmp_path):
    r = RunRecorder(str(tmp_path))
    r.on_joint(J, now=99.0)                               # 실행 전 값은 쓰지 않음
    r.tick(now=99.5)
    assert files(tmp_path) == []
    r.on_message({"run": "a1", "event": "start", "name": "lid_open", "phase": ""}, now=100.0)
    r.tick(now=100.1)
    r.on_message({"run": "a1", "event": "alive", "name": "lid_open", "phase": "3/20 뚜껑 위로 이동"}, now=102.0)
    r.tick(now=102.1)
    r.on_message({"run": "a1", "event": "end", "name": "lid_open", "result": "완료"}, now=103.0)
    assert files(tmp_path) == ["a1_lid_open_완료.jsonl"]
    out = rows(tmp_path / "a1_lid_open_완료.jsonl")
    assert [x.get("phase") for x in out] == [None, "3/20 뚜껑 위로 이동"]
    assert out[0]["joints"] == J and out[0]["t"] == 100.1


def test_missed_start_is_recovered_from_alive(tmp_path):
    r = RunRecorder(str(tmp_path))
    r.on_joint(J, now=1.0)
    r.on_message({"run": "b2", "event": "alive", "name": "slot_move", "phase": ""}, now=2.0)
    r.tick(now=2.1)
    assert r.status()["recording"] is True


def test_silence_closes_run_as_lost(tmp_path):
    r = RunRecorder(str(tmp_path), timeout_s=10)
    r.on_joint(J, now=1.0)
    r.on_message({"run": "c3", "event": "start", "name": "lid_open"}, now=2.0)
    r.tick(now=2.1)
    r.tick(now=13.0)
    assert files(tmp_path) == ["c3_lid_open_끊김.jsonl"]
    assert r.status()["recording"] is False


def test_new_run_closes_previous_one(tmp_path):
    r = RunRecorder(str(tmp_path))
    r.on_joint(J, now=1.0)
    r.on_message({"run": "d4", "event": "start", "name": "lid_open"}, now=2.0)
    r.tick(now=2.1)
    r.on_message({"run": "e5", "event": "start", "name": "slot_move"}, now=5.0)
    r.tick(now=5.1)
    assert files(tmp_path) == ["d4_lid_open_끊김.jsonl", "e5_slot_move.jsonl"]


def test_end_of_unknown_run_is_ignored_and_empty_run_leaves_no_file(tmp_path):
    r = RunRecorder(str(tmp_path))
    r.on_message({"run": "zz", "event": "end", "result": "완료"}, now=1.0)
    r.on_message({"run": "f6", "event": "start", "name": "key_move"}, now=2.0)
    r.on_message({"run": "f6", "event": "end", "name": "key_move", "result": "중단"}, now=3.0)   # 관절값이 한 번도 없음
    assert files(tmp_path) == []


def test_write_error_does_not_raise(tmp_path):
    bad = tmp_path / "file"
    bad.write_text("x")
    r = RunRecorder(str(bad / "sub"))
    r.on_joint(J, now=1.0)
    r.on_message({"run": "g7", "event": "start", "name": "lid_open"}, now=2.0)
    r.tick(now=2.1)
    r.on_message({"run": "g7", "event": "end", "result": "완료"}, now=3.0)
    assert r.status()["error"]
