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


def test_vel_and_extra_values_are_written_once(tmp_path):
    r = RunRecorder(str(tmp_path))
    r.on_message({"run": "b1", "event": "start", "name": "x", "phase": ""}, now=100.0)
    r.on_joint(J, vel=[0.1] * 6)
    r.on_extra("force", [1, 2, 3, 0, 0, 0])
    r.tick(now=100.1)
    r.tick(now=100.3)
    r.on_message({"run": "b1", "event": "end", "name": "x", "result": "완료"}, now=100.4)
    out = rows(os.path.join(tmp_path, "b1_x_완료.jsonl"))
    assert out[0]["vel"] == [0.1] * 6 and out[0]["force"] == [1.0, 2.0, 3.0, 0.0, 0.0, 0.0]
    assert "force" not in out[1]                              # 새 값이 없으면 다시 쓰지 않는다


def test_poller_asks_one_at_a_time_and_stops_when_state_bad(tmp_path):
    from run_listener import ServicePoller
    r = RunRecorder(str(tmp_path))
    r.on_message({"run": "c1", "event": "start", "name": "x", "phase": ""}, now=100.0)
    sent, pending = [], {}
    def send(kind, cb):
        sent.append(kind); pending["cb"] = (kind, cb)
    p = ServicePoller(r, send, period_s=1.0, timeout_s=2.0, backoff_s=5.0)
    p.poll(now=100.0); p.poll(now=100.1)                      # 응답 전에는 하나만
    assert sent == ["state"]
    kind, cb = pending["cb"]; cb(kind, [1])                   # STANDBY
    p.poll(now=100.3)
    assert sent == ["state", "tcp"]
    kind, cb = pending["cb"]; cb(kind, [1, 2, 3, 4, 5, 6]); p.poll(now=100.6)
    assert sent[-1] == "force"
    p.poll(now=103.0)                                         # force 응답이 없다 -> 포기하고 쉰다
    assert p.timeouts == 1 and sent[-1] == "force"
    p.poll(now=104.0); assert sent[-1] == "force"             # 쉬는 중
    p.poll(now=108.1); assert sent[-1] == "ext"
    kind, cb = pending["cb"]; cb(kind, [0] * 6)
    for t in (108.5, 108.8):                                  # jt 를 묻고 답한 뒤 다음 바퀴의 state
        p.poll(now=t)
        kind, cb = pending["cb"]
        if kind == "jt":
            cb(kind, [0] * 6)
    kind, cb = pending["cb"]
    assert kind == "state"; cb(kind, [6])                     # 비상정지
    n = len(sent)
    for t in (109.5, 109.8, 110.1):
        p.poll(now=t)
    assert set(sent[n:]) <= {"state"}                         # 상태만 계속 확인하고 다른 값은 안 묻는다


def test_poller_idle_when_not_recording(tmp_path):
    from run_listener import ServicePoller
    sent = []
    p = ServicePoller(RunRecorder(str(tmp_path)), lambda k, cb: sent.append(k))
    p.poll(now=1.0); p.poll(now=5.0)
    assert sent == []


def test_ignored_program_is_not_recorded_and_does_not_disturb(tmp_path):
    r = RunRecorder(str(tmp_path))
    r.on_message({"run": "p1", "event": "start", "name": "pour_move", "phase": ""}, now=100.0)
    r.on_joint(J)
    r.tick(now=100.1)
    r.on_message({"run": "k1", "event": "start", "name": "key_move", "phase": ""}, now=101.0)   # 무시
    r.on_message({"run": "k1", "event": "end", "name": "key_move", "result": "완료"}, now=102.0)
    r.tick(now=102.1)
    assert r.status()["recording"] and r.status()["name"] == "pour_move"    # 붓기 녹화가 끊기지 않음
    r.on_message({"run": "p1", "event": "end", "name": "pour_move", "result": "완료"}, now=103.0)
    assert files(tmp_path) == ["p1_pour_move_완료.jsonl"]


def test_aborted_pour_is_not_kept_but_aborted_other_is(tmp_path):
    closed = []
    r = RunRecorder(str(tmp_path), on_closed=closed.append)
    for rid, name in (("q1", "pour_move"), ("q2", "lid_open")):
        r.on_message({"run": rid, "event": "start", "name": name, "phase": ""}, now=100.0)
        r.on_joint(J); r.tick(now=100.1)
        r.on_message({"run": rid, "event": "end", "name": name, "result": "중단"}, now=101.0)
    assert files(tmp_path) == ["q2_lid_open_중단.jsonl"]          # 붓기 중단은 지워지고 다른 프로그램의 중단은 남는다
    assert [os.path.basename(c) for c in closed] == ["q2_lid_open_중단.jsonl"]   # 업로드도 안 함
