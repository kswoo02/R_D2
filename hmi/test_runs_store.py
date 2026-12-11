"""runs_store 시험 (MinIO 없이). 실행: cd hmi && python3 -m pytest test_runs_store.py"""
import json
import subprocess

import runs_store as rs

LS = "\n".join(json.dumps(o) for o in [
    {"status": "success", "type": "file", "size": 120, "key": "runs/20261211/20261211_203000_slot_move_완료.jsonl", "lastModified": "x"},
    {"status": "success", "type": "file", "size": 10, "key": "runs/20261210/20261210_101500_lid_open_오류.jsonl"},
    {"status": "success", "type": "folder", "key": "runs/20261211/"},
    {"status": "success", "type": "file", "size": 5, "key": "runs/x.txt"},
]) + "\nnot json\n"


def test_parse_ls_newest_first_and_filters():
    runs = rs.parse_ls(LS)
    assert [r["day"] for r in runs] == ["20261211", "20261210"]
    assert runs[0]["result"] == "완료" and runs[1]["result"] == "오류"
    assert runs[0]["key"].startswith("runs/")


def test_parse_rows_skips_bad_lines():
    text = '{"t": 1.0, "joints": [0,0,0,0,0,0], "phase": "pick"}\nbad\n{"t": 2, "joints": [1]}\n{"t": 3.5, "joints": [0,0,0,0,0,1.5708]}\n'
    rows = rs.parse_rows(text)
    assert len(rows) == 2 and rows[0]["phase"] == "pick" and rows[1]["phase"] == ""


def test_summarize():
    rows = rs.parse_rows('{"t": 1, "joints": [0,0,0,0,0,0], "phase": "a"}\n{"t": 4, "joints": [3.14159265,0,0,0,0,0], "phase": "b"}\n')
    s = rs.summarize(rows)
    assert s["seconds"] == 3 and s["phases"] == ["a", "b"] and round(s["max"][0]) == 180
    assert rs.summarize([])["rows"] == 0


def test_config_missing_and_present(tmp_path):
    assert rs.load_config({}, str(tmp_path / "none")) is None
    env = {k: "v" for k in rs.KEYS}
    assert rs.load_config(env, str(tmp_path / "none"))["bucket"] == "v"


def test_secret_not_in_error_and_not_in_args(monkeypatch):
    cfg = {"endpoint": "http://127.0.0.1:9100", "bucket": "b", "access": "AK", "secret": "TOPSECRET"}
    seen = {}

    def runner(cmd, env, **kw):
        seen["cmd"], seen["env"] = cmd, env
        return subprocess.CompletedProcess(cmd, 1, "", "TOPSECRET leaked")
    monkeypatch.setattr(rs.os.path, "exists", lambda p: True)
    store = rs.RunStore(cfg, runner)
    try:
        store.list_runs()
        assert False
    except rs.RunStoreError as e:
        assert "TOPSECRET" not in str(e)
    assert all("TOPSECRET" not in a for a in seen["cmd"])
    assert "TOPSECRET" in seen["env"]["MC_HOST_rd2"]
