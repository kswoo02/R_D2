import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from uploader import Uploader  # noqa: E402


def make(tmp_path, ok=True, calls=None):
    calls = calls if calls is not None else []

    def runner(cmd, env):
        calls.append(cmd)
        return 0 if ok() else 1
    cfg = {"endpoint": "http://127.0.0.1:9100", "bucket": "b", "access": "a", "secret": "s"}
    return Uploader(str(tmp_path), cfg, runner=runner), calls


def closed(tmp_path, name="20261211_101010_5_lid_open_완료.jsonl"):
    p = tmp_path / name
    p.write_text("{}\n")
    return p


def test_upload_marks_file_and_uses_dated_key(tmp_path):
    up, calls = make(tmp_path, ok=lambda: True)
    p = closed(tmp_path)
    assert up.upload(str(p))
    assert calls[0][-1].endswith("/b/runs/20261211/" + p.name)
    assert (tmp_path / ".uploaded" / p.name).exists()
    assert up.pending() == []


def test_failed_upload_stays_pending_and_retries(tmp_path):
    state = {"ok": False}
    up, _ = make(tmp_path, ok=lambda: state["ok"])
    p = closed(tmp_path)
    assert not up.upload(str(p))
    assert up.pending() == [str(p)]
    state["ok"] = True
    assert up.retry_pending() == 1
    assert up.pending() == []


def test_pending_ignores_files_still_being_recorded(tmp_path):
    up, _ = make(tmp_path, ok=lambda: True)
    (tmp_path / "20261211_101010_5_lid_open.jsonl").write_text("{}\n")      # 아직 결과가 안 붙음
    assert up.pending() == []


def test_no_config_disables_upload(tmp_path):
    up = Uploader(str(tmp_path), None)
    p = closed(tmp_path)
    assert not up.enabled
    assert not up.upload(str(p))
    assert up.pending() == []
