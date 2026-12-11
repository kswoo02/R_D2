import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from collector import JointCollector  # noqa: E402


def _lines(d):
    out = []
    for name in sorted(os.listdir(d)):
        with open(os.path.join(d, name), encoding="utf-8") as f:
            out += [json.loads(x) for x in f]
    return out


def test_tick_writes_one_line_with_context(tmp_path):
    c = JointCollector(lambda: ([0.1] * 6, {"state": "running", "step": 3, "done": 2}), str(tmp_path))
    assert c.tick(now=1000.0)
    c.close()
    rows = _lines(tmp_path)
    assert rows == [{"t": 1000.0, "joints": [0.1] * 6, "state": "running", "step": 3, "done": 2}]


def test_no_joints_writes_nothing(tmp_path):
    c = JointCollector(lambda: (None, {}), str(tmp_path))
    assert not c.tick(now=1.0)
    c.close()
    assert os.listdir(tmp_path) == []


def test_rotates_file_after_interval(tmp_path):
    c = JointCollector(lambda: ([0.0] * 6, {}), str(tmp_path), rotate_s=60)
    c.tick(now=1000.0)
    c.tick(now=1030.0)
    c.tick(now=1100.0)
    c.close()
    assert len(os.listdir(tmp_path)) == 2
    assert len(_lines(tmp_path)) == 3


def test_write_error_does_not_raise(tmp_path):
    bad = tmp_path / "file"
    bad.write_text("x")                      # 폴더 자리에 파일이 있어 열 수 없다
    c = JointCollector(lambda: ([0.0] * 6, {}), str(bad / "sub"))
    assert not c.tick(now=1.0)               # 수집 실패가 예외로 번지지 않는다
    c.close()
