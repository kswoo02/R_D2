import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from sequence import AMOUNTS, MODES, build_steps  # noqa: E402

DEFAULT = {"cuso4": "보통", "methyl": "많이"}


def test_pour_only_has_11_steps():
    steps = build_steps(DEFAULT, "pour")
    assert len(steps) == 11
    assert [s["id"] for s in steps] == list(range(1, 12))


def test_shake_adds_one_step_before_placing_beaker():
    steps = build_steps(DEFAULT, "shake")
    assert len(steps) == 12
    actions = [s["action"] for s in steps]
    assert actions[-4:] == ["pick_beaker", "shake", "place_beaker", "home"]


def test_labels_follow_the_image():
    steps = build_steps(DEFAULT, "shake")
    assert steps[0]["label"] == "황산구리 집기 (동쪽 선반)"
    assert steps[2]["label"] == "황산구리 붓기 · 보통"
    assert steps[6]["label"] == "메틸오렌지 붓기 · 많이"
    assert steps[-1]["label"] == "홈 포지션 복귀"


def test_groups_are_in_order():
    groups = [s["group"] for s in build_steps(DEFAULT, "shake")]
    assert groups[0] == "1번 용액" and groups[4] == "2번 용액" and groups[-1] == "마무리"


def test_amount_is_passed_to_pour_step():
    pour = [s for s in build_steps({"cuso4": "적게", "methyl": "많이"}, "pour")
            if s["action"] == "pour"]
    assert [p["params"]["amount"] for p in pour] == ["적게", "많이"]


@pytest.mark.parametrize("bad", [{"cuso4": "엄청", "methyl": "보통"}, {"cuso4": "보통"}])
def test_invalid_amounts_rejected(bad):
    with pytest.raises(ValueError):
        build_steps(bad, "pour")


def test_invalid_mode_rejected():
    with pytest.raises(ValueError):
        build_steps(DEFAULT, "stir")


def test_constants():
    assert AMOUNTS == ("적게", "보통", "많이") and set(MODES) == {"pour", "shake"}
