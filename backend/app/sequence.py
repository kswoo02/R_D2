"""랩퍼 동작 시퀀스 생성. 로봇/웹과 무관한 순수 로직이라 단독으로 테스트할 수 있다.

용액은 지금은 2종(황산구리, 메틸오렌지)으로 고정이다. 용액 선택 기능이 추가되면
REAGENTS 대신 선택 결과를 build_steps 에 넘기면 된다.
마개 닫기 단계가 추가될 때는 _finish() 에 단계를 끼워 넣는다.
"""
REAGENTS = (("cuso4", "황산구리"), ("methyl", "메틸오렌지"))
AMOUNTS = ("적게", "보통", "많이")
MODES = {"pour": "그냥 붓기", "shake": "흔들어서 섞기"}


def _reagent_steps(key, name, amount, group):
    return [
        {"group": group, "action": "pick", "label": f"{name} 집기 (동쪽 선반)", "params": {"reagent": key}},
        {"group": group, "action": "move_to_beaker", "label": "로봇 앞 비커로 이동", "params": {}},
        {"group": group, "action": "pour", "label": f"{name} 붓기 · {amount}",
         "params": {"reagent": key, "amount": amount}},
        {"group": group, "action": "put_back", "label": f"{name} 제자리에 두기", "params": {"reagent": key}},
    ]


def _finish(mode):
    steps = [{"group": "마무리", "action": "pick_beaker", "label": "비커 집기", "params": {}}]
    if mode == "shake":
        steps.append({"group": "마무리", "action": "shake", "label": "흔들어서 섞기", "params": {}})
    steps += [
        {"group": "마무리", "action": "place_beaker", "label": "비커 내려놓기", "params": {}},
        {"group": "마무리", "action": "home", "label": "홈 포지션 복귀", "params": {}},
    ]
    return steps


def build_steps(amounts, mode):
    """amounts: {reagent_key: '적게'|'보통'|'많이'}, mode: 'pour'|'shake'."""
    if mode not in MODES:
        raise ValueError(f"알 수 없는 섞는 방식: {mode}")
    steps = []
    for i, (key, name) in enumerate(REAGENTS, start=1):
        amount = amounts.get(key)
        if amount not in AMOUNTS:
            raise ValueError(f"{name} 붓는 양이 올바르지 않습니다: {amount}")
        steps += _reagent_steps(key, name, amount, f"{i}번 용액")
    steps += _finish(mode)
    for n, s in enumerate(steps, start=1):
        s["id"] = n
    return steps
