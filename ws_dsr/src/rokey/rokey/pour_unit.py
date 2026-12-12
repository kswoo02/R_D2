# -*- coding: utf-8 -*-
# ============================================================
# pour_unit: 기능 단위 시험 - 병 하나만 "잡고 붓기"
#   시작좌표 -> 그리퍼 벌리기 -> 병 잡기 -> 들기(무게 재기) -> 경유점 -> 내려가기 -> J6 로 기울여 붓기
#   -> 세우기 -> 경유점 -> 제자리에 놓기 -> 물러나기 -> 시작좌표
# 동작은 pour_move.run 을 그대로 부르고 병만 하나로 줄임 (좌표, 속도, 경로 검사 모두 pour_move 값).
# 무게: 시작 전에 고른 병 무게, 끝난 뒤 받는 병 무게를 물어 pour.db 에 남김 (auto 여도 물음, 모르면 Enter).
#       note 칸에 "pour_unit A" 처럼 남아 pour_move 기록과 구분됨. 열기/닫기/섞기는 하지 않음.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [준비] pour_move 와 같음 (터미널 2 는 sodreal 과 같은 디스커버리 설정, key_move 는 Q 로 끄기)
# [실행]
#   ros2 run rokey pour_unit            A(0,0) 병, 동작마다 Enter
#   ros2 run rokey pour_unit B          B(1,0) 병
#   ros2 run rokey pour_unit A auto     Enter 없이 끝까지
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 병은 놓지 않음)
# [기록] rokey/logs/unit_steps.csv 에 단계마다 1줄 (pour_move 의 runs.csv 와 섞이지 않음)
# ============================================================
import datetime
import sys

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from rokey import pour_db, pour_move, run_signal
from rokey.pour_move import CARRY, POUR_SLOW, ROBOT_ID, TILT_DEG, TILT_HOLD, RunLog, r2, stop_robot


def main():
    args = sys.argv[1:]
    auto = "auto" in args
    picked = [a.upper() for a in args if a.upper() in ("A", "B")]
    if len(picked) > 1 or any(a not in ("auto", "A", "B", "a", "b") for a in args):
        sys.exit("쓰는 법: pour_unit [A|B] [auto]")
    bottle = picked[0] if picked else "A"
    key = bottle.lower()

    # 시작 전 무게 (로봇이 움직이기 전). 여기서 Ctrl+C 면 로봇을 건드리지 않고 끝냄
    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    try:
        before = pour_db.ask_weights("붓기 전", (key,))
    except (KeyboardInterrupt, EOFError):
        print("\n취소", flush=True)
        sys.exit(1)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("pour_unit", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = RunLog(auto, prefix="unit_")
    sig = run_signal.RunSignal("pour_unit").start()
    result, error, code = "오류", "", 1
    print(f"기능 시험: {bottle} 병 잡고 붓기", flush=True)
    try:
        pour_move.run(node, auto, log, bottles=bottle)
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        log.end(result)
        sig.stop(result)
        pour = sum(r[2] for r in log.rows if r[1] == "붓기")
        print(f"결과: {result} | 끝낸 단계 {len(log.rows)} | 로봇 동작 {r2(sum(r[2] for r in log.rows))} s, "
              f"붓기 {r2(pour)} s | 잡은 폭 {r2(log.grip.get(bottle))} mm | 로봇이 잰 무게 {r2(log.robot_g.get(bottle))} g (XYZ), "
              f"{r2(log.robot_gz.get(bottle))} g (Z만)", flush=True)
        after = {}
        try:
            after = pour_db.ask_weights("붓기 후", ("recv",))     # 멈추거나 오류여도 물음
        except (KeyboardInterrupt, EOFError):
            pass
        motion = sum(r[2] for r in log.rows)
        total = (datetime.datetime.now() - datetime.datetime.strptime(started_at, "%Y-%m-%d %H:%M:%S")).total_seconds()
        path, saved = pour_db.save("unit_" + log.id, started_at, auto, result, error, round(total, 2), round(motion, 2),
                                   before, after, f"pour_unit {bottle}", TILT_DEG, POUR_SLOW, TILT_HOLD,
                                   log.robot_g.get("A"), log.robot_g.get("B"), CARRY,
                                   log.robot_gz.get("A"), log.robot_gz.get("B"))
        show = lambda v: "-" if v is None else f"{v:g} g"
        if path:
            print(f"무게 기록: {path}  ({bottle} 병 전 {show(saved[key + '_before_g'])}, "
                  f"받는 병 후 {show(saved['recv_after_g'])})", flush=True)
        else:
            print(f"무게 기록 실패: {saved}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
