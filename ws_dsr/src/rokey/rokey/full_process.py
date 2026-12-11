# -*- coding: utf-8 -*-
# ============================================================
# full_process: 세 프로그램을 차례로 실행
#   1) 붓기   (pour_move)  : A 를 빈 통에 붓고 제자리에 놓기 -> B 도 같게
#      -> 바로 뚜껑 닫기로 (깔때기 기다림 없음)
#   2) 뚜껑   (lid_close)  : 놓아 둔 뚜껑을 잡아 빈 통에 닫고 잠그기
#   3) 섞기   (shake_move) : 빈 통을 잡아 J6 으로 기울여 섞고 제자리에 놓기
# 각 부분은 원래 프로그램의 run() 을 그대로 부름 (동작, 경로 검사, 기록 모두 원래 코드 그대로).
# 각 부분은 시작좌표에서 시작해 시작좌표 근처에서 끝남.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (준비는 pour_move 와 같음)
#   ros2 run rokey full_process                 동작마다 Enter
#   ros2 run rokey full_process auto            처음에 Enter 한 번 -> 붓기, 뚜껑, 섞기 끝까지 자동 (깔때기 기다림 없음)
#                                               (뚜껑이 목표보다 높게 걸렸을 때의 확인 질문만 그대로 남음)
#   ros2 run rokey full_process part=lid,shake  고른 부분만 (pour, lid, shake 중에서, 순서는 항상 붓기->뚜껑->섞기)
# [중단] Ctrl+C : 그 자리에서 멈추고 종료. 다시 할 때는 part= 로 남은 부분만
# [기록] 부분별 기록(runs/steps, lid_*, shake_*)에 더해 full_runs.csv 에 통합 실행 1번당 1줄
# ============================================================
import datetime
import builtins
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from rokey import lid_close, pour_move, run_signal, shake_move
from rokey.pour_move import ROBOT_ID, RunLog, append_csv, r2, stop_robot

PARTS = {
    "pour": ("붓기 (A, B -> 빈 통)", "", pour_move.run, lambda log, res, err: log.finish(res, err, "통합 실행")),
    "lid": ("뚜껑 닫기", "lid_", lid_close.run, lambda log, res, err: lid_close.write_run(log, res, err, "통합 실행")),
    "shake": ("통 잡고 기울여 섞기", "shake_", shake_move.run,
              lambda log, res, err: shake_move.write_run(log, res, err, "통합 실행")),
}
ORDER = ["pour", "lid", "shake"]
STEP_ASK = "Enter 를 누르면 진행"   # 각 프로그램이 단계마다 묻는 말


def skip_step_asks():
    """auto: 각 프로그램(pour_move, lid_close, shake_move)은 그대로 두고, 단계 진행을 묻는 Enter 만 건너뜀.
    다른 질문(뚜껑이 걸렸을 때 확인 등)은 그대로 물어봄"""
    real_input = builtins.input

    def ask(prompt=""):
        if STEP_ASK in str(prompt):
            print(str(prompt).replace(f"  - {STEP_ASK}", ""), flush=True)
            return ""
        return real_input(prompt)

    builtins.input = ask
    return real_input


def main():
    args = sys.argv[1:]
    auto = "auto" in args
    chosen = ORDER
    for a in [a for a in args if a.startswith("part=")]:
        names = [n.strip() for n in a[5:].split(",") if n.strip()]
        if not names or any(n not in PARTS for n in names):
            sys.exit("쓰는 법: part=pour,lid,shake 중에서 고르기 (예: part=lid,shake)")
        chosen = [n for n in ORDER if n in names]

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("full_process", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    t0 = time.monotonic()
    run_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    done, times, result, error, code = [], {}, "오류", "", 1
    sig = None
    mode = ""
    if auto:
        print(f"자동 실행: {' -> '.join(PARTS[n][0] for n in chosen)}", flush=True)
        print("!! 로봇과 그리퍼가 끝까지 멈추지 않고 움직임. 비상정지 버튼에 손을 둘 것 !!", flush=True)
        try:
            input("Enter 를 누르면 시작 (Ctrl+C = 취소)")
        except (KeyboardInterrupt, EOFError):
            print("\n취소", flush=True)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        skip_step_asks()
    sig = run_signal.RunSignal("full_process").start()    # 통합 실행 전체를 한 번에 녹화 (/labter/run)
    try:
        for k, name in enumerate(chosen, 1):
            title, prefix, run, write = PARTS[name]
            print(f"\n========== [{k}/{len(chosen)}] {title} ==========", flush=True)
            log = RunLog(auto, prefix=prefix)
            res, err = "오류", ""
            try:
                run(node, auto, log)
                res = "완료"
            except (KeyboardInterrupt, EOFError):
                res, err = "중단", "Ctrl+C"
                raise
            except Exception as e:
                err = str(e)
                raise
            finally:
                log.end(res)
                mode = log.mode or mode
                times[name] = sum(r[2] for r in log.rows)
                try:
                    write(log, res, err)
                except OSError as e:
                    print(f"기록 실패: {e}", flush=True)
            done.append(name)
        code, result = 0, "완료"
        print("\n========== 모두 완료 ==========", flush=True)
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        sig.stop(result)      # 동작이 끝났으니 녹화도 끝 (메모 입력 시간은 빼기)
        note = ""
        if result == "완료" and not auto:
            try:
                note = input("메모 (예: 부은 양, 뚜껑 상태, 섞인 정도. 없으면 Enter): ").strip()
            except (KeyboardInterrupt, EOFError):
                pass
        left = [n for n in chosen if n not in done]
        row = {"실행ID": run_id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "로봇": mode,
               "auto": int(auto), "결과": result, "오류/중단 내용": error,
               "한 부분": ",".join(done), "못 한 부분": ",".join(left),
               "전체 시간(s)": r2(time.monotonic() - t0),
               "붓기 동작(s)": r2(times.get("pour")), "뚜껑 동작(s)": r2(times.get("lid")),
               "섞기 동작(s)": r2(times.get("shake")), "메모": note}
        try:
            append_csv("full_runs.csv", row)
            print(f"기록: full_runs.csv (전체 {row['전체 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        if left and result != "완료":
            print(f"다시 할 때: ros2 run rokey full_process part={','.join(left)}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
