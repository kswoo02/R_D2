# -*- coding: utf-8 -*-
# ============================================================
# full_process2: (시험용, 원본 full_process 는 그대로) 네 프로그램을 차례로 실행 (모두 격자 (3,1) 의 빈 통 하나를 다룸)
#   1) 열기   (labter lid_open) : 빈 통의 닫힌 뚜껑을 돌려 열고 놓는 곳(PLACE_X)에 내려놓기 -> 그리퍼 벌리기
#      (lid_open 1~14단계. 통 잡는 좌표만 비워서 부르므로 통은 잡지 않음. lid_open.py 는 고치지 않음)
#   2) 붓기   (pour_move, 경유점 -> 내려가서 J6 로 기울여 붓기) : A(0,0) 를 빈 통에 붓고 제자리에 놓기 -> B(1,0) 도 같게
#      -> 바로 뚜껑 닫기로 (깔때기 기다림 없음)
#   3) 닫기   (lid_close)  : 놓아 둔 뚜껑을 잡아 빈 통에 닫고 잠그기
#   4) 섞기   (shake_move) : 빈 통을 잡아 J6 으로 기울여 섞고 제자리에 놓기
# 각 부분은 원래 프로그램의 run() 을 그대로 부름 (동작, 경로 검사, 기록 모두 원래 코드 그대로).
# 열기는 labter 패키지를 쓰므로 터미널 2 에서 labter 도 source 할 것:
#   source ~/ws_cobot_pjt/R_D2/labter/install/setup.bash
# 각 부분은 시작좌표에서 시작해 시작좌표 근처에서 끝남.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (준비는 pour_move 와 같음)
#   ros2 run rokey full_process2                 동작마다 Enter
#   ros2 run rokey full_process2 auto            처음에 Enter 한 번 -> 열기, 붓기, 닫기, 섞기 끝까지 자동 (깔때기 기다림 없음)
#                                               (뚜껑이 목표보다 높게 걸렸을 때 등의 확인 질문만 그대로 남음)
#   ros2 run rokey full_process2 nonstop         Enter 없이 바로: 5초 세고 출발해 끝까지 (auto 와 같고 시작 Enter 만 없음)
#                                               (위의 확인 질문은 안전 때문에 그대로 남음)
#   ros2 run rokey full_process2 part=lid,shake  고른 부분만 (open, pour, lid, shake 중에서, 순서는 항상 열기->붓기->닫기->섞기)
# [중단] Ctrl+C : 그 자리에서 멈추고 종료. 다시 할 때는 part= 로 남은 부분만
# [기록] 부분별 기록(runs/steps, lid_*, shake_*)에 더해 full_runs.csv 에 통합 실행 1번당 1줄
#        (열기는 단계별 csv 가 없고, full_runs.csv 의 "한 부분" 에 open 으로만 남음)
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

def open_lid(node, auto, log):
    """labter 의 lid_open 을 고치지 않고 그대로 부름 (1번 뚜껑 = 격자 (3,1) 빈 통).
    통 잡는 좌표(BODIES)만 비워서, 뚜껑을 열어 놓는 곳에 내려놓고 그리퍼를 벌리는 데(1~14단계)까지만 함"""
    try:
        from labter import lid_open
    except ImportError:
        raise RuntimeError("labter 패키지를 못 찾음: source ~/ws_cobot_pjt/R_D2/labter/install/setup.bash")
    lid_open.BODIES = {}
    run_signal.phase("open 뚜껑 열고 내려놓기")    # lid_open 은 자기 단계 신호를 내지 않음
    lid_open.run(node, 1, auto, None, 1.0, None)


PARTS = {
    "open": ("뚜껑 열고 내려놓기 (빈 통)", "open_", open_lid, lambda log, res, err: None),
    "pour": ("붓기 (A, B -> 빈 통)", "", pour_move.run, lambda log, res, err: log.finish(res, err, "통합 실행")),
    "lid": ("뚜껑 닫기", "lid_", lid_close.run, lambda log, res, err: lid_close.write_run(log, res, err, "통합 실행")),
    "shake": ("통 잡고 기울여 섞기", "shake_", shake_move.run,
              lambda log, res, err: shake_move.write_run(log, res, err, "통합 실행")),
}
ORDER = ["open", "pour", "lid", "shake"]
NONSTOP_WAIT = 5      # nonstop: 출발 전에 세는 초 (이때 Ctrl+C 로 취소)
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
    nonstop = "nonstop" in args      # 시작 Enter 도 없이 5초 세고 출발
    auto = "auto" in args or nonstop
    chosen = ORDER
    for a in [a for a in args if a.startswith("part=")]:
        names = [n.strip() for n in a[5:].split(",") if n.strip()]
        if not names or any(n not in PARTS for n in names):
            sys.exit("쓰는 법: part=open,pour,lid,shake 중에서 고르기 (예: part=lid,shake)")
        chosen = [n for n in ORDER if n in names]

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("full_process2", namespace=ROBOT_ID)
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
            if nonstop:
                for n in range(NONSTOP_WAIT, 0, -1):
                    print(f"{n}초 뒤 출발 (Ctrl+C = 취소)", flush=True)
                    time.sleep(1.0)
            else:
                input("Enter 를 누르면 시작 (Ctrl+C = 취소)")
        except (KeyboardInterrupt, EOFError):
            print("\n취소", flush=True)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        skip_step_asks()
    sig = run_signal.RunSignal("full_process2").start()    # 통합 실행 전체를 한 번에 녹화 (/labter/run)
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
            print(f"다시 할 때: ros2 run rokey full_process2 part={','.join(left)}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
