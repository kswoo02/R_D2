# ============================================================
# slot_move: 시작좌표 -> 1번 자리에서 잡기 -> 4번 자리에 넣기 -> 시작좌표
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [준비] 터미널 1 (key_move 는 Q 로 끄고 할 것)
#   unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
#   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
#   source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
#   sodreal        (가상 로봇은 sodvir, 이때 그리퍼는 움직이지 않음)
#
# [실행] 터미널 2 (위의 unset, export, source 세 줄을 먼저 입력)
#   ros2 run labter slot_move         동작마다 Enter 를 눌러야 진행 (처음에는 이걸로)
#   ros2 run labter slot_move auto    처음에 Enter 한 번만 누르고 끝까지 진행
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 물건은 놓지 않음)
#
# [자리]  위에서 본 그림. 그리퍼는 +X 쪽을 보고, 자리는 -Y 쪽으로 15cm 간격
#   1번 Y +221.4 | 2번 Y +71.4 | 3번 Y -78.6 | 4번 Y -228.6
# ============================================================
import socket
import struct
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labter.run_log import Log, phase

ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"
DR_init.__dsr__id, DR_init.__dsr__model = ROBOT_ID, ROBOT_MODEL
TOOL, TCP = "Tool Weight", "GripperDA_v1"

# --- 좌표 (key_move 에서 딴 값) ---
START_J = [0.00, 0.01, 90.01, 0.00, 90.00, 0.00]
PICK_X = [717.55, 221.38, 104.70, 178.07, -90.82, -89.55]
PICK_J = [29.79, 43.12, 108.75, 35.43, -65.73, 74.41]

# --- 바꿔 쓰는 값 (mm) ---
SLOT = 4               # 넣을 자리 번호 (1번 = 잡는 자리)
PITCH = -150.0         # 자리 간격. -Y 쪽이라 음수 (반대쪽이면 150.0)
BACK = 100.0           # -X 로 빼는 거리
LIFT = 210.0           # 잡은 자리에서 바로 드는 높이. 이 높이로 빼고, 옮기고, 넣은 뒤 내려놓음
TURN_X, TURN_Z = 250.0, 200.0   # 그리퍼 방향을 돌리는 곳: 자리에서 이만큼 뒤, 이만큼 위 (선반과 떨어진 곳)
OPEN_WIDTH = 110.0     # 잡기 전에 벌리는 폭 (110 = RG2 최대)
RELEASE_GAP = 10.0     # 놓을 때 잡은 폭보다 더 벌리는 양
GRIP_FORCE, OPEN_FORCE = 20.0, 10.0   # N
VEL_J, ACC_J = 20, 20  # 관절 이동 (deg/s)
FAST, SLOW = 80, 30    # 직선 이동 (mm/s). SLOW 는 자리에 넣고 뺄 때

RG_IP, RG_PORT, RG_UNIT = "192.168.1.1", 502, 65


class Gripper:
    BUSY, GRIPPED, LATCHED = 0x01, 0x02, 0x7C

    def ask(self, pdu):
        with socket.create_connection((RG_IP, RG_PORT), timeout=1.0) as s:
            s.settimeout(1.0)
            s.sendall(struct.pack(">HHHB", 1, 0, len(pdu) + 1, RG_UNIT) + pdu)
            head = self.recv(s, 8)
            if head[7] & 0x80:
                raise RuntimeError("그리퍼가 요청을 거부함")
            return self.recv(s, struct.unpack(">H", head[4:6])[0] - 2)

    @staticmethod
    def recv(s, n):
        data = b""
        while len(data) < n:
            part = s.recv(n - len(data))
            if not part:
                raise OSError("그리퍼 연결이 끊김")
            data += part
        return data

    def read(self, address):
        return struct.unpack(">H", self.ask(struct.pack(">BHH", 3, address, 1))[1:3])[0]

    def width(self):
        return self.read(275) / 10.0

    def status(self):
        st = self.read(268)
        if st & self.LATCHED:
            raise RuntimeError("그리퍼 안전장치가 잠김: 그리퍼 전원을 껐다 켜야 함")
        return st

    def move(self, width, force):
        """폭(mm)까지 움직이고 멈출 때까지 기다림. 무언가를 잡았으면 True"""
        if self.status() & self.BUSY:
            raise RuntimeError("그리퍼가 이미 움직이는 중")
        self.ask(struct.pack(">BHHBHHH", 16, 0, 3, 6, int(round(force * 10)), int(round(width * 10)), 16))
        t0 = time.monotonic()
        try:
            while True:
                time.sleep(0.1)
                st = self.status()
                if not st & self.BUSY and time.monotonic() - t0 > 0.3:
                    return bool(st & self.GRIPPED)
                if time.monotonic() - t0 > 6.0:
                    raise RuntimeError("그리퍼가 멈추지 않음")
        except BaseException:
            self.ask(struct.pack(">BHH", 6, 2, 8))   # 정지
            raise


def at(dx=0.0, dy=0.0, dz=0.0):
    """1번 좌표에서 dx, dy, dz 만큼 옮긴 좌표 (자세는 그대로)"""
    return [PICK_X[0] + dx, PICK_X[1] + dy, PICK_X[2] + dz] + PICK_X[3:]


def run(node, auto):
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_state, dr._ros2_set_current_tool, dr._ros2_set_current_tcp,
              dr._ros2_movej, dr._ros2_movel, dr._ros2_ikin, dr._ros2_check_motion):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    if dr.get_robot_state() != 1:
        raise RuntimeError("로봇이 대기 상태가 아님: 펜던트 확인")
    real = dr.get_robot_system() == 0

    # 툴/TCP 는 수동 모드(0)에서만 설정됨
    dr.set_robot_mode(0)
    ok = dr.set_tool(TOOL) == 0
    ok = dr.set_tcp(TCP) == 0 and ok
    ok = dr.set_robot_mode(1) == 0 and ok
    if not ok:
        raise RuntimeError("툴/TCP/자동 모드 설정 실패")

    # 관절값과 좌표가 서로 맞는지 확인 (TCP 가 다르면 여기서 걸림)
    f = dr.fkin(posj(PICK_J), dr.DR_BASE)
    gap = max(abs(f[i] - PICK_X[i]) for i in range(3))
    if gap > 2.0:
        raise RuntimeError(f"1번 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")

    dy = (SLOT - 1) * PITCH
    if SLOT < 2 or abs(PICK_X[1] + dy) > 400:
        raise RuntimeError(f"SLOT={SLOT} 은 쓸 수 없음")

    # 1번 자리에서 뒤로 TURN_X, 위로 TURN_Z 인 곳까지는 관절 이동. 1번 좌표와 같은 팔 모양으로 감
    sol = dr.get_solution_space(posj(PICK_J))
    q = [float(v) for v in dr.ikin(posx(at(-TURN_X, 0, TURN_Z)), int(sol), dr.DR_BASE)]
    q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, PICK_J)]
    if max(abs(v - p) for v, p in zip(q, PICK_J)) > 90:
        raise RuntimeError(f"1번 자리 앞의 관절값이 이상함: {q}")

    def finish(what):
        # 비동기로 보내고 끝나기를 기다림: 그래야 Ctrl+C 의 정지 명령이 바로 먹음
        time.sleep(0.2)
        while dr.check_motion() != 0:
            time.sleep(0.05)
        time.sleep(0.3)
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")

    def joint(target):
        if dr.amovej(posj(target), vel=VEL_J, acc=ACC_J) != 0:
            raise RuntimeError("관절 이동 실패")
        finish("관절 이동")
        now = [float(v) for v in dr.get_current_posj()]
        if max(abs(a - b) for a, b in zip(now, target)) > 0.5:
            raise RuntimeError("목표 관절값에 도착하지 못함")

    def line(target, vel):
        if dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE) != 0:
            raise RuntimeError("직선 이동 실패")
        finish("직선 이동")
        now = dr.get_current_posx(dr.DR_BASE)[0]
        if max(abs(now[i] - target[i]) for i in range(3)) > 1.0:
            raise RuntimeError("목표 좌표에 도착하지 못함")

    rg, held = Gripper(), [0.0]

    def open_first():
        if real:
            # 최대 폭 근처에서 끝에 닿는 것은 정상, 훨씬 덜 벌어졌을 때만 오류
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다(오므라들다) 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm")

    def grip():
        if real:
            if not rg.move(0.0, GRIP_FORCE):
                raise RuntimeError("물건을 잡지 못함")
            held[0] = rg.width()
            print(f"   잡음: 폭 {held[0]:.1f} mm")

    def release():
        if real:
            rg.move(min(110.0, held[0] + RELEASE_GAP), OPEN_FORCE)
            print(f"   놓음: 폭 {rg.width():.1f} mm")

    steps = [
        ("시작좌표로 이동", lambda: joint(START_J)),
        (f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first),
        ("1번 자리 뒤 위쪽에서 그리퍼 방향 돌리기", lambda: joint(q)),
        ("1번 자리 앞으로 다가가기", lambda: line(at(-BACK), FAST)),
        ("1번 자리로 들어가기 (+X)", lambda: line(at(), SLOW)),
        ("잡기", grip),
        (f"그 자리에서 {LIFT:g} mm 들기", lambda: line(at(0, 0, LIFT), SLOW)),
        (f"든 채로 {BACK:g} mm 빼기 (-X)", lambda: line(at(-BACK, 0, LIFT), SLOW)),
        (f"{SLOT}번 자리 앞으로 옆 이동", lambda: line(at(-BACK, dy, LIFT), FAST)),
        (f"든 채로 {SLOT}번 자리 위로 가기 (+X)", lambda: line(at(0, dy, LIFT), SLOW)),
        (f"그 자리에서 {LIFT:g} mm 내려놓기", lambda: line(at(0, dy, 0), SLOW)),
        ("그리퍼 놓기", release),
        (f"빈손으로 {BACK:g} mm 빠지기 (-X)", lambda: line(at(-BACK, dy, 0), SLOW)),
        ("위로 올리기", lambda: line(at(-BACK, dy, LIFT), FAST)),
        ("1번 자리 앞으로 옆 이동", lambda: line(at(-BACK, 0, LIFT), FAST)),
        ("뒤 위쪽으로 물러나기", lambda: line(at(-TURN_X, 0, TURN_Z), FAST)),
        ("시작좌표로 복귀", lambda: joint(START_J)),
    ]
    print(f"\n{'실제 로봇' if real else '가상 로봇 (그리퍼는 안 움직임)'} | "
          f"1번 Y {PICK_X[1]:.1f} -> {SLOT}번 Y {PICK_X[1] + dy:.1f} | Ctrl+C = 멈춤")
    for i, (name, action) in enumerate(steps, 1):
        if not auto or i == 1:
            input(f"[{i}/{len(steps)}] {name}  - Enter 를 누르면 진행")
        else:
            print(f"[{i}/{len(steps)}] {name}", flush=True)
        phase(f"{i}/{len(steps)} {name}")      # 관절값 기록의 줄마다 붙음 (Enter 를 누른 뒤, 동작 직전)
        action()
    phase("")
    print("완료", flush=True)


def stop_robot(node):
    from dsr_msgs2.srv import MoveStop
    cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if cli.wait_for_service(timeout_sec=1.0):
        fut = cli.call_async(MoveStop.Request(stop_mode=1))   # 1 = 급정지
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if fut.done() and fut.result().success:
            print("로봇 정지함", flush=True)
            return
    print("!! 정지를 확인하지 못함: 비상정지 버튼을 누르세요 !!", flush=True)


def main():
    log, result = Log("slot_move"), "오류"
    # Ctrl+C 때 통신이 먼저 끊기면 정지 명령을 못 보내므로, 신호 처리를 직접 함
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("slot_move", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    code = 1
    try:
        run(node, "auto" in sys.argv[1:])
        code, result = 0, "완료"
    except (KeyboardInterrupt, EOFError):
        result = "중단"
        print("\n중단", flush=True)
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        log.error(e)
        stop_robot(node)
    finally:
        log.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
