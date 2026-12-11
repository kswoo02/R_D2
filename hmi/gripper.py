"""RG2 그리퍼 읽기 전용 모니터.

Compute Box 에 Modbus TCP 로 접속해 상태와 폭만 읽는다 (함수 코드 3 = 읽기). 쓰기 명령은 어디에도 없다.
1초에 한 번, 짧게 접속했다가 끊는다. labter 의 key_move/lid_open 이 쓰는 주소와 같다.
"""
import socket
import struct

from PyQt5.QtCore import QObject, QTimer, pyqtSignal, pyqtSlot

from config import RG_IP, RG_PORT, RG_UNIT, RG_POLL_MS

STATUS_ADDR, WIDTH_ADDR = 268, 275
BUSY, GRIPPED = 0x01, 0x02


def _recv(s, n):
    data = b""
    while len(data) < n:
        part = s.recv(n - len(data))
        if not part:
            raise OSError("연결이 끊김")
        data += part
    return data


def _read_regs(s, tid, address):
    pdu = struct.pack(">BHH", 3, address, 1)                       # 3 = 읽기
    s.sendall(struct.pack(">HHHB", tid, 0, len(pdu) + 1, RG_UNIT) + pdu)
    head = _recv(s, 8)
    if head[7] & 0x80:
        raise RuntimeError(f"그리퍼가 요청을 거부함 (코드 {_recv(s, 1)[0]})")
    body = _recv(s, struct.unpack(">H", head[4:6])[0] - 2)
    return struct.unpack(">H", body[1:3])[0]


class GripperReader(QObject):
    reading = pyqtSignal(dict)        # {ok, width(mm), busy, gripped, error}

    def __init__(self):
        super().__init__()
        self._timer = None

    @pyqtSlot()
    def start(self):
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll)
        self._timer.start(RG_POLL_MS)
        self._poll()

    @pyqtSlot()
    def stop(self):
        if self._timer:
            self._timer.stop()

    def _poll(self):
        try:
            with socket.create_connection((RG_IP, RG_PORT), timeout=0.5) as s:
                s.settimeout(0.5)
                status = _read_regs(s, 1, STATUS_ADDR)
                width = _read_regs(s, 2, WIDTH_ADDR) / 10.0
            self.reading.emit({"ok": True, "width": width, "busy": bool(status & BUSY),
                               "gripped": bool(status & GRIPPED), "error": None})
        except Exception as e:                                      # 접속 실패, 시간 초과 등
            self.reading.emit({"ok": False, "width": None, "busy": False, "gripped": False,
                               "error": f"{type(e).__name__}: {e}"})
