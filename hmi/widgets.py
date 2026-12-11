"""화면에서 직접 그리는 위젯: 관절 현황, 추이 그래프, 상태 표시등."""
from collections import deque

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QWidget

from config import JOINT_LIMITS
from theme import INK, MUTED, PAPER, RED, RULE

OFF = "#9AA6C0"


class Led(QWidget):
    """연결/정상 상태를 색 점으로 보여 준다. 색은 호출하는 쪽이 정한다."""

    def __init__(self, color=OFF):
        super().__init__()
        self._color = QColor(color)
        self.setFixedSize(16, 16)

    def set_color(self, color):
        self._color = QColor(color)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen); p.setBrush(self._color)
        p.drawEllipse(QRectF(2, 2, 12, 12))


class JointPanel(QWidget):
    """관절 6개의 현재각을 가동 범위 위에 표시. 0도가 가운데이고, 범위 끝에 가까우면 붉은색."""

    def __init__(self):
        super().__init__()
        self.values = None
        self.stale = False
        self.setMinimumHeight(6 * 60 + 20)

    def set_values(self, v):
        self.values = v
        self.update()

    def set_stale(self, stale):
        self.stale = stale
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(QPen(QColor(RULE), 1)); p.setBrush(QColor(PAPER))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 3, 3)

        pad = 10
        rh = (h - 2 * pad) / 6
        x0, x1 = 78, w - 150
        mid = (x0 + x1) / 2
        f_name = QFont("Noto Sans CJK KR", 11); f_name.setBold(True)
        f_val = QFont("DejaVu Sans Mono", 15); f_val.setBold(True)
        f_tick = QFont("DejaVu Sans Mono", 8)
        ink = QColor(OFF if self.stale else INK)

        for i in range(6):
            top = pad + i * rh
            cy = top + rh * 0.42
            if i:
                p.setPen(QPen(QColor("#D3DCF0"), 1))
                p.drawLine(QPointF(18, top), QPointF(w - 18, top))
            p.setFont(f_name); p.setPen(ink)
            p.drawText(QRectF(22, cy - 12, 50, 24), Qt.AlignLeft | Qt.AlignVCenter, f"J{i + 1}")

            p.setPen(Qt.NoPen); p.setBrush(QColor("#DCE4F4"))
            p.drawRoundedRect(QRectF(x0, cy - 5, x1 - x0, 10), 2, 2)

            lim = JOINT_LIMITS[i]
            if self.values is not None:
                v = self.values[i]
                frac = max(-1.0, min(1.0, v / lim))
                vx = mid + frac * (x1 - x0) / 2
                col = QColor(OFF if self.stale else (RED if abs(v) >= 0.9 * lim else INK))
                p.setBrush(col)
                p.drawRect(QRectF(min(mid, vx), cy - 5, abs(vx - mid), 10))
                p.drawRect(QRectF(vx - 2, cy - 11, 4, 22))
                p.setFont(f_val); p.setPen(col)
                p.drawText(QRectF(x1 + 10, cy - 14, 130, 28), Qt.AlignRight | Qt.AlignVCenter, f"{v:+7.1f}°")
            else:
                p.setFont(f_val); p.setPen(QColor(OFF))
                p.drawText(QRectF(x1 + 10, cy - 14, 130, 28), Qt.AlignRight | Qt.AlignVCenter, "--")

            p.setPen(QPen(QColor(INK), 1))
            p.drawLine(QPointF(mid, cy - 9), QPointF(mid, cy + 9))
            p.setFont(f_tick); p.setPen(QColor(MUTED))
            ty = cy + 12
            p.drawText(QRectF(x0 - 20, ty, 60, 14), Qt.AlignLeft, f"-{lim}")
            p.drawText(QRectF(mid - 30, ty, 60, 14), Qt.AlignHCenter, "0")
            p.drawText(QRectF(x1 - 40, ty, 60, 14), Qt.AlignRight, f"+{lim}")


class TrendPlot(QWidget):
    """실시간 선 그래프. 눈금과 축이 있는 평면형이고, 최근 30초(0.2초 x 150개)를 보여 준다."""

    def __init__(self, title, unit="", maxlen=150, ymin=0.0, ymax=1.0, decimals=1):
        super().__init__()
        self.title, self.unit, self.ymin, self.ymax = title, unit, ymin, ymax
        self.decimals = decimals
        self.data = deque(maxlen=maxlen)
        self.setMinimumHeight(150)

    def push(self, v):
        self.data.append(v)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(QPen(QColor(RULE), 1)); p.setBrush(QColor(PAPER))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 3, 3)

        f = QFont("Noto Sans CJK KR", 11); f.setBold(True)
        p.setFont(f); p.setPen(QColor(INK))
        p.drawText(18, 30, self.title)
        if self.data:
            fv = QFont("DejaVu Sans Mono", 15); fv.setBold(True)
            p.setFont(fv)
            p.drawText(QRectF(0, 10, w - 20, 28), Qt.AlignRight | Qt.AlignVCenter,
                       f"{self.data[-1]:.{self.decimals}f} {self.unit}")

        left, right, top, bot = 58, w - 20, 50, h - 30
        p.setFont(QFont("DejaVu Sans Mono", 8))
        span = (self.ymax - self.ymin) or 1
        for i in range(5):
            frac = i / 4
            y = bot - (bot - top) * frac
            p.setPen(QPen(QColor("#DCE4F4"), 1))
            p.drawLine(QPointF(left, y), QPointF(right, y))
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(4, y - 8, left - 12, 16), Qt.AlignRight | Qt.AlignVCenter,
                       f"{self.ymin + span * frac:g}")
        p.setPen(QPen(QColor(INK), 1))
        p.drawLine(QPointF(left, top), QPointF(left, bot))
        p.drawLine(QPointF(left, bot), QPointF(right, bot))
        p.setPen(QColor(MUTED))
        p.drawText(QRectF(left, bot + 5, 80, 16), Qt.AlignLeft | Qt.AlignVCenter, "30초 전")
        p.drawText(QRectF(right - 80, bot + 5, 80, 16), Qt.AlignRight | Qt.AlignVCenter, "지금")

        if len(self.data) < 2:
            return
        n = len(self.data)
        step = (right - left) / (self.data.maxlen - 1)
        x0 = right - (n - 1) * step
        pts = [QPointF(x0 + i * step,
                       bot - (min(max(v, self.ymin), self.ymax) - self.ymin) / span * (bot - top))
               for i, v in enumerate(self.data)]
        path = QPainterPath(pts[0])
        for pt in pts[1:]:
            path.lineTo(pt)
        p.setPen(QPen(QColor(INK), 1.8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        p.drawPath(path)
        p.setPen(Qt.NoPen); p.setBrush(QColor(INK))
        p.drawRect(QRectF(pts[-1].x() - 3.5, pts[-1].y() - 3.5, 7, 7))
