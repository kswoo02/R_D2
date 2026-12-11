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


class TimeSeriesPlot(QWidget):
    """시간축 선 그래프 하나로 실시간과 과거 기록을 모두 그린다. 눈금과 축이 있는 평면형.

    실시간: push(값, 계열=0) 로 쌓는다. 가로는 최근 maxlen 개(0.2초 x 150 = 30초), "30초 전 ~ 지금".
    과거:   set_series(시각들, 계열들, 이름들, 표식들) 로 한 번에 넣는다. 가로는 시작부터 걸린 시간(초).
            표식 = [(시각, 글자)] 는 단계·알람이 바뀐 곳에 점선과 글자를 그린다.
    ymin/ymax 를 주면 세로 범위를 고정하고, None 이면 데이터에 맞춰 자동으로 잡는다.
    """
    COLORS = [INK, "#D63A3F", "#0B8A5F", "#E08A00", "#7A3FD1", "#1F56E0"]

    def __init__(self, title="", unit="", maxlen=150, ymin=None, ymax=None, decimals=1, names=(), empty_text=""):
        super().__init__()
        self.title, self.unit, self.ymin, self.ymax = title, unit, ymin, ymax
        self.decimals, self.maxlen, self.names, self.empty_text = decimals, maxlen, list(names), empty_text
        self.live = [deque(maxlen=maxlen)]
        self.t, self.series, self.markers, self.static = [], [], [], False
        self.setMinimumHeight(150)

    # ---- 넣기 ----
    def push(self, v, series=0):
        self.static = False
        while len(self.live) <= series:
            self.live.append(deque(maxlen=self.maxlen))
        self.live[series].append(v)
        self.update()

    def set_series(self, t, series, names=(), markers=()):
        self.static = True
        self.t, self.series, self.names, self.markers = list(t), [list(s) for s in series], list(names), list(markers)
        self.update()

    def clear(self):
        self.live = [deque(maxlen=self.maxlen)]
        self.t, self.series, self.markers, self.static = [], [], [], False
        self.update()

    # ---- 그리기 ----
    def _data(self):
        return self.series if self.static else [list(d) for d in self.live]

    def _range(self, data):
        if self.ymin is not None and self.ymax is not None:
            return self.ymin, self.ymax
        vals = [v for s in data for v in s]
        if not vals:
            return 0.0, 1.0
        lo, hi = min(vals), max(vals)
        pad = max((hi - lo) * 0.08, 1.0)
        return (lo - pad if self.ymin is None else self.ymin), (hi + pad if self.ymax is None else self.ymax)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(QPen(QColor(RULE), 1)); p.setBrush(QColor(PAPER))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 3, 3)

        data = self._data()
        n = max((len(s) for s in data), default=0)
        if n < 2 and self.static:
            p.setPen(QColor(MUTED)); p.setFont(QFont("Noto Sans CJK KR", 12))
            p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter, self.empty_text)
            return

        f = QFont("Noto Sans CJK KR", 11); f.setBold(True)
        p.setFont(f); p.setPen(QColor(INK))
        p.drawText(18, 30, self.title)
        title_w = p.fontMetrics().horizontalAdvance(self.title) if self.title else 0
        if len(data) == 1 and data[0] and not self.static:        # 실시간 한 줄: 지금 값을 크게
            fv = QFont("DejaVu Sans Mono", 15); fv.setBold(True)
            p.setFont(fv)
            p.drawText(QRectF(0, 10, w - 20, 28), Qt.AlignRight | Qt.AlignVCenter, f"{data[0][-1]:.{self.decimals}f} {self.unit}")
        if len(self.names) > 1:                                     # 여러 줄: 범례
            p.setFont(QFont("Noto Sans CJK KR", 9, QFont.Bold))
            x = 18 + title_w + (20 if title_w else 0)
            for i, nm in enumerate(self.names):
                c = self.COLORS[i % len(self.COLORS)]
                p.setPen(QPen(QColor(c), 3)); p.drawLine(QPointF(x, 25), QPointF(x + 16, 25))
                p.setPen(QColor(INK)); p.drawText(QPointF(x + 21, 29), nm)
                x += 64

        left, right, top, bot = 58, w - 20, 50, h - 30
        ymin, ymax = self._range(data)
        span = (ymax - ymin) or 1
        p.setFont(QFont("DejaVu Sans Mono", 8))
        for i in range(5):
            frac = i / 4
            y = bot - (bot - top) * frac
            p.setPen(QPen(QColor("#DCE4F4"), 1)); p.drawLine(QPointF(left, y), QPointF(right, y))
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(4, y - 8, left - 12, 16), Qt.AlignRight | Qt.AlignVCenter, f"{ymin + span * frac:g}" if self.ymin is not None else f"{ymin + span * frac:.0f}")
        p.setPen(QPen(QColor(INK), 1))
        p.drawLine(QPointF(left, top), QPointF(left, bot)); p.drawLine(QPointF(left, bot), QPointF(right, bot))

        if self.static:
            t0 = self.t[0]; span_t = max(self.t[-1] - t0, 1e-6)
            X = lambda t: left + (t - t0) / span_t * (right - left)
            p.setPen(QColor(MUTED))
            for i in range(5):
                tt = span_t * i / 4
                p.drawText(QRectF(X(t0 + tt) - 30, bot + 6, 60, 16), Qt.AlignCenter, f"{tt:.1f}s")
            p.setFont(QFont("Noto Sans CJK KR", 8))
            for mt, text in self.markers:
                x = X(mt)
                p.setPen(QPen(QColor("#9AA8C8"), 1, Qt.DashLine)); p.drawLine(QPointF(x, top), QPointF(x, bot))
                p.setPen(QColor(MUTED)); p.drawText(QPointF(x + 3, top + 10), text)
            xs = lambda s: [QPointF(X(t), bot - (min(max(v, ymin), ymax) - ymin) / span * (bot - top)) for t, v in zip(self.t, s)]
        else:
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(left, bot + 5, 80, 16), Qt.AlignLeft | Qt.AlignVCenter, "30초 전")
            p.drawText(QRectF(right - 80, bot + 5, 80, 16), Qt.AlignRight | Qt.AlignVCenter, "지금")
            step = (right - left) / (self.maxlen - 1)
            def xs(s):
                x0 = right - (len(s) - 1) * step
                return [QPointF(x0 + i * step, bot - (min(max(v, ymin), ymax) - ymin) / span * (bot - top)) for i, v in enumerate(s)]

        for i, s in enumerate(data):
            if len(s) < 2:
                continue
            pts = xs(s)
            path = QPainterPath(pts[0])
            for pt in pts[1:]:
                path.lineTo(pt)
            c = QColor(self.COLORS[i % len(self.COLORS)])
            p.setPen(QPen(c, 1.8 if len(data) == 1 else 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)); p.setBrush(Qt.NoBrush)
            p.drawPath(path)
            if not self.static and len(data) == 1:
                p.setPen(Qt.NoPen); p.setBrush(c); p.drawRect(QRectF(pts[-1].x() - 3.5, pts[-1].y() - 3.5, 7, 7))


TrendPlot = TimeSeriesPlot      # 예전 이름(실시간 그래프). main.py 는 그대로 쓴다
