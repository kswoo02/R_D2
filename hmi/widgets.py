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
        self.bands, self.highlight, self.hidden, self._legend_rects, self.span = [], None, set(), [], None
        self.setMinimumHeight(150)

    # ---- 넣기 ----
    def push(self, v, series=0):
        self.static = False
        while len(self.live) <= series:
            self.live.append(deque(maxlen=self.maxlen))
        self.live[series].append(v)
        self.update()

    def set_series(self, t, series, names=(), markers=(), bands=(), span=None):
        """bands = [(시작초, 끝초, 짧은 글자)]: 구간마다 배경 띠를 번갈아 칠하고 위에 글자를 적는다 (시간은 기록 시작부터 센 초)."""
        self.static = True
        self.t, self.series, self.names, self.markers = list(t), [list(s) for s in series], list(names), list(markers)
        self.bands, self.highlight, self.hidden = list(bands), None, set()
        self.span = span                      # (시작, 끝) 시각. 값이 듬성듬성한 계열도 같은 가로축에 맞추려고 준다
        self.update()

    def set_highlight(self, t0_t1):
        """(시작초, 끝초) 구간을 강조한다. None 이면 해제."""
        self.highlight = t0_t1
        self.update()

    def mousePressEvent(self, e):
        if self.static:                                   # 범례를 누르면 그 관절을 켜고 끈다
            for rect, i in self._legend_rects:
                if rect.contains(e.pos()):
                    self.hidden ^= {i}
                    self.update()
                    return
        super().mousePressEvent(e)

    def clear(self):
        self.live = [deque(maxlen=self.maxlen)]
        self.t, self.series, self.markers, self.static = [], [], [], False
        self.bands, self.highlight, self.hidden = [], None, set()
        self.update()

    # ---- 그리기 ----
    def _data(self):
        return self.series if self.static else [list(d) for d in self.live]

    def _visible(self, data):
        return [s for i, s in enumerate(data) if i not in self.hidden] if self.static else data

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
            self._legend_rects = []
            for i, nm in enumerate(self.names):
                c = self.COLORS[i % len(self.COLORS)]
                off = self.static and i in self.hidden
                p.setPen(QPen(QColor("#C3CBDD" if off else c), 3)); p.drawLine(QPointF(x, 25), QPointF(x + 16, 25))
                p.setPen(QColor("#9AA6C0" if off else INK)); p.drawText(QPointF(x + 21, 29), nm)
                tw = p.fontMetrics().horizontalAdvance(nm)
                self._legend_rects.append((QRectF(x - 4, 12, 25 + tw, 24), i))
                x += 21 + tw + 18                                   # 이름 길이에 맞춰 간격을 둔다 (실행 겹쳐 보기의 긴 이름용)

        left, right, top, bot = 58, w - 20, 50, h - 30
        ymin, ymax = self._range(self._visible(data))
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
            t0, t_end = self.span or (self.t[0], self.t[-1]); span_t = max(t_end - t0, 1e-6)
            X = lambda t: left + (t - t0) / span_t * (right - left)
            p.setPen(QColor(MUTED))
            for i in range(5):
                tt = span_t * i / 4
                p.drawText(QRectF(X(t0 + tt) - 30, bot + 6, 60, 16), Qt.AlignCenter, f"{tt:.1f}s")
            p.setFont(QFont("Noto Sans CJK KR", 8))
            for k, (b0, b1, text) in enumerate(self.bands):
                x0, x1 = X(t0 + b0), X(t0 + b1)
                hl = self.highlight is not None and abs(self.highlight[0] - b0) < 1e-6
                if hl:
                    p.fillRect(QRectF(x0, top, max(x1 - x0, 1), bot - top), QColor("#FFE9A8"))
                elif k % 2 == 0:
                    p.fillRect(QRectF(x0, top, max(x1 - x0, 1), bot - top), QColor("#F1F4FB"))
                if x1 - x0 >= 14:
                    p.setPen(QColor(INK if hl else MUTED)); p.drawText(QRectF(x0, top + 1, x1 - x0, 14), Qt.AlignCenter, text)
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
            if len(s) < 2 or (self.static and i in self.hidden):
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


class BarChart(QWidget):
    """회차별 막대 그래프. set_data(이름들, 값들, 색들, 제목, 단위, 범례=[(글자, 색)]). 값이 None 이면 빈 칸."""

    def __init__(self):
        super().__init__()
        self.labels, self.values, self.colors, self.title, self.unit, self.legend = [], [], [], "", "", []
        self.setMinimumHeight(170)

    def set_data(self, labels, values, colors, title, unit="", legend=()):
        self.labels, self.values, self.colors = list(labels), list(values), list(colors)
        self.title, self.unit, self.legend = title, unit, list(legend)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(QPen(QColor(RULE), 1)); p.setBrush(QColor(PAPER))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 3, 3)
        f = QFont("Noto Sans CJK KR", 11); f.setBold(True)
        p.setFont(f); p.setPen(QColor(INK)); p.drawText(18, 28, f"{self.title}" + (f" ({self.unit})" if self.unit else ""))
        x = 18 + p.fontMetrics().horizontalAdvance(self.title + (f" ({self.unit})" if self.unit else "")) + 24
        p.setFont(QFont("Noto Sans CJK KR", 9, QFont.Bold))
        for text, col in self.legend:
            p.setPen(Qt.NoPen); p.setBrush(QColor(col)); p.drawRect(QRectF(x, 19, 10, 10))
            p.setPen(QColor(INK)); p.drawText(QPointF(x + 15, 28), text); x += 22 + p.fontMetrics().horizontalAdvance(text) + 16
        vals = [v for v in self.values if v is not None]
        if not vals:
            p.setPen(QColor(MUTED)); p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter, "값이 없습니다"); return
        top, bot, left, right = 44, h - 34, 18, w - 18
        vmax = max(vals) * 1.12 or 1.0
        n = len(self.values); slot = (right - left) / max(n, 1); bw = min(slot * 0.62, 46)
        p.setPen(QPen(QColor("#DCE4F4"), 1)); p.drawLine(QPointF(left, bot), QPointF(right, bot))
        for i, (lab, v) in enumerate(zip(self.labels, self.values)):
            cx = left + slot * (i + 0.5)
            p.setFont(QFont("DejaVu Sans Mono", 8)); p.setPen(QColor(MUTED))
            p.drawText(QRectF(cx - slot / 2, bot + 4, slot, 16), Qt.AlignCenter, lab)
            if v is None:
                continue
            bh = (bot - top) * v / vmax
            p.setPen(Qt.NoPen); p.setBrush(QColor(self.colors[i % len(self.colors)] if self.colors else INK))
            p.drawRect(QRectF(cx - bw / 2, bot - bh, bw, bh))
            p.setPen(QColor(INK)); p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
            p.drawText(QRectF(cx - slot / 2, bot - bh - 18, slot, 16), Qt.AlignCenter, f"{v:.0f}")


TrendPlot = TimeSeriesPlot      # 예전 이름(실시간 그래프). main.py 는 그대로 쓴다
