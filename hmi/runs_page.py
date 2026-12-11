"""'기록' 화면: MinIO 에 올라간 실행 녹화 목록과 관절값 그래프. 읽기 전용이다 (로봇에 아무것도 보내지 않는다).

MinIO 에서 읽는 일은 느릴 수 있어 별도 스레드(Job)에서 하고, 결과만 화면 스레드로 돌려받는다.
"""
import math

from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QFrame, QHBoxLayout, QLabel, QListWidget, QListWidgetItem, QPushButton, QVBoxLayout, QWidget,
)

from widgets import TimeSeriesPlot
from runs_store import RunStore, RunStoreError, summarize
from theme import INK, MUTED, RED

RESULT_COLOR = {"완료": "#0B8A5F", "중단": "#E08A00", "오류": "#D63A3F", "끊김": "#D63A3F"}


class Job(QThread):
    """fn() 을 따로 돌려서 끝나면 done(결과), 실패하면 failed(문구)."""
    done = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, fn, parent=None):
        super().__init__(parent)
        self.fn = fn

    def run(self):
        try:
            self.done.emit(self.fn())
        except RunStoreError as e:
            self.failed.emit(str(e))
        except Exception as e:                       # 어떤 오류도 화면을 죽이지 않는다
            self.failed.emit(f"읽지 못했습니다: {e}")


class RunsPage(QFrame):
    def __init__(self, store=None):
        super().__init__()
        self.setObjectName("paper")
        self.store = store or RunStore()
        self.runs, self.jobs = [], []
        root = QHBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(18)

        side = QVBoxLayout(); side.setSpacing(8)
        head = QHBoxLayout()
        t = QLabel("실행 기록"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        self.btn = QPushButton("새로고침"); self.btn.clicked.connect(self.refresh); head.addWidget(self.btn)
        side.addLayout(head)
        self.status = QLabel("MinIO(rd2-runs)의 실행 녹화입니다"); self.status.setWordWrap(True); self.status.setStyleSheet(f"color:{MUTED}")
        side.addWidget(self.status)
        self.list = QListWidget(); self.list.setFixedWidth(330)
        self.list.currentRowChanged.connect(self._open)
        side.addWidget(self.list, 1)
        root.addLayout(side)

        main = QVBoxLayout(); main.setSpacing(10)
        self.title = QLabel("선택한 기록 없음"); self.title.setObjectName("pageTitle"); main.addWidget(self.title)
        self.info = QLabel(""); self.info.setWordWrap(True); self.info.setStyleSheet(f"color:{MUTED}"); main.addWidget(self.info)
        self.plot = TimeSeriesPlot(unit="°", names=[f"J{i + 1}" for i in range(6)], empty_text="왼쪽 목록에서 실행 기록을 고르면 관절값 그래프가 나옵니다")
        self.plot.setMinimumHeight(300); main.addWidget(self.plot, 1)
        self.ranges = QLabel(""); self.ranges.setWordWrap(True); main.addWidget(self.ranges)
        root.addLayout(main, 1)

    def showEvent(self, e):
        super().showEvent(e)
        if not self.runs and not self.jobs:             # 처음 열 때 한 번 불러온다
            self.refresh()

    def _start(self, fn, ok, fail):
        job = Job(fn, self)
        job.done.connect(ok); job.failed.connect(fail)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    # ---- 목록 ----
    def refresh(self):
        if not self.store.enabled:
            self.status.setText("MinIO 접속 정보가 없습니다 (.env 의 RD2_S3_* 를 확인하세요)"); self.status.setStyleSheet(f"color:{RED}")
            return
        self.btn.setEnabled(False); self.status.setText("불러오는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        self._start(self.store.list_runs, self._listed, self._list_failed)

    def _listed(self, runs):
        self.btn.setEnabled(True); self.runs = runs
        self.list.blockSignals(True); self.list.clear()
        for r in runs:
            d = r["day"]
            day = f"{d[4:6]}-{d[6:8]}" if len(d) == 8 else "?"
            it = QListWidgetItem(f"{day}  {r['stem'].split('_', 1)[-1]}\n{r['result']} · {r['size'] / 1024:.0f} KB")
            if r["result"] in RESULT_COLOR:
                it.setForeground(QColor(INK))
            self.list.addItem(it)
        self.list.blockSignals(False)
        self.status.setText(f"{len(runs)}개 (최근 순)" if runs else "올라간 기록이 아직 없습니다"); self.status.setStyleSheet(f"color:{MUTED}")

    def _list_failed(self, msg):
        self.btn.setEnabled(True); self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")

    # ---- 한 건 ----
    def _open(self, row):
        if not 0 <= row < len(self.runs):
            return
        run = self.runs[row]
        self.title.setText(run["stem"]); self.info.setStyleSheet(f"color:{MUTED}"); self.info.setText("불러오는 중..."); self.ranges.setText(""); self.plot.clear()
        self._start(lambda: self.store.fetch(run), lambda rows, r=run: self._loaded(r, rows), self._open_failed)

    def _loaded(self, run, rows):
        cur = self.list.currentRow()
        if not (0 <= cur < len(self.runs)) or self.runs[cur]["key"] != run["key"]:
            return                                       # 그 사이 다른 걸 골랐다
        s = summarize(rows)
        if not rows:
            self.info.setText("읽을 수 있는 줄이 없습니다"); return
        self.info.setText(f"결과 {run['result']} · {s['seconds']:.1f}초 · {s['rows']}줄"
                          + (f" · 단계 {' → '.join(s['phases'])}" if s["phases"] else ""))
        self.ranges.setText("  ".join(f"J{i + 1} {lo:.0f}°~{hi:.0f}°" for i, (lo, hi) in enumerate(zip(s["min"], s["max"]))))
        marks, last = [], ""
        for r in rows:
            if r["phase"] and r["phase"] != last:
                last = r["phase"]; marks.append((r["t"], last))
        self.plot.set_series([r["t"] for r in rows],
                             [[math.degrees(r["joints"][j]) for r in rows] for j in range(6)],
                             [f"J{j + 1}" for j in range(6)], marks)

    def _open_failed(self, msg):
        self.info.setText(msg); self.info.setStyleSheet(f"color:{RED}")
