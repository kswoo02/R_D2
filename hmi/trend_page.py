"""'추이' 화면: 프로그램 하나의 최근 실행들을 회차 순서로 늘어놓고 걸린 시간과 결과가 어떻게 변하는지 본다. 읽기 전용이다.
데이터는 MinIO 의 실행 기록(최근 20건). 읽는 일은 느릴 수 있어 별도 스레드(Job)에서 한다."""
from PyQt5.QtWidgets import QComboBox, QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from runs_page import RESULT_COLOR, Job
from runs_store import PROGRAM_NAMES, RunStore, describe, program_key, trend_items
from theme import MUTED, RED
from widgets import BarChart

OPEN_COLOR = "#9AA6C0"


class TrendPage(QFrame):
    def __init__(self, store=None):
        super().__init__()
        self.setObjectName("paper")
        self.store = store or RunStore()
        self.runs, self.cache, self.jobs = [], {}, []
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("추이"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        head.addWidget(QLabel("작업")); self.pick = QComboBox(); self.pick.setMinimumWidth(180)     # 하나를 고르면 그 작업의 추이만 나온다
        self.pick.currentIndexChanged.connect(self._chosen); head.addWidget(self.pick)
        btn = QPushButton("새로고침"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        self.body = QVBoxLayout(); self.body.setSpacing(12); root.addLayout(self.body, 1)
        self.names, self.checked, self.blocks = [], set(), {}

    def showEvent(self, e):
        super().showEvent(e)
        if not self.runs and not self.jobs:
            self.refresh()

    def _start(self, fn, ok, fail):
        job = Job(fn, self)
        job.done.connect(ok); job.failed.connect(fail)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    def refresh(self):
        if not self.store.enabled:
            self.status.setText("MinIO 접속 정보가 없습니다 (.env 의 RD2_S3_* 를 확인하세요)"); self.status.setStyleSheet(f"color:{RED}")
            return
        self.status.setText("불러오는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        self.cache = {}
        self._start(self.store.list_runs, self._listed, self._failed)

    def _listed(self, runs):
        self.runs = runs
        names = []
        for r in runs:
            k = program_key(r)
            if k not in names:
                names.append(k)
        self.names = names
        old = self.pick.currentData()
        self.pick.blockSignals(True); self.pick.clear()
        for k in names:
            self.pick.addItem(PROGRAM_NAMES.get(k, k), k)
        self.pick.blockSignals(False)
        if old in names:
            self.pick.setCurrentIndex(names.index(old))
        self.checked = {self.pick.currentData()} if names else set()
        self.status.setText("" if names else "아직 저장된 실행이 없습니다")
        self._load_programs()

    def _chosen(self, *_):
        self.checked = {self.pick.currentData()}
        self._load_programs()

    def _load_programs(self):
        sel = [r for k in self.names if k in self.checked for r in [x for x in self.runs if program_key(x) == k][:20]]
        need = [r for r in sel if r["key"] not in self.cache]
        self.status.setText("불러오는 중..." if need else "")

        def work():
            return {r["key"]: self.store.fetch(r) for r in need}
        self._start(work, self._loaded, self._failed)

    def _block(self, key):
        """프로그램 하나의 요약 글과 막대 그래프 묶음 (없으면 만든다)."""
        if key not in self.blocks:
            w = QWidget(); lay = QVBoxLayout(w); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(4)
            summary = QLabel(""); summary.setWordWrap(True); chart = BarChart(); chart.setMinimumHeight(200)
            lay.addWidget(summary); lay.addWidget(chart, 1)
            self.blocks[key] = (w, summary, chart)
        return self.blocks[key]

    def _loaded(self, got):
        self.cache.update(got)
        self.status.setText("")
        while self.body.count():
            self.body.takeAt(0)
        for k, (w, _, _) in self.blocks.items():
            w.setVisible(False)
        for k in [n for n in self.names if n in self.checked]:
            w, summary, chart = self._block(k)
            self.body.addWidget(w, 1); w.setVisible(True)
            self._fill(k, summary, chart)
        if not self.checked:
            self.status.setText("아직 저장된 실행이 없습니다")

    def _fill(self, prog, summary, chart):
        name = PROGRAM_NAMES.get(prog, prog)
        items = trend_items(self.runs, self.cache, prog)
        labels, vals, cols = [], [], []
        days = {describe(it["run"])["when"].split(" ")[0] for it in items}
        for it in items:
            when = describe(it["run"])["when"].split(" ")                 # ["12월", "12일", "13:56"]
            labels.append(("" if len(days) == 1 else when[0][:-1] + "/" + when[1][:-1] + " ") + when[2] if len(when) == 3 else it["run"]["stem"][:8])
            vals.append(it["seconds"])
            cols.append(RESULT_COLOR.get(it["result"], OPEN_COLOR))
        chart.set_data(labels, vals, cols, f"{name} 걸린 시간", "초",
                       [(n, c) for n, c in (("완료", RESULT_COLOR["완료"]), ("중단", RESULT_COLOR["중단"]), ("오류·끊김", RESULT_COLOR["오류"]))])
        n = len(items); ok = [i for i in items if i["result"] == "완료"]
        bad = sum(1 for i in items if i["result"] in ("오류", "끊김"))
        stop = sum(1 for i in items if i["result"] == "중단")
        if not n:
            summary.setText(""); return
        txt = f"<b>{name}</b>  ·  최근 {n}건 중 완료 <b>{len(ok)}</b>건 ({100 * len(ok) // n}%)" + (f" · 중단 {stop}" if stop else "") + (f" · 오류·끊김 {bad}" if bad else "")
        secs = [i["seconds"] for i in ok if i["seconds"] is not None]
        if secs:
            txt += f"  ·  완료 평균 <b>{sum(secs) / len(secs):.0f}초</b> (가장 빠름 {min(secs):.0f} · 가장 느림 {max(secs):.0f})"
        summary.setText(txt)

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")
