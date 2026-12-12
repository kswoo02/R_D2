"""'기록' 화면: MinIO 에 올라간 실행 녹화 목록과 관절값 그래프. 읽기 전용이다 (로봇에 아무것도 보내지 않는다).

MinIO 에서 읽는 일은 느릴 수 있어 별도 스레드(Job)에서 하고, 결과만 화면 스레드로 돌려받는다.
"""
import math

from PyQt5.QtCore import QSize, Qt, QThread, pyqtSignal
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QAbstractItemView, QComboBox, QFrame, QHBoxLayout, QHeaderView, QLabel, QListWidget, QListWidgetItem, QPushButton, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from widgets import TimeSeriesPlot
import pour_store
from runs_store import (PART_LABEL, RunStore, RunStoreError, busiest_joint, describe, phase_baseline, phase_flags, phase_segments, phase_stats, program_key,
                        resample, summarize)
from theme import MUTED, RED

# 그래프 종류: 이름 -> (제목, 줄 이름, 행 키, 값 변환). 행 키가 None 이면 관절 각도(rad -> 도).
METRICS = [
    ("관절 각도", "관절 각도 (°)", ["J1", "J2", "J3", "J4", "J5", "J6"], None, lambda v: math.degrees(v)),
    ("관절 속도", "관절 속도 (°/s)", ["J1", "J2", "J3", "J4", "J5", "J6"], "vel", lambda v: math.degrees(v)),
    ("TCP 위치", "TCP 위치 (mm)", ["X", "Y", "Z"], "tcp", lambda v: v),
    ("TCP 외력", "TCP 외력 (N)", ["Fx", "Fy", "Fz"], "force", lambda v: v),
    ("관절 외부 토크", "관절 외부 토크 (Nm)", ["J1", "J2", "J3", "J4", "J5", "J6"], "ext", lambda v: v),
    ("관절 토크", "관절 토크 (Nm)", ["J1", "J2", "J3", "J4", "J5", "J6"], "jt", lambda v: v),
]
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
        t = QLabel("지난 실행"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        self.btn = QPushButton("새로고침"); self.btn.clicked.connect(self.refresh); head.addWidget(self.btn)
        side.addLayout(head)
        self.status = QLabel(""); self.status.setWordWrap(True); self.status.setStyleSheet(f"color:{MUTED}")
        side.addWidget(self.status)
        self.list = QListWidget(); self.list.setFixedWidth(330)
        self.list.setSelectionMode(QAbstractItemView.ExtendedSelection)     # Ctrl/Shift 로 여러 개를 고르면 겹쳐 보여 준다
        self.list.itemSelectionChanged.connect(self._selection_changed)
        self.hint = QLabel("Ctrl 을 누르고 여러 개를 고르면 한 그래프에 겹쳐 비교합니다"); self.hint.setWordWrap(True); self.hint.setStyleSheet(f"color:{MUTED}; font-size:12px")
        side.addWidget(self.hint)
        side.addWidget(self.list, 1)
        root.addLayout(side)

        main = QVBoxLayout(); main.setSpacing(10)
        self.title = QLabel("왼쪽에서 실행을 고르세요"); self.title.setObjectName("pageTitle"); main.addWidget(self.title)
        self.info = QLabel(""); self.info.setWordWrap(True); self.info.setTextFormat(Qt.RichText); self.info.setStyleSheet(f"color:{MUTED}"); main.addWidget(self.info)
        # 붓기 결과 (pour.db): 붓기 실행일 때만 보인다
        self.pour = QFrame(); self.pour.setStyleSheet(f"QFrame#pourBox {{ border:1px solid #C9D4EA; border-radius:4px; background:#F7F9FD; }}"); self.pour.setObjectName("pourBox")
        pv = QVBoxLayout(self.pour); pv.setContentsMargins(14, 10, 14, 10); pv.setSpacing(6)
        nums = QHBoxLayout(); self.pour_vals = {}; self.pour_caps = {}
        for key, cap in (("a", "A 병에서 나간 양"), ("b", "B 병에서 나간 양"), ("recv", "받는 병에 늘어난 양")):
            box = QVBoxLayout(); box.setSpacing(0)
            c = QLabel(cap); c.setStyleSheet(f"color:{MUTED}; font-size:12px; background:transparent;")
            v = QLabel("—"); v.setStyleSheet("font-size:22px; font-weight:700; background:transparent;")
            box.addWidget(c); box.addWidget(v); nums.addLayout(box); nums.addSpacing(28); self.pour_vals[key] = v; self.pour_caps[key] = c
        nums.addStretch(); pv.addLayout(nums)
        self.pour_note = QLabel(""); self.pour_note.setWordWrap(True); self.pour_note.setStyleSheet(f"color:{MUTED}; background:transparent;")
        pv.addWidget(self.pour_note)
        main.addWidget(self.pour); self.pour.hide()
        self.pick_box = QWidget(); pick = QHBoxLayout(self.pick_box); pick.setContentsMargins(0, 0, 0, 0); self.metric_cap = QLabel("보기"); pick.addWidget(self.metric_cap); self.metric = QComboBox(); self.metric.setMinimumWidth(150)
        self.metric.currentIndexChanged.connect(self._draw_metric); pick.addWidget(self.metric)
        self.chan_cap = QLabel("    관절/축"); pick.addWidget(self.chan_cap); self.chan = QComboBox(); self.chan.setMinimumWidth(90)
        self.chan.currentIndexChanged.connect(self._draw_overlay); pick.addWidget(self.chan)
        self.chan_cap.hide(); self.chan.hide()
        pick.addStretch(); main.addWidget(self.pick_box); self.pick_box.hide()
        self.cache, self.overlay_runs = {}, []        # 읽어 온 실행(key -> rows), 겹쳐 보는 중인 실행들
        self.rows, self.t0 = [], 0.0
        self.plot = TimeSeriesPlot(unit="°", names=[f"J{i + 1}" for i in range(6)], empty_text="실행을 고르면 관절 움직임 그래프가 나옵니다")
        self.plot.setMinimumHeight(240); main.addWidget(self.plot, 3)
        self.ranges = QLabel(""); self.ranges.hide()   # 예전 설명 문장 자리 (지금은 안 씀)
        self.table = QTableWidget(0, 7); self.table.setHorizontalHeaderLabels(["단계", "하는 일", "시작", "걸린 시간", "최대 힘", "최대 속도", "관절 이동"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection); self.table.setShowGrid(False)
        hh = self.table.horizontalHeader(); hh.setSectionResizeMode(1, QHeaderView.Stretch)
        for c in (0, 2, 3, 4, 5, 6):
            hh.setSectionResizeMode(c, QHeaderView.ResizeToContents)
        self.table.setMinimumHeight(130); self.table.itemSelectionChanged.connect(self._phase_selected)
        self.segs = []
        main.addWidget(self.table, 2)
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
            d = describe(r)
            color = RESULT_COLOR.get(r["result"], MUTED)
            res = r["result"] if r["result"] in RESULT_COLOR else "미완료"
            it = QListWidgetItem(); it.setSizeHint(QSize(0, 54))
            w = QLabel(f"<b style='font-size:14px'>{d['label']}</b>  <span style='color:{color}'>● {res}</span><br>"
                       f"<span style='color:{MUTED}'>{d['when'] or r['stem']}</span>")
            w.setContentsMargins(8, 4, 8, 4)
            self.list.addItem(it); self.list.setItemWidget(it, w)
        self.list.blockSignals(False)
        self.status.setText(f"최근 순 {len(runs)}건" if runs else "아직 저장된 실행이 없습니다"); self.status.setStyleSheet(f"color:{MUTED}")

    def _list_failed(self, msg):
        self.btn.setEnabled(True); self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")

    # ---- 한 건 ----
    def _selected_rows(self):
        return sorted(self.list.row(i) for i in self.list.selectedItems())

    def _selection_changed(self):
        rows = [r for r in self._selected_rows() if 0 <= r < len(self.runs)]
        if len(rows) >= 2:
            self._open_many([self.runs[r] for r in rows[:6]])          # 선이 6가지 색뿐이라 6개까지
        elif rows:
            self._set_overlay_mode(False)
            self._open(rows[0])

    def _set_overlay_mode(self, on):
        self.table.setVisible(not on)
        self.chan_cap.setVisible(on); self.chan.setVisible(on)
        if on:
            self.pour.hide(); self.pick_box.show()

    def _open_many(self, runs):
        """실행 여러 개를 한 그래프에 겹친다. 가로는 각자 시작부터 센 시간이라 시작 시각이 달라도 맞춰 볼 수 있다."""
        self.overlay_runs = runs; self.rows = []; self.segs = []
        self._set_overlay_mode(True)
        self.title.setText(f"{len(runs)}개 실행 겹쳐 보기")
        self.info.setStyleSheet(f"color:{MUTED}"); self.info.setText("불러오는 중..."); self.plot.clear()
        need = [r for r in runs if r["key"] not in self.cache]

        def work():
            return {r["key"]: self.store.fetch(r) for r in need}
        self._start(work, lambda got, keys=tuple(r["key"] for r in runs): self._many_loaded(got, keys), self._open_failed)

    def _many_loaded(self, got, keys):
        self.cache.update(got)
        if tuple(r["key"] for r in self.overlay_runs) != keys or len(self._selected_rows()) < 2:
            return                                       # 그 사이 선택이 바뀌었다
        runs = [r for r in self.overlay_runs if self.cache.get(r["key"])]
        self.metric.blockSignals(True); self.metric.clear()
        for k, (name, _, _, key, _) in enumerate(METRICS):
            if key is None or all(any(key in r for r in self.cache[x["key"]]) for x in runs):   # 모든 실행에 있는 값만
                self.metric.addItem(name, k)
        self.metric.blockSignals(False)
        self.metric.setCurrentIndex(0)
        self._fill_channels()
        parts = []
        for r in runs:
            s = summarize(self.cache[r["key"]]); d = describe(r)
            res = r["result"] if r["result"] in RESULT_COLOR else "미완료"
            parts.append(f"{d['when']} <b style='color:{RESULT_COLOR.get(r['result'], MUTED)}'>{res}</b> {s['seconds']:.0f}초")
        self.info.setText("  ·  ".join(parts))
        self._draw_overlay()

    def _fill_channels(self, *_):
        k = self.metric.currentData()
        self.chan.blockSignals(True); self.chan.clear()
        if k is not None:
            for j, n in enumerate(METRICS[k][2]):
                self.chan.addItem(n, j)
        self.chan.blockSignals(False)

    def _draw_overlay(self, *_):
        k, j = self.metric.currentData(), self.chan.currentData()
        runs = [r for r in self.overlay_runs if self.cache.get(r["key"])]
        if k is None or j is None or len(runs) < 2:
            return
        _, title, names, key, conv = METRICS[k]
        if key is None:
            get = lambda r: conv(r["joints"][j])
        else:
            get = lambda r: conv(r[key][j]) if key in r else None
        lines = [resample(self.cache[r["key"]], get) for r in runs]
        n = max(lines, key=len)
        grid = [t for t, _ in n]
        series = [[v for _, v in ln] for ln in lines]        # 짧은 실행은 자기 끝에서 선이 멈춘다
        self.plot.title = f"{title.split(' (')[0]} {names[j]}"
        self.plot.set_series(grid, series, [self._short(r) for r in runs], (), (), span=(grid[0], grid[-1]) if grid else None)

    @staticmethod
    def _short(run):
        d = describe(run)
        return d["when"].replace("월 ", "/").replace("일 ", " ") if d["when"] else run["stem"][:12]

    def _open(self, row):
        if not 0 <= row < len(self.runs):
            return
        run = self.runs[row]
        d = describe(run); self.title.setText(d["label"] + (f"  ·  {d['full']}" if d["full"] else "")); self.info.setStyleSheet(f"color:{MUTED}"); self.info.setText("불러오는 중..."); self.ranges.setText(""); self.plot.clear(); self.table.setRowCount(0); self.segs = []; self.rows = []; self.pour.hide()
        others = [r for r in self.runs if r["key"] != run["key"] and r["result"] == "완료" and program_key(r) == program_key(run)][:5]   # 평소 기준용

        def work():
            rows = self.store.fetch(run)
            base = {}
            for o in others:
                try:
                    base[o["key"]] = self.cache.get(o["key"]) or self.store.fetch(o)
                except RunStoreError:
                    pass                                   # 기준을 못 읽어도 이 실행은 보여 준다
            return rows, base
        self._start(work, lambda res, r=run: self._loaded(r, res[0], res[1]), self._open_failed)

    def _loaded(self, run, rows, base_rows=None):
        sel = self._selected_rows()
        if len(sel) != 1 or not (0 <= sel[0] < len(self.runs)) or self.runs[sel[0]]["key"] != run["key"]:
            return                                       # 그 사이 다른 걸 골랐다
        self.cache[run["key"]] = rows
        self.cache.update(base_rows or {})
        s = summarize(rows)
        if not rows:
            self.info.setText("읽을 수 있는 기록이 없습니다"); return
        res = run["result"] if run["result"] in RESULT_COLOR else "미완료"
        b = busiest_joint(s)
        self.segs = segs = phase_segments(rows)
        full = program_key(run) == "full_process"                # 통합 실행이면 단계 앞에 어느 부분(붓기·뚜껑 닫기·섞기)인지 붙인다
        for g in segs:
            known = full and (g["numbered"] or g["part"] == "open")
            g["tag"] = (PART_LABEL[g["part"]][0] if known else "") + (str(g["step"]) if g["step"] else "")
            g["label"] = (PART_LABEL[g["part"]] if known else "") + ((" " if known else "") + str(g["step"]) if g["step"] else "") + (f"/{g['total']}" if g["total"] else "")
        where = ""
        if segs and run["result"] != "완료" and full and (segs[-1]["numbered"] or segs[-1]["part"] == "open"):
            st = segs[-1]["step"]
            where = f"  ·  {PART_LABEL[segs[-1]['part']]}" + (f" {st}단계" if st else "") + " 중에 끝남"
        elif segs and run["result"] != "완료" and segs[-1]["total"]:
            where = f"  ·  {segs[-1]['total']}단계 중 {segs[-1]['num']}단계에서 끝남"
        elif segs and segs[-1]["total"]:
            where = f"  ·  {segs[-1]['total']}단계"
        self.info.setText(f"<b style='color:{RESULT_COLOR.get(run['result'], MUTED)}'>● {res}</b>{where}  ·  걸린 시간 {s['seconds']:.1f}초")
        self.ranges.setText("")
        self.rows = rows
        self._show_pour(run)
        self.metric.blockSignals(True); self.metric.clear()
        for k, (name, _, _, key, _) in enumerate(METRICS):
            if key is None or any(key in r for r in rows):          # 기록에 그 값이 있을 때만 고를 수 있다
                self.metric.addItem(name, k)
        self.metric.blockSignals(False)
        self.metric.setCurrentIndex(0)
        self.chan_cap.hide(); self.chan.hide()
        multi = self.metric.count() > 1                           # 고를 게 하나뿐이면 메뉴를 숨긴다
        self.pick_box.setVisible(multi)
        self._draw_metric()
        stats = phase_stats(rows, segs)
        items = []
        for o in (base_rows or {}).values():
            sg = phase_segments(o); items.append((sg, phase_stats(o, sg)))
        flags = phase_flags(segs, stats, phase_baseline(items)) if items else {}    # 완료 기록 5개 안팎의 평소 값과 견준다
        nflag = len(flags)
        if nflag:
            self.info.setText(self.info.text() + f"  ·  <b style='color:#E08A00'>평소와 다른 단계 {nflag}개</b> (표에서 주황색)")
        self.table.blockSignals(True); self.table.setRowCount(len(segs))
        for i, (g, st) in enumerate(zip(segs, stats)):
            last_bad = i == len(segs) - 1 and run["result"] != "완료"
            cells = [g["label"], g["text"], f"{g['t0']:.1f}초", f"{st['dur']:.1f}초",
                     f"{st['fmax']:.1f} N" if st["fmax"] is not None else "—", f"{st['vmax']:.0f} °/s" if st["vmax"] is not None else "—",
                     f"{st['travel']:.0f}°"]
            for c, txt in enumerate(cells):
                it = QTableWidgetItem(txt)
                if c >= 2:
                    it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                if last_bad:
                    it.setForeground(QColor(RED)); it.setToolTip("이 단계에서 실행이 끝났습니다")
                if c == 1:
                    it.setToolTip(g["text"])
                fl = flags.get(i, {})
                if (c == 3 and "dur" in fl) or (c == 4 and "fmax" in fl):
                    it.setBackground(QColor("#FFE9A8")); it.setToolTip(fl["dur" if c == 3 else "fmax"])
                self.table.setItem(i, c, it)
        self.table.blockSignals(False)

    def _show_pour(self, run):
        """붓기 실행이면 pour.db 의 같은 실행(run_id 가 같음)의 결과를 보여 준다."""
        self.pour.hide()
        rid = pour_store.run_id_of(run["stem"])
        row = pour_store.load_runs().get(rid) if rid and "pour_move" in run["stem"] else None
        if not row:
            return
        res = pour_store.results(row)
        if any(v is not None for v in res.values()):          # 전후 무게가 있어 계산된 것이 있다
            caps = {"a": "A 병에서 나간 양", "b": "B 병에서 나간 양", "recv": "받는 병에 늘어난 양"}
            shown = res
            tip = "붓기 전후 무게가 입력되지 않아 계산할 수 없습니다"
        else:                                                 # 계산할 수 없으면 입력된 무게를 그대로 보여 준다 (빈칸으로 두지 않는다)
            caps = {"a": "A 병 (붓기 전)", "b": "B 병 (붓기 전)", "recv": "받는 병 (붓기 후)"}
            shown = {"a": row.get("a_before_g"), "b": row.get("b_before_g"), "recv": row.get("recv_after_g")}
            tip = "입력된 무게가 없습니다"
        for k, lab in self.pour_vals.items():
            self.pour_caps[k].setText(caps[k])
            lab.setText(f"{shown[k]:.0f} g" if shown[k] is not None else "—")
            lab.setToolTip("" if shown[k] is not None else tip)
        parts = []
        if any(v is not None for v in res.values()):          # 계산된 경우만 전후 무게를 따로 적는다 (아니면 위 큰 숫자가 그 값)
            for nm, b4, af in (("A", "a_before_g", "a_after_g"), ("B", "b_before_g", "b_after_g"), ("받는 병", "recv_before_g", "recv_after_g")):
                if row.get(b4) is not None or row.get(af) is not None:
                    parts.append(f"{nm} " + (f"{row[b4]:.0f}g" if row.get(b4) is not None else "?") + "→" + (f"{row[af]:.0f}g" if row.get(af) is not None else "?"))
        rob = [f"{n} {row[k]:.0f}g" for n, k in (("A", "a_robot_g"), ("B", "b_robot_g")) if row.get(k) is not None]
        if rob:
            parts.append("로봇 추정 " + ", ".join(rob))
        cond = [f"{n} {row[k]:g}{u}" for k, n, u in (("tilt_deg", "기울기", "°"), ("pour_speed", "붓는 속도", "°/s"),
                                                     ("hold_s", "유지", "초"), ("carry_speed", "옮기는 속도", "mm/s")) if row.get(k) is not None]
        lines = ["  ·  ".join(parts)] if parts else []
        if cond:
            lines.append(", ".join(cond))
        if row.get("note"):
            lines.append(row["note"])
        self.pour_note.setText("\n".join(lines)); self.pour_note.setVisible(bool(lines))
        self.pour.show()

    def _draw_metric(self, *_):
        if self.chan.isVisible():                         # 겹쳐 보기 중: 보기를 바꾸면 관절/축 목록도 바꾼다
            self._fill_channels(); self._draw_overlay()
            return
        k = self.metric.currentData()
        if k is None or not self.rows:
            return
        _, title, names, key, conv = METRICS[k]
        rows = self.rows if key is None else [r for r in self.rows if key in r]
        t0 = self.rows[0]["t"]
        if key is None:
            series = [[conv(r["joints"][j]) for r in rows] for j in range(6)]
        else:
            series = [[conv(r[key][j]) for r in rows] for j in range(len(names))]
        self.plot.title = title
        self.plot.set_series([r["t"] for r in rows], series, names, (), [(g["t0"], g["t1"], g.get("tag", str(g["num"]))) for g in self.segs],
                             span=(t0, self.rows[-1]["t"]))
        self._phase_selected()

    def _phase_selected(self):
        r = self.table.currentRow()
        self.plot.set_highlight((self.segs[r]["t0"], self.segs[r]["t1"]) if 0 <= r < len(self.segs) else None)

    def _open_failed(self, msg):
        self.info.setText(msg); self.info.setStyleSheet(f"color:{RED}")
