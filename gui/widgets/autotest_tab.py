"""Otomatik test sekmesi: başlat/iptal, ilerleme, sonuç tablosu, GEÇTİ/KALDI."""
from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QAbstractItemView, QFormLayout, QHBoxLayout, QHeaderView,
                               QLineEdit, QProgressBar, QPushButton, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QWidget)

from health import health_class
from test_runner import StepResult, TestResult, build_plan
from .common import ALARM, OK, Card, label, set_level
from PySide6.QtGui import QColor

COLS = ["Adım", "PWM", "Hız ort.", "RMS X", "RMS Y", "RMS Z", "RMS", "Tepe", "T maks", "f baskın", "Sonuç"]


class AutoTestTab(QWidget):
    start_requested = Signal()
    cancel_requested = Signal()
    motor_changed = Signal(str, str)

    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        lay = QHBoxLayout(self)
        lay.setContentsMargins(14, 14, 14, 14)
        lay.setSpacing(12)

        # --- sol sütun ---
        left = QVBoxLayout()
        left.setSpacing(12)
        motor = Card("Motor")
        form = QFormLayout()
        form.setLabelAlignment(Qt.AlignLeft)
        form.setVerticalSpacing(8)
        self.name = QLineEdit(settings.motor_name)
        self.name.setPlaceholderText("ör. 130 motor #3")
        self.serial = QLineEdit(settings.motor_serial)
        self.serial.setPlaceholderText("ör. SN-0003")
        for w in (self.name, self.serial):
            w.editingFinished.connect(lambda: self.motor_changed.emit(self.name.text().strip(),
                                                                      self.serial.text().strip()))
        form.addRow("Ad", self.name)
        form.addRow("Seri no", self.serial)
        motor.body.addLayout(form)
        left.addWidget(motor)

        run = Card("Test")
        self.plan_lbl = label("", "hint")
        self.plan_lbl.setWordWrap(True)
        run.body.addWidget(self.plan_lbl)
        self.limits_lbl = label("", "mono")
        self.limits_lbl.setWordWrap(True)
        run.body.addWidget(self.limits_lbl)
        btns = QHBoxLayout()
        self.start_btn = QPushButton("▶  Testi Başlat")
        self.start_btn.setObjectName("primary")
        self.start_btn.setMinimumHeight(40)
        self.start_btn.clicked.connect(self.start_requested.emit)
        self.cancel_btn = QPushButton("İptal")
        self.cancel_btn.setMinimumHeight(40)
        self.cancel_btn.clicked.connect(self.cancel_requested.emit)
        btns.addWidget(self.start_btn, 2)
        btns.addWidget(self.cancel_btn, 1)
        run.body.addLayout(btns)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setTextVisible(False)
        run.body.addWidget(self.progress)
        self.step_lbl = label("Hazır", "mono")
        run.body.addWidget(self.step_lbl)
        left.addWidget(run)
        left.addStretch(1)
        lw = QWidget()
        lw.setLayout(left)
        lw.setFixedWidth(330)
        lay.addWidget(lw)

        # --- sağ: sonuç ---
        right = QVBoxLayout()
        right.setSpacing(12)
        top = Card("Sonuç")
        trow = QHBoxLayout()
        self.verdict = label("—", "verdict", align=Qt.AlignCenter)
        self.verdict.setMinimumWidth(240)
        trow.addWidget(self.verdict)
        info = QVBoxLayout()
        self.summary = label("Henüz test yapılmadı.", "midValue")
        self.summary.setWordWrap(True)
        self.health_lbl = label("", "mono")
        self.reasons = label("", "hint")
        self.reasons.setWordWrap(True)
        self.file_lbl = label("", "small")
        self.file_lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
        for w in (self.summary, self.health_lbl, self.reasons, self.file_lbl):
            info.addWidget(w)
        info.addStretch(1)
        trow.addLayout(info, 1)
        top.body.addLayout(trow)
        right.addWidget(top)

        tcard = Card("Adımlar")
        self.table = QTableWidget(0, len(COLS))
        self.table.setHorizontalHeaderLabels(COLS)
        self.table.verticalHeader().setVisible(False)
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(QHeaderView.Stretch)
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        tcard.body.addWidget(self.table, 1)
        right.addWidget(tcard, 1)
        lay.addLayout(right, 1)

        self.set_running(False)
        self.set_online(False)
        self.refresh_limits()

    # --------------------------------------------------------------
    def refresh_limits(self):
        s = self.settings
        lim = s.limits
        plan = build_plan(lim, s.pwm_max, s.pwm_min)
        pcts = ", ".join(f"%{v}" for v in lim.speeds_pct)
        self.plan_lbl.setText(f"İleri {pcts}, sonra geri {pcts}")
        total = sum(lim.settle_s + lim.measure_s for _, d, *_ in plan if d != "S")
        self.limits_lbl.setText(
            f"RMS ≤ {lim.rms_max_g:.3f} g   tepe ≤ {lim.peak_max_g:.2f} g\n"
            f"T ≤ {lim.temp_max_c:.0f} °C   {lim.settle_s:g} s oturma + {lim.measure_s:g} s ölçüm\n"
            f"Süre ≈ {total + 3:.0f} s")

    def set_online(self, online):
        self._online = online
        self.start_btn.setEnabled(online and not self._running)

    def set_running(self, running):
        self._running = running
        self.start_btn.setEnabled(not running and getattr(self, "_online", False))
        self.cancel_btn.setEnabled(running)
        self.name.setEnabled(not running)
        self.serial.setEnabled(not running)
        if running:
            self.table.setRowCount(0)
            self.verdict.setText("…")
            set_level(self.verdict, "none")
            self.summary.setText("Test sürüyor")
            self.health_lbl.setText("")
            self.reasons.setText("")
            self.file_lbl.setText("")

    def on_progress(self, data):
        i, n, text, frac = data
        self.progress.setValue(int(1000 * (i + frac) / max(1, n)))
        self.step_lbl.setText(f"[{i + 1}/{n}] {text}")

    def add_step(self, st: StepResult):
        r = self.table.rowCount()
        self.table.insertRow(r)
        vals = [st.name, f"{st.pwm}", f"{st.speed_mean:.0f}", f"{st.rms_x:.4f}", f"{st.rms_y:.4f}",
                f"{st.rms_z:.4f}", f"{st.rms:.4f}", f"{st.peak:.3f}", f"{st.temp_max_c:.1f}",
                f"{st.dom_freq_hz:.1f}", "GEÇTİ" if st.passed else "KALDI"]
        lim = self.settings.limits
        for c, v in enumerate(vals):
            it = QTableWidgetItem(v)
            it.setTextAlignment(Qt.AlignCenter if c else Qt.AlignLeft | Qt.AlignVCenter)
            bad = (c == 6 and st.rms > lim.rms_max_g) or (c == 7 and st.peak > lim.peak_max_g) or \
                  (c == 8 and st.temp_max_c > lim.temp_max_c)
            if c == 10:
                it.setForeground(QColor(OK if st.passed else ALARM))
            elif bad:
                it.setForeground(QColor(ALARM))
            self.table.setItem(r, c, it)

    def show_result(self, res: TestResult, saved_path=None):
        self.set_running(False)
        self.progress.setValue(1000 if not res.aborted else self.progress.value())
        self.verdict.setText(res.verdict)
        set_level(self.verdict, "warn" if res.aborted else ("ok" if res.passed else "alarm"))
        if res.aborted:
            self.summary.setText(res.abort_reason)
            self.step_lbl.setText("İptal edildi")
        else:
            nfail = sum(not s.passed for s in res.steps)
            self.summary.setText("Bütün adımlar sınırlar içinde" if res.passed
                                 else f"{nfail}/{len(res.steps)} adım sınır dışı")
            self.step_lbl.setText(f"Bitti ({res.duration_s:.0f} s)")
            reasons = [f"{s.name}: {'; '.join(s.reasons)}" for s in res.steps if s.reasons]
            self.reasons.setText("\n".join(reasons))
        if res.health_pct is not None:
            text, lvl = health_class(res.health_pct)
            self.health_lbl.setText(f"Sağlık %{res.health_pct:.0f} – {text}   "
                                    f"(titreşim oranı {res.health_ratio:.2f}× referans)")
            set_level(self.health_lbl, lvl)
        elif not res.aborted:
            self.health_lbl.setText("Sağlık: referans yok (bu motorun henüz geçen testi yok)")
            set_level(self.health_lbl, "none")
        self.file_lbl.setText(f"Kaydedildi: {saved_path}" if saved_path else "")
