"""Sağlık sekmesi: motor seçimi, güncel sağlık, geçmiş grafiği ve test listesi."""
from __future__ import annotations

from pathlib import Path

import pyqtgraph as pg
from PySide6.QtCore import QUrl, Qt
from PySide6.QtGui import QColor, QDesktopServices
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QHBoxLayout, QHeaderView, QPushButton,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from health import CRIT_PCT, WARN_PCT, HealthStore, health_class
from .common import ACCENT, ALARM, LEVEL_COLOR, OK, WARN, Card, label, set_level, style_plot

COLS = ["Tarih", "Sonuç", "Sağlık", "Oran", "RMS ort.", "Tepe maks", "T maks"]


class HealthTab(QWidget):
    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 14, 14, 14)
        lay.setSpacing(12)

        bar = QHBoxLayout()
        bar.addWidget(label("Motor", "hint"))
        self.motor = QComboBox()
        self.motor.setMinimumWidth(260)
        self.motor.currentIndexChanged.connect(self.reload)
        bar.addWidget(self.motor)
        rb = QPushButton("↻  Yenile")
        rb.clicked.connect(self.refresh_motors)
        bar.addWidget(rb)
        ob = QPushButton("Klasörü aç")
        ob.clicked.connect(self._open_dir)
        bar.addWidget(ob)
        bar.addStretch(1)
        lay.addLayout(bar)

        row = QHBoxLayout()
        row.setSpacing(12)
        now = Card("Güncel sağlık")
        now.setFixedWidth(300)
        self.pct = label("—", "verdict", align=Qt.AlignCenter)
        now.body.addWidget(self.pct)
        self.cls = label("", "midValue", align=Qt.AlignCenter)
        now.body.addWidget(self.cls)
        self.ref = label("", "hint")
        self.ref.setWordWrap(True)
        now.body.addWidget(self.ref)
        now.body.addStretch(1)
        row.addWidget(now)

        chart = Card("Test geçmişi")
        self.pw = pg.PlotWidget()
        self.pi = style_plot(self.pw, "sağlık %", "test no")
        self.pi.setYRange(0, 105, padding=0)
        for y0, y1, col in ((0, CRIT_PCT, ALARM), (CRIT_PCT, WARN_PCT, WARN), (WARN_PCT, 105, OK)):
            reg = pg.LinearRegionItem((y0, y1), orientation="horizontal", movable=False,
                                      brush=pg.mkBrush(QColor(col).red(), QColor(col).green(),
                                                       QColor(col).blue(), 22),
                                      pen=pg.mkPen(None))
            self.pi.addItem(reg)
        self.curve = self.pi.plot(pen=pg.mkPen(ACCENT, width=2), symbol="o", symbolSize=9,
                                  symbolBrush=ACCENT, symbolPen=pg.mkPen("#0d1117"))
        chart.body.addWidget(self.pw, 1)
        row.addWidget(chart, 1)
        lay.addLayout(row, 3)

        tcard = Card("Kayıtlı testler")
        self.table = QTableWidget(0, len(COLS))
        self.table.setHorizontalHeaderLabels(COLS)
        self.table.verticalHeader().setVisible(False)
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        tcard.body.addWidget(self.table, 1)
        lay.addWidget(tcard, 2)
        self.refresh_motors()

    @property
    def store(self):
        return HealthStore(self.settings.data_dir)

    def refresh_motors(self, select_key: str = None):
        from health import motor_key
        cur = select_key or self.motor.currentData() or motor_key(self.settings.motor_name,
                                                                  self.settings.motor_serial)
        self.motor.blockSignals(True)
        self.motor.clear()
        root = Path(self.settings.data_dir)
        if root.is_dir():
            for d in sorted(p for p in root.iterdir() if p.is_dir()):
                n = len(list(d.glob("*.json")))
                self.motor.addItem(f"{d.name}  ({n} test)", d.name)
        i = self.motor.findData(cur)
        self.motor.setCurrentIndex(max(0, i))
        self.motor.blockSignals(False)
        self.reload()

    def reload(self):
        key = self.motor.currentData()
        self.table.setRowCount(0)
        if not key:
            self.curve.setData([], [])
            self.pct.setText("—")
            set_level(self.pct, "none")
            self.cls.setText("Kayıt yok")
            self.ref.setText(f"Testler {self.settings.data_dir} altına kaydedilir.")
            return
        # klasör adı seri no (veya ad) olarak kullanıldı: HealthStore'a doğrudan verilir
        hist = self.store.history("", key)
        ref = self.store.reference("", key)
        xs, ys, brushes = [], [], []
        for i, (t, h) in enumerate(hist):
            r = self.table.rowCount()
            self.table.insertRow(r)
            steps = t.steps
            vals = [t.started.replace("T", " "), t.verdict,
                    "—" if h is None else f"%{h:.0f}",
                    "—" if h is None else f"{100.0 / max(h, 1e-6):.2f}×",
                    f"{sum(s.rms for s in steps) / len(steps):.4f}" if steps else "—",
                    f"{max(s.peak for s in steps):.3f}" if steps else "—",
                    f"{max(s.temp_max_c for s in steps):.1f}" if steps else "—"]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                it.setTextAlignment(Qt.AlignCenter)
                if c == 1:
                    it.setForeground(QColor(OK if t.passed else ALARM))
                if c == 2 and h is not None:
                    it.setForeground(QColor(LEVEL_COLOR[health_class(h)[1]]))
                self.table.setItem(r, c, it)
            if h is not None:
                xs.append(i + 1)
                ys.append(h)
                brushes.append(pg.mkBrush(LEVEL_COLOR[health_class(h)[1]]))
        self.curve.setData(xs, ys, symbolBrush=brushes)
        if xs:
            self.pi.setXRange(0.5, max(xs) + 0.5, padding=0)
        last = next(((t, h) for t, h in reversed(hist) if h is not None), None)
        if last:
            text, lvl = health_class(last[1])
            self.pct.setText(f"%{last[1]:.0f}")
            set_level(self.pct, lvl)
            self.cls.setText(text)
            set_level(self.cls, lvl)
        else:
            self.pct.setText("—")
            set_level(self.pct, "none")
            self.cls.setText("Referans yok")
            set_level(self.cls, "none")
        self.ref.setText(f"Referans: {ref[1].started.replace('T', ' ')} (ilk geçen test)" if ref
                         else "Referans: henüz geçen test yok")

    def _open_dir(self):
        d = Path(self.settings.data_dir)
        key = self.motor.currentData()
        if key and (d / key).is_dir():
            d = d / key
        d.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(d)))
