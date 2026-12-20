"""Ayarlar sekmesi: NTC, PWM_MAX, test sınırları, bağlantı, kayıt klasörü."""
from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout,
                               QGridLayout, QHBoxLayout, QLineEdit, QPushButton, QSpinBox,
                               QVBoxLayout, QWidget)

import protocol as p
from settings import SETTINGS_FILE, Settings, TestLimits
from units import adc_to_celsius
from .common import Card, label


def dspin(lo, hi, dec, step, suffix=""):
    w = QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(dec)
    w.setSingleStep(step)
    if suffix:
        w.setSuffix(" " + suffix)
    return w


class SettingsTab(QWidget):
    changed = Signal()            # ayarlar uygulandı ve kaydedildi

    def __init__(self, settings: Settings, parent=None):
        super().__init__(parent)
        self.s = settings
        outer = QVBoxLayout(self)
        outer.setContentsMargins(14, 14, 14, 14)
        outer.setSpacing(12)
        grid = QGridLayout()
        grid.setSpacing(12)

        # --- NTC ---
        ntc = Card("Sıcaklık sensörü (NTC)")
        f = QFormLayout()
        f.setVerticalSpacing(8)
        self.beta = dspin(1000, 10000, 0, 10, "K")
        self.r25 = dspin(100, 1e6, 0, 100, "Ω")
        self.rs = dspin(100, 1e6, 0, 100, "Ω")
        self.dir = QComboBox()
        self.dir.addItem("ADC ısınınca ARTAR (TEMP_RISES_WITH_ADC = 1)", True)
        self.dir.addItem("ADC ısınınca AZALIR (TEMP_RISES_WITH_ADC = 0)", False)
        f.addRow("Beta (β)", self.beta)
        f.addRow("R25 (25 °C'de NTC)", self.r25)
        f.addRow("Seri direnç", self.rs)
        f.addRow("Bölücü yönü", self.dir)
        ntc.body.addLayout(f)
        self.ntc_preview = label("", "mono")
        self.ntc_preview.setWordWrap(True)
        ntc.body.addWidget(self.ntc_preview)
        for w in (self.beta, self.r25, self.rs):
            w.valueChanged.connect(self._preview)
        self.dir.currentIndexChanged.connect(self._preview)
        grid.addWidget(ntc, 0, 0)

        # --- motor / bağlantı ---
        mot = Card("Motor sürücü ve bağlantı")
        f2 = QFormLayout()
        f2.setVerticalSpacing(8)
        self.pwm_max = QSpinBox()
        self.pwm_max.setRange(1, 255)
        pw_row = QHBoxLayout()
        pw_row.addWidget(self.pwm_max, 1)
        for v in (204, 255):
            b = QPushButton(str(v))
            b.clicked.connect(lambda _=False, v=v: self.pwm_max.setValue(v))
            pw_row.addWidget(b)
        f2.addRow("PWM_MAX", pw_row)
        self.pwm_min = QSpinBox()
        self.pwm_min.setRange(0, 204)
        self.pwm_min.setToolTip("Hız %1'in karşılığı. Motor duruyorken bu PWM'in altında kalkamaz "
                                "(ölçülen eşik 163). %0 her zaman durmadır.")
        f2.addRow("Motor kalkış PWM'i", self.pwm_min)
        self.auto_rc = QCheckBox("Bağlantı koparsa yeniden bağlan")
        f2.addRow("Yeniden bağlanma", self.auto_rc)
        dd = QHBoxLayout()
        self.data_dir = QLineEdit()
        bb = QPushButton("…")
        bb.clicked.connect(self._browse)
        dd.addWidget(self.data_dir, 1)
        dd.addWidget(bb)
        f2.addRow("Kayıt klasörü", dd)
        mot.body.addLayout(f2)
        mot.body.addStretch(1)
        grid.addWidget(mot, 0, 1)

        # --- test sınırları ---
        lim = Card("Otomatik test sınırları")
        g = QGridLayout()
        g.setHorizontalSpacing(12)
        g.setVerticalSpacing(8)
        self.rms = dspin(0.001, 4, 3, 0.005, "g")
        self.peak = dspin(0.01, 8, 2, 0.05, "g")
        self.tmax = dspin(0, 150, 1, 1, "°C")
        self.settle = dspin(0.2, 30, 1, 0.5, "s")
        self.measure = dspin(0.5, 60, 1, 0.5, "s")
        self.speeds = QLineEdit()
        rows = [("Titreşim RMS üst sınırı", self.rms), ("Tepe üst sınırı", self.peak),
                ("Sıcaklık üst sınırı", self.tmax), ("Oturma süresi", self.settle),
                ("Ölçüm süresi", self.measure), ("Hız adımları (%)", self.speeds)]
        for i, (t, w) in enumerate(rows):
            g.addWidget(label(t), i % 3, (i // 3) * 2)
            g.addWidget(w, i % 3, (i // 3) * 2 + 1)
        lim.body.addLayout(g)
        grid.addWidget(lim, 1, 0, 1, 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        outer.addLayout(grid)

        btns = QHBoxLayout()
        self.path_lbl = label(f"Dosya: {SETTINGS_FILE}", "small")
        btns.addWidget(self.path_lbl)
        btns.addStretch(1)
        self.status = label("", "hint")
        btns.addWidget(self.status)
        rst = QPushButton("Varsayılanlar")
        rst.clicked.connect(self._defaults)
        btns.addWidget(rst)
        save = QPushButton("Uygula ve kaydet")
        save.setObjectName("primary")
        save.clicked.connect(self.apply)
        btns.addWidget(save)
        outer.addLayout(btns)
        outer.addStretch(1)
        self.load_from(settings)

    # --------------------------------------------------------------
    def load_from(self, s: Settings):
        self.beta.setValue(s.beta)
        self.r25.setValue(s.r25)
        self.rs.setValue(s.r_series)
        self.dir.setCurrentIndex(0 if s.temp_rises_with_adc else 1)
        self.pwm_max.setValue(s.pwm_max)
        self.pwm_min.setValue(s.pwm_min)
        self.auto_rc.setChecked(s.auto_reconnect)
        self.data_dir.setText(s.data_dir)
        L = s.limits
        self.rms.setValue(L.rms_max_g)
        self.peak.setValue(L.peak_max_g)
        self.tmax.setValue(L.temp_max_c)
        self.settle.setValue(L.settle_s)
        self.measure.setValue(L.measure_s)
        self.speeds.setText(", ".join(str(v) for v in L.speeds_pct))
        self._preview()

    def _preview(self):
        kw = dict(beta=self.beta.value(), r25=self.r25.value(), r_series=self.rs.value(),
                  rises_with_adc=self.dir.currentData())
        rises = self.dir.currentData()
        w, c, e = p.TEMP_THRESHOLDS_RAW[bool(rises)]
        self.ntc_preview.setText(
            f"Ham 127 = {adc_to_celsius(127, **kw):.1f} °C\n"
            f"Uyarı {adc_to_celsius(w, **kw):.1f} °C, kritik {adc_to_celsius(c, **kw):.1f} °C")

    def _browse(self):
        d = QFileDialog.getExistingDirectory(self, "Kayıt klasörü", self.data_dir.text())
        if d:
            self.data_dir.setText(d)

    def _defaults(self):
        keep = (self.s.last_port, self.s.motor_name, self.s.motor_serial)
        d = Settings()
        d.last_port, d.motor_name, d.motor_serial = keep
        self.load_from(d)
        self.status.setText("Varsayılanlar yüklendi – kaydetmek için 'Uygula'")

    def apply(self):
        try:
            speeds = [int(x) for x in self.speeds.text().replace(";", ",").split(",") if x.strip()]
            if not speeds or any(not 1 <= v <= 100 for v in speeds):
                raise ValueError
        except ValueError:
            self.status.setText("Hız adımları 1-100 arası tam sayılar olmalı")
            return
        s = self.s
        s.beta, s.r25, s.r_series = self.beta.value(), self.r25.value(), self.rs.value()
        s.temp_rises_with_adc = bool(self.dir.currentData())
        s.pwm_max = self.pwm_max.value()
        s.pwm_min = min(self.pwm_min.value(), s.pwm_max)
        s.auto_reconnect = self.auto_rc.isChecked()
        s.data_dir = self.data_dir.text().strip() or s.data_dir
        s.limits = TestLimits(self.rms.value(), self.peak.value(), self.tmax.value(),
                              self.settle.value(), self.measure.value(), speeds)
        try:
            s.save()
            self.status.setText("Kaydedildi")
        except OSError as e:
            self.status.setText(f"Kaydedilemedi: {e}")
        self.changed.emit()
