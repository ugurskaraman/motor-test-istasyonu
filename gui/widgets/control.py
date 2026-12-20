"""Kontrol paneli (hız, yön, acil stop, kilit) ve sanal cihaz arıza paneli."""
from __future__ import annotations

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (QCheckBox, QGridLayout, QHBoxLayout, QPushButton, QSlider,
                               QWidget)

import protocol as p
from units import PWM_MIN_DEFAULT, percent_to_pwm
from .common import Card, label, set_level


class ControlPanel(Card):
    """Komutları `command` sinyaliyle main'e verir: (gövde, coalesce)."""
    command = Signal(str, bool)

    def __init__(self, pwm_max: int, pwm_min: int = PWM_MIN_DEFAULT, parent=None):
        super().__init__("Motor kontrol", parent)
        self.pwm_max = pwm_max
        self.pwm_min = pwm_min
        self._online = False
        self._locked = False

        row = QHBoxLayout()
        self.speed_val = label("%0", "bigValue")
        row.addWidget(self.speed_val)
        row.addStretch(1)
        self.pwm_lbl = label("", "small", align=Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(self.pwm_lbl)
        self.body.addLayout(row)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 100)
        self.slider.setSingleStep(1)
        self.slider.setPageStep(10)
        self.slider.valueChanged.connect(self._slider_changed)
        self.slider.sliderReleased.connect(self._send_speed)
        self.body.addWidget(self.slider)
        self._debounce = QTimer(self, singleShot=True, interval=150)
        self._debounce.timeout.connect(self._send_speed)

        dirs = QHBoxLayout()
        dirs.setSpacing(6)
        self.btn_f = QPushButton("▲  İleri")
        self.btn_r = QPushButton("▼  Geri")
        self.btn_s = QPushButton("■  Dur")
        for b, d in ((self.btn_f, "F"), (self.btn_r, "R"), (self.btn_s, "S")):
            b.setObjectName("dirButton")
            b.setCheckable(True)
            b.clicked.connect(lambda _=False, d=d: self._dir(d))
            dirs.addWidget(b)
        self.body.addLayout(dirs)

        self.body.addSpacing(4)
        self.estop = QPushButton("ACİL STOP")
        self.estop.setObjectName("estop")
        self.estop.setMinimumHeight(64)
        self.estop.clicked.connect(lambda: self.command.emit(p.CMD_ESTOP, False))
        self.body.addWidget(self.estop)

        self.unlock = QPushButton("Kilidi aç")
        self.unlock.setObjectName("unlock")
        self.unlock.clicked.connect(lambda: self.command.emit(p.CMD_UNLOCK, False))
        self.body.addWidget(self.unlock)
        self.lock_lbl = label("", "hint", align=Qt.AlignCenter)
        self.lock_lbl.setWordWrap(True)
        self.body.addWidget(self.lock_lbl)

        self._update_labels()
        self.set_online(False)

    def install_shortcuts(self, window: QWidget):
        sc = QShortcut(QKeySequence("Esc"), window)
        sc.setContext(Qt.WindowShortcut)
        sc.activated.connect(lambda: self.estop.isEnabled() and self.command.emit(p.CMD_ESTOP, False))

    # --------------------------------------------------------------
    def set_pwm_max(self, v: int, pwm_min: int = None):
        self.pwm_max = v
        if pwm_min is not None:
            self.pwm_min = pwm_min
        self._update_labels()

    def _pwm(self) -> int:
        return percent_to_pwm(self.slider.value(), self.pwm_max, self.pwm_min)

    def _update_labels(self):
        pct = self.slider.value()
        self.speed_val.setText(f"%{pct:<3d}")
        self.pwm_lbl.setText(f"PWM {self._pwm():3d} / {self.pwm_max}")

    def _slider_changed(self, _):
        self._update_labels()
        self._debounce.start()                 # sürüklerken de seyrek gönder (kuyrukta birleşir)

    def _send_speed(self):
        self._debounce.stop()
        if self._online and not self._locked:
            self.command.emit(p.cmd_speed(self._pwm()), True)

    def _dir(self, d: str):
        if d in ("F", "R"):
            self.command.emit(p.cmd_speed(self._pwm()), True)
        self.command.emit(p.cmd_dir(d), False)

    # --------------------------------------------------------------
    def set_online(self, online: bool, port_open: bool = None):
        """online: paket akıyor (komut verilebilir). port_open: acil stop her durumda denenebilsin."""
        self._online = online
        self._port_open = online if port_open is None else port_open
        self._apply()

    def set_from_t(self, t: p.TPacket):
        self._locked = t.estop
        for b, d in ((self.btn_f, "F"), (self.btn_r, "R"), (self.btn_s, "S")):
            b.setChecked(t.direction == d)
        if t.estop:
            self.lock_lbl.setText("KİLİTLİ – hareket komutları devre dışı")
            set_level(self.lock_lbl, "alarm")
        elif t.status == "30":
            self.lock_lbl.setText("Kritik sıcaklık – soğuyunca hızı yeniden gönderin")
            set_level(self.lock_lbl, "warn")
        elif t.link_lost:
            self.lock_lbl.setText("PIC bağlantı kopukluğu gördü – motoru yeniden başlatın")
            set_level(self.lock_lbl, "warn")
        else:
            self.lock_lbl.setText("")
        self._apply()

    def clear_t(self):
        self._locked = False
        for b in (self.btn_f, self.btn_r, self.btn_s):
            b.setChecked(False)
        self.lock_lbl.setText("")
        self._apply()

    def _apply(self):
        move = self._online and not self._locked
        for w in (self.slider, self.btn_f, self.btn_r, self.btn_s):
            w.setEnabled(move)
        self.estop.setEnabled(getattr(self, "_port_open", self._online))
        self.unlock.setEnabled(self._online and self._locked)
        set_level(self.unlock, "warn" if (self._online and self._locked) else "none")


class SimPanel(Card):
    """Sanal cihaz arıza senaryoları (yalnızca 'Sanal cihaz' bağlıyken görünür)."""
    reset_requested = Signal()

    def __init__(self, faults, parent=None):
        super().__init__("Sanal cihaz arızaları", parent, spacing=6)
        self.faults = faults
        row = QHBoxLayout()
        row.addWidget(label("Dengesizlik", None))
        self.unb = QSlider(Qt.Horizontal)
        self.unb.setRange(0, 100)
        self.unb_lbl = label("%0", "mono")
        self.unb_lbl.setMinimumWidth(36)
        self.unb.valueChanged.connect(self._unb)
        row.addWidget(self.unb, 1)
        row.addWidget(self.unb_lbl)
        self.body.addLayout(row)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        self.checks = {}
        # overheat: uyarı (~55 °C) ve kritik (~70 °C) eşiklerine tırmanır
        # sensor_fail: $V sıfır, ss 11, I2C hata sayacı artar
        # sensor_glitch: 1,5-4 s'de bir 1 s'lik kesinti (gerçek motordaki I2C gürültüsü)
        # line_noise: iki yönde bozuk bayt -> sağlama hataları, $N,1, tekrarlar
        # rx_cut: PIC PC'yi duymaz -> komutlar yanıtsız, 1 s sonra bekçi motoru durdurur
        # silent: PIC hiç göndermez (kablo çıktı) -> arayüz 1 s'de fark eder
        # estop_button: RB0 basılı -> kilit; basılıyken $R reddedilir
        items = [
            ("overheat", "Aşırı ısınma"),
            ("sensor_fail", "Sensör arızası"),
            ("sensor_glitch", "Sensör kesintileri"),
            ("line_noise", "Hat gürültüsü"),
            ("rx_cut", "PC→PIC kopuk"),
            ("silent", "PIC sessiz"),
            ("estop_button", "RB0 butonu basılı"),
        ]
        for i, (key, text) in enumerate(items):
            cb = QCheckBox(text)
            cb.toggled.connect(lambda v, k=key: setattr(self.faults, k, v))
            grid.addWidget(cb, i // 2, i % 2)
            self.checks[key] = cb
        self.body.addLayout(grid)
        self.reset_btn = QPushButton("PIC'i resetle ($I)")
        self.reset_btn.clicked.connect(self.reset_requested.emit)
        self.body.addWidget(self.reset_btn)
        self.sync()

    def _unb(self, v):
        self.faults.unbalance = v / 100.0
        self.unb_lbl.setText(f"%{v}")

    def sync(self):
        self.unb.setValue(int(round(self.faults.unbalance * 100)))
        for k, cb in self.checks.items():
            cb.blockSignals(True)
            cb.setChecked(bool(getattr(self.faults, k)))
            cb.blockSignals(False)
