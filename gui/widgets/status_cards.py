"""Durum kartları: sıcaklık, hız, yön, durum kodu, bayraklar."""
from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QWidget

import protocol as p
from units import adc_to_celsius, pwm_to_percent
from .common import Card, Lamp, label, set_level


class ValueCard(Card):
    def __init__(self, title, unit=""):
        super().__init__(title, margins=(14, 10, 14, 10), spacing=2)
        row = QHBoxLayout()
        row.setSpacing(4)
        self.value = label("—", "bigValue")
        row.addWidget(self.value, 0, Qt.AlignBottom)
        self.unit = label(unit, "small")
        row.addWidget(self.unit, 0, Qt.AlignBottom)
        row.addStretch(1)
        self.body.addLayout(row)
        self.sub = label(" ", "small")
        self.body.addWidget(self.sub)

    def set(self, value, sub=None, level=None):
        self.value.setText(value)
        if sub is not None:
            self.sub.setText(sub)
        set_level(self.value, level or "none")
        set_level(self, level if level in ("warn", "alarm") else "none")


class StatusCards(QWidget):
    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)
        self.temp = ValueCard("Sıcaklık", "°C")
        self.speed = ValueCard("Anlık hız", "%")
        self.dir = ValueCard("Yön")
        self.status = ValueCard("Durum")
        self.status.value.setObjectName("midValue")
        self.status.value.setWordWrap(True)

        flags = Card("Bayraklar", margins=(14, 10, 14, 10), spacing=4)
        g = QGridLayout()
        g.setHorizontalSpacing(14)
        g.setVerticalSpacing(5)
        self.l_sensor = Lamp("Sensör")
        self.l_link = Lamp("Bağlantı")
        self.l_estop = Lamp("Acil stop")
        self.l_temp = Lamp("Sıcaklık")
        for i, w in enumerate((self.l_sensor, self.l_link, self.l_estop, self.l_temp)):
            g.addWidget(w, i // 2, i % 2)
        flags.body.addLayout(g)
        self.flags = flags

        lay.addWidget(self.temp, 2)
        lay.addWidget(self.speed, 2)
        lay.addWidget(self.dir, 2)
        lay.addWidget(self.status, 3)
        lay.addWidget(flags, 3)
        self.clear()

    def clear(self):
        self._prev_speed = None
        for c in (self.temp, self.speed, self.dir, self.status):
            c.set("—", " ")
        for l in (self.l_sensor, self.l_link, self.l_estop, self.l_temp):
            l.set("off")

    def _status_text(self, t: p.TPacket) -> str:
        """ss = 00 firmware'de "normal çalışma" demek; rampa sırasında da 00 gelir.
        Hızın gerçekten sabit olup olmadığını iki $T arasındaki farktan çıkarırız."""
        if t.status != "00":
            return t.status_text
        prev = self._prev_speed
        if t.speed == 0:
            return "Normal – motor duruyor"
        if prev is not None and t.speed > prev:
            return "Normal – hızlanıyor"
        if prev is not None and t.speed < prev:
            return "Normal – yavaşlıyor"
        return "Normal – sabit hız"

    def update_t(self, t: p.TPacket):
        s = self.settings
        c = adc_to_celsius(t.temp_raw, **s.ntc_kwargs())
        tl = "alarm" if t.status == "30" else ("warn" if t.overtemp else None)
        self.temp.set(f"{c:5.1f}", f"ham ADC {t.temp_raw:3d}", tl)
        pct = pwm_to_percent(t.speed, s.pwm_max, s.pwm_min)
        self.speed.set(f"{pct:5.1f}", f"PWM {t.speed:3d} / {s.pwm_max}",
                       "warn" if t.status == "10" else None)
        dl = "alarm" if t.direction == "B" else None
        self.dir.set(p.DIR_TEXT.get(t.direction, t.direction), f"D = {t.direction}", dl)
        lvl = p.STATUS_LEVEL.get(t.status, "warn")
        self.status.set(self._status_text(t), f"ss = {t.status}", lvl)
        self._prev_speed = t.speed
        self.l_sensor.set("ok" if t.sensor_ok else "alarm", "Sensör" if t.sensor_ok else "Sensör yok")
        self.l_link.set("alarm" if t.link_lost else "ok", "Bağlantı koptu" if t.link_lost else "Bağlantı")
        self.l_estop.set("alarm" if t.estop else "ok", "ACİL STOP" if t.estop else "Acil stop")
        if t.overtemp:
            self.l_temp.set("alarm" if t.status == "30" else "warn",
                            "Kritik sıcaklık" if t.status == "30" else "Aşırı sıcaklık")
        else:
            self.l_temp.set("ok", "Sıcaklık")
