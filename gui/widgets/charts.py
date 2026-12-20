"""Canlı grafikler: titreşim (X/Y/Z, 10 s), FFT (son 2 s), sıcaklık (2 dk), hız."""
from __future__ import annotations

import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QWidget

import protocol as p
from units import adc_to_celsius, pwm_to_percent
from .common import (ACCENT, ALARM, MUTED, SERIES, WARN, Card, label, style_plot)

FS = 100.0


class Ring:
    """Sabit boyutlu numpy halka tampon (zaman + n kanal)."""

    def __init__(self, size, ch):
        self.t = np.full(size, np.nan)
        self.v = np.full((size, ch), np.nan)
        self.i = 0
        self.n = 0
        self.size = size

    def add(self, t, vals):
        self.t[self.i] = t
        self.v[self.i] = vals
        self.i = (self.i + 1) % self.size
        self.n = min(self.n + 1, self.size)

    def get(self, last=None):
        n = self.n if last is None else min(last, self.n)
        idx = (np.arange(self.i - n, self.i)) % self.size
        return self.t[idx], self.v[idx]

    def clear(self):
        self.t[:] = np.nan
        self.v[:] = np.nan
        self.i = self.n = 0


class ChartCard(Card):
    def __init__(self, title, ylabel="", xlabel=""):
        super().__init__(title, margins=(10, 8, 10, 6), spacing=4)
        self.pw = pg.PlotWidget()
        self.pi = style_plot(self.pw, ylabel, xlabel)
        self.pw.setMinimumHeight(150)
        self.body.addWidget(self.pw, 1)
        self.info = label("", "small")
        self.head.addWidget(self.info)


class LiveCharts(QWidget):
    def __init__(self, settings, parent=None):
        super().__init__(parent)
        self.settings = settings
        self.vib = Ring(1000, 3)          # 10 s @ 100 Hz
        self.tmp = Ring(1200, 1)          # 2 dk @ 10 Hz
        self.spd = Ring(1200, 1)
        self.target_pct = None
        self._frame = 0

        g = QGridLayout(self)
        g.setContentsMargins(0, 0, 0, 0)
        g.setSpacing(10)

        # --- titreşim ---
        self.c_vib = ChartCard("Titreşim (son 10 s)", "g", "s")
        self.c_vib.pi.setXRange(-10, 0, padding=0)
        self.c_vib.pi.addLegend(offset=(8, 4), labelTextColor=MUTED, brush=pg.mkBrush(21, 27, 35, 200))
        self.cv = {}
        for k in ("x", "y", "z"):
            # Hız için: 1 px kalem (Qt'nin hızlı yolu), yumuşatma kapalı, ekran genişliğinden
            # fazla nokta çizilmez ("peak" seyreltme titreşimin zarfını korur).
            c = self.c_vib.pi.plot(name=k.upper(), pen=pg.mkPen(SERIES[k], width=1), antialias=False)
            c.setDownsampling(auto=True, method="peak")
            c.setClipToView(True)
            self.cv[k] = c
        self.c_vib.pi.setYRange(-0.05, 0.05, padding=0)
        self._vib_lim = 0.05

        # --- FFT ---
        self.c_fft = ChartCard("Titreşim spektrumu (son 2 s)", "g", "Hz")
        self.c_fft.pi.setXRange(0, 50, padding=0)
        self.c_fft.pi.setYRange(0, 0.05)
        self.fft_curve = self.c_fft.pi.plot(pen=pg.mkPen(ACCENT, width=1.6),
                                            fillLevel=0, brush=pg.mkBrush(56, 189, 248, 40))
        self.fft_line = pg.InfiniteLine(angle=90, pen=pg.mkPen(WARN, width=1.2, style=Qt.DashLine))
        self.fft_text = pg.TextItem(color=WARN, anchor=(-0.05, 0))
        self.c_fft.pi.addItem(self.fft_line)
        self.c_fft.pi.addItem(self.fft_text)
        self.fft_line.hide()

        # --- sıcaklık ---
        self.c_tmp = ChartCard("Sıcaklık (son 2 dk)", "°C", "s")
        self.c_tmp.pi.setXRange(-120, 0, padding=0)
        self.c_tmp.pi.setYRange(15, 85, padding=0)
        self.tmp_curve = self.c_tmp.pi.plot(pen=pg.mkPen("#fb923c", width=1.8))
        self.l_warn = pg.InfiniteLine(angle=0, pen=pg.mkPen(WARN, width=1, style=Qt.DashLine),
                                      label="uyarı {value:.0f} °C",
                                      labelOpts=dict(color=WARN, position=0.08, anchors=[(0, 1), (0, 1)]))
        self.l_crit = pg.InfiniteLine(angle=0, pen=pg.mkPen(ALARM, width=1, style=Qt.DashLine),
                                      label="kritik {value:.0f} °C",
                                      labelOpts=dict(color=ALARM, position=0.08, anchors=[(0, 1), (0, 1)]))
        self.c_tmp.pi.addItem(self.l_warn)
        self.c_tmp.pi.addItem(self.l_crit)

        # --- hız ---
        self.c_spd = ChartCard("Hız (son 2 dk)", "%", "s")
        self.c_spd.pi.setXRange(-120, 0, padding=0)
        self.c_spd.pi.setYRange(0, 105, padding=0)
        self.spd_curve = self.c_spd.pi.plot(pen=pg.mkPen(ACCENT, width=1.8),
                                            fillLevel=0, brush=pg.mkBrush(56, 189, 248, 30))

        g.addWidget(self.c_vib, 0, 0)
        g.addWidget(self.c_fft, 0, 1)
        g.addWidget(self.c_tmp, 1, 0)
        g.addWidget(self.c_spd, 1, 1)
        g.setColumnStretch(0, 3)
        g.setColumnStretch(1, 2)
        self.update_thresholds()

    def update_thresholds(self):
        """Firmware eşiklerini (ham ADC) ayarlardaki NTC parametreleriyle °C'ye çevirip çizer."""
        s = self.settings
        warn_raw, crit_raw, _ = p.TEMP_THRESHOLDS_RAW[s.temp_rises_with_adc]
        self.warn_c = adc_to_celsius(warn_raw, **s.ntc_kwargs())
        self.crit_c = adc_to_celsius(crit_raw, **s.ntc_kwargs())
        self.l_warn.setValue(self.warn_c)
        self.l_crit.setValue(self.crit_c)

    # --- veri ---
    def add_v(self, t, g):
        self.vib.add(t, g)

    def add_t(self, t, pkt):
        s = self.settings
        self.tmp.add(t, [adc_to_celsius(pkt.temp_raw, **s.ntc_kwargs())])
        self.spd.add(t, [pwm_to_percent(pkt.speed, s.pwm_max, s.pwm_min)])

    def clear(self):
        for r in (self.vib, self.tmp, self.spd):
            r.clear()
        self.fft_line.hide()
        self.fft_text.setText("")

    # --- çizim (main'deki zamanlayıcıdan ~30 Hz) ---
    def refresh(self):
        now = time.monotonic()
        self._frame += 1
        t, v = self.vib.get()
        if len(t):
            x = t - now
            ac = v - np.nanmean(v, axis=0)          # yerçekimi / eğim çıkar
            for i, k in enumerate(("x", "y", "z")):
                self.cv[k].setData(x, ac[:, i])
            # eksen: içeriğe göre büyür, yavaşça küçülür (her karede zıplamasın)
            peak = float(np.nanmax(np.abs(ac))) if len(ac) > 1 else 0.0
            want = max(0.03, peak * 1.15)
            # Ölçek yalnızca belirgin değişince güncellenir: her karede eksen yeniden çizilmesin
            if want > self._vib_lim or want < self._vib_lim * 0.6:
                self._vib_lim = want * (1.0 if want > self._vib_lim else 1.2)
                self.c_vib.pi.setYRange(-self._vib_lim, self._vib_lim, padding=0)
            last1 = ac[-100:]
            rms = float(np.sqrt(np.nansum(np.nanmean(last1 ** 2, axis=0))))
            self.c_vib.info.setText(f"RMS {rms:.3f} g")
        else:
            for c in self.cv.values():
                c.setData([], [])
        if self._frame % 3 == 0:
            self._refresh_fft()
            for ring, curve, card, fmt in ((self.tmp, self.tmp_curve, self.c_tmp, "{:.1f} °C"),
                                           (self.spd, self.spd_curve, self.c_spd, "%{:.0f}")):
                tt, vv = ring.get()
                curve.setData(tt - now, vv[:, 0]) if len(tt) else curve.setData([], [])
                card.info.setText(fmt.format(vv[-1, 0]) if len(tt) else "")
            tt, vv = self.tmp.get()
            if len(tt):
                lo = min(np.nanmin(vv), self.warn_c) - 5
                hi = max(np.nanmax(vv), self.crit_c) + 12      # kritik etiketi için yer
                self.c_tmp.pi.setYRange(lo, hi, padding=0)

    def _refresh_fft(self):
        t, v = self.vib.get(last=200)
        if len(t) < 64:
            self.fft_curve.setData([], [])
            self.fft_line.hide()
            self.fft_text.setText("")
            self.c_fft.info.setText("")
            return
        ac = v - v.mean(axis=0)
        n = len(ac)
        nfft = 1024
        win = np.hanning(n)[:, None]
        spec = np.abs(np.fft.rfft(ac * win, n=nfft, axis=0)) * (2.0 / win.sum())   # tek taraflı genlik, g
        mag = np.sqrt((spec ** 2).sum(axis=1))
        f = np.fft.rfftfreq(nfft, 1.0 / FS)
        self.fft_curve.setData(f, mag)
        m = mag.copy()
        m[f < 1.0] = 0
        k = int(np.argmax(m))
        noise = np.median(m[f >= 1.0]) + 1e-9
        ymax = max(0.02, float(m.max()) * 1.25)
        self.c_fft.pi.setYRange(0, ymax, padding=0)
        if m[k] > 4 * noise and m[k] > 0.004:
            self.fft_line.setValue(f[k])
            self.fft_line.show()
            self.fft_text.setText(f"{f[k]:.1f} Hz\n{m[k]:.3f} g")
            self.fft_text.setPos(f[k], ymax * 0.98)
            self.c_fft.info.setText(f"baskın {f[k]:5.1f} Hz · {m[k]:.3f} g")
        else:
            self.fft_line.hide()
            self.fft_text.setText("")
            self.c_fft.info.setText("belirgin tepe yok")
