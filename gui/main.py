#!/usr/bin/env python3
"""Motor Test İstasyonu – PC arayüzü (PySide6 + pyqtgraph).

Çalıştırma:  python main.py            (gui klasöründen)
Mimari:
  link.py        seri port / sanal cihaz, ayrı iş parçacığı, ping, komut + onay/tekrar
  protocol.py    paket oluşturma / ayrıştırma (README.md bölüm 4)
  sim_device.py  kart olmadan PIC taklidi ("Sanal cihaz" portu)
  test_runner.py otomatik test      health.py  sağlık takibi      settings.py  ayarlar
  widgets/       arayüz parçaları   style.qss  tema
Link ve otomatik test kendi iş parçacıklarında olay üretir; olaylar bir kuyruğa
konur ve arayüz iş parçacığında 30 ms'lik zamanlayıcıyla işlenir. Böylece seri
port ne yaparsa yapsın (takılma, kopma) arayüz donmaz.
"""
from __future__ import annotations

import os
import queue
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from PySide6.QtCore import QSize, Qt, QTimer                       # noqa: E402
from PySide6.QtGui import QFont, QFontDatabase                      # noqa: E402
from PySide6.QtWidgets import (QApplication, QHBoxLayout, QMainWindow, QMessageBox,  # noqa: E402
                               QScrollArea, QSplitter, QTabWidget, QVBoxLayout, QWidget)

import re                                                             # noqa: E402

import protocol as p                                                  # noqa: E402
from health import HealthStore, health_class                         # noqa: E402
from link import Link, LinkState                                      # noqa: E402
from settings import Settings                                         # noqa: E402
from test_runner import AutoTest                                      # noqa: E402
from widgets.autotest_tab import AutoTestTab                          # noqa: E402
from widgets.charts import LiveCharts                                 # noqa: E402
from widgets.common import setup_pyqtgraph                            # noqa: E402
from widgets.control import ControlPanel, SimPanel                    # noqa: E402
from widgets.health_tab import HealthTab                              # noqa: E402
from widgets.log_panel import LogPanel                                # noqa: E402
from widgets.settings_tab import SettingsTab                          # noqa: E402
from widgets.status_cards import StatusCards                          # noqa: E402

MONO_CANDIDATES = ["JetBrains Mono", "SF Mono", "Menlo", "Cascadia Mono", "Consolas",
                   "DejaVu Sans Mono", "Liberation Mono"]


def pick_mono_family() -> str:
    """Bilgisayarda gerçekten kurulu ilk sabit genişlikli font.

    style.qss'teki font-family listeleri bu tek adla değiştirilir: Qt listede olmayan
    bir font görünce bütün font takma adlarını tarar (açılışta uyarı + gecikme).
    """
    installed = set(QFontDatabase.families())
    for fam in MONO_CANDIDATES:
        if fam in installed:
            return fam
    return QFontDatabase.systemFont(QFontDatabase.FixedFont).family()


def load_stylesheet(path: Path, mono: str) -> str:
    qss = path.read_text(encoding="utf-8")
    return re.sub(r"font-family:[^;]*;", f'font-family: "{mono}";', qss)


ST_LOG_LEVEL = {"40": "alarm", "30": "alarm", "10": "warn", "20": "warn", "11": "warn"}


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Motor Test İstasyonu")
        self.settings = Settings.load()
        self.link = Link()
        self.events: queue.Queue = queue.Queue()
        self.link.add_listener(lambda *ev: self.events.put(("link",) + ev))
        self.test: AutoTest | None = None
        self._prev_t: p.TPacket | None = None
        self._prev_e: p.EPacket | None = None
        self._prev_rx = 0
        self._err_burst = 0
        self._last_err_log = 0.0

        root = QWidget()
        root.setObjectName("root")
        rl = QVBoxLayout(root)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(0)
        self.setCentralWidget(root)

        # --- üst çubuk ---
        from widgets.topbar import TopBar
        self.topbar = TopBar()
        self.topbar.refresh_ports(self.settings.last_port or None)
        self.topbar.connect_requested.connect(self.do_connect)
        self.topbar.disconnect_requested.connect(self.do_disconnect)
        rl.addWidget(self.topbar)

        # --- sekmeler + günlük (dikey bölücü) ---
        split = QSplitter(Qt.Vertical)
        split.setChildrenCollapsible(False)
        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(True)
        split.addWidget(self.tabs)
        self.logp = LogPanel()
        self.logp.ping_toggled.connect(self._ping_toggled)
        split.addWidget(self.logp)
        split.setStretchFactor(0, 1)
        split.setSizes([590, 170])
        rl.addWidget(split, 1)

        # Canlı izleme
        live = QWidget()
        ll = QHBoxLayout(live)
        ll.setContentsMargins(14, 14, 14, 8)
        ll.setSpacing(12)
        leftw = QWidget()
        lv = QVBoxLayout(leftw)
        lv.setContentsMargins(0, 0, 4, 0)
        lv.setSpacing(12)
        self.control = ControlPanel(self.settings.pwm_max, self.settings.pwm_min)
        self.control.command.connect(self.send)
        self.control.install_shortcuts(self)
        lv.addWidget(self.control)
        self.simpanel = SimPanel(self.link.sim_faults)
        self.simpanel.reset_requested.connect(self._sim_reset)
        self.simpanel.hide()
        lv.addWidget(self.simpanel)
        lv.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidget(leftw)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(318)
        ll.addWidget(scroll)
        rv = QVBoxLayout()
        rv.setSpacing(10)
        self.cards = StatusCards(self.settings)
        rv.addWidget(self.cards)
        self.charts = LiveCharts(self.settings)
        rv.addWidget(self.charts, 1)
        ll.addLayout(rv, 1)
        self.tabs.addTab(live, "Canlı izleme")

        self.autotab = AutoTestTab(self.settings)
        self.autotab.start_requested.connect(self.start_test)
        self.autotab.cancel_requested.connect(lambda: self.test and self.test.cancel())
        self.autotab.motor_changed.connect(self._motor_changed)
        self.tabs.addTab(self.autotab, "Otomatik test")
        self.healthtab = HealthTab(self.settings)
        self.tabs.addTab(self.healthtab, "Sağlık")
        self.settab = SettingsTab(self.settings)
        self.settab.changed.connect(self._settings_changed)
        self.tabs.addTab(self.settab, "Ayarlar")

        # --- zamanlayıcılar ---
        self.pump = QTimer(self, interval=30)
        self.pump.timeout.connect(self._pump)
        self.pump.start()
        self.sec = QTimer(self, interval=1000)
        self.sec.timeout.connect(self._each_second)
        self.sec.start()

        self.logp.add("info", "Arayüz hazır. Port seçip 'Bağlan'a basın (kart yoksa 'Sanal cihaz').")
        self.resize(1280, 800)
        self.setMinimumSize(QSize(1100, 700))

    # ------------------------------------------------------------------
    # Bağlantı
    def do_connect(self, port: str):
        s = self.settings
        self.link.auto_reconnect = s.auto_reconnect
        self.link.ping_enabled = self.logp.ping.isChecked()
        self.link.sim_kwargs = {"pwm_max": s.pwm_max, "temp_rises_with_adc": s.temp_rises_with_adc}
        self.charts.clear()
        self.cards.clear()
        self._prev_t = self._prev_e = None
        self._prev_rx = 0
        self.link.connect(port)
        s.last_port = port
        try:
            s.save()
        except OSError:
            pass

    def do_disconnect(self):
        if self.test and self.test.running:
            self.test.cancel("Bağlantı kullanıcı tarafından kesildi")
        self._stop_motor_quietly()
        self.link.disconnect()

    def _stop_motor_quietly(self):
        """Kesmeden/kapatmadan önce motoru durdur (PIC'in bekçisi de 1 s'de durdurur)."""
        t = self.link.last_t
        if self.link.state == LinkState.CONNECTED and t is not None and not t.estop and t.speed > 0:
            try:
                self.link.send_command(p.cmd_dir("S")).result(timeout=0.5)
            except Exception:
                pass

    def send(self, body: str, coalesce: bool = False):
        self.link.send_command(body, coalesce=coalesce)

    def _ping_toggled(self, on):
        self.link.ping_enabled = on
        self.logp.add("warn" if not on else "info",
                      "Ping KAPALI: PIC 1 s sonra bağlantı koptu sayıp motoru durduracak" if not on
                      else "Ping açık (200 ms)")

    def _sim_reset(self):
        sim = self.link.sim
        if sim:
            sim.pic_reset()

    # ------------------------------------------------------------------
    # Olay kuyruğu (arayüz iş parçacığı)
    def _pump(self):
        n_err = 0
        for _ in range(3000):
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                break
            src, kind, *args = ev
            if src == "test":
                self._on_test_event(kind, args[0])
                continue
            if kind == "packet":
                self._on_packet(*args)
            elif kind == "state":
                self._on_state(*args)
            elif kind == "command":
                self._on_command(args[0])
            elif kind == "parse_error":
                n_err += 1
                e = args[0]
                now = time.monotonic()
                if now - self._last_err_log > 1.0 or self._err_burst < 3:
                    if now - self._last_err_log > 1.0:
                        self._err_burst = 0
                    self._err_burst += 1
                    self._last_err_log = now
                    raw = e.raw.strip()[:40]
                    self.logp.add("warn", f"Bozuk paket atıldı ({e.kind}): {e}  «{raw}»")
            elif kind == "log":
                self.logp.add(*args)
        if self.tabs.currentIndex() == 0:
            self.charts.refresh()

    def _on_state(self, st: LinkState, msg: str):
        self.topbar.set_state(st, msg)
        online = st == LinkState.CONNECTED
        self.control.set_online(online, st in (LinkState.CONNECTED, LinkState.STALE))
        self.autotab.set_online(online)
        self.simpanel.setVisible(self.link.is_sim and st != LinkState.DISCONNECTED)
        lvl = {LinkState.CONNECTED: "ok", LinkState.STALE: "warn", LinkState.RECONNECTING: "alarm",
               LinkState.DISCONNECTED: "info", LinkState.CONNECTING: "info"}[st]
        self.logp.add(lvl, f"Bağlantı: {st.value}" + (f" ({msg})" if msg else ""))
        if st == LinkState.CONNECTED:
            self.topbar.set_firmware(self.link.firmware)
        if st in (LinkState.DISCONNECTED, LinkState.RECONNECTING):
            self.cards.clear()
            self.control.clear_t()
            self._prev_t = None
        if st == LinkState.DISCONNECTED:
            self.topbar.set_firmware("")

    def _on_packet(self, pkt, t):
        if isinstance(pkt, p.VPacket):
            self.charts.add_v(t, pkt.g)
        elif isinstance(pkt, p.TPacket):
            self.cards.update_t(pkt)
            self.control.set_from_t(pkt)
            self.charts.add_t(t, pkt)
            self._t_changes(pkt)
        elif isinstance(pkt, p.EPacket):
            self._on_e(pkt)
        elif isinstance(pkt, p.IPacket):
            self.topbar.set_firmware(pkt.text)
            # PIC yeniden başladı: hız/yön sıfırlandı, kullanıcı yeniden başlatmalı
            self.control.slider.blockSignals(True)
            self.control.slider.setValue(0)
            self.control.slider.blockSignals(False)
            self.control._update_labels()
            self._prev_e = None

    def _t_changes(self, t: p.TPacket):
        prev = self._prev_t
        self._prev_t = t
        if prev is None:
            return
        if t.status != prev.status and (t.status in ST_LOG_LEVEL or prev.status in ST_LOG_LEVEL):
            if t.status in ST_LOG_LEVEL:
                self.logp.add(ST_LOG_LEVEL[t.status], f"Durum {t.status}: {t.status_text}")
            else:
                self.logp.add("ok", f"Durum {t.status}: {t.status_text} (önceki: {p.STATUS_TEXT.get(prev.status)})")
        for bit, on, off, lvl in ((p.FLAG_SENSOR_OK, "MPU6050 sensörü yeniden çalışıyor",
                                   "MPU6050 sensörü 2 s'den uzun süredir yok!", "warn"),
                                  (p.FLAG_LINK_LOST, "PIC bağlantı kopması bildirdi (bekçi motoru durdurdu)",
                                   "PIC bağlantıyı yeniden görüyor – motor yeniden başlatılmalı", "warn"),
                                  (p.FLAG_ESTOP, "ACİL STOP KİLİDİ kuruldu", "Acil stop kilidi açıldı", "alarm")):
            a, b = bool(prev.flags & bit), bool(t.flags & bit)
            if a != b:
                if bit == p.FLAG_SENSOR_OK:
                    self.logp.add("ok" if b else lvl, on if b else off)
                else:
                    self.logp.add(lvl if b else "ok", on if b else off)
        if t.tx_drop and not prev.tx_drop:
            self.logp.add("warn", "PIC TX tamponu doldu, paket atlandı (bayrak bit4)")

    def _on_e(self, e: p.EPacket):
        prev = self._prev_e
        self._prev_e = e
        for key, now_v, name in (("e_cs", e.cs_err, "sağlama"), ("e_uart", e.uart_err, "UART"),
                                 ("e_i2c", e.i2c_err, "I2C"), ("e_tx", e.tx_drop, "TX atlanan")):
            d = 0 if prev is None else max(0, now_v - getattr(prev, {"e_cs": "cs_err", "e_uart": "uart_err",
                                                                     "e_i2c": "i2c_err", "e_tx": "tx_drop"}[key]))
            sat = "+" if now_v >= 255 else ""
            self.logp.set_val(key, f"{now_v}{sat}  (Δ {d})", "warn" if d else None)

    def _on_command(self, r):
        if r.message == "yerine yenisi gönderildi":
            return
        if r.ok:
            extra = f", {r.attempts}. denemede" if r.attempts > 1 else ""
            rtt = f"{r.rtt_ms:.0f} ms" if r.rtt_ms is not None else ""
            lvl = "warn" if r.attempts > 1 else "ok"
            self.logp.add(lvl, f"${r.body} → $K,{r.kind}  ({rtt}{extra})")
        else:
            code = f" [$N,{r.nak}]" if r.nak else ""
            self.logp.add("alarm", f"${r.body} BAŞARISIZ{code}: {r.message}")
            if r.body == p.CMD_ESTOP:
                QMessageBox.critical(self, "Acil stop gönderilemedi",
                                     f"Acil stop komutu onaylanmadı:\n{r.message}\n\n"
                                     "Karttaki ACİL STOP butonunu kullanın!")

    def _each_second(self):
        st = self.link.stats
        if self.link.state in (LinkState.CONNECTED, LinkState.STALE):
            rate = st.rx_packets - self._prev_rx
            self.topbar.rate.setText(f"{rate:3d} paket/s")
            self.logp.set_val("rate", f"{rate}", "warn" if rate < 90 else None)
        else:
            self.logp.set_val("rate", "—")
        self._prev_rx = st.rx_packets
        sg = self.link.sensor
        # Kısa (< 2 s) MPU6050 kesintileri günlüğe tek tek yazılmaz, burada sayılır.
        self.logp.set_val("sens", f"{sg.glitches}  ({sg.dropped_v} $V atıldı)",
                          "alarm" if sg.lost else ("warn" if sg.glitches else None))
        self.logp.set_val("cs", f"{st.checksum_errors}", "warn" if st.checksum_errors else None)
        self.logp.set_val("fmt", f"{st.format_errors}", "warn" if st.format_errors else None)
        self.logp.set_val("cmd", f"{st.cmd_sent} / {st.cmd_retries} / {st.cmd_failed}",
                          "alarm" if st.cmd_failed else ("warn" if st.cmd_retries else None))
        nk = st.nak_count
        self.logp.set_val("nak", " · ".join(str(nk.get(i, 0)) for i in (1, 2, 3, 4)),
                          "warn" if nk else None)

    # ------------------------------------------------------------------
    # Otomatik test
    def start_test(self):
        if self.test and self.test.running:
            return
        self._motor_changed(self.autotab.name.text().strip(), self.autotab.serial.text().strip())
        self.autotab.set_running(True)
        self.logp.add("info", f"Otomatik test başladı: {self.settings.motor_name or '(isimsiz)'} "
                              f"{self.settings.motor_serial}")
        self.test = AutoTest(self.link, self.settings, lambda k, d: self.events.put(("test", k, d)))
        self.test.start()

    def _on_test_event(self, kind, data):
        if kind == "progress":
            self.autotab.on_progress(data)
        elif kind == "step":
            self.autotab.add_step(data)
            self.logp.add("ok" if data.passed else "warn",
                          f"Test adımı {data.name}: RMS {data.rms:.4f} g, tepe {data.peak:.3f} g, "
                          f"{data.temp_max_c:.1f} °C → {'GEÇTİ' if data.passed else 'KALDI'}")
        elif kind == "done":
            path = None
            if not data.aborted:
                try:
                    path = HealthStore(self.settings.data_dir).save(data)
                except OSError as e:
                    self.logp.add("alarm", f"Test kaydedilemedi: {e}")
            self.autotab.show_result(data, path)
            lvl = "warn" if data.aborted else ("ok" if data.passed else "alarm")
            msg = f"Otomatik test: {data.verdict}"
            if data.aborted:
                msg += f" – {data.abort_reason}"
            if data.health_pct is not None:
                msg += f" · sağlık %{data.health_pct:.0f} ({health_class(data.health_pct)[0]})"
            self.logp.add(lvl, msg)
            from health import motor_key
            self.healthtab.refresh_motors(motor_key(data.motor_name, data.motor_serial))

    def _motor_changed(self, name, serial):
        self.settings.motor_name, self.settings.motor_serial = name, serial
        try:
            self.settings.save()
        except OSError:
            pass

    def _settings_changed(self):
        s = self.settings
        self.control.set_pwm_max(s.pwm_max, s.pwm_min)
        self.charts.update_thresholds()
        self.autotab.refresh_limits()
        self.healthtab.refresh_motors()
        self.link.auto_reconnect = s.auto_reconnect
        sim = self.link.sim
        if sim:
            sim.device.pwm_max = s.pwm_max
            sim.device.rises = s.temp_rises_with_adc
        self.logp.add("info", f"Ayarlar kaydedildi (PWM_MAX {s.pwm_max}, kalkış PWM {s.pwm_min}, β {s.beta:.0f}, "
                              f"{'ADC↑ ısınınca' if s.temp_rises_with_adc else 'ADC↓ ısınınca'})")

    def closeEvent(self, ev):
        if self.test and self.test.running:
            self.test.cancel("Program kapatıldı")
            self.test.join(2)
        self._stop_motor_quietly()
        self.link.disconnect()
        super().closeEvent(ev)


def main():
    os.environ.setdefault("QT_ENABLE_HIGHDPI_SCALING", "1")
    app = QApplication(sys.argv)
    app.setApplicationName("Motor Test İstasyonu")
    app.setStyle("Fusion")
    f = QFont()
    f.setPointSize(10 if sys.platform.startswith("win") else 13)
    app.setFont(f)
    qss = HERE / "style.qss"
    if qss.exists():
        app.setStyleSheet(load_stylesheet(qss, pick_mono_family()))
    setup_pyqtgraph()
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
