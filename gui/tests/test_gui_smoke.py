"""Arayüz duman testi (ekransız, offscreen): pencere kurulur, sanal cihaza bağlanır,
komutlar ve kısa bir otomatik test çalışır; hiçbir Qt yuvasında istisna olmamalı.
Görsel kontrol değildir."""
import os
import sys
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PySide6.QtWidgets")


def spin(app, sec, cond=None):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        app.processEvents()
        if cond and cond():
            return True
        time.sleep(0.01)
    return cond is None


def test_gui_smoke(tmp_path, monkeypatch):
    errors = []
    monkeypatch.setattr(sys, "excepthook", lambda *a: errors.append(a))
    import json
    import settings as st
    sf = tmp_path / "ayarlar.json"
    sf.write_text(json.dumps({"data_dir": str(tmp_path / "kayit")}), encoding="utf-8")
    monkeypatch.setattr(st, "SETTINGS_FILE", sf)
    import main as m
    from link import LinkState
    from sim_device import SIM_PORT
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    m.setup_pyqtgraph()
    w = m.MainWindow()
    w.settings.limits.settle_s, w.settings.limits.measure_s = 0.6, 0.6
    w.show()
    w.do_connect(SIM_PORT)
    assert spin(app, 3, lambda: w.link.state == LinkState.CONNECTED and w.link.last_t is not None)
    assert w.simpanel.isVisible()
    w.control.slider.setValue(50)
    w.control._dir("F")
    assert spin(app, 2, lambda: w.cards.status.value.text() == "Normal – hızlanıyor")
    from units import percent_to_pwm
    pwm50 = percent_to_pwm(50, w.settings.pwm_max, w.settings.pwm_min)
    assert w.control.pwm_lbl.text().split()[1] == str(pwm50)        # gerçek PWM gösterilir
    assert spin(app, 3, lambda: w.link.last_t.speed == pwm50)
    assert spin(app, 1, lambda: w.cards.status.value.text() == "Normal – sabit hız")
    # PIC hızı -> yüzde (ters eşleme); 39 PWM adımı 100 yüzdeye yayıldığı için ±1,5
    assert abs(float(w.cards.speed.value.text()) - 50) <= 1.5
    w.simpanel.unb.setValue(80)
    spin(app, 2.5)
    assert "baskın" in w.charts.c_fft.info.text()
    w.simpanel.unb.setValue(0)
    w.control.estop.click()
    assert spin(app, 2, lambda: not w.control.slider.isEnabled() and w.control.unlock.isEnabled())
    assert w.link.last_t.estop and w.cards.status.value.text() == "ACİL STOP KİLİDİ"
    w.control.unlock.click()
    assert spin(app, 2, lambda: not w.link.last_t.estop)
    for key in ("sensor_fail", "sensor_glitch", "line_noise", "rx_cut", "silent", "estop_button"):
        w.simpanel.checks[key].setChecked(True)
        spin(app, 1.4)
        w.simpanel.checks[key].setChecked(False)
        spin(app, 0.4)
    assert w.link.stats.checksum_errors > 0
    assert spin(app, 3, lambda: w.link.state == LinkState.CONNECTED)
    w.control.unlock.click()
    assert spin(app, 2, lambda: w.control.slider.isEnabled())
    w.logp.ping.setChecked(False)
    assert spin(app, 2.5, lambda: w.cards.status.value.text().startswith("Bağlantı koptu"))
    w.logp.ping.setChecked(True)
    w.simpanel.reset_btn.click()
    assert spin(app, 2, lambda: "SANAL" in w.topbar.fw.text())
    for i in range(w.tabs.count()):
        w.tabs.setCurrentIndex(i)
        spin(app, 0.2)
    w.settab.pwm_max.setValue(255)
    w.settab.apply()
    assert w.control.pwm_max == 255
    w.settab.pwm_max.setValue(204)
    w.settab.pwm_min.setValue(170)
    w.settab.apply()
    assert w.settings.pwm_min == 170 and w.control.pwm_min == 170
    w.settab.pwm_min.setValue(165)
    w.settab.apply()
    w.settings.limits.settle_s, w.settings.limits.measure_s = 0.6, 0.6
    w.autotab.name.setText("Duman")
    w.autotab.serial.setText("SMK-1")
    w.start_test()
    assert spin(app, 30, lambda: w.test and not w.test.running)
    spin(app, 0.5)
    assert w.autotab.verdict.text() == "GEÇTİ", w.autotab.summary.text()
    assert w.healthtab.motor.currentData() == "SMK-1"
    assert w.logp.log.toPlainText().count("\n") > 10
    assert list((tmp_path / "kayit" / "SMK-1").glob("*.json"))
    w.close()
    assert not errors, errors
