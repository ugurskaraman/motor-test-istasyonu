"""Sanal cihazla uçtan uca testler (arayüz açılmadan, gerçek zamanlı).

Link -> SimSerial -> SimDevice zinciri gerçek kodla çalışır; yalnızca otomatik
testin süreleri kısaltılır (oturma 0,7 s, ölçüm 0,8 s).
"""
import time

import pytest

import protocol as p
from health import HealthStore, health_class
from link import Link, LinkState
from settings import Settings, TestLimits
from sim_device import SIM_PORT, SimDevice, SimFaults
from test_runner import AutoTest


def wait_for(cond, timeout=3.0, step=0.02):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return False


@pytest.fixture
def link():
    L = Link()
    L.sim_kwargs = {"seed": 42}
    events = []
    L.add_listener(lambda kind, *a: events.append((kind, a)))
    L.events = events
    L.connect(SIM_PORT)
    assert wait_for(lambda: L.state == LinkState.CONNECTED and L.last_t is not None)
    yield L
    L.disconnect()


def cmd(L, body):
    return L.send_command(body).result(timeout=3)


def fast_settings(tmp_path):
    s = Settings()
    s.motor_name, s.motor_serial = "Test motoru", "SN-001"
    s.data_dir = str(tmp_path)
    s.limits = TestLimits(settle_s=0.7, measure_s=0.8)
    return s


def run_autotest(L, s, timeout=40):
    events = []
    t = AutoTest(L, s, lambda kind, data: events.append((kind, data)))
    t.start()
    t.join(timeout)
    assert not t.running, "test zamanında bitmedi"
    done = [d for k, d in events if k == "done"]
    assert len(done) == 1
    return done[0], events


# --------------------------------------------------------------------------
def test_connect_firmware_and_telemetry_rates(link):
    assert link.firmware.startswith("MOTOR TEST v1.0")
    n0 = link.stats.rx_packets
    counts = {}
    link.add_listener(lambda k, *a: k == "packet" and counts.__setitem__(
        type(a[0]).__name__, counts.get(type(a[0]).__name__, 0) + 1))
    time.sleep(2.0)
    assert 170 <= counts.get("VPacket", 0) <= 230          # 100 Hz
    assert 17 <= counts.get("TPacket", 0) <= 23             # 10 Hz
    assert 1 <= counts.get("EPacket", 0) <= 3               # 1 Hz
    t = link.last_t
    assert t.sensor_ok and not t.link_lost and t.status == "00"
    assert link.stats.checksum_errors == 0 and link.stats.rx_packets > n0


def test_commands_ack_and_nak(link):
    r = cmd(link, p.cmd_speed(128))
    assert r.ok and r.attempts == 1 and r.message == "onaylandı"
    assert cmd(link, p.cmd_dir("F")).ok
    assert wait_for(lambda: link.last_t.speed == 128 and link.last_t.direction == "F")
    # PWM_MAX'ta kesilir
    assert cmd(link, p.cmd_speed(255)).ok
    assert wait_for(lambda: link.last_t.speed == 204)
    # biçim hatası: tekrar edilmez, anlamlı mesaj
    r = cmd(link, "S,5")
    assert not r.ok and r.nak == 4 and r.attempts == 1 and "biçim" in r.message
    r = cmd(link, "Q")
    assert not r.ok and r.nak == 2


def test_safe_reversal_sequence(link):
    cmd(link, p.cmd_speed(100))
    cmd(link, p.cmd_dir("F"))
    assert wait_for(lambda: link.last_t.speed == 100)
    seen = []
    link.add_listener(lambda k, *a: k == "packet" and isinstance(a[0], p.TPacket) and seen.append(a[0]))
    cmd(link, p.cmd_dir("R"))
    assert wait_for(lambda: link.last_t.direction == "R" and link.last_t.speed == 100)
    codes = [t.status for t in seen]
    assert "01" in codes and "02" in codes and "03" in codes
    # yön pinleri yalnızca hız 0 iken değişir
    for a, b in zip(seen, seen[1:]):
        if a.direction != b.direction:
            assert a.speed == 0


def test_estop_lock_and_unlock(link):
    cmd(link, p.cmd_speed(150))
    cmd(link, p.cmd_dir("F"))
    assert wait_for(lambda: link.last_t.speed > 50)
    assert cmd(link, p.CMD_ESTOP).ok
    assert wait_for(lambda: link.last_t.status == "40")
    t = link.last_t
    assert t.estop and t.direction == "B" and t.speed == 0
    r = cmd(link, p.cmd_dir("F"))
    assert not r.ok and r.nak == 3 and "acil stop" in r.message
    assert cmd(link, p.cmd_speed(10)).nak == 3
    # RB0 basılıyken $R reddedilir
    link.sim_faults.estop_button = True
    r = cmd(link, p.CMD_UNLOCK)
    assert not r.ok and "buton" in r.message
    link.sim_faults.estop_button = False
    assert cmd(link, p.CMD_UNLOCK).ok
    assert wait_for(lambda: link.last_t.status == "00" and not link.last_t.estop)
    # motor kendiliğinden kalkmaz
    time.sleep(0.3)
    assert link.last_t.speed == 0 and link.last_t.direction == "S"


def test_watchdog(link):
    cmd(link, p.cmd_speed(150))
    cmd(link, p.cmd_dir("F"))
    assert wait_for(lambda: link.last_t.speed == 150)
    link.ping_enabled = False
    t0 = time.monotonic()
    assert wait_for(lambda: link.last_t.link_lost, timeout=2.5)
    # bekçi son geçerli paketten (son ping, kapatmadan ≤ 200 ms önce) 1 s sayar
    assert 0.75 <= time.monotonic() - t0 <= 1.4
    assert wait_for(lambda: link.last_t.status == "20")
    assert wait_for(lambda: link.last_t.speed == 0 and link.last_t.direction == "S", timeout=1.5)
    link.ping_enabled = True
    assert wait_for(lambda: not link.last_t.link_lost and link.last_t.status == "00")
    time.sleep(0.5)
    assert link.last_t.speed == 0          # yeni $S + $D gerekir


def test_retry_then_fail_when_pic_deaf(link):
    link.sim_faults.rx_cut = True
    t0 = time.monotonic()
    r = cmd(link, p.cmd_speed(50))
    dt = time.monotonic() - t0
    assert not r.ok and r.attempts == 4 and "yanıt gelmedi" in r.message
    assert 0.35 <= dt <= 0.8
    assert link.stats.cmd_retries >= 3
    link.sim_faults.rx_cut = False
    assert cmd(link, p.cmd_speed(50)).ok


def test_line_noise_counted_and_survived(link):
    link.sim_faults.line_noise = True
    oks = sum(cmd(link, p.cmd_speed(v)).ok for v in range(10, 40))
    assert wait_for(lambda: link.stats.checksum_errors > 0, timeout=10)
    link.sim_faults.line_noise = False
    assert oks >= 28                       # tekrar mekanizması gürültüyü örter
    assert link.state == LinkState.CONNECTED


def test_silent_device_goes_stale_and_recovers(link):
    link.sim_faults.silent = True
    assert wait_for(lambda: link.state == LinkState.STALE, timeout=2.0)
    r = cmd(link, p.cmd_speed(10))
    assert not r.ok
    link.sim_faults.silent = False
    assert wait_for(lambda: link.state == LinkState.CONNECTED, timeout=2.0)


def test_sensor_fail_status(link):
    """Kalıcı arıza: ilk 2 s gizlenir (kısa kesinti olabilir), sonra ss 11 / sensör yok."""
    seen_v = []
    link.add_listener(lambda k, *a: k == "packet" and isinstance(a[0], p.VPacket) and seen_v.append(a[0]))
    link.sim_faults.sensor_fail = True
    t0 = time.monotonic()
    assert wait_for(lambda: link.last_t_raw is not None and not link.last_t_raw.sensor_ok)
    n_v = len(seen_v)
    time.sleep(max(0.0, 1.6 - (time.monotonic() - t0)))
    assert link.last_t.sensor_ok and link.last_t.status != "11"      # henüz gizli
    assert wait_for(lambda: link.last_t.status == "11" and not link.last_t.sensor_ok)
    assert time.monotonic() - t0 > 2.0
    assert link.sensor.lost
    assert len(seen_v) - n_v <= 2 and all((v.x, v.y, v.z) != (0, 0, 0) for v in seen_v)
    link.sim_faults.sensor_fail = False
    assert wait_for(lambda: link.last_t.sensor_ok and not link.sensor.lost)


def test_sensor_glitches_hidden(link):
    """Ara ara 1 s'lik kesintiler: gösterilen $T hep sensör var, sıfır $V dinleyiciye ulaşmaz,
    kesintiler sayılır."""
    shown_t, vs = [], []

    def lis(kind, *a):
        if kind == "packet" and isinstance(a[0], p.TPacket):
            shown_t.append(a[0])
        elif kind == "packet" and isinstance(a[0], p.VPacket):
            vs.append(a[0])
    link.add_listener(lis)
    link.sim_faults.sensor_glitch = True
    try:
        assert wait_for(lambda: link.sensor.glitches >= 2, timeout=12.0)
    finally:
        link.sim_faults.sensor_glitch = False
    assert all(t.sensor_ok and t.status != "11" for t in shown_t)
    assert all((v.x, v.y, v.z) != (0, 0, 0) for v in vs)
    assert link.sensor.dropped_v >= 150 and not link.sensor.lost


def test_overheat_model_thresholds():
    """Zaman adımlı (hızlı) model testi: aşırı ısınma uyarı -> kritik -> $S reddi."""
    f = SimFaults(overheat=True)
    d = SimDevice(f, seed=1)
    d.feed(p.make_packet(p.cmd_speed(204)) + p.make_packet(p.cmd_dir("F")))
    seen = set()
    for i in range(100 * 120):                 # 120 s simüle
        if i % 20 == 0:
            d.feed(p.make_packet("P"))
        d.tick()
        seen.add(d._status())
        if d.temp_state == "crit":
            break
    assert "10" in seen and d.temp_state == "crit"
    d.out.clear()
    d.feed(p.make_packet(p.cmd_speed(100)))
    assert p.make_packet("N,3") in bytes(d.out)
    for _ in range(100):
        d.tick()
    assert d.target == 0


def test_autotest_pass_fail_and_health(link, tmp_path):
    s = fast_settings(tmp_path)
    store = HealthStore(s.data_dir)
    # 1) sağlam motor -> GEÇTİ, referans olur
    res, ev = run_autotest(link, s)
    assert not res.aborted, res.abort_reason
    assert res.passed, [st.reasons for st in res.steps]
    assert [st.name for st in res.steps] == ["İleri %25", "İleri %50", "İleri %100",
                                             "Geri %25", "Geri %50", "Geri %100"]
    for st in res.steps:
        assert st.n_samples >= 60
        assert st.rms < s.limits.rms_max_g
        assert abs(st.speed_mean - st.pwm) < 8
    # yerçekimi RMS'ye girmez (ortalama çıkarılmış)
    assert res.steps[0].rms < 0.05
    assert any(k == "progress" for k, _ in ev)
    store.save(res)
    assert res.health_pct == 100.0
    # 2) dengesizlik -> KALDI, FFT baskın frekansı dönme frekansında, sağlık düşer
    link.sim_faults.unbalance = 1.0
    res2, _ = run_autotest(link, s)
    link.sim_faults.unbalance = 0.0
    assert not res2.aborted and not res2.passed
    full = [st for st in res2.steps if st.pct == 100]
    assert all(not st.passed and any("RMS" in r for r in st.reasons) for st in full)
    expected_f = 47.0 * 204 / 255
    assert all(abs(st.dom_freq_hz - expected_f) < 3.0 for st in full)
    store.save(res2)
    assert res2.health_pct is not None and res2.health_pct < 60
    assert health_class(res2.health_pct)[1] == "alarm"
    hist = store.history(s.motor_name, s.motor_serial)
    assert [round(h) for _, h in hist][0] == 100 and len(hist) == 2
    files = list((tmp_path / "SN-001").iterdir())
    assert any(f.name == "gecmis.csv" for f in files)
    assert sum(f.suffix == ".json" for f in files) == 2


def test_autotest_aborts_on_estop(link, tmp_path):
    s = fast_settings(tmp_path)
    t = AutoTest(link, s, lambda *a: None)
    t.start()
    assert wait_for(lambda: link.last_t.speed > 20, timeout=3)
    cmd(link, p.CMD_ESTOP)
    t.join(5)
    assert not t.running
    assert t.result.aborted and "ACİL STOP" in t.result.abort_reason
    assert link.last_t.estop              # test kilidi açmaz
    cmd(link, p.CMD_UNLOCK)


def test_autotest_aborts_on_link_loss(link, tmp_path):
    s = fast_settings(tmp_path)
    t = AutoTest(link, s, lambda *a: None)
    t.start()
    assert wait_for(lambda: link.last_t.speed > 20, timeout=3)
    link.sim_faults.silent = True
    t.join(5)
    link.sim_faults.silent = False
    assert t.result.aborted and "Bağlantı" in t.result.abort_reason
    # bağlantı dönünce motor (PIC bekçisi sayesinde) durmuş olmalı
    assert wait_for(lambda: link.state == LinkState.CONNECTED, timeout=3)
    assert wait_for(lambda: link.last_t.speed == 0, timeout=3)


def test_autotest_refuses_when_locked(link, tmp_path):
    cmd(link, p.CMD_ESTOP)
    assert wait_for(lambda: link.last_t.estop)
    res, _ = run_autotest(link, fast_settings(tmp_path))
    assert res.aborted and "kilidi" in res.abort_reason
    cmd(link, p.CMD_UNLOCK)


def test_reconnect_after_disconnect(link):
    link.disconnect()
    assert link.state == LinkState.DISCONNECTED
    r = cmd(link, p.cmd_speed(10))
    assert not r.ok and r.message == "Bağlantı yok"
    link.connect(SIM_PORT)
    assert wait_for(lambda: link.state == LinkState.CONNECTED)
    assert cmd(link, p.cmd_speed(10)).ok
