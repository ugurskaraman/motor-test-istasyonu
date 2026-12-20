"""sensor_gate.SensorGate: kısa MPU6050 kesintilerinin 2 s gecikmeyle süzülmesi."""
import protocol as p
from sensor_gate import SensorGate
from sim_device import SimDevice, SimFaults

OK = p.FLAG_SENSOR_OK


def T(flags=OK, status="00", speed=180):
    return p.TPacket(127, speed, "F", status, flags)


def test_short_outage_is_counted_not_shown():
    g = SensorGate()
    assert g.update(T(), 0.0) is None
    for i in range(1, 11):                         # 1 s firmware kesintisi (ss 11)
        assert g.update(T(0, "11"), i * 0.1) is None
        v = g.view(T(0, "11"))
        assert v.sensor_ok and v.status == "00" and v.speed == 180
    assert g.update(T(), 1.1) == "glitch"
    assert g.glitches == 1 and not g.lost


def test_long_outage_reported_after_2s_then_restored():
    g = SensorGate()
    g.update(T(), 0.0)
    events = [g.update(T(0, "11"), 0.1 + i * 0.1) for i in range(25)]
    assert events.count("lost") == 1
    # kesinti 0.1 s'de başladı: 2.0 s dolmadan (indeks 19, Δ 1.9 s) söylenmez,
    # 2 s'yi geçen ilk $T'lerden birinde söylenir
    assert 20 <= events.index("lost") <= 21
    assert g.lost and not g.view(T(0, "11")).sensor_ok and g.view(T(0, "11")).status == "11"
    assert g.update(T(), 3.0) == "restored"
    assert g.glitches == 0


def test_higher_priority_status_never_hidden():
    g = SensorGate()
    g.update(T(0, "40"), 0.0)
    v = g.view(T(0 | p.FLAG_ESTOP, "40"))
    assert v.status == "40" and v.estop
    v = g.view(T(0 | p.FLAG_LINK_LOST, "20"))
    assert v.status == "20" and v.link_lost


def test_v_samples_dropped_during_outage():
    g = SensorGate()
    assert g.v_valid(p.VPacket(10, -5, 16384))
    assert not g.v_valid(p.VPacket(0, 0, 0))            # $T gelmeden önceki sıfırlar
    g.update(T(0, "11"), 0.0)
    assert not g.v_valid(p.VPacket(10, -5, 16384))
    g.update(T(), 0.5)
    assert g.v_valid(p.VPacket(10, -5, 16384))
    assert g.dropped_v == 2


def test_sim_glitch_scenario_like_firmware():
    """sensor_glitch: 1 s sensör yok (ss 11, $V sıfır), 1,5-4 s'de bir."""
    d = SimDevice(SimFaults(sensor_glitch=True), seed=3)
    down = []
    for _ in range(1000):                             # 10 s
        d.tick()
        down.append(d.sensor_down())
    starts = sum(1 for a, b in zip(down, down[1:]) if b and not a)
    assert 2 <= starts <= 6
    assert 0.2 < sum(down) / len(down) < 0.5
