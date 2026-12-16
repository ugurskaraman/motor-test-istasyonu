"""protocol.py birim testleri: PROTOCOL.md örnekleri, bozuk ve yarım paketler."""
import re
from pathlib import Path

import pytest

import protocol as p
from protocol import ParseError, StreamParser

DOC = Path(__file__).resolve().parents[2] / "docs" / "PROTOCOL.md"


def doc_packets():
    text = DOC.read_text(encoding="utf-8")
    return sorted(set(re.findall(r"\$[A-Z](?:,[^*$`\n]*)?\*[0-9A-Fa-f]{2}", text)))


# --- PROTOCOL.md'deki her örnek paket ------------------------------------
EXPECT_ERROR = {"$Q*51": "unknown", "$S,300*4C": "format"}


def test_doc_has_examples():
    pk = doc_packets()
    assert len(pk) >= 30, pk
    assert "$I,MOTOR TEST v0.3*63" in pk


@pytest.mark.parametrize("frame", doc_packets())
def test_doc_examples(frame):
    body, cs = frame[1:].split("*")
    assert p.checksum(body) == int(cs, 16), "dokümandaki sağlama yanlış"
    assert p.make_packet(body) == (frame + "\r\n").encode()
    if frame in EXPECT_ERROR:
        with pytest.raises(ParseError) as ei:
            p.parse_packet(frame)
        assert ei.value.kind == EXPECT_ERROR[frame]
    else:
        p.parse_packet(frame)
        p.parse_packet(frame + "\r\n")


def test_checksum_example_from_doc():
    assert p.checksum("S,128") == 0x44
    assert p.make_packet("S,128") == b"$S,128*44\r\n"


def test_decode_values():
    v = p.parse_packet("$V,1234,FEDC,2000*78")
    assert (v.x, v.y, v.z) == (0x1234, -292, 8192)
    assert v.g[2] == pytest.approx(1.0)
    assert v.g[1] == pytest.approx(-0.0356, abs=1e-3)
    t = p.parse_packet("$T,087,000,B,40,07*36")
    assert t.temp_raw == 87 and t.speed == 0 and t.direction == "B" and t.status == "40"
    assert t.sensor_ok and t.link_lost and t.estop and not t.overtemp
    assert t.status_text == "ACİL STOP KİLİDİ"
    assert p.parse_packet("$T,087,000,S,20,13*24").tx_drop
    assert p.parse_packet("$T,201,102,F,10,09*36").overtemp
    e = p.parse_packet("$E,03,01,05,0C*31")
    assert (e.cs_err, e.uart_err, e.i2c_err, e.tx_drop) == (3, 1, 5, 12)
    assert p.parse_packet("$I,MOTOR TEST v0.3*63").text == "MOTOR TEST v0.3"
    assert p.parse_packet("$N,3*51").code == 3
    assert "kilidi" in p.parse_packet("$N,3*51").text


def test_builders_roundtrip():
    for body in (p.body_v(-1, 32767, -32768), p.body_t(255, 204, "R", "03", 0x1F),
                 p.body_e(0, 255, 300, 7), p.cmd_speed(0), p.cmd_speed(255),
                 p.cmd_dir("f"), p.CMD_ESTOP, p.CMD_UNLOCK, p.CMD_PING):
        p.parse_packet(p.make_packet(body))
    assert p.body_e(0, 255, 300, 7) == "E,00,FF,FF,07"   # 255'te doyar
    assert p.parse_packet(p.make_packet(p.body_v(-1, 0, 0))).x == -1
    with pytest.raises(ValueError):
        p.cmd_speed(256)
    with pytest.raises(ValueError):
        p.cmd_dir("Q")
    assert len(p.cmd_speed(5)) <= p.CMD_MAX_BODY
    assert p.cmd_speed(5) == "S,005"


def test_lowercase_checksum_accepted():
    assert p.parse_packet("$D,F*2e") == p.DirCmd("F")


# --- Bozuk paketler -------------------------------------------------------
@pytest.mark.parametrize("frame,kind", [
    ("$S,128*45", "checksum"),            # yanlış sağlama
    ("$V,1234,FEDC,2001*78", "checksum"),  # tek bit hatası
    ("$S,128*4G", "format"),              # sağlama hex değil
    ("$S,128*4", "format"),               # tek hane sağlama
    ("$S,128", "incomplete"),             # '*' yok
    ("S,128*44", "format"),               # '$' yok
])
def test_bad_frames(frame, kind):
    with pytest.raises(ParseError) as ei:
        p.parse_packet(frame)
    assert ei.value.kind == kind


@pytest.mark.parametrize("body", [
    "S,5", "S,0128", "S,300", "S,12a", "X,1", "D,Q", "D,", "D",
    "V,1234,FEDC", "V,1234,FEDC,20000", "V,12G4,FEDC,2000", "V,1234,fedc,2000",
    "T,087,128,F,00", "T,087,128,Q,00,01", "T,87,128,F,00,01", "T,256,128,F,00,01",
    "E,03,01,05", "E,3,01,05,0C", "K,Z", "K", "N,5", "N,12", "I", "S128", "",
])
def test_format_errors(body):
    with pytest.raises(ParseError) as ei:
        p.parse_packet(p.make_packet(body))
    assert ei.value.kind == "format"
    assert ei.value.nak_code == 4


def test_unknown_type():
    with pytest.raises(ParseError) as ei:
        p.parse_packet(p.make_packet("Q"))
    assert ei.value.kind == "unknown" and ei.value.nak_code == 2


# --- Akış ayrıştırıcı: gürültü, yarım paket, bölünmüş okuma --------------
def _ok(items):
    return [i for i in items if not isinstance(i, ParseError)]


def _err(items):
    return [i for i in items if isinstance(i, ParseError)]


def test_stream_basic_and_split_reads():
    data = b"$V,0000,0000,0000*7A\r\n$T,087,128,F,00,01*3B\r\n$K,S*34\r\n"
    sp = StreamParser()
    out = []
    for i in range(len(data)):            # bayt bayt besle
        out += sp.feed(data[i:i + 1])
    assert [type(o).__name__ for o in out] == ["VPacket", "TPacket", "KPacket"]
    assert sp.stats.packets == 3 and sp.stats.checksum_errors == 0


def test_stream_noise_ignored():
    sp = StreamParser()
    out = sp.feed(b"\x00\xff garbage\r\n\r\n$K,D*23\r\nxx")
    assert out == [p.KPacket("D")]
    assert sp.stats.noise_bytes > 0 and sp.stats.format_errors == 0


def test_stream_half_packet_then_new_dollar():
    sp = StreamParser()
    out = sp.feed(b"$V,0000,00$K,X*3F\r\n")
    assert len(_err(out)) == 1 and _err(out)[0].kind == "incomplete"
    assert _ok(out) == [p.KPacket("X")]


def test_stream_truncated_by_newline():
    sp = StreamParser()
    out = sp.feed(b"$T,087,128,F\r\n$N,4*56\r\n")
    assert [e.kind for e in _err(out)] == ["incomplete"]
    assert _ok(out) == [p.NPacket(4)]


def test_stream_missing_crlf():
    sp = StreamParser()
    out = sp.feed(b"$K,S*34$K,D*23$P*50")
    assert _ok(out) == [p.KPacket("S"), p.KPacket("D"), p.SimpleCmd("P")]


def test_stream_checksum_error_counted_and_recovers():
    sp = StreamParser()
    good = p.make_packet(p.body_v(100, -100, 8192))
    bad = bytearray(good)
    bad[4] ^= 0x01                        # tek bit hatası
    out = sp.feed(bytes(bad) + good + good)
    assert sp.stats.checksum_errors == 1
    assert len(_ok(out)) == 2


def test_stream_overflow():
    sp = StreamParser()
    out = sp.feed(b"$V," + b"A" * 500 + b"\r\n$K,R*35\r\n")
    assert _err(out)[0].kind == "overflow"
    assert _ok(out) == [p.KPacket("R")]


def test_stream_non_ascii_inside_frame():
    sp = StreamParser()
    out = sp.feed(b"$K,\xd3*23\r\n$K,D*23\r\n")
    assert len(_err(out)) == 1
    assert _ok(out) == [p.KPacket("D")]


def test_stream_random_corruption_never_crashes():
    import random
    rnd = random.Random(1)
    good = b"".join(p.make_packet(p.body_v(rnd.randint(-9000, 9000), 0, 8192)) for _ in range(500))
    noisy = bytearray(good)
    for _ in range(200):
        noisy[rnd.randrange(len(noisy))] = rnd.randrange(256)
    sp = StreamParser()
    out = []
    for i in range(0, len(noisy), 7):
        out += sp.feed(bytes(noisy[i:i + 7]))
    oks = _ok(out)
    assert 250 < len(oks) <= 500
    assert all(isinstance(o, p.VPacket) for o in oks)
    # bir paket ancak sağlaması tutarsa kabul edilir
    assert sp.stats.packets == len(oks)
