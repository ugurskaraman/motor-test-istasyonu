"""Motor Test İstasyonu – seri protokol (README.md bölüm 4, protokol v0.3 ile birebir).

Paket biçimi:  $<tip>[,alan1,alan2,...]*<CS>\\r\\n
CS = '$' ile '*' ARASINDAKİ karakterlerin XOR'u, 2 haneli hex.

Bu modül Qt'den ve seri porttan bağımsızdır: hem arayüz (link.py) hem sanal
cihaz (sim_device.py) hem de pytest testleri aynı kodu kullanır.

Dayanıklılık (gürültülü hat):
  * '$' görülmeden gelen baytlar sessizce atlanır (PIC de böyle yapar).
  * Paket bitmeden yeni '$' gelirse yarım paket "biçim hatası" sayılır,
    yeni paket normal işlenir.
  * Paket, '*' ve iki sağlama hanesi gelince tamamlanmış sayılır; \\r\\n
    beklenmez (CRLF kaybolsa bile sonraki paket bozulmaz).
  * Çok uzun gövde (MAX_BODY) yarım bırakılır: hat koparsa tampon şişmez.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Union

BAUD = 38400
LSB_PER_G = 8192.0          # MPU6050 ±4 g (ACCEL_CONFIG = 0x08)
CMD_MAX_BODY = 16           # PC -> PIC gövde sınırı (PIC'in tamponu)
MAX_BODY = 64               # alıcı tarafında makul üst sınır

# --- Durum kodları ($T ss) -------------------------------------------------
STATUS_TEXT = {
    "00": "Normal",
    "01": "Yön değişiyor – yavaşlıyor",
    "02": "Yön değişiyor – bekleniyor",
    "03": "Yön değişti – hızlanıyor",
    "10": "Sıcaklık uyarısı – hız 102 ile sınırlı",
    "11": "Sensör yok (MPU6050 cevap vermiyor)",
    "20": "Bağlantı koptu (PIC 1 s paket almadı)",
    "30": "KRİTİK SICAKLIK – motor durdu",
    "40": "ACİL STOP KİLİDİ",
}
# Kart rengi için önem derecesi: ok / warn / alarm
STATUS_LEVEL = {
    "00": "ok", "01": "ok", "02": "ok", "03": "ok",
    "10": "warn", "11": "warn", "20": "warn",
    "30": "alarm", "40": "alarm",
}
DIR_TEXT = {"F": "İleri", "R": "Geri", "S": "Dur (serbest)", "B": "FREN"}

# Firmware sıcaklık eşikleri (ham ADC; firmware/src/main.asm bölüm 3e, README.md bölüm 3)
# TEMP_RISES_WITH_ADC -> (uyarı, kritik, çıkış)
TEMP_THRESHOLDS_RAW = {True: (196, 217, 188), False: (59, 38, 67)}

FLAG_SENSOR_OK = 0x01
FLAG_LINK_LOST = 0x02
FLAG_ESTOP = 0x04
FLAG_OVERTEMP = 0x08
FLAG_TX_DROP = 0x10

NAK_TEXT = {
    1: "Sağlama hatası (PIC paketi bozuk aldı)",
    2: "Bilinmeyen komut",
    3: "Reddedildi: acil stop kilidi / kritik sıcaklık / buton hâlâ basılı",
    4: "Biçim hatası (alan sayısı/uzunluğu, aralık dışı değer, yarım paket)",
}


# ---------------------------------------------------------------------------
# Sağlama ve paket oluşturma
# ---------------------------------------------------------------------------
def checksum(body: str) -> int:
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return cs


def make_packet(body: str) -> bytes:
    """'S,128' -> b'$S,128*44\\r\\n'"""
    return f"${body}*{checksum(body):02X}\r\n".encode("ascii")


# PC -> PIC komutları
def cmd_speed(value: int) -> str:
    if not 0 <= int(value) <= 255:
        raise ValueError("hız 0-255 olmalı")
    return f"S,{int(value):03d}"


def cmd_dir(d: str) -> str:
    d = d.upper()
    if d not in ("F", "R", "S"):
        raise ValueError("yön F/R/S olmalı")
    return f"D,{d}"


CMD_ESTOP = "X"
CMD_UNLOCK = "R"
CMD_PING = "P"


# PIC -> PC paketlerini oluşturma (sanal cihaz ve testler için)
def _h4(v: int) -> str:
    return f"{int(v) & 0xFFFF:04X}"


def body_v(x: int, y: int, z: int) -> str:
    return f"V,{_h4(x)},{_h4(y)},{_h4(z)}"


def body_t(temp_raw: int, speed: int, direction: str, status: str, flags: int) -> str:
    return f"T,{temp_raw:03d},{speed:03d},{direction},{status},{flags & 0xFF:02X}"


def body_e(cs_err: int, uart_err: int, i2c_err: int, tx_drop: int) -> str:
    c = [min(255, max(0, v)) for v in (cs_err, uart_err, i2c_err, tx_drop)]
    return "E," + ",".join(f"{v:02X}" for v in c)


# ---------------------------------------------------------------------------
# Paket tipleri
# ---------------------------------------------------------------------------
def s16(v: int) -> int:
    return v - 65536 if v >= 32768 else v


@dataclass(frozen=True)
class VPacket:          # ivme, 100 Hz
    x: int
    y: int
    z: int

    @property
    def g(self):
        return (self.x / LSB_PER_G, self.y / LSB_PER_G, self.z / LSB_PER_G)


@dataclass(frozen=True)
class TPacket:          # durum, 10 Hz
    temp_raw: int
    speed: int
    direction: str
    status: str
    flags: int

    sensor_ok = property(lambda s: bool(s.flags & FLAG_SENSOR_OK))
    link_lost = property(lambda s: bool(s.flags & FLAG_LINK_LOST))
    estop = property(lambda s: bool(s.flags & FLAG_ESTOP))
    overtemp = property(lambda s: bool(s.flags & FLAG_OVERTEMP))
    tx_drop = property(lambda s: bool(s.flags & FLAG_TX_DROP))

    @property
    def status_text(self) -> str:
        return STATUS_TEXT.get(self.status, f"Bilinmeyen durum ({self.status})")


@dataclass(frozen=True)
class EPacket:          # hata sayaçları, 1 Hz
    cs_err: int
    uart_err: int
    i2c_err: int
    tx_drop: int


@dataclass(frozen=True)
class IPacket:          # açılış
    text: str


@dataclass(frozen=True)
class KPacket:          # onay
    cmd: str


@dataclass(frozen=True)
class NPacket:          # ret
    code: int

    @property
    def text(self) -> str:
        return NAK_TEXT.get(self.code, f"Bilinmeyen ret kodu {self.code}")


# PC -> PIC (sanal cihaz bunları ayrıştırır)
@dataclass(frozen=True)
class SpeedCmd:
    value: int


@dataclass(frozen=True)
class DirCmd:
    direction: str


@dataclass(frozen=True)
class SimpleCmd:        # X, R, P
    kind: str


Packet = Union[VPacket, TPacket, EPacket, IPacket, KPacket, NPacket,
               SpeedCmd, DirCmd, SimpleCmd]


# ---------------------------------------------------------------------------
# Hatalar
# ---------------------------------------------------------------------------
class ParseError(Exception):
    """kind: 'checksum' | 'format' | 'unknown' | 'incomplete' | 'overflow'"""

    def __init__(self, kind: str, msg: str, raw: str = ""):
        super().__init__(msg)
        self.kind = kind
        self.raw = raw

    @property
    def nak_code(self) -> int:
        """PIC'in bu hataya vereceği $N kodu."""
        return {"checksum": 1, "unknown": 2}.get(self.kind, 4)

    def __repr__(self):
        return f"ParseError({self.kind!r}, {str(self)!r}, raw={self.raw!r})"


_HEX = set("0123456789ABCDEFabcdef")


def _is_hex(s: str, n: int) -> bool:
    return len(s) == n and all(c in _HEX for c in s) and s == s.upper()


def _is_dec(s: str, n: int) -> bool:
    return len(s) == n and s.isascii() and s.isdigit()


# ---------------------------------------------------------------------------
# Tek paket ayrıştırma
# ---------------------------------------------------------------------------
def split_frame(frame: str) -> str:
    """'$BODY*CS' (CRLF olabilir) -> BODY. Sağlamayı doğrular."""
    raw = frame
    frame = frame.strip("\r\n")
    if not frame.startswith("$"):
        raise ParseError("format", "'$' ile başlamıyor", raw)
    star = frame.find("*")
    if star < 0:
        raise ParseError("incomplete", "'*' yok (yarım paket)", raw)
    body, cs_txt = frame[1:star], frame[star + 1:]
    if "$" in body:
        raise ParseError("incomplete", "paket içinde yeni '$'", raw)
    if len(cs_txt) != 2 or not all(c in _HEX for c in cs_txt):
        raise ParseError("format", f"sağlama hanesi geçersiz: {cs_txt!r}", raw)
    if any(not (32 <= ord(c) < 127) for c in body):
        raise ParseError("checksum" if _xor(body) != int(cs_txt, 16) else "format",
                         "yazdırılamayan karakter", raw)
    if _xor(body) != int(cs_txt, 16):
        raise ParseError("checksum",
                         f"sağlama tutmuyor (beklenen {_xor(body):02X}, gelen {cs_txt.upper()})",
                         raw)
    return body


def _xor(body: str) -> int:
    cs = 0
    for ch in body.encode("latin-1", "replace"):
        cs ^= ch
    return cs


def decode_body(body: str, raw: str = "") -> Packet:
    """Sağlaması doğrulanmış gövdeyi tipine göre çözer."""
    if not body:
        raise ParseError("format", "boş gövde", raw)
    typ = body[0]
    rest = body[1:]
    fields = rest[1:].split(",") if rest.startswith(",") else None
    if rest and fields is None:
        raise ParseError("format", "tipten sonra ',' bekleniyordu", raw)
    fields = fields or []

    def need(n):
        if len(fields) != n:
            raise ParseError("format", f"{typ}: {n} alan bekleniyordu, {len(fields)} geldi", raw)

    if typ == "V":
        need(3)
        if not all(_is_hex(f, 4) for f in fields):
            raise ParseError("format", "V: alanlar 4 hane hex olmalı", raw)
        x, y, z = (s16(int(f, 16)) for f in fields)
        return VPacket(x, y, z)
    if typ == "T":
        need(5)
        t, h, d, ss, ff = fields
        if not (_is_dec(t, 3) and _is_dec(h, 3) and int(t) <= 255 and int(h) <= 255):
            raise ParseError("format", "T: sıcaklık/hız 3 hane ondalık olmalı", raw)
        if d not in DIR_TEXT:
            raise ParseError("format", f"T: geçersiz yön {d!r}", raw)
        if not (_is_hex(ss, 2) and _is_hex(ff, 2)):
            raise ParseError("format", "T: ss/ff 2 hane hex olmalı", raw)
        return TPacket(int(t), int(h), d, ss, int(ff, 16))
    if typ == "E":
        need(4)
        if not all(_is_hex(f, 2) for f in fields):
            raise ParseError("format", "E: alanlar 2 hane hex olmalı", raw)
        return EPacket(*(int(f, 16) for f in fields))
    if typ == "I":
        if not fields:
            raise ParseError("format", "I: metin yok", raw)
        return IPacket(",".join(fields))
    if typ == "K":
        need(1)
        if fields[0] not in ("S", "D", "X", "R"):
            raise ParseError("format", f"K: geçersiz komut {fields[0]!r}", raw)
        return KPacket(fields[0])
    if typ == "N":
        need(1)
        if not (len(fields[0]) == 1 and fields[0] in "1234"):
            raise ParseError("format", f"N: geçersiz kod {fields[0]!r}", raw)
        return NPacket(int(fields[0]))
    # --- PC -> PIC komutları ---
    if typ == "S":
        need(1)
        if not _is_dec(fields[0], 3) or int(fields[0]) > 255:
            raise ParseError("format", "S: 000-255 arası 3 hane olmalı", raw)
        return SpeedCmd(int(fields[0]))
    if typ == "D":
        need(1)
        if fields[0] not in ("F", "R", "S"):
            raise ParseError("format", "D: F/R/S olmalı", raw)
        return DirCmd(fields[0])
    if typ in ("X", "R", "P"):
        need(0)
        return SimpleCmd(typ)
    raise ParseError("unknown", f"bilinmeyen tip {typ!r}", raw)


def parse_packet(frame: Union[str, bytes]) -> Packet:
    """Tek tam paketi ('$...*CS[\\r\\n]') ayrıştırır, hata varsa ParseError."""
    if isinstance(frame, bytes):
        frame = frame.decode("latin-1")
    body = split_frame(frame)
    return decode_body(body, frame)


# ---------------------------------------------------------------------------
# Akış ayrıştırıcı (seri porttan gelen ham baytlar)
# ---------------------------------------------------------------------------
@dataclass
class ParserStats:
    packets: int = 0
    checksum_errors: int = 0
    format_errors: int = 0          # format + unknown + incomplete + overflow
    noise_bytes: int = 0            # '$' dışında atılan baytlar (CR/LF hariç)
    by_kind: dict = field(default_factory=dict)


class StreamParser:
    """Bayt akışını paketlere böler. feed() -> [Packet | ParseError, ...]

    Durum makinesi:
      BOŞTA   : '$' bekle (diğer baytlar gürültü)
      GÖVDE   : '*' gelene kadar biriktir ('$' -> yarım paket hatası)
      SAĞLAMA : 2 karakter daha, sonra paket biter
    """

    def __init__(self, max_body: int = MAX_BODY):
        self.max_body = max_body
        self.stats = ParserStats()
        self._buf: Optional[List[str]] = None   # None = boşta
        self._cs_left = 0

    def reset(self):
        self._buf = None
        self._cs_left = 0

    def _err(self, out, kind, msg, raw):
        e = ParseError(kind, msg, raw)
        if kind == "checksum":
            self.stats.checksum_errors += 1
        else:
            self.stats.format_errors += 1
        self.stats.by_kind[kind] = self.stats.by_kind.get(kind, 0) + 1
        out.append(e)

    def feed(self, data: Union[bytes, str]) -> list:
        if isinstance(data, bytes):
            data = data.decode("latin-1")
        out: list = []
        for ch in data:
            if ch == "$":
                if self._buf is not None:
                    self._err(out, "incomplete", "paket bitmeden yeni '$' geldi", "".join(self._buf))
                self._buf = ["$"]
                self._cs_left = 0
                continue
            if self._buf is None:
                if ch not in "\r\n":
                    self.stats.noise_bytes += 1
                continue
            if ch in "\r\n":
                # Sağlama hanelerinden önce satır bitti: yarım paket
                self._err(out, "incomplete", "paket yarım kaldı (satır sonu)", "".join(self._buf))
                self._buf = None
                continue
            self._buf.append(ch)
            if self._cs_left:
                self._cs_left -= 1
                if self._cs_left == 0:
                    frame = "".join(self._buf)
                    self._buf = None
                    try:
                        out.append(parse_packet(frame))
                        self.stats.packets += 1
                    except ParseError as e:
                        self._err(out, e.kind, str(e), frame)
            elif ch == "*":
                self._cs_left = 2
            elif len(self._buf) > self.max_body + 1:
                self._err(out, "overflow", "gövde çok uzun", "".join(self._buf))
                self._buf = None
        return out
