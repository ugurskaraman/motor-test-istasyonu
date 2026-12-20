"""Seri bağlantı katmanı: port açma, okuma/ayrıştırma, ping, komut + onay/tekrar.

Bütün G/Ç tek bir arka plan iş parçacığında (thread) yapılır; arayüz hiçbir zaman
seri portu beklemez. Olaylar dinleyicilere (listener) bildirilir. Dinleyiciler IO
iş parçacığında çağrılır: arayüz bunları bir kuyruğa koyup kendi zamanlayıcısıyla
boşaltır (main.py), testler ise doğrudan kullanır. Qt'ye bağımlılık yoktur.

Komut akışı (README.md bölüm 4.4 ve 4.7):
  gönder -> $K,<tip> bekle (100 ms) -> gelmezse veya $N,1 gelirse tekrar gönder
  (en fazla 3 tekrar) -> yine olmazsa hata. $N,2/3/4 tekrar edilmez (tekrar
  göndermek sonucu değiştirmez), anlamıyla birlikte hemen bildirilir.
Bağlantı durumu:
  KAPALI -> BAĞLANIYOR -> BAĞLI (paket akıyor) <-> SESSİZ (1 s paket yok)
  Port hatası (kablo çekildi) -> KOPTU; otomatik yeniden bağlanma açıksa aynı port
  her saniye yeniden denenir (YENİDEN BAĞLANIYOR).
"""
from __future__ import annotations

import sys
import threading
import time
from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional

import protocol as p
from sensor_gate import SensorGate
from sim_device import SIM_PORT, SimFaults, SimSerial

ACK_TIMEOUT = 0.100
MAX_RETRIES = 3
PING_PERIOD = 0.200
STALE_AFTER = 1.0
RECONNECT_PERIOD = 1.0


class LinkState(Enum):
    DISCONNECTED = "Bağlı değil"
    CONNECTING = "Bağlanıyor…"
    CONNECTED = "Bağlı"
    STALE = "PIC yanıt vermiyor"
    RECONNECTING = "Bağlantı koptu – yeniden deneniyor"


CMD_NAMES = {"S": "Hız", "D": "Yön", "X": "Acil stop", "R": "Kilit aç"}


def list_ports():
    """[(cihaz, açıklama)], başta sanal cihaz."""
    out = [(SIM_PORT, "Sanal cihaz (PIC taklidi)")]
    try:
        from serial.tools import list_ports as lp
        for pinfo in sorted(lp.comports(), key=lambda x: x.device):
            out.append((pinfo.device, pinfo.description or pinfo.device))
    except Exception:                                    # pragma: no cover
        pass
    if sys.platform == "win32":                          # pragma: no cover
        out.extend(_windows_registry_ports({dev for dev, _ in out}))
    return out


def _windows_registry_ports(known: set) -> list:
    """HKLM\\HARDWARE\\DEVICEMAP\\SERIALCOMM'daki, listede olmayan portlar.

    com0com 2.2.2.0 portlarını "Ports" sınıfına kaydetmediği için pyserial
    onları listelemez; Windows'un seri port kayıt anahtarında ise görünürler.
    Hata olursa (anahtar yok, erişim yok) sessizce boş liste döner.
    """
    found = []
    try:
        import winreg
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                            r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
            i = 0
            while True:
                try:
                    _, port, _ = winreg.EnumValue(key, i)
                except OSError:
                    break
                i += 1
                port = str(port)
                if port not in known:
                    known.add(port)
                    found.append(port)
    except Exception:
        return []
    return [(port, "Sanal seri port") for port in sorted(found)]


def nak_message(code: int, body: str, last_t: Optional[p.TPacket]) -> str:
    """$N kodunu, hangi komuta ve PIC'in son durumuna göre anlamlı mesaja çevirir."""
    name = CMD_NAMES.get(body[:1], body)
    if code == 3:
        if body == p.CMD_UNLOCK:
            return f"{name} reddedildi: karttaki ACİL STOP butonu hâlâ basılı"
        if last_t is not None and last_t.estop:
            return f"{name} reddedildi: acil stop kilidi aktif (önce kilidi açın)"
        if last_t is not None and last_t.status == "30":
            return f"{name} reddedildi: kritik sıcaklık, motor soğuyana kadar çalıştırılamaz"
        return f"{name} reddedildi: {p.NAK_TEXT[3]}"
    if code == 2:
        return f"{name}: PIC komutu tanımadı (firmware sürümü uyumsuz olabilir)"
    if code == 4:
        return f"{name}: PIC biçim hatası bildirdi (${body})"
    if code == 1:
        return f"{name}: PIC paketi tekrar tekrar bozuk aldı (hat gürültülü)"
    return f"{name}: bilinmeyen ret kodu {code}"


@dataclass
class CommandResult:
    body: str
    ok: bool
    message: str
    attempts: int = 0
    nak: Optional[int] = None
    rtt_ms: Optional[float] = None

    @property
    def kind(self):
        return self.body[0]


@dataclass
class _Cmd:
    body: str
    future: Future
    attempts: int = 0
    deadline: float = 0.0
    t_first: float = 0.0


@dataclass
class LinkStats:
    rx_bytes: int = 0
    rx_packets: int = 0
    checksum_errors: int = 0
    format_errors: int = 0
    noise_bytes: int = 0
    cmd_sent: int = 0
    cmd_retries: int = 0
    cmd_failed: int = 0
    nak_count: dict = field(default_factory=dict)
    reconnects: int = 0


class Link:
    def __init__(self):
        self._listeners: list[Callable] = []
        self._lock = threading.Lock()
        self._queue: deque[_Cmd] = deque()
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self.state = LinkState.DISCONNECTED
        self.port_name = ""
        self.ser = None
        self.firmware = ""
        self.stats = LinkStats()
        self.ping_enabled = True
        self.auto_reconnect = True
        self.sim_faults = SimFaults()         # sanal cihaz arızaları bağlantılar arasında kalır
        self.sim_kwargs: dict = {}
        self.last_t: Optional[p.TPacket] = None   # süzülmüş (sensor_gate.view)
        self.last_t_raw: Optional[p.TPacket] = None
        self.sensor = SensorGate()

    # --- dinleyiciler ----------------------------------------------------
    def add_listener(self, fn: Callable):
        self._listeners.append(fn)

    def remove_listener(self, fn: Callable):
        if fn in self._listeners:
            self._listeners.remove(fn)

    def _emit(self, kind, *args):
        for fn in list(self._listeners):
            try:
                fn(kind, *args)
            except Exception as e:                       # dinleyici hatası IO'yu durdurmasın
                print("listener hatası:", e)

    def _log(self, level, text):
        self._emit("log", level, text)

    def _set_state(self, st: LinkState, msg: str = ""):
        if st != self.state:
            self.state = st
            self._emit("state", st, msg)

    # --- dış API -----------------------------------------------------------
    @property
    def is_sim(self):
        return self.port_name == SIM_PORT

    @property
    def is_open(self):
        return self._thread is not None and self._thread.is_alive()

    @property
    def sim(self) -> Optional[SimSerial]:
        return self.ser if isinstance(self.ser, SimSerial) else None

    def connect(self, port: str):
        self.disconnect()
        self.port_name = port
        self.firmware = ""
        self.last_t = self.last_t_raw = None
        self.sensor.reset()
        self.stats = LinkStats()
        self._stop.clear()
        self._set_state(LinkState.CONNECTING, port)
        self._thread = threading.Thread(target=self._run, name="SerialLink", daemon=True)
        self._thread.start()

    def disconnect(self):
        if self._thread is not None:
            self._stop.set()
            self._thread.join(timeout=2.0)
            self._thread = None
        self._fail_all("Bağlantı kapatıldı")
        self._set_state(LinkState.DISCONNECTED, "kullanıcı bağlantıyı kesti")

    def send_command(self, body: str, coalesce: bool = False) -> Future:
        """Komutu kuyruğa koyar; sonucu Future (CommandResult) ile döner.

        coalesce: aynı tipte, henüz gönderilmemiş bir komut kuyruktaysa onun yerine
        geçer (hız kaydırıcısı sürüklenirken onlarca $S birikmesin).
        $X kuyruğun başına girer ve beklemeden hemen gönderilir.
        """
        fut: Future = Future()
        if self.state not in (LinkState.CONNECTED, LinkState.STALE):
            fut.set_result(CommandResult(body, False, "Bağlantı yok", 0))
            self._emit("command", fut.result())
            return fut
        cmd = _Cmd(body, fut)
        with self._lock:
            if coalesce:
                for old in list(self._queue):
                    if old.body[0] == body[0] and old.attempts == 0:
                        self._queue.remove(old)
                        old.future.set_result(CommandResult(old.body, True, "yerine yenisi gönderildi", 0))
            if body == p.CMD_ESTOP:
                self._queue.appendleft(cmd)
            else:
                self._queue.append(cmd)
        return fut

    # --- IO iş parçacığı -------------------------------------------------
    def _open(self):
        if self.port_name == SIM_PORT:
            return SimSerial(self.sim_faults, timeout=0.02, **self.sim_kwargs)
        import serial
        return serial.Serial(self.port_name, p.BAUD, bytesize=8, parity="N", stopbits=1,
                             timeout=0.02, write_timeout=0.2)

    def _close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _run(self):
        was_connected = False
        next_try = 0.0
        while not self._stop.is_set():
            if self.ser is None:
                now = time.monotonic()
                if now < next_try:
                    time.sleep(0.05)
                    continue
                try:
                    self.ser = self._open()
                    self.parser = p.StreamParser()
                    self._last_rx = time.monotonic()
                    self._next_ping = 0.0
                    self._inflight: list[_Cmd] = []
                    if was_connected:
                        self.stats.reconnects += 1
                        self._log("ok", f"{self.port_name} yeniden açıldı")
                    else:
                        self._log("ok", f"{self.port_name} açıldı ({p.BAUD} baud, 8N1)")
                    was_connected = True
                    self._set_state(LinkState.CONNECTED if self.is_sim else LinkState.STALE,
                                    "port açık, paket bekleniyor")
                    self._got_packet = False
                except Exception as e:
                    if not was_connected or not self.auto_reconnect:
                        self._log("alarm", f"{self.port_name} açılamadı: {e}")
                        self._set_state(LinkState.DISCONNECTED, str(e))
                        return
                    next_try = now + RECONNECT_PERIOD
                    self._set_state(LinkState.RECONNECTING, str(e))
                    continue
            try:
                self._io_step()
            except Exception as e:                       # kablo çekildi, port kayboldu …
                self._close()
                self._fail_all("Bağlantı koptu")
                self._log("alarm", f"Port hatası: {e}")
                if self.auto_reconnect:
                    self._set_state(LinkState.RECONNECTING, str(e))
                    next_try = time.monotonic() + RECONNECT_PERIOD
                else:
                    self._set_state(LinkState.DISCONNECTED, str(e))
                    return
        self._close()

    def _io_step(self):
        ser = self.ser
        n = ser.in_waiting
        data = ser.read(n if n > 0 else 1)
        now = time.monotonic()
        if data:
            self.stats.rx_bytes += len(data)
            for item in self.parser.feed(data):
                if isinstance(item, p.ParseError):
                    if item.kind == "checksum":
                        self.stats.checksum_errors += 1
                    else:
                        self.stats.format_errors += 1
                    self._emit("parse_error", item)
                    continue
                self._last_rx = now
                self.stats.rx_packets += 1
                self._on_packet(item, now)
            self.stats.noise_bytes = self.parser.stats.noise_bytes
        # sessizlik bekçisi
        if now - self._last_rx > STALE_AFTER:
            if self.state == LinkState.CONNECTED:
                self._log("alarm", "1 s'dir PIC'ten paket gelmiyor")
            self._set_state(LinkState.STALE, "1 s paket yok")
        # ping
        if self.ping_enabled and now >= self._next_ping:
            self._write(p.make_packet(p.CMD_PING))
            self._next_ping = now + PING_PERIOD
        self._service_commands(now)

    def _write(self, data: bytes):
        self.ser.write(data)

    def _on_packet(self, pkt, now):
        if self.state != LinkState.CONNECTED:
            if self.state == LinkState.STALE and self._got_packet:
                self._log("ok", "PIC'ten paket akışı yeniden başladı")
            self._got_packet = True
            self._set_state(LinkState.CONNECTED, "paket akıyor")
        if isinstance(pkt, p.VPacket):
            # Sensör kesintisinde gelen sıfır örnekler hiçbir dinleyiciye gitmez
            # (grafik, FFT, otomatik test, sağlık). Bağlantı canlılığı yukarıda sayıldı.
            if not self.sensor.v_valid(pkt):
                return
        elif isinstance(pkt, p.TPacket):
            self.last_t_raw = pkt
            self.sensor.update(pkt, now)
            pkt = self.sensor.view(pkt)        # kısa sensör kesintisi gizlenir
            self.last_t = pkt
        elif isinstance(pkt, p.IPacket):
            self.firmware = pkt.text
            self._log("warn", f"PIC açıldı / reset: {pkt.text}")
        elif isinstance(pkt, p.KPacket):
            self._on_ack(pkt.cmd, now)
        elif isinstance(pkt, p.NPacket):
            self._on_nak(pkt.code, now)
        self._emit("packet", pkt, now)

    # --- komut / onay / tekrar -----------------------------------------
    def _service_commands(self, now):
        infl = self._inflight
        # zaman aşımı -> tekrar veya hata
        for cmd in list(infl):
            if now >= cmd.deadline:
                if cmd.attempts <= MAX_RETRIES:
                    self.stats.cmd_retries += 1
                    self._log("warn", f"${cmd.body}: {int(ACK_TIMEOUT * 1000)} ms'de yanıt yok, "
                                      f"tekrar {cmd.attempts}/{MAX_RETRIES}")
                    self._send(cmd, now)
                else:
                    infl.remove(cmd)
                    self._finish(cmd, False, f"{cmd.attempts} denemede yanıt gelmedi (PIC komutu duymuyor)")
        # yeni komut: X hemen; diğerleri sırayla (aynı anda tek komut)
        with self._lock:
            while self._queue:
                head = self._queue[0]
                busy = any(c.body != p.CMD_ESTOP for c in infl)
                if head.body == p.CMD_ESTOP or not busy:
                    self._queue.popleft()
                    infl.append(head)
                    head.t_first = now
                    self._send(head, now)
                else:
                    break

    def _send(self, cmd: _Cmd, now):
        cmd.attempts += 1
        cmd.deadline = now + ACK_TIMEOUT
        self.stats.cmd_sent += 1
        self._write(p.make_packet(cmd.body))

    def _finish(self, cmd: _Cmd, ok: bool, msg: str, nak=None, now=None):
        rtt = (now - cmd.t_first) * 1000 if now else None
        res = CommandResult(cmd.body, ok, msg, cmd.attempts, nak, rtt)
        if not ok:
            self.stats.cmd_failed += 1
        if not cmd.future.done():
            cmd.future.set_result(res)
        self._emit("command", res)

    def _on_ack(self, kind, now):
        for cmd in self._inflight:
            if cmd.body[0] == kind:
                self._inflight.remove(cmd)
                self._finish(cmd, True, "onaylandı", now=now)
                return
        self._log("info", f"Beklenmeyen onay $K,{kind} (geç gelen tekrar yanıtı)")

    def _on_nak(self, code, now):
        self.stats.nak_count[code] = self.stats.nak_count.get(code, 0) + 1
        # $N hangi komuta ait belli değil: önce sıradaki normal komut, yoksa X
        cands = [c for c in self._inflight if c.body != p.CMD_ESTOP] or list(self._inflight)
        if not cands:
            self._log("warn", f"$N,{code}: {p.NAK_TEXT.get(code, '?')} (bekleyen komut yok)")
            return
        cmd = cands[0]
        if code == 1 and cmd.attempts <= MAX_RETRIES:
            self.stats.cmd_retries += 1
            self._log("warn", f"${cmd.body}: PIC sağlama hatası bildirdi ($N,1), tekrar gönderiliyor")
            self._send(cmd, now)
            return
        self._inflight.remove(cmd)
        self._finish(cmd, False, nak_message(code, cmd.body, self.last_t), nak=code, now=now)

    def _fail_all(self, why):
        with self._lock:
            pending = list(self._queue) + list(getattr(self, "_inflight", []))
            self._queue.clear()
            if hasattr(self, "_inflight"):
                self._inflight = []
        for cmd in pending:
            self._finish(cmd, False, why)
