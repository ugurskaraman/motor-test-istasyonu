#!/usr/bin/env python3
"""Motor Test İstasyonu - laboratuvar seri monitörü.

Python arayüzü hazır olmadan gerçek devreyi denemek için küçük bir komut
satırı aracı. Protokolün ayrıntısı: README.md bölüm 4 (v1.0).

Kurulum:   pip3 install pyserial
Kullanım:  python3 tools/monitor.py              (portları listeler, sorar)
           python3 tools/monitor.py --liste      (sadece portları listeler)
           python3 tools/monitor.py --port /dev/tty.usbserial-1410
           python3 tools/monitor.py --port COM5 --ham   (her paketi de yaz)

Komutlar (yazıp Enter):
  s 128   hedef hız (0-255; PIC 204'te keser)     d f / d r / d s   yön
  x       acil stop                               r                 kilidi aç
  ping    otomatik $P'yi aç/kapat (bağlantı kopması denemesi için)
  ham     her paketi ham haliyle de yazmayı aç/kapat
  ozet    sayaçları şimdi yaz          ?  yardım          q  çıkış

Ekran:
  $T her saniye bir kez, ayrıca durum / yön / bayrak değişince hemen yazılır.
  $V saniyede bir özet: alınan paket sayısı ve son X/Y/Z (g).
  $E, $K, $N, $I geldikçe anlamlarıyla yazılır. Sağlama hatalı ve biçimi
  bozuk satırlar sayılır ve gösterilir.
"""
import argparse
import sys
import threading
import time

BAUD = 38400
PING_PERIOD = 0.2          # s; PIC 1 s ping almazsa bağlantı koptu sayar
ACK_TIMEOUT = 0.3          # s; $K/$N bu sürede gelmezse uyarı
LSB_PER_G = 8192.0         # MPU6050 ±4 g aralığı

SS_TEXT = {
    "00": "normal",
    "01": "yön değişimi: yavaşlıyor",
    "02": "yön değişimi: 200 ms bekleme",
    "03": "hedefe hızlanıyor",
    "10": "SICAKLIK UYARISI (hız 102 ile sınırlı)",
    "11": "SENSÖR YOK (MPU6050 cevap vermiyor)",
    "20": "BAĞLANTI KOPTU (PIC 1 s geçerli paket almadı)",
    "30": "KRİTİK SICAKLIK (motor durdu, $S reddedilir)",
    "40": "ACİL STOP KİLİDİ ($R ile açılır)",
}
DIR_TEXT = {"F": "ileri", "R": "geri", "S": "dur (serbest)", "B": "FREN"}
FLAG_TEXT = [
    (0x01, "sensör var"),
    (0x02, "bağlantı koptu"),
    (0x04, "acil stop"),
    (0x08, "aşırı sıcaklık"),
    (0x10, "paket atlandı"),
]
NAK_TEXT = {
    "1": "sağlama hatası (PIC paketi bozuk aldı)",
    "2": "bilinmeyen komut",
    "3": "kilitli / reddedildi (acil stop, kritik sıcaklık veya buton basılı)",
    "4": "biçim hatası",
}
ACK_TEXT = {"S": "hız", "D": "yön", "X": "acil stop", "R": "kilit açma"}
E_TEXT = ["sağlama hatası", "UART alım hatası", "I2C hatası", "atlanan paket"]


# --- Paketleme ----------------------------------------------------------------
def checksum(body):
    """'$' ile '*' arasındaki karakterlerin XOR'u."""
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return cs


def make_packet(body):
    return "${}*{:02X}\r\n".format(body, checksum(body)).encode("ascii")


def parse_line(line):
    """Bir satırı ayrıştırır. Dönüş: ('ok', gövde) / ('cs', satır) / ('bicim', satır)."""
    if not line.startswith("$") or line.count("$") != 1 or "*" not in line:
        return "bicim", line
    body, _, cs_text = line[1:].partition("*")
    if len(cs_text) != 2:
        return "bicim", line
    try:
        cs = int(cs_text, 16)
    except ValueError:
        return "bicim", line
    if cs != checksum(body):
        return "cs", line
    return "ok", body


def s16(hex4):
    v = int(hex4, 16)
    return v - 65536 if v >= 32768 else v


def flags_text(ff):
    names = [name for bit, name in FLAG_TEXT if ff & bit]
    return ", ".join(names) if names else "yok"


def format_t(body):
    """$T,ttt,hhh,D,ss,ff -> okunaklı satır (biçim bozuksa None)."""
    f = body.split(",")
    if len(f) != 6:
        return None
    try:
        ttt, hhh, d, ss, ff = int(f[1]), int(f[2]), f[3], f[4], int(f[5], 16)
    except ValueError:
        return None
    return ("DURUM  sıcaklık ham={:3d}  hız={:3d} (%{:4.1f})  yön={}  ss={} {}  "
            "bayraklar=0x{:02X} [{}]").format(
                ttt, hhh, hhh * 100.0 / 256, DIR_TEXT.get(d, d), ss,
                SS_TEXT.get(ss, "?"), ff, flags_text(ff))


def format_e(body, prev):
    f = body.split(",")
    if len(f) != 5:
        return None, prev
    try:
        vals = [int(x, 16) for x in f[1:]]
    except ValueError:
        return None, prev
    parts = []
    for i, (name, v) in enumerate(zip(E_TEXT, vals)):
        d = "" if prev is None else " (+{})".format(v - prev[i]) if v != prev[i] else ""
        parts.append("{}={}{}".format(name, v, d))
    return "HATA SAYAÇLARI  " + "  ".join(parts), vals


# --- Monitör --------------------------------------------------------------------
class Monitor:
    def __init__(self, ser, raw=False):
        self.ser = ser
        self.raw = raw
        self.ping_on = True
        self.running = True
        self.lock = threading.Lock()          # ekrana ve porta yazma
        self.n_ok = 0
        self.n_cs = 0
        self.n_bicim = 0
        self.n_reset = 0
        self.v_count = 0                      # son özetten beri $V
        self.v_last = None
        self.t_last = None
        self.t_key = None                     # (yön, ss, ff): değişince hemen yaz
        self.e_prev = None
        self.pending = None                   # (tip, gönderim zamanı)
        self.last_rx = time.monotonic()

    def out(self, text):
        with self.lock:
            print(text, flush=True)

    def send(self, body):
        with self.lock:
            self.ser.write(make_packet(body))

    # -- Alım ------------------------------------------------------------------
    def reader(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(256)
            except Exception as exc:          # kablo çekildi vb.
                self.out("!! Port okunamıyor: {}".format(exc))
                self.running = False
                break
            if not chunk:
                continue
            self.last_rx = time.monotonic()
            buf += chunk
            while b"\n" in buf:
                raw_line, buf = buf.split(b"\n", 1)
                line = raw_line.decode("latin-1").strip("\r")
                if line:
                    self.handle(line)
            if len(buf) > 200:                # satır sonu hiç gelmiyorsa
                self.n_bicim += 1
                self.out("!! BİÇİM (satır sonu yok): {!r}".format(buf[:60]))
                buf = b""

    def handle(self, line):
        kind, body = parse_line(line)
        if kind == "cs":
            self.n_cs += 1
            self.out("!! SAĞLAMA HATASI #{}: {}".format(self.n_cs, line))
            return
        if kind == "bicim":
            self.n_bicim += 1
            self.out("!! BİÇİM HATASI #{}: {!r}".format(self.n_bicim, line))
            return
        self.n_ok += 1
        if self.raw and not body.startswith("V"):
            self.out("   <- ${}".format(body))
        typ = body[:1]
        if typ == "V":
            f = body.split(",")
            if len(f) == 4:
                try:
                    self.v_last = [s16(x) for x in f[1:]]
                    self.v_count += 1
                except ValueError:
                    self.n_bicim += 1
        elif typ == "T":
            text = format_t(body)
            if text is None:
                self.n_bicim += 1
                self.out("!! $T biçimi bozuk: {}".format(body))
                return
            self.t_last = text
            f = body.split(",")
            key = (f[3], f[4], f[5])
            if key != self.t_key:
                self.t_key = key
                self.out(text + "   <- değişti")
        elif typ == "E":
            text, self.e_prev = format_e(body, self.e_prev)
            if text:
                self.out(text)
        elif typ == "K":
            t = body[2:]
            self.out("<< KABUL ($K,{}): {} komutu alındı{}".format(
                t, ACK_TEXT.get(t, t), self.ack_time(t)))
        elif typ == "N":
            code = body[2:]
            self.out("<< RED ($N,{}): {}{}".format(code, NAK_TEXT.get(code, "?"),
                                                   self.ack_time(None)))
        elif typ == "I":
            self.n_reset += 1
            note = "" if self.n_reset == 1 else \
                "  *** PIC YENİDEN BAŞLADI ({}. kez)! Besleme/gürültü? ***".format(self.n_reset - 1)
            self.out("<< AÇILIŞ: {}{}".format(body[2:], note))
        else:
            self.out("<< bilinmeyen paket: ${}".format(body))

    def ack_time(self, typ):
        if self.pending is None:
            return ""
        sent_typ, t0 = self.pending
        self.pending = None
        if typ is not None and typ != sent_typ:
            return ""
        return " ({:.0f} ms)".format((time.monotonic() - t0) * 1000)

    # -- Zamanlı işler ---------------------------------------------------------
    def ticker(self):
        next_ping = time.monotonic()
        next_sec = time.monotonic() + 1.0
        while self.running:
            now = time.monotonic()
            if self.ping_on and now >= next_ping:
                try:
                    self.send("P")
                except Exception as exc:
                    self.out("!! Port yazılamıyor: {}".format(exc))
                    self.running = False
                    break
                next_ping = now + PING_PERIOD
            if self.pending and now - self.pending[1] > ACK_TIMEOUT:
                self.out("!! ${} için {} ms içinde yanıt yok (paket kaybolmuş "
                         "olabilir, tekrar gönder)".format(
                             self.pending[0], int(ACK_TIMEOUT * 1000)))
                self.pending = None
            if now >= next_sec:
                next_sec += 1.0
                self.second_summary(now)
            time.sleep(0.02)

    def second_summary(self, now):
        if now - self.last_rx > 1.0:
            self.out("!! 1 s'dir PIC'ten hiç veri yok (kablo, port, baud veya PIC beslemesi?)")
            return
        if self.v_last is not None:
            x, y, z = (v / LSB_PER_G for v in self.v_last)
            self.out("İVME   {:3d} $V/s  X={:+.3f} g  Y={:+.3f} g  Z={:+.3f} g".format(
                self.v_count, x, y, z))
        self.v_count = 0
        if self.t_last:
            self.out(self.t_last)

    def summary(self):
        self.out("SAYAÇLAR  geçerli paket={}  sağlama hatası={}  biçim hatası={}  "
                 "PIC yeniden başlama={}  otomatik ping={}".format(
                     self.n_ok, self.n_cs, self.n_bicim, max(0, self.n_reset - 1),
                     "açık" if self.ping_on else "KAPALI"))

    # -- Klavye ---------------------------------------------------------------
    def command(self, text):
        """Bir klavye satırını işler. False dönerse program biter."""
        parts = text.strip().lower().split()
        if not parts:
            return True
        c = parts[0]
        if c in ("q", "quit", "cik", "çık"):
            return False
        if c in ("?", "yardim", "yardım", "h"):
            self.out(__doc__.split("Komutlar")[1].split("Ekran:")[0].rstrip())
        elif c == "s" and len(parts) == 2 and parts[1].isdigit() and 0 <= int(parts[1]) <= 255:
            self.tx_cmd("S,{:03d}".format(int(parts[1])))
        elif c == "s":
            self.out("?? Hız 0-255 arası bir tam sayı olmalı, ör. 's 128' (PIC 204'ün üstünü 204'e keser)")
        elif c == "d" and len(parts) == 2 and parts[1] in ("f", "r", "s"):
            self.tx_cmd("D," + parts[1].upper())
        elif c == "x" and len(parts) == 1:
            self.tx_cmd("X")
        elif c == "r" and len(parts) == 1:
            self.tx_cmd("R")
        elif c == "ping":
            self.ping_on = not self.ping_on
            self.out("Otomatik ping {}".format(
                "AÇIK" if self.ping_on else
                "KAPALI: PIC ~1 s sonra 'bağlantı koptu' durumuna geçmeli"))
        elif c == "ham":
            self.raw = not self.raw
            self.out("Ham paket gösterimi {}".format("açık" if self.raw else "kapalı"))
        elif c in ("ozet", "özet"):
            self.summary()
        else:
            self.out("?? Anlaşılmadı: '{}'. Örnek: s 128 | d f | d r | d s | x | r | "
                     "ping | ham | ozet | q".format(text.strip()))
        return True

    def tx_cmd(self, body):
        pkt = make_packet(body)
        self.pending = (body[0], time.monotonic())   # yanıt çok hızlı gelebilir
        self.send(body)
        self.out(">> {}".format(pkt.decode("ascii").strip()))


# --- Port seçimi ----------------------------------------------------------------
def list_ports():
    from serial.tools import list_ports as lp
    ports = sorted(lp.comports(), key=lambda p: p.device)
    if not ports:
        print("Hiç seri port bulunamadı. USB-UART takılı mı? (CH340 için macOS/Windows "
              "sürücüsü gerekebilir)")
    for i, p in enumerate(ports, 1):
        print("  {}) {}  {}".format(i, p.device, p.description or ""))
    return [p.device for p in ports]


def choose_port():
    ports = list_ports()
    if not ports:
        sys.exit(1)
    if len(ports) == 1:
        print("Tek port var, o seçildi: {}".format(ports[0]))
        return ports[0]
    while True:
        ans = input("Port numarası: ").strip()
        if ans.isdigit() and 1 <= int(ans) <= len(ports):
            return ports[int(ans) - 1]
        print("1-{} arası bir sayı girin.".format(len(ports)))


def main():
    ap = argparse.ArgumentParser(description="Motor Test İstasyonu seri monitörü (38400 8N1)")
    ap.add_argument("--port", help="seri port (ör. /dev/tty.usbserial-1410, COM5)")
    ap.add_argument("--liste", action="store_true", help="portları listele ve çık")
    ap.add_argument("--ham", action="store_true", help="her paketi ham haliyle de yaz ($V hariç)")
    ap.add_argument("--ping-kapali", action="store_true", help="otomatik ping kapalı başla")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        sys.exit("pyserial yüklü değil. Kurmak için:  pip3 install pyserial")

    if args.liste:
        list_ports()
        return
    port = args.port or choose_port()
    try:
        ser = serial.Serial(port, BAUD, bytesize=8, parity="N", stopbits=1, timeout=0.05)
    except Exception as exc:
        sys.exit("Port açılamadı ({}): {}".format(port, exc))

    mon = Monitor(ser, raw=args.ham)
    mon.ping_on = not args.ping_kapali
    print("Bağlandı: {} @ {} baud. Komutlar için '?', çıkış için 'q'.".format(port, BAUD))
    threads = [threading.Thread(target=mon.reader, daemon=True),
               threading.Thread(target=mon.ticker, daemon=True)]
    for t in threads:
        t.start()
    try:
        while mon.running:
            line = sys.stdin.readline()
            if not line:                      # stdin kapandı (Ctrl+D)
                break
            if not mon.command(line):
                break
    except KeyboardInterrupt:
        pass
    mon.running = False
    time.sleep(0.1)
    mon.summary()
    ser.close()


if __name__ == "__main__":
    main()
