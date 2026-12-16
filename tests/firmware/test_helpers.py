#!/usr/bin/env python3
"""Test yardımcıları (test_*.sh betikleri kullanır, doğrudan çalıştırılmaz).

  python3 test_helpers.py scl [--ping BAŞ:SON] OLAY...
      PC'yi taklit eden TEK bir SCL süreci yazdırır. Bütün baytlar tek
      süreçten gönderilir; iki süreç aynı anda packetin yaparsa baytlar
      birbirine karışabilir.
      OLAY = "ms:gövde"        -> $gövde*CS\\r\\n   (sağlama doğru)
             "ms:badcs:gövde"  -> sağlaması 1 bit bozuk paket
             "ms:raw:metin"    -> metin olduğu gibi (\\r, \\n kaçışları geçerli)
      --ping BAŞ:SON : BAŞ ms'den SON ms'ye kadar her 200 ms'de "$P*50\\r\\n"
                       (birden çok kez verilebilir)

  python3 test_helpers.py parse TX_DOSYASI
      TX çıktısını satır satır ayrıştırır, her satır için
      "durum<TAB>tip<TAB>gövde" yazar (durum: OK / CS / FORMAT).

  python3 test_helpers.py pkt GÖVDE   -> $GÖVDE*CS

  python3 test_helpers.py tempcheck YÖN UYARI KRİTİK HİST TABAN TX_DOSYASI
      Aşırı sıcaklık durum makinesini firmware'den BAĞIMSIZ olarak $T
      paketlerinin ttt (4'lü ortalama) değerleri üzerinde yeniden oynatır ve
      her $T'nin ss kodunu ve bayrak bit3'ünü beklenenle karşılaştırır.
      YÖN = TEMP_RISES_WITH_ADC (1/0), eşikler ham ADC, TABAN = sıcaklık
      normalken beklenen ss (ör. 11 = sensör yok). Çıktı:
        N <$T sayısı>   UYUMSUZ <sayı>   SIRA <ardışık tekrarları atılmış ss dizisi>
        sonra en fazla 5 uyumsuz satır.
"""
import re
import sys


def cs(body: str) -> int:
    c = 0
    for ch in body:
        c ^= ord(ch)
    return c


def packet(body: str) -> str:
    return f"${body}*{cs(body):02X}\r\n"


def scl_process(events, pings=()):
    ev = []
    for e in events:
        t, rest = e.split(":", 1)
        t = int(t)
        if rest.startswith("raw:"):
            data = rest[4:].encode().decode("unicode_escape")
        elif rest.startswith("badcs:"):
            body = rest[6:]
            data = f"${body}*{cs(body) ^ 1:02X}\r\n"
        else:
            data = packet(rest)
        ev.append((t, data))
    for ping in pings:
        a, b = (int(x) for x in ping.split(":"))
        for t in range(a, b + 1, 200):
            ev.append((t, packet("P")))
    ev.sort(key=lambda x: x[0])
    # Aynı ana düşenleri birleştir
    merged = []
    for t, d in ev:
        if merged and merged[-1][0] == t:
            merged[-1] = (t, merged[-1][1] + d)
        else:
            merged.append((t, d))
    out = ["    -- PC taklidi (test_helpers.py ile üretildi)",
           "    process is", "        variable pc : string;", "    begin"]
    now = 0
    for t, d in merged:
        if t > now:
            out.append(f"        wait for {t - now} ms;")
            now = t
        hx = " ".join(f"{ord(c):02X}" for c in d)
        shown = d.replace("\r", "\\r").replace("\n", "\\n")
        out.append(f"        pc := \"{hx}\";   -- {shown}")
        out.append("        packetin(pc, RCREG, true);")
    out += ["        wait;", "    end process;"]
    return "\n".join(out)


PKT_RE = re.compile(r"^\$([^*$]*)\*([0-9A-F]{2})$")


def parse(path):
    data = open(path, "rb").read().decode("latin-1")
    for line in data.split("\r\n"):
        if line == "":
            continue
        m = PKT_RE.match(line)
        if not m:
            print(f"FORMAT\t?\t{line}")
            continue
        body, c = m.group(1), int(m.group(2), 16)
        st = "OK" if cs(body) == c else "CS"
        print(f"{st}\t{body[:1]}\t{body}")


def tempcheck(rises, warn, crit, hyst, base, path):
    data = open(path, "rb").read().decode("latin-1")
    hot_of = (lambda v: v) if rises else (lambda v: 255 - v)
    warn_h, crit_h = hot_of(warn), hot_of(crit)
    exit_h = warn_h - hyst
    state = 0                    # 0 normal, 1 uyarı, 2 kritik
    n = 0
    bad = []
    seq = []
    for line in data.split("\r\n"):
        m = PKT_RE.match(line)
        if not m or not m.group(1).startswith("T,") or cs(m.group(1)) != int(m.group(2), 16):
            continue
        f = m.group(1).split(",")
        ttt, ss, ff = int(f[1]), f[4], int(f[5], 16)
        hot = hot_of(ttt)
        if hot >= crit_h:
            state = 2
        elif state != 0:
            if hot < exit_h:
                state = 0
        elif hot >= warn_h:
            state = 1
        exp_ss = {0: base, 1: "10", 2: "30"}[state]
        exp_bit3 = 1 if state else 0
        n += 1
        if ss != exp_ss or ((ff >> 3) & 1) != exp_bit3:
            bad.append(f"  #{n} {m.group(1)}  beklenen ss={exp_ss} bit3={exp_bit3}")
        if not seq or seq[-1] != ss:
            seq.append(ss)
    print(f"N {n} UYUMSUZ {len(bad)} SIRA {' '.join(seq)}")
    for b in bad[:5]:
        print(b)


def main():
    cmd = sys.argv[1]
    if cmd == "scl":
        args = sys.argv[2:]
        pings = []
        while args and args[0] == "--ping":
            pings.append(args[1])
            args = args[2:]
        print(scl_process(args, pings))
    elif cmd == "parse":
        parse(sys.argv[2])
    elif cmd == "pkt":
        print(packet(sys.argv[2]).strip())
    elif cmd == "tempcheck":
        a = sys.argv[2:]
        tempcheck(int(a[0]), int(a[1]), int(a[2]), int(a[3]), a[4], a[5])
    else:
        sys.exit("bilinmeyen komut")


if __name__ == "__main__":
    main()
