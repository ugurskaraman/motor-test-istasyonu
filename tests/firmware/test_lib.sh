#!/bin/bash
#==============================================================================
# test_lib.sh - Test betiklerinin ortak yardımcıları (doğrudan çalıştırılmaz).
# Kullanım : test betiğinin başında  'source "$(dirname "$0")/test_lib.sh" ad'
#            'ad' -> sonuçlar tests/firmware/build/<ad>/ altına kopyalanır.
#
# Sağladıkları:
#   - mdb.sh yolunu bulur, projeyi derler (firmware/build.sh)
#   - Boşluksuz geçici bir çalışma klasörü açar (WORK). mdb.sh komut dosyası
#     yolunu tırnaksız kullandığı için "Micro Project" gibi boşluklu yollar
#     çalışmıyor. Betik bitince WORK içeriği tests/firmware/build/<ad>/
#     altına kopyalanır.
#   - addr_of ETİKET : etiketin adresi (listeleme dosyasından, hex)
#   - mdb_header TX_DOSYASI [SCL_DOSYASI] : ortak mdb başlangıç komutları
#   - run_mdb KOMUT_DOSYASI LOG_DOSYASI   : mdb'yi çalıştırır
#   - check "açıklama" SONUÇ               : [OK]/[HATA] yazar (0 = başarılı)
#   - finish                              : özet yazar, hata varsa exit 1
#==============================================================================
set -euo pipefail
cd "$(dirname "$0")"

# Firmware klasörü (build.sh, derleme çıktısı firmware/build/)
FW_DIR=$(cd ../../firmware && pwd)
FW_BUILD="$FW_DIR/build"

TEST_NAME=${1:-test}

# --- mdb yolu: kurulu en yeni MPLAB X -----------------------------------------
if [[ -z "${MDB:-}" ]]; then
    MDB=$(ls -d /Applications/microchip/mplabx/v*/mplab_platform/bin/mdb.sh 2>/dev/null | sort -V | tail -1)
fi
if [[ ! -x "$MDB" ]]; then
    echo "HATA: mdb.sh bulunamadı: ${MDB:-(otomatik arama sonuç vermedi)}" >&2
    echo "Kurulu MPLAB X sürümleri:" >&2
    ls -d /Applications/microchip/mplabx/v* 2>/dev/null | sed 's/^/  /' >&2 || echo "  (yok)" >&2
    exit 1
fi

# --- Derle -------------------------------------------------------------------
"$FW_DIR/build.sh" > /dev/null

# --- Çalışma klasörü ---------------------------------------------------------
RESULTS="$PWD/build/$TEST_NAME"
WORK=$(mktemp -d "/tmp/${TEST_NAME}.XXXXXX")
# (cp -R: test_safety.sh'in ayrı derlemeleri alt klasörde; '|| true': set -e
#  altında trap içindeki bir hata betiğin çıkış kodunu bozmasın)
trap 'rm -rf "$RESULTS"; mkdir -p "$RESULTS"; cp -R "$WORK"/* "$RESULTS"/ 2>/dev/null || true; rm -rf "$WORK"' EXIT
cp "$FW_BUILD/main.elf" "$WORK/main.elf"
ELF="$WORK/main.elf"
LST="$FW_BUILD/main.lst"

# Etiket adresini listeleme dosyasından bul (kod etiketleri: word adresi,
# değişkenler: RAM adresi). Örnek satır: "  1469     0034      err_oerr:"
addr_of() {
    local a
    a=$(awk -v lbl="$1:" '$3 == lbl { print $2; exit }' "$LST")
    [[ -n "$a" ]] || { echo "HATA: '$1' etiketi $LST içinde yok" >&2; exit 1; }
    echo "$a"
}

# Ortak mdb başlangıç komutları.
#  - oscillator.frequency KOMUT frekansıdır (Fcy): 16 MHz / 4 = 4 MHz. Böylece
#    stopwatch süreleri gerçek zamanı gösterir.
#  - UART1 çıktısı dosyaya yazılır.
#  - Stim: SCL stimulus dosyası (programlamadan SONRA yüklenmeli).
#  - AN0 varsayılanı: simülatörde AN0 boşta 0 V okunur; firmware varsayılan
#    NTC yönünde (TEMP_RISES_WITH_ADC = 0) bu "çok sıcak" demektir. Bu yüzden
#    AN0'ı kendisi sürmeyen her SCL dosyasına AN0 = 2500 mV (ham 127, oda
#    sıcaklığı, iki yönde de normal) süreci eklenir; SCL verilmemişse yalnızca
#    bu süreçten oluşan bir dosya kullanılır.
AN0_ROOM_PROC='    process is
    begin
        AN0 <= 2500 mV;
        wait;
    end process;'
mdb_header() {   # $1 = TX çıktı dosyası, $2 = SCL dosyası (isteğe bağlı)
    local stim
    if [[ -n "${2:-}" ]]; then
        stim=$2
        if ! grep -q 'AN0 <=' "$2"; then
            stim="${2%.scl}_an0.scl"
            AN0_PROC="$AN0_ROOM_PROC" awk '
                /^testbench for/ { tb = 1 }
                { print }
                tb && !done && /^[ \t]*begin[ \t]*$/ { print ENVIRON["AN0_PROC"]; print ""; done = 1 }
            ' "$2" > "$stim"
        fi
    else
        stim="$WORK/an0_room.scl"
        printf 'testbench for "pic16f877a" is\nbegin\n%s\nend testbench;\n' "$AN0_ROOM_PROC" > "$stim"
    fi
    cat <<EOF
Device PIC16F877A
set oscillator.frequency 4
set oscillator.frequencyunit Mega
set uart1io.uartioenabled true
set uart1io.output file
set uart1io.outputfile $1
Hwtool SIM
Program "$ELF"
EOF
    echo "Stim $stim"
}

# mdb'yi çalıştır. Türkçe sistem dilinde Java'nın "I/ı" dönüşümü yüzünden
# 'Hwtool SIM' başarısız olduğu için İngilizce locale ile başlatıyoruz.
# mdb nadiren donabiliyor: 10 dakikada bitmezse süreç sonlandırılır
# (perl alarm; macOS'ta 'timeout' komutu yok) ve log'a not düşülür; o
# senaryonun kontrolleri eksik veriyle [HATA] verir, test takılı kalmaz.
MDB_TIMEOUT=${MDB_TIMEOUT:-600}
run_mdb() {   # $1 = komut dosyası, $2 = log dosyası
    JAVA_TOOL_OPTIONS="-Duser.language=en -Duser.country=US" \
        perl -e 'alarm shift; exec @ARGV' "$MDB_TIMEOUT" "$MDB" "$1" > "$2" 2>&1 \
        || echo "UYARI: mdb $MDB_TIMEOUT s içinde bitmedi veya hata verdi ($1)" | tee -a "$2" >&2
}

# Log'daki "Stopwatch cycle count = N" değerlerini sırayla yaz
stopwatch_cycles() { awk '/^Stopwatch cycle count/ { print $5 }' "$1"; }

# 'x /r1xb ADR' sonuçlarını sırayla ondalık olarak yaz
# (mdb her okumayı bir sonraki satıra "2a   " gibi hex yazar)
read_bytes() {
    local h
    # 'x' komutundan sonraki ilk "hh" satırını al (mdb araya "Stop at" gibi
    # asenkron satırlar basabiliyor; bazen "01   Stop at" gibi aynı satıra)
    for h in $(awk '/^x \/r1xb/ { want = 1; next }
                    want && /^[0-9a-fA-F][0-9a-fA-F]( |$)/ { print $1; want = 0 }' "$1"); do
        echo $((16#$h))
    done
}

hexof() { xxd -p "$1" 2>/dev/null | tr -d '\n'; }

FAIL=0
check() {   # $1 = açıklama, $2 = 0 ise başarılı
    if [[ "$2" -eq 0 ]]; then echo "  [OK]   $1"; else echo "  [HATA] $1"; FAIL=1; fi
}

finish() {   # $1 = test adı (ekrana)
    echo
    if [[ $FAIL -eq 0 ]]; then
        echo "$1 BAŞARILI. Çıktılar: tests/firmware/build/$TEST_NAME/"
    else
        echo "$1 BAŞARISIZ. Ayrıntılar: tests/firmware/build/$TEST_NAME/"
        exit 1
    fi
}

# LED testi: kırmızı LED (RD3) ve kalp atışı LED'inin (RD2) değişimlerini ve
# iki değişim arası süreyi ölçer. Firmware PORTD'yi her 10 ms yazdığı için
# (LED'ler her tick yeniden hesaplanır) değer koşullu veri kesme noktası
# kullanılır: önce ilk yazma (başlangıç, hepsi 0), sonra sırayla PORTD =
# LED_ON_VAL ve LED_OFF_VAL yazmaları. Simülatörde PC ve sensör yok:
# bağlantı koptu (kırmızı 1 Hz) + sensör yok (sarı RD4 sürekli yanık). Kalp
# atışı da aynı 500 ms fazından sürüldüğü için kırmızıyla AYNI yazmada
# değişmeli -> 0x1C / 0x10. Her durmada RD3 değişmeli, RD2 = RD3 olmalı ve
# aralık MIN..MAX ms olmalı (ilk aralık açılışı içerdiği için atlanır).
# Motor pinleri bu testlerde 0.
LED_ON_VAL=${LED_ON_VAL:-28}     # 0x1C: RD4 sarı + RD3 kırmızı + RD2 kalp atışı
LED_OFF_VAL=${LED_OFF_VAL:-16}   # 0x10: RD4 sarı
check_led() {   # $1 = toggle sayısı, $2 = min ms, $3 = max ms
    local n=$1 min=$2 max=$3 i out
    {
        mdb_header "$WORK/led_tx.txt"
        echo "watch PORTD W"
        echo "Run"
        echo "Wait 20000"
        echo "print PORTD"
        for ((i = 1; i <= n; i++)); do
            echo "delete"
            if (( i % 2 )); then echo "watch PORTD W:$LED_ON_VAL"; else echo "watch PORTD W:$LED_OFF_VAL"; fi
            echo "Continue"
            echo "Wait 20000"
            echo "print PORTD"
            echo "stopwatch"
        done
        echo "quit"
    } > "$WORK/led_cmds.txt"
    run_mdb "$WORK/led_cmds.txt" "$WORK/led_mdb.log"

    out=$(awk -v toggles="$n" -v min="$min" -v max="$max" '
        /^PORTD=/ { v = substr($0, 7) + 0; hb[k] = int(v / 4) % 2; bit[k++] = int(v / 8) % 2 }
        /^Stopwatch cycle count/ {
            match($0, /\(([0-9.]+) (ms|s|µs)\)/)
            split(substr($0, RSTART + 1, RLENGTH - 2), p, " ")
            t = p[1]; if (p[2] == "s") t *= 1000; else if (p[2] == "µs") t /= 1000
            ms[m++] = t
        }
        END {
            if (k != toggles + 1) { printf "  [HATA] beklenen %d PORTD okuması, bulunan %d\n", toggles + 1, k; exit 1 }
            fail = (bit[0] != 0 || hb[0] != 0)
            printf "  %s Başlangıç: RD3 (kırmızı)=%d, RD2 (kalp atışı)=%d\n", (fail ? "[HATA]" : "[OK]  "), bit[0], hb[0]
            for (i = 1; i <= toggles; i++) {
                ok = (bit[i] != bit[i-1] && hb[i] == bit[i])
                line = sprintf("Toggle %d: RD3=%d, RD2=%d", i, bit[i], hb[i])
                if (i >= 2) {
                    line = line sprintf(", aralık=%.3f ms", ms[i-1])
                    if (ms[i-1] < min || ms[i-1] > max) ok = 0
                }
                printf "  %s %s\n", (ok ? "[OK]  " : "[HATA]"), line
                if (!ok) fail = 1
            }
            exit fail
        }' "$WORK/led_mdb.log") && local r=0 || local r=1
    echo "$out"
    [[ $r -eq 0 ]] || FAIL=1
}

# SCL posta kutusu: SCL süreçleri ölçtüklerini Bank 1'in sonundaki GPR'ye
# (0xE0-0xEB) yazar, mdb oradan okur. Firmware Bank 1'de sadece rx_buf'u
# (0xA0-0xBF) kullanıyor; linker Bank 1'i alttan doldurduğu için burası boş.
MAILBOX_CFG='configuration for "pic16f877a" is
    shared location m0 := 16#E0#;
    shared location m1 := 16#E1#;
    shared location m2 := 16#E2#;
    shared location m3 := 16#E3#;
    shared location m4 := 16#E4#;
    shared location m5 := 16#E5#;
    shared location m6 := 16#E6#;
    shared location m7 := 16#E7#;
    shared location m8 := 16#E8#;
    shared location m9 := 16#E9#;
    shared location mA := 16#EA#;
    shared location mB := 16#EB#;
end configuration;'

# mdb komutları: posta kutusunun ilk $1 baytını oku
read_mailbox_cmds() {
    local i
    for ((i = 0; i < $1; i++)); do printf 'x /r1xb 0x%02X\n' $((0xE0 + i)); done
}

#------------------------------------------------------------------------------
# Yazmaç seviyesinde sahte MPU6050: SCL SÜREÇLERİNİ yazar (testbench'in
# içine konur; configuration'da MAILBOX_CFG'nin m0-mB'si tanımlı olmalı).
# test_i2c.sh ve test_safety.sh kullanır. Parametreler:
#   $1 = WHO_AM_I cevabı (ondalık), $2 = kopma anı (ms, 0 = kopmaz),
#   $3 = geri takılma anı (ms)
# Posta kutusu: m0/m1/m2 = 0x6B/0x1A/0x1C'ye yazılan değer,
#   m3 = START sayısı (mod 256), m4/m5 = t=1 s ve t=2 s'deki START sayısı,
#   m8 = yazmaç işaretçisi, m9 = "SSPBUF'u ben yazdım" bayrağı (sahte
#   sensörün kendi SSPBUF yazmaları firmware yazması sanılmasın diye),
#   mA = START'tan beri yazılan bayt sayısı, mB = 1 bağlı / 0 kopuk
# Ölçülen ivme: X = 0x1234, Y = 0xFEDC (-292), Z = 0x2000 (+1 g, ±4 g'de)
#------------------------------------------------------------------------------
fake_mpu_procs() {
    local who=$1 off=$2 on=$3
    cat <<EOF
    -- MSSP kontrol bitleri: işlem birkaç µs sonra "biter"
    process is
        variable reg : integer;
        variable rd : integer;
        variable starts : integer;
    begin
        starts := 0;
        m3 <= 0;
        m8 <= 0;
        m9 <= 0;
        mA <= 0;
        loop
            wait on SSPCON2;
            if SSPCON2.SEN == '1' then
                wait for 10 us;
                mA <= 0;
                starts := starts + 1;
                m3 <= starts - (starts / 256) * 256;
                SSPCON2.SEN <= '0';
                PIR1.SSPIF <= '1';
            elsif SSPCON2.RSEN == '1' then
                wait for 15 us;
                mA <= 0;
                SSPCON2.RSEN <= '0';
                PIR1.SSPIF <= '1';
            elsif SSPCON2.PEN == '1' then
                wait for 10 us;
                SSPCON2.PEN <= '0';
                PIR1.SSPIF <= '1';
            elsif SSPCON2.RCEN == '1' then
                wait for 80 us;
                reg := m8;
                if reg == 117 then
                    rd := $who;
                elsif reg == 59 then
                    rd := 18;
                elsif reg == 60 then
                    rd := 52;
                elsif reg == 61 then
                    rd := 254;
                elsif reg == 62 then
                    rd := 220;
                elsif reg == 63 then
                    rd := 32;
                else
                    rd := 0;
                end if;
                m8 <= reg + 1;
                if rd != 0 then
                    m9 <= 1;         -- bu SSPBUF değişikliği benim
                end if;
                SSPBUF <= rd;
                SSPCON2.RCEN <= '0';
                PIR1.SSPIF <= '1';
            elsif SSPCON2.ACKEN == '1' then
                wait for 10 us;
                SSPCON2.ACKEN <= '0';
                PIR1.SSPIF <= '1';
            end if;
        end loop;
    end process;

    -- Firmware'in SSPBUF'a yazdığı baytlar (adres, yazmaç, değer)
    process is
        variable nb : integer;
        variable b : integer;
    begin
        m0 <= 0;
        m1 <= 0;
        m2 <= 0;
        loop
            wait on SSPBUF;
            if m9 == 1 then
                m9 <= 0;
            elsif SSPBUF == 0 then
                m9 <= 0;             -- kendi koyduğum işaret değeri
            else
                b := SSPBUF;
                nb := mA + 1;
                mA <= nb;
                if mB == 1 then
                    if nb == 2 then
                        m8 <= b;
                    end if;
                    if nb == 3 then
                        if m8 == 107 then
                            m0 <= b;
                        elsif m8 == 26 then
                            m1 <= b;
                        elsif m8 == 28 then
                            m2 <= b;
                        end if;
                    end if;
                end if;
                wait for 90 us;
                if mB == 1 then
                    SSPCON2.ACKSTAT <= '0';
                else
                    SSPCON2.ACKSTAT <= '1';
                end if;
                -- SSPBUF'a 0 koy: firmware aynı baytı art arda yazarsa
                -- (ör. NACK'ten sonra yine 0xD0) 'wait on SSPBUF' değişikliği
                -- görebilsin. Firmware hiç 0 yazmıyor.
                SSPBUF <= 0;
                PIR1.SSPIF <= '1';
            end if;
        end loop;
    end process;

    -- Bağlantı durumu ve okuma sayısı anlık görüntüleri
    process is
    begin
        mB <= 1;
        wait for 1000 ms;
        m4 <= m3;
        wait for 1000 ms;
        m5 <= m3;
        wait;
    end process;
EOF
    if (( off > 0 )); then
        cat <<EOF
    process is
    begin
        wait for $off ms;
        mB <= 0;
        wait for $(( on - off )) ms;
        mB <= 1;
        wait;
    end process;
EOF
    fi
}

# --- Protokol yardımcıları (test_helpers.py) -----------------------------------
# PC taklidi SCL dosyası:  pc_scl ÇIKTI [--ping a:b]... OLAY...   (bkz. test_helpers.py)
# EXTRA_SCL ortam değişkeni varsa (ek süreçler) aynı testbench'e eklenir.
pc_scl() {
    local out=$1; shift
    {
        [[ -n "${SCL_CONFIG:-}" ]] && echo "$SCL_CONFIG"
        echo 'testbench for "pic16f877a" is'
        echo 'begin'
        python3 test_helpers.py scl "$@"
        [[ -n "${EXTRA_SCL:-}" ]] && echo "$EXTRA_SCL"
        echo 'end testbench;'
    } > "$out"
}
# TX çıktısını ayrıştır: her satır "durum<TAB>tip<TAB>gövde" (OK / CS / FORMAT)
tx_parse() { python3 test_helpers.py parse "$1"; }
# Bir gövdenin tam paketi ($GÖVDE*CS)
pkt_of() { python3 test_helpers.py pkt "$1"; }
