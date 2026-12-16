#!/bin/bash
#==============================================================================
# test_i2c.sh - MSSP I2C sürücüsünü ve MPU6050 hata yönetimini MPLAB X
#               simülatöründe (mdb) test eder.
# Kullanım : ./test_i2c.sh     (önce build.sh ile derler)
#
# SİMÜLATÖRÜN SINIRI
#   MPLAB simülatörü MSSP'nin I2C MASTER modunu çalıştırmıyor: SEN = 1
#   yapıldıktan sonra donanım START'ı hiç bitirmiyor (SEN hiç 0 olmuyor) ve
#   RC3/RC4 pinlerinde hiçbir kenar oluşmuyor. Yani pin seviyesinde bir I2C
#   slave taklidi mümkün değil. Bunun iki sonucu var:
#     - "Sensör yok" durumu simülatörde kendiliğinden oluşuyor: her bekleme
#       zaman aşımına düşüyor. Bu, kablo kopması / SCL'nin takılı kalması ile
#       aynı yol; testin en önemli kısmı bu.
#     - Sensörün VAR olduğu durum için SCL ile "yazmaç seviyesinde sahte
#       MPU6050" yazıldı: MSSP'nin yapacağı işi taklit eder (SEN/RSEN/PEN/
#       RCEN/ACKEN bitlerini birkaç µs sonra temizler, SSPIF'i kurar, yazılan
#       baytlara ACKSTAT ile ACK/NACK verir, okumada SSPBUF'a veri koyar).
#       Bu, sürücünün işlem SIRASINI, ACK/NACK mantığını, yazmaç adreslerini,
#       yazılan ayar değerlerini ve verinin $V paketine geçişini doğrular.
#       Gerçek elektriksel I2C (zamanlama, pull-up, 3,3 V seviyeler) devrede
#       test edilecek.
#
# Senaryolar:
#   1) Sensör yok: MSSP yazmaçları, zaman aşımı süresi, sensor_ok = 0,
#      1 s'de bir yeniden deneme, bu sırada telemetri paketleri ve motor
#      komutları çalışmaya devam ediyor.
#   2) SDA 0'da takılı: hat kurtarma (9 saat darbesi + STOP).
#      a) SDA hiç bırakılmıyor  b) SDA 3. darbede bırakılıyor
#   3) Sahte sensör bağlı: başlatma yazmaçları, ivme verisi ($V), $T bayrak
#      bit0 (sensor_ok) = 1, 100 Hz okuma.
#   4) Çalışırken kablo kopuyor ve geri takılıyor (NACK yolu).
#   5) Yanlış WHO_AM_I: sensör kabul edilmemeli.
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_i2c

A_OK=$(addr_of sensor_ok)
A_ERR=$(addr_of i2c_err)
A_REC=$(addr_of i2c_recover)
A_LAST=$(addr_of i2c_last)
A_MPU_INIT=$(addr_of mpu_init)
A_I2C_FAIL=$(addr_of i2c_fail)
A_TASK500=$(addr_of task_500ms)

# TX dosyasındaki paketleri ayrıştırır (test_helpers.py):
#   V dizisi: $V gövdeleri, V[i] = (i + 1) x 10 ms'deki ivme örneği
#   T dizisi: $T gövdeleri, T[i] = (i + 1) x 100 ms'deki durum
#   NBAD    : sağlaması / biçimi bozuk paket sayısı
tx_packets() {
    local pk="$1.pk"
    tx_parse "$1" > "$pk"
    V=($(awk -F'\t' '$1 == "OK" && $2 == "V" { print $3 }' "$pk"))
    T=($(awk -F'\t' '$1 == "OK" && $2 == "T" { print $3 }' "$pk"))
    NBAD=$(grep -vc '^OK' "$pk" || true)
}
# $T'nin bayrak alanının bit0'ı = sensor_ok
t_sensor() { local t=${T[$1]:-}; [[ -n "$t" ]] && echo $(( 16#${t: -2} & 1 )) || echo "?"; }
diag_cmds() {      # sensor_ok, i2c_err, i2c_recover, i2c_last
    printf 'x /r1xb 0x%s\n' "$A_OK" "$A_ERR" "$A_REC" "$A_LAST"
}

# Sahte MPU6050'lı tam SCL dosyası (fake_mpu_procs: test_lib.sh)
fake_mpu_scl() {
    echo "$MAILBOX_CFG"
    echo 'testbench for "pic16f877a" is'
    echo 'begin'
    fake_mpu_procs "$@"
    echo 'end testbench;'
}

#==============================================================================
# SENARYO 1: Sensör yok
#==============================================================================
echo "Senaryo 1: sensör yok, zaman aşımı ve yeniden deneme (simülasyon çalışıyor...)"
cat > "$WORK/s1.scl" <<EOF
testbench for "pic16f877a" is
begin
    process is
    begin
        RC3 <= '1';                  -- pull-up'lar var, sensör yok
        RC4 <= '1';
        wait;
    end process;

    -- PC: \$S,128 + \$D,F (motor çalışmalı), 200 ms'de bir ping
$(python3 test_helpers.py scl --ping 100:5000 '100:S,128' '110:D,F')
end testbench;
EOF
# 1a) Uzun çalışma: telemetri paketleri, motor, sayaçlar, yazmaçlar (t = 3,5 s)
{
    mdb_header "$WORK/s1_tx.txt" "$WORK/s1.scl"
    echo "break *0x$A_TASK500 6"      # 7. çağrı: t = 3,5 s
    echo "Run"
    echo "Wait 60000"
    diag_cmds
    echo "print SSPCON"
    echo "print SSPCON2"
    echo "print SSPSTAT"
    echo "print SSPADD"
    echo "print TRISC"
    echo "quit"
} > "$WORK/s1_cmds.txt"
run_mdb "$WORK/s1_cmds.txt" "$WORK/s1_mdb.log"
reg() { awk -F= -v r="$1" '$1 == r { print $2; exit }' "$WORK/s1_mdb.log"; }
sspcon=$(reg SSPCON); sspstat=$(reg SSPSTAT); sspadd=$(reg SSPADD); trisc=$(reg TRISC)
[[ "$sspcon" == 40 ]] && ok=0 || ok=1
check "SSPCON = 0x$(printf '%02X' "${sspcon:-0}") (SSPEN = 1, SSPM = 1000: I2C master; beklenen 0x28)" $ok
[[ "$sspadd" == 39 ]] && ok=0 || ok=1
check "SSPADD = ${sspadd:-?} (16 MHz / (4 x 100 kHz) - 1 = 39)" $ok
[[ "$sspstat" == 192 ]] && ok=0 || ok=1
check "SSPSTAT = 0x$(printf '%02X' "${sspstat:-0}") (SMP = 1 slew kapalı, CKE = 1 SMBus seviyeleri; beklenen 0xC0)" $ok
[[ -n "$trisc" && $(( trisc & 0x18 )) -eq $((0x18)) ]] && ok=0 || ok=1
check "TRISC3 = TRISC4 = 1 (TRISC = 0x$(printf '%02X' "${trisc:-0}"))" $ok

D=($(read_bytes "$WORK/s1_mdb.log"))
[[ "${D[0]:-x}" == 0 ]] && ok=0 || ok=1
check "sensor_ok = ${D[0]:-?}" $ok
[[ "${D[1]:-x}" == 4 && "${D[3]:-x}" == 1 ]] && ok=0 || ok=1
check "3,5 s'de 4 deneme (açılış + 1, 2, 3 s), hepsi zaman aşımı: i2c_err = ${D[1]:-?}, son hata kodu = ${D[3]:-?} (1 = zaman aşımı)" $ok
[[ "${D[2]:-x}" == 0 ]] && ok=0 || ok=1
check "SDA serbest olduğu için hat kurtarma yapılmadı (i2c_recover = ${D[2]:-?})" $ok

tx_packets "$WORK/s1_tx.txt"
nz=$(printf '%s\n' "${V[@]}" | grep -vc '^V,0000,0000,0000$' || true)
s1=0; for ((i = 0; i < ${#T[@]}; i++)); do [[ $(t_sensor $i) == 0 ]] || s1=1; done
(( NBAD == 0 && ${#V[@]} >= 340 && ${#T[@]} >= 34 && nz == 0 && s1 == 0 )) && ok=0 || ok=1
check "Telemetri aksamadan geldi: ${#V[@]} \$V (hepsi V,0000,0000,0000), ${#T[@]} \$T (hepsinde sensor_ok bayrağı 0), bozuk paket $NBAD" $ok
tl=${T[$(( ${#T[@]} - 1 ))]:-?}
[[ "$tl" == T,???,128,F,11,00 ]] && ok=0 || ok=1
check "Sensör yokken motor komutları çalışıyor (\$S,128 + \$D,F): son \$$tl" $ok

# 1b) Zamanlama: deneme süresi ve deneme aralığı (kesme noktalarıyla)
{
    mdb_header "$WORK/s1b_tx.txt" "$WORK/s1.scl"
    echo "break *0x$A_MPU_INIT"
    echo "break *0x$A_I2C_FAIL"
    for i in 1 2 3 4 5 6 7; do
        echo "Run"; echo "Wait 30000"; echo "print WREG"; echo "stopwatch"
    done
    echo "quit"
} > "$WORK/s1b_cmds.txt"
run_mdb "$WORK/s1b_cmds.txt" "$WORK/s1b_mdb.log"
SW=($(stopwatch_cycles "$WORK/s1b_mdb.log"))
WR=($(awk -F= '/^WREG=/ { print $2 }' "$WORK/s1b_mdb.log"))
# Sıra: [0] reset->mpu_init, [1] init->fail, [2] fail->init, [3] init->fail, ...
att=${SW[1]:-0}; gap1=$(( ${SW[2]:-0} + ${SW[3]:-0} )); gap2=$(( ${SW[4]:-0} + ${SW[5]:-0} ))
ms() { awk -v c="$1" 'BEGIN { printf "%.3f", c / 4000 }'; }
(( att > 0 && att < 12000 )) && ok=0 || ok=1
check "Bir başlatma denemesi zaman aşımıyla $(ms "$att") ms'de bitiyor (< 3 ms; 10 ms'lik dilimi kaçırmıyor)" $ok
[[ "${WR[1]:-x}" == 1 && "${WR[3]:-x}" == 1 && "${WR[5]:-x}" == 1 ]] && ok=0 || ok=1
check "i2c_fail'e gelen hata kodları: ${WR[1]:-?}, ${WR[3]:-?}, ${WR[5]:-?} (1 = zaman aşımı)" $ok
(( gap1 >= 3990000 && gap1 <= 4050000 && gap2 >= 3990000 && gap2 <= 4050000 )) && ok=0 || ok=1
check "Yeniden deneme aralığı: $(ms "$gap1") ms, $(ms "$gap2") ms (hedef 1 s = 100 tick)" $ok

#==============================================================================
# SENARYO 2: SDA 0'da takılı -> hat kurtarma
#==============================================================================
echo "Senaryo 2: SDA 0'da takılı, hat kurtarma (simülasyon çalışıyor...)"
# Simülatör açık-kollektör hattı elektriksel olarak modellemiyor; firmware
# SCL'yi TRISC3 ile sürdüğü için darbeler TRISC3'ün 1 -> 0 geçişleri olarak
# sayılır. Bir kurtarma = 9 saat darbesi + STOP için 1 kez daha SCL = 0.
# İlk darbenin 0 ve 1 süreleri komut çevrimi olarak ölçülür.
recovery_scl() {   # $1 = SDA'nın bırakılacağı darbe (0 = hiç)
    cat <<EOF
$MAILBOX_CFG
testbench for "pic16f877a" is
begin
    process is
        variable n : integer;
        variable lo : integer;
        variable hi : integer;
    begin
        RC3 <= '1';
        RC4 <= '0';                  -- sensör SDA'yı 0'da tutuyor
        n := 0;
        m0 <= 0;
        loop
            wait until TRISC.TRISC3 == '0';
            n := n + 1;
            m0 <= n;
            if n == 1 then
                lo := 0;
                loop
                    wait for 1 ic;
                    lo := lo + 1;
                    exit when TRISC.TRISC3 == '1';
                end loop;
                hi := 0;
                loop
                    wait for 1 ic;
                    hi := hi + 1;
                    exit when TRISC.TRISC3 == '0';
                end loop;
                m1 <= lo;
                m2 <= hi;
                n := n + 1;
                m0 <= n;
            else
                wait until TRISC.TRISC3 == '1';
            end if;
            if n == $1 then
                RC4 <= '1';          -- sensör SDA'yı bıraktı
            end if;
        end loop;
    end process;
end testbench;
EOF
}
for variant in a b; do
    if [[ $variant == a ]]; then release=0; else release=3; fi
    recovery_scl $release > "$WORK/s2$variant.scl"
    {
        mdb_header "$WORK/s2${variant}_tx.txt" "$WORK/s2$variant.scl"
        echo "break *0x$A_MPU_INIT"     # açılıştaki ilk kurtarmadan sonra
        echo "Run"
        echo "Wait 30000"
        echo "x /r1xb 0xE0"
        echo "x /r1xb 0xE1"
        echo "x /r1xb 0xE2"
        diag_cmds
        echo "delete"
        echo "break *0x$A_TASK500 4"    # t = 2,5 s
        echo "Continue"
        echo "Wait 60000"
        diag_cmds
        echo "quit"
    } > "$WORK/s2${variant}_cmds.txt"
    run_mdb "$WORK/s2${variant}_cmds.txt" "$WORK/s2${variant}_mdb.log"
    D=($(read_bytes "$WORK/s2${variant}_mdb.log"))
    tx_packets "$WORK/s2${variant}_tx.txt"
    if [[ $variant == a ]]; then
        lo=${D[1]:-0}; hi=${D[2]:-0}
        [[ "${D[0]:-x}" == 10 && "${D[5]:-x}" == 1 ]] && ok=0 || ok=1
        check "a) SDA hiç bırakılmıyor: açılışta ${D[0]:-?} kez SCL = 0 (9 saat darbesi + STOP), i2c_recover = ${D[5]:-?}" $ok
        # I2C standart mod alt sınırları: tLOW >= 4,7 µs (19 çevrim),
        # tHIGH >= 4,0 µs (16 çevrim). Daha yavaş saat her zaman serbest.
        (( lo >= 19 && hi >= 16 && lo + hi <= 80 )) && ok=0 || ok=1
        check "   Saat darbesi: 0 süresi $lo çevrim ($(awk -v c="$lo" 'BEGIN{printf "%.2f", c/4}') µs), 1 süresi $hi çevrim ($(awk -v c="$hi" 'BEGIN{printf "%.2f", c/4}') µs) -> $(awk -v c=$((lo + hi)) 'BEGIN{printf "%.0f", 4000/c}') kHz (standart mod: tLOW >= 4,7 µs, tHIGH >= 4,0 µs)" $ok
        # D[7..10] = t = 2,5 s'deki sensor_ok, i2c_err, i2c_recover, i2c_last
        # Kurtarma sayısı = açılıştaki hat kurulumu + her başarısız deneme
        [[ "${D[7]:-x}" == 0 && "${D[8]:-x}" == 3 && "${D[9]:-x}" == 4 && ${#V[@]} -ge 240 && ${#T[@]} -ge 24 && $NBAD -eq 0 ]] && ok=0 || ok=1
        check "   t = 2,5 s: sensor_ok = ${D[7]:-?}, ${D[8]:-?} başarısız deneme, her birinde yeniden kurtarma (i2c_recover = ${D[9]:-?} = açılış + ${D[8]:-?}), telemetri sürüyor (${#V[@]} \$V, ${#T[@]} \$T)" $ok
    else
        [[ "${D[0]:-x}" == 4 && "${D[5]:-x}" == 1 ]] && ok=0 || ok=1
        check "b) SDA 3. darbede bırakıldı: ${D[0]:-?} kez SCL = 0 (3 darbe + STOP), darbeler orada kesildi" $ok
        [[ "${D[9]:-x}" == 1 && "${D[8]:-0}" -ge 3 ]] && ok=0 || ok=1
        check "   Hat serbest kaldı: sonraki denemelerde kurtarma gerekmedi (i2c_recover = ${D[9]:-?}, i2c_err = ${D[8]:-?})" $ok
    fi
done

#==============================================================================
# SENARYO 3: Sahte sensör bağlı
#==============================================================================
echo "Senaryo 3: sahte MPU6050 bağlı (simülasyon çalışıyor...)"
fake_mpu_scl 104 0 0 > "$WORK/s3.scl"      # WHO_AM_I = 0x68
{
    mdb_header "$WORK/s3_tx.txt" "$WORK/s3.scl"
    echo "break *0x$A_TASK500 4"            # t = 2,5 s
    echo "Run"
    echo "Wait 60000"
    read_mailbox_cmds 6
    diag_cmds
    echo "quit"
} > "$WORK/s3_cmds.txt"
run_mdb "$WORK/s3_cmds.txt" "$WORK/s3_mdb.log"
M=($(read_bytes "$WORK/s3_mdb.log"))
[[ "${M[0]:-x}" == 1 && "${M[1]:-x}" == 3 && "${M[2]:-x}" == 8 ]] && ok=0 || ok=1
check "Başlatma yazmaçları: PWR_MGMT_1 = 0x$(printf '%02X' "${M[0]:-0}"), CONFIG = 0x$(printf '%02X' "${M[1]:-0}"), ACCEL_CONFIG = 0x$(printf '%02X' "${M[2]:-0}") (beklenen 01, 03, 08)" $ok
[[ "${M[6]:-x}" == 1 && "${M[7]:-x}" == 0 ]] && ok=0 || ok=1
check "WHO_AM_I = 0x68 kabul edildi: sensor_ok = ${M[6]:-?}, i2c_err = ${M[7]:-?}" $ok
reads=$(( (${M[5]:-0} - ${M[4]:-0} + 256) % 256 ))
[[ $reads -eq 100 ]] && ok=0 || ok=1
check "1-2 s arasında $reads ivme okuması (her 10 ms'de bir burst okuma -> 100)" $ok
tx_packets "$WORK/s3_tx.txt"
[[ "${V[199]:-}" == V,1234,FEDC,2000 && $(t_sensor 19) == 1 && $NBAD -eq 0 ]] && ok=0 || ok=1
check "2,0 s: \$${V[199]:-?} (beklenen V,1234,FEDC,2000), \$${T[19]:-?} (bayrak bit0 sensor_ok = 1)" $ok

#==============================================================================
# SENARYO 4: Çalışırken kablo kopuyor, sonra geri takılıyor
#==============================================================================
echo "Senaryo 4: kablo kopması ve geri takılma (simülasyon çalışıyor...)"
# t = 1,25 s kopar (sensör NACK verir), t = 3,2 s geri takılır.
# Beklenen: 1,25 s'de okuma hatası -> sensor_ok = 0; 2,25 s'de deneme
# (NACK); 3,25 s'de deneme başarılı -> sensor_ok = 1.
fake_mpu_scl 104 1250 3200 > "$WORK/s4.scl"
{
    mdb_header "$WORK/s4_tx.txt" "$WORK/s4.scl"
    echo "break *0x$A_TASK500 8"            # t = 4,5 s
    echo "Run"
    echo "Wait 90000"
    diag_cmds
    echo "quit"
} > "$WORK/s4_cmds.txt"
run_mdb "$WORK/s4_cmds.txt" "$WORK/s4_mdb.log"
D=($(read_bytes "$WORK/s4_mdb.log"))
tx_packets "$WORK/s4_tx.txt"
S=""; for i in 4 9 14 19 24 29 34 39; do S+=$(t_sensor $i); done
[[ "$S" == "11000011" ]] && ok=0 || ok=1
check "\$T sensor_ok bayrağı (0,5 s ... 4,0 s, 500 ms arayla): $S (beklenen 11000011: 1,25 s'de koptu, 3,25 s'deki denemede döndü)" $ok
# Kopma anı: 1,25 s'ye kadar veri var, hemen ardından 0
[[ "${V[123]:-}" == V,1234,FEDC,2000 && "${V[126]:-}" == V,0000,0000,0000 && "${V[199]:-}" == V,0000,0000,0000 && "${V[399]:-}" == V,1234,FEDC,2000 && $NBAD -eq 0 ]] && ok=0 || ok=1
check "\$V: 1,24 s ${V[123]:-?} | 1,27 s ${V[126]:-?} | 2,0 s ${V[199]:-?} | 4,0 s ${V[399]:-?} (kopukken 0, dönünce veri)" $ok
[[ "${D[0]:-x}" == 1 && "${D[1]:-x}" == 2 && "${D[3]:-x}" == 2 ]] && ok=0 || ok=1
check "sensor_ok = ${D[0]:-?}, i2c_err = ${D[1]:-?} (kopma + 1 başarısız deneme), son hata kodu = ${D[3]:-?} (2 = NACK)" $ok

#==============================================================================
# SENARYO 5: Yanlış WHO_AM_I
#==============================================================================
echo "Senaryo 5: yanlış WHO_AM_I (simülasyon çalışıyor...)"
fake_mpu_scl 112 0 0 > "$WORK/s5.scl"      # 0x70 döner
{
    mdb_header "$WORK/s5_tx.txt" "$WORK/s5.scl"
    echo "break *0x$A_TASK500 2"            # t = 1,5 s
    echo "Run"
    echo "Wait 60000"
    read_mailbox_cmds 3
    diag_cmds
    echo "quit"
} > "$WORK/s5_cmds.txt"
run_mdb "$WORK/s5_cmds.txt" "$WORK/s5_mdb.log"
M=($(read_bytes "$WORK/s5_mdb.log"))
[[ "${M[3]:-x}" == 0 && "${M[6]:-x}" == 3 && "${M[0]:-x}" == 0 && "${M[1]:-x}" == 0 && "${M[2]:-x}" == 0 ]] && ok=0 || ok=1
check "WHO_AM_I = 0x70 reddedildi: sensor_ok = ${M[3]:-?}, hata kodu = ${M[6]:-?} (3), ayar yazmaçlarına hiç yazılmadı" $ok

finish "I2C TESTİ"
