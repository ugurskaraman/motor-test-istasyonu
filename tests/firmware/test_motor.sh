#!/bin/bash
#==============================================================================
# test_motor.sh - PWM, rampa, güvenli yön değiştirme ve yön butonunu
#                 MPLAB X simülatöründe (mdb) otomatik test eder.
# Kullanım : ./test_motor.sh     (önce build.sh ile derler)
#
# Ölçüm yöntemi:
#   - Komutlar paket olarak ($S,204 / $D,F / $D,R ...) SCL packetin ile RX'e
#     gönderilir. PC'yi taklit eden süreç ayrıca 200 ms'de bir $P (ping)
#     atar; yoksa 1 s sonra bağlantı bekçisi motoru durdururdu.
#   - SCL "gözlemci" süreçleri pinleri ve yazmaçları izler, ölçtükleri değerleri
#     firmware'in KULLANMADIĞI Bank 1 RAM'ine (0xE0-0xEB, "posta kutusu",
#     tanımı test_lib.sh'de)
#     yazar; test sonunda mdb bu adresleri okur. (SCL'nin report() komutu
#     sayı yazdıramadığı için bu yol seçildi.)
#   - Rampa süreleri mdb'nin değer koşullu veri kesme noktasıyla
#     (watch CCPR1L W:204) ve stopwatch ile ölçülür.
#
# Senaryolar:
#   1) PWM: RC2/CCP1 pininde yüksek süre ve periyot komut çevrimi olarak
#      sayılır. Periyot 256 çevrim (64 µs = 15,625 kHz), yüksek süre CCPR1L
#      çevrim olmalı (görev döngüsü = CCPR1L / 256). İki hızda denenir.
#   2) Rampa: $S,230 + $D,F -> hedef 230, PWM_MAX'ta 204'e kesilmeli.
#      CCPR1L 4 -> 204: 50 adım x 10 ms = 500 ms (0'dan 51 adım = 510 ms).
#      $S,000 -> 200 -> 0: 500 ms. Hız asla 204'ü geçmemeli.
#   3) Güvenli yön değiştirme: motor ileri 204'te dönerken $D,R gelir.
#      Sıra: hız 0'a iner (~500 ms) -> 200 ms bekleme -> yön pinleri 01->10
#      -> hız 204'e çıkar (~510 ms). Ayrı bir olay tabanlı süreç, IN1/IN2
#      her değiştiğinde CCPR1L'ye bakar: hız > 0 iken HİÇ değişmemeli.
#   4) Yön butonu (RB1):
#      a) 15 ms'lik tek parazit (en fazla 2 örnek) -> kabul edilmemeli.
#      b) Zıplamalı basış (2 ms aralıklı 0/1 titreşim), 1,5 s basılı tutma,
#         zıplamalı bırakma -> yön sadece BİR kez değişmeli (dur -> ileri).
#      c) İkinci (temiz) basış -> ileri -> geri, toplam 2 değişim.
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_motor


# Olay tabanlı yön gözlemcisi (SCL süreci):
#   PORTD her değiştiğinde yön bitlerine (PORTD mod 4) bakar. Değiştiyse
#   değişim sayacını (m0) artırır; o an CCPR1L != 0 ise ihlal sayacını (m1)
#   artırır.
DIR_WATCH_PROC='    process is
        variable cur : integer;
        variable prev : integer;
        variable chg : integer;
        variable bad : integer;
    begin
        prev := 0;
        chg := 0;
        bad := 0;
        m0 <= 0;
        m1 <= 0;
        loop
            wait on PORTD;
            cur := PORTD - (PORTD / 4) * 4;
            if cur != prev then
                chg := chg + 1;
                m0 <= chg;
                if CCPR1L != 0 then
                    bad := bad + 1;
                    m1 <= bad;
                end if;
                prev := cur;
            end if;
        end loop;
    end process;'

#==============================================================================
# SENARYO 1: PWM frekansı ve görev döngüsü
#==============================================================================
echo "Senaryo 1: PWM frekansı ve görev döngüsü (simülasyon çalışıyor...)"
# PWM yüksek süresini ve periyodunu 1 komut çevrimi çözünürlükle sayan
# SCL parçası. $1/$2 = yüksek süre / periyot(üst) / periyot(alt) hedefleri
pwm_measure() {
    cat <<EOF
        hi := 0;
        wait until RC2 == '1';
        loop
            wait for 1 ic;
            hi := hi + 1;
            exit when RC2 == '0';
        end loop;
        per := hi;
        loop
            wait for 1 ic;
            per := per + 1;
            exit when RC2 == '1';
        end loop;
        $1 <= hi;
        $2 <= per / 256;
        $3 <= per - (per / 256) * 256;
        $4 <= CCPR1L;
EOF
}
cat > "$WORK/s1.scl" <<EOF
$MAILBOX_CFG
testbench for "pic16f877a" is
begin
    -- Ölçüm süreci (komutları aşağıdaki PC süreci gönderir)
    process is
        variable hi : integer;
        variable per : integer;
    begin
        wait for 1500 ms;            -- \$S,204 + \$D,F sonrası rampa bitti
$(pwm_measure m0 m1 m2 m3)
        wait for 1100 ms;            -- 1,7 s'deki \$S,077 sonrası rampa bitti
$(pwm_measure m4 m5 m6 m7)
        m8 <= 85;                    -- bitti işareti (0x55)
        wait;
    end process;

$(python3 test_helpers.py scl --ping 100:4000 '10:S,204' '20:D,F' '1700:S,077')
end testbench;
EOF
{
    mdb_header "$WORK/s1_tx.txt" "$WORK/s1.scl"
    echo "Run"
    echo "Sleep 8000"
    echo "Halt"
    read_mailbox_cmds 9
    echo "quit"
} > "$WORK/s1_cmds.txt"
run_mdb "$WORK/s1_cmds.txt" "$WORK/s1_mdb.log"
M=($(read_bytes "$WORK/s1_mdb.log"))
if [[ "${M[8]:-0}" != 85 ]]; then
    check "PWM ölçümü tamamlanamadı (simülasyon yeterince ilerlemedi)" 1
else
    for k in 0 4; do
        hi=${M[k]}; per=$(( M[k+1] * 256 + M[k+2] )); ccp=${M[k+3]}
        freq=$(awk -v p="$per" 'BEGIN { printf "%.3f", 4000 / p }')
        duty=$(awk -v h="$hi" -v p="$per" 'BEGIN { printf "%.1f", 100 * h / p }')
        [[ $per -eq 256 ]] && ok=0 || ok=1
        check "CCPR1L=$ccp: PWM periyodu $per çevrim = $(awk -v p="$per" 'BEGIN { printf "%.0f", p / 4 }') µs -> $freq kHz (beklenen 256 çevrim, 15,625 kHz)" $ok
        [[ $hi -eq $ccp ]] && ok=0 || ok=1
        check "CCPR1L=$ccp: yüksek süre $hi çevrim, görev döngüsü %$duty (beklenen CCPR1L/256 = $ccp çevrim)" $ok
    done
fi

#==============================================================================
# SENARYO 2: Rampa süreleri ve PWM_MAX sınırı
#==============================================================================
echo "Senaryo 2: rampa süreleri ve PWM_MAX sınırı (simülasyon çalışıyor...)"
# $S,230: PWM_MAX'ı (204) aşan istek kesilmeli
cat > "$WORK/s2.scl" <<EOF
testbench for "pic16f877a" is
begin
$(python3 test_helpers.py scl --ping 100:4000 '10:S,230' '20:D,F' '1510:S,000')
end testbench;
EOF
{
    mdb_header "$WORK/s2_tx.txt" "$WORK/s2.scl"
    echo "watch CCPR1L W:4"       # kalkışın ilk adımı
    echo "Run"
    echo "Wait 30000"
    echo "delete"
    echo "watch CCPR1L W:204"     # hedefe varış
    echo "Continue"
    echo "Wait 30000"
    echo "stopwatch"
    echo "delete"
    echo "watch CCPR1L W:200"     # \$S,000 sonrası ilk yavaşlama adımı
    echo "Continue"
    echo "Wait 30000"
    echo "delete"
    echo "watch CCPR1L W:0"       # tam duruş
    echo "Continue"
    echo "Wait 30000"
    echo "stopwatch"
    echo "quit"
} > "$WORK/s2_cmds.txt"
run_mdb "$WORK/s2_cmds.txt" "$WORK/s2_mdb.log"
SW=($(stopwatch_cycles "$WORK/s2_mdb.log"))
up=${SW[0]:-0}; down=${SW[1]:-0}
ms_of() { awk -v c="$1" 'BEGIN { printf "%.3f", c / 4000 }'; }
(( up >= 1999000 && up <= 2001000 )) && ok=0 || ok=1
check "Kalkış rampası: CCPR1L 4 -> 204 $(ms_of "$up") ms (50 adım x 10 ms; 0'dan itibaren 51 adım = ~510 ms)" $ok
(( down >= 1999000 && down <= 2001000 )) && ok=0 || ok=1
check "Duruş rampası: CCPR1L 200 -> 0 $(ms_of "$down") ms" $ok
# $T,ttt,hhh,... -> en yüksek hhh (anlık hız)
hmax=$(tx_parse "$WORK/s2_tx.txt" | awk -F'\t' '$2 == "T" { split($3, f, ","); print f[3] }' | sort -n | tail -1)
[[ "${hmax:-x}" == 204 ]] && ok=0 || ok=1
check "\$S,230 PWM_MAX'ta kesildi: \$T paketlerindeki en yüksek hız ${hmax:-?}" $ok

#==============================================================================
# SENARYO 3: Güvenli yön değiştirme (ileri -> geri)
#==============================================================================
echo "Senaryo 3: dönerken \$D,R komutu, güvenli yön değiştirme (simülasyon çalışıyor...)"
cat > "$WORK/s3.scl" <<EOF
$MAILBOX_CFG
testbench for "pic16f877a" is
begin
$(python3 test_helpers.py scl --ping 100:60000 '10:S,204' '20:D,F' '1500:D,R')

    -- Süre ölçen gözlemci: 0,1 ms çözünürlük (her adım 'wait for 100 us')
    process is
        variable n : integer;
    begin
        wait for 1400 ms;            -- motor ileri 204'te dönüyor
        m2 <= PORTD;                 -- önceki yön (PORTD<1:0> = 01)
        m3 <= CCPR1L;                -- önceki hız (204)
        wait until CCPR1L != 204;    -- yavaşlama başladı
        n := 0;
        loop
            wait for 100 us;
            n := n + 1;
            exit when CCPR1L == 0;
        end loop;
        m4 <= n / 256;               -- yavaşlama süresi (x 0,1 ms)
        m5 <= n - (n / 256) * 256;
        n := 0;
        loop
            wait for 100 us;
            n := n + 1;
            exit when PORTD.RD1 == '1';
        end loop;
        m6 <= n / 256;               -- hız 0 -> yön değişimi arası bekleme
        m7 <= n - (n / 256) * 256;
        m8 <= PORTD;                 -- yeni yön (PORTD<1:0> = 10)
        m9 <= CCPR1L;                -- yön değiştiği andaki hız (0 olmalı)
        n := 0;
        loop
            wait for 100 us;
            n := n + 1;
            exit when CCPR1L == 204;
        end loop;
        mA <= n / 256;               -- yön değişimi -> hız tekrar 204
        mB <= n - (n / 256) * 256;
        wait;
    end process;

$DIR_WATCH_PROC
end testbench;
EOF
{
    mdb_header "$WORK/s3_tx.txt" "$WORK/s3.scl"
    echo "Run"
    echo "Sleep 9000"
    echo "Halt"
    read_mailbox_cmds 12
    echo "quit"
} > "$WORK/s3_cmds.txt"
run_mdb "$WORK/s3_cmds.txt" "$WORK/s3_mdb.log"
M=($(read_bytes "$WORK/s3_mdb.log"))
t_ms() { awk -v n="$1" 'BEGIN { printf "%.1f", n / 10 }'; }
if [[ ${#M[@]} -ne 12 ]]; then
    check "Yön değiştirme ölçümü okunamadı" 1
else
    dec=$(( M[4] * 256 + M[5] )); wt=$(( M[6] * 256 + M[7] )); acc=$(( M[10] * 256 + M[11] ))
    [[ $(( M[2] & 3 )) -eq 1 && ${M[3]} -eq 204 ]] && ok=0 || ok=1
    check "Başlangıç: ileri (IN2:IN1=$(( (M[2] >> 1) & 1 ))$(( M[2] & 1 ))), hız ${M[3]}" $ok
    (( dec >= 4990 && dec <= 5010 )) && ok=0 || ok=1
    check "1) Hız rampayla 0'a indi: $(t_ms $dec) ms" $ok
    (( wt >= 1995 && wt <= 2005 )) && ok=0 || ok=1
    check "2) Motor durduktan sonra $(t_ms $wt) ms beklendi (hedef 200 ms)" $ok
    [[ $(( M[8] & 3 )) -eq 2 && ${M[9]} -eq 0 ]] && ok=0 || ok=1
    check "3) Yön pinleri geri oldu (IN2:IN1=$(( (M[8] >> 1) & 1 ))$(( M[8] & 1 ))), o anda CCPR1L=${M[9]}" $ok
    (( acc >= 5090 && acc <= 5110 )) && ok=0 || ok=1
    check "4) Hız rampayla tekrar 204'e çıktı: $(t_ms $acc) ms" $ok
    [[ ${M[0]} -eq 2 && ${M[1]} -eq 0 ]] && ok=0 || ok=1
    check "Olay gözlemcisi: yön pinleri ${M[0]} kez değişti (dur->ileri, ileri->geri), hız > 0 iken değişim: ${M[1]}" $ok
fi

#==============================================================================
# SENARYO 4: Yön butonu (RB1), zıplama ve basılı tutma
#==============================================================================
echo "Senaryo 4: yön butonu, zıplama süzme ve basılı tutma (simülasyon çalışıyor...)"
cat > "$WORK/s4.scl" <<EOF
$MAILBOX_CFG
testbench for "pic16f877a" is
begin
    process is
        variable i : integer;
    begin
        RB1 <= '0';
        wait for 100 ms;

        -- a) 15 ms'lik tek parazit: en fazla 2 örneğe denk gelir -> yok sayılmalı
        RB1 <= '1';
        wait for 15 ms;
        RB1 <= '0';
        wait for 400 ms;
        m2 <= m0;                    -- anlık görüntü: değişim sayısı (0 olmalı)

        -- b) zıplamalı basış: 6 kez 2 ms '1' / 1 ms '0'
        i := 0;
        loop
            RB1 <= '1';
            wait for 2 ms;
            RB1 <= '0';
            wait for 1 ms;
            i := i + 1;
            exit when i == 6;
        end loop;
        RB1 <= '1';
        wait for 1500 ms;            -- basılı tut: tekrar tetiklememeli
        -- zıplamalı bırakma: 5 kez 2 ms '0' / 1 ms '1'
        i := 0;
        loop
            RB1 <= '0';
            wait for 2 ms;
            RB1 <= '1';
            wait for 1 ms;
            i := i + 1;
            exit when i == 5;
        end loop;
        RB1 <= '0';
        wait for 500 ms;
        m3 <= m0;                    -- anlık görüntü: 1 olmalı (dur -> ileri)
        m4 <= PORTD;

        -- c) ikinci (temiz) basış: ileri -> geri
        RB1 <= '1';
        wait for 200 ms;
        RB1 <= '0';
        wait for 700 ms;
        m5 <= m0;                    -- 2 olmalı
        m6 <= PORTD;
        m7 <= 85;                    -- bitti işareti
        wait;
    end process;

-- Bağlantı bekçisi motoru durdurmasın diye PC 200 ms'de bir ping atar
$(python3 test_helpers.py scl --ping 100:60000)

$DIR_WATCH_PROC
end testbench;
EOF
{
    mdb_header "$WORK/s4_tx.txt" "$WORK/s4.scl"
    echo "Run"
    echo "Sleep 9000"
    echo "Halt"
    read_mailbox_cmds 8
    echo "quit"
} > "$WORK/s4_cmds.txt"
run_mdb "$WORK/s4_cmds.txt" "$WORK/s4_mdb.log"
M=($(read_bytes "$WORK/s4_mdb.log"))
if [[ "${M[7]:-0}" != 85 ]]; then
    check "Buton senaryosu tamamlanamadı (simülasyon yeterince ilerlemedi)" 1
else
    [[ ${M[2]} -eq 0 ]] && ok=0 || ok=1
    check "a) 15 ms'lik parazit yok sayıldı (yön değişimi: ${M[2]})" $ok
    [[ ${M[3]} -eq 1 && $(( M[4] & 3 )) -eq 1 ]] && ok=0 || ok=1
    check "b) Zıplamalı basış + 1,5 s basılı tutma: yön ${M[3]} kez değişti, yön ileri (IN2:IN1=$(( (M[4] >> 1) & 1 ))$(( M[4] & 1 )))" $ok
    [[ ${M[5]} -eq 2 && $(( M[6] & 3 )) -eq 2 ]] && ok=0 || ok=1
    check "c) İkinci basış: toplam ${M[5]} değişim, yön geri (IN2:IN1=$(( (M[6] >> 1) & 1 ))$(( M[6] & 1 )))" $ok
    [[ ${M[1]} -eq 0 ]] && ok=0 || ok=1
    check "Hız > 0 iken yön değişimi: ${M[1]}" $ok
fi

finish "MOTOR TESTİ"
