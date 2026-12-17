#!/bin/bash
#==============================================================================
# test_timer_adc.sh - Timer1 kesmesi, ADC ve LED zamanlamasını MPLAB X
#                     simülatöründe (mdb) otomatik test eder.
# Kullanım : ./test_timer_adc.sh     (önce build.sh ile derler)
#
# Senaryolar:
#   1) Timer1 periyodu (boşta)
#      Timer1 kesme koduna (isr_tmr1) kesme noktası konur; stopwatch iki
#      durma arasındaki çevrimi ölçer. Her durmada TMR1L de okunur: ön
#      bölücü 1:1 olduğu için TMR1L = taşmadan beri geçen çevrim (kesme
#      girişi gecikmesi). Taşmalar arası gerçek periyot =
#      stopwatch - (bu gecikme - önceki gecikme). Önce 5 tek periyot (her
#      biri tam 40.000 çevrim = 10 ms olmalı), sonra 300 periyot birden:
#      toplam 300 x 40.000 = 12.000.000 çevrim olmalı. Kayma olsaydı (ör.
#      yeniden yüklemede "üzerine yazma"), her periyottaki küçük kayıp 300
#      periyotta birikip açıkça görünürdü.
#   2) Timer1 periyodu (UART yükü altında)
#      Aynı 300 periyot ölçümü, hat neredeyse sürekli dolu olacak şekilde
#      RX'e bayt gönderilirken tekrarlanır. Aynı anda PIC de 100 Hz $V
#      telemetrisi gönderdiği için TX kesmeleri de çalışır. Bu sırada Timer1
#      kesmesi bazen bir UART kesmesinin veya ana döngünün kısa GIE = 0
#      bölgesinin (acil stop yarışı, 13c) arkasında bekler (giriş gecikmesi
#      değişir). "Ekleme" yöntemi bu gecikmeyi telafi ettiği için taşmalar
#      arası periyot yine tam 40.000 çevrim olmalı ve kayma birikmemeli.
#      DETAY=1 ./test_timer_adc.sh : ek olarak her kesmede durup periyodu ve
#      kesme girişindeki TMR1L'yi (gecikmenin göstergesi) kaydeder. Gecikmiş
#      kesmelerin gerçekten oluştuğunu gösterir; ~2,5 dakika sürer.
#   3) ADC
#      SCL stimulus ile AN0'a sırayla 1000, 2500, 4000, 0 mV verilir.
#      Beklenen 8 bitlik değer = V / 5000 mV * 255 (referans VDD = 5 V):
#      51, 127-128, 204, 0. $T paketlerinin sıcaklık alanı (ttt) buna göre
#      değişmeli (±2).
#   4) LED
#      PC yok -> bağlantı koptu -> LED yavaş yanıp söner; RD3 (ve RD2 kalp
#      atışı) her 500 ms'de
#      (±0,5 ms) değişmeli.
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_timer_adc

A_ISR_T1=$(addr_of isr_tmr1)
A_TASK500=$(addr_of task_500ms)
A_TOT_L=$(addr_of rx_total_l)
A_TOT_H=$(addr_of rx_total_h)
A_OVF=$(addr_of err_ovf)

PERIOD=40000          # 10 ms = 40.000 komut çevrimi (Fcy = 4 MHz)
N=300                 # uzun ölçümdeki periyot sayısı

# Timer1 ölçüm komutları: ilk kesmeyi geç (açılışı içerir), 5 tek periyot,
# sonra N periyotluk tek ölçüm. mdb'de 'break ADR K' K geçişi atlar ve
# K+1'inci geçişte durur; bu yüzden N periyot için K = N - 1.
timer_cmds() {   # $1 = TX dosyası, $2 = SCL dosyası (isteğe bağlı)
    mdb_header "$1" "${2:-}"
    echo "break *0x$A_ISR_T1"
    echo "Run"
    echo "Wait 30000"
    echo "print TMR1L"
    for i in 1 2 3 4 5; do
        echo "Continue"
        echo "Wait 30000"
        echo "stopwatch"
        echo "print TMR1L"
    done
    echo "delete"
    echo "break *0x$A_ISR_T1 $((N - 1))"
    echo "Continue"
    echo "Wait 60000"
    echo "stopwatch"
    echo "print TMR1L"
    echo "x /r1xb 0x$A_TOT_L"
    echo "x /r1xb 0x$A_TOT_H"
    echo "x /r1xb 0x$A_OVF"
    echo "quit"
}

# Timer1 log'unu değerlendir
eval_timer() {   # $1 = log, $2 = başlık, $3 = izin verilen toplam sapma (çevrim)
    local cyc lat single="" total dev ok i p
    cyc=($(stopwatch_cycles "$1"))
    lat=($(awk -F= '/^TMR1L=/ { print $2 + 0 }' "$1"))
    if [[ ${#cyc[@]} -ne 6 || ${#lat[@]} -ne 7 ]]; then
        check "$2: stopwatch/TMR1L ölçümleri okunamadı (${#cyc[@]}/6, ${#lat[@]}/7)" 1
        return
    fi
    # Gerçek periyot = durmalar arası çevrim - (giriş gecikmesindeki değişim)
    ok=0
    for i in 0 1 2 3 4; do
        p=$(( cyc[i] - (lat[i + 1] - lat[i]) ))
        single+="$p "
        (( p == PERIOD )) || ok=1
    done
    single=${single% }
    check "$2: tek periyotlar (taşmadan taşmaya) = ${single// /, } çevrim (hedef $PERIOD = 10,000 ms; kesme girişi gecikmeleri: ${lat[*]:0:6} çevrim)" $ok
    total=$(( cyc[5] - (lat[6] - lat[5]) ))
    dev=$(( total - N * PERIOD ))
    (( dev >= -$3 && dev <= $3 )) && ok=0 || ok=1
    check "$(printf '%s: %d periyot = %d çevrim = %s ms, sapma %+d çevrim (%+.3f µs)' \
        "$2" $N "$total" "$(awk -v c="$total" 'BEGIN { printf "%.4f", c / 4000 }')" \
        "$dev" "$(awk -v d="$dev" 'BEGIN { printf "%.3f", d / 4 }')")" $ok
}

#==============================================================================
# SENARYO 1: Timer1 periyodu, boşta
#==============================================================================
echo "Senaryo 1: Timer1 periyodu, boşta (simülasyon çalışıyor...)"
timer_cmds "$WORK/s1_tx.txt" > "$WORK/s1_cmds.txt"
run_mdb "$WORK/s1_cmds.txt" "$WORK/s1_mdb.log"
eval_timer "$WORK/s1_mdb.log" "Boşta" 0

#==============================================================================
# SENARYO 2: Timer1 periyodu, UART yükü altında
#   ~30 ms'de bir 100 baytlık paket (100 x 260 µs = 26 ms): hat ~%87 dolu.
#   Baytlar büyük harf olduğu için komut olarak yok sayılır; ama her biri
#   kesmeyle alınır, tampona yazılır ve ana döngüde okunur.
#   Paket aralığı tam 30 ms (= 3 Timer1 periyodu) olsaydı baytlar hep
#   Timer1'le aynı fazda gelir ve bir UART kesmesi hiçbir zaman Timer1
#   kesmesini geciktirmezdi (denendi: 120 kesmenin hepsi aynı gecikmeyle
#   girdi). Bu yüzden aralık 120.037 çevrim seçildi: faz her pakette 37
#   çevrim kayar ve zaman zaman çakışma olur.
#==============================================================================
echo "Senaryo 2: Timer1 periyodu, sürekli UART trafiği altında (simülasyon çalışıyor...)"
LOAD_HEX=$(for i in $(seq 1 100); do printf '%02X ' $(( 0x41 + i % 26 )); done | sed 's/ $//')
cat > "$WORK/s2_rx.scl" <<EOF
testbench for "pic16f877a" is
begin
    process is
        variable d : string;
    begin
        wait for 5 ms;
        d := "$LOAD_HEX";
        loop
            packetin(d, RCREG, true);
            wait for 120037 ic;     -- 30 ms + 37 çevrim
        end loop;
    end process;
end testbench;
EOF
timer_cmds "$WORK/s2_tx.txt" "$WORK/s2_rx.scl" > "$WORK/s2_cmds.txt"
run_mdb "$WORK/s2_cmds.txt" "$WORK/s2_mdb.log"
# Yük altında kesme girişi gecikmesi değişir; ön bölücü 1:1 olduğu için
# telafi çevrim çevrimine yapılır: taşmalar arası toplam tam olmalı.
eval_timer "$WORK/s2_mdb.log" "UART yükü altında" 0
C=($(read_bytes "$WORK/s2_mdb.log"))
rx_bytes=$(( ${C[0]:-0} + 256 * ${C[1]:-0} ))
(( rx_bytes > 1000 )) && ok=0 || ok=1
check "Ölçüm sırasında $rx_bytes bayt kesmeyle alındı (rx_total; yük gerçekten vardı)" $ok
[[ "${C[2]:-x}" == 0 ]] && ok=0 || ok=1
check "Tampon taşması yok (err_ovf=${C[2]:-?})" $ok

# --- İsteğe bağlı ayrıntılı ölçüm: her kesmede dur --------------------------
# Kesme koduna girildiğinde TMR1L, taşmadan beri geçen çevrimi gösterir
# (ön bölücü 1:1): normalde kesmeye giriş + bağlam kaydı kadar. Farklı bir
# değer, Timer1 kesmesinin bir UART kesmesi veya GIE = 0 bölgesi yüzünden
# farklı bir gecikmeyle işlendiği anlamına gelir.
if [[ "${DETAY:-0}" == 1 ]]; then
    echo "Senaryo 2 (DETAY): her kesmede duruluyor, ~2,5 dakika sürer..."
    {
        mdb_header "$WORK/s2d_tx.txt" "$WORK/s2_rx.scl"
        echo "break *0x$A_ISR_T1"
        echo "Run"
        echo "Wait 30000"
        for ((i = 1; i <= N; i++)); do
            echo "Continue"
            echo "Wait 30000"
            echo "print TMR1L"
            echo "stopwatch"
        done
        echo "quit"
    } > "$WORK/s2d_cmds.txt"
    run_mdb "$WORK/s2d_cmds.txt" "$WORK/s2d_mdb.log"
    awk -v P=$PERIOD '
        /^TMR1L=/ { lat[$0]++ }
        /^Stopwatch cycle count/ {
            c = $5; n++; sum += c
            if (n == 1 || c < mn) mn = c
            if (n == 1 || c > mx) mx = c
        }
        END {
            printf "         %d periyot: en kısa %d, en uzun %d çevrim; toplam sapma %+d çevrim\n", n, mn, mx, sum - n * P
            printf "         kesme girişinde TMR1L dağılımı:"
            for (k in lat) printf "  %s (%d kez)", k, lat[k]
            printf "\n"
        }' "$WORK/s2d_mdb.log"
fi

#==============================================================================
# SENARYO 3: ADC - AN0 gerilimine göre $T paketinin sıcaklık alanı
#   $T her 100 ms'de, o anki ADC okumasıyla gönderilir (ilki 100 ms'de).
#   500, 1000, 1500, 2000 ms'deki $T'lere (5., 10., 15., 20. paket) bakılır;
#   gerilimler bu anlardan önce değişir.
#==============================================================================
echo "Senaryo 3: ADC, AN0'a farklı gerilimler (simülasyon çalışıyor...)"
cat > "$WORK/s3_adc.scl" <<'EOF'
testbench for "pic16f877a" is
begin
    process is
    begin
        AN0 <= 1000 mV;     -- T(500 ms)  ->  51
        wait for 600 ms;
        AN0 <= 2500 mV;     -- T(1000 ms) -> 127/128
        wait for 500 ms;
        AN0 <= 4000 mV;     -- T(1500 ms) -> 204
        wait for 500 ms;
        AN0 <= 0 mV;        -- T(2000 ms) ->   0
        wait;
    end process;
end testbench;
EOF
{
    mdb_header "$WORK/s3_tx.txt" "$WORK/s3_adc.scl"
    echo "break *0x$A_TASK500 4"      # 5. çağrıda dur (t = 2,5 s)
    echo "Run"
    echo "Wait 60000"
    echo "print ADCON0"
    echo "print ADCON1"
    echo "quit"
} > "$WORK/s3_cmds.txt"
run_mdb "$WORK/s3_cmds.txt" "$WORK/s3_mdb.log"

# $T,ttt,... paketlerinden (sağlaması doğru olanlar) ttt alanını al
ALL_T=($(tx_parse "$WORK/s3_tx.txt" | awk -F'\t' '$1 == "OK" && $2 == "T" { split($3, f, ","); print f[2] }'))
T_VALUES=("${ALL_T[4]:-}" "${ALL_T[9]:-}" "${ALL_T[14]:-}" "${ALL_T[19]:-}")
MV=(1000 2500 4000 0)
if [[ ${#ALL_T[@]} -lt 20 ]]; then
    check "En az 20 adet \$T bekleniyordu, ${#ALL_T[@]} bulundu" 1
else
    for i in 0 1 2 3; do
        exp=$(( MV[i] * 255 / 5000 ))
        got=$((10#${T_VALUES[i]}))
        (( got >= exp - 2 && got <= exp + 2 )) && ok=0 || ok=1
        check "AN0 = ${MV[i]} mV  ->  $(( (i + 1) * 500 )) ms'deki \$T: ttt=${T_VALUES[i]} (beklenen ~$exp)" $ok
    done
fi
adcon0=$(awk -F= '/^ADCON0=/ { print $2; exit }' "$WORK/s3_mdb.log")
adcon1=$(awk -F= '/^ADCON1=/ { print $2; exit }' "$WORK/s3_mdb.log")
[[ "${adcon0:-x}" == $((0x81)) && "${adcon1:-x}" == $((0x0E)) ]] && ok=0 || ok=1
check "ADC ayarları: ADCON0=0x$(printf '%02X' "${adcon0:-0}") (Fosc/32, AN0, açık), ADCON1=0x$(printf '%02X' "${adcon1:-0}") (sola yaslı, sadece AN0 analog)" $ok

#==============================================================================
# SENARYO 4: LED hâlâ 500 ms aralıkla değişiyor mu?
#==============================================================================
echo "Senaryo 4: LED aralığı (simülasyon çalışıyor...)"
check_led 4 499.5 500.5

finish "TIMER/ADC TESTİ"
