#!/bin/bash
#==============================================================================
# test_protocol.sh - Paket protokolünü, kesmeli gönderimi ve bağlantı
#                    bekçisini MPLAB X simülatöründe (mdb) test eder.
# Kullanım : ./test_protocol.sh     (önce build.sh ile derler)
#
# PC, test_helpers.py'nin ürettiği TEK bir SCL süreciyle taklit edilir:
# sağlaması hesaplanmış komutlar + her 200 ms'de bir $P (ping). PIC'in
# gönderdiği her şey TX dosyasına yazılır ve test_helpers.py ile ayrıştırılır
# (her paketin sağlaması kontrol edilir).
#
# Senaryolar:
#   1) Geçerli komutlar: $S, $D -> $K; ping'e yanıt yok; motor komutlara
#      uyuyor. 1 saniyelik çıktıda (iki $E arası) 100 $V, 10 $T.
#   2) Hatalı paketler: yanlış sağlama, bilinmeyen tip, çok uzun paket,
#      yarım paket + yeni '$', aralık dışı / bozuk alan, hex olmayan sağlama
#      -> doğru $N kodları; ardından gelen geçerli komut yine çalışıyor.
#   3) Acil stop: $X -> fren (IN1 = IN2 = 1, ENA = 1, hız 0), hareket
#      komutları $N,3; $R -> kilit açılıyor, yeni $S/$D kabul ediliyor.
#   4) Bağlantı bekçisi: ping kesilince 1 s sonra bayrak kalkıyor, motor
#      rampayla duruyor; ping dönünce motor kendiliğinden kalkmıyor.
#   5) Yanıt seli: 30 komut art arda -> TX tamponu dolar; ana döngü
#      beklemez, paketler bütün olarak atlanır (tx_drop), hiçbir paket yarım
#      çıkmaz.
#   Her senaryoda: tick_lag_max = 1 (hiçbir 10 ms dilimi kaçmadı).
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_protocol

A_LAG=$(addr_of tick_lag_max)
A_DROP=$(addr_of tx_drop)
A_ERRCS=$(addr_of err_cs)
A_LINK=$(addr_of link_lost)
A_ESTOP=$(addr_of estop)
A_TASK500=$(addr_of task_500ms)
diag_cmds() { printf 'x /r1xb 0x%s\n' "$A_LAG" "$A_DROP" "$A_ERRCS" "$A_LINK" "$A_ESTOP"; }

# Senaryoyu çalıştır: $1 = ad, $2 = task_500ms geçiş sayısı (durma anı =
# ($2 + 1) x 500 ms), $3... = mdb'de durunca çalışacak ek komutlar
run_scn() {
    local name=$1 pass=$2; shift 2
    {
        mdb_header "$WORK/${name}_tx.txt" "$WORK/${name}.scl"
        echo "break *0x$A_TASK500 $pass"
        echo "Run"
        echo "Wait 120000"
        diag_cmds
        for c in "$@"; do echo "$c"; done
        echo "quit"
    } > "$WORK/${name}_cmds.txt"
    run_mdb "$WORK/${name}_cmds.txt" "$WORK/${name}_mdb.log"
    tx_parse "$WORK/${name}_tx.txt" > "$WORK/${name}_pk.txt"
}
# Ortak kontroller: bütün paketlerin sağlaması doğru, tick kaçmadı
common_checks() {
    local name=$1 bad n lag
    n=$(wc -l < "$WORK/${name}_pk.txt" | tr -d ' ')
    bad=$(grep -vc '^OK' "$WORK/${name}_pk.txt" || true)
    [[ $n -gt 0 && $bad -eq 0 ]] && ok=0 || ok=1
    check "Gönderilen $n paketin hepsi bütün ve sağlaması doğru (bozuk: $bad)" $ok
    lag=${D[0]:-x}
    [[ "$lag" == 1 ]] && ok=0 || ok=1
    check "tick_count - tick_done en fazla $lag oldu (hiçbir 10 ms dilimi kaçmadı)" $ok
}
# Yanıtların ($K / $N) sırası, boşlukla ayrılmış
responses() { awk -F'\t' '$2 == "K" || $2 == "N" { printf "%s ", $3 }' "$WORK/$1_pk.txt" | sed 's/ $//'; }
# $T paketleri (gövde), sırayla
t_list() { awk -F'\t' '$2 == "T" { print $3 }' "$WORK/$1_pk.txt"; }
regval() { awk -F= -v r="$2" '$1 == r { print $2; exit }' "$WORK/$1_mdb.log"; }

#==============================================================================
# SENARYO 1: Geçerli komutlar, yanıtlar ve telemetri hızı
#==============================================================================
echo "Senaryo 1: geçerli komutlar ve telemetri (simülasyon çalışıyor...)"
pc_scl "$WORK/s1.scl" --ping 100:3500 '150:S,128' '160:D,F' '2050:S,064' '2060:D,R'
run_scn s1 6 "print CCPR1L" "print PORTD"          # t = 3,5 s
D=($(read_bytes "$WORK/s1_mdb.log"))
common_checks s1
first=$(head -1 "$WORK/s1_pk.txt" | cut -f3)
[[ "$first" == "I,MOTOR TEST v0.3" ]] && ok=0 || ok=1
check "Açılış paketi: \$$first" $ok
r=$(responses s1)
[[ "$r" == "K,S K,D K,S K,D" ]] && ok=0 || ok=1
check "Yanıtlar: $r (beklenen K,S K,D K,S K,D; 17 ping'e yanıt yok)" $ok
T=($(t_list s1))
t19=${T[18]:-?}; t34=${T[33]:-?}
[[ "$t19" == T,???,128,F,11,00 ]] && ok=0 || ok=1
check "1,9 s: \$$t19 (hız 128, ileri)" $ok
[[ "$t34" == T,???,064,R,11,00 ]] && ok=0 || ok=1
check "3,4 s: \$$t34 (yavaşla -> 200 ms bekle -> geri, hız 64)" $ok
ccp=$(regval s1 CCPR1L); pd=$(regval s1 PORTD)
[[ "$ccp" == 64 && $(( ${pd:-0} & 3 )) -eq 2 ]] && ok=0 || ok=1
check "Donanım: CCPR1L = ${ccp:-?}, IN2:IN1 = $(( (${pd:-0} >> 1) & 1 ))$(( ${pd:-0} & 1 ))" $ok
# İki ardışık $E arasındaki paketler = 1 saniyelik çıktı
read nv nt <<< "$(awk -F'\t' '$2 == "E" { e++; next } e == 1 && $2 == "V" { v++ } e == 1 && $2 == "T" { t++ } END { print v + 0, t + 0 }' "$WORK/s1_pk.txt")"
[[ $nv -eq 100 && $nt -eq 10 ]] && ok=0 || ok=1
check "İki \$E arasındaki 1 s'lik çıktı: $nv \$V (100 Hz), $nt \$T (10 Hz)" $ok
e1=$(awk -F'\t' '$2 == "E" { print $3; exit }' "$WORK/s1_pk.txt")
[[ "$e1" =~ ^E,00,00,[0-9A-F]{2},00$ ]] && ok=0 || ok=1
check "Hata sayaçları: \$$e1 (sağlama 0, UART 0, I2C = sensör yok denemeleri, atlanan 0)" $ok

#==============================================================================
# SENARYO 2: Hatalı paketler ve toparlanma
#==============================================================================
echo "Senaryo 2: hatalı paketler (simülasyon çalışıyor...)"
pc_scl "$WORK/s2.scl" --ping 100:2500 \
    '250:badcs:S,100' \
    '350:Q,1' \
    '450:raw:$S,1234567890123456789*00\r\n' \
    '550:raw:$S,10' '560:D,F' \
    '650:S,300' \
    '750:S,1x0' \
    '850:raw:$S,100*ZZ\r\n' \
    '950:X,1' \
    '1050:raw:gurultu \x01\x7f\r\n' \
    '1150:S,100' \
    '1250:raw:$D,R*3a\r\n'
run_scn s2 4                                        # t = 2,5 s
D=($(read_bytes "$WORK/s2_mdb.log"))
common_checks s2
r=$(responses s2)
exp="N,1 N,2 N,4 N,4 K,D N,4 N,4 N,4 N,4 K,S K,D"
[[ "$r" == "$exp" ]] && ok=0 || ok=1
check "Yanıtlar: $r" $ok
echo "         beklenen: sağlama N,1 | bilinmeyen N,2 | çok uzun N,4 | yarım paket N,4 + sonraki K,D |"
echo "                   \$S,300 N,4 | \$S,1x0 N,4 | sağlama 'ZZ' N,4 | \$X,1 N,4 | gürültü: yanıt yok |"
echo "                   \$S,100 K,S | küçük harf sağlama (\$D,R*3a) K,D"
[[ "${D[2]:-x}" == 1 && "${D[4]:-x}" == 0 ]] && ok=0 || ok=1
check "err_cs = ${D[2]:-?} (sadece gerçek sağlama hatası sayıldı), acil stop yok (estop = ${D[4]:-?})" $ok
T=($(t_list s2)); tl=${T[$(( ${#T[@]} - 1 ))]:-?}
[[ "$tl" == T,???,100,R,11,00 ]] && ok=0 || ok=1
check "Toparlandı: son durum \$$tl (hız 100, geri)" $ok

#==============================================================================
# SENARYO 3: Acil stop kilidi
#==============================================================================
echo "Senaryo 3: acil stop (simülasyon çalışıyor...)"
pc_scl "$WORK/s3.scl" --ping 100:5000 '150:S,204' '160:D,F' \
    '1450:X' '1550:S,100' '1650:D,R' '1750:D,S' '1850:P' \
    '2250:R' '2350:S,100' '2450:D,F'
{
    mdb_header "$WORK/s3_tx.txt" "$WORK/s3.scl"
    echo "break *0x$A_TASK500 3"                       # t = 2,0 s (kilitli)
    echo "Run"; echo "Wait 120000"
    echo "x /r1xb 0x$A_ESTOP"
    echo "print PORTD"; echo "print PORTC"; echo "print CCP1CON"; echo "print CCPR1L"; echo "print TRISC"
    echo "delete"
    echo "break *0x$A_TASK500 5"                       # +3 s -> t = 5,0 s
    echo "Continue"; echo "Wait 120000"
    diag_cmds
    echo "print PORTD"; echo "print CCP1CON"; echo "print CCPR1L"
    echo "quit"
} > "$WORK/s3_cmds.txt"
run_mdb "$WORK/s3_cmds.txt" "$WORK/s3_mdb.log"
tx_parse "$WORK/s3_tx.txt" > "$WORK/s3_pk.txt"
B=($(read_bytes "$WORK/s3_mdb.log")); D=("${B[@]:1}")
common_checks s3
r=$(responses s3)
[[ "$r" == "K,S K,D K,X N,3 N,3 N,3 K,R K,S K,D" ]] && ok=0 || ok=1
check "Yanıtlar: $r (X -> kilit, S/D/D,S -> N,3, ping yine kabul, R -> açıldı)" $ok
PV=($(awk -F= '/^(PORTD|PORTC|CCP1CON|CCPR1L)=/ { print $2 }' "$WORK/s3_mdb.log"))
pd=${PV[0]:-0}; pc=${PV[1]:-0}; ccp1=${PV[2]:-x}; ccpr=${PV[3]:-x}
[[ "${B[0]:-x}" == 1 && $(( pd & 3 )) -eq 3 && $(( pc & 4 )) -eq 4 && "$ccp1" == 0 && "$ccpr" == 0 ]] && ok=0 || ok=1
check "t = 2,0 s kilitli: IN2:IN1 = $(( (pd >> 1) & 1 ))$(( pd & 1 )), ENA (RC2) = $(( (pc >> 2) & 1 )) (PWM kapalı, CCP1CON = $ccp1), CCPR1L = $ccpr -> hızlı fren" $ok
[[ $(( pd & 8 )) -eq 8 ]] && ok=0 || ok=1
check "Acil stopta kırmızı LED sürekli yanıyor (RD3 = $(( (pd >> 3) & 1 )))" $ok
# $X'ten sonraki ilk $T hemen fren göstermeli (rampa yok)
tx=$(awk -F'\t' '$3 == "K,X" { f = 1; next } f && $2 == "T" { print $3; exit }' "$WORK/s3_pk.txt")
[[ "$tx" == T,???,000,B,40,04 ]] && ok=0 || ok=1
check "\$X'ten sonraki ilk \$T: \$$tx (hız hemen 0, yön B, ss 40 = acil stop, bayrak bit2)" $ok
pd2=${PV[4]:-0}; ccp2=${PV[5]:-x}; ccpr2=${PV[6]:-x}
[[ $(( pd2 & 0x0B )) -eq 1 && "$ccp2" == 12 && "$ccpr2" == 100 ]] && ok=0 || ok=1
check "t = 5,0 s (\$R + \$S,100 + \$D,F sonrası): IN2:IN1 = $(( (pd2 >> 1) & 1 ))$(( pd2 & 1 )), kırmızı LED = $(( (pd2 >> 3) & 1 )), PWM açık (CCP1CON = $ccp2), CCPR1L = $ccpr2" $ok

#==============================================================================
# SENARYO 4: Bağlantı bekçisi
#==============================================================================
echo "Senaryo 4: bağlantı kopması (simülasyon çalışıyor...)"
# Ping'ler 100 ms'den itibaren 200 ms arayla: son ping 1,9 s'de -> 2,9 s'de
# kopuk. Ping 4,0 s'de geri gelir.
# 5,5 s'de yeni $S + $D -> motor tekrar kalkar.
pc_scl "$WORK/s4.scl" --ping 100:2000 --ping 4000:7000 '150:S,204' '160:D,F' '5550:S,100' '5560:D,F'
run_scn s4 12                                       # t = 6,5 s
D=($(read_bytes "$WORK/s4_mdb.log"))
common_checks s4
T=($(t_list s4))
# T[i] -> t = (i + 1) x 100 ms
lost_i=-1; back_i=-1; stop_i=-1
for ((i = 0; i < ${#T[@]}; i++)); do
    fl=$((16#${T[i]: -2}))
    if (( lost_i < 0 && (fl & 2) )); then lost_i=$i; fi
    if (( lost_i >= 0 && back_i < 0 && !(fl & 2) )); then back_i=$i; fi
    if (( lost_i >= 0 && stop_i < 0 )) && [[ "${T[i]}" == T,???,000,S,* ]]; then stop_i=$i; fi
done
ms() { echo $(( ($1 + 1) * 100 )); }
(( lost_i == 28 || lost_i == 29 )) && ok=0 || ok=1
check "Son ping 1,9 s'de; bağlantı koptu bayrağı ilk kez $(ms $lost_i) ms'deki \$T'de (1 s sonra): \$${T[lost_i]:-?}" $ok
[[ "${T[lost_i - 1]:-}" == T,???,204,F,* ]] && ok=0 || ok=1
check "Kopmadan hemen önce motor çalışıyordu: \$${T[lost_i - 1]:-?}" $ok
(( stop_i > lost_i && stop_i - lost_i <= 9 )) && ok=0 || ok=1
check "Motor rampayla durdu, sürücü serbest: $(ms $stop_i) ms'de \$${T[stop_i]:-?}" $ok
(( back_i == 39 || back_i == 40 )) && ok=0 || ok=1
check "Ping 4,0 s'de döndü; bayrak $(ms $back_i) ms'de indi: \$${T[back_i]:-?}" $ok
still=1
for ((i = back_i; i < 55; i++)); do [[ "${T[i]}" == T,???,000,S,* ]] || still=0; done
(( still == 1 )) && ok=0 || ok=1
check "Bağlantı dönünce motor kendiliğinden kalkmadı (4,0-5,5 s arası hep hız 0, yön S)" $ok
tl=${T[$(( ${#T[@]} - 1 ))]:-?}
[[ "$tl" == T,???,100,F,11,00 ]] && ok=0 || ok=1
check "Yeni \$S,100 + \$D,F ile tekrar kalktı: \$$tl" $ok

#==============================================================================
# SENARYO 5: TX hattı tıkanır -> TX tamponu dolar
#==============================================================================
echo "Senaryo 5: TX tamponu dolması (simülasyon çalışıyor...)"
# Simülatör USART gönderimini baud hızında MODELLEMİYOR: TXREG ~30 µs'de
# boşalıyor (gerçekte 260 µs). Bu yüzden tampon kendiliğinden dolmaz. Hattın
# tıkandığı / yavaşladığı durumu taklit etmek için SCL ile verici (TXEN)
# 1,0-1,2 s arası kapatılır: bu sürede hiçbir bayt çıkamaz, tampon dolar.
# Bu sırada 3 komut da gelir (yanıtları da yer bulamayabilir).
EXTRA_SCL='    process is
    begin
        wait for 1000 ms;
        TXSTA.TXEN <= '"'0'"';    -- hat tıkandı
        wait for 200 ms;
        TXSTA.TXEN <= '"'1'"';    -- hat açıldı
        wait;
    end process;' \
pc_scl "$WORK/s5.scl" --ping 100:2500 '1050:S,100' '1100:D,F' '1150:S,050'
run_scn s5 3 "print TXSTA"                          # t = 2,0 s
D=($(read_bytes "$WORK/s5_mdb.log"))
common_checks s5
drop=${D[1]:-0}
nv=$(awk -F'\t' '$2 == "V"' "$WORK/s5_pk.txt" | wc -l | tr -d ' ')
(( drop >= 15 )) && ok=0 || ok=1
check "Hat 200 ms tıkalıyken $drop paket bütün olarak atlandı (tx_drop); ana döngü beklemedi" $ok
# t = 2,0 s'ye kadar 200 tick = 200 $V örneği; atlananların kalanı $T / $K
(( nv + drop >= 200 && nv + drop <= 205 )) && ok=0 || ok=1
check "Gönderilen \$V ($nv) + atlanan $(( 200 - nv )) \$V = 200 örnek (t = 2,0 s); diğer $(( drop - 200 + nv )) atlanan \$T/\$K" $ok
tf=$(awk -F'\t' '$2 == "T" { print $3 }' "$WORK/s5_pk.txt" | while IFS= read -r l; do (( (16#${l: -2} & 16) )) && { echo "$l"; break; }; done || true)
[[ -n "$tf" ]] && ok=0 || ok=1
check "\$T bayrak bit4 (paket atlandı) bildirildi: \$${tf:-yok}" $ok
el=$(awk -F'\t' '$2 == "E" { e = $3 } END { print e }' "$WORK/s5_pk.txt")
[[ "$el" == *",$(printf '%02X' "$drop")" ]] && ok=0 || ok=1
check "\$E son alanı atlanan paket sayısını veriyor: \$$el (tx_drop = $drop = 0x$(printf '%02X' "$drop"))" $ok
tl=$(awk -F'\t' '$2 == "T" { t = $3 } END { print t }' "$WORK/s5_pk.txt")
[[ "$tl" == T,???,050,F,11,00 ]] && ok=0 || ok=1
check "Hat açılınca her şey normale döndü, komutlar işlenmişti: \$$tl" $ok

finish "PROTOKOL TESTİ"
