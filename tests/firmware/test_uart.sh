#!/bin/bash
#==============================================================================
# test_uart.sh - USART alımını ve gönderimini MPLAB X simülatöründe (mdb)
#                otomatik test eder.
# Kullanım : ./test_uart.sh     (önce build.sh ile derler)
#
# Kullanılan simülatör özellikleri:
#   - UART IO  : 'set uart1io.*' ile USART'tan gönderilen (TX) her bayt bir
#                dosyaya yazılır  -> tests/firmware/build/test_uart/<senaryo>_tx.txt
#   - SCL stimulus: 'packetin(..., RCREG, ...)' ile RX'e bayt enjekte edilir.
#                Simülatör baytları baud hızına uygun aralıklarla (260 µs)
#                RCREG'e koyar ve RCIF'i set eder, tıpkı gerçek bir PC gibi.
#
# Protokolün ayrıntılı testi test_protocol.sh'dedir; bu betik USART
# katmanına odaklanır.
#
# Senaryolar:
#   1) Açılış paketi ve karışık alım
#      - TX "$I,MOTOR TEST v0.3*CC\r\n" ile başlamalı.
#      - t = 497 ms: tek parça halinde gürültü + "$S,128" + gürültü + "$D,F"
#        art arda gelir. Hepsi kesmeyle alınmalı (rx_total = gönderilen
#        bayt sayısı), hata sayaçları 0 kalmalı, gürültü yok sayılmalı ve
#        iki komut çalışmalı ($K,S, $K,D, motor ileri).
#   2) Hata yakalama (OERR / FERR)
#      - Simülatör gerçek bir taşma (OERR) üretmiyor: RCREG okunmazsa fazla
#        baytları sessizce atıyor. Bu yüzden SCL ile kesmeler kapalıyken bir
#        bayt bekletilir ve OERR / FERR biti elle 1 yapılır, sonra kesmeler
#        açılır. Bekletilen bayt '$': atılmalı, yani arkasından gelen "X*58"
#        bir paket SAYILMAMALI (aksi halde acil stop olurdu).
#      - Sonra gelen "$S,051" ve "$D,F" normal işlenmeli.
#      - $E'nin UART hata alanı (bb) = 2.
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_uart

A_OERR=$(addr_of err_oerr)
A_FERR=$(addr_of err_ferr)
A_OVF=$(addr_of err_ovf)
A_TOT_L=$(addr_of rx_total_l)
A_TOT_H=$(addr_of rx_total_h)
A_ESTOP=$(addr_of estop)
A_TASK500=$(addr_of task_500ms)

# Metni SCL packetin için boşlukla ayrılmış hex'e çevir ("AB" -> "41 42")
to_hex() { printf '%s' "$1" | xxd -p -c1 | tr '\n' ' ' | sed 's/ $//'; }
responses() { awk -F'\t' '$2 == "K" || $2 == "N" { printf "%s ", $3 }' "$1" | sed 's/ $//'; }

#==============================================================================
# SENARYO 1
#==============================================================================
echo "Senaryo 1: açılış paketi, gürültü + komut karışık alım (simülasyon çalışıyor...)"
S=$(pkt_of S,128); D=$(pkt_of D,F)
PKT="ABCDEFGHIJKLMNOPQRSTUVWXYZ-0123456789*,#${S}"$'\r\n'"noise${D}"$'\r\n'
NB=${#PKT}
cat > "$WORK/s1.scl" <<EOF
testbench for "pic16f877a" is
begin
    process is
        variable rx_data : string;
    begin
        wait for 497 ms;
        rx_data := "$(to_hex "$PKT")";
        packetin(rx_data, RCREG, true);
        wait;
    end process;
end testbench;
EOF
{
    mdb_header "$WORK/s1_tx.txt" "$WORK/s1.scl"
    echo "break *0x$A_TASK500 1"      # 2. çağrıda dur (t = 1,0 s)
    echo "Run"
    echo "Wait 60000"
    printf 'x /r1xb 0x%s\n' "$A_OERR" "$A_FERR" "$A_OVF" "$A_TOT_L" "$A_TOT_H"
    echo "quit"
} > "$WORK/s1_cmds.txt"
run_mdb "$WORK/s1_cmds.txt" "$WORK/s1_mdb.log"
tx_parse "$WORK/s1_tx.txt" > "$WORK/s1_pk.txt"

first=$(head -1 "$WORK/s1_pk.txt")
[[ "$first" == $'OK\tI\tI,MOTOR TEST v0.3' ]] && ok=0 || ok=1
check "Açılış paketi: \$$(cut -f3 <<< "$first") (sağlama doğru)" $ok
bad=$(grep -vc '^OK' "$WORK/s1_pk.txt" || true)
[[ $bad -eq 0 ]] && ok=0 || ok=1
check "Gönderilen $(wc -l < "$WORK/s1_pk.txt" | tr -d ' ') paketin hepsi bütün, sağlamaları doğru" $ok
C=($(read_bytes "$WORK/s1_mdb.log"))
total=$(( ${C[3]:-0} + 256 * ${C[4]:-0} ))
[[ $total -eq $NB ]] && ok=0 || ok=1
check "Tek parça gelen $NB baytın hepsi kesmeyle alındı (rx_total = $total)" $ok
[[ "${C[0]:-x}" == 0 && "${C[1]:-x}" == 0 && "${C[2]:-x}" == 0 ]] && ok=0 || ok=1
check "Hata sayaçları 0 (OERR=${C[0]:-?} FERR=${C[1]:-?} tampon taşması=${C[2]:-?})" $ok
r=$(responses "$WORK/s1_pk.txt")
tl=$(awk -F'\t' '$2 == "T" { t = $3 } END { print t }' "$WORK/s1_pk.txt")
[[ "$r" == "K,S K,D" && "$tl" == T,???,???,F,* && "$tl" != T,???,000,* ]] && ok=0 || ok=1
check "Gürültü yok sayıldı, iki komut çalıştı: yanıtlar \"$r\", son durum \$$tl" $ok

#==============================================================================
# SENARYO 2: OERR ve FERR yakalama
#==============================================================================
echo "Senaryo 2: OERR / FERR yakalama (simülasyon çalışıyor...)"
cat > "$WORK/s2.scl" <<EOF
testbench for "pic16f877a" is
begin
    process is
        variable d : string;
    begin
        wait for 10 ms;
        -- OERR: kesmeler kapalıyken '\$' bekletilir, OERR elle set edilir
        INTCON.GIE <= '0';
        d := "24";
        packetin(d, RCREG, true);
        wait for 1 ms;
        RCSTA.OERR <= '1';
        INTCON.GIE <= '1';
        wait for 2 ms;
        RCSTA.OERR <= '0';   -- simülatör bunu kendisi temizlemiyor
        d := "$(to_hex 'X*58'$'\r\n')";      -- '\$' atıldıysa paket değil
        packetin(d, RCREG, true);
        wait for 5 ms;
        -- FERR: aynısı çerçeve hatasıyla
        INTCON.GIE <= '0';
        d := "24";
        packetin(d, RCREG, true);
        wait for 1 ms;
        RCSTA.FERR <= '1';
        INTCON.GIE <= '1';
        wait for 2 ms;
        RCSTA.FERR <= '0';   -- gerçek donanımda FERR bir sonraki bayta göre güncellenir
        d := "$(to_hex 'X*58'$'\r\n')";
        packetin(d, RCREG, true);
        wait for 5 ms;
        -- Alıcı hâlâ çalışıyor mu?
        d := "$(to_hex "$(pkt_of S,051)"$'\r\n'"$(pkt_of D,F)"$'\r\n')";
        packetin(d, RCREG, true);
        wait;
    end process;
end testbench;
EOF
{
    mdb_header "$WORK/s2_tx.txt" "$WORK/s2.scl"
    echo "break *0x$A_TASK500 1"      # t = 1,0 s
    echo "Run"
    echo "Wait 60000"
    printf 'x /r1xb 0x%s\n' "$A_OERR" "$A_FERR" "$A_OVF" "$A_ESTOP"
    echo "print RCSTA"
    echo "quit"
} > "$WORK/s2_cmds.txt"
run_mdb "$WORK/s2_cmds.txt" "$WORK/s2_mdb.log"
tx_parse "$WORK/s2_tx.txt" > "$WORK/s2_pk.txt"

C=($(read_bytes "$WORK/s2_mdb.log"))
[[ "${C[0]:-x}" == 1 ]] && ok=0 || ok=1
check "OERR yakalandı (err_oerr=${C[0]:-?}), CREN kapatılıp açıldı" $ok
[[ "${C[1]:-x}" == 1 ]] && ok=0 || ok=1
check "FERR yakalandı (err_ferr=${C[1]:-?})" $ok
r=$(responses "$WORK/s2_pk.txt")
[[ "${C[3]:-x}" == 0 && "$r" == "K,S K,D" ]] && ok=0 || ok=1
check "Hatalı '\$' baytları atıldı: arkalarındaki \"X*58\" acil stop yapmadı (estop=${C[3]:-?}), yanıtlar \"$r\"" $ok
tl=$(awk -F'\t' '$2 == "T" { t = $3 } END { print t }' "$WORK/s2_pk.txt")
[[ "$tl" == T,???,051,F,* ]] && ok=0 || ok=1
check "Alıcı çalışmaya devam etti: son durum \$$tl (hız 51, ileri)" $ok
e=$(awk -F'\t' '$2 == "E" { print $3; exit }' "$WORK/s2_pk.txt")
[[ "$e" == E,00,02,* ]] && ok=0 || ok=1
check "\$E UART hata alanı 2: \$$e" $ok
rcsta=$(awk -F= '/^RCSTA=/ { print $2; exit }' "$WORK/s2_mdb.log")
[[ -n "$rcsta" && $(( rcsta & 0x90 )) -eq $((0x90)) ]] && ok=0 || ok=1
check "Alıcı açık durumda (RCSTA=0x$(printf '%02X' "${rcsta:-0}"): SPEN=1, CREN=1)" $ok

finish "UART TESTİ"
