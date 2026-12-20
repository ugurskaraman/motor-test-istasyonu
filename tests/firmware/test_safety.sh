#!/bin/bash
#==============================================================================
# test_safety.sh - Acil stop kesmesi, yarış durumu, aşırı sıcaklık koruması ve
#                  LED durumlarını MPLAB X simülatöründe (mdb) test eder.
# Kullanım : ./test_safety.sh     (önce build.sh ile derler; ~6-8 dakika)
#
# Ölçümler SCL süreçleriyle yapılır; sonuçlar firmware'in kullanmadığı RAM'e
# yazılır ve test sonunda mdb ile okunur:
#   m0-mB : Bank 1 sonu (0xE0-0xEB, test_lib.sh posta kutusu)
#   q0-qF : Bank 3 başı (0x190-0x19F) - sahte sensör m* kutularını
#           kullandığı için ikinci posta kutusu (firmware Bank 3'ü kullanmaz)
# Firmware değişkenleri de SCL'den okunur: estop (es), portd_shadow (sh),
# anlik_hiz (an).
#
# Senaryolar:
#   1) RB0 acil stop: motor 204'te dönerken buton. Pin edge'inden itibaren
#      kaç komut çevriminde CCPR1L = 0 ve IN1 = IN2 = 1 oluyor; ana döngünün
#      tam freni (PWM kapalı, ENA = 1) ne kadar sonra kurduğu. Kilitliyken
#      $S/$D -> $N,3; buton hâlâ basılıyken $R -> $N,3; bırakınca $R kabul,
#      yeni $S + $D ile motor tekrar çalışıyor.
#   2) Zıplama ve yerel açma: zıplamalı basış/bırakma tek kilit; PC bağlıyken
#      2,5 s basılı tutmak AÇMIYOR; bağlantı yokken 1,5 s AÇMIYOR, 2 s AÇIYOR;
#      açtıktan sonraki zıplamalı bırakma yeniden KİLİTLEMİYOR; sonra yeni bir
#      basış yine kilitliyor (INTE geri açılmış).
#   3) Yarış durumu taraması: kesme, ana döngünün PORTD (LED güncellemesi) ve
#      CCPR1L (rampa) yazma dizilerinin İÇİNE, komut çevrimi adımlarıyla
#      kaydırılarak tetiklenir (48 deneme). Kesmenin kurduğu fren bir kez
#      görüldükten sonra yön pinleri hiç 11 dışına çıkmamalı, CCPR1L hiç
#      0 dışına çıkmamalı. Taramanın yarışı gerçekten yakalayabildiği,
#      önce aynı taramanın korumasız sürümde (-DRACE_DEMO=1: kritik bölge ve
#      kilit zorlaması yok) ihlal bulmasıyla gösterilir.
#   4) Aşırı sıcaklık, -DTEMP_RISES_WITH_ADC=1 ile ayrı derleme (NTC VDD
#      tarafında, ısınınca ADC artar): AN0'da sıcaklık rampası.
#      Tek örneklik sıçrama ortalamayla bastırılıyor; uyarıda hız 102; kritikte
#      duruş ve $S reddi; histerezis (eşiğin hemen altında durum korunuyor);
#      soğuyunca motor kendiliğinden kalkmıyor, yeni $S ile kalkıyor;
#      uyarıdan normale dönünce hız kendiliğinden geri geliyor. Ayrıca her
#      $T'nin ss kodu ve bayrak bit3'ü bağımsız bir modelle (test_helpers.py
#      tempcheck) karşılaştırılır.
#   5) LED'ler ve öncelik: sahte MPU6050 ile normal -> sensör yok -> bağlantı
#      koptu -> sıcaklık uyarısı -> kritik -> acil stop; her durumda 1 s'lik
#      pencerede kırmızının değişim sayısı (0 / 2 = 1 Hz / 8 = 4 Hz), yeşil ve
#      sarı, ss kodu; RD2 kalp atışı her durumda (acil stop dahil) 1 Hz.
#   6) TEMP_RISES_WITH_ADC = 0 (devredeki yön, firmware varsayılanı): -D ile
#      derlenen hex'in varsayılan hex ile aynı olduğu ve eşikler.
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_safety

# SENARYO="3 5" ./test_safety.sh : sadece seçilen senaryoları çalıştırır
run_s() { [[ -z "${SENARYO:-}" || " $SENARYO " == *" $1 "* ]]; }

A_ES=$(addr_of estop)
A_SH=$(addr_of portd_shadow)
A_AN=$(addr_of anlik_hiz)
A_TASK500=$(addr_of task_500ms)

# SCL yapılandırması: m* (test_lib posta kutusu) + q* (Bank 3) + firmware
SAFE_CFG="${MAILBOX_CFG%end configuration;}"
for i in 0 1 2 3 4 5 6 7 8 9 A B C D E F; do
    SAFE_CFG+="    shared location q$i := 16#19$i#;
"
done
SAFE_CFG+="    shared location es := 16#${A_ES}#;
    shared location sh := 16#${A_SH}#;
    shared location an := 16#${A_AN}#;
end configuration;"
qread() { local i; for ((i = 0; i < $1; i++)); do printf 'x /r1xb 0x%X\n' $((0x190 + i)); done; }
mread() { local i; for ((i = 0; i < $1; i++)); do printf 'x /r1xb 0x%X\n' $((0xE0 + i)); done; }

# Zıplamalı basış (6 x 2 ms '1' / 1 ms '0', sonra '1': 18 ms) ve bırakma
# (5 x 2 ms '0' / 1 ms '1', sonra '0': 15 ms)
bounce_press() {
    local i
    for i in 1 2 3 4 5 6; do
        printf "        RB0 <= '1';\n        wait for 2 ms;\n        RB0 <= '0';\n        wait for 1 ms;\n"
    done
    printf "        RB0 <= '1';\n"
}
bounce_release() {
    local i
    for i in 1 2 3 4 5; do
        printf "        RB0 <= '0';\n        wait for 2 ms;\n        RB0 <= '1';\n        wait for 1 ms;\n"
    done
    printf "        RB0 <= '0';\n"
}
# Bir paketi SCL'den göndermek için satırlar (tek süreç içinde kullanılır)
send_lines() {   # $@ = gövdeler
    local hx="" b p
    for b in "$@"; do
        p="$(pkt_of "$b")"$'\r\n'
        hx+=$(printf '%s' "$p" | xxd -p -c1 | tr '\n' ' ')
    done
    printf '        pc := "%s";   -- %s\n        packetin(pc, RCREG, true);\n' "${hx% }" "$*"
}
responses() { awk -F'\t' '$2 == "K" || $2 == "N" { printf "%s ", $3 }' "$1" | sed 's/ $//'; }
t_list() { awk -F'\t' '$1 == "OK" && $2 == "T" { print $3 }' "$1"; }
regval() { awk -F= -v r="$2" '$1 == r { print $2; exit }' "$1"; }
# T[i] = (i + 1) x 100 ms'deki $T  ->  t (ms) için indeks
ti() { echo $(( $1 / 100 - 1 )); }
fld() { cut -d, -f"$2" <<< "$1"; }     # $T gövdesinin alanı (2 = ttt, 3 = hhh, 5 = ss, 6 = ff)

#==============================================================================
# SENARYO 1: RB0 acil stop kesmesi, gecikme, kilit ve $R
#==============================================================================
if run_s 1; then
echo "Senaryo 1: RB0 acil stop, gecikme ve kilit (simülasyon çalışıyor...)"
cat > "$WORK/s1.scl" <<EOF
$SAFE_CFG
testbench for "pic16f877a" is
begin
    process is
        variable n : integer;
        variable cur : integer;
        variable done : integer;
    begin
        AN0 <= 2500 mV;
        wait for 1500 ms;            -- motor ileri 204'te
        q0 <= CCPR1L;
        q1 <= PORTD;
        RB0 <= '1';                  -- acil stop!
        n := 0;
        done := 0;
        loop
            wait for 1 ic;
            n := n + 1;
            cur := PORTD - (PORTD / 4) * 4;
            if cur == 3 then
                if CCPR1L == 0 then
                    done := 1;
                end if;
            end if;
            exit when done == 1;
        end loop;
        q2 <= n;                     -- kenardan fren + PWM 0'a (çevrim)
        loop
            wait for 1 ic;
            n := n + 1;
            exit when CCP1CON == 0;  -- ana döngü: estop_enter
        end loop;
        q3 <= n / 256;
        q4 <= n - (n / 256) * 256;
        wait for 1000 ms;            -- t = 2,5 s: bırak
        RB0 <= '0';
        wait;
    end process;

$(python3 test_helpers.py scl --ping 100:4500 '150:S,204' '160:D,F' '1700:S,100' '1750:D,R' '1800:D,S' '2000:R' '2700:R' '2800:S,100' '2810:D,F')
end testbench;
EOF
{
    mdb_header "$WORK/s1_tx.txt" "$WORK/s1.scl"
    echo "break *0x$A_TASK500 3"        # t = 2,0 s (kilitli, buton basılı)
    echo "Run"; echo "Wait 120000"
    printf 'x /r1xb 0x%s\n' "$A_ES"
    echo "print PORTD"; echo "print PORTC"; echo "print CCP1CON"
    echo "delete"
    echo "break *0x$A_TASK500 4"        # +2,5 s -> t = 4,5 s
    echo "Continue"; echo "Wait 120000"
    echo "print PORTD"; echo "print CCP1CON"; echo "print CCPR1L"
    qread 5
    echo "quit"
} > "$WORK/s1_cmds.txt"
run_mdb "$WORK/s1_cmds.txt" "$WORK/s1_mdb.log"
tx_parse "$WORK/s1_tx.txt" > "$WORK/s1_pk.txt"
B=($(read_bytes "$WORK/s1_mdb.log"))       # [0] estop, [1..5] q0..q4
PV=($(awk -F= '/^(PORTD|PORTC|CCP1CON|CCPR1L)=/ { print $2 }' "$WORK/s1_mdb.log"))
pre_ccp=${B[1]:-0}; pre_pd=${B[2]:-0}; lat=${B[3]:-999}; full=$(( ${B[4]:-0} * 256 + ${B[5]:-0} ))
[[ $pre_ccp -eq 204 && $(( pre_pd & 3 )) -eq 1 ]] && ok=0 || ok=1
check "Basıştan önce motor sürülüyor: CCPR1L = $pre_ccp, IN2:IN1 = $(( (pre_pd >> 1) & 1 ))$(( pre_pd & 1 ))" $ok
(( lat <= 60 )) && ok=0 || ok=1
check "RB0 kenarından $lat komut çevriminde ($(awk -v c=$lat 'BEGIN{printf "%.2f", c/4}') µs) CCPR1L = 0 ve IN1 = IN2 = 1 (kesme)" $ok
(( full > lat && full <= 16000 )) && ok=0 || ok=1
check "Ana döngü tam freni (PWM kapalı, ENA = 1) $full çevrimde ($(awk -v c=$full 'BEGIN{printf "%.1f", c/4}') µs) kurdu (kilit: estop_service)" $ok
pd=${PV[0]:-0}; pc=${PV[1]:-0}; ccp1=${PV[2]:-x}
[[ "${B[0]:-x}" == 1 && $(( pd & 3 )) -eq 3 && $(( pc & 4 )) -eq 4 && "$ccp1" == 0 && $(( pd & 0x38 )) -eq $((0x18)) ]] && ok=0 || ok=1
check "t = 2,0 s: estop = ${B[0]:-?}, IN2:IN1 = 11, ENA (RC2) = $(( (pc >> 2) & 1 )), CCP1CON = $ccp1, LED kırmızı (RD3) $(( (pd >> 3) & 1 )) / sarı (RD4) $(( (pd >> 4) & 1 )) / yeşil (RD5) $(( (pd >> 5) & 1 ))" $ok
tx=$(awk -F'\t' '$2 == "T" { n++ } n == 16 && $2 == "T" { print $3; exit }' "$WORK/s1_pk.txt")
[[ "$tx" == T,127,000,B,40,04 ]] && ok=0 || ok=1
check "Basıştan sonraki ilk \$T: \$$tx (hız 0, yön B, ss 40, bayrak bit2)" $ok
r=$(responses "$WORK/s1_pk.txt")
[[ "$r" == "K,S K,D N,3 N,3 N,3 N,3 K,R K,S K,D" ]] && ok=0 || ok=1
check "Yanıtlar: $r" $ok
echo "         beklenen: K,S K,D | kilitli \$S,100 \$D,R \$D,S -> N,3 | buton basılıyken \$R -> N,3 | bırakınca \$R -> K,R | K,S K,D"
pd2=${PV[3]:-0}; ccp2=${PV[4]:-x}; ccpr2=${PV[5]:-x}
tl=$(t_list "$WORK/s1_pk.txt" | tail -1)
[[ "$tl" == T,127,100,F,11,00 && $(( pd2 & 0x3B )) -eq $((0x11)) && "$ccp2" == 12 && "$ccpr2" == 100 ]] && ok=0 || ok=1
check "t = 4,5 s motor yine çalışıyor: \$$tl, IN2:IN1 = 01, PWM açık (CCP1CON = $ccp2, CCPR1L = $ccpr2), LED'ler: sadece sarı (sensör yok)" $ok
fi

#==============================================================================
# SENARYO 2: Zıplama, basılı tutma ve yerel kilit açma
#==============================================================================
if run_s 2; then
echo "Senaryo 2: zıplama ve 2 s basılı tutarak yerel açma (simülasyon çalışıyor...)"
cat > "$WORK/s2.scl" <<EOF
$SAFE_CFG
testbench for "pic16f877a" is
begin
    -- Buton (mutlak zamanlar yorumlarda)
    process is
    begin
        AN0 <= 2500 mV;
        wait for 1000 ms;            -- 1000: zıplamalı basış
$(bounce_press)
        wait for 82 ms;              -- 1100: zıplamalı bırakma
$(bounce_release)
        wait for 285 ms;             -- 1400: PC bağlıyken 2,5 s basılı
        RB0 <= '1';
        wait for 2500 ms;            -- 3900
        RB0 <= '0';
        wait for 1300 ms;            -- 5200: bağlantı yok, 1,5 s basılı
        RB0 <= '1';
        wait for 1500 ms;            -- 6700
        RB0 <= '0';
        wait for 500 ms;             -- 7200: bağlantı yok, zıplamalı 2,5 s
$(bounce_press)
        wait for 2482 ms;            -- 9700: zıplamalı bırakma
$(bounce_release)
        wait for 1285 ms;            -- 11000: kısa temiz basış
        RB0 <= '1';
        wait for 50 ms;
        RB0 <= '0';
        wait;
    end process;

    -- Kontrol noktaları
    process is
    begin
        wait for 1300 ms;
        q0 <= es;                    -- 1300: kilitli
        wait for 2650 ms;
        q1 <= es;                    -- 3950: PC bağlıydı -> hâlâ kilitli
        wait for 2850 ms;
        q2 <= es;                    -- 6800: 1,5 s yetmedi -> hâlâ kilitli
        wait for 3700 ms;
        q5 <= es;                    -- 10500: açık kaldı (bırakma kilitlemedi)
        q6 <= INTCON;                --        INTE tekrar açık mı?
        q7 <= PORTD;
        wait for 700 ms;
        q8 <= es;                    -- 11200: yeni basış yine kilitledi
        wait;
    end process;

    -- 7200'deki basıştan kilidin açılmasına kadar geçen süre (ms)
    process is
        variable n : integer;
        variable done : integer;
    begin
        wait for 7200 ms;
        n := 0;
        done := 0;
        loop
            wait for 1 ms;
            n := n + 1;
            if es == 0 then
                done := 1;
            end if;
            if n == 3000 then
                done := 1;
            end if;
            exit when done == 1;
        end loop;
        q3 <= n / 256;
        q4 <= n - (n / 256) * 256;
        wait;
    end process;

$(python3 test_helpers.py scl --ping 100:3900 '150:S,204' '160:D,F')
end testbench;
EOF
{
    mdb_header "$WORK/s2_tx.txt" "$WORK/s2.scl"
    echo "break *0x$A_TASK500 22"       # t = 11,5 s
    echo "Run"; echo "Wait 180000"
    qread 9
    echo "quit"
} > "$WORK/s2_cmds.txt"
run_mdb "$WORK/s2_cmds.txt" "$WORK/s2_mdb.log"
tx_parse "$WORK/s2_tx.txt" > "$WORK/s2_pk.txt"
Q=($(read_bytes "$WORK/s2_mdb.log"))
T=($(t_list "$WORK/s2_pk.txt"))
[[ "${Q[0]:-x}" == 1 && "${T[$(ti 1200)]:-}" == T,???,000,B,40,04 ]] && ok=0 || ok=1
check "Zıplamalı basış + bırakma: kilitlendi ve kilitli kaldı (1,3 s estop = ${Q[0]:-?}; \$${T[$(ti 1200)]:-?})" $ok
[[ "${Q[1]:-x}" == 1 ]] && ok=0 || ok=1
check "PC bağlıyken 2,5 s basılı tutmak kilidi AÇMADI (3,95 s estop = ${Q[1]:-?}; kilidi \$R açar)" $ok
lost=${T[$(ti 5000)]:-}
[[ "${Q[2]:-x}" == 1 && "$lost" == T,???,000,B,40,06 ]] && ok=0 || ok=1
check "Bağlantı yokken (\$$lost) 1,5 s basılı tutmak AÇMADI (6,8 s estop = ${Q[2]:-?})" $ok
un=$(( ${Q[3]:-0} * 256 + ${Q[4]:-0} ))
(( un >= 2000 && un <= 2100 )) && ok=0 || ok=1
check "Bağlantı yokken zıplamalı basış 2 s tutulunca kilit açıldı: basıştan $un ms sonra (30 ms süzgeç + 200 tick)" $ok
pd=${Q[7]:-0}
[[ "${Q[5]:-x}" == 0 && $(( ${Q[6]:-0} & 0x10 )) -eq 16 && $(( pd & 3 )) -eq 0 ]] && ok=0 || ok=1
check "Açtıktan sonraki zıplamalı bırakma yeniden kilitlemedi (10,5 s estop = ${Q[5]:-?}), INTE tekrar açık (INTCON = 0x$(printf '%02X' "${Q[6]:-0}")), yön pinleri serbest (00)" $ok
tu=${T[$(ti 10000)]:-}
[[ "$tu" == T,???,000,S,20,02 ]] && ok=0 || ok=1
check "Açıldıktan sonra motor kendiliğinden kalkmadı: \$$tu (bağlantı yok, ss 20)" $ok
[[ "${Q[8]:-x}" == 1 ]] && ok=0 || ok=1
check "Sonraki kısa basış yine kilitledi (11,2 s estop = ${Q[8]:-?})" $ok
r=$(responses "$WORK/s2_pk.txt")
[[ "$r" == "K,S K,D" ]] && ok=0 || ok=1
check "Butonla ilgili hiçbir şey PC'ye yanıt üretmedi (yanıtlar: $r)" $ok
fi

#==============================================================================
# SENARYO 3: Yarış durumu taraması
#==============================================================================
if run_s 3; then
echo "Senaryo 3: yarış durumu taraması, korumasız ve asıl sürümde 48'er deneme (simülasyon çalışıyor...)"
KA=28; KB=20
{
    echo "$SAFE_CFG"
    echo 'testbench for "pic16f877a" is'
    echo 'begin'
    cat <<'EOF'
    -- Gözlemci 1: fren (IN1 = IN2 = 1) bir kez görüldükten sonra yön pinleri
    -- 11 dışına çıkarsa ihlal (m8). m7 = freni görülen deneme sayısı.
    process is
        variable tr1 : integer;
        variable seen1 : integer;
        variable cur1 : integer;
        variable bad1 : integer;
        variable okc1 : integer;
    begin
        tr1 := 0;
        seen1 := 0;
        bad1 := 0;
        okc1 := 0;
        m7 <= 0;
        m8 <= 0;
        loop
            wait on PORTD;
            if m9 != tr1 then
                tr1 := m9;
                seen1 := 0;
            end if;
            if tr1 != 0 then
                cur1 := PORTD - (PORTD / 4) * 4;
                if cur1 == 3 then
                    if seen1 == 0 then
                        okc1 := okc1 + 1;
                        m7 <= okc1;
                    end if;
                    seen1 := 1;
                else
                    if seen1 == 1 then
                        bad1 := bad1 + 1;
                        m8 <= bad1;
                    end if;
                end if;
            end if;
        end loop;
    end process;

    -- Gözlemci 2: fren pinlerdeyken CCPR1L'ye 0 dışında bir değer yazılırsa
    -- ihlal (m6).
    process is
        variable cur2 : integer;
        variable bad2 : integer;
    begin
        bad2 := 0;
        m6 <= 0;
        loop
            wait on CCPR1L;
            if m9 != 0 then
                cur2 := PORTD - (PORTD / 4) * 4;
                if cur2 == 3 then
                    if CCPR1L != 0 then
                        bad2 := bad2 + 1;
                        m6 <= bad2;
                    end if;
                end if;
            end if;
        end loop;
    end process;

    -- Denemeler + PC (tüm baytlar bu tek süreçten)
    process is
        variable pc : string;
        variable n : integer;
        variable cur : integer;
        variable done : integer;
        variable mx : integer;
        variable mn : integer;
        variable drv : integer;
    begin
        AN0 <= 2500 mV;
        mx := 0;
        mn := 255;
        drv := 0;
        m0 <= 0;
        m5 <= 0;
        m9 <= 0;
        wait for 100 ms;
EOF
    send_lines P
    echo "        wait for 500 ms;"
    send_lines S,204 D,F
    tr=0
    for grp in A B; do
        if [[ $grp == A ]]; then kmax=$KA; anchor=sh; else kmax=$KB; anchor=an; fi
        for ((k = 0; k < kmax; k++)); do
            tr=$((tr + 1))
            echo "        -- deneme $tr: grup $grp, $anchor yazıldıktan $k çevrim sonra"
            # A: motor 204'te sabit (S->F geçişi 200 ms + rampa 510 ms bitti); B: rampa sürüyor
            # (A'da araya bir ping: paketler arası 1 s'yi geçmesin, bekçi devreye girmesin)
            if [[ $grp == A ]]; then
                echo "        wait for 400 ms;"
                send_lines P
                echo "        wait for 400 ms;"
            else
                echo "        wait for 100 ms;"
            fi
            echo "        wait on $anchor;"
            (( k > 0 )) && echo "        wait for $k ic;"
            cat <<EOF
        if CCPR1L != 0 then
            drv := drv + 1;
            m5 <= drv;
        end if;
        m9 <= $tr;
        RB0 <= '1';
        n := 0;
        done := 0;
        loop
            wait for 1 ic;
            n := n + 1;
            cur := PORTD - (PORTD / 4) * 4;
            if cur == 3 then
                if CCPR1L == 0 then
                    done := 1;
                end if;
            end if;
            if n == 2000 then
                done := 1;
            end if;
            exit when done == 1;
        end loop;
        if n > mx then
            mx := n;
            mA <= mx;
        end if;
        if n < mn then
            mn := n;
            mB <= mn;
        end if;
        m0 <= $tr;
        wait for 40 ms;
        RB0 <= '0';
        wait for 200 ms;
        m9 <= 0;
EOF
            send_lines R
            echo "        wait for 15 ms;"
            send_lines S,204 D,F
        done
    done
    echo "        wait;"
    echo "    end process;"
    echo "end testbench;"
} > "$WORK/s3.scl"
NTR=$((KA + KB))
race_run() {   # $1 = ek (dosya adı), $2 = ELF, $3 = listeleme -> M dizisi
    local elf_save=$ELF
    ELF=$2
    {
        mdb_header "$WORK/s3$1_tx.txt" "$WORK/s3.scl"
        echo "break *0x$(awk '$3 == "task_500ms:" { print $2; exit }' "$3") 81"   # t = 41 s
        echo "Run"; echo "Wait 400000"
        mread 12
        echo "quit"
    } > "$WORK/s3$1_cmds.txt"
    ELF=$elf_save
    run_mdb "$WORK/s3$1_cmds.txt" "$WORK/s3$1_mdb.log"
    M=($(read_bytes "$WORK/s3$1_mdb.log"))
}
# Önce KORUMASIZ sürüm (-DRACE_DEMO=1): tarama yarışı gerçekten yakalıyor mu?
OUT_DIR="$WORK/race0" EXTRA_ASFLAGS="-DRACE_DEMO=1" "$FW_DIR/build.sh" > "$WORK/race0_build.txt" 2>&1
race_run _demo "$WORK/race0/main.elf" "$WORK/race0/main.lst"
(( ${M[8]:-0} + ${M[6]:-0} > 0 )) && ok=0 || ok=1
check "KORUMASIZ sürümde (-DRACE_DEMO=1, kritik bölge yok) tarama yarışı yakaladı: $NTR denemenin ${M[7]:-?} tanesinde fren kuruldu; yön pinleri ${M[8]:-?} kez freni ezdi, CCPR1L'ye ${M[6]:-?} kez hız yazıldı" $ok
# Asıl sürüm
race_run "" "$ELF" "$LST"
[[ "${M[0]:-x}" == $NTR && "${M[7]:-x}" == $NTR ]] && ok=0 || ok=1
check "$NTR denemenin hepsi yapıldı (${M[0]:-?}) ve hepsinde kesme freni kurdu (${M[7]:-?}); ${M[5]:-?} denemede motor o an sürülüyordu (CCPR1L > 0)" $ok
[[ "${M[8]:-x}" == 0 ]] && ok=0 || ok=1
check "Yön pinleri: kesmeden sonra 11 dışına hiç çıkmadı (ihlal: ${M[8]:-?}) - LED güncellemesinin PORTD yazma dizisi $KA çevrim boyunca tarandı" $ok
[[ "${M[6]:-x}" == 0 ]] && ok=0 || ok=1
check "CCPR1L: fren pinlerdeyken 0 dışına hiç yazılmadı (ihlal: ${M[6]:-?}) - rampanın CCPR1L yazma dizisi $KB çevrim boyunca tarandı" $ok
mx=${M[10]:-999}; mn=${M[11]:-0}
(( mx <= 60 )) && ok=0 || ok=1
check "Kesme gecikmesi (kenardan fren + PWM 0'a): en az $mn, en fazla $mx çevrim ($(awk -v a=$mn -v b=$mx 'BEGIN{printf "%.2f-%.2f", a/4, b/4}') µs; kritik bölgeler dahil)" $ok
fi

#==============================================================================
# SENARYO 4: Aşırı sıcaklık (TEMP_RISES_WITH_ADC = 1, ayrı derleme)
#==============================================================================
if run_s 4; then
echo "Senaryo 4: sıcaklık rampası, uyarı / kritik / histerezis (simülasyon çalışıyor...)"
OUT_DIR="$WORK/var1" EXTRA_ASFLAGS="-DTEMP_RISES_WITH_ADC=1" "$FW_DIR/build.sh" > "$WORK/var1_build.txt" 2>&1 && ok=0 || ok=1
check "-DTEMP_RISES_WITH_ADC=1 ile derlendi" $ok
ramp_lines() {   # $1 = başlangıç mV, $2 = bitiş mV, $3 = adım mV (100 ms arayla)
    local v=$1
    while :; do
        printf "        AN0 <= %d mV;\n        wait for 100 ms;\n" "$v"
        (( ($3 > 0 && v + $3 > $2) || ($3 < 0 && v + $3 < $2) )) && break
        v=$(( v + $3 ))
    done
}
cat > "$WORK/s4.scl" <<EOF
testbench for "pic16f877a" is
begin
    process is
    begin
        AN0 <= 2500 mV;              -- 127: normal
        wait for 2530 ms;
        AN0 <= 5000 mV;              -- 2530-2610: tek örneklik sıçrama (255)
        wait for 80 ms;
        AN0 <= 2500 mV;
        wait for 390 ms;             -- 3000: yavaş ısınma (36 x 100 ms)
$(ramp_lines 2520 3920 40)
        wait for 1400 ms;            -- 6600-8000: 3920 mV = 199 >= 196: uyarı
        AN0 <= 3780 mV;              -- 8000: 192 (188 < 192 < 196): histerezis
        wait for 1500 ms;            -- 9500: tekrar ısınma (16 x 100 ms)
$(ramp_lines 3800 4400 40)
        wait for 1400 ms;            -- 11100-12500: 4400 mV = 224 >= 217: kritik
        AN0 <= 4000 mV;              -- 12500: 204 < 217 ama > 188: kritik kalır
        wait for 1000 ms;
        AN0 <= 3600 mV;              -- 13500: 183 < 188: normal
        wait for 2500 ms;
        AN0 <= 3920 mV;              -- 16000: uyarı
        wait for 1500 ms;
        AN0 <= 3600 mV;              -- 17500: normal, hız kendiliğinden geri
        wait;
    end process;

$(python3 test_helpers.py scl --ping 100:19000 '150:S,204' '160:D,F' '12000:S,204' '15000:S,204')
end testbench;
EOF
ELF_SAVE=$ELF; ELF="$WORK/var1/main.elf"
{
    mdb_header "$WORK/s4_tx.txt" "$WORK/s4.scl"
    echo "break *0x$(awk '$3 == "task_500ms:" { print $2; exit }' "$WORK/var1/main.lst") 37"   # t = 19 s
    echo "Run"; echo "Wait 240000"
    echo "quit"
} > "$WORK/s4_cmds.txt"
ELF=$ELF_SAVE
run_mdb "$WORK/s4_cmds.txt" "$WORK/s4_mdb.log"
tx_parse "$WORK/s4_tx.txt" > "$WORK/s4_pk.txt"
T=($(t_list "$WORK/s4_pk.txt"))
tc=$(python3 test_helpers.py tempcheck 1 196 217 8 11 "$WORK/s4_tx.txt")
echo "$tc" > "$WORK/s4_tempcheck.txt"
read -r _ nT _ nbad _ seq <<< "$(head -1 <<< "$tc")"
[[ "$nbad" == 0 && "$seq" == "11 10 30 11 10 11" ]] && ok=0 || ok=1
check "$nT \$T paketinin ss kodu ve bayrak bit3'ü bağımsız modelle uyumlu (uyumsuz: $nbad); durum sırası: $seq" $ok
[[ "$nbad" == 0 ]] || tail -n +2 <<< "$tc"
mx=0; for i in $(seq $(ti 2500) $(ti 3300)); do v=$((10#$(fld "${T[i]}" 2))); (( v > mx )) && mx=$v; done
(( mx >= 140 && mx < 196 )) && ok=0 || ok=1
check "Tek örneklik 255'lik sıçrama ortalamayla bastırıldı: ttt en fazla $mx (= (255 + 3 x 127) / 4), uyarı olmadı" $ok
tw=${T[$(ti 7900)]:-}
[[ "$tw" == T,???,102,F,10,08 ]] && ok=0 || ok=1
check "Uyarı: hız PWM_MAX / 2'ye indi: \$$tw" $ok
th=${T[$(ti 9400)]:-}
(( 10#$(fld "$th" 2) < 196 )) && [[ "$th" == T,???,102,F,10,08 ]] && ok=0 || ok=1
check "Histerezis: ortalama uyarı eşiğinin altında ama çıkış eşiğinin (188) üstünde -> uyarı sürüyor: \$$th" $ok
tk=${T[$(ti 11900)]:-}
[[ "$tk" == T,???,000,F,30,08 ]] && ok=0 || ok=1
check "Kritik: motor rampayla durdu: \$$tk" $ok
r=$(responses "$WORK/s4_pk.txt")
[[ "$r" == "K,S K,D N,3 K,S" ]] && ok=0 || ok=1
check "Kritikte \$S reddedildi, soğuyunca kabul edildi: yanıtlar $r" $ok
tk2=${T[$(ti 13400)]:-}
(( 10#$(fld "$tk2" 2) < 217 )) && [[ "$tk2" == T,???,000,F,30,08 ]] && ok=0 || ok=1
check "Kritik histerezisi: ortalama kritik eşiğin altında (uyarı bölgesinde) ama durum kritik, motor duruyor: \$$tk2" $ok
tn=${T[$(ti 14900)]:-}
[[ "$tn" == T,???,000,F,11,00 ]] && ok=0 || ok=1
check "Soğudu (normal), motor kendiliğinden KALKMADI: \$$tn" $ok
ts=${T[$(ti 15900)]:-}
[[ "$ts" == T,???,204,F,11,00 ]] && ok=0 || ok=1
check "Yeni \$S,204 ile kalktı: \$$ts" $ok
tw2=${T[$(ti 17400)]:-}; tr2=${T[$(ti 18900)]:-}
[[ "$tw2" == T,???,102,F,10,08 && "$tr2" == T,???,204,F,11,00 ]] && ok=0 || ok=1
check "Uyarıdan normale dönünce hız kendiliğinden geri geldi: \$$tw2 -> \$$tr2" $ok
fi

#==============================================================================
# SENARYO 5: LED'ler ve durum önceliği
#==============================================================================
if run_s 5; then
echo "Senaryo 5: LED durumları ve öncelik (simülasyon çalışıyor...)"
# Durumlar 1,5 s arayla birikir; her durumda [başlangıç + 0,4 s, + 1,4 s]
# penceresinde kırmızının (RD3) ve kalp atışının (RD2) değişim sayısı
# sayılır (posta kutusuna kırmızı + 16 x kalp atışı olarak), sonunda PORTD
# alınır. Kalp atışı her durumda, acil stop dahil, 1 s'de tam 2 kez
# değişmeli (500 ms yanık / 500 ms sönük; pencere sınırları değişim
# anlarından 100 ms uzakta).
#   0,0 normal (sahte sensör var, PC bağlı, sıcaklık normal)
#   1,5 sensör kopuyor (NACK)                              -> sensör yok
#   3,0 son ping 2,3 s'deydi, 3,3 s'de bağlantı koptu       -> bağlantı koptu
#   4,5 AN0 4,3 s'de 1050 mV (~54): ~4,7 s'de uyarı         -> sıcaklık uyarısı
#   6,0 AN0 5,9 s'de 600 mV (~31): ~6,2 s'de kritik         -> kritik
#   7,5 acil stop butonu                                   -> acil stop
{
    echo "$SAFE_CFG"
    echo 'testbench for "pic16f877a" is'
    echo 'begin'
    fake_mpu_procs 104 1500 99999
    cat <<'EOF'
    process is
    begin
        AN0 <= 2500 mV;
        wait for 4300 ms;
        AN0 <= 1050 mV;
        wait for 1600 ms;
        AN0 <= 600 mV;
        wait for 1600 ms;            -- 7500
        RB0 <= '1';
        wait;
    end process;

    process is
        variable ch : integer;
        variable prev : integer;
        variable cur : integer;
        variable hch : integer;
        variable hprev : integer;
        variable hcur : integer;
        variable i : integer;
    begin
EOF
    for w in 0 1 2 3 4 5; do
        if (( w == 0 )); then echo "        wait for 400 ms;"; else echo "        wait for 500 ms;"; fi
        cat <<EOF
        -- pencere $w
        ch := 0;
        hch := 0;
        i := 0;
        prev := (PORTD / 8) - (PORTD / 16) * 2;
        hprev := (PORTD / 4) - (PORTD / 8) * 2;
        loop
            wait for 1 ms;
            i := i + 1;
            cur := (PORTD / 8) - (PORTD / 16) * 2;
            if cur != prev then
                ch := ch + 1;
                prev := cur;
            end if;
            hcur := (PORTD / 4) - (PORTD / 8) * 2;
            if hcur != hprev then
                hch := hch + 1;
                hprev := hcur;
            end if;
            exit when i == 1000;
        end loop;
        q$(printf %X $((2 * w))) <= ch + 16 * hch;
        q$(printf %X $((2 * w + 1))) <= PORTD;
EOF
    done
    echo "        wait;"
    echo "    end process;"
    python3 test_helpers.py scl --ping 100:2300
    echo "end testbench;"
} > "$WORK/s5.scl"
{
    mdb_header "$WORK/s5_tx.txt" "$WORK/s5.scl"
    echo "break *0x$A_TASK500 17"       # t = 9,0 s
    echo "Run"; echo "Wait 180000"
    qread 12
    echo "quit"
} > "$WORK/s5_cmds.txt"
run_mdb "$WORK/s5_cmds.txt" "$WORK/s5_mdb.log"
tx_parse "$WORK/s5_tx.txt" > "$WORK/s5_pk.txt"
Q=($(read_bytes "$WORK/s5_mdb.log"))
T=($(t_list "$WORK/s5_pk.txt"))
NAMES=("normal" "sensör yok" "bağlantı koptu" "sıcaklık uyarısı" "kritik sıcaklık" "acil stop")
SS=(00 11 20 10 30 40)
# Beklenen: kırmızı değişim sayısı aralığı, kırmızı/yeşil/sarı (değişmeyenler)
CHMIN=(0 0 2 7 7 0); CHMAX=(0 0 2 9 9 0)
RED=(0 0 x x x 1); GRN=(1 0 0 0 0 0); YEL=(0 1 1 1 1 1)
PATN=("sönük" "sönük" "1 Hz" "4 Hz" "4 Hz" "sürekli")
for w in 0 1 2 3 4 5; do
    v=${Q[$((2 * w))]:-255}; ch=$(( v % 16 )); hb=$(( v / 16 )); pd=${Q[$((2 * w + 1))]:-0}
    r=$(( (pd >> 3) & 1 )); y=$(( (pd >> 4) & 1 )); g=$(( (pd >> 5) & 1 ))
    tm=${T[$(( (w * 1500 + 900) / 100 - 1 ))]:-}
    ok=0
    (( ch >= CHMIN[w] && ch <= CHMAX[w] )) || ok=1
    [[ ${RED[w]} == x || $r -eq ${RED[w]} ]] || ok=1
    (( g == GRN[w] && y == YEL[w] )) || ok=1
    [[ "$(fld "$tm" 5)" == "${SS[w]}" ]] || ok=1
    (( hb == 2 )) || ok=1
    check "$(printf '%-16s' "${NAMES[w]}:") kırmızı ${PATN[w]} (1 s'de $ch değişim), yeşil $g, sarı $y, kalp atışı 1 Hz (1 s'de $hb değişim); ss = $(fld "$tm" 5) (\$$tm)" $ok
done
echo "         (öncelik: uyarı/kritik durumunda bağlantı da yok ve sensör de yok; acil stopta hepsi var)"
fi

#==============================================================================
# SENARYO 6: TEMP_RISES_WITH_ADC = 0 (ısınınca ADC azalır, varsayılan)
#==============================================================================
if run_s 6; then
echo "Senaryo 6: TEMP_RISES_WITH_ADC = 0 ile derleme (simülasyon çalışıyor...)"
OUT_DIR="$WORK/var0" EXTRA_ASFLAGS="-DTEMP_RISES_WITH_ADC=0" "$FW_DIR/build.sh" > "$WORK/var0_build.txt" 2>&1 && ok=0 || ok=1
check "-DTEMP_RISES_WITH_ADC=0 ile derlendi" $ok
cmp -s "$WORK/var0/main.hex" "$FW_BUILD/main.hex" && ok=0 || ok=1
check "-DTEMP_RISES_WITH_ADC=0 hex'i varsayılan derlemeyle birebir aynı (varsayılan yön 0)" $ok
cat > "$WORK/s6.scl" <<EOF
testbench for "pic16f877a" is
begin
    process is
    begin
        AN0 <= 2500 mV;              -- 127: normal
        wait for 1000 ms;
$(ramp_lines 2460 1100 -40)
        wait for 1000 ms;            -- 4500: 1100 mV = 56 <= 59: uyarı
        AN0 <= 1250 mV;              -- 5500: 63 (59 < 63 < 67): histerezis
        wait for 1000 ms;
        AN0 <= 650 mV;               -- 6500: 33 <= 38: kritik
        wait for 1000 ms;
        AN0 <= 1400 mV;              -- 7500: 71 > 67: normal
        wait;
    end process;

$(python3 test_helpers.py scl --ping 100:8500 '150:S,204' '160:D,F')
end testbench;
EOF
ELF_SAVE=$ELF; ELF="$WORK/var0/main.elf"
{
    mdb_header "$WORK/s6_tx.txt" "$WORK/s6.scl"
    echo "break *0x$(awk '$3 == "task_500ms:" { print $2; exit }' "$WORK/var0/main.lst") 16"   # t = 8,5 s
    echo "Run"; echo "Wait 180000"
    echo "quit"
} > "$WORK/s6_cmds.txt"
ELF=$ELF_SAVE
run_mdb "$WORK/s6_cmds.txt" "$WORK/s6_mdb.log"
tx_parse "$WORK/s6_tx.txt" > "$WORK/s6_pk.txt"
T=($(t_list "$WORK/s6_pk.txt"))
tc=$(python3 test_helpers.py tempcheck 0 59 38 8 11 "$WORK/s6_tx.txt")
echo "$tc" > "$WORK/s6_tempcheck.txt"
read -r _ nT _ nbad _ seq <<< "$(head -1 <<< "$tc")"
[[ "$nbad" == 0 && "$seq" == "11 10 30 11" ]] && ok=0 || ok=1
check "Ters yön: $nT \$T modelle uyumlu (uyumsuz: $nbad), durum sırası: $seq (soğukken büyük, ısınınca küçük ADC)" $ok
[[ "$nbad" == 0 ]] || tail -n +2 <<< "$tc"
th=${T[$(ti 6400)]:-}; tk=${T[$(ti 7400)]:-}; tn=${T[$(ti 8400)]:-}
(( 10#$(fld "$th" 2) > 59 )) && [[ "$th" == T,???,102,F,10,08 && "$tk" == T,???,000,F,30,08 && "$tn" == T,???,000,F,11,00 ]] && ok=0 || ok=1
check "Ters yön: histerezis \$$th | kritik \$$tk | normal \$$tn" $ok
fi

finish "GÜVENLİK TESTİ"
