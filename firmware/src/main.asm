;==============================================================================
; Proje      : Motor Test İstasyonu
; MCU        : PIC16F877A, 16 MHz kristal (HS), Fcy = 4 MHz, Tcy = 250 ns
; Derleyici  : MPLAB XC8 PIC Assembler (pic-as), XC8 4.00
; Sürüm      : v1.0
;
; İşlev: PC'den seri port üzerinden DC motorun hız ve yön kontrolü; MPU6050
; ile titreşim (ivme), NTC ile sıcaklık ölçümü ve telemetri; acil stop,
; aşırı sıcaklık koruması, bağlantı bekçisi ve durum LED'leri.
;
; Pinler:
;   RC6/TX    -> USB-UART RX          RC7/RX    <- USB-UART TX
;   RC3/SCL   <> MPU6050 SCL          RC4/SDA   <> MPU6050 SDA (adres 0x68)
;   RC2/CCP1  -> L298N ENA (PWM)      RD0, RD1  -> L298N IN1, IN2 (yön)
;   RD2       -> LED, kalp atışı 1 Hz RD3       -> kırmızı LED
;   RD4       -> sarı LED             RD5       -> yeşil LED
;   RA0/AN0   <- NTC bölücü (ADC)     RB0/INT   <- acil stop butonu
;   RB1       <- yön butonu (butonlar harici 10k pull-down, basınca 1)
;
; Protokol (38400 8N1, README.md bölüm 4): $<tip>[,alan...]*<CS>\r\n,
;   CS = '$' ile '*' arasının XOR'u. PC -> PIC: $S $D $X $R $P;
;   PIC -> PC: $K/$N yanıt, $V 100 Hz, $T 10 Hz, $E 1 Hz, $I açılış.
;==============================================================================

;------------------------------------------------------------------------------
; 1) İşlemci seçimi ve SFR tanımları (xc.inc)
;------------------------------------------------------------------------------
    PROCESSOR 16F877A
    #include <xc.inc>

;------------------------------------------------------------------------------
; 2) Konfigürasyon bitleri (CONFIG word 0x2007 = 0x3F72)
;    HS osilatör, WDT kapalı, PWRT ve BOR açık, LVP kapalı (RB3 normal I/O),
;    kod ve veri koruması kapalı.
;------------------------------------------------------------------------------
    CONFIG FOSC = HS
    CONFIG WDTE = OFF
    CONFIG PWRTE = ON
    CONFIG BOREN = ON
    CONFIG LVP = OFF
    CONFIG CPD = OFF
    CONFIG WRT = OFF
    CONFIG CP = OFF

;------------------------------------------------------------------------------
; 3) Sabitler ve hesaplar
;
;  a) USART, BRGH = 1:
;       SPBRG = Fosc / (16 x Baud) - 1 = 16 MHz / (16 x 38400) - 1 = 25
;       Gerçek baud = 16 MHz / (16 x 26) = 38461,5 -> hata %0,16
;       Bir bayt (10 bit) 260 µs.
;
;  b) Timer1, 10 ms:
;       Saat Fosc/4 = 4 MHz, ön bölücü 1:1 -> 250 ns/sayım
;       10 ms / 250 ns = 40000 sayım -> yeniden yükleme 65536 - 40000 = 0x63C0
;     Ön bölücü 1:1: TMR1'e yazmak ön bölücüyü siler; 1:1'de silinecek artık
;     olmadığından kesme gecikmesi periyodu kaydırmaz. T1_STOP_CORR: yeniden
;     yüklemede zamanlayıcının durduğu süre (bölüm 7b).
;
;  c) Görev bölücüleri: 10 tick = 100 ms, 5 x 100 ms = 500 ms.
;
;  d) ADC kanal hazırlık beklemesi: 27 x 3 çevrim = 81 çevrim = 20,25 µs.
;
;  e) Sıcaklık: PIC ham ADC değerini (0-255, son 4 ölçümün ortalaması)
;     gönderir; °C çevirisi (Beta denklemi) PC tarafında yapılır.
;     Eşikler ham ADC biriminde (B = 3950, R25 = 10k NTC tahmini):
;       ADC = 255 x R_sabit / (R_sabit + R_NTC), NTC VDD tarafındaysa
;       25 °C -> 127,  55 °C -> 196 (uyarı),  70 °C -> 217 (kritik)
;     NTC GND tarafındaysa değerler 255'ten çıkarılır: 59 (uyarı), 38 (kritik).
;     Devrede ölçüldü: ısınınca ADC azalır (TEMP_RISES_WITH_ADC = 0).
;     Karşılaştırma tek yoldan yapılır: temp_hot "büyük = sıcak" ölçeğindedir
;     (yön 0'da 255 - ortalama), eşikler de aynı ölçeğe çevrilir.
;     Histerezis 8 birim ≈ 3-4 °C.
;
;  f) PWM, Timer2 + CCP1, TMR2 ön bölücü 1:1:
;       Periyot = (PR2 + 1) x 4 x Tosc = 256 x 4 x 62,5 ns = 64 µs
;       Frekans = 15,625 kHz (duyulabilir bölgenin üst ucu, motor ötmez)
;       Görev döngüsü = CCPR1L / 256 (DC1B = 00, 8 bit çözünürlük yeterli)
;     PWM_MAX = 204 (%80): 9 V beslemede L298N sonrası ~7 V, ortalama ~5,6 V;
;     6 V'luk motor sınırında kalır.
;
;  g) Rampa: her 10 ms'de RAMP_STEP; 0 -> 204: 51 adım = 510 ms.
;
;  h) Yön pinleri, PORTD<1:0> = IN2:IN1:
;       00 serbest, 01 ileri, 10 geri, 11 fren (acil stop)
;
;  i) I2C, MSSP master, 100 kHz:
;       SSPADD = Fosc / (4 x 100 kHz) - 1 = 39
;     Zaman aşımı ≈ 4 x 256 tur x 8 çevrim x 250 ns ≈ 2 ms (bir bayt 90 µs).
;     Sensör yokken 1 s'de bir yeniden denenir.
;
;  j) MPU6050 yazmaçları (bölüm 23).
;
;  k) Hat kapasitesi: 38400 / 10 = 3840 bayt/s.
;       $V 22 x 100 + $T 23 x 10 + $E 19 x 1 = 2449 bayt/s (%63,8)
;     En yoğun tick $V + $T = 45 bayt; 64 baytlık TX tamponu karşılar.
;     $E, $T ile aynı tick'e düşmesin diye E_PHASE ile kaydırılır.
;------------------------------------------------------------------------------
FOSC_HZ     EQU 16000000    ; kristal frekansı
BAUD_RATE   EQU 38400       ; hedef baud hızı
SPBRG_VAL   EQU FOSC_HZ / (16 * BAUD_RATE) - 1  ; = 25 (BRGH = 1),
                            ; gerçek baud 38461,5 -> %0,16 hata

TX_PIN      EQU 6           ; RC6 = TX
RX_PIN      EQU 7           ; RC7 = RX
PWM_PIN     EQU 2           ; RC2 = CCP1 (L298N ENA)

RXBUF_SIZE  EQU 32          ; RX halka tamponu (2'nin kuvveti)
RXBUF_MASK  EQU RXBUF_SIZE - 1
TXBUF_SIZE  EQU 64          ; TX halka tamponu (2'nin kuvveti)
TXBUF_MASK  EQU TXBUF_SIZE - 1

T1_RELOAD   EQU 0x63C0      ; 65536 - 40000 -> 10 ms (1:1)
T1_STOP_CORR EQU 7          ; durdurma telafisi, 7 çevrim (bölüm 7b)
T1_ADD      EQU T1_RELOAD + T1_STOP_CORR

TICKS_100MS EQU 10          ; 10 x 10 ms = 100 ms
COUNT_500MS EQU 5           ; 5 x 100 ms = 500 ms

ADC_ACQ_LOOPS EQU 27        ; ~20 µs kanal hazırlık beklemesi

; --- Aşırı sıcaklık (3e, bölüm 13d) -----------------------------------------
; TEMP_RISES_WITH_ADC: 1 = ısınınca ADC artar, 0 = azalır (devrede ölçüldü: 0).
; Derleme komutunda -DTEMP_RISES_WITH_ADC=<0|1> ile de verilebilir.
#ifndef TEMP_RISES_WITH_ADC
#define TEMP_RISES_WITH_ADC 0
#endif
; RACE_DEMO: yalnızca test varyantı (korumasız commit, bölüm 13c); kartta 0.
#ifndef RACE_DEMO
#define RACE_DEMO 0
#endif
TEMP_HYST   EQU 8           ; histerezis (ham ADC, ~3-4 °C)
#if TEMP_RISES_WITH_ADC
OVERTEMP_WARN_RAW EQU 196   ; ~55 °C
OVERTEMP_CRIT_RAW EQU 217   ; ~70 °C
TEMP_WARN_H EQU OVERTEMP_WARN_RAW       ; "büyük = sıcak" ölçeğinde eşikler
TEMP_CRIT_H EQU OVERTEMP_CRIT_RAW
#else
OVERTEMP_WARN_RAW EQU 59    ; ~55 °C
OVERTEMP_CRIT_RAW EQU 38    ; ~70 °C
TEMP_WARN_H EQU 255 - OVERTEMP_WARN_RAW
TEMP_CRIT_H EQU 255 - OVERTEMP_CRIT_RAW
#endif
TEMP_EXIT_H EQU TEMP_WARN_H - TEMP_HYST ; normale dönüş eşiği
TEMP_NORMAL EQU 0           ; temp_state değerleri
TEMP_UYARI  EQU 1
TEMP_KRITIK EQU 2

PWM_PR2     EQU 0xFF        ; PWM periyodu 64 µs (15,625 kHz)
PWM_MAX     EQU 204         ; en yüksek hız (%80)
SPEED_WARN_MAX EQU PWM_MAX / 2 ; sıcaklık uyarısında hız sınırı (102)
RAMP_STEP   EQU 4           ; 10 ms'deki hız değişimi (0->204: 510 ms)
DIR_WAIT_TICKS EQU 20       ; yön değişiminde duruş beklemesi: 200 ms

YON_DUR     EQU 0x00        ; IN1=0, IN2=0 (serbest)
YON_ILERI   EQU 0x01        ; IN1=1, IN2=0
YON_GERI    EQU 0x02        ; IN1=0, IN2=1
YON_FREN    EQU 0x03        ; IN1=1, IN2=1 (fren)
YON_MASK    EQU 0x03        ; PORTD<1:0>

DURUM_CALISIYOR  EQU 0      ; hız hedefe rampayla gider
DURUM_YAVASLIYOR EQU 1      ; yön değişimi: hız 0'a iniyor
DURUM_BEKLIYOR   EQU 2      ; yön değişimi: 200 ms bekleme
DURUM_HIZLANIYOR EQU 3      ; yön değişimi: hız eski hedefe çıkıyor

ESTOP_BIT   EQU 0           ; RB0/INT = acil stop butonu
ESTOP_HOLD_TICKS EQU 200    ; yerel kilit açma: 2 s basılı tut
BTN_BIT     EQU 1           ; RB1 = yön butonu
BTN_STABLE  EQU 3           ; 3 ardışık aynı okuma (30 ms)

I2C_SSPADD  EQU 39          ; 16 MHz / (4 x 100 kHz) - 1 -> 100 kHz
I2C_TO_OUTER EQU 4          ; zaman aşımı: 4 x 256 tur (≈ 2 ms)
I2C_RETRY_TICKS EQU 100     ; sensör yokken 1 s'de bir yeniden dene
SCL_PIN     EQU 3           ; RC3 = SCL
SDA_PIN     EQU 4           ; RC4 = SDA

MPU_ADDR_W  EQU 0xD0        ; 0x68 << 1 | 0 (yazma)
MPU_ADDR_R  EQU 0xD1        ; 0x68 << 1 | 1 (okuma)
MPU_WHO_AM_I EQU 0x75       ; kimlik yazmacı, 0x68 döner
MPU_ID      EQU 0x68
MPU_PWR_MGMT_1 EQU 0x6B     ; güç yönetimi
MPU_CONFIG  EQU 0x1A        ; dijital alçak geçiren filtre (DLPF)
MPU_ACCEL_CONFIG EQU 0x1C   ; ivme ölçer aralığı
MPU_ACCEL_XOUT_H EQU 0x3B   ; ivme verisinin ilk baytı
PWR_MGMT_1_VAL EQU 0x01     ; uyan, saat kaynağı X gyro PLL
CONFIG_VAL  EQU 0x03        ; DLPF ~44 Hz
ACCEL_CONFIG_VAL EQU 0x08   ; ±4 g (8192 LSB/g)
ACCEL_BYTES EQU 6           ; X_H, X_L, Y_H, Y_L, Z_H, Z_L

; --- Protokol (README.md bölüm 4) -------------------------------------------
PKT_MAX     EQU 16          ; '$' ile '*' arası en fazla 16 karakter
P_BEKLE     EQU 0           ; ayrıştırıcı: '$' bekleniyor
P_GOVDE     EQU 1           ; ayrıştırıcı: gövde toplanıyor
P_CS1       EQU 2           ; ayrıştırıcı: sağlamanın 1. hanesi
P_CS2       EQU 3           ; ayrıştırıcı: sağlamanın 2. hanesi
NAK_SAGLAMA EQU 1           ; $N kodları: sağlama hatalı
NAK_BILINMEYEN EQU 2        ;             bilinmeyen komut
NAK_KILITLI EQU 3           ;             acil stop kilidi varken hareket
NAK_BICIM   EQU 4           ;             biçim hatası
LEN_V       EQU 22          ; $V,xxxx,yyyy,zzzz*CC\r\n
LEN_T       EQU 23          ; $T,ttt,hhh,D,ss,ff*CC\r\n
LEN_E       EQU 19          ; $E,aa,bb,cc,dd*CC\r\n
LEN_I       EQU 23          ; $I,MOTOR TEST v1.0*CC\r\n
LEN_KN      EQU 9           ; $K,S*CC\r\n  /  $N,1*CC\r\n
LINK_TIMEOUT EQU 100        ; 1 s geçerli paket yoksa bağlantı kopuk
TICKS_1S    EQU 100         ; $E periyodu
E_PHASE     EQU 55          ; ilk $E tick 55'te ($T tick'lerinden uzak)
FLG_SENSOR  EQU 0           ; $T bayrak bitleri
FLG_LINK    EQU 1
FLG_ESTOP   EQU 2
FLG_OVERTEMP EQU 3
FLG_TXDROP  EQU 4
SS_UYARI    EQU 0x10        ; $T ss durum kodları (00-03 = motor_durum)
SS_SENSOR_YOK EQU 0x11
SS_BAGLANTI EQU 0x20
SS_KRITIK   EQU 0x30
SS_ESTOP    EQU 0x40

; LED pinleri (PORTD), led_update'te her 10 ms hesaplanır (bölüm 13e).
HB_BIT      EQU 2           ; RD2: kalp atışı (1 Hz, her durumda)
RED_BIT     EQU 3           ; RD3: kırmızı (acil stop / aşırı sıcaklık / bağlantı)
YEL_BIT     EQU 4           ; RD4: sarı (uyarı)
GRN_BIT     EQU 5           ; RD5: yeşil (normal çalışma)
LED_ALL_MASK EQU (1 << HB_BIT) | (1 << RED_BIT) | (1 << YEL_BIT) | (1 << GRN_BIT)
LED_FAST_TICKS EQU 25       ; hızlı yanıp sönme: 250 ms periyot (4 Hz)
LED_FAST_ON EQU 13          ; 13 tick yanık

;------------------------------------------------------------------------------
; 4) Ortak RAM (0x70-0x7F): kesme bağlam kaydı
;    Bu bölge dört bankta aynı fiziksel RAM'dir. Kesme girişinde STATUS
;    kaydedilmeden bank seçilemez; W bu yüzden bankdan bağımsız bir yere yazılır.
;    Kaydedilenler: W, STATUS (Z/C, RP0/RP1/IRP), PCLATH (sayfa), FSR
;    (kesme ve ana program dolaylı adreslemede kullanır).
;------------------------------------------------------------------------------
    PSECT udata_shr
w_save:      DS 1           ; W yedeği
status_save: DS 1           ; STATUS yedeği (nibble'ları yer değiştirmiş)
pclath_save: DS 1           ; PCLATH yedeği
fsr_save:    DS 1           ; FSR yedeği
; Kesme ve kritik bölgeler bank seçmeden erişsin diye ortak RAM'de.
estop_irq:   DS 1           ; bit0 = 1: RB0 kesmesi freni uyguladı, kilit
                            ; henüz kurulmadı (estop_service kurar)
; I2C bekleme döngüsü bank değiştirmeden sayabilsin diye ortak RAM'de.
i2c_to_l:    DS 1           ; zaman aşımı iç sayacı
i2c_to_h:    DS 1           ; zaman aşımı dış sayacı
i2c_mask:    DS 1           ; beklenen SSPCON2 bitinin maskesi

;------------------------------------------------------------------------------
; 5) Bank 0 değişkenleri
;    Halka tamponlarda her indeksi tek taraf yazar (head: kesme, tail: ana
;    program), bu yüzden kesme kapatılmadan paylaşılır. head == tail: boş.
;    tick_count'u kesme, tick_done'ı ana döngü artırır; fark işlenmemiş tick'tir.
;------------------------------------------------------------------------------
    PSECT udata_bank0
rx_head:     DS 1           ; yazma indeksi (kesme)
rx_tail:     DS 1           ; okuma indeksi (ana program)
isr_byte:    DS 1           ; kesmede alınan bayt
main_byte:   DS 1           ; ana programda geçici bayt
err_oerr:    DS 1           ; OERR (donanım taşması) sayacı
err_ferr:    DS 1           ; FERR (çerçeve hatası) sayacı
err_ovf:     DS 1           ; tampon doluyken düşürülen bayt sayacı
rx_total_l:  DS 1           ; alınan bayt sayısı (16 bit, teşhis)
rx_total_h:  DS 1
msg_idx:     DS 1           ; açılış mesajı karakter indeksi
tick_count:  DS 1           ; 10 ms tick sayacı (kesme artırır)
tick_done:   DS 1           ; işlenen tick sayısı (ana döngü artırır)
cnt_100ms:   DS 1           ; 100 ms bölücü
cnt_500ms:   DS 1           ; 500 ms bölücü
portd_shadow: DS 1          ; PORTD gölge yazmacı
adc_value:   DS 1           ; son ADC okuması (ADRESH, 0-255)
adc_wait:    DS 1           ; ADC hazırlık sayacı
dec_tmp:     DS 1           ; ondalık çevirme: kalan
dec_hund:    DS 1           ; ondalık çevirme: yüzler
dec_tens:    DS 1           ; ondalık çevirme: onlar
hedef_hiz:   DS 1           ; istenen hız (0..PWM_MAX)
anlik_hiz:   DS 1           ; o anki hız (CCPR1L), rampayla değişir
ramp_hedef:  DS 1           ; bu tick'teki rampa hedefi
yon_aktif:   DS 1           ; PORTD<1:0>'a uygulanmış yön
yon_istek:   DS 1           ; istenen yön (komut / buton)
motor_durum: DS 1           ; yön değişimi durum makinesi (DURUM_*)
bekle_sayac: DS 1           ; DURUM_BEKLIYOR kalan tick
btn_last:    DS 1           ; yön butonu: son ham okuma
btn_cnt:     DS 1           ; yön butonu: ardışık aynı okuma sayısı
btn_state:   DS 1           ; yön butonu: süzülmüş durum
cmd_tmp:     DS 1           ; buton / I2C geçici değeri
sensor_ok:   DS 1           ; 1 = MPU6050 çalışıyor
i2c_err:     DS 1           ; I2C hata sayacı (255'te durur)
i2c_recover: DS 1           ; hat kurtarma sayacı (teşhis)
i2c_last:    DS 1           ; son I2C hata kodu: 1 zaman aşımı, 2 NACK,
                            ; 3 yanlış kimlik, 4 çarpışma
i2c_retry:   DS 1           ; yeniden deneme geri sayacı (tick)
i2c_ack:     DS 1           ; i2c_read: 0 = ACK, 1 = NACK gönder
i2c_data:    DS 1           ; i2c_read: okunan bayt
i2c_reg:     DS 1           ; yazmaç adresi
i2c_val:     DS 1           ; yazılacak değer
i2c_cnt:     DS 1           ; bayt / döngü sayacı
i2c_buf:     DS ACCEL_BYTES ; burst okuma ara tamponu
accel_x_h:   DS 1           ; ivme X (16 bit işaretli)
accel_x_l:   DS 1
accel_y_h:   DS 1           ; ivme Y
accel_y_l:   DS 1
accel_z_h:   DS 1           ; ivme Z
accel_z_l:   DS 1
; --- TX tamponu ve paket oluşturma ---
tx_head:     DS 1           ; TX yazma indeksi (ana program)
tx_tail:     DS 1           ; TX okuma indeksi (kesme)
tx_byte:     DS 1           ; tx_putc geçici
tx_drop:     DS 1           ; atlanan paket sayısı (255'te durur)
txdrop_flag: DS 1           ; 1 = son $T'den beri paket atlandı
pkt_need:    DS 1           ; paketin toplam uzunluğu
pkt_free:    DS 1           ; TX tamponundaki boş yer
pkt_skip:    DS 1           ; 1 = bu paket atlanıyor
pkt_cs:      DS 1           ; paketin sağlaması (XOR)
pkt_hexv:    DS 1           ; pkt_hex2 geçici
t_flags:     DS 1           ; $T bayrak alanı
; --- Bağlantı bekçisi, acil stop, teşhis ---
link_cnt:    DS 1           ; son geçerli paketten beri geçen tick
link_lost:   DS 1           ; 1 = bağlantı koptu
estop:       DS 1           ; 1 = acil stop kilidi ($X veya RB0)
err_cs:      DS 1           ; sağlama hatası sayacı (255'te durur)
cnt_1s:      DS 1           ; $E bölücü
tick_lag:    DS 1           ; tick_count - tick_done
tick_lag_max: DS 1          ; teşhis: en büyük gecikme
resp_val:    DS 1           ; $K / $N alanı
temp_state:  DS 1           ; TEMP_NORMAL / TEMP_UYARI / TEMP_KRITIK
temp_avg:    DS 1           ; son 4 ölçümün ortalaması ($T ttt)
temp_hot:    DS 1           ; "büyük = sıcak" ölçeğinde ortalama
led_new:     DS 1           ; led_update: hesaplanan LED bitleri

;------------------------------------------------------------------------------
; 5b) Bank 1 değişkenleri
;    RX tamponu ve ayrıştırıcı. Tampona FSR/INDF ile erişilir (IRP = 0).
;------------------------------------------------------------------------------
    PSECT udata_bank1
rx_buf:      DS RXBUF_SIZE  ; RX halka tamponu (0xA0-0xBF)
pkt_buf:     DS PKT_MAX     ; gelen paketin gövdesi
p_state:     DS 1           ; ayrıştırıcı durumu (P_*)
p_len:       DS 1           ; gövde uzunluğu
p_cs:        DS 1           ; hesaplanan XOR
p_rxcs:      DS 1           ; gelen sağlama
p_byte:      DS 1           ; işlenen bayt
p_tmp:       DS 1           ; geçici
p_val:       DS 1           ; $S değeri

;------------------------------------------------------------------------------
; 5c) Bank 2 değişkenleri
;    TX tamponu FSR/INDF ile, IRP = 1 (0x110 + indeks). Diğerleri BANKSEL ile.
;------------------------------------------------------------------------------
    PSECT udata_bank2
tx_buf:      DS TXBUF_SIZE  ; TX halka tamponu (0x110-0x14F)
temp_b0:     DS 1           ; son 4 ADC ölçümü (b0 en yeni)
temp_b1:     DS 1
temp_b2:     DS 1
temp_b3:     DS 1
temp_sum_h:  DS 1           ; 4 ölçüm toplamının yüksek baytı
led_slow:    DS 1           ; 1 Hz yanıp sönme fazı (500 ms'de döner)
led_fcnt:    DS 1           ; 4 Hz yanıp sönme sayacı (25..1)
es_last:     DS 1           ; acil stop butonu: son ham okuma
es_cnt:      DS 1           ; acil stop butonu: ardışık aynı okuma
es_state:    DS 1           ; acil stop butonu: süzülmüş durum (1 = basılı)
es_armed:    DS 1           ; 1 = kilitten sonra buton bırakıldı
es_hold:     DS 1           ; uzun basış süresi (tick)
es_block:    DS 1           ; 1 = yerel açmadan sonra INTE kapalı

;------------------------------------------------------------------------------
; 6) Reset vektörü (0x0000)
;------------------------------------------------------------------------------
    PSECT resetVec, class=CODE, delta=2
resetVec:
    PAGESEL main
    goto    main

;------------------------------------------------------------------------------
; 7) Kesme servis rutini (0x0004)
;  7a) Bağlam kaydı: W ortak RAM'e; STATUS bayrakları bozmayan SWAPF ile;
;      ardından PCLATH ve FSR. Sonra PCLATH bu sayfaya, IRP 0'a ayarlanır.
;------------------------------------------------------------------------------
    PSECT intVec, class=CODE, delta=2
intVec:
    movwf   w_save              ; W -> ortak RAM
    swapf   STATUS, w           ; STATUS (nibble'ları ters) -> W, bayraklar korunur
    movwf   status_save
    movf    PCLATH, w
    movwf   pclath_save
    movf    FSR, w
    movwf   fsr_save
    PAGESEL isr_poll            ; kesme içindeki GOTO'lar için PCLATH
    bcf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 0/1

;------------------------------------------------------------------------------
;    Kesme kaynağı seçimi. Öncelik: Timer1 > INT (acil stop) > RX > TX.
;    Her işten sonra buraya dönülür, bayrak kalmayınca çıkılır.
;    INTF ve TXIF, ilgili IE biti kapalıyken de kurulabildiği için IE ile
;    birlikte kontrol edilir.
;------------------------------------------------------------------------------
isr_poll:
    BANKSEL PIR1                ; Bank 0
    btfsc   PIR1, PIR1_TMR1IF_POSN
    goto    isr_tmr1
    btfss   INTCON, INTCON_INTE_POSN    ; INTCON tüm banklarda
    goto    isr_poll_rx
    btfsc   INTCON, INTCON_INTF_POSN
    goto    isr_int             ; acil stop butonu
isr_poll_rx:
    btfsc   PIR1, PIR1_RCIF_POSN
    goto    isr_rx
    btfss   PIR1, PIR1_TXIF_POSN
    goto    isr_exit            ; TXREG dolu
    BANKSEL PIE1                ; Bank 1
    btfsc   PIE1, PIE1_TXIE_POSN
    goto    isr_tx              ; TXREG boş ve tamponda veri var
    goto    isr_exit

;------------------------------------------------------------------------------
;  7b) Timer1 kesmesi (her 10 ms)
;    Yeniden yükleme TMR1'e ekleme ile yapılır: taşmadan bu yana geçen sayım
;    korunur, kesme gecikmesi periyodu kaydırmaz. 16 bitlik toplama sırasında
;    elde yarışı olmasın diye zamanlayıcı kısa süre durdurulur; duruş süresi
;    T1_STOP_CORR (7 çevrim) ile telafi edilir. Ölçülen periyot 40000 çevrim.
;------------------------------------------------------------------------------
isr_tmr1:
    BANKSEL T1CON               ; Bank 0
    bcf     T1CON, T1CON_TMR1ON_POSN    ; Timer1'i durdur
    movlw   low(T1_ADD)
    addwf   TMR1L, f            ; TMR1L += düşük bayt
    btfsc   STATUS, STATUS_C_POSN
    incf    TMR1H, f            ; elde
    movlw   high(T1_ADD)
    addwf   TMR1H, f            ; TMR1H += yüksek bayt
    bsf     T1CON, T1CON_TMR1ON_POSN    ; Timer1'i çalıştır

    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_TMR1IF_POSN      ; bayrağı temizle
    BANKSEL tick_count          ; Bank 0
    incf    tick_count, f       ; 10 ms tick
    goto    isr_poll

;------------------------------------------------------------------------------
;  7b2) Acil stop kesmesi (RB0/INT, yükselen kenar)
;    Kesme yalnızca freni uygular: IN1 = IN2 = 1 ve CCPR1L = 0, estop_irq = 1.
;    Kilit, hedef hız ve ENA = 1 ana döngüde (estop_service) kurulur.
;    Zıplamayla gelen tekrar kesmeler aynı işi yapar, zararsızdır.
;    Gölge yazmaç yarışının çözümü bölüm 13c'de.
;------------------------------------------------------------------------------
isr_int:
    BANKSEL portd_shadow        ; Bank 0
    movlw   YON_FREN
    iorwf   portd_shadow, f     ; gölgede IN1 = IN2 = 1 (LED bitleri korunur)
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD               ; fren deseni pinlerde
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L              ; görev döngüsü 0
    bsf     estop_irq, 0        ; ana döngüye haber (ortak RAM)
    bcf     INTCON, INTCON_INTF_POSN    ; bayrağı temizle
    goto    isr_poll

;------------------------------------------------------------------------------
;  7c) USART alım kesmesi (RCIF)
;    Hata bitleri RCREG okunmadan önce kontrol edilir (FERR okunacak bayta
;    aittir). 2 baytlık FIFO için isr_poll'e dönülüp RCIF yeniden kontrol edilir.
;------------------------------------------------------------------------------
isr_rx:
    BANKSEL RCSTA               ; Bank 0
    btfsc   RCSTA, RCSTA_OERR_POSN
    goto    isr_oerr            ; taşma hatası
    btfsc   RCSTA, RCSTA_FERR_POSN
    goto    isr_ferr            ; çerçeve hatası

    ; --- Geçerli bayt: RCREG okunur (RCIF temizlenir) ---
isr_rx_byte:
    BANKSEL RCREG               ; Bank 0
    movf    RCREG, w
    BANKSEL isr_byte            ; Bank 0
    movwf   isr_byte
    incf    rx_total_l, f       ; alınan bayt sayısı (16 bit)
    btfsc   STATUS, STATUS_Z_POSN
    incf    rx_total_h, f

    ; --- Tampon dolu mu? (head + 1) & MASK == tail ---
    incf    rx_head, w
    andlw   RXBUF_MASK
    xorwf   rx_tail, w          ; eşitse Z = 1
    btfsc   STATUS, STATUS_Z_POSN
    goto    isr_buf_full

    ; --- rx_buf[head] = bayt (FSR ile) ---
    movf    rx_head, w
    addlw   low(rx_buf)         ; &rx_buf[head] (Bank 1, IRP = 0)
    movwf   FSR
    movf    isr_byte, w
    movwf   INDF

    ; --- head = (head + 1) & MASK ---
    incf    rx_head, w
    andlw   RXBUF_MASK
    movwf   rx_head
    goto    isr_poll

isr_buf_full:
    ; Tampon dolu: bayt düşürülür, sayılır. Sayaçlar 255'te durur.
    BANKSEL err_ovf             ; Bank 0
    incfsz  err_ovf, w          ; 255 + 1 = 0 ise yazma
    movwf   err_ovf
    goto    isr_poll

;------------------------------------------------------------------------------
;  7d) OERR: alıcı durur; CREN kapatılıp açılarak temizlenir. FIFO da
;      boşaltılır, böylece RCIF = 0 olur.
;------------------------------------------------------------------------------
isr_oerr:
    BANKSEL err_oerr            ; Bank 0
    incfsz  err_oerr, w         ; 255'te durur
    movwf   err_oerr
    BANKSEL RCSTA               ; Bank 0
    bcf     RCSTA, RCSTA_CREN_POSN  ; alıcıyı kapat -> OERR temizlenir
    BANKSEL RCREG               ; Bank 0
    movf    RCREG, w            ; FIFO 1. bayt
    movf    RCREG, w            ; FIFO 2. bayt -> RCIF = 0
    BANKSEL RCSTA               ; Bank 0
    bsf     RCSTA, RCSTA_CREN_POSN  ; alıcıyı aç
    goto    isr_poll

;------------------------------------------------------------------------------
;  7e) FERR: hatalı bayt okunup atılır, alıcı çalışmaya devam eder.
;------------------------------------------------------------------------------
isr_ferr:
    BANKSEL err_ferr            ; Bank 0
    incfsz  err_ferr, w         ; 255'te durur
    movwf   err_ferr
    BANKSEL RCREG               ; Bank 0
    movf    RCREG, w            ; hatalı baytı at
    goto    isr_poll

;------------------------------------------------------------------------------
;  7f) USART gönderim kesmesi (TXIF ve TXIE)
;    TX tamponundan bir bayt TXREG'e aktarılır; tampon boşsa TXIE kapatılır
;    (tx_putc tekrar açar). TX tamponu Bank 2'de olduğundan IRP geçici
;    olarak 1 yapılır, dönmeden 0'a çekilir.
;------------------------------------------------------------------------------
isr_tx:
    BANKSEL tx_head             ; Bank 0
    movf    tx_tail, w
    xorwf   tx_head, w          ; head == tail -> boş
    btfsc   STATUS, STATUS_Z_POSN
    goto    isr_tx_empty

    movf    tx_tail, w
    addlw   low(tx_buf)         ; FSR = &tx_buf[tail] (Bank 2)
    movwf   FSR
    bsf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 2/3
    movf    INDF, w
    bcf     STATUS, STATUS_IRP_POSN ; tekrar Bank 0/1
    BANKSEL TXREG               ; Bank 0
    movwf   TXREG
    BANKSEL tx_tail             ; Bank 0
    incf    tx_tail, w
    andlw   TXBUF_MASK
    movwf   tx_tail
    goto    isr_poll

isr_tx_empty:
    BANKSEL PIE1                ; Bank 1
    bcf     PIE1, PIE1_TXIE_POSN    ; gönderilecek bayt yok
    goto    isr_poll

;------------------------------------------------------------------------------
;  7g) Bağlamı geri yükle (kayıt sırasının tersi)
;    STATUS SWAPF ile düzeltilip yüklenir (bank seçimi de geri gelir).
;    W, Z bayrağını bozmamak için iki SWAPF ile yüklenir.
;------------------------------------------------------------------------------
isr_exit:
    movf    fsr_save, w
    movwf   FSR
    movf    pclath_save, w
    movwf   PCLATH
    swapf   status_save, w
    movwf   STATUS              ; STATUS ve bank seçimi geri yüklendi
    swapf   w_save, f
    swapf   w_save, w           ; W geri yüklendi (bayraklar etkilenmez)
    retfie

;------------------------------------------------------------------------------
; 8) Başlangıç ayarları
;    Sıra: PORTD -> motor -> butonlar -> USART -> ADC -> Timer1 -> kesmeler
;    -> açılış paketi -> MPU6050. Motor pinleri reset sonrası hemen 0'a çekilir.
;    PORTD gölge yazmacı: PORTD'de oku-değiştir-yaz yapılmaz, istenen değer
;    portd_shadow'da hazırlanıp tek MOVWF ile yazılır.
;------------------------------------------------------------------------------
    PSECT mainCode, class=CODE, delta=2
main:
    ; --- PORTD sıfırla, RD0-RD5 çıkış ---
    BANKSEL portd_shadow        ; Bank 0
    clrf    portd_shadow        ; LED'ler sönük, motor serbest
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD
    BANKSEL TRISD               ; Bank 1
    movlw   ~(LED_ALL_MASK | YON_MASK)
    andwf   TRISD, f            ; RD0-RD1 yön, RD2-RD5 LED = çıkış

    ; --- Görev sayaçları ---
    BANKSEL tick_count          ; Bank 0
    clrf    tick_count
    clrf    tick_done
    clrf    adc_value
    movlw   TICKS_100MS
    movwf   cnt_100ms
    movlw   COUNT_500MS
    movwf   cnt_500ms
    movlw   E_PHASE
    movwf   cnt_1s
    clrf    tick_lag_max

    ; --- Bağlantı bekçisi ve acil stop (açılışta bağlantı var sayılır) ---
    clrf    link_cnt
    clrf    link_lost
    clrf    estop
    clrf    err_cs
    clrf    temp_state
    clrf    estop_irq           ; ortak RAM

    ; --- LED fazları ve acil stop butonu süzgeci ---
    BANKSEL led_slow            ; Bank 2
    clrf    led_slow
    movlw   LED_FAST_TICKS
    movwf   led_fcnt
    clrf    es_last
    clrf    es_cnt
    clrf    es_state
    clrf    es_armed
    clrf    es_hold
    clrf    es_block

    PAGESEL motor_init
    call    motor_init
    PAGESEL buttons_init
    call    buttons_init
    PAGESEL uart_init
    call    uart_init
    PAGESEL adc_init
    call    adc_init
    PAGESEL temp_init
    call    temp_init           ; ortalama tamponunu ilk ölçümle doldur
    PAGESEL timer1_init
    call    timer1_init

    ; --- Kesmeleri aç ---
    BANKSEL INTCON              ; INTCON tüm banklarda
    bsf     INTCON, INTCON_PEIE_POSN ; çevresel kesmeler
    bsf     INTCON, INTCON_GIE_POSN  ; genel kesme izni

    PAGESEL send_info
    call    send_info           ; açılış paketi $I

    ; --- MPU6050 (yoksa sensor_ok = 0, 1 s'de bir yeniden denenir) ---
    PAGESEL i2c_vars_init
    call    i2c_vars_init
    PAGESEL mpu_init
    call    mpu_init
    PAGESEL main_loop

;------------------------------------------------------------------------------
; 9) Ana döngü (bekleme yok)
;    Her tur: estop_service, parser_service (bir RX baytı). tick_count !=
;    tick_done ise bir 10 ms dilimi işlenir ve zamanı gelen görevler çağrılır.
;    tick_lag_max: teşhis, en büyük işlenmemiş tick sayısı (normalde 1).
;------------------------------------------------------------------------------
main_loop:
    PAGESEL estop_service
    call    estop_service       ; RB0 kesmesi geldiyse kilidi kur
    PAGESEL parser_service
    call    parser_service
    PAGESEL main_loop

    ; --- Yeni tick var mı? ---
    BANKSEL tick_count          ; Bank 0
    movf    tick_done, w
    subwf   tick_count, w       ; W = tick_count - tick_done
    btfsc   STATUS, STATUS_Z_POSN
    goto    main_loop           ; işlenecek tick yok
    movwf   tick_lag
    subwf   tick_lag_max, w     ; C = 0 ise lag > max
    movf    tick_lag, w         ; MOVF C'yi değiştirmez
    btfss   STATUS, STATUS_C_POSN
    movwf   tick_lag_max
    incf    tick_done, f

    ; --- Her 10 ms ---
    PAGESEL task_10ms
    call    task_10ms
    PAGESEL main_loop

    ; --- Her 100 ms ---
    BANKSEL cnt_100ms           ; Bank 0
    decfsz  cnt_100ms, f
    goto    main_loop
    movlw   TICKS_100MS
    movwf   cnt_100ms
    PAGESEL task_100ms
    call    task_100ms
    PAGESEL main_loop

    ; --- Her 500 ms ---
    BANKSEL cnt_500ms           ; Bank 0
    decfsz  cnt_500ms, f
    goto    main_loop
    movlw   COUNT_500MS
    movwf   cnt_500ms
    PAGESEL task_500ms
    call    task_500ms
    PAGESEL main_loop
    goto    main_loop

;------------------------------------------------------------------------------
; 10) Görevler
;------------------------------------------------------------------------------
; Her 10 ms: LED'ler (ilk iş, yanıp sönme tick'e kilitli kalsın), yön butonu,
; acil stop butonu, bağlantı bekçisi, motor, MPU6050, $V. Her 1 s'de $E.
task_10ms:
    PAGESEL led_update
    call    led_update
    PAGESEL button_sample
    call    button_sample
    PAGESEL estop_btn_task
    call    estop_btn_task
    PAGESEL link_watchdog
    call    link_watchdog
    PAGESEL motor_update
    call    motor_update
    PAGESEL sensor_task
    call    sensor_task
    PAGESEL send_v
    call    send_v
    PAGESEL task_10ms
    BANKSEL cnt_1s              ; Bank 0
    decfsz  cnt_1s, f
    return
    movlw   TICKS_1S
    movwf   cnt_1s
    PAGESEL send_e
    goto    send_e              ; her 1 s: hata sayaçları

; Her 100 ms: ADC, sıcaklık ortalaması ve koruması, $T.
task_100ms:
    PAGESEL adc_read
    call    adc_read
    PAGESEL temp_update
    call    temp_update
    PAGESEL send_t
    goto    send_t

;------------------------------------------------------------------------------
; Her 500 ms: 1 Hz yanıp sönme fazı (RD2 kalp atışı, bağlantı koptu deseni).
;------------------------------------------------------------------------------
task_500ms:
    BANKSEL led_slow            ; Bank 2
    movlw   1
    xorwf   led_slow, f
    return

;------------------------------------------------------------------------------
; 11) PWM kurulumu (CCP1 + Timer2)
;    PR2 = 0xFF -> 64 µs (15,625 kHz), CCPR1L = 0, RC2 çıkış,
;    TMR2 1:1 açık, CCP1CON = PWM modu (DC1B = 00). Yön DUR.
;------------------------------------------------------------------------------
motor_init:
    BANKSEL hedef_hiz           ; Bank 0
    clrf    hedef_hiz
    clrf    anlik_hiz
    clrf    ramp_hedef
    movlw   YON_DUR
    movwf   yon_aktif
    movwf   yon_istek
    movlw   DURUM_CALISIYOR
    movwf   motor_durum
    clrf    bekle_sayac

    BANKSEL PR2                 ; Bank 1
    movlw   PWM_PR2
    movwf   PR2                 ; periyot
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L              ; görev döngüsü %0
    BANKSEL TRISC               ; Bank 1
    bcf     TRISC, PWM_PIN      ; RC2/CCP1 çıkış
    BANKSEL T2CON               ; Bank 0
    movlw   (1 << T2CON_TMR2ON_POSN) ; ön/son bölücü 1:1, Timer2 açık
    movwf   T2CON
    BANKSEL CCP1CON             ; Bank 0
    movlw   0x0C                ; CCP1M = 1100 (PWM), DC1B = 00
    movwf   CCP1CON
    return

;------------------------------------------------------------------------------
; 12) Butonlar (GPIO giriş)
;    Harici 10k pull-down olduğundan PORTB dahili pull-up'ları kapalı (nRBPU=1).
;    Debounce: 10 ms'de bir örnek, 3 ardışık aynı okuma (30 ms) kabul edilir.
;    Yön butonu yalnızca basılma anında (0 -> 1) yönü tersler.
;------------------------------------------------------------------------------
buttons_init:
    BANKSEL OPTION_REG          ; Bank 1
    bsf     OPTION_REG, OPTION_REG_nRBPU_POSN   ; PORTB pull-up'ları kapalı
    BANKSEL TRISB               ; Bank 1
    bsf     TRISB, ESTOP_BIT    ; RB0 giriş (acil stop)
    bsf     TRISB, BTN_BIT      ; RB1 giriş (yön)
    BANKSEL btn_last            ; Bank 0
    clrf    btn_last
    clrf    btn_cnt
    clrf    btn_state

    ; --- RB0/INT yükselen kenar; eski bayrak INTE'den önce temizlenir ---
    BANKSEL OPTION_REG          ; Bank 1
    bsf     OPTION_REG, OPTION_REG_INTEDG_POSN
    bcf     INTCON, INTCON_INTF_POSN
    bsf     INTCON, INTCON_INTE_POSN
    return

button_sample:
    ; --- Ham okuma: W = RB1 ---
    BANKSEL PORTB               ; Bank 0
    movlw   0
    btfsc   PORTB, BTN_BIT
    movlw   1
    BANKSEL btn_last            ; Bank 0
    movwf   cmd_tmp             ; ham okuma

    ; --- Önceki okumayla aynı mı? ---
    xorwf   btn_last, w
    btfsc   STATUS, STATUS_Z_POSN
    goto    btn_same
    movf    cmd_tmp, w          ; farklı: sayım 1'den başlar
    movwf   btn_last
    movlw   1
    movwf   btn_cnt
    return

btn_same:
    ; --- Aynı: BTN_STABLE'a kadar say ---
    movlw   BTN_STABLE
    xorwf   btn_cnt, w
    btfss   STATUS, STATUS_Z_POSN
    incf    btn_cnt, f          ; BTN_STABLE'da durur
    movlw   BTN_STABLE
    xorwf   btn_cnt, w
    btfss   STATUS, STATUS_Z_POSN
    return                      ; henüz kararlı değil

    ; --- Kararlı durum değişti mi? ---
    movf    btn_last, w
    xorwf   btn_state, w
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; değişmedi
    movf    btn_last, w
    movwf   btn_state
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; bırakma: işlem yok

    ; --- Basılma anı: yönü tersle; acil stop kilidinde yok sayılır ---
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    return
    ; İleri ise geri, değilse ileri.
    movf    yon_istek, w
    xorlw   YON_ILERI
    movlw   YON_ILERI
    btfsc   STATUS, STATUS_Z_POSN
    movlw   YON_GERI
    movwf   yon_istek
    return

;------------------------------------------------------------------------------
; 13) Motor durum makinesi ve rampa (her 10 ms)
;    Dönen motorda yön pinlerini doğrudan ters çevirmek zıt EMK ile büyük akım
;    çeker; yön yalnızca hız 0 iken değişir:
;      CALISIYOR -> (yeni yön) YAVASLIYOR -> (hız 0) BEKLIYOR 200 ms
;      -> yön pinleri değişir -> HIZLANIYOR -> (hedefe varınca) CALISIYOR
;    Yön DUR iken hız 0'da tutulur, hedef_hiz korunur.
;    Acil stop kilidinde durum makinesi çalışmaz (bölüm 13b, 13c).
;------------------------------------------------------------------------------
motor_update:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; kilitli: pinlere ve PWM'e dokunma
    btfsc   estop_irq, 0
    return                      ; kesme freni uyguladı, kilit kurulacak
    ; Bu noktadan sonra gelen kesmeyi pwm_commit / portd_commit yakalar.
    BANKSEL motor_durum         ; Bank 0
    movf    motor_durum, w
    xorlw   DURUM_YAVASLIYOR
    btfsc   STATUS, STATUS_Z_POSN
    goto    mot_yavasliyor
    movf    motor_durum, w
    xorlw   DURUM_BEKLIYOR
    btfsc   STATUS, STATUS_Z_POSN
    goto    mot_bekliyor
    ; CALISIYOR veya HIZLANIYOR

mot_calisiyor:
    ; --- Yeni yön istendi mi? ---
    movf    yon_istek, w
    xorwf   yon_aktif, w
    btfsc   STATUS, STATUS_Z_POSN
    goto    mot_ramp_normal
    movlw   DURUM_YAVASLIYOR    ; önce yavaşla
    movwf   motor_durum
    goto    mot_yavasliyor

mot_ramp_normal:
    ; --- Rampa hedefi: yön DUR ise 0, değilse hedef_hiz ---
    movf    hedef_hiz, w
    movwf   ramp_hedef
    movf    yon_aktif, w        ; Z = 1 -> YON_DUR
    btfsc   STATUS, STATUS_Z_POSN
    clrf    ramp_hedef
    ; Sıcaklık uyarısında hız SPEED_WARN_MAX ile sınırlanır (hedef_hiz korunur).
    movf    temp_state, w
    xorlw   TEMP_UYARI
    btfss   STATUS, STATUS_Z_POSN
    goto    mot_ramp_adim
    movf    ramp_hedef, w
    sublw   SPEED_WARN_MAX      ; C = 0 -> hedef > sınır
    movlw   SPEED_WARN_MAX      ; MOVLW bayrakları değiştirmez
    btfss   STATUS, STATUS_C_POSN
    movwf   ramp_hedef
mot_ramp_adim:
    PAGESEL ramp_step
    call    ramp_step
    PAGESEL motor_update
    ; Hedefe varıldıysa CALISIYOR
    BANKSEL anlik_hiz           ; Bank 0
    movf    anlik_hiz, w
    xorwf   ramp_hedef, w
    btfss   STATUS, STATUS_Z_POSN
    goto    mot_pwm_yaz
    movlw   DURUM_CALISIYOR
    movwf   motor_durum
    goto    mot_pwm_yaz

mot_yavasliyor:
    ; --- Hız 0'a iner; 0 olunca beklemeye geç ---
    BANKSEL ramp_hedef          ; Bank 0
    clrf    ramp_hedef
    PAGESEL ramp_step
    call    ramp_step
    PAGESEL motor_update
    BANKSEL anlik_hiz           ; Bank 0
    movf    anlik_hiz, f        ; Z = 1 -> hız 0
    btfss   STATUS, STATUS_Z_POSN
    goto    mot_pwm_yaz
    movlw   DIR_WAIT_TICKS
    movwf   bekle_sayac
    movlw   DURUM_BEKLIYOR
    movwf   motor_durum
    goto    mot_pwm_yaz

mot_bekliyor:
    ; --- Süre dolunca yönü değiştir ---
    decfsz  bekle_sayac, f
    goto    mot_pwm_yaz
    movf    yon_istek, w        ; son istek geçerli
    movwf   yon_aktif
    PAGESEL yon_uygula
    call    yon_uygula          ; hız 0 iken yön pinleri değişir
    PAGESEL motor_update
    BANKSEL motor_durum         ; Bank 0
    movlw   DURUM_HIZLANIYOR
    movwf   motor_durum

mot_pwm_yaz:
    ; --- Anlık hız PWM'e, pwm_commit ile (bölüm 13c) ---
    BANKSEL anlik_hiz           ; Bank 0
    movf    anlik_hiz, w
    PAGESEL pwm_commit
    goto    pwm_commit

;------------------------------------------------------------------------------
;    Rampa adımı: anlik_hiz, ramp_hedef'e RAMP_STEP kadar yaklaşır; hedefi
;    geçerse veya taşarsa hedefe eşitlenir. SUBWF sonrası C = 1: sonuç >= 0.
;------------------------------------------------------------------------------
ramp_step:
    BANKSEL anlik_hiz           ; Bank 0
    movf    ramp_hedef, w
    subwf   anlik_hiz, w        ; W = anlik - hedef
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; hedefte
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_up             ; anlik < hedef

    ; --- anlik > hedef: yavaşla ---
    movlw   RAMP_STEP
    subwf   anlik_hiz, f
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_clamp          ; 0'ın altı
    movf    ramp_hedef, w
    subwf   anlik_hiz, w
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_clamp          ; hedefi geçti
    return

ramp_up:
    ; --- anlik < hedef: hızlan ---
    movlw   RAMP_STEP
    addwf   anlik_hiz, f
    btfsc   STATUS, STATUS_C_POSN
    goto    ramp_clamp          ; 255'i aştı
    movf    anlik_hiz, w
    subwf   ramp_hedef, w
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_clamp          ; hedefi geçti
    return

ramp_clamp:
    movf    ramp_hedef, w
    movwf   anlik_hiz
    return

;------------------------------------------------------------------------------
;    Yön uygula (GPIO çıkış): yon_aktif -> PORTD<1:0>, gölge yazmaç ve
;    portd_commit üzerinden. Diğer bitler korunur.
;------------------------------------------------------------------------------
yon_uygula:
    BANKSEL portd_shadow        ; Bank 0
    movlw   ~YON_MASK
    andwf   portd_shadow, f     ; IN1, IN2 temizle
    movf    yon_aktif, w
    andlw   YON_MASK
    iorwf   portd_shadow, f     ; yeni yön
    PAGESEL portd_commit
    goto    portd_commit

;------------------------------------------------------------------------------
; 13b) Bağlantı bekçisi ve acil stop
;    Bağlantı bekçisi (her 10 ms): geçerli her paket link_cnt'yi sıfırlar.
;    1 s paket gelmezse link_lost = 1, hedef hız 0 ve yön DUR: motor rampayla
;    durur; bağlantı dönünce yeni $S ve $D gerekir. Acil stopta yöne dokunulmaz.
;------------------------------------------------------------------------------
link_watchdog:
    BANKSEL link_lost           ; Bank 0
    movf    link_lost, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; zaten kopuk
    incf    link_cnt, f
    movf    link_cnt, w
    xorlw   LINK_TIMEOUT
    btfss   STATUS, STATUS_Z_POSN
    return                      ; 1 s dolmadı
    movlw   1
    movwf   link_lost           ; bağlantı koptu
    clrf    hedef_hiz           ; motor rampayla durur
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; acil stopta fren kalır
    movlw   YON_DUR
    movwf   yon_istek
    return

;------------------------------------------------------------------------------
;    estop_enter ($X veya RB0): motor hemen durur ve kilitlenir.
;    L298N hızlı fren: IN1 = IN2 = 1 ve ENA = 1 (motor uçları kısa devre).
;    Sıra: önce IN1 = IN2 = 1, sonra PWM kapatılıp RC2 = 1.
;------------------------------------------------------------------------------
estop_enter:
    BANKSEL estop               ; Bank 0
    movlw   1
    movwf   estop               ; kilit
    clrf    hedef_hiz
    clrf    anlik_hiz
    clrf    ramp_hedef
    movlw   DURUM_CALISIYOR
    movwf   motor_durum
    movlw   YON_FREN
    movwf   yon_aktif
    movwf   yon_istek
    PAGESEL yon_uygula
    call    yon_uygula          ; IN1 = IN2 = 1
    PAGESEL estop_enter
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L
    BANKSEL CCP1CON             ; Bank 0
    clrf    CCP1CON             ; PWM kapalı, RC2 = PORTC latch
    BANKSEL PORTC               ; Bank 0
    bsf     PORTC, PWM_PIN      ; ENA = 1 -> hızlı fren
    return

;------------------------------------------------------------------------------
;    estop_release ($R veya yerel açma): ters sıra; önce ENA = 0 (PWM modu,
;    görev döngüsü 0), sonra IN1 = IN2 = 0. Hız 0 ve yön DUR kalır.
;------------------------------------------------------------------------------
estop_release:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; kilit yok
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L              ; görev döngüsü 0
    BANKSEL PORTC               ; Bank 0
    bcf     PORTC, PWM_PIN
    BANKSEL CCP1CON             ; Bank 0
    movlw   0x0C
    movwf   CCP1CON             ; PWM modu: ENA = 0
    BANKSEL estop               ; Bank 0
    clrf    estop
    clrf    hedef_hiz
    movlw   YON_DUR
    movwf   yon_aktif
    movwf   yon_istek
    PAGESEL yon_uygula
    goto    yon_uygula          ; IN1 = IN2 = 0 (serbest)

;------------------------------------------------------------------------------
; 13c) Acil stop yarış durumu, kilit ve yerel açma
;    PORTD ve CCPR1L'yi hem ana döngü hem acil stop kesmesi yazar. Kesme ana
;    döngünün "gölgeyi oku / PORTD'ye yaz" adımları arasına girerse fren
;    ezilebilir. Çözüm:
;      1) Ana döngü PORTD ve CCPR1L'yi yalnızca portd_commit / pwm_commit ile
;         yazar. Bunlar kısa bir kritik bölgede (GIE = 0, ~10 çevrim) kilidi
;         (estop veya estop_irq) kontrol edip freni zorlar, sonra yazar.
;      2) estop_irq, estop_service kilidi kurana kadar 1 kalır.
;    GIE kapatma döngüsü: BCF GIE sırasında kabul edilen kesmeye karşı önlem.
;    Bu yordamlar GIE'yi açarak döner; yalnızca ana döngüde çağrılır.
;------------------------------------------------------------------------------
#if RACE_DEMO
; Test varyantı (RACE_DEMO = 1): korumasız commit, karta yüklenmez.
portd_commit:
    BANKSEL portd_shadow        ; Bank 0
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD
    return
pwm_commit:
    BANKSEL CCPR1L              ; Bank 0
    movwf   CCPR1L
    return
#else
portd_commit:
    bcf     INTCON, INTCON_GIE_POSN     ; kritik bölge başı
    btfsc   INTCON, INTCON_GIE_POSN
    goto    portd_commit
    BANKSEL estop               ; Bank 0
    movf    estop, w            ; W != 0 -> kilit var
    btfsc   estop_irq, 0
    movlw   1                   ; kesme geldi, kilit kurulmadı
    iorlw   0                   ; Z = 1 -> kilit yok
    movlw   YON_FREN            ; MOVLW bayrakları değiştirmez
    btfss   STATUS, STATUS_Z_POSN
    iorwf   portd_shadow, f     ; kilit: fren desenini zorla
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD               ; tek yazma
    bsf     INTCON, INTCON_GIE_POSN     ; kritik bölge sonu
    return

pwm_commit:                     ; W = yeni görev döngüsü
    bcf     INTCON, INTCON_GIE_POSN     ; kritik bölge başı
    btfsc   INTCON, INTCON_GIE_POSN
    goto    pwm_commit
    BANKSEL estop               ; Bank 0
    movf    estop, f            ; W korunur
    btfss   STATUS, STATUS_Z_POSN
    movlw   0                   ; kilit: 0
    btfsc   estop_irq, 0
    movlw   0                   ; kesme geldi: 0
    BANKSEL CCPR1L              ; Bank 0
    movwf   CCPR1L
    bsf     INTCON, INTCON_GIE_POSN     ; kritik bölge sonu
    return
#endif

;------------------------------------------------------------------------------
;    estop_service (her ana döngü turu): kesme freni uyguladıysa kilidi kur.
;    Bayrak önce silinir; estop_enter sırasında gelen yeni kesme kaybolmaz.
;------------------------------------------------------------------------------
estop_service:
    btfss   estop_irq, 0        ; ortak RAM
    return
    bcf     estop_irq, 0
    PAGESEL estop_enter
    goto    estop_enter

;------------------------------------------------------------------------------
;    Acil stop butonu görevi (her 10 ms), süzülmüş buton durumuyla:
;    1) Yedek yoklama: kilit yokken buton kararlı basılıysa kilitle.
;    2) Yerel kilit açma: yalnızca bağlantı kopukken; buton bırakılıp tekrar
;       2 s basılı tutulursa kilit açılır.
;    3) Yerel açmadan sonra INTE, buton kararlı bırakılana kadar kapalı kalır.
;------------------------------------------------------------------------------
estop_btn_task:
    ; --- Ham okuma ve süzgeç (bölüm 12 ile aynı yöntem) ---
    BANKSEL PORTB               ; Bank 0
    movlw   0
    btfsc   PORTB, ESTOP_BIT
    movlw   1
    BANKSEL es_last             ; Bank 2
    xorwf   es_last, w          ; Z = 1 ise aynı
    btfsc   STATUS, STATUS_Z_POSN
    goto    esb_same
    movlw   1
    xorwf   es_last, f          ; yeni ham değer
    movwf   es_cnt              ; sayım 1'den başlar
    goto    esb_logic
esb_same:
    movlw   BTN_STABLE
    xorwf   es_cnt, w
    btfss   STATUS, STATUS_Z_POSN
    incf    es_cnt, f           ; BTN_STABLE'da durur
    movlw   BTN_STABLE
    xorwf   es_cnt, w
    btfss   STATUS, STATUS_Z_POSN
    goto    esb_logic           ; henüz kararlı değil
    movf    es_last, w
    movwf   es_state            ; kararlı durum

esb_logic:
    ; --- 3) Yerel açmadan sonra: bırakılınca INTE açılır ---
    movf    es_block, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    esb_kilit
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; hâlâ basılı
    clrf    es_block
    bcf     INTCON, INTCON_INTF_POSN    ; kalan bayrağı at
    bsf     INTCON, INTCON_INTE_POSN    ; acil stop kesmesi açık
    return

esb_kilit:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    esb_kilitli
    ; --- 1) Kilit yok: yedek yoklama ---
    BANKSEL es_armed            ; Bank 2
    clrf    es_armed
    clrf    es_hold
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    bsf     estop_irq, 0        ; kararlı basılı: kesmeyle aynı yol
    return

esb_kilitli:
    ; --- 2) Kilitli: bırakma ve uzun basış ---
    BANKSEL es_state            ; Bank 2
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    goto    esb_basili
    movlw   1
    movwf   es_armed            ; bırakıldı
    clrf    es_hold
    return
esb_basili:
    movf    es_armed, f
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; kilidi koyan basış sürüyor
    BANKSEL link_lost           ; Bank 0
    movf    link_lost, f
    BANKSEL es_hold             ; Bank 2 (Z korunur)
    btfsc   STATUS, STATUS_Z_POSN
    goto    esb_pc_bagli
    incf    es_hold, f
    movlw   ESTOP_HOLD_TICKS
    xorwf   es_hold, w
    btfss   STATUS, STATUS_Z_POSN
    return                      ; 2 s dolmadı
    ; --- 2 s doldu: yerel açma ---
    clrf    es_armed
    clrf    es_hold
    movlw   1
    movwf   es_block
    bcf     INTCON, INTCON_INTE_POSN    ; bırakma zıplaması kilitlemesin
    PAGESEL estop_release
    goto    estop_release
esb_pc_bagli:
    clrf    es_hold             ; PC bağlı: kilidi $R açar
    return

;------------------------------------------------------------------------------
; 13d) Aşırı sıcaklık koruması (her 100 ms)
;    Son 4 ölçümün ortalaması (kayan pencere, 4'e bölme = 2 kaydırma).
;    NORMAL -> (>= WARN) UYARI -> (>= CRIT) KRİTİK; WARN - HYST altında NORMAL.
;    UYARI: hız SPEED_WARN_MAX ile sınırlı. KRİTİK: hedef hız 0, motor rampayla
;    durur; soğuyunca yeni $S gerekir.
;------------------------------------------------------------------------------
temp_init:
    ; Tampon ilk ölçümle doldurulur.
    PAGESEL adc_read
    call    adc_read
    PAGESEL temp_init
    BANKSEL adc_value           ; Bank 0
    movf    adc_value, w
    movwf   temp_avg
    BANKSEL temp_b0             ; Bank 2
    movwf   temp_b0
    movwf   temp_b1
    movwf   temp_b2
    movwf   temp_b3
    goto    tu_olcek            ; temp_hot hesapla

temp_update:
    ; --- Kaydır: b3 atılır, yeni ölçüm b0'a ---
    BANKSEL temp_b0             ; Bank 2
    movf    temp_b2, w
    movwf   temp_b3
    movf    temp_b1, w
    movwf   temp_b2
    movf    temp_b0, w
    movwf   temp_b1
    BANKSEL adc_value           ; Bank 0
    movf    adc_value, w
    BANKSEL temp_b0             ; Bank 2
    movwf   temp_b0

    ; --- Toplam (en fazla 1020, 10 bit) ---
    clrf    temp_sum_h
    movf    temp_b0, w
    addwf   temp_b1, w
    btfsc   STATUS, STATUS_C_POSN
    incf    temp_sum_h, f
    addwf   temp_b2, w
    btfsc   STATUS, STATUS_C_POSN
    incf    temp_sum_h, f
    addwf   temp_b3, w
    btfsc   STATUS, STATUS_C_POSN
    incf    temp_sum_h, f
    BANKSEL temp_avg            ; Bank 0
    movwf   temp_avg            ; toplamın düşük baytı

    ; --- 4'e böl: 16 bit toplam 2 kez sağa kaydırılır ---
    bcf     STATUS, STATUS_C_POSN
    BANKSEL temp_sum_h          ; Bank 2
    rrf     temp_sum_h, f
    BANKSEL temp_avg            ; Bank 0 (C korunur)
    rrf     temp_avg, f
    bcf     STATUS, STATUS_C_POSN
    BANKSEL temp_sum_h          ; Bank 2
    rrf     temp_sum_h, f
    BANKSEL temp_avg            ; Bank 0
    rrf     temp_avg, f         ; temp_avg = toplam / 4

tu_olcek:
    ; --- "Büyük = sıcak" ölçeği: yön 0'da 255 - ortalama ---
    BANKSEL temp_avg            ; Bank 0
    movf    temp_avg, w
#if TEMP_RISES_WITH_ADC == 0
    xorlw   0xFF                ; 255 - x
#endif
    movwf   temp_hot

    ; --- Durum makinesi ---
    movlw   TEMP_CRIT_H
    subwf   temp_hot, w         ; C = 1 -> kritik
    btfsc   STATUS, STATUS_C_POSN
    goto    tu_kritik
    movf    temp_state, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    tu_normalde
    ; UYARI veya KRİTİK: çıkış eşiğinin altına indi mi?
    movlw   TEMP_EXIT_H
    subwf   temp_hot, w         ; C = 0 -> çıkış eşiği altında
    btfsc   STATUS, STATUS_C_POSN
    return
    clrf    temp_state          ; TEMP_NORMAL
    return
tu_normalde:
    movlw   TEMP_WARN_H
    subwf   temp_hot, w         ; C = 1 -> uyarı
    btfss   STATUS, STATUS_C_POSN
    return
    movlw   TEMP_UYARI
    movwf   temp_state
    return
tu_kritik:
    movlw   TEMP_KRITIK
    movwf   temp_state
    clrf    hedef_hiz           ; motor rampayla durur
    return

;------------------------------------------------------------------------------
; 13e) LED durumları (her 10 ms, task_10ms'in ilk işi)
;    RD2 kalp atışı: led_slow fazı, her durumda (1 Hz).
;    RD3 kırmızı, öncelik sırasıyla: acil stop sürekli; kritik veya uyarı
;      sıcaklık 4 Hz; bağlantı koptu 1 Hz; diğer durumlarda sönük.
;    RD4 sarı: herhangi bir uyarı. RD5 yeşil: acil stop ve uyarı yok.
;    Tüm LED bitleri her tick baştan hesaplanır, portd_commit ile yazılır.
;------------------------------------------------------------------------------
led_update:
    ; --- 4 Hz faz sayacı: 25 .. 1 ---
    BANKSEL led_fcnt            ; Bank 2
    decfsz  led_fcnt, f
    goto    lu_hesap
    movlw   LED_FAST_TICKS
    movwf   led_fcnt
lu_hesap:
    BANKSEL led_new             ; Bank 0
    clrf    led_new
    ; --- Kalp atışı (RD2): yalnızca 500 ms fazı ---
    BANKSEL led_slow            ; Bank 2
    movf    led_slow, f
    BANKSEL led_new             ; Bank 0 (Z korunur)
    btfss   STATUS, STATUS_Z_POSN
    bsf     led_new, HB_BIT
    ; --- Sarı: bağlantı yok, sıcaklık uyarısı veya sensör yok ---
    movf    link_lost, w
    iorwf   temp_state, w
    btfss   STATUS, STATUS_Z_POSN
    bsf     led_new, YEL_BIT
    movf    sensor_ok, f
    btfsc   STATUS, STATUS_Z_POSN
    bsf     led_new, YEL_BIT
    ; --- Yeşil: uyarı ve acil stop yok ---
    btfsc   led_new, YEL_BIT
    goto    lu_kirmizi
    movf    estop, f
    btfsc   STATUS, STATUS_Z_POSN
    bsf     led_new, GRN_BIT
lu_kirmizi:
    ; --- Kırmızı: öncelik sırası ---
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    lu_yanik
    movf    temp_state, f       ; uyarı veya kritik
    btfss   STATUS, STATUS_Z_POSN
    goto    lu_hizli
    movf    link_lost, f
    btfss   STATUS, STATUS_Z_POSN
    goto    lu_yavas
    goto    lu_yaz              ; sönük
lu_yanik:
    bsf     led_new, RED_BIT
    goto    lu_yaz
lu_hizli:
    movlw   LED_FAST_TICKS - LED_FAST_ON + 1
    BANKSEL led_fcnt            ; Bank 2
    subwf   led_fcnt, w         ; C = 1 -> sayaç 13..25
    BANKSEL led_new             ; Bank 0 (C korunur)
    btfsc   STATUS, STATUS_C_POSN
    bsf     led_new, RED_BIT
    goto    lu_yaz
lu_yavas:
    BANKSEL led_slow            ; Bank 2
    movf    led_slow, f
    BANKSEL led_new             ; Bank 0 (Z korunur)
    btfss   STATUS, STATUS_Z_POSN
    bsf     led_new, RED_BIT
lu_yaz:
    ; --- Gölgeye koy ve yaz (yön bitleri korunur) ---
    movlw   ~LED_ALL_MASK
    andwf   portd_shadow, f
    movf    led_new, w
    iorwf   portd_shadow, f
    PAGESEL portd_commit
    goto    portd_commit

;------------------------------------------------------------------------------
;    Kod 2048 kelimelik bir sayfaya sığmadığı için ikinci psect. Psect'ler
;    arası her CALL/GOTO PAGESEL ile yapılır.
;------------------------------------------------------------------------------
    PSECT mainCode2, class=CODE, delta=2

;------------------------------------------------------------------------------
; 14) Paket ayrıştırıcı (PC -> PIC)
;    $<gövde>*<CS>\r\n, gövde en fazla 16 karakter, CS 2 hex hane.
;    Her çağrıda RX tamponundan bir bayt işlenir (durum p_state'te):
;      P_BEKLE -'$'-> P_GOVDE -'*'-> P_CS1 -> P_CS2 -> doğrula
;    '$' her durumda yeni paket başlatır (yarım paket: $N,4). \r ve \n yok
;    sayılır. Hex olmayan sağlama $N,4, yanlış sağlama $N,1. Sağlaması doğru
;    her paket bağlantı bekçisini sıfırlar.
;------------------------------------------------------------------------------
parser_service:
    ; --- RX tamponundan bir bayt ---
    BANKSEL rx_head             ; Bank 0
    movf    rx_tail, w
    xorwf   rx_head, w          ; head == tail -> boş
    btfsc   STATUS, STATUS_Z_POSN
    return
    movf    rx_tail, w
    addlw   low(rx_buf)         ; FSR = &rx_buf[tail] (Bank 1)
    movwf   FSR
    bcf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 0/1
    movf    INDF, w
    BANKSEL p_byte              ; Bank 1
    movwf   p_byte
    BANKSEL rx_tail             ; Bank 0
    incf    rx_tail, w
    andlw   RXBUF_MASK
    movwf   rx_tail

    ; --- \r, \n yok sayılır ---
    BANKSEL p_byte              ; Bank 1
    movf    p_byte, w
    xorlw   0x0D
    btfsc   STATUS, STATUS_Z_POSN
    return
    movf    p_byte, w
    xorlw   0x0A
    btfsc   STATUS, STATUS_Z_POSN
    return

    ; --- '$': yeni paket ---
    movf    p_byte, w
    xorlw   '$'
    btfss   STATUS, STATUS_Z_POSN
    goto    ps_dispatch
    movf    p_state, f          ; Z = 1 -> P_BEKLE
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_start
    movlw   NAK_BICIM           ; yarım paket atıldı
    PAGESEL send_nak
    call    send_nak
    PAGESEL ps_start
ps_start:
    BANKSEL p_state             ; Bank 1
    movlw   P_GOVDE
    movwf   p_state
    clrf    p_len
    clrf    p_cs
    return

ps_dispatch:
    movf    p_state, w
    xorlw   P_GOVDE
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_body
    movf    p_state, w
    xorlw   P_CS1
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_cs1
    movf    p_state, w
    xorlw   P_CS2
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_cs2
    return                      ; P_BEKLE: gürültü

    ; --- Gövde: '*'e kadar topla, XOR hesapla ---
ps_body:
    movf    p_byte, w
    xorlw   '*'
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_star
    movf    p_len, w
    xorlw   PKT_MAX
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_too_long         ; 17. karakter
    movf    p_len, w
    addlw   low(pkt_buf)        ; FSR = &pkt_buf[len] (Bank 1)
    movwf   FSR
    movf    p_byte, w
    movwf   INDF
    xorwf   p_cs, f             ; sağlama
    incf    p_len, f
    return
ps_too_long:
    clrf    p_state
    movlw   NAK_BICIM
    PAGESEL send_nak
    goto    send_nak
ps_star:
    movlw   P_CS1
    movwf   p_state
    return

    ; --- Sağlama hanesi 1 (üst nibble) ---
ps_cs1:
    PAGESEL hex_val
    call    hex_val             ; W = 0-15, geçersizse 0xFF
    PAGESEL ps_cs1
    movwf   p_tmp
    incf    p_tmp, w            ; 0xFF + 1 = 0 -> geçersiz
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_bad_hex
    swapf   p_tmp, w
    movwf   p_rxcs
    movlw   P_CS2
    movwf   p_state
    return

    ; --- Sağlama hanesi 2 ve doğrulama ---
ps_cs2:
    PAGESEL hex_val
    call    hex_val
    PAGESEL ps_cs2
    movwf   p_tmp
    incf    p_tmp, w
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_bad_hex
    movf    p_tmp, w
    iorwf   p_rxcs, f
    clrf    p_state             ; paket bitti
    movf    p_rxcs, w
    xorwf   p_cs, w             ; Z = 1 -> sağlama doğru
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_valid
    BANKSEL err_cs              ; Bank 0
    incfsz  err_cs, w           ; 255'te durur
    movwf   err_cs
    movlw   NAK_SAGLAMA
    PAGESEL send_nak
    goto    send_nak
ps_bad_hex:
    BANKSEL p_state             ; Bank 1
    clrf    p_state
    movlw   NAK_BICIM
    PAGESEL send_nak
    goto    send_nak
ps_valid:
    BANKSEL link_cnt            ; Bank 0
    clrf    link_cnt            ; bağlantı bekçisi sıfırlanır
    clrf    link_lost
    PAGESEL cmd_execute
    goto    cmd_execute

;    p_byte hex karakteri -> 0-15, geçersizse 0xFF.
;    (c - taban) <= sınır kontrolü tek SUBLW ile iki sınırı birden sınar.
hex_val:
    BANKSEL p_byte              ; Bank 1
    movf    p_byte, w
    addlw   -'0'
    movwf   p_tmp
    sublw   9                   ; C = 1 -> 0..9
    btfsc   STATUS, STATUS_C_POSN
    goto    hv_ok
    movf    p_byte, w
    addlw   -'A'
    movwf   p_tmp
    sublw   5                   ; C = 1 -> 'A'..'F'
    btfsc   STATUS, STATUS_C_POSN
    goto    hv_10
    movf    p_byte, w
    addlw   -'a'
    movwf   p_tmp
    sublw   5                   ; C = 1 -> 'a'..'f'
    btfss   STATUS, STATUS_C_POSN
    retlw   0xFF                ; hex değil
hv_10:
    movlw   10
    addwf   p_tmp, f
hv_ok:
    movf    p_tmp, w
    return

;    W'deki ASCII rakam -> 0-9, değilse 0xFF.
dig_val:
    BANKSEL p_tmp               ; Bank 1
    addlw   -'0'
    movwf   p_tmp
    sublw   9                   ; C = 1 -> 0..9
    movf    p_tmp, w            ; MOVF C'yi değiştirmez
    btfss   STATUS, STATUS_C_POSN
    movlw   0xFF
    return

;------------------------------------------------------------------------------
;    Komut yürütme (gövde pkt_buf'ta, uzunluk p_len'de):
;      P        bağlantı bekçisi, yanıt yok
;      S,ddd    hedef hız 0-255, PWM_MAX'ta kesilir   -> $K,S
;      D,F|R|S  yön isteği                            -> $K,D
;      X        acil stop ve kilit                    -> $K,X
;      R        kilidi aç                             -> $K,R
;    $N,2 bilinmeyen tip; $N,3 kilitliyken S/D, kritik sıcaklıkta S, buton
;    basılıyken R; $N,4 biçim hatası (biçim kilitten önce kontrol edilir).
;------------------------------------------------------------------------------
cmd_execute:
    BANKSEL p_len               ; Bank 1
    movf    p_len, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_bicim            ; boş gövde
    movf    pkt_buf, w          ; tip karakteri
    movwf   p_tmp
    xorlw   'P'
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_ping
    movf    p_tmp, w
    xorlw   'S'
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_speed
    movf    p_tmp, w
    xorlw   'D'
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_dir
    movf    p_tmp, w
    xorlw   'X'
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_estop
    movf    p_tmp, w
    xorlw   'R'
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_reset
    movlw   NAK_BILINMEYEN
    PAGESEL send_nak
    goto    send_nak

cx_ping:
    decf    p_len, w            ; uzunluk 1
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    return                      ; yanıt yok

cx_estop:
    decf    p_len, w
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    PAGESEL estop_enter
    call    estop_enter
    movlw   'X'
    PAGESEL send_ack
    goto    send_ack

cx_reset:
    decf    p_len, w
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    ; Acil stop butonu basılıyken kilit açılmaz ($N,3).
    BANKSEL es_state            ; Bank 2
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_kilitli
    PAGESEL estop_release
    call    estop_release
    movlw   'R'
    PAGESEL send_ack
    goto    send_ack

    ; --- $S,ddd: 3 haneli ondalık -> 0-255 (tekrarlı toplama) ---
cx_speed:
    movf    p_len, w
    xorlw   5                   ; "S,ddd"
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    movf    pkt_buf+1, w
    xorlw   ','
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    clrf    p_val
    movf    pkt_buf+2, w        ; yüzler
    PAGESEL dig_val
    call    dig_val
    PAGESEL cx_speed
    movwf   p_tmp
    sublw   2                   ; C = 0 -> 2'den büyük veya rakam değil
    btfss   STATUS, STATUS_C_POSN
    goto    cx_bicim
cx_hund:
    movf    p_tmp, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_tens
    movlw   100
    addwf   p_val, f
    decf    p_tmp, f
    goto    cx_hund
cx_tens:
    movf    pkt_buf+3, w        ; onlar
    PAGESEL dig_val
    call    dig_val
    PAGESEL cx_tens
    movwf   p_tmp
    sublw   9
    btfss   STATUS, STATUS_C_POSN
    goto    cx_bicim
cx_tens_loop:
    movf    p_tmp, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_ones
    movlw   10
    addwf   p_val, f
    btfsc   STATUS, STATUS_C_POSN
    goto    cx_bicim            ; 255'i aştı
    decf    p_tmp, f
    goto    cx_tens_loop
cx_ones:
    movf    pkt_buf+4, w        ; birler
    PAGESEL dig_val
    call    dig_val
    PAGESEL cx_ones
    movwf   p_tmp
    sublw   9
    btfss   STATUS, STATUS_C_POSN
    goto    cx_bicim
    movf    p_tmp, w
    addwf   p_val, f
    btfsc   STATUS, STATUS_C_POSN
    goto    cx_bicim            ; 255'i aştı
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_kilitli
    ; Kritik sıcaklıkta yeni hız reddedilir ($N,3).
    movf    temp_state, w
    xorlw   TEMP_KRITIK
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_kilitli
    BANKSEL p_val               ; Bank 1
    movf    p_val, w
    sublw   PWM_MAX             ; C = 0 -> değer > PWM_MAX
    movf    p_val, w
    btfss   STATUS, STATUS_C_POSN
    movlw   PWM_MAX             ; PWM_MAX'ta kes
    BANKSEL hedef_hiz           ; Bank 0
    movwf   hedef_hiz
    movlw   'S'
    PAGESEL send_ack
    goto    send_ack

    ; --- $D,F / $D,R / $D,S ---
cx_dir:
    movf    p_len, w
    xorlw   3                   ; "D,x"
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    movf    pkt_buf+1, w
    xorlw   ','
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    movf    pkt_buf+2, w
    movwf   p_tmp
    xorlw   'F'
    movlw   YON_ILERI           ; MOVLW bayrakları değiştirmez
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_dir_ok
    movf    p_tmp, w
    xorlw   'R'
    movlw   YON_GERI
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_dir_ok
    movf    p_tmp, w
    xorlw   'S'
    movlw   YON_DUR
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_dir_ok
    goto    cx_bicim
cx_dir_ok:
    movwf   p_val               ; istenen yön
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_kilitli
    BANKSEL p_val               ; Bank 1
    movf    p_val, w
    BANKSEL yon_istek           ; Bank 0
    movwf   yon_istek           ; durum makinesi uygular
    movlw   'D'
    PAGESEL send_ack
    goto    send_ack

cx_kilitli:
    movlw   NAK_KILITLI
    PAGESEL send_nak
    goto    send_nak
cx_bicim:
    movlw   NAK_BICIM
    PAGESEL send_nak
    goto    send_nak

;------------------------------------------------------------------------------
; 15) Paket oluşturma ve telemetri (PIC -> PC)
;    pkt_begin(uzunluk): TX tamponunda paketin tamamına yer yoksa paket
;    atlanır (pkt_skip = 1, tx_drop++); ana döngü beklemez. pkt_put karakter
;    ekler ve sağlamaya XOR'lar, pkt_end "*CS\r\n" ekler.
;    Boş yer = (tx_tail - tx_head - 1) & 63; kesme yalnızca yer açar.
;------------------------------------------------------------------------------
pkt_begin:
    BANKSEL pkt_need            ; Bank 0
    movwf   pkt_need
    movf    tx_head, w
    subwf   tx_tail, w          ; W = tail - head
    addlw   0xFF                ; - 1
    andlw   TXBUF_MASK
    movwf   pkt_free
    movf    pkt_need, w
    subwf   pkt_free, w         ; C = 1 -> sığar
    btfss   STATUS, STATUS_C_POSN
    goto    pkt_drop
    clrf    pkt_skip
    clrf    pkt_cs
    movlw   '$'                 ; sağlamaya dahil değil
    PAGESEL tx_putc
    goto    tx_putc
pkt_drop:
    movlw   1
    movwf   pkt_skip
    movwf   txdrop_flag         ; $T bayrak bit4
    incfsz  tx_drop, w          ; 255'te durur
    movwf   tx_drop
    return

pkt_put:
    BANKSEL pkt_skip            ; Bank 0
    btfsc   pkt_skip, 0
    return
    xorwf   pkt_cs, f           ; sağlama
    PAGESEL tx_putc
    goto    tx_putc

pkt_end:
    BANKSEL pkt_skip            ; Bank 0
    btfsc   pkt_skip, 0
    return
    PAGESEL tx_putc
    movlw   '*'
    call    tx_putc
    BANKSEL pkt_cs              ; Bank 0
    swapf   pkt_cs, w           ; üst nibble
    PAGESEL hex_char
    call    hex_char
    PAGESEL tx_putc
    call    tx_putc
    BANKSEL pkt_cs              ; Bank 0
    movf    pkt_cs, w           ; alt nibble
    PAGESEL hex_char
    call    hex_char
    PAGESEL tx_putc
    call    tx_putc
    movlw   0x0D                ; \r
    call    tx_putc
    movlw   0x0A                ; \n
    goto    tx_putc

; W -> 2 hex karakter
pkt_hex2:
    BANKSEL pkt_hexv            ; Bank 0
    movwf   pkt_hexv
    swapf   pkt_hexv, w         ; üst nibble
    PAGESEL hex_char
    call    hex_char
    PAGESEL pkt_put
    call    pkt_put
    BANKSEL pkt_hexv            ; Bank 0
    movf    pkt_hexv, w
    PAGESEL hex_char
    call    hex_char
    PAGESEL pkt_put
    goto    pkt_put

;    W alt nibble -> ASCII hex: n - 10 >= 0 ise 7 eklenir, sonra '0' + 10.
hex_char:
    andlw   0x0F
    addlw   0xF6
    btfsc   STATUS, STATUS_C_POSN
    addlw   7
    addlw   0x3A
    return

;    W (0-255) -> 3 basamaklı ondalık, tekrarlı çıkarma ile.
pkt_dec3:
    BANKSEL dec_tmp             ; Bank 0
    movwf   dec_tmp
    clrf    dec_hund
    clrf    dec_tens
dec_100:
    movlw   100
    subwf   dec_tmp, w          ; C = 1 -> >= 0
    btfss   STATUS, STATUS_C_POSN
    goto    dec_10
    movwf   dec_tmp
    incf    dec_hund, f
    goto    dec_100
dec_10:
    movlw   10
    subwf   dec_tmp, w
    btfss   STATUS, STATUS_C_POSN
    goto    dec_send
    movwf   dec_tmp
    incf    dec_tens, f
    goto    dec_10
dec_send:
    movf    dec_hund, w
    addlw   '0'
    PAGESEL pkt_put
    call    pkt_put
    BANKSEL dec_tens            ; Bank 0
    movf    dec_tens, w
    addlw   '0'
    call    pkt_put
    BANKSEL dec_tmp             ; Bank 0
    movf    dec_tmp, w          ; birler
    addlw   '0'
    goto    pkt_put

;------------------------------------------------------------------------------
;    Yanıtlar: $K,<tip> (kabul), $N,<kod> (ret)
;------------------------------------------------------------------------------
send_ack:                       ; W = komut tipi
    BANKSEL resp_val            ; Bank 0
    movwf   resp_val
    movlw   LEN_KN
    PAGESEL pkt_begin
    call    pkt_begin
    movlw   'K'
    call    pkt_put
    goto    resp_tail
send_nak:                       ; W = hata kodu (1-4)
    addlw   '0'
    BANKSEL resp_val            ; Bank 0
    movwf   resp_val
    movlw   LEN_KN
    PAGESEL pkt_begin
    call    pkt_begin
    movlw   'N'
    call    pkt_put
resp_tail:
    movlw   ','
    call    pkt_put
    BANKSEL resp_val            ; Bank 0
    movf    resp_val, w
    call    pkt_put
    goto    pkt_end

;------------------------------------------------------------------------------
;    $V,xxxx,yyyy,zzzz (her 10 ms): ham ivme X/Y/Z, 16 bit işaretli, hex.
;    Sensör yokken 0000.
;------------------------------------------------------------------------------
send_v:
    movlw   LEN_V
    PAGESEL pkt_begin
    call    pkt_begin
    movlw   'V'
    call    pkt_put
    movlw   ','
    call    pkt_put
    BANKSEL accel_x_h           ; Bank 0
    movf    accel_x_h, w
    call    pkt_hex2
    BANKSEL accel_x_l
    movf    accel_x_l, w
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL accel_y_h
    movf    accel_y_h, w
    call    pkt_hex2
    BANKSEL accel_y_l
    movf    accel_y_l, w
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL accel_z_h
    movf    accel_z_h, w
    call    pkt_hex2
    BANKSEL accel_z_l
    movf    accel_z_l, w
    call    pkt_hex2
    goto    pkt_end

;------------------------------------------------------------------------------
;    $T,ttt,hhh,D,ss,ff (her 100 ms)
;      ttt ham sıcaklık (ortalama), hhh anlık hız, D yön F/R/S/B (B = fren)
;      ss durum kodu (status_code), ff bayraklar: bit0 sensör, bit1 bağlantı
;      koptu, bit2 acil stop, bit3 aşırı sıcaklık, bit4 paket atlandı
;------------------------------------------------------------------------------
send_t:
    BANKSEL t_flags             ; Bank 0
    clrf    t_flags
    movf    sensor_ok, f
    btfss   STATUS, STATUS_Z_POSN
    bsf     t_flags, FLG_SENSOR
    movf    link_lost, f
    btfss   STATUS, STATUS_Z_POSN
    bsf     t_flags, FLG_LINK
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    bsf     t_flags, FLG_ESTOP
    movf    txdrop_flag, f
    btfss   STATUS, STATUS_Z_POSN
    bsf     t_flags, FLG_TXDROP
    movf    temp_state, f       ; uyarı veya kritik
    btfss   STATUS, STATUS_Z_POSN
    bsf     t_flags, FLG_OVERTEMP
    movlw   LEN_T
    PAGESEL pkt_begin
    call    pkt_begin
    BANKSEL pkt_skip            ; Bank 0
    btfsc   pkt_skip, 0
    return                      ; atlandı, txdrop_flag 1 kalır
    clrf    txdrop_flag         ; bu $T ile bildirildi
    movlw   'T'
    call    pkt_put
    movlw   ','
    call    pkt_put
    BANKSEL temp_avg            ; Bank 0
    movf    temp_avg, w
    call    pkt_dec3
    movlw   ','
    call    pkt_put
    BANKSEL anlik_hiz           ; Bank 0
    movf    anlik_hiz, w
    call    pkt_dec3
    movlw   ','
    call    pkt_put
    call    dir_char
    call    pkt_put
    movlw   ','
    call    pkt_put
    call    status_code
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL t_flags             ; Bank 0
    movf    t_flags, w
    call    pkt_hex2
    goto    pkt_end

; Durum kodu (W), öncelik: 40 acil stop > 30 kritik > 10 uyarı
; > 20 bağlantı koptu > 11 sensör yok > 00-03 motor durumu.
status_code:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    retlw   SS_ESTOP
    movf    temp_state, w
    xorlw   TEMP_KRITIK
    btfsc   STATUS, STATUS_Z_POSN
    retlw   SS_KRITIK
    movf    temp_state, w
    xorlw   TEMP_UYARI
    btfsc   STATUS, STATUS_Z_POSN
    retlw   SS_UYARI
    movf    link_lost, f
    btfss   STATUS, STATUS_Z_POSN
    retlw   SS_BAGLANTI
    movf    sensor_ok, f
    btfsc   STATUS, STATUS_Z_POSN
    retlw   SS_SENSOR_YOK
    movf    motor_durum, w      ; 00-03
    return

; yon_aktif -> 'F' / 'R' / 'B' / 'S'
dir_char:
    BANKSEL yon_aktif           ; Bank 0
    movf    yon_aktif, w
    xorlw   YON_ILERI
    movlw   'F'
    btfsc   STATUS, STATUS_Z_POSN
    return
    movf    yon_aktif, w
    xorlw   YON_GERI
    movlw   'R'
    btfsc   STATUS, STATUS_Z_POSN
    return
    movf    yon_aktif, w
    xorlw   YON_FREN
    movlw   'B'
    btfsc   STATUS, STATUS_Z_POSN
    return
    retlw   'S'

;------------------------------------------------------------------------------
;    $E,aa,bb,cc,dd (her 1 s): hata sayaçları (255'te durur)
;      aa sağlama, bb UART alım (OERR + FERR + tampon taşması), cc I2C,
;      dd atlanan paket
;------------------------------------------------------------------------------
send_e:
    movlw   LEN_E
    PAGESEL pkt_begin
    call    pkt_begin
    movlw   'E'
    call    pkt_put
    movlw   ','
    call    pkt_put
    BANKSEL err_cs              ; Bank 0
    movf    err_cs, w
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL err_oerr            ; Bank 0
    movf    err_oerr, w
    addwf   err_ferr, w
    btfsc   STATUS, STATUS_C_POSN
    movlw   0xFF                ; 255'te kes
    addwf   err_ovf, w
    btfsc   STATUS, STATUS_C_POSN
    movlw   0xFF
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL i2c_err             ; Bank 0
    movf    i2c_err, w
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL tx_drop             ; Bank 0
    movf    tx_drop, w
    call    pkt_hex2
    goto    pkt_end

;------------------------------------------------------------------------------
; 16) Timer1 kurulumu
;    T1CON: ön bölücü 1:1, iç saat Fosc/4, TMR1ON = 1. Başlangıç 0x63C0,
;    ilk kesme 10 ms sonra.
;------------------------------------------------------------------------------
timer1_init:
    BANKSEL T1CON               ; Bank 0
    clrf    T1CON               ; durdur
    movlw   high(T1_RELOAD)
    movwf   TMR1H
    movlw   low(T1_RELOAD)
    movwf   TMR1L
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_TMR1IF_POSN  ; eski bayrağı temizle
    BANKSEL PIE1                ; Bank 1
    bsf     PIE1, PIE1_TMR1IE_POSN  ; Timer1 kesme izni
    BANKSEL T1CON               ; Bank 0
    movlw   (0 << T1CON_T1CKPS_POSN) | (1 << T1CON_TMR1ON_POSN)
    movwf   T1CON               ; 1:1, iç saat, çalış
    return

;------------------------------------------------------------------------------
; 17) ADC kurulumu ve okuma (AN0)
;    ADCON1 = 0x0E: sola yaslı (8 bit ADRESH), yalnızca AN0 analog, Vref = VDD/VSS.
;    ADCON0: ADC saati Fosc/32 -> Tad = 2 µs (en az 1,6 µs), kanal AN0, ADON.
;    Dönüşüm 12 Tad = 24 µs; hazırlık ~20 µs. Toplam ~45 µs, 100 ms'de bir.
;------------------------------------------------------------------------------
adc_init:
    BANKSEL TRISA               ; Bank 1
    bsf     TRISA, 0            ; RA0/AN0 giriş
    BANKSEL ADCON1              ; Bank 1
    movlw   0x0E                ; ADFM = 0, PCFG = 1110 (yalnızca AN0)
    movwf   ADCON1
    BANKSEL ADCON0              ; Bank 0
    movlw   (2 << ADCON0_ADCS_POSN) | (1 << ADCON0_ADON_POSN)
    movwf   ADCON0              ; Fosc/32, AN0, ADC açık
    return

adc_read:
    ; --- Kanal hazırlık süresi ---
    BANKSEL adc_wait            ; Bank 0
    movlw   ADC_ACQ_LOOPS
    movwf   adc_wait
adc_acq:
    decfsz  adc_wait, f         ; 27 x 3 çevrim ≈ 20 µs
    goto    adc_acq

    ; --- Dönüşüm ---
    BANKSEL ADCON0              ; Bank 0
    bsf     ADCON0, ADCON0_GO_nDONE_POSN    ; başlat
adc_busy:
    btfsc   ADCON0, ADCON0_GO_nDONE_POSN    ; GO = 0: bitti
    goto    adc_busy

    ; --- Sonuç (üst 8 bit) ---
    BANKSEL ADRESH              ; Bank 0
    movf    ADRESH, w
    BANKSEL adc_value           ; Bank 0
    movwf   adc_value
    return

;------------------------------------------------------------------------------
; 18) USART kurulumu (38400 8N1)
;    SPBRG = 25, TXSTA: BRGH = 1, SYNC = 0, TXEN = 1; RCSTA: SPEN = 1, CREN = 1.
;    RCIE açık; TXIE tampona bayt konunca açılır.
;------------------------------------------------------------------------------
uart_init:
    ; --- Tampon indeksleri ve sayaçlar ---
    BANKSEL rx_head             ; Bank 0
    clrf    rx_head
    clrf    rx_tail
    clrf    err_oerr
    clrf    err_ferr
    clrf    err_ovf
    clrf    rx_total_l
    clrf    rx_total_h
    clrf    tx_head
    clrf    tx_tail
    clrf    tx_drop
    clrf    txdrop_flag
    BANKSEL p_state             ; Bank 1
    clrf    p_state             ; ayrıştırıcı '$' bekler

    ; --- Pin yönleri ---
    BANKSEL TRISC               ; Bank 1
    bcf     TRISC, TX_PIN       ; RC6/TX çıkış
    bsf     TRISC, RX_PIN       ; RC7/RX giriş

    ; --- Baud ve verici ---
    BANKSEL SPBRG               ; Bank 1
    movlw   SPBRG_VAL
    movwf   SPBRG
    BANKSEL TXSTA               ; Bank 1
    movlw   (1 << TXSTA_TXEN_POSN) | (1 << TXSTA_BRGH_POSN)
    movwf   TXSTA               ; TXEN=1, BRGH=1, SYNC=0, TX9=0

    ; --- Alıcı ---
    BANKSEL RCSTA               ; Bank 0
    movlw   (1 << RCSTA_SPEN_POSN) | (1 << RCSTA_CREN_POSN)
    movwf   RCSTA               ; SPEN=1, CREN=1, RX9=0

    ; --- Alım kesmesi ---
    BANKSEL PIE1                ; Bank 1
    bsf     PIE1, PIE1_RCIE_POSN
    return

;------------------------------------------------------------------------------
; 19) TX tamponuna bayt koyma (W)
;    Bayt tx_buf[tx_head]'e yazılır, tx_head ilerler, en son TXIE açılır.
;    Yer kontrolü pkt_begin'de yapılmıştır.
;------------------------------------------------------------------------------
tx_putc:
    BANKSEL tx_byte             ; Bank 0
    movwf   tx_byte
    movf    tx_head, w
    addlw   low(tx_buf)         ; FSR = &tx_buf[head] (Bank 2)
    movwf   FSR
    bsf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 2/3
    movf    tx_byte, w
    movwf   INDF
    bcf     STATUS, STATUS_IRP_POSN ; Bank 0/1'e dön
    incf    tx_head, w
    andlw   TXBUF_MASK
    movwf   tx_head
    BANKSEL PIE1                ; Bank 1
    bsf     PIE1, PIE1_TXIE_POSN    ; gönderimi başlat
    return

;------------------------------------------------------------------------------
; 20) Açılış paketi: $I,MOTOR TEST v1.0*CC
;    Gövde program belleğindeki tablodan okunur (0 = son).
;------------------------------------------------------------------------------
send_info:
    movlw   LEN_I
    PAGESEL pkt_begin
    call    pkt_begin
    BANKSEL msg_idx             ; Bank 0
    clrf    msg_idx
info_loop:
    BANKSEL msg_idx             ; Bank 0
    movf    msg_idx, w
    PAGESEL msg_get
    call    msg_get             ; W = mesaj[msg_idx]
    PAGESEL info_loop
    iorlw   0                   ; Z bayrağını ayarla
    btfsc   STATUS, STATUS_Z_POSN
    goto    info_end            ; mesaj sonu
    PAGESEL pkt_put
    call    pkt_put
    PAGESEL info_loop
    BANKSEL msg_idx             ; Bank 0
    incf    msg_idx, f
    goto    info_loop
info_end:
    PAGESEL pkt_end
    goto    pkt_end

;------------------------------------------------------------------------------
;    Mesaj tablosu: PCL'ye yazarak hesaplanmış GOTO, her satır RETLW.
;    256 kelime sınırı aşılırsa PCLATH elde ile artırılır.
;------------------------------------------------------------------------------
msg_get:
    BANKSEL main_byte           ; Bank 0
    movwf   main_byte           ; indeks
    movlw   high(msg_table)
    movwf   PCLATH
    movf    main_byte, w
    addlw   low(msg_table)
    btfsc   STATUS, STATUS_C_POSN
    incf    PCLATH, f           ; 256 sınırı
    movwf   PCL                 ; tabloya atla
msg_table:
    retlw   'I'
    retlw   ','
    retlw   'M'
    retlw   'O'
    retlw   'T'
    retlw   'O'
    retlw   'R'
    retlw   ' '
    retlw   'T'
    retlw   'E'
    retlw   'S'
    retlw   'T'
    retlw   ' '
    retlw   'v'
    retlw   '1'
    retlw   '.'
    retlw   '0'
    retlw   0                   ; mesaj sonu

;==============================================================================
; 21) I2C (MSSP) kurulumu ve hat kurtarma
;    SSPCON = 0x28: SSPEN = 1, SSPM = 1000 (I2C master)
;    SSPADD = 39: 16 MHz / (4 x 100 kHz) - 1 -> SCL 100 kHz
;    SSPSTAT = 0xC0: SMP = 1 (100 kHz'de slew kontrolü kapalı), CKE = 1
;      (SMBus giriş seviyeleri: GY-521'in 3,3 V pull-up'ları "1" okunur).
;    Hat kurtarma: SDA 0'da takılıysa SCL en fazla 9 kez tıklatılır, sonra
;    STOP üretilir. Pinler açık-kollektör gibi sürülür (latch 0, TRIS ile).
;==============================================================================
; I2C değişkenlerini sıfırla ve hattı hazırla (açılışta).
i2c_vars_init:
    BANKSEL sensor_ok           ; Bank 0
    clrf    sensor_ok
    clrf    i2c_err
    clrf    i2c_recover
    clrf    i2c_last
    movlw   I2C_RETRY_TICKS
    movwf   i2c_retry
    PAGESEL accel_clear
    call    accel_clear
    PAGESEL i2c_bus_init
    goto    i2c_bus_init

; MSSP'yi kapat, gerekirse hattı kurtar, yeniden kur.
; Dönüş: W = 0 hat serbest, 1 SDA takılı. Her I2C hatasından sonra da çağrılır.
i2c_bus_init:
    BANKSEL SSPCON              ; Bank 0
    clrf    SSPCON              ; modül kapalı, pinler GPIO
    BANKSEL SSPCON2             ; Bank 1
    clrf    SSPCON2             ; yarım kalmış işlemleri iptal
    BANKSEL PORTC               ; Bank 0
    bcf     PORTC, SCL_PIN      ; latch = 0
    bcf     PORTC, SDA_PIN
    BANKSEL TRISC               ; Bank 1
    bsf     TRISC, SCL_PIN      ; hatlar bırakıldı
    bsf     TRISC, SDA_PIN

    PAGESEL i2c_bus_recover
    call    i2c_bus_recover     ; W = 0 serbest / 1 takılı
    movwf   i2c_to_l            ; sonucu sakla (ortak RAM)

    BANKSEL SSPADD              ; Bank 1
    movlw   I2C_SSPADD
    movwf   SSPADD              ; 100 kHz
    BANKSEL SSPSTAT             ; Bank 1
    movlw   (1 << SSPSTAT_SMP_POSN) | (1 << SSPSTAT_CKE_POSN)
    movwf   SSPSTAT             ; 0xC0
    BANKSEL SSPCON              ; Bank 0
    movlw   (1 << SSPCON_SSPEN_POSN) | 0x08
    movwf   SSPCON              ; 0x28: I2C master
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL PIR2                ; Bank 0
    bcf     PIR2, PIR2_BCLIF_POSN
    movf    i2c_to_l, w         ; kurtarma sonucu
    return

; SDA 0'da ise SCL'yi en fazla 9 kez tıklat, sonra STOP.
; Dönüş: W = 0 serbest, 1 takılı.
i2c_bus_recover:
    BANKSEL PORTC               ; Bank 0
    btfsc   PORTC, SDA_PIN
    retlw   0                   ; hat serbest
    BANKSEL i2c_recover         ; Bank 0
    incfsz  i2c_recover, w      ; teşhis sayacı (255'te durur)
    movwf   i2c_recover
    movlw   9
    movwf   i2c_cnt
rec_clock:
    BANKSEL TRISC               ; Bank 1
    bcf     TRISC, SCL_PIN      ; SCL = 0
    PAGESEL i2c_half_bit
    call    i2c_half_bit
    BANKSEL TRISC               ; Bank 1
    bsf     TRISC, SCL_PIN      ; SCL = 1
    call    i2c_half_bit
    PAGESEL rec_clock
    BANKSEL PORTC               ; Bank 0
    btfsc   PORTC, SDA_PIN
    goto    rec_stop            ; SDA bırakıldı
    BANKSEL i2c_cnt             ; Bank 0
    decfsz  i2c_cnt, f
    goto    rec_clock
rec_stop:
    ; STOP: SCL = 1 iken SDA 0 -> 1
    BANKSEL TRISC               ; Bank 1
    bcf     TRISC, SCL_PIN
    PAGESEL i2c_half_bit
    call    i2c_half_bit
    BANKSEL TRISC
    bcf     TRISC, SDA_PIN
    call    i2c_half_bit
    BANKSEL TRISC
    bsf     TRISC, SCL_PIN
    call    i2c_half_bit
    BANKSEL TRISC
    bsf     TRISC, SDA_PIN
    call    i2c_half_bit
    PAGESEL i2c_bus_recover
    BANKSEL PORTC               ; Bank 0
    btfsc   PORTC, SDA_PIN
    retlw   0                   ; kurtarıldı
    retlw   1                   ; hâlâ takılı

; Yarım bit beklemesi ≈ 5 µs (tLOW >= 4,7 µs, tHIGH >= 4,0 µs).
i2c_half_bit:
    movlw   5
    movwf   i2c_to_h            ; ortak RAM
hb_loop:
    decfsz  i2c_to_h, f
    goto    hb_loop
    return

;==============================================================================
; 22) I2C temel işlemleri (zaman aşımlı)
;    Bekleme döngüsü 8 çevrim; en fazla 4 x 256 x 8 = 8192 çevrim ≈ 2 ms.
;    Dönüş kodu W'de: 0 başarılı, 1 zaman aşımı, 2 NACK, 3 yanlış kimlik,
;    4 hat çarpışması. Çağıran 'iorlw 0' ile kontrol eder.
;==============================================================================
; START: SCL = 1 iken SDA 1 -> 0
i2c_start:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_SEN_POSN
    movlw   1 << SSPCON2_SEN_POSN
    goto    i2c_wait_con2

; Tekrarlanan START (yazmadan okumaya geçiş)
i2c_restart:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_RSEN_POSN
    movlw   1 << SSPCON2_RSEN_POSN
    goto    i2c_wait_con2

; STOP: SCL = 1 iken SDA 0 -> 1
i2c_stop:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_PEN_POSN
    movlw   1 << SSPCON2_PEN_POSN
    goto    i2c_wait_con2

; W'deki baytı gönder, ACK'i kontrol et. Dönüş: 0 / 1 / 2 / 4
i2c_write:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPBUF              ; Bank 0
    movwf   SSPBUF              ; gönderim başlar
    PAGESEL i2c_wait_if
    call    i2c_wait_if         ; bayt + ACK bitini bekle
    PAGESEL i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return                      ; zaman aşımı / çarpışma
    BANKSEL SSPCON2             ; Bank 1
    btfsc   SSPCON2, SSPCON2_ACKSTAT_POSN
    retlw   2                   ; NACK
    retlw   0

; Bir bayt oku -> i2c_data. i2c_ack = 0: ACK, 1: NACK (son bayt).
; Dönüş: 0 / 1 / 4
i2c_read:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_RCEN_POSN  ; alım başlat
    movlw   1 << SSPCON2_RCEN_POSN
    PAGESEL i2c_wait_con2
    call    i2c_wait_con2       ; RCEN = 0: bayt hazır
    PAGESEL i2c_read
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    BANKSEL SSPBUF              ; Bank 0
    movf    SSPBUF, w           ; BF temizlenir
    BANKSEL i2c_data            ; Bank 0
    movwf   i2c_data

    ; --- ACK / NACK gönder (son baytta NACK) ---
    movf    i2c_ack, w          ; Z = 1 -> ACK
    BANKSEL SSPCON2             ; Bank 1 (Z korunur)
    bcf     SSPCON2, SSPCON2_ACKDT_POSN     ; ACK
    btfss   STATUS, STATUS_Z_POSN
    bsf     SSPCON2, SSPCON2_ACKDT_POSN     ; NACK
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_ACKEN_POSN     ; ACK/NACK gönder
    movlw   1 << SSPCON2_ACKEN_POSN
    goto    i2c_wait_con2

; W maskesindeki SSPCON2 biti 0 olana kadar bekle. Dönüş: 0 / 1 / 4
i2c_wait_con2:
    movwf   i2c_mask            ; ortak RAM
    movlw   I2C_TO_OUTER
    movwf   i2c_to_h
    clrf    i2c_to_l            ; 256 iç tur
wc2_loop:
    BANKSEL SSPCON2             ; Bank 1
    movf    SSPCON2, w
    andwf   i2c_mask, w         ; Z = 1 -> işlem bitti
    btfsc   STATUS, STATUS_Z_POSN
    goto    i2c_bcl_check
    decfsz  i2c_to_l, f
    goto    wc2_loop
    decfsz  i2c_to_h, f
    goto    wc2_loop
    retlw   1                   ; zaman aşımı

; SSPIF 1 olana kadar bekle. Dönüş: 0 / 1 / 4
i2c_wait_if:
    movlw   I2C_TO_OUTER
    movwf   i2c_to_h
    clrf    i2c_to_l
wif_loop:
    BANKSEL PIR1                ; Bank 0
    btfsc   PIR1, PIR1_SSPIF_POSN
    goto    i2c_bcl_check
    decfsz  i2c_to_l, f
    goto    wif_loop
    decfsz  i2c_to_h, f
    goto    wif_loop
    retlw   1                   ; zaman aşımı

; Hat çarpışması (BCLIF) varsa işlem yapılmamıştır.
i2c_bcl_check:
    BANKSEL PIR2                ; Bank 0
    btfsc   PIR2, PIR2_BCLIF_POSN
    retlw   4
    retlw   0

;==============================================================================
; 23) MPU6050 sürücüsü
;    Başlatma: WHO_AM_I (0x75) = 0x68 kontrolü; PWR_MGMT_1 = 0x01 (uyan,
;    X gyro PLL saati); CONFIG = 0x03 (DLPF ~44 Hz, 100 Hz örneklemede
;    aliasing'i önler); ACCEL_CONFIG = 0x08 (±4 g).
;    Okuma (her 10 ms): 0x3B'den 6 bayt burst, ~0,9 ms (100 kHz).
;    Hata: sensor_ok = 0, i2c_err++, ivme 0, MSSP sıfırlanır, 1 s sonra
;    yeniden denenir.
;==============================================================================
; Her 10 ms
sensor_task:
    BANKSEL sensor_ok           ; Bank 0
    movf    sensor_ok, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    st_retry
    PAGESEL mpu_read_accel
    call    mpu_read_accel
    PAGESEL sensor_task
    iorlw   0
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; başarılı
    PAGESEL i2c_fail
    goto    i2c_fail
st_retry:
    BANKSEL i2c_retry           ; Bank 0
    decfsz  i2c_retry, f        ; 1 s doldu mu?
    return
st_try:
    PAGESEL mpu_init
    goto    mpu_init            ; yeniden dene

; MPU6050'yi başlat: başarılıysa sensor_ok = 1, değilse i2c_fail.
mpu_init:
    ; WHO_AM_I
    movlw   MPU_WHO_AM_I
    BANKSEL i2c_reg             ; Bank 0
    movwf   i2c_reg
    movlw   1
    movwf   i2c_cnt
    PAGESEL mpu_read
    call    mpu_read
    PAGESEL mpu_init
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    goto    mi_fail
    BANKSEL i2c_buf             ; Bank 0
    movf    i2c_buf, w
    xorlw   MPU_ID
    movlw   3                   ; yanlış kimlik
    btfss   STATUS, STATUS_Z_POSN
    goto    mi_fail

    ; PWR_MGMT_1, CONFIG, ACCEL_CONFIG
    movlw   MPU_PWR_MGMT_1
    BANKSEL i2c_reg             ; Bank 0
    movwf   i2c_reg
    movlw   PWR_MGMT_1_VAL
    PAGESEL mpu_write_reg
    call    mpu_write_reg
    PAGESEL mpu_init
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    goto    mi_fail

    movlw   MPU_CONFIG
    BANKSEL i2c_reg
    movwf   i2c_reg
    movlw   CONFIG_VAL
    PAGESEL mpu_write_reg
    call    mpu_write_reg
    PAGESEL mpu_init
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    goto    mi_fail

    movlw   MPU_ACCEL_CONFIG
    BANKSEL i2c_reg
    movwf   i2c_reg
    movlw   ACCEL_CONFIG_VAL
    PAGESEL mpu_write_reg
    call    mpu_write_reg
    PAGESEL mpu_init
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    goto    mi_fail

    BANKSEL sensor_ok           ; Bank 0
    movlw   1
    movwf   sensor_ok           ; sensör hazır
    retlw   0
mi_fail:
    PAGESEL i2c_fail
    goto    i2c_fail

; I2C hatası (W = kod): sensör yok sayılır, modül sıfırlanır, 1 s sonra
; yeniden denenir. Dönüş: W = hata kodu.
i2c_fail:
    BANKSEL cmd_tmp             ; Bank 0
    movwf   cmd_tmp             ; hata kodu
    movwf   i2c_last            ; teşhis
    clrf    sensor_ok
    incfsz  i2c_err, w          ; 255'te durur
    movwf   i2c_err
    movlw   I2C_RETRY_TICKS
    movwf   i2c_retry
    PAGESEL accel_clear
    call    accel_clear
    PAGESEL i2c_bus_init
    call    i2c_bus_init        ; MSSP sıfırla, gerekirse hat kurtar
    PAGESEL i2c_fail
    BANKSEL cmd_tmp             ; Bank 0
    movf    cmd_tmp, w
    return

accel_clear:
    BANKSEL accel_x_h           ; Bank 0
    clrf    accel_x_h
    clrf    accel_x_l
    clrf    accel_y_h
    clrf    accel_y_l
    clrf    accel_z_h
    clrf    accel_z_l
    return

; 6 baytlık burst okuma -> accel_x/y/z. Dönüş: hata kodu
mpu_read_accel:
    movlw   MPU_ACCEL_XOUT_H
    BANKSEL i2c_reg             ; Bank 0
    movwf   i2c_reg
    movlw   ACCEL_BYTES
    movwf   i2c_cnt
    PAGESEL mpu_read
    call    mpu_read
    PAGESEL mpu_read_accel
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return                      ; hata, değerler değişmez
    ; Yalnızca tam okumada kopyalanır.
    BANKSEL i2c_buf             ; Bank 0
    movf    i2c_buf+0, w
    movwf   accel_x_h
    movf    i2c_buf+1, w
    movwf   accel_x_l
    movf    i2c_buf+2, w
    movwf   accel_y_h
    movf    i2c_buf+3, w
    movwf   accel_y_l
    movf    i2c_buf+4, w
    movwf   accel_z_h
    movf    i2c_buf+5, w
    movwf   accel_z_l
    retlw   0

; Yazmaç yaz: [START][0xD0][i2c_reg][W][STOP]. Dönüş: hata kodu
mpu_write_reg:
    BANKSEL i2c_val             ; Bank 0
    movwf   i2c_val
    PAGESEL i2c_start
    call    i2c_start
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    movlw   MPU_ADDR_W
    call    i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    BANKSEL i2c_reg             ; Bank 0
    movf    i2c_reg, w
    call    i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    BANKSEL i2c_val             ; Bank 0
    movf    i2c_val, w
    call    i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    goto    i2c_stop

; i2c_reg'den i2c_cnt bayt oku -> i2c_buf:
; [START][0xD0][reg][RESTART][0xD1][veri ACK]...[son veri NACK][STOP]
mpu_read:
    PAGESEL i2c_start
    call    i2c_start
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    movlw   MPU_ADDR_W
    call    i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    BANKSEL i2c_reg             ; Bank 0
    movf    i2c_reg, w
    call    i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    call    i2c_restart
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    movlw   MPU_ADDR_R
    call    i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return

    ; FSR = i2c_buf (Bank 0, IRP = 0); kesme FSR'yi korur.
    bcf     STATUS, STATUS_IRP_POSN
    movlw   low(i2c_buf)
    movwf   FSR
mr_loop:
    BANKSEL i2c_cnt             ; Bank 0
    clrf    i2c_ack             ; ACK
    decf    i2c_cnt, w          ; son bayt mı?
    btfsc   STATUS, STATUS_Z_POSN
    incf    i2c_ack, f          ; son bayt: NACK
    PAGESEL i2c_read
    call    i2c_read
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    BANKSEL i2c_data            ; Bank 0
    movf    i2c_data, w
    movwf   INDF                ; i2c_buf[n] = bayt
    incf    FSR, f
    PAGESEL mr_loop
    decfsz  i2c_cnt, f
    goto    mr_loop
    PAGESEL i2c_stop
    goto    i2c_stop

    END     resetVec
