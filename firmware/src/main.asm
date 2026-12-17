;==============================================================================
; Proje   : PIC16F877A - Motor Test Yazılımı
; Sürüm   : v0.3 (acil stop kesmesi, aşırı sıcaklık koruması, LED durumları,
;           paket protokolü, kesmeli gönderim, bağlantı koruması)
; MPLAB X : MotorTest.X projesi bu dosyayı derler (build.sh ile aynı hex)
; Dil     : Saf Assembly (MPLAB XC8 PIC Assembler - pic-as)
; Donanım : PIC16F877A, 16 MHz kristal (HS modu)
;           RD2       -> LED: "sistem çalışıyor" (kalp atışı, 1 Hz)
;           RD3       -> kırmızı LED (acil stop / aşırı sıcaklık / bağlantı)
;           RD4       -> sarı LED (herhangi bir uyarı)
;           RD5       -> yeşil LED (normal çalışma)
;           RD0       -> L298N IN1 (yön)
;           RD1       -> L298N IN2 (yön)
;           RC2/CCP1  -> L298N ENA (PWM hız)
;           RB0       <- acil stop butonu (harici 10k pull-down, basınca 1)
;           RB1       <- yön butonu       (harici 10k pull-down, basınca 1)
;           RC3/SCL   <> MPU6050 SCL (GY-521, I2C saat)
;           RC4/SDA   <> MPU6050 SDA (GY-521, I2C veri), adres 0x68 (AD0 = GND)
;           RC6/TX    -> PC'nin RX hattına (USB-TTL dönüştürücü)
;           RC7/RX    <- PC'nin TX hattından
;           RA0/AN0   <- sıcaklık sensörü: LM393 modülünün analog çıkışı
;                        (10k NTC + 10k sabit direnç gerilim bölücü)
;           Motor     : 130 tipi 3-6 V DC motor, L298N 7,4-9 V besleme
;
; Yapı:
;   - Timer1 her 10 ms'de bir kesme üretir; kesme sadece bayrağı temizleyip
;     bir sayaç (tick_count) artırır.
;   - Ana döngü hiç beklemez. Her turda PC'den gelen bir baytı paket
;     ayrıştırıcısına verir (parser_service) ve yeni bir 10 ms "tick"
;     geldiyse zamanı gelen görevleri çağırır:
;         her 10 ms  : task_10ms   (LED'ler + kalp atışı, butonlar, acil stop butonu,
;                                    bağlantı bekçisi, motor durum makinesi +
;                                    rampa, MPU6050 okuması, $V)
;         her 100 ms : task_100ms  (ADC'den ham sıcaklık, 4'lü ortalama,
;                                    aşırı sıcaklık durumu, $T)
;         her 500 ms : task_500ms  (1 Hz yanıp sönme fazı: RD2 kalp atışı,
;                                    kırmızı LED'in bağlantı koptu deseni)
;         her 1 s    : task_1s     ($E hata sayaçları; tick 55, 155, ...)
;   - USART alımı ve gönderimi kesmeyle halka tamponlar üzerinden yapılır
;     (RX 32 bayt Bank 1, TX 64 bayt Bank 2). Ana döngü UART'ı hiç beklemez.
;
; Protokol (ayrıntı: README.md bölüm 4):  $<tip>[,alan...]*<CS>\r\n
;   CS = '$' ile '*' arasındaki karakterlerin XOR'u, 2 hane büyük harf hex.
;   PC -> PIC : $S,ddd  $D,F|R|S  $X  $R  $P      (yanıt $K,<tip> / $N,<kod>)
;   PIC -> PC : $V (100 Hz)  $T (10 Hz)  $E (1 Hz)  $I (açılış)
;
; Zamanlama:
;   Fosc = 16 MHz  ->  Komut çevrimi Fcy = Fosc / 4 = 4 MHz, Tcy = 250 ns
;
; İÇİNDEKİLER (bölüm numarası -> ne yapar -> başlıca etiketler)
;   1) İşlemci seçimi, xc.inc
;   2) CONFIG bitleri: HS osilatör, WDT kapalı, PWRT/BOR açık, LVP kapalı
;   3) SABİTLER VE HESAPLAR
;        3a USART baud (SPBRG)        3b Timer1 10 ms (yeniden yükleme)
;        3c görev bölücüleri          3d ADC hazırlık süresi
;        3e sıcaklık eşikleri, TEMP_RISES_WITH_ADC, RACE_DEMO (test varyantı)
;        3f PWM frekansı ve PWM_MAX   3g rampa   3h yön pinleri (IN1/IN2)
;        3i I2C hızı ve zaman aşımı   3j MPU6050   3k UART bant genişliği
;   4) Ortak RAM: kesme bağlam kaydı (w_save, status_save, pclath_save,
;      fsr_save), estop_irq
;   5) Bank 0 / 5b Bank 1 (RX tamponu, ayrıştırıcı) / 5c Bank 2 (TX
;      tamponu, sıcaklık, LED, acil stop butonu) değişkenleri
;   6) Reset vektörü (0x0000)                                 resetVec
;   7) KESME SERVİS RUTİNİ (0x0004)                           intVec
;        7a bağlam kaydı (context saving)                     intVec
;           kesme kaynağı seçimi ve öncelik                   isr_poll
;        7b Timer1 (10 ms tick)                               isr_tmr1
;        7b2 acil stop RB0/INT                                isr_int
;        7c USART alım, 7d OERR, 7e FERR                      isr_rx ...
;        7f USART gönderim                                    isr_tx
;        7g bağlamı geri yükle, RETFIE                        isr_exit
;   8) Başlangıç ayarları, PORTD gölge yazmacı                main
;   9) Ana döngü (bekleme yok, tick tabanlı)                  main_loop
;  10) Görevler: 10 ms / 100 ms / 500 ms / 1 s                task_10ms ...
;  11) PWM kurulumu (CCP1 + Timer2)                           motor_init
;  12) Butonlar: GPIO giriş, RB0/INT ayarı, debounce          buttons_init,
;                                                             button_sample
;  13) Motor durum makinesi, rampa, yön pinleri (GPIO çıkış)  motor_update,
;                                                             ramp_step,
;                                                             yon_uygula
;  13b) Bağlantı bekçisi, acil stop kur / kaldır             link_watchdog,
;                                                             estop_enter,
;                                                             estop_release
;  13c) Acil stop yarış durumu çözümü (kritik bölge),         portd_commit,
;       buton süzgeci ve yerel kilit açma                     pwm_commit,
;                                                             estop_btn_task
;  13d) Aşırı sıcaklık: 4'lü ortalama, histerezis             temp_update
;  13e) LED durumları ve öncelik, RD2 kalp atışı               led_update
;  14) Paket ayrıştırıcı ve komutlar ($S $D $X $R $P)         parser_service,
;                                                             cmd_execute
;  15) Paket oluşturma, $K/$N, telemetri $V $T $E             pkt_begin,
;                                                             send_v/t/e
;  16) Timer1 kurulumu                                        timer1_init
;  17) ADC kurulumu ve okuma (AN0)                            adc_init,
;                                                             adc_read
;  18) USART kurulumu (38400 8N1)                             uart_init
;  19) TX halka tamponuna bayt koyma                          tx_putc
;  20) Açılış paketi $I (program belleğinde tablo)           send_info
;  21) I2C (MSSP) kurulumu ve hat kurtarma                    i2c_bus_init
;  22) I2C temel işlemleri (zaman aşımlı)                     i2c_start ...
;  23) MPU6050 sürücüsü ve hata yönetimi                      mpu_init,
;                                                             sensor_task
;
; SAVUNMA İÇİN HIZLI BAKIŞ (rubrik başlığı -> bölüm)
;   Kesme, context saving ................ 7, 7a, 7g (bank seçimi: her erişimde
;                                          BANKSEL; ortak RAM nedeni bölüm 4)
;   Timer1 ............................... 3b, 7b, 16      ADC ...... 3d, 17
;   PWM (CCP1 + Timer2) .................. 3f, 11, 13      GPIO ..... 12, 13, 13e
;   USART (PC) ........................... 3a, 7c-7f, 18, 19, 14, 15
;   I2C (MPU6050, ikincil seri port) ..... 3i, 21, 22, 23
;   Acil stop / yarış durumu ............. 7b2, 13b, 13c
;   Aşırı sıcaklık ....................... 3e, 13d
;
; DERLEME ANI SEÇENEKLERİ (#define, -D ile de verilebilir)
;   TEMP_RISES_WITH_ADC = 1  NTC yönü (devrede ölçülüp ayarlanacak, bkz. 3e)
;   RACE_DEMO           = 0  *** SADECE TEST VARYANTI *** 1 yapılırsa acil stop
;                            yarış koruması kapanır (bkz. 13c). Kartta HEP 0.
;==============================================================================

;------------------------------------------------------------------------------
; 1) İŞLEMCİ SEÇİMİ VE TANIM DOSYASI
;    PROCESSOR: hangi mikrodenetleyici için derlendiğini assembler'a bildirir.
;    xc.inc   : PORTD, T1CON, CCP1CON gibi SFR adlarını ve bit konumlarını
;               (ör. PIR1_TMR1IF_POSN = 0) tanımlar.
;------------------------------------------------------------------------------
    PROCESSOR 16F877A
    #include <xc.inc>

;------------------------------------------------------------------------------
; 2) KONFİGÜRASYON BİTLERİ (0x2007 adresindeki CONFIG word)
;    FOSC  = HS  : 16 MHz kristal için yüksek hızlı osilatör modu
;    WDTE  = OFF : Watchdog timer kapalı
;    PWRTE = ON  : Güç açılışında ~72 ms bekleme (besleme otursun diye)
;    BOREN = ON  : Besleme düşerse (brown-out) işlemci resetlensin
;    LVP   = OFF : Düşük voltaj programlama kapalı, RB3 normal I/O olur
;    CPD   = OFF : EEPROM veri koruması kapalı
;    WRT   = OFF : Program belleğine yazma koruması kapalı
;    CP    = OFF : Program belleği kod koruması kapalı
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
; 3) SABİTLER
;
;  a) USART (asenkron, BRGH = 1):
;       SPBRG = Fosc / (16 * Baud) - 1 = 16.000.000 / (16 * 38400) - 1 = 25
;       Gerçek baud = 16.000.000 / (16 * 26) = 38.461,5  ->  hata %0,16
;     Bir bayt (10 bit) 260 µs sürer.
;
;  b) Timer1 (10 ms periyot):
;       Timer1 saati = Fosc/4 = 4 MHz, ön bölücü 1:1  ->  4 MHz (250 ns/sayım)
;       10 ms / 250 ns = 40.000 sayım (16 bite sığar, ön bölücüye gerek yok)
;       Timer1 0xFFFF -> 0x0000 taşmasında kesme üretir; 40.000 sayım sonra
;       taşması için başlangıç değeri 65536 - 40000 = 25536 = 0x63C0.
;     NEDEN 1:1? (7. adımda 1:8'den değiştirildi) TMR1'e yazmak ön bölücüyü
;     sıfırlar ve içinde birikmiş 0-7 çevrimi siler. Kesmeye giriş gecikmesi
;     sabitken bu kayıp sabitti ve telafi edilebiliyordu; acil stop yarışı
;     için eklenen kısa GIE = 0 bölgeleri (13c) girişi değişken geciktirince
;     kayıp her periyotta farklı oldu (ölçüm: tek periyotlar -11/+8 çevrim,
;     3 s'de -73 çevrim kayma). 1:1'de ön bölücüde biriken bir şey olmadığı
;     için gecikme ne olursa olsun kayıp yoktur; periyot tam 40.000 çevrim.
;     T1_STOP_CORR: yeniden yüklemede zamanlayıcının durdurulduğu süreyi
;     telafi eden ek sayım (hesap 7b bölümünde).
;
;  c) Görev bölücüleri: 10 tick = 100 ms, 5 x 100 ms = 500 ms
;
;  d) ADC kanal hazırlık (acquisition) beklemesi: 27 x 3 çevrim = 81 çevrim
;     = 20,25 µs (hesap 17. bölümde)
;
;  e) SICAKLIK: PIC'TE NEDEN °C'YE ÇEVİRMİYORUZ?
;     Sensör 10k NTC + 10k sabit direnç bölücüsüdür. NTC'nin direnci sıcaklıkla
;     doğrusal değil, üstel değişir; °C'ye çevirmek için Beta denklemi
;         1/T = 1/T0 + (1/B) * ln(R / R0)
;     yani logaritma gerekir. 8 bitlik, çarpma/bölme komutu olmayan PIC16'da
;     bunu Assembly'de yapmak gereksiz karmaşıklıktır. Bu yüzden PIC ham ADC
;     değerini (0-255, son 4 ölçümün ortalaması) $T'nin ttt alanında
;     gönderir; °C çevirisi PC tarafında Python ile yapılır.
;
;     AŞIRI SICAKLIK EŞİKLERİ (HAM ADC birimi, °C değil; bölüm 13d):
;       OVERTEMP_WARN_RAW : uyarı  -> hız PWM_MAX / 2 ile sınırlanır
;       OVERTEMP_CRIT_RAW : kritik -> motor rampayla durur
;       TEMP_HYST         : geri dönüş için eşiğin bu kadar altına inmeli
;     Değerler TAHMİNDİR (B = 3950, R25 = 10k NTC varsayımı); gerçek devrede
;     motor istenen sıcaklıktayken ölçülen ADC değerine göre kalibre edilecek.
;     Karşılaştırmanın YÖNÜ bölücünün bağlantısına bağlıdır ve modülde henüz
;     ölçülmedi; TEMP_RISES_WITH_ADC ile derleme anında seçilir:
;       1: NTC VDD tarafında: ısındıkça NTC direnci düşer, gerilim ARTAR
;          -> sıcak = büyük ADC değeri
;       0: NTC GND tarafında: ısındıkça gerilim AZALIR
;          -> sıcak = küçük ADC değeri
;     Tahmini eşikler (ADC = 255 x R_sabit / (R_sabit + R_NTC), yön 1 için):
;       25 °C: R_NTC = 10k   -> 127
;       55 °C: R_NTC ≈ 2,98k -> 196  (uyarı)
;       70 °C: R_NTC ≈ 1,76k -> 217  (kritik)
;       Histerezis 8 birim ≈ 3-4 °C (uyarıdan çıkış ~51-52 °C)
;     Yön 0 için aynı sıcaklıklar 255'ten çıkarılmış değerlerdir (59, 38).
;     Kod tek bir karşılaştırma yolu kullanır: "sıcaklık ölçüsü" temp_hot,
;     yön 1'de ortalamanın kendisi, yön 0'da 255 - ortalama; eşikler de aynı
;     şekilde çevrilir (TEMP_WARN_H vb.). Böylece "büyük = sıcak" olur.
;
;  f) PWM (Timer2 + CCP1):
;       PWM periyodu = (PR2 + 1) * 4 * Tosc * (TMR2 ön bölücü)
;                    = 256 * 4 * (1 / 16 MHz) * 1 = 64 µs
;       PWM frekansı = 1 / 64 µs = 15.625 Hz  (≈15,6 kHz)
;     İnsan kulağı ~20 Hz - 16/20 kHz arasını duyar; düşük PWM frekansında
;     (ör. 1-4 kHz) motor sargıları bu frekansta titreşir ve motor "öter".
;     15,6 kHz bu bölgenin üst ucundadır; çoğu kişi duymaz. Daha yükseğe
;     çıkmak (PR2'yi küçültmek) çözünürlüğü düşürürdü.
;     Görev döngüsü = (CCPR1L:DC1B) / (4 * (PR2 + 1)) = (CCPR1L * 4) / 1024
;                   = CCPR1L / 256      (DC1B = CCP1CON<5:4> = 00)
;     Ör. CCPR1L = 204 -> %79,7.
;
;     NEDEN 10 BİT ÇÖZÜNÜRLÜK ŞART DEĞİL?
;     PR2 = 0xFF ile PWM aslında 10 bitlik (1024 adım) görev döngüsü verir;
;     alt 2 bit CCP1CON<5:4>'tedir. Biz sadece üst 8 biti (CCPR1L) kullanıp
;     alt 2 biti 0 bırakıyoruz: 256 adım, her adım %0,4. Bir DC motorun
;     hızı yük, sürtünme ve besleme gerilimiyle bundan çok daha fazla
;     oynar; %0,1'lik ince ayar fark edilmez. Ayrıca hız 8 bitlik bir
;     değişkende tutulur, ADC de 8 bit; 10 bit kullanmak her yazmada iki
;     yazmaca bit kaydırarak yazmayı gerektirirdi, kazancı yok.
;
;     PWM_MAX = 204 (%80): Motor 6 V'luk. L298N ~2 V düşürür; 9 V beslemede
;     motora ~7 V ulaşır. %80 görev döngüsü ortalamada ~5,6 V eder, motorun
;     sınırı içinde kalır. %100 motoru aşırı zorlar ve ısıtır.
;
;  g) RAMPA: RAMP_STEP her 10 ms'de anlık hıza eklenen/çıkarılan miktar.
;       0 -> 204: 204 / 4 = 51 adım x 10 ms = 510 ms  (~0,5 s)
;
;  h) YÖN PİNLERİ (PORTD<1:0> = IN2:IN1):
;       Dur (serbest) : IN1=0, IN2=0  -> 0b00, motor boşta döner, yavaşça durur
;       İleri         : IN1=1, IN2=0  -> 0b01
;       Geri          : IN1=0, IN2=1  -> 0b10
;       Fren          : IN1=1, IN2=1  -> 0b11, motor uçları kısa devre,
;                                         hızla durur (acil stopta kullanılır)
;     Yön değişkenleri doğrudan bu bit desenini tutar.
;
;  i) I2C (MSSP, master mod, 100 kHz):
;       SCL frekansı = Fosc / (4 * (SSPADD + 1))
;       SSPADD = Fosc / (4 * 100 kHz) - 1 = 16.000.000 / 400.000 - 1 = 39
;     Zaman aşımı: her bekleme en fazla I2C_TO_OUTER x 256 tur; tur 6-8
;       çevrim -> 4 x 256 x 8 x 250 ns ≈ 2 ms (ayrıntı bölüm 22). 100 kHz'de
;       bir bayt (8 bit + ACK) 9 x 10 µs = 90 µs sürer; 2 ms bunun ~20 katı.
;       Normal bir işlem asla zaman aşımına uğramaz, ama sensör yoksa /
;       kablo koptuysa PIC en fazla ~2 ms bekleyip vazgeçer.
;     I2C_RETRY_TICKS: sensör yokken yeniden başlatma denemesi aralığı
;       (100 x 10 ms = 1 s).
;
;  j) MPU6050 yazmaçları ve değerleri (hesap ve nedenler bölüm 23'te)
;
;  k) BANT GENİŞLİĞİ (38400 baud, 8N1: bayt başına 10 bit)
;     Kapasite: 38400 / 10 = 3840 bayt/s.
;       $V  22 bayt x 100 /s = 2200 bayt/s
;       $T  23 bayt x  10 /s =  230 bayt/s
;       $E  19 bayt x   1 /s =   19 bayt/s
;       Toplam                ≈ 2449 bayt/s  ->  kapasitenin %63,8'i
;     $K/$N yanıtları (9 bayt) komut başına bir kez; 5 ping/s'ye yanıt
;     gönderilmez. Kalan ~%36 pay, yanıtlar ve anlık yığılmalar içindir.
;     En kalabalık tick: $V + $T = 45 bayt (11,7 ms'lik hat süresi) -> 64
;     baytlık tampon bunu karşılar; bir sonraki tick'e 7 bayt devreder.
;     $E bu yüzden $T ile aynı tick'e denk getirilmez (E_PHASE).
;------------------------------------------------------------------------------
FOSC_HZ     EQU 16000000    ; kristal frekansı
BAUD_RATE   EQU 38400       ; hedef baud hızı
SPBRG_VAL   EQU FOSC_HZ / (16 * BAUD_RATE) - 1  ; = 25 (tam sayı bölme),
                            ; BRGH=1; gerçek baud 38.461,5 -> %0,16 hata

TX_PIN      EQU 6           ; RC6 = TX
RX_PIN      EQU 7           ; RC7 = RX
PWM_PIN     EQU 2           ; RC2 = CCP1 (L298N ENA)

RXBUF_SIZE  EQU 32          ; RX halka tampon boyutu (2'nin kuvveti olmalı)
RXBUF_MASK  EQU RXBUF_SIZE - 1
TXBUF_SIZE  EQU 64          ; TX halka tampon boyutu (2'nin kuvveti olmalı)
TXBUF_MASK  EQU TXBUF_SIZE - 1

T1_RELOAD   EQU 0x63C0      ; 65536 - 40000 -> 10 ms (1:1)
T1_STOP_CORR EQU 7          ; durdurma telafisi (7 sayım = 7 çevrim, bkz. 7b)
T1_ADD      EQU T1_RELOAD + T1_STOP_CORR

TICKS_100MS EQU 10          ; 10 x 10 ms = 100 ms
COUNT_500MS EQU 5           ; 5 x 100 ms = 500 ms

ADC_ACQ_LOOPS EQU 27        ; ~20 µs kanal hazırlık beklemesi

; --- Aşırı sıcaklık (bkz. 3e ve bölüm 13d) ----------------------------------
; TEMP_RISES_WITH_ADC: 1 = ısınınca ADC artar, 0 = azalır (DEVREDE ÖLÇ!).
; C önişlemcisi (#if) ile seçilir; derleme komutunda -DTEMP_RISES_WITH_ADC=0
; verilerek kaynak değiştirilmeden de seçilebilir (test_safety.sh böyle yapar).
#ifndef TEMP_RISES_WITH_ADC
#define TEMP_RISES_WITH_ADC 1
#endif
; RACE_DEMO: SADECE gösterim/test içindir, kartta HEP 0 kalır. 1 verilirse
; (-DRACE_DEMO=1) portd_commit/pwm_commit korumasız "saf" hâle gelir (bkz.
; 13c); test_safety.sh aynı yarış taramasının bu sürümde freni ezdiğini,
; asıl sürümde ezmediğini gösterir.
#ifndef RACE_DEMO
#define RACE_DEMO 0
#endif
TEMP_HYST   EQU 8           ; histerezis (ham ADC birimi, ~3-4 °C)
#if TEMP_RISES_WITH_ADC
OVERTEMP_WARN_RAW EQU 196   ; ~55 °C (tahmin, kalibre edilecek)
OVERTEMP_CRIT_RAW EQU 217   ; ~70 °C (tahmin, kalibre edilecek)
TEMP_WARN_H EQU OVERTEMP_WARN_RAW       ; "büyük = sıcak" ölçeğinde eşikler
TEMP_CRIT_H EQU OVERTEMP_CRIT_RAW
#else
OVERTEMP_WARN_RAW EQU 59    ; ~55 °C (tahmin, kalibre edilecek)
OVERTEMP_CRIT_RAW EQU 38    ; ~70 °C (tahmin, kalibre edilecek)
TEMP_WARN_H EQU 255 - OVERTEMP_WARN_RAW
TEMP_CRIT_H EQU 255 - OVERTEMP_CRIT_RAW
#endif
TEMP_EXIT_H EQU TEMP_WARN_H - TEMP_HYST ; uyarı/kritikten normale dönüş eşiği
TEMP_NORMAL EQU 0           ; temp_state değerleri
TEMP_UYARI  EQU 1
TEMP_KRITIK EQU 2

PWM_PR2     EQU 0xFF        ; PWM periyodu: 256 x 0,25 µs x 1 = 64 µs
PWM_MAX     EQU 204         ; en yüksek hız (%80), 6 V motor için sınır
SPEED_WARN_MAX EQU PWM_MAX / 2 ; sıcaklık uyarısında hız sınırı (102)
RAMP_STEP   EQU 4           ; her 10 ms'de hız değişimi (0->204: 510 ms)
DIR_WAIT_TICKS EQU 20       ; yön değişiminde durunca bekleme: 20 x 10 ms

YON_DUR     EQU 0x00        ; IN1=0, IN2=0 (serbest)
YON_ILERI   EQU 0x01        ; IN1=1, IN2=0
YON_GERI    EQU 0x02        ; IN1=0, IN2=1
YON_FREN    EQU 0x03        ; IN1=1, IN2=1 (acil stop için)
YON_MASK    EQU 0x03        ; PORTD<1:0>

DURUM_CALISIYOR  EQU 0      ; normal çalışma, hız hedefe rampayla gider
DURUM_YAVASLIYOR EQU 1      ; yön değişimi: hız 0'a iniyor
DURUM_BEKLIYOR   EQU 2      ; yön değişimi: motor durdu, 200 ms bekleniyor
DURUM_HIZLANIYOR EQU 3      ; yön değişti: hız eski hedefe çıkıyor

ESTOP_BIT   EQU 0           ; RB0/INT = acil stop butonu (harici kesme)
ESTOP_HOLD_TICKS EQU 200    ; yerel kilit açma: 200 x 10 ms = 2 s basılı tut
BTN_BIT     EQU 1           ; RB1 = yön butonu
BTN_STABLE  EQU 3           ; 3 ardışık aynı okuma (30 ms) -> kabul

I2C_SSPADD  EQU 39          ; 16 MHz / (4 x 100 kHz) - 1 -> 100 kHz
I2C_TO_OUTER EQU 4          ; zaman aşımı: 4 x 256 tur (≈ 1,5-2 ms)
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
MPU_ACCEL_XOUT_H EQU 0x3B   ; ivme verisinin ilk baytı (X yüksek)
PWR_MGMT_1_VAL EQU 0x01     ; uyan, saat kaynağı X gyro PLL
CONFIG_VAL  EQU 0x03        ; DLPF ~44 Hz
ACCEL_CONFIG_VAL EQU 0x08   ; AFS_SEL = 1 -> ±4 g (8192 LSB/g)
ACCEL_BYTES EQU 6           ; X_H, X_L, Y_H, Y_L, Z_H, Z_L

; --- Protokol (bkz. bölüm 3k ve README.md bölüm 4) -------------------------------
PKT_MAX     EQU 16          ; '$' ile '*' arası en fazla 16 karakter
P_BEKLE     EQU 0           ; ayrıştırıcı: '$' bekleniyor
P_GOVDE     EQU 1           ; ayrıştırıcı: '*'e kadar gövde toplanıyor
P_CS1       EQU 2           ; ayrıştırıcı: sağlamanın 1. hex hanesi
P_CS2       EQU 3           ; ayrıştırıcı: sağlamanın 2. hex hanesi
NAK_SAGLAMA EQU 1           ; $N kodları: sağlama hatalı
NAK_BILINMEYEN EQU 2        ;             bilinmeyen komut tipi
NAK_KILITLI EQU 3           ;             acil stop kilidi varken hareket
NAK_BICIM   EQU 4           ;             biçim hatası (uzunluk, alan, aralık,
                            ;             yarım kalmış paket)
LEN_V       EQU 22          ; $V,xxxx,yyyy,zzzz*CC\r\n
LEN_T       EQU 23          ; $T,ttt,hhh,D,ss,ff*CC\r\n
LEN_E       EQU 19          ; $E,aa,bb,cc,dd*CC\r\n
LEN_I       EQU 23          ; $I,MOTOR TEST v0.3*CC\r\n
LEN_KN      EQU 9           ; $K,S*CC\r\n  /  $N,1*CC\r\n
LINK_TIMEOUT EQU 100        ; 100 tick = 1 s geçerli paket gelmezse kopuk
TICKS_1S    EQU 100         ; $E periyodu
E_PHASE     EQU 55          ; ilk $E tick 55'te: $T tick'lerinden (10'un
                            ; katları) uzak, aynı tick'te tampon dolmasın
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

; LED pinleri (hepsi PORTD; EEE devresi). Hepsi led_update'te her 10 ms
; baştan hesaplanır ve portd_shadow + portd_commit ile yazılır (bölüm 13e).
HB_BIT      EQU 2           ; RD2: "sistem çalışıyor" kalp atışı (1 Hz, her durumda)
RED_BIT     EQU 3           ; RD3: kırmızı (acil stop / aşırı sıcaklık / bağlantı)
YEL_BIT     EQU 4           ; RD4: sarı (herhangi bir uyarı)
GRN_BIT     EQU 5           ; RD5: yeşil (normal çalışma)
LED_ALL_MASK EQU (1 << HB_BIT) | (1 << RED_BIT) | (1 << YEL_BIT) | (1 << GRN_BIT)
LED_FAST_TICKS EQU 25       ; hızlı yanıp sönme periyodu 25 x 10 ms = 4 Hz
LED_FAST_ON EQU 13          ; bunun 13 tick'i yanık (130 ms / 120 ms)

;------------------------------------------------------------------------------
; 4) ORTAK RAM (0x70-0x7F) - KESME BAĞLAM KAYIT DEĞİŞKENLERİ
;
;    NEDEN ORTAK RAM?
;    Kesme, ana program HERHANGİ bir bank seçiliyken gelebilir (RP1:RP0 o an
;    0, 1, 2 veya 3 olabilir). Kesme girişinde ilk iş W'yi kaydetmektir; ama
;    bu noktada bank seçmek için BANKSEL kullanamayız, çünkü BANKSEL STATUS'u
;    değiştirir ve STATUS'u henüz kaydetmedik. Yani W'yi "o an hangi bank
;    seçiliyse" oraya yazmak zorundayız.
;    PIC16F877A'da 0x70-0x7F arası 16 bayt, dört bankın hepsinde aynı fiziksel
;    RAM'e karşılık gelir (0xF0, 0x170, 0x1F0 bu bölgenin aynasıdır).
;    Bu yüzden 'movwf w_save' hangi bank seçili olursa olsun AYNI baytı yazar,
;    ve çıkışta yine hangi bank seçili olursa olsun aynı bayttan okunur.
;    Eğer w_save Bank 0'da (ör. 0x20) olsaydı, kesme Bank 1 seçiliyken
;    geldiğinde W yanlışlıkla 0xA0 adresine yazılır, o adresteki veri bozulur
;    ve çıkışta W yanlış yerden geri yüklenirdi.
;
;    Kaydedilenler:
;      W       : kesme kodu W'yi kullanıyor
;      STATUS  : Z/C bayrakları ve bank seçim bitleri (RP0, RP1, IRP)
;      PCLATH  : kesme kodu GOTO için PCLATH'i değiştiriyor; ana program
;                tam o sırada bir sayfa geçişi hazırlıyor olabilir
;      FSR     : hem kesme (tampona yazma) hem ana program (tampondan okuma)
;                dolaylı adreslemede FSR'yi kullanıyor
;------------------------------------------------------------------------------
    PSECT udata_shr
w_save:      DS 1           ; W yedeği
status_save: DS 1           ; STATUS yedeği (nibble'ları yer değiştirmiş)
pclath_save: DS 1           ; PCLATH yedeği
fsr_save:    DS 1           ; FSR yedeği
; Acil stop kesme bayrağı ortak RAM'de: kesme ve ana döngünün kritik
; bölgeleri (bölüm 13c) ona bank seçmeden, tek komutla bakabilsin.
estop_irq:   DS 1           ; bit0 = 1: RB0 kesmesi freni uyguladı, ana döngü
                            ; kilidi henüz kurmadı (estop_service kurar)
; I2C zaman aşımı sayaçları da ortak RAM'de: bekleme döngüsü SSPIF'i (Bank 0)
; yoklarken sayaçlara bank değiştirmeden erişebilsin diye (döngü kısa ve
; çevrim sayısı sabit kalır).
i2c_to_l:    DS 1           ; zaman aşımı iç sayacı
i2c_to_h:    DS 1           ; zaman aşımı dış sayacı
i2c_mask:    DS 1           ; beklenen SSPCON2 bitinin maskesi

;------------------------------------------------------------------------------
; 5) BANK 0 DEĞİŞKENLERİ
;
;    Halka tampon:
;      rx_head : kesmenin bir sonraki baytı YAZACAĞI indeks (sadece kesme)
;      rx_tail : ana programın bir sonraki baytı OKUYACAĞI indeks (sadece ana
;                program). Her indeksi tek taraf değiştirdiği ve 1 bayt olduğu
;                için kesmeyi kapatmadan güvenle paylaşılır.
;      head == tail -> boş,  (head + 1) & 31 == tail -> dolu
;      Tampon 32 bayt ve Bank 1'de (bölüm 5b). Neden 32: ayrıştırıcı ana
;      döngünün her turunda 1 bayt işler. Ana döngü en uzun ~2,5 ms meşgul
;      kalabilir (sensörsüz I2C denemesi = zaman aşımı); bu sürede 38400
;      baud'da ~10 bayt gelir. 32 bayt bu payı ve PC'nin art arda gönderdiği
;      2-3 komutu (her biri ~11 bayt) rahatça karşılar.
;
;    Zamanlayıcı:
;      tick_count : kesme her 10 ms'de 1 artırır (sadece kesme yazar)
;      tick_done  : ana döngünün işlediği tick sayısı (sadece ana program)
;      tick_count != tick_done ise işlenmemiş bir 10 ms dilimi var demektir.
;      Ana döngü bir an yavaş kalsa bile (ör. UART'a yazarken) tick kaybolmaz;
;      fark kapanana kadar her turda bir tick işlenir.
;------------------------------------------------------------------------------
    PSECT udata_bank0
rx_head:     DS 1           ; yazma indeksi (kesme)
rx_tail:     DS 1           ; okuma indeksi (ana program)
isr_byte:    DS 1           ; kesmede alınan baytın geçici kopyası
main_byte:   DS 1           ; ana programda geçici bayt
err_oerr:    DS 1           ; OERR (donanım taşması) sayacı
err_ferr:    DS 1           ; FERR (çerçeve hatası) sayacı
err_ovf:     DS 1           ; halka tampon doluyken düşürülen bayt sayacı
rx_total_l:  DS 1           ; alınan geçerli bayt sayısı (16 bit, teşhis)
rx_total_h:  DS 1
msg_idx:     DS 1           ; açılış mesajı karakter indeksi
tick_count:  DS 1           ; 10 ms tick sayacı (kesme artırır)
tick_done:   DS 1           ; işlenen tick sayısı (ana döngü artırır)
cnt_100ms:   DS 1           ; 100 ms bölücü (10'dan geri sayar)
cnt_500ms:   DS 1           ; 500 ms bölücü (5'ten geri sayar)
portd_shadow: DS 1          ; PORTD gölge yazmacı
adc_value:   DS 1           ; son ADC okuması (ADRESH, 0-255, ham değer)
adc_wait:    DS 1           ; ADC hazırlık beklemesi sayacı
dec_tmp:     DS 1           ; ondalığa çevirme: kalan değer
dec_hund:    DS 1           ; ondalığa çevirme: yüzler basamağı
dec_tens:    DS 1           ; ondalığa çevirme: onlar basamağı
hedef_hiz:   DS 1           ; istenen hız (0..PWM_MAX), komutla değişir
anlik_hiz:   DS 1           ; o anki hız (CCPR1L'ye yazılan), rampayla değişir
ramp_hedef:  DS 1           ; rampanın bu tick'teki hedefi (hedef_hiz veya 0)
yon_aktif:   DS 1           ; PORTD<1:0>'a uygulanmış yön deseni
yon_istek:   DS 1           ; istenen yön deseni (komut / buton)
motor_durum: DS 1           ; yön değişimi durum makinesi (DURUM_*)
bekle_sayac: DS 1           ; DURUM_BEKLIYOR'da kalan tick sayısı
btn_last:    DS 1           ; yön butonu: son ham okuma (0/1)
btn_cnt:     DS 1           ; yön butonu: aynı okumanın ardışık sayısı
btn_state:   DS 1           ; yön butonu: kabul edilmiş (süzülmüş) durum
cmd_tmp:     DS 1           ; buton / I2C hata işleme geçici değeri
sensor_ok:   DS 1           ; 1 = MPU6050 çalışıyor, 0 = yok / hata
i2c_err:     DS 1           ; I2C hata sayacı (zaman aşımı/NACK, 255'te durur)
i2c_recover: DS 1           ; hat kurtarma (9 saat darbesi) sayacı, teşhis
i2c_last:    DS 1           ; son I2C hata kodu (1 zaman aşımı, 2 NACK,
                            ; 3 yanlış kimlik, 4 çarpışma), teşhis
i2c_retry:   DS 1           ; yeniden deneme geri sayacı (tick)
i2c_ack:     DS 1           ; i2c_read: 0 = ACK gönder, 1 = NACK gönder
i2c_data:    DS 1           ; i2c_read: okunan bayt
i2c_reg:     DS 1           ; mpu_*: yazmaç adresi
i2c_val:     DS 1           ; mpu_write_reg: yazılacak değer
i2c_cnt:     DS 1           ; okunacak bayt sayısı / döngü sayacı
i2c_buf:     DS ACCEL_BYTES ; burst okuma ara tamponu
accel_x_h:   DS 1           ; ivme X (16 bit işaretli, yüksek bayt)
accel_x_l:   DS 1
accel_y_h:   DS 1           ; ivme Y
accel_y_l:   DS 1
accel_z_h:   DS 1           ; ivme Z
accel_z_l:   DS 1
; --- TX tamponu ve paket oluşturma ---
tx_head:     DS 1           ; TX yazma indeksi (sadece ana program)
tx_tail:     DS 1           ; TX okuma indeksi (sadece kesme)
tx_byte:     DS 1           ; tx_putc geçici
tx_drop:     DS 1           ; yer olmadığı için atlanan paket sayısı (255'te durur)
txdrop_flag: DS 1           ; 1 = son $T'den beri paket atlandı ($T bit4)
pkt_need:    DS 1           ; oluşturulan paketin toplam uzunluğu
pkt_free:    DS 1           ; TX tamponundaki boş yer
pkt_skip:    DS 1           ; 1 = bu paket atlanıyor (yer yoktu)
pkt_cs:      DS 1           ; gönderilen paketin sağlaması (XOR)
pkt_hexv:    DS 1           ; pkt_hex2 geçici
t_flags:     DS 1           ; $T bayrak alanı (gönderim anında hesaplanır)
; --- Bağlantı bekçisi, acil stop, teşhis ---
link_cnt:    DS 1           ; son geçerli paketten beri geçen tick
link_lost:   DS 1           ; 1 = bağlantı koptu
estop:       DS 1           ; 1 = acil stop kilidi ($X veya RB0), $R veya
                            ; yerel uzun basışla açılır
err_cs:      DS 1           ; sağlama hatası sayacı (255'te durur)
cnt_1s:      DS 1           ; $E bölücü
tick_lag:    DS 1           ; tick_count - tick_done (o an)
tick_lag_max: DS 1          ; teşhis: görülen en büyük gecikme (1 olmalı)
resp_val:    DS 1           ; $K / $N yanıtının alanı
temp_state:  DS 1           ; TEMP_NORMAL / TEMP_UYARI / TEMP_KRITIK
temp_avg:    DS 1           ; son 4 ADC ölçümünün ortalaması ($T ttt)
temp_hot:    DS 1           ; "büyük = sıcak" ölçeğinde ortalama (bkz. 3e)
led_new:     DS 1           ; led_update: hesaplanan LED bitleri

;------------------------------------------------------------------------------
; 5b) BANK 1 DEĞİŞKENLERİ
;    Halka tampon Bank 0'a sığmadığı için (Bank 0'da 80 bayt GPR var) Bank 1'e
;    alındı. Tampona sadece FSR/INDF ile erişilir: FSR 8 bit olduğu için
;    IRP = 0 iken 0x00-0xFF, yani Bank 0 ve Bank 1 doğrudan adreslenir;
;    BANKSEL gerekmez. (Kesme girişinde ve parser_service'te IRP = 0 yapılır.)
;------------------------------------------------------------------------------
    PSECT udata_bank1
rx_buf:      DS RXBUF_SIZE  ; 32 baytlık RX halka tamponu (0xA0-0xBF)
pkt_buf:     DS PKT_MAX     ; gelen paketin gövdesi ('$' ile '*' arası)
; Ayrıştırıcının değişkenleri de Bank 1'de (Bank 0'da yer kalmadı); ayrıştırıcı
; kodu çoğunlukla bu bankta çalışır.
p_state:     DS 1           ; ayrıştırıcı durumu (P_*)
p_len:       DS 1           ; toplanan gövde uzunluğu
p_cs:        DS 1           ; gövdenin hesaplanan XOR'u
p_rxcs:      DS 1           ; pakette gelen sağlama
p_byte:      DS 1           ; işlenen bayt
p_tmp:       DS 1           ; geçici
p_val:       DS 1           ; $S değeri

;------------------------------------------------------------------------------
; 5c) BANK 2 DEĞİŞKENLERİ
;    TX tamponu 64 bayt; Bank 0 ve 1'de bu kadar yer yok, Bank 2 tamamen boş.
;    Erişim yine sadece FSR/INDF ile: Bank 2/3'e dolaylı erişim için IRP = 1
;    yapılır (FSR'nin 8 biti + IRP = 9 bit adres). Bank 2'nin GPR'si 0x110'dan
;    başlar; FSR = low(tx_buf) + indeks, IRP = 1 -> 0x110 + indeks.
;------------------------------------------------------------------------------
    PSECT udata_bank2
tx_buf:      DS TXBUF_SIZE  ; 64 baytlık TX halka tamponu (0x110-0x14F)
; Bank 0 doldu; sıcaklık, LED ve acil stop butonu değişkenleri buraya
; (BANKSEL ile doğrudan erişim).
temp_b0:     DS 1           ; son 4 ADC ölçümü (b0 en yeni)
temp_b1:     DS 1
temp_b2:     DS 1
temp_b3:     DS 1
temp_sum_h:  DS 1           ; 4 ölçüm toplamının yüksek baytı (en fazla 1020)
led_slow:    DS 1           ; yavaş yanıp sönme fazı (500 ms'de bir döner)
led_fcnt:    DS 1           ; hızlı yanıp sönme sayacı (25..1)
es_last:     DS 1           ; acil stop butonu: son ham okuma
es_cnt:      DS 1           ; acil stop butonu: aynı okumanın ardışık sayısı
es_state:    DS 1           ; acil stop butonu: süzülmüş durum (1 = basılı)
es_armed:    DS 1           ; 1 = kilitten sonra buton bırakıldı (uzun basış
                            ;     artık kilidi açabilir)
es_hold:     DS 1           ; uzun basış süresi (tick)
es_block:    DS 1           ; 1 = yerel açmadan sonra INTE kapalı, buton
                            ;     bırakılınca tekrar açılacak

;------------------------------------------------------------------------------
; 6) RESET VEKTÖRÜ (adres 0x0000)
;    Linker'da -presetVec=0h ile 0x0000'a sabitlenir. 0x0004'te kesme
;    vektörü olduğundan burada yer azdır; doğrudan ana programa atlıyoruz.
;------------------------------------------------------------------------------
    PSECT resetVec, class=CODE, delta=2
resetVec:
    PAGESEL main
    goto    main

;------------------------------------------------------------------------------
; 7) KESME SERVİS RUTİNİ (adres 0x0004)
;    Linker'da -pintVec=4h ile 0x0004'e sabitlenir. PIC16'da tek kesme vektörü
;    vardır; hangi kaynağın kestiğini bayraklara bakarak buluruz.
;
;  7a) BAĞLAM KAYDI (sıra önemli!)
;    - movwf w_save : W'yi ortak RAM'e yaz (bank fark etmez, bkz. bölüm 4).
;    - swapf STATUS,w : STATUS'u W'ye al. MOVF yerine SWAPF kullanıyoruz,
;      çünkü MOVF Z bayrağını değiştirir; SWAPF hiçbir bayrağı etkilemez.
;    - PCLATH ve FSR'yi kaydet. (STATUS, PCLATH, FSR tüm banklarda aynı
;      adreste göründüğü için bunlara erişmek için bank seçmek gerekmez.)
;    - Kendi kodumuz için PCLATH'i bu sayfaya, IRP'yi 0'a (Bank 0/1) ayarla.
;------------------------------------------------------------------------------
    PSECT intVec, class=CODE, delta=2
intVec:
    movwf   w_save              ; W -> ortak RAM
    swapf   STATUS, w           ; STATUS'un nibble'ları yer değiştirmiş hali -> W
    movwf   status_save         ; (bayraklar bozulmadan saklandı)
    movf    PCLATH, w
    movwf   pclath_save
    movf    FSR, w
    movwf   fsr_save
    PAGESEL isr_poll            ; kesme içindeki GOTO'lar için PCLATH
    bcf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 0/1

;------------------------------------------------------------------------------
;    KESME KAYNAĞI SEÇİMİ
;    Dört kaynak var: Timer1 taşması (TMR1IF), RB0/INT acil stop butonu
;    (INTF), USART alımı (RCIF) ve USART gönderimi (TXIF). Öncelik sırası:
;      1) Timer1  : zamana en duyarlı olan (10 ms saati kaymasın). Kodu çok
;                   kısa (~20 çevrim = 5 µs); acil stopu en fazla bu kadar
;                   geciktirir. Önüne başka kontrol koymak Timer1'in
;                   girişten durdurmaya kadarki çevrim sayısını değiştirip
;                   ölçülerek ayarlanmış telafiyi (7b) bozardı.
;      2) INT     : acil stop. Motor için 5 µs önemsiz (mekanik zaman
;                   sabiti ms mertebesinde), ama UART'tan önce gelir.
;      3) RX      : donanım FIFO'su sadece 2 bayt; geç kalınırsa OERR olur.
;      4) TX      : gecikirse sadece hat bir an boş kalır, veri kaybolmaz.
;    Her işten sonra tekrar buraya dönülür; hiçbir bayrak kalmayınca çıkılır.
;    Böylece aynı anda bekleyen RX ve TX işleri tek kesme girişinde sırayla
;    yapılır (bağlam bir kez kaydedilip bir kez geri yüklenir).
;
;    TXIF NEDEN TXIE İLE BİRLİKTE KONTROL EDİLİYOR?
;    TXIF, TXREG boş olduğu SÜRECE 1'dir (gönderilecek bir şey olmasa da).
;    TMR1IE ve RCIE hep açık olduğu için onların IE bitine bakmaya gerek yok;
;    ama TXIE sadece TX tamponunda veri varken açıktır. TXIE kapalıyken
;    TXIF = 1'e bakıp gönderim koduna girersek boş tampondan okumaya çalışır,
;    ayrıca bu kontrol olmadan rutin sonsuz döngüye girerdi.
;------------------------------------------------------------------------------
;    INTF NEDEN INTE İLE BİRLİKTE KONTROL EDİLİYOR?
;    INTF, INTE kapalıyken de kenarla kurulur. Yerel kilit açmadan sonra INTE
;    bilerek kapatılır (bölüm 13c); o sırada gelen zıplamalar acil stop
;    sayılmamalı.
isr_poll:
    BANKSEL PIR1                ; Bank 0
    btfsc   PIR1, PIR1_TMR1IF_POSN
    goto    isr_tmr1
    btfss   INTCON, INTCON_INTE_POSN    ; (INTCON tüm banklarda görünür)
    goto    isr_poll_rx
    btfsc   INTCON, INTCON_INTF_POSN
    goto    isr_int             ; acil stop butonu basıldı
isr_poll_rx:
    btfsc   PIR1, PIR1_RCIF_POSN
    goto    isr_rx
    btfss   PIR1, PIR1_TXIF_POSN
    goto    isr_exit            ; TXREG dolu: gönderilecek yer yok
    BANKSEL PIE1                ; Bank 1
    btfsc   PIE1, PIE1_TXIE_POSN
    goto    isr_tx              ; TXREG boş VE tamponda veri var
    goto    isr_exit

;------------------------------------------------------------------------------
;  7b) TIMER1 KESMESİ (her 10 ms)
;
;    YENİDEN YÜKLEME NEDEN "EKLEME" İLE YAPILIYOR?
;    Timer1 0xFFFF -> 0x0000 olduğunda TMR1IF kurulur, ama kesme koduna
;    gelinceye kadar zaman geçer: kesmeye giriş gecikmesi (3-4 çevrim),
;    bağlam kaydı ve o an başka bir kesme işleniyorsa (ör. UART baytı) onun
;    süresi. Bu sürede Timer1 saymaya devam eder; TMR1 artık 0 değil, ör. 5'tir.
;    Eğer 'TMR1 = 0x63C0' diye ÜZERİNE YAZSAYDIK, bu 5 sayım her periyotta
;    kaybolurdu ve saat sürekli geri kalırdı (kayma birikir).
;    TMR1'e 0x63C0 EKLERSEK: TMR1 = 5 + 0x63C0 olur; yani taşmadan beri geçen
;    süre otomatik olarak hesaba katılır ve bir sonraki taşma, gecikme ne
;    olursa olsun, öncekinden tam 40.000 sayım sonra gelir. Gecikme değişken
;    olsa bile birikmez.
;
;    NEDEN KISA SÜRE DURDURUYORUZ?
;    16 bitlik toplama iki adımda (önce TMR1L, sonra TMR1H) yapılır. Sayaç
;    çalışırken TMR1L tam bu iki adımın arasında taşarsa TMR1H'ye giden elde
;    kaybolur veya iki kez eklenir ve periyot 256 sayım (64 µs) bozulur.
;    Zamanlayıcıyı toplama süresince durdurmak bu yarışı önler.
;
;    DURDURMA TELAFİSİ (T1_STOP_CORR):
;    Durdurulduğu sürede (BCF TMR1ON ile BSF TMR1ON arası) Timer1 saymaz.
;    Ön bölücü 1:1 olduğu için 1 çevrim = 1 sayım: bu süre sabit sayıda
;    sayım olarak eklenen değere konur. Ölçülen kayıp T1_STOP_CORR sayımdır.
;    (Eskiden 1:8 ön bölücüde TMR1 yazımı ön bölücüdeki 0-7 çevrimi de
;    siliyordu ve bu kayıp kesme gecikmesine bağlıydı; 1:1'de bu kayıp yok,
;    bkz. 3b.) Simülatörde ölçülen periyot: tam 40.000 çevrim = 10,000 ms,
;    UART yükü ve acil stop kritik bölgeleri varken de
;    (test_timer_adc.sh 300 periyot boyunca kontrol eder).
;------------------------------------------------------------------------------
isr_tmr1:
    BANKSEL T1CON               ; Bank 0 (T1CON, TMR1L, TMR1H aynı bankta)
    bcf     T1CON, T1CON_TMR1ON_POSN    ; Timer1'i durdur
    movlw   low(T1_ADD)
    addwf   TMR1L, f            ; TMR1L += düşük bayt
    btfsc   STATUS, STATUS_C_POSN
    incf    TMR1H, f            ; elde varsa TMR1H'ye aktar
    movlw   high(T1_ADD)
    addwf   TMR1H, f            ; TMR1H += yüksek bayt
    bsf     T1CON, T1CON_TMR1ON_POSN    ; Timer1'i tekrar çalıştır

    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_TMR1IF_POSN      ; bayrağı kaldır
    BANKSEL tick_count          ; Bank 0
    incf    tick_count, f       ; ana döngüye "10 ms geçti" bilgisi
    goto    isr_poll

;------------------------------------------------------------------------------
;  7b2) ACİL STOP KESMESİ (RB0/INT, yükselen kenar)
;    Kesme SADECE motoru hemen durduran iki şeyi yapar:
;      1) IN1 = IN2 = 1 (fren deseni). IN1 = IN2 iken L298N motoru hiçbir
;         yönde SÜRMEZ; PWM o an 1 ise motor uçları kısa devre (fren), 0 ise
;         serbest. Bu yüzden ilk yazılan budur.
;      2) CCPR1L = 0: PWM görev döngüsü 0 (en geç bir PWM periyodu, 64 µs
;         sonra ENA = 0 olur; CCPR1L yeni değeri periyot başında alır).
;    Gerisi (kilit, hedef hızı sıfırlama, durum makinesi, ENA = 1 ile tam
;    fren) ana döngüde estop_service -> estop_enter ile yapılır; ana döngü
;    her turda (bir paket baytı ya da bir görev dilimi kadar sürede) bakar.
;    Kesmede uzun iş yapmamak hem kesme süresini kısa tutar (UART baytları
;    ve Timer1 gecikmez) hem de kilit mantığının tek bir yerde olmasını sağlar.
;
;    Yön pinleri gölge yazmaç üzerinden yazılır (gölgeye OR, sonra PORTD'ye
;    tek MOVWF). Bu, ana döngünün de gölgeyi kullanmasıyla bir YARIŞ DURUMU
;    yaratır; analizi ve çözümü bölüm 13c'de.
;
;    BASILI TUTMA / ZIPLAMA: Kesme sadece YÜKSELEN kenarda gelir (INTEDG = 1);
;    basılı tutmak yeni kenar üretmez. Zıplama birkaç kenar üretir; her kesme
;    aynı şeyi yapar (fren desenini yazar, CCPR1L = 0, bayrak = 1), yani tekrar
;    gelmesi zararsızdır (idempotent). Bırakmadaki zıplama da kilit zaten
;    kurulu olduğu için bir şey değiştirmez. Tek tehlikeli durum yerel kilit
;    açmadan sonraki bırakmadır: o zaman INTE kapatılır (bölüm 13c).
;------------------------------------------------------------------------------
isr_int:
    BANKSEL portd_shadow        ; Bank 0
    movlw   YON_FREN
    iorwf   portd_shadow, f     ; gölgede IN1 = IN2 = 1 (LED bitleri korunur)
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD               ; 1) fren deseni pinlerde
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L              ; 2) görev döngüsü 0
    bsf     estop_irq, 0        ; 3) ana döngüye haber (ortak RAM)
    bcf     INTCON, INTCON_INTF_POSN    ; bayrağı kaldır
    goto    isr_poll

;------------------------------------------------------------------------------
;  7c) USART ALIM KESMESİ (RCIF)
;    RCIF = 1 ise RCREG'de okunmamış bayt var. USART'ın 2 baytlık donanım
;    FIFO'su olduğu için isr_poll'e dönülür; RCIF sıfırlanana kadar okunur.
;    Hata kontrolü RCREG okunmadan ÖNCE yapılır: FERR, FIFO'nun en üstündeki
;    (okunacak) bayta aittir ve RCREG okununca bir sonrakine geçer.
;------------------------------------------------------------------------------
isr_rx:
    BANKSEL RCSTA               ; Bank 0
    btfsc   RCSTA, RCSTA_OERR_POSN
    goto    isr_oerr            ; taşma hatası
    btfsc   RCSTA, RCSTA_FERR_POSN
    goto    isr_ferr            ; çerçeve hatası

    ; --- Geçerli bayt: RCREG'i oku (okumak RCIF'i otomatik temizler) ------
isr_rx_byte:
    BANKSEL RCREG               ; Bank 0
    movf    RCREG, w
    BANKSEL isr_byte            ; Bank 0
    movwf   isr_byte
    incf    rx_total_l, f       ; teşhis: alınan bayt sayısı (16 bit)
    btfsc   STATUS, STATUS_Z_POSN
    incf    rx_total_h, f

    ; --- Tampon dolu mu? (head + 1) & MASK == tail ise dolu ---------------
    incf    rx_head, w
    andlw   RXBUF_MASK
    xorwf   rx_tail, w          ; W = sonraki_head XOR tail, eşitse Z = 1
    btfsc   STATUS, STATUS_Z_POSN
    goto    isr_buf_full

    ; --- rx_buf[head] = bayt  (FSR ile dolaylı adresleme) ----------------
    movf    rx_head, w
    addlw   low(rx_buf)         ; W = &rx_buf[head] (Bank 1, IRP = 0)
    movwf   FSR
    movf    isr_byte, w
    movwf   INDF                ; bayt tampona yazıldı

    ; --- head = (head + 1) & MASK ----------------------------------------
    incf    rx_head, w
    andlw   RXBUF_MASK
    movwf   rx_head
    goto    isr_poll            ; başka bekleyen kesme var mı?

isr_buf_full:
    ; Tampon dolu: bayt düşürülür ve sayılır (ana program yetişemiyor demek).
    ; Hata sayaçları 255'te durur: taşıp 0'a dönerse "hata yok" gibi görünürdü.
    BANKSEL err_ovf             ; Bank 0
    incfsz  err_ovf, w          ; W = sayaç + 1; 255 + 1 = 0 ise yazma
    movwf   err_ovf
    goto    isr_poll

;------------------------------------------------------------------------------
;  7d) OERR - TAŞMA HATASI
;    FIFO (2 bayt) doluyken üçüncü bayt da gelirse OERR = 1 olur ve alıcı
;    DURUR: OERR temizlenene kadar yeni bayt alınmaz. OERR yazılımla
;    temizlenemez; datasheet'e göre CREN'i kapatıp açmak gerekir.
;    Alıcı kapalıyken FIFO'daki 2 bayt da okunup atılır: akışta zaten bir
;    bayt kaybolduğu için bu baytlar artık anlamlı bir mesajın parçası
;    değildir. Ayrıca FIFO boşalınca RCIF = 0 olur; böylece OERR herhangi
;    bir sebeple temizlenmese bile kesme rutini sonsuz döngüye girmez.
;------------------------------------------------------------------------------
isr_oerr:
    BANKSEL err_oerr            ; Bank 0
    incfsz  err_oerr, w         ; 255'te durur
    movwf   err_oerr
    BANKSEL RCSTA               ; Bank 0
    bcf     RCSTA, RCSTA_CREN_POSN  ; alıcıyı kapat -> OERR temizlenir
    BANKSEL RCREG               ; Bank 0
    movf    RCREG, w            ; FIFO'yu boşalt (1. bayt)
    movf    RCREG, w            ; FIFO'yu boşalt (2. bayt) -> RCIF = 0
    BANKSEL RCSTA               ; Bank 0
    bsf     RCSTA, RCSTA_CREN_POSN  ; alıcıyı yeniden aç
    goto    isr_poll

;------------------------------------------------------------------------------
;  7e) FERR - ÇERÇEVE HATASI
;    Stop biti 0 okunduysa (yanlış baud, hat gürültüsü, BREAK) FERR = 1 olur.
;    Hatalı bayt RCREG okunarak atılır; okuma FERR'i bir sonraki bayta göre
;    günceller. Alıcı çalışmaya devam eder, sıfırlama gerekmez.
;------------------------------------------------------------------------------
isr_ferr:
    BANKSEL err_ferr            ; Bank 0
    incfsz  err_ferr, w         ; 255'te durur
    movwf   err_ferr
    BANKSEL RCREG               ; Bank 0
    movf    RCREG, w            ; hatalı baytı oku ve at
    goto    isr_poll

;------------------------------------------------------------------------------
;  7f) USART GÖNDERİM KESMESİ (TXIF ve TXIE)
;    TX tamponundan bir baytı TXREG'e aktarır. Tampon boşsa TXIE kapatılır;
;    ana program tampona yeni bayt koyunca TXIE'yi tekrar açar (bölüm 19).
;    TXREG'e yazılan bayt hemen gönderim yazmacına (TSR) geçer ve TXREG yine
;    boşalır: isr_poll'e dönülünce TXIF hâlâ 1'dir ve ikinci bir bayt da
;    yüklenir. Böylece hat hiç boş kalmaz, her kesmede ~2 bayt aktarılır.
;
;    tx_tail'i sadece kesme, tx_head'i sadece ana program değiştirir; ikisi
;    de tek bayt olduğu için kesmeyi kapatmadan güvenle paylaşılır (RX
;    tamponundaki düzenin aynısı, yönü ters).
;
;    BAĞLAM: Bu kod FSR'yi ve STATUS'taki IRP bitini değiştirir (tampon
;    Bank 2'de, IRP = 1). Ana program o an FSR ile başka bir tampona
;    (RX tamponu, I2C tamponu) erişiyor olabilir; FSR giriş/çıkışta
;    saklanıp geri yüklendiği, IRP de STATUS'un içinde olduğu için ana
;    program hiçbir şey fark etmez. Diğer kesme dalları IRP = 0 bekler; bu
;    yüzden dönmeden önce IRP tekrar 0 yapılır.
;------------------------------------------------------------------------------
isr_tx:
    BANKSEL tx_head             ; Bank 0
    movf    tx_tail, w
    xorwf   tx_head, w          ; head == tail -> tampon boş
    btfsc   STATUS, STATUS_Z_POSN
    goto    isr_tx_empty

    movf    tx_tail, w
    addlw   low(tx_buf)         ; FSR = &tx_buf[tail] (Bank 2)
    movwf   FSR
    bsf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 2/3
    movf    INDF, w
    bcf     STATUS, STATUS_IRP_POSN ; diğer dallar için tekrar Bank 0/1
    BANKSEL TXREG               ; Bank 0
    movwf   TXREG               ; gönderim başlar, TXIF geçici olarak 0
    BANKSEL tx_tail             ; Bank 0
    incf    tx_tail, w
    andlw   TXBUF_MASK
    movwf   tx_tail
    goto    isr_poll

isr_tx_empty:
    BANKSEL PIE1                ; Bank 1
    bcf     PIE1, PIE1_TXIE_POSN    ; gönderilecek bir şey kalmadı
    goto    isr_poll

;------------------------------------------------------------------------------
;  7g) BAĞLAMI GERİ YÜKLE VE DÖN (kayıt sırasının tersi)
;    - FSR ve PCLATH'i geri yükle (MOVF Z'yi bozar ama STATUS birazdan
;      tamamen geri yükleneceği için sorun değil).
;    - swapf status_save,w : nibble'ları tekrar düzelterek STATUS'u geri
;      yükler; bu, ana programın bank seçimini (RP0/RP1) de geri getirir.
;    - W'yi SWAPF ile iki kez çevirerek yükle: MOVF kullansaydık Z bayrağı
;      değişirdi ve az önce geri yüklediğimiz STATUS bozulurdu.
;    - RETFIE: kesmeden dön ve GIE'yi tekrar 1 yap.
;------------------------------------------------------------------------------
isr_exit:
    movf    fsr_save, w
    movwf   FSR
    movf    pclath_save, w
    movwf   PCLATH
    swapf   status_save, w      ; STATUS'u orijinal haline çevir
    movwf   STATUS              ; STATUS (ve bank seçimi) geri yüklendi
    swapf   w_save, f           ; bayrakları etkilemeden...
    swapf   w_save, w           ; ...W geri yüklendi
    retfie

;------------------------------------------------------------------------------
; 8) ANA PROGRAM - BAŞLANGIÇ AYARLARI
;    Sıra: port -> motor (PWM, yön) -> butonlar -> USART -> ADC (+ sıcaklık
;          ortalaması) -> Timer1 -> kesmeleri aç -> açılış mesajı -> MPU6050.
;    Motor ayarları en başta: reset sonrası pinler giriş (yüksek empedans)
;    olduğundan L298N girişleri boşta kalır; yön pinlerini ve PWM'i hemen
;    0'a çekmek motorun kendiliğinden dönmesini önler.
;
;    PORTD GÖLGE YAZMACI (portd_shadow) - NEDEN?
;    PIC16F877A'da PORTD'yi OKUMAK çıkış latch'ini değil PİNLERİN o anki
;    gerçek seviyesini verir. BSF/BCF/XORWF gibi komutlar "oku-değiştir-yaz"
;    yapar: tüm portu okur, bir biti değiştirir, 8 bitin hepsini geri yazar.
;    Bir çıkış pini ağır yük (ör. motor sürücü girişi, kapasitif hat)
;    yüzünden henüz yükselmemişse 0 okunur ve bu 0 latch'e geri yazılır;
;    yani LED'i değiştirirken RD0/RD1 motor yön pinleri istemeden bozulabilir.
;    Çözüm: istenen port durumunu RAM'de (portd_shadow) tutmak, değişikliği
;    orada yapmak ve sonucu PORTD'ye tek bir MOVWF ile yazmak. PORTD hiç
;    okunmadığı için pin seviyeleri sonucu etkilemez.
;------------------------------------------------------------------------------
    PSECT mainCode, class=CODE, delta=2
main:
    ; --- PORTD: gölgeyi sıfırla, PORTD'ye yaz, RD0-RD5'i çıkış yap -------
    BANKSEL portd_shadow        ; Bank 0
    clrf    portd_shadow        ; LED sönük, IN1 = IN2 = 0 (motor serbest)
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD
    BANKSEL TRISD               ; Bank 1
    movlw   ~(LED_ALL_MASK | YON_MASK)
    andwf   TRISD, f            ; RD0-RD1 yön, RD2-RD5 LED'ler = çıkış;
                                ; RD6/RD7 kullanılmıyor, giriş kalır

    ; --- Görev sayaçları ---------------------------------------------------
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

    ; --- Bağlantı bekçisi ve acil stop: açılışta bağlantı "var" sayılır; ilk
    ;     1 s içinde PC'den geçerli paket gelmezse kopuk durumuna geçilir.
    clrf    link_cnt
    clrf    link_lost
    clrf    estop
    clrf    err_cs
    clrf    temp_state
    clrf    estop_irq           ; (ortak RAM)

    ; --- LED fazları ve acil stop butonu süzgeci (Bank 2) -----------------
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
    call    temp_init           ; ilk ölçümle ortalama tamponunu doldur
    PAGESEL timer1_init
    call    timer1_init

    ; --- Kesmeleri aç ------------------------------------------------------
    BANKSEL INTCON              ; (INTCON tüm banklarda görünür)
    bsf     INTCON, INTCON_PEIE_POSN ; çevresel kesmeler (USART, Timer1)
    bsf     INTCON, INTCON_GIE_POSN  ; genel kesme izni

    PAGESEL send_info
    call    send_info           ; $I,MOTOR TEST v0.3 (TX tamponuna)

    ; --- MPU6050'yi başlat. Sensör yoksa ~ms içinde vazgeçer, sensor_ok = 0
    ;     kalır ve 10 ms görevi 1 s'de bir yeniden dener.
    PAGESEL i2c_vars_init
    call    i2c_vars_init
    PAGESEL mpu_init
    call    mpu_init
    PAGESEL main_loop

;------------------------------------------------------------------------------
; 9) ANA DÖNGÜ - ZAMANLAYICI TABANLI GÖREV YAPISI
;    Döngü hiçbir yerde uzun süre beklemez:
;      0) Her turda estop_service: acil stop kesmesi geldiyse kilidi kur.
;      1) Her turda parser_service: RX tamponunda bayt varsa BİR baytı paket
;         ayrıştırıcısına ver (bayt başına iş kısa; döngü bir bayt süresinden,
;         260 µs, çok daha hızlı döner, yani tampon birikmez).
;      2) tick_count != tick_done ise yeni bir 10 ms dilimi gelmiş demektir:
;         tick_done'ı artır ve zamanı gelen görevleri çalıştır.
;    Sıra önemli: 100 ms'de önce ADC okunur, sonra aynı görev $T ile bu taze
;    değeri gönderir.
;
;    TICK GECİKMESİ (teşhis): yeni tick görüldüğü anda
;    tick_lag = tick_count - tick_done. Normalde 1'dir. 2 veya daha fazlaysa
;    ana döngü bir 10 ms dilimini zamanında işleyememiş demektir.
;    En büyüğü tick_lag_max'ta tutulur (test_protocol.sh 1 olduğunu doğrular).
;------------------------------------------------------------------------------
main_loop:
    PAGESEL estop_service
    call    estop_service       ; RB0 kesmesi geldiyse kilidi hemen kur
    PAGESEL parser_service
    call    parser_service
    PAGESEL main_loop

    ; --- Yeni tick var mı? -------------------------------------------------
    BANKSEL tick_count          ; Bank 0
    movf    tick_done, w
    subwf   tick_count, w       ; W = tick_count - tick_done
    btfsc   STATUS, STATUS_Z_POSN
    goto    main_loop           ; işlenecek tick yok
    movwf   tick_lag
    subwf   tick_lag_max, w     ; W = max - lag, C = 0 ise lag > max
    movf    tick_lag, w         ; (MOVF C'yi değiştirmez)
    btfss   STATUS, STATUS_C_POSN
    movwf   tick_lag_max        ; yeni en büyük gecikme
    incf    tick_done, f        ; bu tick'i işliyoruz

    ; --- Her 10 ms ---------------------------------------------------------
    PAGESEL task_10ms
    call    task_10ms
    PAGESEL main_loop

    ; --- Her 100 ms (10 tick'te bir) ---------------------------------------
    BANKSEL cnt_100ms           ; Bank 0 (görev bank değiştirmiş olabilir)
    decfsz  cnt_100ms, f
    goto    main_loop
    movlw   TICKS_100MS
    movwf   cnt_100ms
    PAGESEL task_100ms
    call    task_100ms
    PAGESEL main_loop

    ; --- Her 500 ms (5 x 100 ms'de bir) ------------------------------------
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
; 10) GÖREVLER
;------------------------------------------------------------------------------
; Her 10 ms: LED'ler, yön butonu, acil stop butonu (süzgeç, yerel açma),
; bağlantı bekçisi, motor durum makinesi + rampa, MPU6050 okuması (sensör
; yoksa 1 s'de bir yeniden deneme), $V paketi.
; LED'ler ilk iş yazılır: sensör denemesi gibi değişken süreli işlerden önce,
; böylece yanıp sönme aralıkları tick'e kilitli ve kaymasız kalır.
; $V okumadan hemen sonra gönderilir: ivme örnekleri PC'ye 10 ms arayla,
; düzenli gider. Her 100 tick'te bir (tick 55'ten başlayarak) $E gönderilir.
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

; Her 100 ms: ADC'den ham sıcaklık değerini oku, 4'lü ortalamayı ve aşırı
; sıcaklık durumunu güncelle, $T telemetrisini gönder.
task_100ms:
    PAGESEL adc_read
    call    adc_read
    PAGESEL temp_update
    call    temp_update
    PAGESEL send_t
    goto    send_t

;------------------------------------------------------------------------------
; Her 500 ms: yavaş yanıp sönme fazını çevir (1 Hz = 500 ms yanık / 500 ms
; sönük). LED'leri led_update (her 10 ms) bu faza göre yazar (bölüm 13e):
; RD2 kalp atışı her zaman, kırmızı RD3 yalnızca bağlantı koptuğunda.
;------------------------------------------------------------------------------
task_500ms:
    BANKSEL led_slow            ; Bank 2
    movlw   1
    xorwf   led_slow, f
    return

;------------------------------------------------------------------------------
; 11) MOTOR: PWM KURULUMU
;    Datasheet'teki PWM kurulum sırası:
;      1) PR2 ile periyodu ayarla (0xFF -> 64 µs, 15,625 kHz; hesap 3f)
;      2) CCPR1L ile görev döngüsünü ayarla (0 -> motor duruyor)
;      3) RC2/CCP1 pinini çıkış yap
;      4) T2CON: ön bölücü 1:1, Timer2'yi çalıştır
;      5) CCP1CON: PWM modu (CCP1M = 11xx), DC1B = 00 (alt 2 bit 0)
;    Yön pinleri DUR (IN1 = IN2 = 0) ile başlar.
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
    movwf   PR2                 ; 1) periyot
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L              ; 2) görev döngüsü %0
    BANKSEL TRISC               ; Bank 1
    bcf     TRISC, PWM_PIN      ; 3) RC2/CCP1 = çıkış
    BANKSEL T2CON               ; Bank 0
    movlw   (1 << T2CON_TMR2ON_POSN) ; 4) ön bölücü 1:1, son bölücü 1:1, açık
    movwf   T2CON
    BANKSEL CCP1CON             ; Bank 0
    movlw   0x0C                ; 5) CCP1M = 1100 (PWM), DC1B = 00
    movwf   CCP1CON
    return

;------------------------------------------------------------------------------
; 12) BUTONLAR: KURULUM VE ÖRNEKLEME
;
;    OPTION_REG.nRBPU = 1 -> PORTB dahili pull-up'ları KAPALI. NEDEN?
;    Butonlarda harici 10k pull-down var: bırakınca pin 0, basınca 1.
;    Dahili pull-up (~20k-50k, VDD'ye) açık olsaydı, buton bırakıldığında
;    pull-up ile 10k pull-down bir gerilim bölücü oluştururdu: pin ~0,8-1,7 V
;    gibi tanımsız bir seviyede kalır, 0 mı 1 mi okunacağı belirsizleşir ve
;    sürekli boşa akım akar. Harici direnç seviyeyi zaten belirlediği için
;    dahili pull-up kapatılır.
;
;    BUTON ZIPLAMASI (DEBOUNCE)
;    Mekanik kontak basılırken/bırakılırken birkaç ms boyunca 0/1 arasında
;    titrer. Her 10 ms'de bir örnekleyip ancak 3 ARDIŞIK AYNI okumada
;    (30 ms kararlı) durumu kabul ediyoruz; kısa titreşimler süzülür.
;    Sadece kabul edilmiş durum 0 -> 1 değiştiğinde (basılma anı) yön
;    değiştirme isteği oluşur; basılı tutmak durumu değiştirmediği için
;    tekrar tetiklemez. Bırakma (1 -> 0) hiçbir şey yapmaz.
;------------------------------------------------------------------------------
buttons_init:
    BANKSEL OPTION_REG          ; Bank 1
    bsf     OPTION_REG, OPTION_REG_nRBPU_POSN   ; PORTB pull-up'ları kapalı
    BANKSEL TRISB               ; Bank 1
    bsf     TRISB, ESTOP_BIT    ; RB0 = giriş (acil stop, harici kesme)
    bsf     TRISB, BTN_BIT      ; RB1 = giriş (yön butonu)
    BANKSEL btn_last            ; Bank 0
    clrf    btn_last
    clrf    btn_cnt
    clrf    btn_state

    ; --- RB0/INT: yükselen kenarda kesme (buton pull-down: basınca 0 -> 1).
    ;     Önce eski bayrak temizlenir, yoksa INTE açılınca hayali bir acil
    ;     stop olurdu. GIE ana programda açılır.
    BANKSEL OPTION_REG          ; Bank 1
    bsf     OPTION_REG, OPTION_REG_INTEDG_POSN
    bcf     INTCON, INTCON_INTF_POSN
    bsf     INTCON, INTCON_INTE_POSN
    return

button_sample:
    ; --- Ham okuma: W = RB1 (0 veya 1) -------------------------------------
    BANKSEL PORTB               ; Bank 0
    movlw   0
    btfsc   PORTB, BTN_BIT      ; PORTB okumak burada sorun değil: giriş pini
    movlw   1
    BANKSEL btn_last            ; Bank 0 (BANKSEL W'yi değiştirmez)
    movwf   cmd_tmp             ; ham okuma

    ; --- Önceki okumayla aynı mı? -------------------------------------------
    xorwf   btn_last, w         ; Z = 1 ise aynı
    btfsc   STATUS, STATUS_Z_POSN
    goto    btn_same
    movf    cmd_tmp, w          ; farklı: yeni değeri kaydet, sayımı 1'den başlat
    movwf   btn_last
    movlw   1
    movwf   btn_cnt
    return

btn_same:
    ; --- Aynı: BTN_STABLE'a kadar say ---------------------------------------
    movlw   BTN_STABLE
    xorwf   btn_cnt, w
    btfss   STATUS, STATUS_Z_POSN
    incf    btn_cnt, f          ; sayaç BTN_STABLE'da durur (taşmaz)
    movlw   BTN_STABLE
    xorwf   btn_cnt, w
    btfss   STATUS, STATUS_Z_POSN
    return                      ; henüz 3 ardışık okuma yok

    ; --- Kararlı: kabul edilmiş durumdan farklı mı? -------------------------
    movf    btn_last, w
    xorwf   btn_state, w
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; durum değişmedi (basılı tutma dahil)
    movf    btn_last, w
    movwf   btn_state           ; yeni kararlı durum
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; 1 -> 0 (bırakma): bir şey yapma

    ; --- 0 -> 1 (basılma anı): yönü tersle (ileri <-> geri) ------------------
    ; Acil stop kilidi varken buton da hareket komutu sayılır: yok sayılır.
    ; Bağlantı kopukken buton çalışır (yerel kontrol); ama bekçi hedef hızı
    ; 0 yaptığı için motor ancak PC yeni $S gönderince döner.
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    return
    ; İstek ileri ise geri, değilse (geri veya dur) ileri.
    movf    yon_istek, w
    xorlw   YON_ILERI
    movlw   YON_ILERI
    btfsc   STATUS, STATUS_Z_POSN
    movlw   YON_GERI
    movwf   yon_istek
    return

;------------------------------------------------------------------------------
; 13) MOTOR DURUM MAKİNESİ VE RAMPA (her 10 ms)
;
;    NEDEN DURUM MAKİNESİ?
;    Motor dönerken yön pinlerini doğrudan ters çevirmek, motor uçlarına
;    ters gerilim uygular. Dönen motor jeneratör gibi kendi gerilimini (zıt
;    EMK) üretir; ters besleme bununla toplanır ve sargılardan ani, çok
;    büyük bir akım geçer. Bu akım L298N'yi ısıtır/zorlar, motorun
;    fırçalarını ve dişlilerini yıpratır, besleme hattında gerilim çökmesine
;    (ve PIC'in brown-out ile resetlenmesine) yol açabilir.
;    Güvenli sıra:
;      CALISIYOR  : hız hedefe rampayla gider. Yeni bir yön istenirse ->
;      YAVASLIYOR : hız rampayla 0'a iner. 0 olunca ->
;      BEKLIYOR   : 200 ms beklenir (motor ataletle dönmeye devam edebilir,
;                   tamamen dursun). Süre dolunca yön pinleri değişir ->
;      HIZLANIYOR : hız eski hedefe rampayla çıkar. Hedefe varınca ->
;      CALISIYOR
;    Yön pinleri SADECE BEKLIYOR'dan çıkarken, yani hız 0 iken değişir.
;
;    Yön DUR ise (IN1 = IN2 = 0) motor sürülmediği için hız 0'da tutulur;
;    hedef_hiz korunur, sonra $D,F / $D,R gelince motor eski hedefe kalkar.
;
;    Acil stop kilidi varken (estop = 1) durum makinesi hiç çalışmaz: fren
;    durumunu estop_enter kurar, $R veya yerel uzun basışla estop_release
;    çözer (bölüm 13b, 13c).
;------------------------------------------------------------------------------
motor_update:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; kilitli: pinlere ve PWM'e dokunma
    btfsc   estop_irq, 0
    return                      ; kesme freni uyguladı, kilit kurulmak üzere
    ; (Bu iki kontrolle yazma arasında kesme gelebilir; o durumu
    ;  pwm_commit / portd_commit yakalar, bkz. bölüm 13c.)
    BANKSEL motor_durum         ; Bank 0
    movf    motor_durum, w
    xorlw   DURUM_YAVASLIYOR
    btfsc   STATUS, STATUS_Z_POSN
    goto    mot_yavasliyor
    movf    motor_durum, w
    xorlw   DURUM_BEKLIYOR
    btfsc   STATUS, STATUS_Z_POSN
    goto    mot_bekliyor
    ; CALISIYOR veya HIZLANIYOR buradan devam eder

mot_calisiyor:
    ; --- Yeni yön istendi mi? ------------------------------------------------
    movf    yon_istek, w
    xorwf   yon_aktif, w
    btfsc   STATUS, STATUS_Z_POSN
    goto    mot_ramp_normal
    movlw   DURUM_YAVASLIYOR    ; evet: önce yavaşla
    movwf   motor_durum
    goto    mot_yavasliyor

mot_ramp_normal:
    ; --- Rampa hedefi: yön DUR ise 0, değilse hedef_hiz ----------------------
    movf    hedef_hiz, w
    movwf   ramp_hedef
    movf    yon_aktif, w        ; Z = 1 -> YON_DUR
    btfsc   STATUS, STATUS_Z_POSN
    clrf    ramp_hedef
    ; Sıcaklık uyarısında hız PWM_MAX / 2 ile sınırlanır. hedef_hiz
    ; değişmez: sıcaklık düşünce motor kendiliğinden eski hıza döner.
    ; (Kritikte hedef_hiz zaten 0'dır, bkz. temp_update.)
    movf    temp_state, w
    xorlw   TEMP_UYARI
    btfss   STATUS, STATUS_Z_POSN
    goto    mot_ramp_adim
    movf    ramp_hedef, w
    sublw   SPEED_WARN_MAX      ; W = sınır - hedef, C = 0 -> hedef > sınır
    movlw   SPEED_WARN_MAX      ; (MOVLW bayrakları değiştirmez)
    btfss   STATUS, STATUS_C_POSN
    movwf   ramp_hedef
mot_ramp_adim:
    PAGESEL ramp_step
    call    ramp_step
    PAGESEL motor_update
    ; HIZLANIYOR'da hedefe varıldıysa CALISIYOR'a geç (CALISIYOR'da zararsız)
    BANKSEL anlik_hiz           ; Bank 0
    movf    anlik_hiz, w
    xorwf   ramp_hedef, w
    btfss   STATUS, STATUS_Z_POSN
    goto    mot_pwm_yaz
    movlw   DURUM_CALISIYOR
    movwf   motor_durum
    goto    mot_pwm_yaz

mot_yavasliyor:
    ; --- Hız 0'a insin; 0 olunca 200 ms beklemeye geç -------------------------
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
    ; --- Motor durdu: süre dolana kadar bekle, sonra yönü değiştir ----------
    decfsz  bekle_sayac, f
    goto    mot_pwm_yaz
    movf    yon_istek, w        ; bekleme sırasında gelen son istek geçerli
    movwf   yon_aktif
    PAGESEL yon_uygula
    call    yon_uygula          ; hız 0 iken yön pinleri değişir
    PAGESEL motor_update
    BANKSEL motor_durum         ; Bank 0
    movlw   DURUM_HIZLANIYOR
    movwf   motor_durum

mot_pwm_yaz:
    ; --- Anlık hızı PWM'e yaz (CCPR1L, alt 2 bit 0) ---------------------------
    ;     Doğrudan değil pwm_commit ile: arada acil stop kesmesi geldiyse
    ;     kesmenin yazdığı 0 ezilmesin (bölüm 13c).
    BANKSEL anlik_hiz           ; Bank 0
    movf    anlik_hiz, w
    PAGESEL pwm_commit
    goto    pwm_commit

;------------------------------------------------------------------------------
;    RAMPA ADIMI: anlik_hiz, ramp_hedef'e RAMP_STEP kadar yaklaşır.
;    Hedefi geçerse (veya 8 bit taşarsa) tam hedefe eşitlenir.
;    SUBWF sonrası C = 1 "sonuç >= 0" (ödünç yok), C = 0 "negatif" demektir.
;------------------------------------------------------------------------------
ramp_step:
    BANKSEL anlik_hiz           ; Bank 0
    movf    ramp_hedef, w
    subwf   anlik_hiz, w        ; W = anlik - hedef
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; zaten hedefte
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_up             ; anlik < hedef -> hızlan

    ; --- anlik > hedef: yavaşla ----------------------------------------------
    movlw   RAMP_STEP
    subwf   anlik_hiz, f        ; anlik -= adım
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_clamp          ; 0'ın altına indi
    movf    ramp_hedef, w
    subwf   anlik_hiz, w        ; anlik - hedef < 0 ise hedefi geçti
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_clamp
    return

ramp_up:
    ; --- anlik < hedef: hızlan -----------------------------------------------
    movlw   RAMP_STEP
    addwf   anlik_hiz, f        ; anlik += adım
    btfsc   STATUS, STATUS_C_POSN
    goto    ramp_clamp          ; 255'i aştı
    movf    anlik_hiz, w
    subwf   ramp_hedef, w       ; hedef - anlik < 0 ise hedefi geçti
    btfss   STATUS, STATUS_C_POSN
    goto    ramp_clamp
    return

ramp_clamp:
    movf    ramp_hedef, w
    movwf   anlik_hiz
    return

;------------------------------------------------------------------------------
;    YÖN UYGULA: yon_aktif desenini PORTD<1:0>'a gölge yazmaç üzerinden yaz.
;    Diğer bitlere (LED vb.) dokunulmaz. Gölge sadece TEK KOMUTLUK
;    oku-değiştir-yaz (ANDWF/IORWF ..., f) ile değiştirilir; PORTD'ye yazma
;    portd_commit'in kısa kritik bölgesinde yapılır (bölüm 13c).
;------------------------------------------------------------------------------
yon_uygula:
    BANKSEL portd_shadow        ; Bank 0
    movlw   ~YON_MASK
    andwf   portd_shadow, f     ; IN1, IN2 bitlerini temizle
    movf    yon_aktif, w
    andlw   YON_MASK
    iorwf   portd_shadow, f     ; yeni yön desenini koy
    PAGESEL portd_commit
    goto    portd_commit

;------------------------------------------------------------------------------
; 13b) BAĞLANTI BEKÇİSİ VE ACİL STOP
;
;    BAĞLANTI BEKÇİSİ (her 10 ms)
;    PC her 200 ms'de bir $P (ping) gönderir. Sağlaması doğru her paket
;    link_cnt'yi sıfırlar (parser). 100 tick (1 s) boyunca hiç geçerli paket
;    gelmezse kablo kopmuş, PC programı çökmüş veya donmuş sayılır:
;      - link_lost = 1 ($T bayrak bit1), kırmızı LED yavaş yanıp söner
;      - hedef_hiz = 0 ve yön isteği DUR: motor rampayla durur, sonra
;        sürücü çıkışları serbest kalır (durum makinesinin güvenli yolu)
;    Neden hem hız hem yön sıfırlanıyor? Bağlantı geri geldiğinde motorun
;    kendiliğinden kalkmaması için: PC'nin bilinçli olarak yeniden $S VE $D
;    göndermesi gerekir. (Sadece hızı sıfırlasaydık, yeni bir $S tek başına
;    motoru eski yönde kaldırırdı.)
;    5 ping kaybolmadan (1 s) karar verilmez: tek tük bozuk paket veya
;    PC'deki kısa takılmalar motoru durdurmaz.
;    Acil stop kilidi varken yön isteğine dokunulmaz (fren durumu korunur).
;------------------------------------------------------------------------------
link_watchdog:
    BANKSEL link_lost           ; Bank 0
    movf    link_lost, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; zaten kopuk: geçerli paket bekleniyor
    incf    link_cnt, f
    movf    link_cnt, w
    xorlw   LINK_TIMEOUT
    btfss   STATUS, STATUS_Z_POSN
    return                      ; henüz 1 s dolmadı
    movlw   1
    movwf   link_lost           ; BAĞLANTI KOPTU
    clrf    hedef_hiz           ; motor rampayla dursun
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; acil stopta fren durumu kalsın
    movlw   YON_DUR
    movwf   yon_istek           ; durduktan sonra çıkışlar serbest
    return

;------------------------------------------------------------------------------
;    ACİL STOP ($X komutu veya RB0 butonu -> estop_service)
;    Motor rampa beklenmeden HEMEN durdurulur ve kilitlenir.
;    Tekrar çağrılması zararsızdır (zıplama, ikinci $X): aynı durumu yeniden
;    kurar.
;    L298N'de iki durma şekli vardır (L298 datasheet'i, "Fast Motor Stop"):
;      ENA = 0                : çıkış transistörleri kapalı, motor serbest
;                               kalır ve ataletle dönerek yavaşlar.
;      ENA = 1, IN1 = IN2 = 1 : iki uç da aynı (+) gerilime bağlanır, motor
;                               kendi zıt EMK'sıyla kısa devre olur ve hızla
;                               FRENLENİR. Motora besleme akımı gitmez.
;    Fren için ENA'nın 1 olması gerekir; bu yüzden PWM kapatılıp RC2 sabit 1
;    yapılır. "Hız" (anlik_hiz, CCPR1L, $T'deki hhh) 0 gösterilir: motora
;    tahrik gücü verilmiyor.
;    SIRA ÖNEMLİ: önce IN1 = IN2 = 1 yazılır (PWM hangi değerde olursa olsun
;    IN1 = IN2 iken motor asla sürülmez), SONRA ENA = 1 yapılır. İki yön biti
;    gölge yazmaçla tek MOVWF'te değiştiği için arada "tek yönlü" bir an yok.
;    Not: bcf/bsf PORTC oku-değiştir-yaz yapar ve RC3/RC4 latch'lerini o anki
;    pin seviyesine (pull-up: 1) çekebilir; I2C hat kurtarma her seferinde bu
;    latch'leri yeniden 0 yaptığı için (i2c_bus_init) sorun olmaz.
;------------------------------------------------------------------------------
estop_enter:
    BANKSEL estop               ; Bank 0
    movlw   1
    movwf   estop               ; KİLİT
    clrf    hedef_hiz
    clrf    anlik_hiz
    clrf    ramp_hedef
    movlw   DURUM_CALISIYOR
    movwf   motor_durum
    movlw   YON_FREN
    movwf   yon_aktif
    movwf   yon_istek
    PAGESEL yon_uygula
    call    yon_uygula          ; 1) IN1 = IN2 = 1 (gölge -> PORTD)
    PAGESEL estop_enter
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L
    BANKSEL CCP1CON             ; Bank 0
    clrf    CCP1CON             ; PWM kapalı: RC2 artık PORTC latch'i
    BANKSEL PORTC               ; Bank 0
    bsf     PORTC, PWM_PIN      ; 2) ENA = 1 -> hızlı fren
    return

;------------------------------------------------------------------------------
;    ACİL STOP SIFIRLAMA ($R veya butonla yerel açma, bölüm 13c)
;    Ters sıra: önce ENA = 0 (PWM tekrar açılır, görev döngüsü 0), SONRA
;    IN1 = IN2 = 0 (serbest). Hedef hız 0 ve yön DUR kalır: motor kendiliğinden
;    kalkmaz, PC yeniden $S ve $D göndermelidir.
;    Arada RB0 kesmesi gelirse: estop = 0 olduğu andan sonra portd_commit
;    estop_irq'ya bakıp freni korur, estop_service de kilidi yeniden kurar.
;------------------------------------------------------------------------------
estop_release:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; kilit yoksa yapılacak bir şey yok
    BANKSEL CCPR1L              ; Bank 0
    clrf    CCPR1L              ; görev döngüsü 0
    BANKSEL PORTC               ; Bank 0
    bcf     PORTC, PWM_PIN
    BANKSEL CCP1CON             ; Bank 0
    movlw   0x0C
    movwf   CCP1CON             ; 1) PWM modu: ENA = 0
    BANKSEL estop               ; Bank 0
    clrf    estop
    clrf    hedef_hiz
    movlw   YON_DUR
    movwf   yon_aktif
    movwf   yon_istek
    PAGESEL yon_uygula
    goto    yon_uygula          ; 2) IN1 = IN2 = 0 (serbest)
                                ; (LED'leri led_update bir sonraki tick'te
                                ;  yeni duruma göre yazar)

;------------------------------------------------------------------------------
; 13c) ACİL STOP BUTONU: YARIŞ DURUMU, KİLİT VE YEREL AÇMA
;
;    YARIŞ DURUMU (savunmada sorulacak)
;    PORTD'yi iki yer yazıyor: ana döngü (yön pinleri: yon_uygula, LED'ler:
;    led_update) ve acil stop kesmesi (fren deseni). İkisi de gölge yazmacı
;    (portd_shadow) kullanır. Ana döngünün yazması birkaç komuttur:
;        andwf  portd_shadow   ; eski yön bitlerini sil
;        iorwf  portd_shadow   ; yeni yönü koy
;        movf   portd_shadow,w ; W = gölge
;        movwf  PORTD          ; pinlere yaz
;    Kesme bu komutların ARASINA girerse:
;      a) "movf" ile "movwf" arasında: W'de fren öncesi değer (ör. ileri, 01)
;         vardır. Kesme gölgeye ve PORTD'ye 11 yazar, çıkışta W'yi geri yükler;
;         ana döngü W'deki ESKİ değeri PORTD'ye yazar -> fren ezilir, motor
;         sürülmeye devam eder.
;      b) "andwf"tan önce: ana döngü kesmenin gölgeye koyduğu 11'i siler ve
;         yerine yon_aktif'i (01) koyar -> yine ezilir.
;      c) CCPR1L için aynısı: mot_pwm_yaz "movf anlik_hiz,w / movwf CCPR1L"
;         arasında kesme gelirse, kesmenin yazdığı 0'ın üstüne eski hız yazılır.
;    Ezilme kalıcı olmaz (ana döngü birkaç yüz µs içinde estop_service ile
;    kilidi kurar), ama acil stop "anında ve kesin" olmalı: bu kısa sürede bile
;    motora güç gitmesi kabul edilemez.
;
;    SEÇİLEN ÇÖZÜM: iki parçalı
;      1) PORTD ve CCPR1L'ye ana döngüden yazmak SADECE portd_commit ve
;         pwm_commit üzerinden yapılır. Bu yordamlar kısa bir KRİTİK BÖLGEDE
;         (GIE = 0, ~10 çevrim = 2,5 µs) çalışır ve yazmadan HEMEN ÖNCE kilidi
;         uygular: estop_irq (kesme geldi) veya estop (kilit kurulu) ise gölgeye
;         fren desenini zorlar / CCPR1L'ye 0 yazar. Kesme bu bölgede beklemeye
;         alınır; GIE = 1 olunca hemen çalışır ve yine fren yazar.
;         -> (a) ve (c) imkânsız: okuma ile yazma arasına kesme giremez.
;         -> (b) zararsız: ana döngü 11'i silse bile, commit estop_irq'yu
;            görüp yazmadan önce 11'i geri koyar.
;      2) estop_irq bayrağı kilit KURULANA kadar 1 kalır; ana döngü her turda
;         estop_service ile kilidi kurar (estop = 1), bayrağı ancak o zaman
;         siler. Böylece kesmeden sonraki HER yazma freni korur.
;    Neden "tüm ana döngüde GIE = 0" değil? Kritik bölge ne kadar uzunsa
;    Timer1, UART ve acil stop o kadar gecikir. Gölgeyi değiştiren komutlar tek
;    komutluk oku-değiştir-yaz olduğu için zaten bölünemez; korunması gereken
;    tek şey "gölgeye bak + kilidi uygula + PORTD'ye yaz" üçlüsüdür.
;    Neden kesme sadece bayrak kurup bırakmıyor? Fren ana döngünün bir sonraki
;    turunu beklemesin diye (ör. sensör denemesi 2,3 ms sürebilir). Kesme
;    pinleri ANINDA yazar; ana döngü sadece kilidi ve ENA = 1 tam freni ekler.
;    Kritik bölge ölçülen kesme gecikmesine en fazla ~10 çevrim ekler
;    (test_safety.sh ölçer).
;
;    GIE'Yİ KAPATIRKEN NEDEN DÖNGÜ?
;    Eski PIC16 aile kılavuzunun uyarısı: BCF GIE komutu çalışırken bir kesme
;    kabul edilirse, kesme RETFIE ile GIE'yi tekrar 1 yapar ve kritik bölge
;    korumasız kalır. "btfsc GIE / goto tekrar" bunu yakalar. 16F877A'da
;    gerekmese bile maliyeti 2 çevrim; güvenli taraf seçildi.
;
;    Not: Bu yordamlar GIE'yi açarak döner; bu yüzden SADECE kesmeler
;    açıldıktan sonra (ana döngüde) çağrılır. Başlangıç ayarları PORTD ve
;    CCPR1L'yi doğrudan yazar (o sırada kesme yok).
;
;    KANIT: -DRACE_DEMO=1 ile derlenirse aşağıdaki iki yordam korumasız
;    (GIE'ye dokunmayan, kilide bakmayan) sürümle değişir. test_safety.sh
;    senaryo 3 aynı taramayı iki sürümde de çalıştırır: korumasızda kesme
;    sonrası yön pinlerinin 11'den çıktığı / CCPR1L'ye hız yazıldığı görülür,
;    asıl sürümde hiç görülmez.
;------------------------------------------------------------------------------
#if RACE_DEMO
; *** TEST VARYANTI - KARTA YÜKLENMEZ (varsayılan RACE_DEMO = 0) ***
portd_commit:                   ; KORUMASIZ (sadece gösterim)
    BANKSEL portd_shadow        ; Bank 0
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD               ; <- kesme tam buradan önce gelirse fren ezilir
    return
pwm_commit:                     ; KORUMASIZ (sadece gösterim)
    BANKSEL CCPR1L              ; Bank 0
    movwf   CCPR1L              ; kilit/estop_irq'ya bakmadan yaz
    return
#else
portd_commit:
    bcf     INTCON, INTCON_GIE_POSN     ; kritik bölge başı
    btfsc   INTCON, INTCON_GIE_POSN
    goto    portd_commit
    BANKSEL estop               ; Bank 0
    movf    estop, w            ; W != 0 -> kilit var
    btfsc   estop_irq, 0
    movlw   1                   ; kesme geldi, kilit henüz kurulmadı
    iorlw   0                   ; Z = 1 -> kilit yok
    movlw   YON_FREN            ; (MOVLW bayrakları değiştirmez)
    btfss   STATUS, STATUS_Z_POSN
    iorwf   portd_shadow, f     ; kilit: fren desenini zorla
    movf    portd_shadow, w
    BANKSEL PORTD               ; Bank 0
    movwf   PORTD               ; tek seferde yaz
    bsf     INTCON, INTCON_GIE_POSN     ; kritik bölge sonu
    return

pwm_commit:                     ; W = yeni görev döngüsü (CCPR1L)
    bcf     INTCON, INTCON_GIE_POSN     ; kritik bölge başı (W'ye dokunmaz)
    btfsc   INTCON, INTCON_GIE_POSN
    goto    pwm_commit
    BANKSEL estop               ; Bank 0
    movf    estop, f            ; (MOVF f: W korunur)
    btfss   STATUS, STATUS_Z_POSN
    movlw   0                   ; kilit: görev döngüsü 0
    btfsc   estop_irq, 0
    movlw   0                   ; kesme geldi: 0
    BANKSEL CCPR1L              ; Bank 0
    movwf   CCPR1L
    bsf     INTCON, INTCON_GIE_POSN     ; kritik bölge sonu
    return
#endif

;------------------------------------------------------------------------------
;    estop_service (her ana döngü turunda): kesme freni uyguladıysa kilidi kur.
;    Bayrak ÖNCE silinir: estop_enter sürerken yeni bir zıplama kesmesi gelirse
;    bayrak yeniden 1 olur ve kilit bir tur sonra bir kez daha kurulur
;    (zararsız). Silme sonradan yapılsaydı o yeni kesme kaybolabilirdi.
;    Bayrak silindiği anda estop zaten 1 olmasa bile sorun yok: aradaki
;    komutlarda PORTD/CCPR1L'ye yazan bir şey çalışmıyor, estop_enter de ilk
;    iş estop = 1 yapıyor.
;------------------------------------------------------------------------------
estop_service:
    btfss   estop_irq, 0        ; (ortak RAM)
    return
    bcf     estop_irq, 0
    PAGESEL estop_enter
    goto    estop_enter

;------------------------------------------------------------------------------
;    ACİL STOP BUTONU GÖREVİ (her 10 ms)
;    Kesme kenarı yakalar; bu görev ise butonun SÜZÜLMÜŞ (3 x 10 ms kararlı)
;    durumunu izler ve üç iş yapar:
;
;    1) YEDEK YOKLAMA: Kilit yokken buton kararlı biçimde basılıysa kilitle.
;       Kenar kaçmışsa (ör. açılışta buton zaten basılı: hiç yükselen kenar
;       olmaz) acil stop yine çalışır.
;
;    2) YEREL KİLİT AÇMA (PC bağlı değilken): Kilitliyken buton BIRAKILIP
;       tekrar basılır ve 2 s basılı tutulursa kilit açılır.
;       - "Önce bırak" şartı (es_armed): kilidi koyan basışın kendisi uzun
;         tutulunca kilit açılmasın. Acil stopa basıp bırakmayan biri motoru
;         yanlışlıkla serbest bırakmamalı.
;       - Sadece bağlantı koptuysa: PC bağlıyken kilidi operatör PC'den ($R)
;         açar; iki yerden açılabilmesi kimin kontrolde olduğunu belirsizleştirir.
;       - Süre süzülmüş durumla sayılır: zıplama veya kısa parazit sayacı
;         sıfırlar (basılı = kararlı 1).
;       - Açılınca motor yine kendiliğinden kalkmaz (estop_release: hız 0,
;         yön DUR); zaten bağlantı yokken hedef hız da 0'dır.
;
;    3) BIRAKMA ZIPLAMASI: Yerel açmadan sonra buton hâlâ basılı; bırakırken
;       oluşan zıplama yükselen kenarlar üretir ve kesme kilidi HEMEN yeniden
;       kurardı. Bu yüzden açarken INTE kapatılır (es_block = 1) ve buton
;       kararlı biçimde bırakılınca (30 ms 0) bayrak temizlenip INTE açılır.
;       Bu arada yedek yoklama da devre dışıdır.
;       ($R ile açmada bu sorun yok: buton basılıyken $R reddedilir.)
;------------------------------------------------------------------------------
estop_btn_task:
    ; --- Ham okuma ve süzgeç (yön butonuyla aynı yöntem, bölüm 12) --------
    BANKSEL PORTB               ; Bank 0
    movlw   0
    btfsc   PORTB, ESTOP_BIT
    movlw   1
    BANKSEL es_last             ; Bank 2 (BANKSEL W'yi değiştirmez)
    xorwf   es_last, w          ; Z = 1 ise önceki okumayla aynı
    btfsc   STATUS, STATUS_Z_POSN
    goto    esb_same
    movlw   1
    xorwf   es_last, f          ; farklıydı: 0 <-> 1 (yeni ham değer)
    movwf   es_cnt              ; W = 1: sayım 1'den başlar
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
    ; --- 3) Yerel açmadan sonra: bırakılınca INTE'yi tekrar aç ----------------
    movf    es_block, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    esb_kilit
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    return                      ; hâlâ basılı (zıplama süzülüyor)
    clrf    es_block
    bcf     INTCON, INTCON_INTF_POSN    ; zıplamadan kalan bayrağı at
    bsf     INTCON, INTCON_INTE_POSN    ; acil stop kesmesi yeniden açık
    return

esb_kilit:
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    esb_kilitli
    ; --- 1) Kilit yok: yedek yoklama --------------------------------------
    BANKSEL es_armed            ; Bank 2
    clrf    es_armed
    clrf    es_hold
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    bsf     estop_irq, 0        ; kararlı basılı: kesmeyle aynı yol
    return

esb_kilitli:
    ; --- 2) Kilitli: bırakıldı mı, uzun basış mı? ----------------------------
    BANKSEL es_state            ; Bank 2
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    goto    esb_basili
    movlw   1
    movwf   es_armed            ; bırakıldı: bir sonraki uzun basış açabilir
    clrf    es_hold
    return
esb_basili:
    movf    es_armed, f
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; kilidi koyan basış hâlâ sürüyor
    BANKSEL link_lost           ; Bank 0
    movf    link_lost, f
    BANKSEL es_hold             ; Bank 2 (BANKSEL Z'yi değiştirmez)
    btfsc   STATUS, STATUS_Z_POSN
    goto    esb_pc_bagli
    incf    es_hold, f
    movlw   ESTOP_HOLD_TICKS
    xorwf   es_hold, w
    btfss   STATUS, STATUS_Z_POSN
    return                      ; 2 s dolmadı
    ; --- 2 s doldu: yerel açma -----------------------------------------------
    clrf    es_armed
    clrf    es_hold
    movlw   1
    movwf   es_block
    bcf     INTCON, INTCON_INTE_POSN    ; bırakma zıplaması kilitlemesin (3)
    PAGESEL estop_release
    goto    estop_release
esb_pc_bagli:
    clrf    es_hold             ; PC bağlı: kilidi $R açar
    return

;------------------------------------------------------------------------------
; 13d) AŞIRI SICAKLIK KORUMASI (her 100 ms, ADC okumasından sonra)
;
;    ORTALAMA: NTC hattı gürültülü olabilir (motor PWM'i, uzun kablo). Tek bir
;    sıçrayan ölçüm motoru durdurmasın diye son 4 ölçümün ortalaması kullanılır
;    (400 ms'lik kayan pencere; motorun ısınması saniyeler/dakikalar sürdüğü
;    için bu gecikme önemsiz). 4 seçildi çünkü 4'e bölmek 2 kez sağa kaydırmadır.
;
;    DURUMLAR VE HİSTEREZİS ("sıcak" = temp_hot büyük, bkz. 3e):
;      NORMAL --(>= WARN)--> UYARI --(>= CRIT)--> KRİTİK
;         ^                    |                     |
;         +---(< WARN - HYST)--+---------------------+
;      UYARI : hız PWM_MAX / 2 = 102 ile sınırlı (motor_update). Sıcaklık
;              düşünce motor kendiliğinden eski hedef hıza döner.
;      KRİTİK: hedef hız 0 -> motor RAMPAYLA durur. Kilit yok ($R gerekmez),
;              ama kritikte $S reddedilir ($N,3) ve hedef 0 kalır; sıcaklık
;              WARN - HYST'in altına inince NORMAL'e döner ve motor ancak yeni
;              bir $S ile kalkar.
;    HİSTEREZİS NEDEN? Sıcaklık tam eşik civarındayken gürültü durumu her
;    ölçümde değiştirirdi (motor sürekli yavaşla/hızlan). Çıkış eşiği girişten
;    TEMP_HYST kadar düşük olunca, durum değişmesi için sıcaklığın gerçekten
;    ~3-4 °C değişmesi gerekir.
;------------------------------------------------------------------------------
temp_init:
    ; Açılışta tampon ilk ölçümle doldurulur; yoksa ortalama ilk 400 ms
    ; boyunca sıfırlarla karışık (yanlış) çıkardı.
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
    goto    tu_olcek            ; temp_hot'u hesapla (durum NORMAL)

temp_update:
    ; --- Kaydır: en eski ölçüm (b3) atılır, yenisi b0'a -----------------------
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

    ; --- Toplam (en fazla 4 x 255 = 1020, 10 bit) -----------------------------
    clrf    temp_sum_h
    movf    temp_b0, w
    addwf   temp_b1, w          ; W = b0 + b1 (taşma C'de)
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

    ; --- 4'e böl: 16 bitlik toplamı 2 kez sağa kaydır (RRF: C -> bit7,
    ;     bit0 -> C; yüksek baytın biti düşük bayta geçer) ---------------------
    bcf     STATUS, STATUS_C_POSN
    BANKSEL temp_sum_h          ; Bank 2
    rrf     temp_sum_h, f
    BANKSEL temp_avg            ; Bank 0 (BANKSEL C'yi değiştirmez)
    rrf     temp_avg, f
    bcf     STATUS, STATUS_C_POSN
    BANKSEL temp_sum_h          ; Bank 2
    rrf     temp_sum_h, f
    BANKSEL temp_avg            ; Bank 0
    rrf     temp_avg, f         ; temp_avg = toplam / 4

tu_olcek:
    ; --- "Büyük = sıcak" ölçeği: yön 0'da 255 - ortalama ----------------------
    BANKSEL temp_avg            ; Bank 0
    movf    temp_avg, w
#if TEMP_RISES_WITH_ADC == 0
    xorlw   0xFF                ; 255 - x (8 bitte tümleyen)
#endif
    movwf   temp_hot

    ; --- Durum makinesi -------------------------------------------------------
    movlw   TEMP_CRIT_H
    subwf   temp_hot, w         ; C = 1 -> sıcak >= kritik eşik
    btfsc   STATUS, STATUS_C_POSN
    goto    tu_kritik
    movf    temp_state, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    tu_normalde
    ; UYARI veya KRİTİK: histerezis eşiğinin altına indi mi?
    movlw   TEMP_EXIT_H
    subwf   temp_hot, w         ; C = 0 -> sıcak < çıkış eşiği
    btfsc   STATUS, STATUS_C_POSN
    return                      ; inmedi: durum aynen kalır
    clrf    temp_state          ; TEMP_NORMAL
    return
tu_normalde:
    movlw   TEMP_WARN_H
    subwf   temp_hot, w         ; C = 1 -> sıcak >= uyarı eşiği
    btfss   STATUS, STATUS_C_POSN
    return
    movlw   TEMP_UYARI
    movwf   temp_state
    return
tu_kritik:
    movlw   TEMP_KRITIK
    movwf   temp_state
    clrf    hedef_hiz           ; motor rampayla durur; soğuyunca yeni $S
    return

;------------------------------------------------------------------------------
; 13e) LED DURUMLARI (her 10 ms, task_10ms'in ilk işi)
;    Kalp atışı RD2: led_slow fazı (500 ms yanık / 500 ms sönük), HER
;      durumda (acil stop, kritik sıcaklık dahil). Ana döngü ve Timer1
;      çalıştığı sürece yanıp söner; donarsa sabit kalır -> "sistem
;      çalışıyor" göstergesi. Ayrı bir PORTD yazması yerine burada
;      hesaplanır: tüm LED'ler tek yerden, tek MOVWF ile yazılır.
;    Kırmızı RD3, öncelik sırasıyla (ilk uyan kazanır):
;      acil stop          : sürekli yanık
;      kritik sıcaklık    : hızlı yanıp sönme (4 Hz)
;      sıcaklık uyarısı   : hızlı yanıp sönme (4 Hz)
;      bağlantı koptu     : yavaş yanıp sönme (1 Hz)
;      sensör yok, normal : sönük
;    Sarı RD4  : herhangi bir uyarı (bağlantı yok, sensör yok, sıcaklık).
;    Yeşil RD5 : normal çalışma = acil stop yok ve hiçbir uyarı yok.
;    Her tick tüm LED bitleri baştan hesaplanır ve gölgeye yazılır: durum
;    değişince LED en geç 10 ms'de güncellenir, ayrı ayrı "aç/kapa" kodları
;    birbirini bozamaz. Yanıp sönme fazları: led_slow (500 ms'de bir döner,
;    task_500ms), led_fcnt (25 tick'lik sayaç, 13 tick yanık).
;------------------------------------------------------------------------------
led_update:
    ; --- Hızlı faz sayacı: 25, 24, ..., 1, 25, ... -----------------------------
    BANKSEL led_fcnt            ; Bank 2
    decfsz  led_fcnt, f
    goto    lu_hesap
    movlw   LED_FAST_TICKS
    movwf   led_fcnt
lu_hesap:
    BANKSEL led_new             ; Bank 0
    clrf    led_new
    ; --- Kalp atışı (RD2): durumdan bağımsız, sadece 500 ms fazı ---------------
    BANKSEL led_slow            ; Bank 2
    movf    led_slow, f
    BANKSEL led_new             ; Bank 0 (BANKSEL Z'yi değiştirmez)
    btfss   STATUS, STATUS_Z_POSN
    bsf     led_new, HB_BIT
    ; --- Sarı: bağlantı yok, sıcaklık durumu veya sensör yok -------------------
    movf    link_lost, w
    iorwf   temp_state, w
    btfss   STATUS, STATUS_Z_POSN
    bsf     led_new, YEL_BIT
    movf    sensor_ok, f
    btfsc   STATUS, STATUS_Z_POSN
    bsf     led_new, YEL_BIT
    ; --- Yeşil: uyarı yok ve acil stop yok --------------------------------------
    btfsc   led_new, YEL_BIT
    goto    lu_kirmizi
    movf    estop, f
    btfsc   STATUS, STATUS_Z_POSN
    bsf     led_new, GRN_BIT
lu_kirmizi:
    ; --- Kırmızı: öncelik sırası ----------------------------------------------
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    lu_yanik
    movf    temp_state, f       ; uyarı veya kritik
    btfss   STATUS, STATUS_Z_POSN
    goto    lu_hizli
    movf    link_lost, f
    btfss   STATUS, STATUS_Z_POSN
    goto    lu_yavas
    goto    lu_yaz              ; sensör yok / normal: sönük
lu_yanik:
    bsf     led_new, RED_BIT
    goto    lu_yaz
lu_hizli:
    movlw   LED_FAST_TICKS - LED_FAST_ON + 1
    BANKSEL led_fcnt            ; Bank 2
    subwf   led_fcnt, w         ; C = 1 -> sayaç 13..25 (ilk 13 tick)
    BANKSEL led_new             ; Bank 0 (BANKSEL C'yi değiştirmez)
    btfsc   STATUS, STATUS_C_POSN
    bsf     led_new, RED_BIT
    goto    lu_yaz
lu_yavas:
    BANKSEL led_slow            ; Bank 2
    movf    led_slow, f
    BANKSEL led_new             ; Bank 0 (BANKSEL Z'yi değiştirmez)
    btfss   STATUS, STATUS_Z_POSN
    bsf     led_new, RED_BIT
lu_yaz:
    ; --- Gölgeye koy ve yaz (yön bitlerine dokunulmaz) -------------------------
    movlw   ~LED_ALL_MASK
    andwf   portd_shadow, f
    movf    led_new, w
    iorwf   portd_shadow, f
    PAGESEL portd_commit
    goto    portd_commit

;------------------------------------------------------------------------------
;    KOD İKİ PSECT'E BÖLÜNDÜ (mainCode, mainCode2) - NEDEN?
;    PIC16'da GOTO/CALL 11 bitlik adres taşır: bir "sayfa" 2048 komuttur, üst
;    bitler PCLATH<4:3>'ten gelir. Linker bir psect'i sayfa sınırından BÖLMEZ.
;    7. adımda kod tek psect için ~2000 komuta ulaştı ve sayfaya sığmaz hale
;    geliyordu. İki psect'e bölünce linker her birini uygun sayfaya koyar.
;    Psect'ler arası her CALL/GOTO zaten PAGESEL ile yapılıyor (proje kuralı),
;    bu yüzden hangi parçanın hangi sayfaya düştüğü kodu etkilemez.
;------------------------------------------------------------------------------
    PSECT mainCode2, class=CODE, delta=2

;------------------------------------------------------------------------------
; 14) PAKET AYRIŞTIRICI (PC -> PIC)
;
;    Paket: $<gövde>*<CS>\r\n    gövde = <tip>[,alan...]  (en fazla 16 kar.)
;           CS = gövdedeki karakterlerin XOR'u, 2 hex hane (büyük/küçük harf
;           kabul edilir; PIC kendisi büyük harf gönderir).
;
;    NEDEN BAYT BAYT DURUM MAKİNESİ?
;    Baytlar kesmeyle, rastgele zamanlarda ve parça parça gelir; bir paketin
;    tamamını beklemek ana döngüyü bloke ederdi. Her çağrıda tek bayt işlenir
;    ve nerede kalındığı p_state'te tutulur:
;
;      P_BEKLE --'$'--> P_GOVDE --'*'--> P_CS1 --hex--> P_CS2 --hex--> doğrula
;         ^               |  16 karakteri aşarsa: at, $N,4                |
;         +---------------+-------------------------------------------------+
;
;    - '$' HER durumda yeni paket başlatır. Önceki paket yarım kaldıysa atılır
;      ve $N,4 gönderilir (gürültü veya kopma bir paketi bölmüş olabilir;
;      yeni '$' ile senkron hemen geri kazanılır).
;    - \r ve \n her durumda yok sayılır (PC satır sonu eklese de eklemese de).
;    - P_BEKLE'de '$' dışındaki her şey gürültüdür, sessizce atılır.
;    - Sağlama haneleri hex değilse: $N,4. Sağlama tutmazsa: $N,1 ve err_cs++.
;    - Sağlaması doğru HER paket bağlantı bekçisini sıfırlar (bölüm 13b):
;      komut reddedilse bile PC'nin hatta olduğu kanıtlanmıştır.
;
;    Ayrıştırma kesmede DEĞİL ana döngüde yapılır: kesme sadece baytı
;    tampona koyar (kısa ve sabit süreli kalır, Timer1 tick'ini geciktirmez);
;    komutun yan etkileri (motor, yanıt paketi) ana programın bağlamında olur.
;------------------------------------------------------------------------------
parser_service:
    ; --- RX tamponundan bir bayt al --------------------------------------------
    BANKSEL rx_head             ; Bank 0
    movf    rx_tail, w
    xorwf   rx_head, w          ; head == tail -> tampon boş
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

    ; --- \r, \n: yok say ------------------------------------------------------
    BANKSEL p_byte              ; Bank 1 (ayrıştırıcı değişkenleri)
    movf    p_byte, w
    xorlw   0x0D
    btfsc   STATUS, STATUS_Z_POSN
    return
    movf    p_byte, w
    xorlw   0x0A
    btfsc   STATUS, STATUS_Z_POSN
    return

    ; --- '$': her durumda yeni paket --------------------------------------------
    movf    p_byte, w
    xorlw   '$'
    btfss   STATUS, STATUS_Z_POSN
    goto    ps_dispatch
    movf    p_state, f          ; Z = 1 -> P_BEKLE (önceki paket bitmişti)
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_start
    movlw   NAK_BICIM           ; yarım kalan paket atıldı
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

    ; --- Gövde: '*'e kadar topla, XOR'u hesapla -------------------------------
ps_body:
    movf    p_byte, w
    xorlw   '*'
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_star
    movf    p_len, w
    xorlw   PKT_MAX
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_too_long         ; 17. karakter: paket çok uzun
    movf    p_len, w
    addlw   low(pkt_buf)        ; FSR = &pkt_buf[len] (Bank 1, IRP = 0)
    movwf   FSR
    movf    p_byte, w
    movwf   INDF
    xorwf   p_cs, f             ; sağlama: gövdenin XOR'u
    incf    p_len, f
    return
ps_too_long:
    clrf    p_state             ; at, baştan başla
    movlw   NAK_BICIM
    PAGESEL send_nak
    goto    send_nak
ps_star:
    movlw   P_CS1
    movwf   p_state
    return

    ; --- Sağlama hanesi 1 (üst nibble) ----------------------------------------
ps_cs1:
    PAGESEL hex_val
    call    hex_val             ; W = 0-15, geçersizse 0xFF (Bank 1 seçili)
    PAGESEL ps_cs1
    movwf   p_tmp
    incf    p_tmp, w            ; 0xFF + 1 = 0 -> geçersiz
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_bad_hex
    swapf   p_tmp, w
    movwf   p_rxcs              ; üst nibble
    movlw   P_CS2
    movwf   p_state
    return

    ; --- Sağlama hanesi 2 (alt nibble) ve doğrulama ----------------------------
ps_cs2:
    PAGESEL hex_val
    call    hex_val
    PAGESEL ps_cs2
    movwf   p_tmp
    incf    p_tmp, w
    btfsc   STATUS, STATUS_Z_POSN
    goto    ps_bad_hex
    movf    p_tmp, w
    iorwf   p_rxcs, f           ; gelen sağlama tamam
    clrf    p_state             ; paket bitti, sıradaki '$' beklenir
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
    clrf    link_cnt            ; bağlantı bekçisi: PC hatta
    clrf    link_lost
    PAGESEL cmd_execute
    goto    cmd_execute

;    p_byte'taki hex karakterin değeri: '0'-'9', 'A'-'F', 'a'-'f' -> 0-15,
;    diğerleri 0xFF. "(c - taban) <= sınır" karşılaştırması tek SUBLW ile iki
;    sınırı birden kontrol eder: tabandan küçük c'de çıkarma taşar, sonuç
;    büyük bir sayı olur ve C = 0 çıkar.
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

;    W'deki ASCII rakamın değeri (0-9), rakam değilse 0xFF.
dig_val:
    BANKSEL p_tmp               ; Bank 1
    addlw   -'0'
    movwf   p_tmp
    sublw   9                   ; C = 1 -> 0..9
    movf    p_tmp, w            ; (MOVF C'yi değiştirmez)
    btfss   STATUS, STATUS_C_POSN
    movlw   0xFF
    return

;------------------------------------------------------------------------------
;    KOMUTU ÇALIŞTIR (sağlaması doğru gövde pkt_buf'ta, uzunluğu p_len'de)
;      P          : kalp atışı; yanıt YOK (5/s ping'e yanıt gereksiz trafik)
;      S,ddd      : hedef hız 0-255 (3 hane), PWM_MAX'ta kesilir    -> $K,S
;      D,F|R|S    : yön isteği (ileri/geri/dur), durum makinesi
;                   güvenli sırayla uygular                          -> $K,D
;      X          : acil stop + kilit                                -> $K,X
;      R          : acil stop kilidini / alarmı sıfırla              -> $K,R
;    Hatalar: bilinmeyen tip $N,2; kilitliyken S veya D, kritik sıcaklıkta
;             S, acil stop butonu basılıyken R: $N,3;
;             yanlış uzunluk / alan / aralık (ör. $S,300) $N,4.
;    Alanların biçimi kilitten ÖNCE kontrol edilir: bozuk bir paket her
;    durumda $N,4 alır.
;------------------------------------------------------------------------------
cmd_execute:
    BANKSEL p_len               ; Bank 1
    movf    p_len, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    cx_bicim            ; boş gövde ("$*00")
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
    decf    p_len, w            ; uzunluk 1 olmalı
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_bicim
    return                      ; bekçi zaten sıfırlandı, yanıt yok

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
    ; Acil stop butonu hâlâ basılıysa kilit açılmaz ($N,3): buton basılıyken
    ; açılsaydı, bırakırken oluşan zıplama kenarları motoru hemen yeniden
    ; kilitlerdi; ayrıca basılı bir acil stop "hâlâ tehlike var" demektir.
    BANKSEL es_state            ; Bank 2
    movf    es_state, f
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_kilitli
    PAGESEL estop_release
    call    estop_release
    movlw   'R'
    PAGESEL send_ack
    goto    send_ack

    ; --- $S,ddd: 3 haneli ondalık -> 0-255 ----------------------------------
    ; Çarpma komutu yok: yüzler basamağı kadar 100, onlar kadar 10 eklenir.
    ; Yüzler 0-2 olmalı; toplamda 8 bit taşarsa (ör. 290) biçim hatası.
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
    ; Kritik sıcaklıkta yeni hız kabul edilmez ($N,3): kabul edilip saklansaydı
    ; motor soğuyunca kendiliğinden kalkardı. Soğuduktan sonra yeni $S gerekir.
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
    movwf   hedef_hiz           ; motor rampayla buna gider
    movlw   'S'
    PAGESEL send_ack
    goto    send_ack

    ; --- $D,F / $D,R / $D,S ----------------------------------------------------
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
    movlw   YON_ILERI           ; (MOVLW bayrakları değiştirmez)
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
    movwf   p_val               ; istenen yön deseni
    BANKSEL estop               ; Bank 0
    movf    estop, f
    btfss   STATUS, STATUS_Z_POSN
    goto    cx_kilitli
    BANKSEL p_val               ; Bank 1
    movf    p_val, w
    BANKSEL yon_istek           ; Bank 0
    movwf   yon_istek           ; pinleri durum makinesi güvenle değiştirir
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
; 15) PAKET OLUŞTURMA VE TELEMETRİ (PIC -> PC)
;
;    Her paket aynı kalıpla oluşturulur:
;      pkt_begin(uzunluk) : TX tamponunda paketin TAMAMI için yer var mı?
;                           Yoksa paket hiç başlatılmaz (pkt_skip = 1),
;                           tx_drop artar. '$' gönderilir, sağlama sıfırlanır.
;      pkt_put(karakter)  : karakteri gönder ve sağlamaya XOR'la
;      pkt_hex2 / pkt_dec3: 2 hex / 3 ondalık hane (pkt_put ile)
;      pkt_end            : "*CS\r\n"
;    Yer yoksa NEDEN bütün paket atlanıyor? Yarım bir paket PC'de bozuk paket
;    (sağlama hatası) olarak görünür ve sonraki paketi de bozabilir; bütün
;    bir paketi atlamak temizdir: PC sadece bir örneğin eksik olduğunu görür.
;    Ana döngü tampon boşalsın diye ASLA beklemez.
;    Paket uzunlukları sabittir (sayılar sabit hane sayısıyla yazılır), bu
;    yüzden gereken yer önceden bilinir (LEN_* sabitleri).
;
;    pkt_skip = 1 iken pkt_put / pkt_end hiçbir şey yapmaz; paket fonksiyonları
;    kendi içinde ayrıca kontrol gerektirmez.
;
;    Boş yer = (tx_tail - tx_head - 1) & 63. tx_tail'i kesme değiştirebilir
;    ama sadece ARTIRIR (yer açar); yani hesaplanan boş yer en kötü ihtimalle
;    gerçekten biraz azdır, asla fazla değildir: paketin sığması garantidir.
;------------------------------------------------------------------------------
pkt_begin:
    BANKSEL pkt_need            ; Bank 0
    movwf   pkt_need
    movf    tx_head, w
    subwf   tx_tail, w          ; W = tail - head
    addlw   0xFF                ; - 1 (bir yer hep boş: dolu/boş ayrımı)
    andlw   TXBUF_MASK
    movwf   pkt_free
    movf    pkt_need, w
    subwf   pkt_free, w         ; W = boş - gereken, C = 1 -> sığar
    btfss   STATUS, STATUS_C_POSN
    goto    pkt_drop
    clrf    pkt_skip
    clrf    pkt_cs
    movlw   '$'                 ; '$' sağlamaya dahil değil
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
    BANKSEL pkt_skip            ; Bank 0 (BANKSEL W'yi değiştirmez)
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

; W'deki bayt -> 2 hex karakter (pakete)
pkt_hex2:
    BANKSEL pkt_hexv            ; Bank 0
    movwf   pkt_hexv
    swapf   pkt_hexv, w         ; üst nibble alta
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

;    W'nin alt nibble'ı -> ASCII hex ('0'-'9', 'A'-'F').
;      addlw 0xF6 : W = n - 10, n >= 10 ise C = 1
;      C = 1 ise 7 ekle ('A' - '0' - 10 = 7), sonra 0x3A (= '0' + 10) ekle
hex_char:
    andlw   0x0F
    addlw   0xF6
    btfsc   STATUS, STATUS_C_POSN
    addlw   7
    addlw   0x3A
    return

;    W'deki sayıyı (0-255) 3 basamaklı ondalık olarak pakete yaz ("075").
;    Bölme komutu olmadığı için tekrarlı çıkarma: değer >= 100 oldukça 100
;    çıkar ve yüzler basamağını artır; sonra 10 için aynısı; kalan birlerdir.
pkt_dec3:
    BANKSEL dec_tmp             ; Bank 0
    movwf   dec_tmp
    clrf    dec_hund
    clrf    dec_tens
dec_100:
    movlw   100
    subwf   dec_tmp, w          ; W = tmp - 100, C = 1 ise sonuç >= 0
    btfss   STATUS, STATUS_C_POSN
    goto    dec_10
    movwf   dec_tmp
    incf    dec_hund, f
    goto    dec_100
dec_10:
    movlw   10
    subwf   dec_tmp, w          ; W = tmp - 10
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
    movf    dec_tmp, w          ; kalan = birler basamağı
    addlw   '0'
    goto    pkt_put

;------------------------------------------------------------------------------
;    YANITLAR:  $K,<tip>*CC  (alındı)   $N,<kod>*CC  (reddedildi)
;------------------------------------------------------------------------------
send_ack:                       ; W = komut tipi ('S', 'D', 'X', 'R')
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
;    $V,xxxx,yyyy,zzzz  (her 10 ms) - ham ivme X/Y/Z, 16 bit işaretli, hex
;    Sensör yokken (sensor_ok = 0) değerler 0000'dır; geçerliliği PC $T'nin
;    bayrak bit0'ından anlar.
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
;    $T,ttt,hhh,D,ss,ff  (her 100 ms)
;      ttt : ham sıcaklık ADC (000-255)    hhh : anlık hız (000-255)
;      D   : uygulanmış yön F/R/S/B (B = fren, acil stop)
;      ss  : durum kodu (status_code): 40 acil stop > 30 kritik sıcaklık >
;            10 sıcaklık uyarısı > 20 bağlantı koptu > 11 sensör yok >
;            00-03 motor durum makinesi (00 çalışıyor, 01 yavaşlıyor,
;            02 bekliyor, 03 hızlanıyor)
;      ff  : bayraklar  bit0 sensor_ok, bit1 bağlantı koptu, bit2 acil stop,
;            bit3 aşırı sıcaklık (uyarı veya kritik), bit4 son $T'den beri
;            paket atlandı (bildirilince temizlenir)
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
    return                      ; atlandı (txdrop_flag yine 1 kaldı)
    clrf    txdrop_flag         ; bu $T ile bildirildi
    movlw   'T'
    call    pkt_put
    movlw   ','
    call    pkt_put
    BANKSEL temp_avg            ; Bank 0
    movf    temp_avg, w         ; son 4 ölçümün ortalaması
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
    call    status_code         ; ss: öncelikli durum kodu
    call    pkt_hex2
    movlw   ','
    call    pkt_put
    BANKSEL t_flags             ; Bank 0
    movf    t_flags, w
    call    pkt_hex2
    goto    pkt_end

; ss durum kodu (W), öncelik sırasıyla; birden fazla durum varsa en
; önemlisi yazılır (PC bayrak alanından diğerlerini de görür):
;   40 acil stop > 30 kritik sıcaklık > 10 sıcaklık uyarısı
;   > 20 bağlantı koptu > 11 sensör yok > 00-03 motor durum makinesi
; (Kodlar önem sırasında değil kategoriye göre numaralı: 1x sıcaklık /
;  sensör, 2x haberleşme, 3x-4x durduran durumlar. Sıralamayı bu kod verir.)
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
    movf    motor_durum, w      ; normal: 00-03
    return

; Uygulanmış yön (yon_aktif) -> 'F' / 'R' / 'B' / 'S'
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
;    $E,aa,bb,cc,dd  (her 1 s) - hata sayaçları, her biri 255'te durur
;      aa : sağlama hatası (err_cs)
;      bb : UART alım hataları = OERR + FERR + RX tampon taşması
;      cc : I2C hataları (i2c_err)
;      dd : yer olmadığı için atlanan paketler (tx_drop)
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
    movlw   0xFF                ; toplam 255'i aştı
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
; 16) TIMER1 KURULUMU
;    T1CON: T1CKPS = 00 (1:1 ön bölücü, neden: bkz. 3b), T1OSCEN = 0,
;    TMR1CS = 0 (iç saat Fosc/4), TMR1ON = 1. Sayaç 0x63C0'dan başlar, ilk
;    kesme 10 ms sonra.
;------------------------------------------------------------------------------
timer1_init:
    BANKSEL T1CON               ; Bank 0
    clrf    T1CON               ; önce durdur
    movlw   high(T1_RELOAD)
    movwf   TMR1H
    movlw   low(T1_RELOAD)
    movwf   TMR1L
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_TMR1IF_POSN  ; eski bayrağı temizle
    BANKSEL PIE1                ; Bank 1
    bsf     PIE1, PIE1_TMR1IE_POSN  ; Timer1 kesmesi izni
    BANKSEL T1CON               ; Bank 0
    movlw   (0 << T1CON_T1CKPS_POSN) | (1 << T1CON_TMR1ON_POSN)
    movwf   T1CON               ; 1:1, iç saat, çalış
    return

;------------------------------------------------------------------------------
; 17) ADC KURULUMU VE OKUMA
;
;    ADCON1 = 0b0000_1110:
;      ADFM  = 0     : sola yaslı sonuç; 10 bitin üst 8 biti ADRESH'te.
;                      8 bit çözünürlük yeterli olduğu için sadece ADRESH
;                      okunur (alt 2 bit ADRESL'de kalır, atılır).
;      ADCS2 = 0     : (ADCON0'daki ADCS1:ADCS0 ile birlikte saat seçimi)
;      PCFG  = 1110  : sadece AN0 analog, diğer tüm PORTA/PORTE pinleri
;                      dijital; referans VDD/VSS.
;    ADCON0 = 0b1000_0001:
;      ADCS1:0 = 10  : ADC saati Fosc/32
;      CHS     = 000 : kanal AN0
;      ADON    = 1   : ADC modülü açık
;
;    ADC SAATİ HESABI:
;      Tad = 32 / Fosc = 32 / 16 MHz = 2 µs
;      Datasheet en küçük Tad = 1,6 µs  ->  2 µs ≥ 1,6 µs, uygun.
;      (Fosc/16 seçilseydi Tad = 1 µs olurdu, sınırın altında kalırdı.)
;      Bir dönüşüm 12 Tad = 24 µs sürer.
;
;    KANAL HAZIRLIK (ACQUISITION) SÜRESİ:
;    Kanal seçildikten (veya önceki dönüşüm bittikten) sonra ADC'nin içindeki
;    örnekleme kondansatörünün giriş gerilimine dolması gerekir. Datasheet
;    tipik olarak ~20 µs önerir. 27 x 3 çevrim = 81 çevrim = 20,25 µs.
;
;    BU KISA BEKLEME NEDEN ZARARSIZ?
;    Hazırlık (~20 µs) + dönüşüm (24 µs) ≈ 45 µs, 100 ms'de bir yapılır.
;    Bu, 10 ms'lik görev diliminin %0,5'i bile değildir. Ayrıca kesmeler
;    açık kalır: bu sırada Timer1 tick'i veya USART baytı gelirse kesme onu
;    hemen kaydeder (bir USART baytı 260 µs sürer, 45 µs'de en fazla 1 bayt
;    gelir ve donanım FIFO'su 2 bayt tutar). Şartnamenin yasakladığı şey
;    milisaniyeler süren gecikme döngüleridir; bu mikro saniyelik bir bekleme.
;------------------------------------------------------------------------------
adc_init:
    BANKSEL TRISA               ; Bank 1
    bsf     TRISA, 0            ; RA0/AN0 = giriş
    BANKSEL ADCON1              ; Bank 1
    movlw   0x0E                ; ADFM=0 (sola yaslı), PCFG=1110 (sadece AN0)
    movwf   ADCON1
    BANKSEL ADCON0              ; Bank 0
    movlw   (2 << ADCON0_ADCS_POSN) | (1 << ADCON0_ADON_POSN)
    movwf   ADCON0              ; Fosc/32, kanal AN0, ADC açık
    return

adc_read:
    ; --- Kanal hazırlık süresi (~20 µs) ------------------------------------
    BANKSEL adc_wait            ; Bank 0
    movlw   ADC_ACQ_LOOPS
    movwf   adc_wait
adc_acq:
    decfsz  adc_wait, f         ; 27 x 3 çevrim ≈ 20 µs
    goto    adc_acq

    ; --- Dönüşümü başlat ve bitmesini bekle (24 µs) ------------------------
    BANKSEL ADCON0              ; Bank 0
    bsf     ADCON0, ADCON0_GO_nDONE_POSN    ; GO = 1 -> dönüşüm başlar
adc_busy:
    btfsc   ADCON0, ADCON0_GO_nDONE_POSN    ; GO = 0 olunca dönüşüm bitti
    goto    adc_busy

    ; --- Sonucu al (sola yaslı: üst 8 bit ADRESH'te) -----------------------
    BANKSEL ADRESH              ; Bank 0
    movf    ADRESH, w
    BANKSEL adc_value           ; Bank 0
    movwf   adc_value
    return

;------------------------------------------------------------------------------
; 18) USART KURULUMU
;    - TRISC: RC6/TX çıkış, RC7/RX giriş.
;      (Not: datasheet "SPEN=1 iken USART pinleri kendisi kontrol eder" der ve
;       iki biti de 1 yapmayı önerir; TX'i çıkış yapmak da çalışır ve
;       pinin yönünü açıkça belgelemiş olur.)
;    - SPBRG = 25, TXSTA: BRGH = 1 (yüksek hız), SYNC = 0 (asenkron),
;      TXEN = 1 (verici açık), TX9 = 0 (8 bit)
;    - RCSTA: SPEN = 1 (seri port açık), CREN = 1 (sürekli alım),
;      RX9 = 0 (8 bit)  ->  8N1
;    - RCIE: alım kesmesi izni (PEIE ve GIE main'de açılır)
;    - TXIE: gönderim kesmesi BAŞTA KAPALI; tampona ilk bayt konunca açılır
;------------------------------------------------------------------------------
uart_init:
    ; --- Tampon indekslerini ve sayaçları sıfırla -------------------------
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
    clrf    p_state             ; ayrıştırıcı '$' bekliyor

    ; --- Pin yönleri -----------------------------------------------------
    BANKSEL TRISC               ; Bank 1
    bcf     TRISC, TX_PIN       ; RC6/TX = çıkış
    bsf     TRISC, RX_PIN       ; RC7/RX = giriş

    ; --- Baud hızı ve verici ---------------------------------------------
    BANKSEL SPBRG               ; Bank 1
    movlw   SPBRG_VAL
    movwf   SPBRG
    BANKSEL TXSTA               ; Bank 1
    movlw   (1 << TXSTA_TXEN_POSN) | (1 << TXSTA_BRGH_POSN)
    movwf   TXSTA               ; TXEN=1, BRGH=1, SYNC=0, TX9=0

    ; --- Alıcı -----------------------------------------------------------
    BANKSEL RCSTA               ; Bank 0
    movlw   (1 << RCSTA_SPEN_POSN) | (1 << RCSTA_CREN_POSN)
    movwf   RCSTA               ; SPEN=1, CREN=1, RX9=0

    ; --- Alım kesmesi izni -----------------------------------------------
    BANKSEL PIE1                ; Bank 1
    bsf     PIE1, PIE1_RCIE_POSN
    return

;------------------------------------------------------------------------------
; 19) BİR BAYTI TX TAMPONUNA KOY (W'deki bayt)
;    Bayt Bank 2'deki tx_buf[tx_head]'e yazılır, tx_head ilerletilir ve TXIE
;    açılır; baytı hatta kesme (bölüm 7f) çıkarır. Ana program hiç beklemez.
;    Boş yer kontrolü burada YAPILMAZ: tampona sadece paket fonksiyonları
;    yazar ve pkt_begin paketin tamamına yer olduğunu önceden garanti eder.
;    Sıra önemli: önce veri ve tx_head yazılır, EN SON TXIE açılır. Kesme tam
;    arada gelip tamponu boş görüp TXIE'yi kapatsa bile, hemen ardından
;    gelen 'bsf TXIE' gönderimi yeniden başlatır; hiçbir bayt takılı kalmaz.
;------------------------------------------------------------------------------
tx_putc:
    BANKSEL tx_byte             ; Bank 0 (BANKSEL W'yi değiştirmez)
    movwf   tx_byte
    movf    tx_head, w
    addlw   low(tx_buf)         ; FSR = &tx_buf[head] (Bank 2)
    movwf   FSR
    bsf     STATUS, STATUS_IRP_POSN ; dolaylı adresleme Bank 2/3
    movf    tx_byte, w
    movwf   INDF
    bcf     STATUS, STATUS_IRP_POSN ; varsayılana (Bank 0/1) dön
    incf    tx_head, w
    andlw   TXBUF_MASK
    movwf   tx_head
    BANKSEL PIE1                ; Bank 1
    bsf     PIE1, PIE1_TXIE_POSN    ; kesme gönderimi başlatsın
    return

;------------------------------------------------------------------------------
; 20) AÇILIŞ PAKETİ: $I,MOTOR TEST v0.3*CC
;    Gövde tablodan karakter karakter alınır (0 gelince biter).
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
    iorlw   0                   ; W'yi değiştirmeden Z bayrağını ayarla
    btfsc   STATUS, STATUS_Z_POSN
    goto    info_end            ; 0 = mesaj sonu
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
;    MESAJ TABLOSU (program belleğinde, RETLW ile)
;    PIC16'da program belleğindeki sabit veriyi okumanın klasik yolu:
;    PCL'ye (tablo başı + indeks) yazarak "hesaplanmış GOTO" yapmak.
;    Her satır 'retlw karakter' olduğu için W = karakter olarak geri döner.
;    PCL sadece 8 bit olduğundan, tablo 256 word sınırını geçerse PCLATH'in
;    de artırılması gerekir; bunu taşma (Carry) bayrağıyla yapıyoruz.
;------------------------------------------------------------------------------
msg_get:
    BANKSEL main_byte           ; Bank 0
    movwf   main_byte           ; indeksi geçici olarak sakla
    movlw   high(msg_table)
    movwf   PCLATH              ; tablonun üst adres baytı
    movf    main_byte, w
    addlw   low(msg_table)      ; alt bayt + indeks
    btfsc   STATUS, STATUS_C_POSN
    incf    PCLATH, f           ; 256 sınırı aşıldıysa üst baytı artır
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
    retlw   '0'
    retlw   '.'
    retlw   '3'
    retlw   0                   ; mesaj sonu

;==============================================================================
; 21) I2C (MSSP) KURULUMU VE HAT KURTARMA
;
;    MSSP AYARLARI
;      SSPCON  = 0x28 : SSPEN = 1 (modül açık, RC3/RC4 MSSP'ye bağlanır),
;                       SSPM = 1000 (I2C master, saat = Fosc/(4*(SSPADD+1)))
;      SSPADD  = 39   : 16 MHz / (4 x 100 kHz) - 1 = 39 -> SCL = 100 kHz
;      SSPSTAT = 0xC0 :
;        SMP = 1 : slew rate kontrolü KAPALI. Slew kontrolü sadece 400 kHz
;                  hızlı mod için tasarlanmıştır; 100 kHz standart modda
;                  datasheet kapalı olmasını ister.
;        CKE = 1 : SMBus giriş seviyeleri. Normal I2C modunda PIC "1"
;                  seviyesi için VIH = 0,7 x VDD = 3,5 V ister. GY-521'in
;                  pull-up dirençleri modül üzerindeki 3,3 V regülatöre bağlı
;                  olabilir: o zaman hat en fazla 3,3 V'a çıkar ve PIC
;                  ACK/veri bitlerini güvenilir okuyamaz (3,3 < 3,5 V).
;                  SMBus seviyelerinde eşik ~2,1 V'tur; 3,3 V rahatça "1"
;                  sayılır, 0,8 V altı "0". Böylece seviye dönüştürücü
;                  gerekmez. (Hatlar açık-kollektör olduğu için PIC hatta
;                  hiç 5 V basmaz; sadece 0'a çeker, yani sensör de zarar görmez.)
;      TRISC3 = TRISC4 = 1 : I2C modunda MSSP pinleri kendisi sürer; datasheet
;                  iki pinin de giriş olarak ayarlanmasını ister.
;
;    HAT KURTARMA (I2C bus recovery)
;      Neden gerekli? PIC bir okuma ortasında resetlenirse (ör. programlama,
;      brown-out, buton) sensör o an SDA'yı 0'a çekiyor olabilir: bir veri
;      bitini gönderiyordur ve SCL'nin gelmesini bekler. Sensörün reset ucu
;      yok; PIC yeniden başlasa da sensör SDA'yı bırakmaz. SDA 0'dayken
;      master START üretemez (hat meşgul / çarpışma) ve iletişim hiç açılmaz.
;      Çözüm (I2C spesifikasyonu, bölüm 3.1.16): SCL'yi 9 kez tıklat. Sensör
;      yarım kalan baytın kalan bitlerini gönderir; 9. darbede ACK bekler,
;      gelmeyince (SDA bizde 1) işlemi bırakır ve SDA'yı serbest bırakır.
;      Ardından bir STOP koşulu ile hat temiz duruma getirilir.
;      Pinleri açık-kollektör gibi sürmek için PORTC latch'i 0 tutulur ve
;      sadece TRIS değiştirilir: TRIS = 0 -> pin 0'a çekilir, TRIS = 1 ->
;      pin bırakılır ve pull-up 1 yapar. Böylece PIC hatta asla 5 V basmaz.
;      (PORTC'ye bcf yapmak oku-değiştir-yaz'dır; ama RC2/RC6 çevre birimine
;      bağlı, diğer PORTC pinleri giriş olduğu için yan etkisi yoktur.)
;==============================================================================
; Tüm I2C değişkenlerini sıfırla ve hattı hazırla (açılışta bir kez).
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
    goto    i2c_bus_init        ; oradan geri dön

; MSSP'yi kapat, gerekiyorsa hattı kurtar, MSSP'yi baştan kur.
; Dönüş: W = 0 hat serbest, W = 1 SDA hâlâ 0'da takılı.
; Hem açılışta hem de her I2C hatasından sonra (modül sıfırlama) çağrılır.
i2c_bus_init:
    BANKSEL SSPCON              ; Bank 0
    clrf    SSPCON              ; SSPEN = 0: modül kapalı, pinler GPIO
    BANKSEL SSPCON2             ; Bank 1
    clrf    SSPCON2             ; yarım kalmış SEN/RSEN/PEN/RCEN/ACKEN iptal
    BANKSEL PORTC               ; Bank 0
    bcf     PORTC, SCL_PIN      ; latch = 0 (açık-kollektör taklidi)
    bcf     PORTC, SDA_PIN
    BANKSEL TRISC               ; Bank 1
    bsf     TRISC, SCL_PIN      ; iki hat da bırakılmış (pull-up 1 yapar)
    bsf     TRISC, SDA_PIN

    PAGESEL i2c_bus_recover
    call    i2c_bus_recover     ; W = 0 serbest / 1 takılı
    movwf   i2c_to_l            ; sonucu sakla (ortak RAM, bank fark etmez)

    BANKSEL SSPADD              ; Bank 1
    movlw   I2C_SSPADD
    movwf   SSPADD              ; 100 kHz
    BANKSEL SSPSTAT             ; Bank 1
    movlw   (1 << SSPSTAT_SMP_POSN) | (1 << SSPSTAT_CKE_POSN)
    movwf   SSPSTAT             ; SMP = 1, CKE = 1 (0xC0)
    BANKSEL SSPCON              ; Bank 0
    movlw   (1 << SSPCON_SSPEN_POSN) | 0x08
    movwf   SSPCON              ; SSPEN = 1, SSPM = 1000: I2C master (0x28)
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL PIR2                ; Bank 0
    bcf     PIR2, PIR2_BCLIF_POSN
    movf    i2c_to_l, w         ; kurtarma sonucu
    return

; SDA 0'da takılıysa SCL'yi en fazla 9 kez tıklat, sonra STOP üret.
; Dönüş: W = 0 SDA serbest, W = 1 SDA hâlâ 0.
i2c_bus_recover:
    BANKSEL PORTC               ; Bank 0
    btfsc   PORTC, SDA_PIN
    retlw   0                   ; SDA = 1: hat serbest, kurtarma gerekmez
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
    bsf     TRISC, SCL_PIN      ; SCL bırakıldı -> 1
    call    i2c_half_bit
    PAGESEL rec_clock
    BANKSEL PORTC               ; Bank 0
    btfsc   PORTC, SDA_PIN
    goto    rec_stop            ; sensör SDA'yı bıraktı, darbe yeter
    BANKSEL i2c_cnt             ; Bank 0
    decfsz  i2c_cnt, f
    goto    rec_clock
rec_stop:
    ; STOP: SCL = 1 iken SDA'nın 0 -> 1 geçişi. Önce SCL = 0, SDA = 0;
    ; sonra SCL = 1, en son SDA = 1.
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
    retlw   1                   ; hâlâ takılı (kısa devre / bozuk sensör?)

; Yarım bit beklemesi: call + return 4 + movlw/movwf 2 + 5 x 3 çevrim
; = ~21 çevrim ≈ 5,2 µs. TRIS değiştirme ve SDA kontrolü de eklenince
; simülatörde ölçülen darbe: 0 süresi 6,25 µs, 1 süresi 8,5 µs (~68 kHz).
; I2C standart modun alt sınırlarının (tLOW >= 4,7 µs, tHIGH >= 4,0 µs)
; üstünde; kurtarmada daha yavaş saat sorun değildir.
i2c_half_bit:
    movlw   5
    movwf   i2c_to_h            ; ortak RAM: bank fark etmez
hb_loop:
    decfsz  i2c_to_h, f
    goto    hb_loop
    return

;==============================================================================
; 22) I2C TEMEL FONKSİYONLARI (zaman aşımlı)
;
;    Hiçbir bekleme sonsuz değil. Her bekleme döngüsü i2c_to_h:i2c_to_l
;    sayacını azaltır; sayaç biterse vazgeçer ve hata döner. Sensör takılı
;    değilse, kablo koptuysa veya bir hat 0'da kaldıysa PIC en fazla
;    ~2 ms bekler; motor, UART ve diğer görevler çalışmaya devam eder.
;      Döngü: BANKSEL (2) + movf + andwf + btfsc + decfsz + goto (2) = 8 çevrim
;      En uzun bekleme: I2C_TO_OUTER x 256 x 8 = 4 x 256 x 8 = 8192 çevrim
;                       = 2,05 ms  (normal bir bayt 90 µs sürer, 20 katı pay)
;
;    DÖNÜŞ KURALI: Her fonksiyon W'de durum döner:
;      0 = başarılı, 1 = zaman aşımı, 2 = NACK (sensör cevap vermedi),
;      3 = yanlış kimlik (WHO_AM_I), 4 = hat çarpışması (BCLIF)
;    Çağıran 'iorlw 0' ile Z bayrağını ayarlar; Z = 0 ise hatayı W'de
;    taşıyarak hemen 'return' eder. En üstte (sensor_task / mpu_init)
;    hata i2c_fail ile işlenir.
;
;    Her işlem aynı kalıbı izler: SSPIF'i temizle, işlemi başlat (SEN, RSEN,
;    PEN, RCEN, ACKEN biti veya SSPBUF'a yazma), işlem bitene kadar bekle.
;    SEN/RSEN/PEN/RCEN/ACKEN bitleri donanım işlemi bitirince kendiliğinden
;    0 olur: i2c_wait_con2 bu biti bekler. Yazmada ise SSPIF beklenir
;    (bayt + ACK biti gönderilince 1 olur).
;==============================================================================
; START koşulu: SCL = 1 iken SDA 1 -> 0
i2c_start:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_SEN_POSN
    movlw   1 << SSPCON2_SEN_POSN
    goto    i2c_wait_con2

; Tekrarlanan START: yazmadan okumaya geçerken hattı bırakmadan yeni START
i2c_restart:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_RSEN_POSN
    movlw   1 << SSPCON2_RSEN_POSN
    goto    i2c_wait_con2

; STOP koşulu: SCL = 1 iken SDA 0 -> 1
i2c_stop:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_PEN_POSN
    movlw   1 << SSPCON2_PEN_POSN
    goto    i2c_wait_con2

; W'deki baytı gönder, slave'in ACK'ini kontrol et.
; Dönüş: 0 ACK geldi, 1 zaman aşımı, 2 NACK, 4 çarpışma
i2c_write:
    BANKSEL PIR1                ; Bank 0 (BANKSEL W'yi değiştirmez)
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPBUF              ; Bank 0
    movwf   SSPBUF              ; gönderim başlar
    PAGESEL i2c_wait_if
    call    i2c_wait_if         ; bayt + 9. (ACK) bit bitene kadar bekle
    PAGESEL i2c_write
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return                      ; zaman aşımı / çarpışma (W'de)
    BANKSEL SSPCON2             ; Bank 1
    btfsc   SSPCON2, SSPCON2_ACKSTAT_POSN
    retlw   2                   ; ACKSTAT = 1: NACK, kimse cevap vermedi
    retlw   0

; Bir bayt oku. i2c_ack = 0 ise ACK (devamı gelecek), 1 ise NACK (son bayt)
; gönder. Okunan bayt i2c_data'ya yazılır. Dönüş: 0 / 1 / 4
i2c_read:
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_RCEN_POSN  ; 8 saat darbesi üret, baytı al
    movlw   1 << SSPCON2_RCEN_POSN
    PAGESEL i2c_wait_con2
    call    i2c_wait_con2       ; RCEN donanımca 0 olunca bayt hazır
    PAGESEL i2c_read
    iorlw   0
    btfss   STATUS, STATUS_Z_POSN
    return
    BANKSEL SSPBUF              ; Bank 0
    movf    SSPBUF, w           ; okumak BF'yi de temizler
    BANKSEL i2c_data            ; Bank 0
    movwf   i2c_data

    ; --- ACK / NACK gönder ------------------------------------------------
    ; Son baytta NACK, slave'e "yeter" demektir; aksi halde slave bir sonraki
    ; baytı göndermek için SDA'yı tutmaya devam eder ve STOP üretilemez.
    movf    i2c_ack, w          ; Z = 1 -> ACK
    BANKSEL SSPCON2             ; Bank 1 (BANKSEL Z'yi değiştirmez)
    bcf     SSPCON2, SSPCON2_ACKDT_POSN     ; ACKDT = 0: ACK
    btfss   STATUS, STATUS_Z_POSN
    bsf     SSPCON2, SSPCON2_ACKDT_POSN     ; ACKDT = 1: NACK
    BANKSEL PIR1                ; Bank 0
    bcf     PIR1, PIR1_SSPIF_POSN
    BANKSEL SSPCON2             ; Bank 1
    bsf     SSPCON2, SSPCON2_ACKEN_POSN     ; ACK/NACK bitini gönder
    movlw   1 << SSPCON2_ACKEN_POSN
    goto    i2c_wait_con2

; W'deki maskeyle seçilen SSPCON2 biti 0 olana kadar bekle (zaman aşımlı).
; Dönüş: 0 tamam, 1 zaman aşımı, 4 çarpışma
i2c_wait_con2:
    movwf   i2c_mask            ; ortak RAM
    movlw   I2C_TO_OUTER
    movwf   i2c_to_h
    clrf    i2c_to_l            ; 256 iç tur
wc2_loop:
    BANKSEL SSPCON2             ; Bank 1
    movf    SSPCON2, w
    andwf   i2c_mask, w         ; Z = 1 -> bit 0 oldu, işlem bitti
    btfsc   STATUS, STATUS_Z_POSN
    goto    i2c_bcl_check
    decfsz  i2c_to_l, f
    goto    wc2_loop
    decfsz  i2c_to_h, f
    goto    wc2_loop
    retlw   1                   ; ZAMAN AŞIMI

; SSPIF 1 olana kadar bekle (zaman aşımlı). Dönüş: 0 / 1 / 4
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
    retlw   1                   ; ZAMAN AŞIMI

; İşlem bitti; ama hat çarpışması (BCLIF) olduysa işlem aslında yapılmadı.
; (Ör. SDA 0'da takılıyken START: donanım SEN'i temizler, BCLIF'i kurar.)
i2c_bcl_check:
    BANKSEL PIR2                ; Bank 0
    btfsc   PIR2, PIR2_BCLIF_POSN
    retlw   4
    retlw   0

;==============================================================================
; 23) MPU6050 SÜRÜCÜSÜ
;
;    BAŞLATMA (mpu_init)
;      1) WHO_AM_I (0x75) oku: 0x68 değilse doğru sensör değil / hat bozuk.
;      2) PWR_MGMT_1 (0x6B) = 0x01: sensör açılışta uykudadır (SLEEP = 1);
;         bu yazma onu uyandırır. Saat kaynağı X ekseni jiroskop PLL'i:
;         dahili 8 MHz osilatörden daha kararlıdır, datasheet bunu önerir.
;         (EEE dokümanı 0x00 diyor; 0x00 da uyandırır ama dahili osilatörü
;         seçer. Uyandırma işlevi aynıdır.)
;      3) CONFIG (0x1A) = 0x03: dijital alçak geçiren filtre (DLPF), ivme
;         bant genişliği ~44 Hz (gecikme 4,9 ms). Neden: biz 100 Hz'de
;         örnekliyoruz; Nyquist sınırı 50 Hz. Motor titreşimi 50 Hz'in çok
;         üstünde bileşenler içerir (130 motor binlerce rpm döner). Filtresiz
;         okursak bu yüksek frekanslar 0-50 Hz bandına "katlanır" (aliasing)
;         ve var olmayan yavaş salınımlar gibi görünür. 44 Hz filtre bunları
;         örneklemeden önce bastırır.
;      4) ACCEL_CONFIG (0x1C) = 0x08: AFS_SEL = 1 -> ±4 g, 8192 LSB/g.
;         ±2 g titreşim tepelerinde doyabilir; ±4 g yeterli çözünürlük ve pay.
;
;    OKUMA (mpu_read_accel, her 10 ms)
;      ACCEL_XOUT_H (0x3B)'den başlayarak 6 bayt tek seferde (burst):
;        X_H X_L Y_H Y_L Z_H Z_L. Sensör yazmaç adresini kendisi artırır.
;      Burst okumanın ikinci faydası: MPU6050 bir okuma süresince çıkış
;      yazmaçlarını dondurur; X, Y, Z aynı örneğe ait olur.
;      SÜRE (100 kHz, bit = 10 µs):
;        START                        ~1 bit
;        adres+W (0xD0) + ACK          9 bit
;        yazmaç 0x3B + ACK             9 bit
;        RESTART                     ~1,5 bit
;        adres+R (0xD1) + ACK          9 bit
;        6 veri baytı x (8 + ACK)     54 bit
;        STOP                         ~1 bit
;        toplam ~85 bit x 10 µs ≈ 0,85 ms + yazılım payı ≈ 0,9 ms
;      10 ms'lik dilimin ~%9'u: buton, motor ve diğer görevlere bol zaman kalır.
;
;    HATA YÖNETİMİ (i2c_fail)
;      Herhangi bir adımda zaman aşımı / NACK / çarpışma olursa:
;        sensor_ok = 0, i2c_err++ (255'te durur), ivme değerleri 0,
;        MSSP sıfırlanır (gerekirse hat kurtarılır),
;        i2c_retry = 100 -> sensor_task 1 s sonra mpu_init'i yeniden dener.
;==============================================================================
; Her 10 ms (task_10ms'den)
sensor_task:
    BANKSEL sensor_ok           ; Bank 0
    movf    sensor_ok, f
    btfsc   STATUS, STATUS_Z_POSN
    goto    st_retry
    PAGESEL mpu_read_accel      ; sensör çalışıyor: ivmeyi oku
    call    mpu_read_accel
    PAGESEL sensor_task
    iorlw   0
    btfsc   STATUS, STATUS_Z_POSN
    return                      ; okuma başarılı
    PAGESEL i2c_fail
    goto    i2c_fail            ; hata: W'deki kodla işle
st_retry:
    BANKSEL i2c_retry           ; Bank 0
    decfsz  i2c_retry, f        ; 1 s doldu mu?
    return
    ; (Deneme ~2,3 ms sürer; LED'ler task_10ms'in başında yazıldığı için
    ;  yanıp sönme zamanlamasını etkilemez.)
st_try:
    PAGESEL mpu_init
    goto    mpu_init            ; yeniden başlatmayı dene

; MPU6050'yi başlat. Başarılıysa sensor_ok = 1, değilse i2c_fail.
mpu_init:
    ; 1) WHO_AM_I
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
    movlw   3                   ; olası hata kodu: yanlış kimlik
    btfss   STATUS, STATUS_Z_POSN
    goto    mi_fail

    ; 2) PWR_MGMT_1 = 0x01, 3) CONFIG = 0x03, 4) ACCEL_CONFIG = 0x08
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

; I2C hatası (W = hata kodu): sensörü "yok" say, modülü sıfırla, 1 s sonra
; yeniden dene. Dönüş: W = hata kodu (çağıran bilgi için kullanabilir).
i2c_fail:
    BANKSEL cmd_tmp             ; Bank 0
    movwf   cmd_tmp             ; hata kodunu sakla (cmd_tmp sadece komutta
                                ; geçici, burada boş)
    movwf   i2c_last            ; teşhis: son hata kodu
    clrf    sensor_ok
    incfsz  i2c_err, w          ; 255'te dur (taşıp 0 olmasın)
    movwf   i2c_err
    movlw   I2C_RETRY_TICKS
    movwf   i2c_retry
    PAGESEL accel_clear
    call    accel_clear         ; eski veri gösterilmesin
    PAGESEL i2c_bus_init
    call    i2c_bus_init        ; MSSP sıfırla + gerekirse hat kurtar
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

; 6 baytlık burst okuma, sonucu accel_x/y/z'ye kopyala. Dönüş: hata kodu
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
    return                      ; hata: değerler değişmez, kod W'de
    ; Tamamı başarıyla okunduysa kopyala (yarım okuma değerleri bozmasın)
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
    goto    i2c_stop            ; STOP'un sonucu döner

; i2c_reg'den başlayarak i2c_cnt bayt oku, i2c_buf'a yaz:
; [START][0xD0][reg][RESTART][0xD1][veri ACK]...[son veri NACK][STOP]
; Dönüş: hata kodu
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

    ; FSR = i2c_buf (Bank 0, IRP = 0). Kesme FSR'yi saklayıp geri yüklediği
    ; için okuma sırasında gelen kesme FSR'yi bozmaz.
    bcf     STATUS, STATUS_IRP_POSN
    movlw   low(i2c_buf)
    movwf   FSR
mr_loop:
    BANKSEL i2c_cnt             ; Bank 0
    clrf    i2c_ack             ; varsayılan: ACK
    decf    i2c_cnt, w          ; son bayt mı? (cnt == 1)
    btfsc   STATUS, STATUS_Z_POSN
    incf    i2c_ack, f          ; evet -> NACK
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
