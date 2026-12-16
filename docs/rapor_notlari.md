# Rapor Notları – Endüstriyel Motor Test İstasyonu

Rapor (en fazla 8 sayfa) için ham malzeme. Firmware v0.3, `firmware/src/main.asm` (saf Assembly, pic-as).
Ayrıntılar: protokol [PROTOCOL.md](PROTOCOL.md), lab testleri [HARDWARE_TEST.md](HARDWARE_TEST.md), kodun bölüm haritası
`firmware/src/main.asm` başındaki İÇİNDEKİLER.

## 1. Donanım ve pin bağlantı tablosu

PIC16F877A (40 pin DIP), 5 V, 16 MHz kristal (HS modu) → Fcy = 4 MHz, Tcy = 250 ns.

| PIC pini | No | Bağlantı | Yön | Görev |
|---|---|---|---|---|
| RC6/TX | 25 | USB-UART RX | çıkış | PIC → PC telemetri (38400 8N1) |
| RC7/RX | 26 | USB-UART TX | giriş | PC → PIC komut |
| RC3/SCL | 18 | MPU6050 SCL | I2C | I2C saat (100 kHz) |
| RC4/SDA | 23 | MPU6050 SDA | I2C | I2C veri, adres 0x68 (AD0 = GND) |
| RC2/CCP1 | 17 | L298N ENA | çıkış | PWM motor hızı (15,6 kHz) |
| RD0 | 19 | L298N IN1 | çıkış | Yön 1 |
| RD1 | 20 | L298N IN2 | çıkış | Yön 2 |
| RD2 | 21 | Kırmızı LED (330 Ω) | çıkış | Acil stop / sıcaklık / bağlantı durumu |
| RD3 | 22 | Yeşil LED (önerildi) | çıkış | Normal çalışma |
| RD4 | 27 | Sarı LED (önerildi) | çıkış | Herhangi bir uyarı |
| RA0/AN0 | 2 | NTC modülü AO | analog giriş | Motor sıcaklığı (ADC) |
| RB0/INT | 33 | Buton 1 (10k pull-down) | giriş, kesme | Acil stop (yükselen kenar) |
| RB1 | 34 | Buton 2 (10k pull-down) | giriş | Yön değiştir |
| MCLR | 1 | 10k → VDD, PICkit | | Reset / programlama |
| OSC1/OSC2 | 13/14 | 16 MHz kristal + 2 yük kondansatörü (EEE dokümanındaki değer) | | Saat |

Zorunlu birimlerin karşılığı: USART (PC), I2C (MPU6050, ikincil seri port), ADC (NTC), PWM (CCP1 + Timer2),
Timer1 kesmesi (10 ms), GPIO giriş 2 (RB0, RB1), GPIO çıkış 3-5 (RD0-RD4).

Motor: 130 tipi fırçalı DC, 3-6 V; L298N'ye ayrı 7,4-9 V besleme (L298N ~2 V düşürür). Tüm GND'ler ortak.

## 2. Yazılım mimarisi

### 2.1 Genel yapı
- **Ana döngü hiç beklemez.** Her turda: (1) acil stop kesmesi geldiyse kilidi kur (`estop_service`),
  (2) RX tamponundan bir baytı paket ayrıştırıcısına ver (`parser_service`), (3) Timer1'in saydığı
  yeni bir 10 ms dilimi varsa zamanı gelen görevleri çalıştır.
- Uzun gecikme döngüsü yok; sabit periyotlu her iş Timer1 tick'ine bağlı.
- USART alım ve gönderimi kesmeyle **halka tamponlar** üzerinden (RX 32 bayt Bank 1, TX 64 bayt Bank 2).
  Ana döngü UART'ı hiç beklemez; tamponda yer yoksa paket bütün olarak atlanır.

### 2.2 Kesme kaynakları (tek vektör 0x0004, öncelik sırasıyla)

| Kaynak | Bayrak | Kesmede yapılan | Neden bu sırada |
|---|---|---|---|
| Timer1 taşması | TMR1IF | Timer1'e yeniden yükleme değerini **ekle** (kayma birikmez), `tick_count++` | Zamana en duyarlı, kodu ~20 çevrim |
| RB0/INT | INTF (+INTE) | IN1 = IN2 = 1 (fren deseni) ve CCPR1L = 0, `estop_irq = 1` | Acil stop: birkaç µs içinde |
| USART alım | RCIF | OERR/FERR kontrolü, bayt RX tamponuna | Donanım FIFO'su 2 bayt |
| USART gönderim | TXIF + TXIE | TX tamponundan TXREG'e bayt | Gecikirse sadece hat boş kalır |

Bağlam kaydı: W, STATUS (SWAPF ile, bayrak bozmadan), PCLATH, FSR **ortak RAM'de** (0x70-0x7F; kesme
hangi bankta gelirse gelsin aynı bayt). Çıkışta ters sırayla geri yüklenir, RETFIE.

### 2.3 Zamanlanmış görevler

| Periyot | Görev | İçerik |
|---|---|---|
| 10 ms | `task_10ms` | LED'ler, yön butonu (debounce), acil stop butonu (süzgeç, yerel kilit açma), bağlantı bekçisi, motor durum makinesi + rampa, MPU6050 okuma, `$V` |
| 100 ms | `task_100ms` | ADC (AN0) okuma, 4'lü ortalama, aşırı sıcaklık durumu, `$T` |
| 500 ms | `task_500ms` | 1 Hz yanıp sönme fazı |
| 1 s | (10 ms görevinde sayaçla) | `$E` hata sayaçları (tick 55'ten başlar, `$T` ile çakışmasın) |

### 2.4 Durum makineleri

**Motor (yön değişimi):** Dönen motorun yön pinlerini doğrudan ters çevirmek ters EMK ile büyük akım çeker.
```
CALIŞIYOR --(yeni yön)--> YAVAŞLIYOR --(hız 0)--> BEKLİYOR (200 ms) --(yön pinleri değişir)--> HIZLANIYOR --(hedefe vardı)--> CALIŞIYOR
```
Hız her 10 ms'de 4 adım değişir (0 → 204: 510 ms). Yön pinleri yalnızca hız 0 iken değişir.

**Acil stop:** `$X` veya RB0 → kilit (IN1 = IN2 = 1, PWM kapalı, ENA = 1: L298N hızlı fren). Kilitliyken
`$S`/`$D` → `$N,3`. Açma: `$R` (buton basılı değilse) veya PC bağlı değilken butonu bırakıp 2 s basılı tutma.
Açılınca motor kendiliğinden kalkmaz.

**Yarış durumu çözümü:** Ana döngü PORTD/CCPR1L'ye yalnızca `portd_commit`/`pwm_commit` ile yazar; bu
yordamlar kısa bir kritik bölgede (GIE = 0, ~10 çevrim) çalışır ve yazmadan hemen önce kilit/kesme bayrağı
varsa freni zorlar. Kesme ile ana döngünün gölge yazmaç (`portd_shadow`) yazması çakışsa bile fren ezilemez.
Simülatörde kesme bu dizilerin içine çevrim çevrim kaydırılarak tetiklendi (48 deneme): asıl sürümde ihlal 0,
korumasız sürümde (`-DRACE_DEMO=1`) ihlal görüldü.

**Aşırı sıcaklık (histerezisli):**
```
NORMAL --(≥ uyarı)--> UYARI (hız ≤ 102) --(≥ kritik)--> KRİTİK (hedef 0, $S reddedilir)
UYARI / KRİTİK --(< uyarı − 8)--> NORMAL
```
Son 4 ölçümün ortalaması kullanılır; tek bir gürültü sıçraması korumayı tetiklemez.

**Bağlantı bekçisi:** 1 s geçerli paket yoksa hedef hız 0, yön DUR (motor rampayla durur). Bağlantı geri
gelince yeni `$S` + `$D` gerekir. PC 200 ms'de bir `$P` gönderir.

**Paket ayrıştırıcı:** bayt bayt: `'$' bekle → gövde → CS1 → CS2 → doğrula/çalıştır`. Her `$` yeni paket başlatır.

**LED önceliği (kırmızı):** acil stop (sürekli) > aşırı sıcaklık (4 Hz) > bağlantı koptu (1 Hz) > sönük.
Yeşil = sorun yok; sarı = herhangi bir uyarı. `$T` durum kodu önceliği: 40 > 30 > 10 > 20 > 11 > 00-03.

## 3. Çevre birimleri: yazmaçlar ve hesaplar

### USART (asenkron, 38400 8N1)
| Yazmaç | Değer | Anlamı |
|---|---|---|
| SPBRG | 25 | Fosc / (16 × 38400) − 1 = 16.000.000 / 614.400 − 1 = 25,04 → 25 |
| TXSTA | 0x24 | TXEN = 1, BRGH = 1 (yüksek hız), SYNC = 0, TX9 = 0 |
| RCSTA | 0x90 | SPEN = 1, CREN = 1, RX9 = 0 |
| PIE1 | RCIE = 1; TXIE tamponda veri varken 1 | |

Gerçek baud = 16 MHz / (16 × 26) = 38.461,5 → hata %0,16. Bir bayt 260 µs. 9600 yerine 38400 seçildi:
telemetri (`$V` 100 Hz + `$T` 10 Hz + `$E` 1 Hz) 2449 bayt/s = 38400 baud kapasitesinin %63,8'i; 9600'de
(960 bayt/s) sığmaz.

### Timer1 (10 ms tick)
| Yazmaç | Değer | Anlamı |
|---|---|---|
| T1CON | 0x01 | Ön bölücü 1:1, iç saat Fosc/4, TMR1ON = 1 |
| TMR1H:TMR1L | 0x63C0 başlangıç | 65536 − 40000 = 25536 |
| PIE1 | TMR1IE = 1 | |

10 ms / 250 ns = 40.000 sayım. Kesmede TMR1'e `0x63C0 + 7` **eklenir** (üzerine yazılmaz): kesmeye giriş
gecikmesi otomatik telafi edilir; +7 sayım, toplama sırasında zamanlayıcının durdurulduğu 7 çevrimdir.
1:1 ön bölücü seçildi çünkü TMR1'e yazmak ön bölücüyü sıfırlar; 1:8'de değişken kesme gecikmesi kaymaya
dönüşüyordu. Simülatörde ölçüm: UART yükü altında 300 periyotta sapma 0 çevrim.

### PWM (CCP1 + Timer2)
| Yazmaç | Değer | Anlamı |
|---|---|---|
| PR2 | 0xFF | Periyot = (PR2 + 1) × 4 × Tosc × ön bölücü = 256 × 4 × 62,5 ns × 1 = 64 µs |
| T2CON | 0x04 | TMR2ON = 1, ön bölücü 1:1, son bölücü 1:1 |
| CCP1CON | 0x0C | PWM modu, DC1B = 00 |
| CCPR1L | 0-204 | Görev döngüsü = CCPR1L / 256 |

PWM frekansı 15.625 Hz (duyulabilir bandın üst ucu, motor "ötmez"). PWM_MAX = 204 (%80): 6 V motor,
9 V besleme − 2 V L298N düşümü ≈ 7 V × 0,8 ≈ 5,6 V.

### ADC (AN0, NTC)
| Yazmaç | Değer | Anlamı |
|---|---|---|
| ADCON1 | 0x0E | ADFM = 0 (sola yaslı, ADRESH = üst 8 bit), PCFG = 1110 (yalnız AN0 analog) |
| ADCON0 | 0x81 | ADCS = 10 (Fosc/32), CHS = AN0, ADON = 1 |

Tad = 32 / 16 MHz = 2 µs ≥ 1,6 µs (datasheet alt sınırı). Dönüşüm 12 Tad = 24 µs. Kanal hazırlık
beklemesi 81 çevrim = 20,25 µs. Toplam ~45 µs, 100 ms'de bir. 8 bit çözünürlük kullanılır; °C çevirisi
(Beta denklemi, logaritma gerektirir) Python'da yapılır.

### I2C (MSSP master, 100 kHz)
| Yazmaç | Değer | Anlamı |
|---|---|---|
| SSPCON | 0x28 | SSPEN = 1, SSPM = 1000 (I2C master) |
| SSPADD | 39 | SCL = Fosc / (4 × (SSPADD + 1)) = 16 MHz / 160 = 100 kHz |
| SSPSTAT | 0xC0 | SMP = 1 (100 kHz'de slew kontrolü kapalı), CKE = 1 (SMBus seviyeleri: 3,3 V pull-up'ı "1" okur) |
| TRISC3/4 | 1 | MSSP pinleri kendisi sürer |

Her bekleme zaman aşımlı (en fazla ~2 ms); sensör yoksa 1 s'de bir yeniden denenir. SDA 0'da takılı kalırsa
9 saat darbesi + STOP ile hat kurtarılır.

MPU6050: PWR_MGMT_1 (0x6B) = 0x01 (uyan, X gyro PLL saati), CONFIG (0x1A) = 0x03 (DLPF ~44 Hz, 100 Hz
örneklemede katlanmayı önler), ACCEL_CONFIG (0x1C) = 0x08 (±4 g, 8192 LSB/g). Her 10 ms'de 0x3B'den
6 bayt burst okuma (~0,9 ms).

### GPIO
| Yazmaç | Değer | Anlamı |
|---|---|---|
| TRISD | RD0-RD4 = 0 | Yön pinleri ve LED'ler çıkış; PORTD gölge yazmaç (`portd_shadow`) üzerinden tek MOVWF ile yazılır |
| TRISB | RB0, RB1 = 1 | Buton girişleri |
| OPTION_REG | nRBPU = 1, INTEDG = 1 | Dahili pull-up kapalı (harici pull-down var), INT yükselen kenar |
| INTCON | GIE, PEIE, INTE = 1 | |

Butonlar 10 ms'de bir örneklenir, 3 ardışık aynı okuma (30 ms) kabul edilir.

### Konfigürasyon kelimesi
FOSC = HS, WDTE = OFF, PWRTE = ON, BOREN = ON, LVP = OFF, CPD = OFF, WRT = OFF, CP = OFF.

## 4. Bellek kullanımı (`firmware/build/main.map`)

| Bellek | Kullanılan | Toplam | Oran |
|---|---|---|---|
| Program | 2162 kelime (0x872) | 8192 | %26,4 |
| Veri (RAM) | 216 bayt (0xD8) | 368 | %58,7 |
| EEPROM | 0 | 256 | %0 |

| Psect | Adres | Boyut |
|---|---|---|
| resetVec | 0x0000 | 3 kelime |
| intVec (kesme) | 0x0004 | 149 kelime |
| mainCode2 | 0x0099 | 1292 kelime |
| mainCode | 0x0D32 | 718 kelime |
| udata_shr (ortak RAM) | 0x70 | 8 / 16 bayt |
| udata_bank0 | 0x20 | 76 / 80 bayt |
| udata_bank1 | 0xA0 | 55 / 80 bayt (32 bayt RX tamponu) |
| udata_bank2 | 0x110 | 77 / 96 bayt (64 bayt TX tamponu) |

Kod tek psect olarak 2048 kelimelik sayfaya sığmadığı için iki psect'e bölündü; sayfa geçen her CALL/GOTO
PAGESEL ile yapılır. Donanım yığını 8 seviye: ana programda en derin çağrı zinciri 6 seviye (ör.
`task_10ms → send_v → … → pkt_put → tx_putc`), kesme rutini CALL kullanmaz → en fazla 7 / 8.

## 5. Paket yapısı (özet)

```
$<tip>[,alan...]*<CS>\r\n        CS = '$' ile '*' arasındaki karakterlerin XOR'u (2 hex hane)
```

| Yön | Paket | Anlamı |
|---|---|---|
| PC → PIC | `$S,ddd` | Hedef hız 0-255 (204'te kesilir) |
| | `$D,F` / `$D,R` / `$D,S` | Yön: ileri / geri / dur |
| | `$X` / `$R` | Acil stop / kilidi aç |
| | `$P` | Ping (200 ms'de bir, yanıt yok) |
| PIC → PC | `$K,<tip>` / `$N,<kod>` | Kabul / ret (1 sağlama, 2 bilinmeyen, 3 kilitli, 4 biçim) |
| | `$V,xxxx,yyyy,zzzz` (100 Hz) | Ham ivme X/Y/Z (16 bit hex) |
| | `$T,ttt,hhh,D,ss,ff` (10 Hz) | Sıcaklık (ham, 4'lü ortalama), hız, yön, durum kodu, bayraklar |
| | `$E,aa,bb,cc,dd` (1 Hz) | Hata sayaçları: sağlama, UART, I2C, atlanan paket |
| | `$I,MOTOR TEST v0.3` | Açılış (reset algılama) |

Örnek: `$S,128*44`, `$T,087,128,F,00,01*3B`. Hata yönetimi: sağlama, yarım paket, aralık dışı alan,
bağlantı kopması (bekçi), TX tamponu doluysa bütün paketin atlanması.

## 6. Test özeti

Tüm testler MPLAB X simülatöründe (mdb), SCL stimulus ile otomatik; `tests/firmware/test*.sh` ile çalışır.
Toplam **149 kontrol, hepsi geçiyor.**

| Test | Kontrol | Kapsam |
|---|---|---|
| test.sh | 5 | Kırmızı LED 1 Hz yanıp sönme aralığı (500 ms ± 0,5 ms) |
| test_uart.sh | 11 | USART alım/gönderim, `$I`, gürültülü alım, OERR/FERR kurtarma |
| test_timer_adc.sh | 16 | Timer1 periyodu (boşta ve UART yükü altında 300 periyotta 0 çevrim sapma), ADC değerleri, LED zamanlaması |
| test_motor.sh | 17 | PWM periyodu/görev, rampa süreleri, PWM_MAX, güvenli yön değişimi (hız > 0 iken yön pini değişmiyor), yön butonu |
| test_i2c.sh | 25 | MSSP ayarları, sensör yokken zaman aşımı ve yeniden deneme, hat kurtarma, sahte MPU6050 ile başlatma sırası ve veri |
| test_protocol.sh | 36 | Komutlar, tüm `$N` kodları, acil stop `$X/$R`, bağlantı bekçisi, TX tamponu taşması, tick kaçırmama |
| test_safety.sh | 39 | RB0 acil stop gecikmesi (7,5-12,3 µs), kilit, zıplama, yerel açma, yarış durumu taraması (+ korumasız sürümde ihlal), sıcaklık uyarı/kritik/histerezis, LED öncelikleri, ters NTC yönü |

MPLAB X projesi (`firmware/MotorTest.X`) komut satırından derlenip `firmware/build.sh` ile **aynı hex**'i ürettiği doğrulandı.

**Simülatörde test edilemeyenler** (lab günü, `HARDWARE_TEST.md`):
- Gerçek I2C elektriği (simülatör MSSP master modunu çalıştırmıyor; yazmaç seviyesinde sahte sensör kullanıldı) ve gerçek MPU6050 verisi.
- USART'ın gerçek baud zamanlaması (simülatör TX'i baud hızında modellemiyor).
- NTC'nin yönü ve eşiklerin kalibrasyonu (eşikler şimdilik tahmin).
- L298N'nin fiziksel fren davranışı, motor gürültüsü, brown-out resetleri.
- Gerçek buton zıplaması (simülasyonda üretilen zıplama desenleri kullanıldı).
- RD3/RD4 LED'leri (henüz donanımda onaylanmadı).

## 7. Görev dağılımı (doldurulacak)

| Üye | Alan |
|---|---|
| | Donanım (EEE): devre, pin bağlantıları |
| | PIC Assembly firmware |
| | Python arayüzü |
| | Rapor / test |
