# Motor Test İstasyonu – PIC16F877A Assembly Projesi

Bu dosya projenin kalıcı bağlamıdır. Her işte buradaki donanım ve kararlara uy.
Kaynak dokümanlar (`docs/kaynaklar/`):
- `Donem_Projesi_Sartnamesi.pdf` – dersin şartnamesi ve puanlama rubriği
- `Donanım Spesifikasyonları ve Pin Bağlantı Dokümanı.pdf` – EEE ekibinin donanım dokümanı
Doküman ile bu dosya çelişirse, aşağıdaki "Bilinçli sapmalar" bölümü geçerlidir.

## Şartname ve puanlama (özet)
Konu: PIC16F87x tabanlı PC kontrollü uzaktan kumanda ve izleme sistemi. Senaryo: Endüstriyel Motor Test İstasyonu
(PC'den hız/yön kontrolü, otomatik test, titreşim + sıcaklık izleme, GEÇTİ/KALDI, motor sağlık takibi).
Rubrik (100 p): Donanım 25 · **Saf Assembly 35** (ISR + context saving + bank seçimi 10, ADC/Timer/PWM/GPIO yazmaçları 15,
ikincil seri port I2C 10) · Python arayüzü ve protokol 25 (COM port seçimi, **hata yönetimi**, paketleme/ayrıştırma 10;
canlı gösterim ve uzaktan kontrol 15) · Demo ve sözlü savunma 15 (uçtan uca kararlılık 8, üyelerin kendi alanına hâkimiyeti 7).
Teslim: MPLAB X Assembly projesi + Python kodları (ZIP), en fazla 8 sayfalık rapor (devre şeması, pin tablosu,
paket yapısı, görev dağılımı), canlı demo. Şartname gürültü/bağlantı kopması kontrolünü açıkça istiyor.

## Ders kuralları (şartname)
- Mikrodenetleyici kodu tamamen saf Assembly, PIC-AS ile. C ve hazır kütüphane yasak.
- Ana döngüde uzun gecikme döngüsü yasak; sabit periyotlu iş Timer1 kesmesiyle.
- Zorunlu: USART (PC), I2C (MPU6050), ADC, PWM (CCP1+Timer2), Timer1 kesmesi, ≥2 GPIO giriş ve ≥2 çıkış.
- Kesmede W, STATUS, PCLATH (ve FSR) saklanır; bank seçimi her yerde BANKSEL ile açıkça yapılır.
- Kod sözlü savunmada anlatılacak: her bölümde Türkçe, "neden" açıklayan yorumlar.

## Klasör düzeni
`firmware/` (src/main.asm, MotorTest.X/, build.sh) · `gui/` (Python arayüzü) · `tools/` (monitor.py) ·
`tests/firmware/` (test*.sh, test_lib.sh, test_helpers.py) · `docs/` (PROTOCOL.md, HARDWARE_TEST.md, rapor_notlari.md,
kaynaklar/). Kökte yalnızca README.md, CLAUDE.md, .gitignore, .gitattributes. Hex ve build çıktıları repoya girmez.
Depo: GitHub'da özel `motor-test-istasyonu`.

## Araçlar
- MPLAB X 6.35 + XC8 4.00 (pic-as). Grubun bir kısmı XC8 3.10 kullanıyor: iki sürümde de derlenen standart söz dizimi.
- Derleme: `firmware/build.sh` (çıktı firmware/build/). Testler: `tests/firmware/test*.sh` (mdb simülatörü, sonuçlar
  tests/firmware/build/<test>/). Yeni adımda eski testler de geçmeli.
- MPLAB X projesi `firmware/MotorTest.X/` (teslim için): `../src/main.asm`'yi kullanır, ayarları build.sh ile aynı
  (-xassembler-with-cpp, -Wa,-a, -presetVec=0h, -pintVec=4h). build.sh ile AYNI hex'i üretmeli; derleme
  seçeneği değişirse ikisi birlikte güncellenir. Komut satırı (firmware/ içinden): `prjMakefilesGenerator.sh MotorTest.X@default`
  sonra `make -C MotorTest.X CONF=default build`. ZIP'e build/, dist/, nbproject/private/ konmaz.
- Programlayıcı: **PICkit 2** (labdaki). MPLAB X 6.35 ve IPE PICkit 2'yi desteklemez: hex MPLAB X / build.sh ile
  üretilir, Windows'ta "PICkit 2 Programmer v2.61", macOS/Linux'ta `pk2cmd` ile yüklenir (docs/HARDWARE_TEST.md 1. adım).
  Konfigürasyon kelimesi hex'in içinde (0x3F72). MPLAB X projesinde programlayıcı simülatör kalır.
- PC arayüzü: `gui/` (PySide6 + pyqtgraph, Python ≥3.10, ayrıntı gui/README.md). Testler: `gui/.venv/bin/python -m pytest`
  (gui klasöründen). "Sanal cihaz" (sim_device.py) firmware davranışını taklit eder: firmware değişirse o da güncellenir.
- Lab: `tools/monitor.py` (pyserial seri monitör), `docs/HARDWARE_TEST.md` (devre test planı).
  Rapor malzemesi: `docs/rapor_notlari.md` (sayılar değişirse güncellenir).

## Donanım (EEE dokümanı)
- PIC16F877A, 40 pin DIP, 5V.
- Kristal 16 MHz, HS modu (Fcy = 4 MHz, Tcy = 250 ns).
- Motor: 130 tipi fırçalı DC motor, 3–6V. L298N'ye harici 7.4–9V besleme (L298N ~2V düşürür).
- L298N: ENA jumper'ı çıkarılmış, ENA donanım PWM girişi.
- MPU6050 (GY-521), AD0 = GND → 7 bit adres 0x68 (yazma 0xD0, okuma 0xD1). Açılışta uykuda; 0x6B yazılarak uyandırılır.
- Sıcaklık: LM393 NTC modülü, 10k NTC + 10k sabit direnç bölücü, AO çıkışı kullanılıyor.
- Butonlar: 2 adet tactile, harici 10k PULL-DOWN → basılınca 1. Dahili PORTB pull-up'ları kapalı olmalı.
- USB-UART: 5V TTL (CH340/CP2102/FT232).
- Tüm GND'ler ortak; motor beslemesi PIC'in 5V hattından ayrı.

## Pin tablosu
| PIC pini | No | Bağlantı | Görev |
|---|---|---|---|
| RC6/TX | 25 | USB-UART RX | PIC → PC telemetri |
| RC7/RX | 26 | USB-UART TX | PC → PIC komut |
| RC3/SCL | 18 | MPU6050 SCL | I2C saat |
| RC4/SDA | 23 | MPU6050 SDA | I2C veri |
| RC2/CCP1 | 17 | L298N ENA | PWM motor hızı |
| RD0 | 19 | L298N IN1 | Yön 1 |
| RD1 | 20 | L298N IN2 | Yön 2 |
| RD2 | 21 | Kırmızı LED (330 Ω) | Arıza / acil stop / durum |
| RA0/AN0 | 2 | NTC modülü AO | Motor sıcaklığı (ADC) |
| RB0/INT | 33 | Buton 1 | Acil stop (harici kesme) |
| RB1 | 34 | Buton 2 | Yön değiştir |

Önerildi, henüz onaylanmadı: RD3 yeşil LED (normal), RD4 sarı LED (uyarı). 7. adımdan beri firmware RD3/RD4'ü çıkış
yapıp portd_shadow üzerinden sürüyor; LED'ler yokken de doğru çalışmalı (sürmek zararsız).

## Bilinçli sapmalar (dokümandan farklı kararlar)
- Baud: dokümanda 9600, biz 38400 kullanıyoruz (BRGH=1, SPBRG=25, hata %0.16). 9600 titreşim telemetrisine yetmiyor. EEE'ye bildirilecek; donanım değişmez.
- Paket formatı: dokümandaki `$P128,D1#` / `$T045,X120,B01#` önerisi yerine `$<tip>[,alanlar]*<XOR sağlama hex>\r\n` (6. adım). Tüm ayrıntı **docs/PROTOCOL.md**'de; protokol değişirse önce orası güncellenir. Komutlar $S/$D/$X/$R/$P, yanıt $K/$N(1-4), telemetri $V 100 Hz, $T 10 Hz, $E 1 Hz (%64 hat doluluğu).
- PWM_MAX = 204 (%80): motor 6V'luk, 9V beslemede %100 zorlar.
- MPU6050 PWR_MGMT_1 = 0x01 (dokümanda 0x00): ikisi de uyandırır; 0x01 saat kaynağı olarak X gyro PLL'ini seçer (datasheet önerisi, daha kararlı).
- RX halka tamponu 32 bayt, Bank 1'de (0xA0-0xBF); TX halka tamponu 64 bayt, Bank 2'de (0x110-0x14F), kesmeyle (TXIE) boşalır. Ana döngü UART'ı hiç beklemez: pakete yer yoksa paket bütün olarak atlanır (tx_drop).
- Acil stop ($X) = L298N hızlı fren: önce IN1 = IN2 = 1, sonra PWM kapatılıp ENA (RC2) = 1. Kilit yalnızca $R ile açılır; motor kendiliğinden kalkmaz.
- Bağlantı bekçisi: 1 s geçerli paket yoksa motor rampayla durur (hedef 0, yön S); bağlantı dönünce yeni $S + $D gerekir. PC 200 ms'de bir $P atar. Testlerde motorun çalışması gereken senaryolar ping göndermeli.
- Sıcaklık PIC'te ham ADC (0–255) olarak kalır; °C çevirisi Python'da (Beta denklemi). Koruma son 4 ölçümün ortalamasıyla,
  ham eşiklerle: OVERTEMP_WARN_RAW (hız PWM_MAX/2 = 102), OVERTEMP_CRIT_RAW (rampayla dur, kilit yok, yeni $S gerekir),
  TEMP_HYST. Değerler tahmin, devrede kalibre edilecek. NTC yönü `TEMP_RISES_WITH_ADC` (cpp #if; pic-as IF/ELSE
  çalışmadı): `OUT_DIR=build/x EXTRA_ASFLAGS="-DTEMP_RISES_WITH_ADC=0" firmware/build.sh`.
- RB0 acil stop: INT kesmesi (yükselen kenar) yalnızca IN1=IN2=1 ve CCPR1L=0 yapar, estop_irq kurar; kilidi ana döngü
  (estop_service) kurar. Yarış çözümü: ana döngünün PORTD/CCPR1L yazmaları sadece portd_commit/pwm_commit'teki kısa
  GIE=0 bölgesinden ve kilit/estop_irq varken freni zorlayarak (bölüm 13c). Buton basılıyken $R → $N,3. Yerel açma
  yalnızca bağlantı kopukken: bırak + 2 s basılı tut; açınca INTE, buton kararlı bırakılana kadar kapalı.
- Durum kodu ($T ss) önceliği: 40 acil stop > 30 kritik > 10 uyarı > 20 bağlantı > 11 sensör yok > 00-03.
  LED: kırmızı sürekli/4 Hz/1 Hz/sönük, yeşil = sorun yok, sarı = herhangi bir uyarı (bölüm 13e, her 10 ms).
- Timer1 ön bölücüsü 1:1 (0x63C0 + T1_STOP_CORR): 1:8'de TMR1 yazımı ön bölücü artığını sildiği için GIE=0
  bölgelerinin yarattığı değişken kesme gecikmesi kaymaya dönüşüyordu. task_500ms artık sadece 1 Hz yanıp sönme
  fazını çevirir (testler onu zaman işareti olarak kullanır).
- Kod 2048 kelimelik sayfaya sığmadığı için mainCode ve mainCode2 olarak iki psect'e bölündü: sayfa geçen her
  CALL/GOTO'dan önce PAGESEL, dönüşten sonra PCLATH'ı geri kuran PAGESEL var. Yeni kodda buna dikkat.

## Simülatör sınırları
- MPLAB simülatöründe MPU6050 yok: I2C'de sensör yokken kilitlenmeme ve yazmaç ayarları test edilir, gerçek veri devrede.
- Simülatör MSSP I2C master modunu çalıştırmıyor (SEN hiç temizlenmiyor, pinlerde kenar yok): sensörsüz durum kendiliğinden zaman aşımına düşer. Sensörlü akış test_i2c.sh'deki yazmaç seviyesinde sahte MPU6050 (SCL) ile test edilir.
- Testlerin SCL posta kutusu Bank 1'in sonunda (0xE0-0xEB, test_lib.sh) ve test_safety.sh için Bank 3 başında
  (0x190-0x19F); firmware buraları kullanmamalı. Sahte MPU6050 süreçleri test_lib.sh'de (fake_mpu_procs).
- Simülatör USART gönderimini baud hızında modellemiyor (TXREG ~30 µs'de boşalıyor). TX tamponu dolması test_protocol.sh'de TXEN geçici kapatılarak taklit edilir.
- mdb nadiren donabiliyor: run_mdb (test_lib.sh) 10 dakikada süreci sonlandırır.
- Bir testte 15 dakikadan fazla takılırsan dur ve neyin test edilemediğini söyle.
