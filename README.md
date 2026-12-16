# Motor Test İstasyonu

PIC16F877A tabanlı, PC'den kumanda edilen bir DC motor test ve izleme sistemi. Mikrodenetleyici yazılımı tamamen Assembly (PIC-AS) ile, PC arayüzü Python (PySide6) ile geliştirilmiştir.

Sistem, motorun hızını ve yönünü PC'den kontrol eder; çalışma sırasında titreşimi (MPU6050, I2C) ve sıcaklığı (NTC, ADC) ölçerek telemetriyi seri port üzerinden PC'ye iletir. Otomatik test modunda motor farklı hız ve yönlerde çalıştırılır, ölçümler sınır değerlerle karşılaştırılarak **GEÇTİ / KALDI** sonucu üretilir. Test geçmişi kaydedilerek motorun sağlık durumu zaman içinde izlenir.

## Özellikler

- **Motor kontrolü:** PWM ile hız (CCP1 + Timer2, 15,6 kHz), L298N ile yön kontrolü; yumuşak kalkış/duruş ve güvenli yön değiştirme
- **Ölçüm:** MPU6050 ile 3 eksen ivme (100 Hz), NTC ile motor sıcaklığı (10 Hz)
- **Haberleşme:** Donanım USART, 38400 baud, sağlama toplamlı paket protokolü
- **Güvenlik (PC'den bağımsız):** Acil stop (RB0/INT harici kesme), aşırı sıcaklıkta hız sınırlama ve durdurma, bağlantı kopmasında otomatik durma
- **PC arayüzü:** Canlı titreşim, FFT, sıcaklık ve hız grafikleri; otomatik test; motor sağlık takibi; donanım olmadan geliştirme için sanal cihaz

## Donanım

| Bileşen | Açıklama |
|---|---|
| Mikrodenetleyici | PIC16F877A, 16 MHz kristal (HS) |
| Motor sürücü | L298N (ENA: PWM, IN1/IN2: yön) |
| Motor | 130 tipi fırçalı DC motor, 3–6 V |
| İvmeölçer | GY-521 (MPU6050), I2C adresi 0x68 |
| Sıcaklık | 10 kΩ NTC + 10 kΩ gerilim bölücü |
| PC bağlantısı | USB–TTL UART dönüştürücü (5 V seviye) |

### Pin bağlantıları

| PIC pini | Bağlantı | Görev |
|---|---|---|
| RC6/TX (25) | USB–UART RX | Telemetri (PIC → PC) |
| RC7/RX (26) | USB–UART TX | Komut (PC → PIC) |
| RC3/SCL (18) | MPU6050 SCL | I2C saat |
| RC4/SDA (23) | MPU6050 SDA | I2C veri |
| RC2/CCP1 (17) | L298N ENA | PWM hız |
| RD0 (19), RD1 (20) | L298N IN1, IN2 | Yön |
| RD2 (21) | Kırmızı LED | Arıza / acil stop |
| RD3, RD4 | Yeşil, sarı LED | Normal / uyarı durumu |
| RA0/AN0 (2) | NTC bölücü | Sıcaklık (ADC) |
| RB0/INT (33) | Buton | Acil stop |
| RB1 (34) | Buton | Yön değiştirme |

## Yazılım mimarisi

**Firmware** tek bir Assembly dosyasından oluşur ([`firmware/src/main.asm`](firmware/src/main.asm)). Timer1 her 10 ms'de bir kesme üreterek zamanlamayı sağlar; ana döngü bekleme döngüsü içermez ve 10 ms / 100 ms / 500 ms / 1 s periyotlu görevleri çalıştırır. USART alımı ve gönderimi kesme tabanlı halka tamponlarla yapılır. Dosyanın başında bölümleri ve etiketleri listeleyen bir içindekiler bulunur.

**Haberleşme protokolü** NMEA benzeri ASCII paketlerden oluşur:

```
$<tip>[,alan1,alan2,...]*<CS>\r\n
```

| Yön | Paketler |
|---|---|
| PC → PIC | `$S` hız, `$D` yön, `$X` acil stop, `$R` kilit açma, `$P` bağlantı kontrolü |
| PIC → PC | `$V` ivme (100 Hz), `$T` durum (10 Hz), `$E` hata sayaçları (1 Hz), `$K` / `$N` komut yanıtları |

Ayrıntılı tanım: [`docs/PROTOCOL.md`](docs/PROTOCOL.md).

## Klasör yapısı

```
firmware/
  src/main.asm        Mikrodenetleyici yazılımı
  MotorTest.X/        MPLAB X projesi
  build.sh            Komut satırından derleme
gui/                  Python arayüzü ve testleri
tools/monitor.py      Komut satırı seri monitör
tests/firmware/       MPLAB simülatörü (mdb) ile firmware testleri
docs/
  PROTOCOL.md         Haberleşme protokolü
  HARDWARE_TEST.md    Programlama ve donanım test prosedürü
```

## Derleme

Gereksinimler: MPLAB X IDE 6.35 ve MPLAB XC8 (PIC-AS) 3.10 veya üzeri.

**MPLAB X ile:** `firmware/MotorTest.X` projesini açın ve **Clean and Build** çalıştırın. Çıktı:

```
firmware/MotorTest.X/dist/default/production/MotorTest.X.production.hex
```

**Komut satırından (macOS / Linux):**

```bash
firmware/build.sh
```

Araç yolları farklıysa `PICAS` ve `DFP` ortam değişkenleriyle belirtilebilir (betiğin başındaki açıklamaya bakın).

## Programlama

Hex dosyası PICkit 2 ile ICSP üzerinden yüklenir: Windows'ta *PICkit 2 Programmer v2.61*, macOS/Linux'ta `pk2cmd`. Bağlantı, yükleme ve donanım doğrulama adımları: [`docs/HARDWARE_TEST.md`](docs/HARDWARE_TEST.md).

## Arayüz

Python 3.10 veya üzeri gerekir.

```bash
cd gui
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python main.py
```

Donanım bağlı değilken port listesinden **Sanal cihaz** seçilerek arayüz tam işlevli olarak kullanılabilir. Ayrıntılar: [`gui/README.md`](gui/README.md).

## Testler

**Arayüz ve protokol:**

```bash
cd gui
python -m pytest
```

**Firmware (MPLAB X simülatörü):** Her betik firmware'i derleyip simülatörde çalıştırır.

```bash
tests/firmware/test_protocol.sh
```

Diğer test betikleri: `test.sh`, `test_uart.sh`, `test_timer_adc.sh`, `test_motor.sh`, `test_i2c.sh`, `test_safety.sh`.
