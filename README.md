# Motor Test İstasyonu – PIC16F877A

PC'den kumanda edilen endüstriyel motor test istasyonu. PIC16F877A, saf Assembly (pic-as) ile yazıldı.
Bir DC motorun hızını PWM ile, yönünü L298N ile sürer. MPU6050 ivmeölçerle titreşimi (I2C), NTC ile sıcaklığı
(ADC) ölçer ve telemetriyi USART üzerinden PC'ye gönderir. Acil stop butonu, bağlantı bekçisi ve aşırı
sıcaklık koruması firmware'dedir. Python arayüzü canlı grafikler ve uzaktan kontrol sunar. Otomatik testle
motora GEÇTİ/KALDI verir ve motor sağlığını zaman içinde takip eder. Kart yokken arayüz "Sanal cihaz" ile çalışır.

## Ana kod nerede?

| | Dosya |
|---|---|
| Firmware (tek dosya) | [`firmware/src/main.asm`](firmware/src/main.asm) |
| PC arayüzü (giriş noktası) | [`gui/main.py`](gui/main.py) |
| Seri protokol | [`docs/PROTOCOL.md`](docs/PROTOCOL.md) |

## Klasör yapısı

```
├── README.md              bu dosya
├── CLAUDE.md              proje kararları ve donanım özeti (kalıcı bağlam)
├── .gitignore / .gitattributes
├── firmware/
│   ├── src/main.asm       ANA KOD: firmware'in tamamı (saf Assembly)
│   ├── MotorTest.X/       MPLAB X projesi (main.asm'yi derler, teslim için)
│   └── build.sh           komut satırından derleme (pic-as)
├── gui/                   Python arayüzü (PySide6), sanal cihaz ve pytest testleri
├── tools/                 monitor.py: lab için basit seri monitör
├── tests/
│   └── firmware/          MPLAB simülatör (mdb) testleri: test*.sh, test_lib.sh, test_helpers.py
└── docs/
    ├── PROTOCOL.md        paket yapısı, komutlar, telemetri, hata kodları
    ├── HARDWARE_TEST.md   PIC'e yükleme ve devre test planı
    ├── rapor_notlari.md   rapor için malzeme
    └── kaynaklar/         ders şartnamesi ve EEE donanım dokümanı (PDF)
```

## Firmware derleme

Gerekenler: **MPLAB X 6.35** ve **XC8 4.00** (pic-as; 3.10 da çalışır). İki yol da aynı hex'i üretir.

**MPLAB X (Windows ve macOS):** File → Open Project → `firmware/MotorTest.X` → **Clean and Build**
(çekiç-süpürge simgesi). Hex şurada oluşur:

```
firmware/MotorTest.X/dist/default/production/MotorTest.X.production.hex
```

**Komut satırı (macOS):**

```bash
firmware/build.sh
```

Çıktı `firmware/build/main.hex`. Betik XC8 ve MPLAB X'i `/Applications/microchip` altında arar. Başka bir
yerdeyse (ör. Windows'ta Git Bash) `PICAS` ve `DFP` değişkenleriyle yol verilir, bkz. betiğin başı.

> **Hex dosyası repoda yok.** PIC'e yüklemeden önce MPLAB X'te **Clean and Build** yapın. Hex
> `firmware/MotorTest.X/dist/default/production/` altında oluşur.

## PIC'e yükleme

Labdaki programlayıcı **PICkit 2**. MPLAB X 6.35 ve IPE onu desteklemez. Windows'ta "PICkit 2 Programmer
v2.61", macOS/Linux'ta `pk2cmd` kullanılır. Adım adım anlatım ve devre test planı:
[`docs/HARDWARE_TEST.md`](docs/HARDWARE_TEST.md).

## Arayüzü çalıştırma

Kurulum (Windows ve macOS) ve kullanım: [`gui/README.md`](gui/README.md). Kısaca, macOS'ta:

```bash
cd gui && python3 -m venv .venv && .venv/bin/pip install -r requirements.txt && .venv/bin/python main.py
```

## Testler

**Arayüz ve protokol (pytest, ~1 dk):** `gui` klasöründen.

```bash
cd gui && .venv/bin/python -m pytest
```

Windows'ta: `.venv\Scripts\python -m pytest`

**Firmware (MPLAB simülatörü, macOS, ~20 dk):** Her betik önce firmware'i derler. Sonuçlar
`tests/firmware/build/<test>/` altına yazılır.

```bash
tests/firmware/test_protocol.sh
```

Diğerleri: `test.sh` (LED), `test_uart.sh`, `test_timer_adc.sh`, `test_motor.sh`, `test_i2c.sh`,
`test_safety.sh` (~8 dk). Hepsini sırayla çalıştırmak için:

```bash
for t in test test_uart test_timer_adc test_motor test_i2c test_protocol test_safety; do tests/firmware/$t.sh || break; done
```

## Ekip ve görev dağılımı

| Üye | Bölüm | Görevler |
|---|---|---|
| | | |
| | | |
| | | |
| | | |
