# Motor Test İstasyonu

PIC16F877A tabanlı, PC'den kumanda edilen DC motor test ve izleme sistemi. Mikrodenetleyici yazılımı
tamamen Assembly (PIC-AS) ile, PC arayüzü Python (PySide6) ile geliştirilmiştir.

## İçindekiler

1. [Genel bakış ve özellikler](#1-genel-bakış-ve-özellikler)
2. [Donanım](#2-donanım)
3. [Yazılım mimarisi](#3-yazılım-mimarisi)
4. [Haberleşme protokolü](#4-haberleşme-protokolü)
5. [Derleme](#5-derleme)
6. [PIC'e yükleme](#6-pice-yükleme)
7. [PC arayüzü](#7-pc-arayüzü)
8. [Simülasyon (Windows, PICSimLab)](#8-simülasyon-windows-picsimlab)
9. [Donanım testi ve kalibrasyon](#9-donanım-testi-ve-kalibrasyon)
10. [Testler](#10-testler)
11. [Klasör yapısı](#11-klasör-yapısı)

---

## 1. Genel bakış ve özellikler

Sistem motorun hızını ve yönünü PC'den kontrol eder; çalışma sırasında titreşimi (MPU6050, I2C) ve
sıcaklığı (NTC, ADC) ölçerek telemetriyi seri port üzerinden PC'ye iletir. Otomatik test modunda motor
farklı hız ve yönlerde çalıştırılır, ölçümler sınır değerlerle karşılaştırılarak **GEÇTİ / KALDI**
sonucu üretilir. Test geçmişi kaydedilerek motorun sağlık durumu zaman içinde izlenir.

- **Motor kontrolü:** PWM ile hız (CCP1 + Timer2, 15,625 kHz), L298N ile yön; rampalı kalkış/duruş,
  güvenli yön değiştirme (önce durma, sonra ters yön).
- **Ölçüm:** MPU6050 ile 3 eksen ivme (100 Hz), NTC ile motor sıcaklığı (10 Hz, 4'lü ortalama).
- **Haberleşme:** Donanım USART, 38400 baud, XOR sağlamalı ASCII paket protokolü, kesmeli halka tamponlar.
- **PC'den bağımsız güvenlik:** acil stop (komut veya RB0 harici kesmesi, L298N hızlı fren), aşırı
  sıcaklıkta hız sınırlama ve durdurma, bağlantı kopmasında otomatik durma, I2C sensör arızasında
  kilitlenmeden çalışmaya devam.
- **PC arayüzü:** canlı titreşim, FFT, sıcaklık ve hız grafikleri; otomatik test; motor sağlık takibi;
  donanım olmadan çalışmak için sanal cihaz ve arıza senaryoları.
- **Firmware kuralları:** saf Assembly, ana döngüde bekleme döngüsü yok (zamanlama Timer1 kesmesiyle),
  kesmede W/STATUS/PCLATH/FSR saklanır, bank seçimi her erişimde `BANKSEL` ile.

---

## 2. Donanım

### Bileşenler

| Bileşen | Açıklama |
|---|---|
| Mikrodenetleyici | PIC16F877A (40 pin DIP), 5 V, 16 MHz kristal (HS) → Fcy = 4 MHz, Tcy = 250 ns |
| Motor sürücü | L298N; ENA jumper'ı çıkarılmış (ENA = donanım PWM), IN1/IN2 yön; ayrı 7,4–9 V besleme |
| Motor | 130 tipi fırçalı DC motor, 3–6 V |
| İvmeölçer | GY-521 (MPU6050), AD0 = GND → I2C adresi 0x68 |
| Sıcaklık | LM393 NTC modülü (10 kΩ NTC + 10 kΩ bölücü), analog çıkış (AO) |
| Butonlar | 2 adet, harici 10 kΩ pull-down (basılınca 1); PORTB dahili pull-up'ları kapalı |
| LED'ler | RD2 "sistem çalışıyor" (kalp atışı), kırmızı, sarı ve yeşil durum LED'leri |
| PC bağlantısı | USB–TTL UART dönüştürücü, 5 V seviye (CH340 / CP2102 / FT232) |
| Programlayıcı | PICkit 2 (ICSP) |

Tüm GND'ler ortaktır; motor beslemesi PIC'in 5 V hattından ayrıdır.

### Pin bağlantı tablosu

| PIC pini | No | Bağlantı | Yön | Görev |
|---|---|---|---|---|
| RC6/TX | 25 | USB–UART RX | çıkış | Telemetri (PIC → PC) |
| RC7/RX | 26 | USB–UART TX | giriş | Komut (PC → PIC) |
| RC3/SCL | 18 | MPU6050 SCL | I2C | I2C saat (100 kHz) |
| RC4/SDA | 23 | MPU6050 SDA | I2C | I2C veri |
| RC2/CCP1 | 17 | L298N ENA | çıkış | PWM hız |
| RD0 | 19 | L298N IN1 | çıkış | Yön 1 |
| RD1 | 20 | L298N IN2 | çıkış | Yön 2 |
| RD2 | 21 | LED (tek renk) | çıkış | Sistem çalışıyor: 1 Hz kalp atışı, her durumda |
| RD3 | 22 | Kırmızı LED | çıkış | Acil stop / aşırı sıcaklık / bağlantı durumu |
| RD4 | 27 | Sarı LED | çıkış | Herhangi bir uyarı |
| RD5 | 28 | Yeşil LED | çıkış | Normal çalışma |
| RA0/AN0 | 2 | NTC modülü AO | analog | Motor sıcaklığı (ADC) |
| RB0/INT | 33 | Buton 1 | giriş, kesme | Acil stop (yükselen kenar) |
| RB1 | 34 | Buton 2 | giriş | Yön değiştirme |
| MCLR | 1 | 10 kΩ → VDD, PICkit 2 VPP | | Reset / programlama |
| RB6, RB7 | 39, 40 | PICkit 2 PGC, PGD | | Programlama |
| OSC1, OSC2 | 13, 14 | 16 MHz kristal + yük kondansatörleri | | Saat |

Bütün LED'ler (RD2–RD5) PORTD gölge yazmacı üzerinden her 10 ms baştan hesaplanıp tek yazmayla güncellenir.

---

## 3. Yazılım mimarisi

Firmware tek dosyadır: [`firmware/src/main.asm`](firmware/src/main.asm). Dosyanın başındaki
**İÇİNDEKİLER** yorumu bölüm numaralarını, her bölümün görevini ve etiketlerini listeler.

### Ana döngü

Ana döngü hiç beklemez. Her turda sırayla:

1. Acil stop kesmesi geldiyse kilidi kurar (`estop_service`).
2. RX tamponundan bir bayt alıp paket ayrıştırıcısına verir (`parser_service`).
3. Timer1'in saydığı yeni bir 10 ms dilimi varsa zamanı gelen görevleri çalıştırır.

USART alım ve gönderimi kesmeyle, halka tamponlar üzerinden yapılır (RX 32 bayt Bank 1'de, TX 64 bayt
Bank 2'de). Tamponda yer yoksa paket bütün olarak atlanır; ana döngü UART'ı hiç beklemez.

### Kesme kaynakları

Tek kesme vektörü (0x0004). Kaynaklar şu öncelik sırasıyla kontrol edilir:

| Kaynak | Bayrak | Kesmede yapılan |
|---|---|---|
| Timer1 taşması | TMR1IF | TMR1'e yeniden yükleme değeri **eklenir** (giriş gecikmesi birikmez), tick sayacı artar |
| RB0/INT | INTF (INTE açıkken) | IN1 = IN2 = 1, CCPR1L = 0 (fren), `estop_irq` bayrağı; kilidi ana döngü kurar |
| USART alım | RCIF | OERR/FERR kontrolü, bayt RX tamponuna |
| USART gönderim | TXIF (TXIE açıkken) | TX tamponundan TXREG'e bir bayt |

Bağlam kaydı (W, STATUS, PCLATH, FSR) ortak RAM'dedir (0x70–0x7F), böylece kesme hangi bankta gelirse
gelsin aynı adrese yazılır.

### Görev periyotları

| Periyot | Görev | İçerik |
|---|---|---|
| 10 ms | `task_10ms` | LED'ler, yön butonu (30 ms süzgeç), acil stop butonu, bağlantı bekçisi, motor durum makinesi ve rampa, MPU6050 okuma, `$V` |
| 100 ms | `task_100ms` | ADC (AN0) okuma, 4'lü ortalama, aşırı sıcaklık durumu, `$T` |
| 500 ms | `task_500ms` | 1 Hz yanıp sönme fazı (RD2 kalp atışı, bağlantı koptu deseni) |
| 1 s | 10 ms görevinde sayaçla | `$E` hata sayaçları; sensör yoksa MPU6050'yi yeniden başlatma denemesi |

### Çevre birimi ayarları

| Birim | Yazmaçlar | Hesap |
|---|---|---|
| USART | SPBRG = 25, TXSTA = 0x24 (BRGH = 1), RCSTA = 0x90 | 16 MHz / (16 × 26) = 38 461,5 baud, hata %0,16 |
| Timer1 | T1CON = 0x01 (1:1), yeniden yükleme 0x63C0 + 7 | 10 ms / 250 ns = 40 000 sayım; +7 toplama sırasındaki durdurma telafisi |
| PWM | PR2 = 0xFF, T2CON = 0x04 (1:1), CCP1CON = 0x0C, CCPR1L = 0–204 | 256 × 4 × 62,5 ns = 64 µs → 15,625 kHz; görev = CCPR1L / 256 |
| ADC | ADCON1 = 0x0E (sola yaslı, yalnız AN0), ADCON0 = 0x81 (Fosc/32) | Tad = 2 µs, dönüşüm 24 µs, 8 bit sonuç (ADRESH) |
| I2C | SSPCON = 0x28 (master), SSPADD = 39, SSPSTAT = 0xC0 | 16 MHz / (4 × 40) = 100 kHz; her bekleme zaman aşımlı (≈2 ms) |
| MPU6050 | PWR_MGMT_1 = 0x01, CONFIG = 0x03, ACCEL_CONFIG = 0x08 | Uyan + gyro PLL saati, DLPF ≈44 Hz, ±4 g (8192 LSB/g) |
| CONFIG | 0x3F72 | HS osilatör, WDT kapalı, PWRT ve BOR açık, LVP kapalı |

### Motor durum makinesi

```
ÇALIŞIYOR ─(yeni yön)→ YAVAŞLIYOR ─(hız 0)→ BEKLİYOR (200 ms) ─(yön pinleri değişir)→ HIZLANIYOR ─(hedef)→ ÇALIŞIYOR
```

Hız her 10 ms'de 4 adım değişir (0 → 204: 510 ms). Yön pinleri yalnızca hız 0 iken değişir.
`PWM_MAX = 204` (%80): 6 V'luk motor 9 V beslemede %100 görevle zorlanır.

### Durum kodları

`$T` paketindeki `ss` alanı. Birden fazla durum varsa en öncelikli olan (tablodaki en üstteki) yazılır;
bayraklar hepsini gösterir.

| ss | Durum | Motor |
|---|---|---|
| `40` | Acil stop kilidi (`$X` veya RB0 butonu) | Fren; `$S`/`$D` → `$N,3` |
| `30` | Kritik sıcaklık | Rampayla durdu; soğuyana kadar `$S` → `$N,3` |
| `10` | Sıcaklık uyarısı | Hız 102 (PWM_MAX / 2) ile sınırlı |
| `20` | Bağlantı koptu (1 s geçerli paket yok) | Rampayla durdu |
| `11` | Sensör yok (MPU6050 cevap vermiyor) | Normal çalışır, `$V` sıfır |
| `00` | Normal, sabit hız | |
| `01` | Yön değişimi: yavaşlıyor | |
| `02` | Yön değişimi: 200 ms bekleme | |
| `03` | Yön değişimi sonrası hedefe hızlanıyor | |

LED'ler (her 10 ms güncellenir):

| LED | Pin | Anlamı |
|---|---|---|
| Kalp atışı | RD2 | 500 ms yanık / 500 ms sönük (1 Hz), durumdan bağımsız (acil stop dahil); sabit kalırsa firmware çalışmıyordur |
| Kırmızı | RD3 | sürekli = acil stop · 4 Hz = aşırı sıcaklık · 1 Hz = bağlantı koptu · sönük = normal (bu öncelikle) |
| Sarı | RD4 | herhangi bir uyarı: bağlantı yok, sensör yok, sıcaklık uyarısı/kritik |
| Yeşil | RD5 | hiçbir uyarı ve acil stop yok |

### Güvenlik davranışları

**Acil stop.** İki kaynak aynı kilidi kurar: `$X` komutu ve RB0 butonu.

1. Yön pinleri IN1 = IN2 = 1, ardından PWM kapatılıp ENA = 1 yapılır: L298N motoru hızlı frenler.
   Rampa yoktur.
2. Hedef ve anlık hız 0; `$T`'de `hhh = 000`, `D = B`, `ss = 40`, bayrak bit2. Kırmızı LED sürekli yanar.
3. Kilitliyken `$S`, `$D` ve yön butonu reddedilir; `$P`, `$X`, `$R` kabul edilir.

RB0 kesmesi freni birkaç mikrosaniyede uygular (simülatörde kenardan 30–49 komut çevrimi, 7,5–12,3 µs).
Buton yanıt paketi üretmez; durum `$T`'den izlenir. Zıplama veya basılı tutma kilidi yalnızca bir kez kurar.

Kilidi açmak:

- **`$R`**: PWM yeniden açılır (görev 0), IN1 = IN2 = 0, yön S, kilit kalkar. Buton hâlâ basılıysa
  `$R` → `$N,3`. Kilit yokken `$R` zararsızdır (`$K,R`).
- **Yerel açma**: yalnızca bağlantı kopukken (bayrak bit1), buton bırakılıp yeniden **2 s basılı
  tutulursa**. Kilidi koyan basış bırakılmadan veya PC bağlıyken uzun basış kilidi açmaz.

İki durumda da motor kendiliğinden kalkmaz; yeni `$S` ve `$D` gerekir.

Kesme ile ana döngünün PORTD/CCPR1L yazmaları çakışmasın diye ana döngü bu yazmaçlara yalnızca kısa bir
kritik bölgeden (GIE = 0) yazar ve kilit veya kesme bayrağı varsa freni yeniden zorlar; kesme hangi
komut çevriminde gelirse gelsin fren ezilmez.

**Aşırı sıcaklık.** Koruma `ttt`'deki 4'lü ortalama üzerinde, ham ADC eşikleri ve histerezisle çalışır.
Eşikler tahmindir, devrede kalibre edilir (bkz. [bölüm 9](#9-donanım-testi-ve-kalibrasyon)).
NTC yönü devrede ölçüldü: ısınınca ADC değeri azalır (NTC bölücünün alt tarafında), firmware
varsayılanı `TEMP_RISES_WITH_ADC = 0`.

| Sabit | Değer (yön 0, varsayılan) | Değer (yön 1) | Yaklaşık | Anlamı |
|---|---|---|---|---|
| `OVERTEMP_WARN_RAW` | 59 | 196 | ~55 °C | Uyarı: uygulanan hız 102 ile sınırlanır |
| `OVERTEMP_CRIT_RAW` | 38 | 217 | ~70 °C | Kritik: motor rampayla durur |
| `TEMP_HYST` | 8 | 8 | ~3–4 °C | Çıkış eşiği: yön 0'da 67, yön 1'de 188 |

Yön 0'da karşılaştırmalar ters çevrilir (küçük ADC = sıcak). Bölücü VDD tarafına bağlanırsa
`-DTEMP_RISES_WITH_ADC=1` ile derlenir. PC tarafındaki °C çevirisi aynı yönü kullanmalıdır.

- **Normal → uyarı** (ortalama ≥ uyarı): ss `10`, bayrak bit3. Hedef hız korunur, yalnızca uygulanan hız
  102'de tutulur; uyarı bitince motor eski hedefe kendiliğinden döner.
- **→ kritik** (ortalama ≥ kritik): ss `30`, bayrak bit3, hedef 0, motor rampayla durur. Kilit yoktur
  ama kritik sürdükçe `$S` → `$N,3`.
- **→ normal**: ortalama çıkış eşiğinin altına inince. Kritikten çıkınca motor duruyor kalır; yeniden
  çalıştırmak için yeni `$S` gerekir (yön korunur).
- Tek bir sıçrayan ölçüm ortalamayı ~1/4 oranında etkiler, korumayı tetiklemez.

**Bağlantı bekçisi.** Sağlaması doğru her paket (ping, komut, reddedilen ama sağlaması doğru paket)
1 s'lik sayacı sıfırlar; sağlaması yanlış veya yarım paketler sıfırlamaz. PC 200 ms'de bir `$P*50`
gönderir. 1 s geçerli paket gelmezse:

- hedef hız 0, motor rampayla durur (~0,5 s), yön S, sürücü serbest;
- `$T` bayrak bit1 = 1, ss `20` (daha öncelikli durum yoksa); kırmızı LED 1 Hz, sarı LED yanar.

Bağlantı dönünce bayrak hemen kalkar ama motor kendiliğinden kalkmaz: yeni `$S` ve `$D` gerekir. Bağlantı
kopukken yön butonu yön değiştirebilir, hız 0 olduğu için motor dönmez.

**Sensör arızası.** Her I2C beklemesi zaman aşımlıdır; sensör cevap vermezse `$V` sıfır gönderilir, ss
`11`, bayrak bit0 = 0, I2C hata sayacı artar ve sensör her 1 s'de yeniden başlatılmaya çalışılır. SDA 0'da
takılı kalırsa 9 saat darbesi ve STOP ile hat kurtarılır. Motor ve UART bu sırada normal çalışır.
Motor dönerken gürültüden kaynaklanan tek okuma hataları da bu yolla 1 s'lik kesinti olarak görünür;
arayüz bunları süzer: sensör 2 s'den uzun yoksa "sensör yok" der ve günlüğe yazar, daha kısa kesintileri
"İletişim ve hatalar" panelinde "Sensör kesintisi" sayacında toplar. Sensör yokken gelen ve üç ekseni 0
olan `$V` örnekleri grafiğe, RMS / tepe / FFT'ye, otomatik teste ve sağlık hesabına katılmaz.

---

## 4. Haberleşme protokolü

Protokol sürümü v1.0 (açılış paketi `$I`'da). PC tarafındaki uygulama:
[`gui/protocol.py`](gui/protocol.py); firmware'de ayrıştırıcı bölüm 14, gönderim bölüm 15.

### 4.1 Fiziksel katman

| Ayar | Değer |
|---|---|
| Baud | **38400** (9600, 100 Hz titreşim telemetrisine yetmez) |
| Çerçeve | 8N1, akış kontrolü yok |
| Seviye | 5 V TTL, USB–UART dönüştürücü |
| Kapasite | 38400 / 10 bit = 3840 bayt/s |

### 4.2 Paket biçimi ve sağlama

```
$<tip>[,alan1,alan2,...]*<CS>\r\n
```

- `$` paket başıdır ve paketin içinde başka yerde geçmez. `<tip>` tek büyük harftir.
- Alanlar virgülle ayrılır ve **sabit genişliktedir**: ondalık 3 hane (`000`–`255`), hex 4 hane
  (`0000`–`FFFF`, 16 bit ikiye tümleyen) veya hex 2 hane. Hex büyük harftir.
- `<CS>`: `$` ile `*` **arasındaki** tüm karakterlerin XOR'u, 2 haneli hex. PIC gelen pakette büyük veya
  küçük harfi kabul eder.
- PIC her paketi `\r\n` ile bitirir. PC'nin göndermesi önerilir ama şart değildir (PIC yok sayar).
- PC → PIC paketlerinde gövde en fazla 16 karakterdir.

Örnek: `S,128` → `0x53 ^ 0x2C ^ 0x31 ^ 0x32 ^ 0x38 = 0x44` → `$S,128*44\r\n`.

```python
def checksum(body: str) -> int:
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return cs

def make_packet(body: str) -> bytes:
    return f"${body}*{checksum(body):02X}\r\n".encode("ascii")
```

### 4.3 PC → PIC komutları

| Paket | Örnek | Anlamı | Yanıt |
|---|---|---|---|
| `$S,ddd` | `$S,128*44` | Hedef hız 0–255; 204'ün üstü 204'e kesilir. Rampayla uygulanır; sıcaklık uyarısında 102 ile sınırlı | `$K,S*34` |
| `$D,F` | `$D,F*2E` | Yön ileri | `$K,D*23` |
| `$D,R` | `$D,R*3A` | Yön geri | `$K,D*23` |
| `$D,S` | `$D,S*3B` | Dur: hız rampayla 0, sonra sürücü serbest (IN1 = IN2 = 0) | `$K,D*23` |
| `$X` | `$X*58` | Acil stop | `$K,X*3F` |
| `$R` | `$R*52` | Acil stop kilidini aç | `$K,R*35` |
| `$P` | `$P*50` | Ping (bağlantı canlı) | yok |

- `$S` alanı tam 3 hanedir: `$S,5` veya `$S,0128` biçim hatası, 255'ten büyük değer de biçim hatasıdır.
- Hız ve yön bağımsızdır: motor ancak yön F/R **ve** hız > 0 iken döner. İkisi ayrı paketlerle gönderilir.
- Dönen motora ters yön verilirse güvenli sırayı PIC uygular (bölüm 3); PC'nin beklemesi gerekmez.

### 4.4 Yanıtlar ve hata kodları

Her geçerli komuta `$K,<tip>` döner (ping hariç). Hatalı pakete `$N,<kod>`:

| Paket | Kod | Ne zaman |
|---|---|---|
| `$N,1*53` | 1 sağlama hatası | `*`'tan sonraki iki hane hesaplanan XOR ile tutmuyor |
| `$N,2*50` | 2 bilinmeyen komut | Sağlama doğru ama tip S/D/X/R/P değil (ör. `$Q*51`) |
| `$N,3*51` | 3 kilitli / reddedildi | Kilitliyken `$S`/`$D`; kritik sıcaklıkta `$S`; buton basılıyken `$R` |
| `$N,4*56` | 4 biçim hatası | Gövde 16 karakterden uzun; paket bitmeden yeni `$` (yarım paket); sağlama hanesi hex değil; alan sayısı veya uzunluğu yanlış (`$S,5`, `$X,1`, `$D,Q`); `$S` > 255 |

- Biçim kilitten önce kontrol edilir: kilitliyken bozuk bir `$S` gelirse `$N,4` döner.
- `$` görülmeden gelen baytlar sessizce yok sayılır. Yarım paket + yeni `$`: yarım paket için `$N,4`,
  yeni paket normal işlenir.
- PC her komuttan sonra `$K`'yı bekler; ~100 ms içinde gelmezse veya `$N,1` gelirse komutu yeniden
  gönderir. Tüm komutlar tekrara uygundur (aynı komutu iki kez almak zararsızdır).

### 4.5 PIC → PC paketleri

**`$V` – ivme, her 10 ms (100 Hz)**

```
$V,xxxx,yyyy,zzzz*CS        örnek: $V,1234,FEDC,2000*78
```

X, Y, Z: MPU6050 ham ivmesi, 4 hex hane, 16 bit ikiye tümleyen, ±4 g aralığında **8192 LSB/g**
(`2000` = +1,00 g; `FEDC` = −292 = −0,036 g). Sensör yoksa `$V,0000,0000,0000*7A`.

**`$T` – durum, her 100 ms (10 Hz)**

```
$T,ttt,hhh,D,ss,ff*CS       örnek: $T,087,128,F,00,01*3B
```

| Alan | Biçim | Anlamı |
|---|---|---|
| `ttt` | 3 ondalık | Sıcaklık, ham ADC 0–255, son 4 ölçümün (400 ms) ortalaması; °C çevirisi PC'de |
| `hhh` | 3 ondalık | Anlık PWM hızı 0–204 (rampanın o anki değeri) |
| `D` | harf | `F` ileri, `R` geri, `S` serbest, `B` fren (acil stop) |
| `ss` | 2 hex | Durum kodu (bölüm 3) |
| `ff` | 2 hex | Bayraklar |

| Bit | Değer | Bayrak |
|---|---|---|
| 0 | 0x01 | Sensör var (MPU6050 çalışıyor) |
| 1 | 0x02 | Bağlantı koptu (1 s geçerli paket yok) |
| 2 | 0x04 | Acil stop kilidi |
| 3 | 0x08 | Aşırı sıcaklık: uyarı veya kritik (hangisi olduğu `ss`'de) |
| 4 | 0x10 | Önceki `$T`'den beri en az bir paket TX tamponu dolu olduğu için atlandı |
| 5–7 | | Ayrılmış, 0 |

| Örnek | Anlamı |
|---|---|
| `$T,087,128,F,00,01*3B` | Normal, ileri 128, sensör var |
| `$T,087,012,F,00,01*33` | Hız rampayla yükseliyor |
| `$T,127,000,S,11,00*2F` | Sensör yok, motor duruyor |
| `$T,087,000,S,20,03*25` | Sensör var, bağlantı koptu |
| `$T,087,000,S,20,13*24` | Bağlantı koptu ve paket atlandı |
| `$T,201,102,F,10,09*36` | Sıcaklık uyarısı: hız 102'ye sınırlandı |
| `$T,224,000,F,30,09*30` | Kritik sıcaklık: motor durdu |
| `$T,000,000,B,40,04*3A` | Acil stop, sensör yok |
| `$T,087,000,B,40,05*34` | Acil stop, sensör var |
| `$T,087,000,B,40,07*36` | Acil stop + bağlantı koptu (ss yine `40`) |

**`$E` – hata sayaçları, her 1 s**

```
$E,aa,bb,cc,dd*CS           örnek: $E,03,01,05,0C*31
```

| Alan | Sayaç |
|---|---|
| `aa` | Sağlama hataları (`$N,1` sayısı) |
| `bb` | UART alım hataları: OERR + FERR + RX tampon taşması |
| `cc` | I2C hataları (sensör yokken her 1 s'lik başlatma denemesi de sayılır) |
| `dd` | TX tamponu dolu olduğu için atlanan paketler |

Sayaçlar 2 hex hane, açılıştan beri toplamdır ve 255'te (FF) doyar. İlk `$E` ~0,55 s'de gelir (`$T` ile
aynı 10 ms dilimine düşmesin diye kaydırılmıştır).

**`$I` – açılış**

```
$I,MOTOR TEST v1.0*61
```

Reset veya açılışta bir kez gönderilir. PC bunu görürse PIC'in yeniden başladığını (hız/yön sıfırlandı,
kilit kalktı) anlar.

### 4.6 Zamanlama ve bant genişliği

| Paket | Uzunluk (`\r\n` dahil) | Sıklık | bayt/s |
|---|---|---|---|
| `$V` | 22 | 100 Hz | 2200 |
| `$T` | 23 | 10 Hz | 230 |
| `$E` | 19 | 1 Hz | 19 |
| **Toplam** | | | **2449 / 3840 = %63,8** |

- En yoğun 10 ms diliminde `$V` + `$T` = 45 bayt; 64 baytlık TX tamponu bunu bir sonraki dilimde eritir.
- Tamponda paketin tamamına yer yoksa paket hiç yazılmaz (yarım paket çıkmaz); `$E dd` artar, sonraki
  `$T`'de bayrak bit4 kurulur. PC zaman damgasını kendi alım zamanına göre tutmalıdır.
- PIC gelen baytları 32 baytlık RX tamponuna kesmeyle alır, ana döngü her turda bir bayt ayrıştırır.

### 4.7 PC tarafı için önerilen akış

1. Gelen akışta `$` ile başlayıp `*XX` ile biten paketleri ayır, sağlamayı kontrol et; tutmayanı say ve at.
2. Arka planda 200 ms'de bir `$P*50` gönder.
3. Komut gönder → `$K` bekle (≤ 100 ms) → gelmezse 2 kez daha dene → olmazsa kullanıcıya hata göster.
4. 1 s'den uzun süre hiç paket gelmezse "PIC yanıt vermiyor" göster (normalde saniyede 100 `$V` gelir).
5. `$T` bayrak bit1 = 1: PIC, PC'yi duymuyor (PC → PIC yönü kopuk).
6. `$I`: PIC reset oldu, hız/yön göstergelerini sıfırla.
7. ss `40`: acil stop, kilit açma (`$R`) düğmesi sun; `$R` → `$N,3` ise karttaki buton hâlâ basılıdır.
   ss `30`/`10`: sıcaklık uyarısı; `30`'dan çıkınca motoru yeniden başlatmak için `$S` gerekir.

### 4.8 Örnek oturum

```
PIC: $I,MOTOR TEST v1.0*61
PIC: $V,0000,0000,0000*7A          (her 10 ms)
PC : $P*50                         (her 200 ms, yanıt yok)
PC : $S,128*44
PIC: $K,S*34
PC : $D,F*2E
PIC: $K,D*23
PIC: $T,087,012,F,00,01*33         (hız rampayla 128'e çıkıyor)
PC : $S,300*4C
PIC: $N,4*56                       (aralık dışı)
PC : $X*58
PIC: $K,X*3F
PIC: $T,087,000,B,40,05*34         (fren, kilit)
PC : $D,R*3A
PIC: $N,3*51                       (kilitli)
PC : $R*52
PIC: $K,R*35
```

---

## 5. Derleme

Gereksinimler: MPLAB X IDE 6.35 ve MPLAB XC8 (PIC-AS) 3.10 veya üzeri, PIC16Fxxx DFP.

**MPLAB X ile:** `firmware/MotorTest.X` projesini açın ve **Clean and Build** çalıştırın.
Derleyici veya pack sürümü farklıysa MPLAB X proje özelliklerinden kurulu olanı seçmeyi önerir.

```
firmware/MotorTest.X/dist/default/production/MotorTest.X.production.hex
```

**Komut satırından (macOS / Linux):**

```bash
firmware/build.sh
```

Çıktı `firmware/build/main.hex` (ayrıca liste ve map dosyaları). Araç yolları farklıysa `PICAS` ve `DFP`
ortam değişkenleriyle verilir; `OUT_DIR` çıktı klasörünü (`firmware/` klasörüne göre), `EXTRA_ASFLAGS`
derleme seçeneklerini değiştirir:

```bash
OUT_DIR=build/ntc1 EXTRA_ASFLAGS="-DTEMP_RISES_WITH_ADC=1" firmware/build.sh
```

MPLAB X projesi ile `build.sh` aynı seçenekleri kullanır (`-xassembler-with-cpp`, `-Wa,-a`,
`-presetVec=0h`, `-pintVec=4h`) ve **aynı hex dosyasını** üretir. MPLAB X projesi komut satırından da
derlenebilir (`firmware/` içinden):

```bash
prjMakefilesGenerator.sh MotorTest.X@default && make -C MotorTest.X CONF=default build
```

Bellek kullanımı: program 2170 / 8192 kelime (%26,5), RAM 216 / 368 bayt (%58,7). Kod 2048 kelimelik
sayfaya sığmadığı için iki bölüme (psect) ayrılmıştır; sayfa geçen her çağrı `PAGESEL` ile yapılır.

Hex dosyaları repoda tutulmaz; her zaman kaynaktan derlenir.

---

## 6. PIC'e yükleme

Programlayıcı **PICkit 2**'dir. MPLAB X 6.35 ve MPLAB IPE PICkit 2'yi desteklemez: hex MPLAB X veya
`build.sh` ile üretilir, yükleme PICkit 2'nin kendi yazılımıyla yapılır. Konfigürasyon kelimesi (0x3F72)
hex'in içindedir, elle ayar gerekmez.

**Bağlantı** (6 pinli başlık, ok işareti pin 1): 1 VPP → MCLR (pin 1), 2 VDD → pin 11/32, 3 VSS → pin
12/31, 4 PGD → RB7 (pin 40), 5 PGC → RB6 (pin 39), 6 boş. MCLR'de 10 kΩ pull-up bulunmalıdır. LVP kapalı
olduğu için yüksek gerilimle (VPP ≈ 13 V) programlanır; RB3/PGM bağlanmaz.

**Besleme:** Kartı kendi 5 V'undan besleyin. PICkit 2'den besleme yalnızca ~25 mA verebilir; bu durumda
L298N, motor, MPU6050 ve LED'ler bağlı olmamalıdır. Programlama sırasında motor beslemesi kapalı olmalıdır.

### Windows: PICkit 2 Programmer v2.61

1. PICkit 2'yi takın, programı açın: "PICkit 2 found and connected". Kart beslemesini açın.
2. Program Midrange ailesini tarar ve **Device: PIC16F877A** yazar. Algılamazsa **Device Family →
   Midrange** (alt menü varsa **Standard**) seçin; gerekirse listeden `PIC16F877A`'yı seçin.
3. Kart PICkit 2'den beslenecekse: **Programmer → Target VDD Source → Force PICkit 2**, VDD 5,0 ve
   **VDD PICkit 2 → On**. Kendi beslemesiyle çalışıyorsa **Auto-Detect** kalsın.
4. **File → Import Hex** → hex dosyası. "Hex file successfully imported" ve Configuration alanında `3F72`
   görülmelidir.
5. **Write** → "Programming Successful."
6. **Verify** → "Verify Successful."
7. Çalıştırmak için **/MCLR** kutusu işaretsiz olmalıdır (işaretliyse PIC resette tutulur) ya da PICkit 2
   ayrılıp kart resetlenir.

Kalibrasyon sırasında **Tools → Auto Import Hex + Write Device** hex her derlendiğinde otomatik yükler.

### macOS / Linux: pk2cmd

`pk2cmd` (v1.20) kurulu olmalı ve `PK2DeviceFile.dat` aynı klasörde veya `-B` ile verilen klasörde
bulunmalıdır. Linux'ta USB erişimi için `sudo` veya udev kuralı gerekebilir.

Bağlantıyı ve cihazı kontrol etme (cihaz kimliği ~0E2x, "Operation Succeeded"):

```bash
pk2cmd -PPIC16F877A -I
```

Silme + yazma + doğrulama ("Program Succeeded", "Verify Succeeded"):

```bash
pk2cmd -PPIC16F877A -Ffirmware/build/main.hex -M -Y
```

Çalıştırma (MCLR'yi bırakır):

```bash
pk2cmd -PPIC16F877A -R
```

Kartı PICkit 2'den beslemek için `-T` eklenir; cihaz dosyası başka yerdeyse `-B/usr/share/pk2` gibi verilir.

### Sorun giderme

| Belirti | Kontrol |
|---|---|
| "PICkit 2 not found" | USB kablosu; başka program PICkit 2'yi kullanıyor mu; pk2cmd'de USB izni |
| "No device detected", kimlik 0000 / 3FFF | Kart besleniyor mu, VSS, MCLR pull-up, PGD/PGC yer değiştirmiş mi, başlık yönü |
| "Device ID mismatch" | Çip 16F877 mi 16F877A mı |
| "VDD Error" | PICkit 2'den beslerken yük fazla: modülleri ayırın veya kart beslemesini kullanın |
| Write / Verify hatası | Kablo < 15 cm; PGD/PGC'de kondansatör veya LED olmamalı; MCLR'deki kondansatör VPP'yi yavaşlatabilir |
| Yükleme başarılı, program çalışmıyor | /MCLR işaretli kalmış; konfigürasyon `3F72` değil; kristal |

---

## 7. PC arayüzü

Python masaüstü uygulaması (PySide6 + pyqtgraph), [`gui/`](gui) klasöründe. Python **3.10 veya üzeri** gerekir.

### Kurulum

**Windows (PowerShell):**

```powershell
cd gui
py -3 -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python main.py
```

PowerShell betik çalıştırmayı engellerse `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` veya
`.venv\Scripts\activate.bat` (cmd) kullanılır. USB–UART sürücüsü (CH340 / CP2102 / FT232) kurulu
olmalıdır; port Aygıt Yöneticisi'nde `COMx` olarak görünür.

**macOS / Linux:**

```bash
cd gui
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python main.py
```

macOS'ta port `/dev/cu.usbserial-…` veya `/dev/cu.wchusbserial-…` olarak görünür (`cu.` olanı seçin).
Linux'ta kullanıcı `dialout` grubunda olmalıdır. Bağlantı yavaşsa:
`pip install --resume-retries 20 -r requirements.txt`.

### Kullanım

1. Üst çubuktan port seçilip **Bağlan**'a basılır (↻ listeyi yeniler). Kart yoksa **Sanal cihaz** seçilir.
2. **Canlı izleme:** hız kaydırıcısı (%0 = dur, %1 = kalkış PWM'i, %100 = PWM_MAX), İleri / Geri / Dur, **ACİL STOP** (`Esc`), kilit
   açma. Kilitliyken hareket kontrolleri devre dışıdır. Durum kartları, bayraklar, titreşim, FFT (baskın
   frekans işaretli), sıcaklık (firmware eşikleriyle) ve hız grafikleri.
3. **Otomatik test:** motor adı / seri no girilip **Testi Başlat**. İleri %25-50-100 → dur → geri aynı
   sıra → dur; her adımda 2 s oturma + 3 s ölçüm. Sonuç tablosu ve GEÇTİ / KALDI; test kaydedilir.
4. **Sağlık:** motor başına test geçmişi, referans (ilk geçen test), sağlık yüzdesi ve uyarılar.
5. **Ayarlar:** NTC (β = 3950, R25 = 10 kΩ, seri direnç, bölücü yönü), PWM_MAX (204 / 255), test
   sınırları, yeniden bağlanma, kayıt klasörü. `gui/ayarlar.json`'a kaydedilir (repoya girmez);
   varsayılanlar `gui/ayarlar.ornek.json`'dadır.

Hız yüzdesi, motorun ölçülen kalkış eşiğinin (PWM 163) üzerindeki aralığı gösterir: %1–100 doğrusal olarak
"Motor kalkış PWM'i" (Ayarlar, varsayılan 165) ile PWM_MAX arasına eşlenir, %0 durmadır; kontrol panelindeki
"PWM x / 204" göstergesi gönderilen gerçek PWM'dir.
6. **Günlük:** `$K`/`$N` yanıtları, alarmlar, bağlantı olayları; sayaçlarda paket/s, PC tarafı
   sağlama/biçim hataları, komut tekrarları, `$N` kodları ve PIC'in `$E` sayaçları (son 1 s artışıyla).
   "200 ms ping" kutusu kapatılarak PIC'in bağlantı bekçisi gösterilebilir.

**Hesaplar:**

- Sıcaklık: `R_ntc = Rs·adc/(255 − adc)` (ADC ısınınca azalıyorsa, varsayılan) veya `Rs·(255/adc − 1)`;
  `1/T = 1/298,15 + ln(R/R25)/β`. Firmware eşikleri grafikte °C olarak çizilir.
- Titreşim RMS: her eksende ortalama çıkarılır (yerçekimi ve montaj eğimi titreşim değildir), bileşik
  RMS = √(X² + Y² + Z²); tepe, ortalamadan en büyük sapmadır.
- Sağlık: oran = Σ RMS / Σ RMS_referans (aynı yön ve hızdaki adımlar), sağlık = 100 / oran (0–100).

**Kayıtlar:** `gui/kayitlar/<seri no veya ad>/` altında her test için `<zaman>.json` ve
`<zaman>_adimlar.csv`, ayrıca `gecmis.csv`. CSV'ler `;` ayraçlı ve UTF-8 BOM'ludur (Excel'de Türkçe
karakterler doğru açılır).

### Mimari

```
main.py ─ widgets/ (topbar, control, status_cards, charts, autotest_tab, health_tab, settings_tab, log_panel)
   │  olay kuyruğu (30 ms zamanlayıcı): arayüz seri portu hiç beklemez
link.py ── IO iş parçacığı: oku/ayrıştır, 200 ms $P, komut → $K bekle (100 ms) → 3 tekrar → hata,
   │       sessizlik bekçisi (1 s), port hatasında otomatik yeniden bağlanma
   ├─ serial.Serial (gerçek kart, 38400 8N1)
   └─ sim_device.SimSerial → SimDevice (firmware davranışı + fizik modeli)
protocol.py ─ make_packet / parse_packet / StreamParser (Qt'siz)
test_runner.py ─ otomatik test (ayrı iş parçacığı)   health.py ─ kayıt + sağlık   units.py ─ °C, %
```

- Akış ayrıştırıcı `$` dışı baytları atar, yarım paketi yeni `$` görünce bırakır, paketi `*XX` gelince
  bitirir (`\r\n` kaybolsa da sonraki paket bozulmaz), aşırı uzun gövdeyi keser.
- Aynı anda tek komut yanıt bekler; `$X` sıra beklemez. Kaydırıcı sürüklenirken bekleyen `$S` yenisiyle
  değiştirilir. `$N,1` ve zaman aşımı tekrar edilir, `$N,2/3/4` edilmez.

### Sanal cihaz ve arıza senaryoları

**Sanal cihaz** firmware davranışını (protokol, rampa, güvenli yön değişimi, acil stop, bekçi, sıcaklık
koruması) ve basit bir motor fizik modelini taklit eder; arayüz donanımsız tam işlevlidir. Paneldeki
senaryolar:

| Senaryo | Görülen |
|---|---|
| Dengesizlik kaydırıcısı | Titreşim büyür, FFT'de dönme frekansında tepe. ~%10'da sağlık < %80, ~%20'de < %60, %50 ve üstünde test KALDI |
| Aşırı ısınma | ~20 s'de uyarı (ss 10, hız %50 ile sınırlı), ~40 s'de kritik (ss 30, motor durur, `$S` → `$N,3`) |
| Sensör arızası | 2 s sonra ss 11, "sensör yok" günlüğe yazılır; I2C hata sayacı her saniye artar; sıfır `$V` atılır |
| Sensör kesintileri | 1,5–4 s'de bir 1 s'lik kesinti: durum kartı değişmez, "Sensör kesintisi" sayacı artar, grafik sıfıra inmez |
| Hat gürültüsü | Sağlama hataları sayılır; komutlar `$N,1` veya zaman aşımı sonrası tekrarla geçer |
| PC → PIC kopuk | Komutlar 4 denemede yanıtsız kalır; 1 s sonra PIC bekçisi motoru durdurur (bit1, ss 20) |
| PIC sessiz | 1 s'de "PIC yanıt vermiyor"; düzelince akış kendiliğinden döner |
| RB0 butonu | Karttaki acil stop: kilit; basılıyken `$R` → `$N,3` |
| PIC'i resetle | `$I` gelir, firmware sürümü görünür, hız kaydırıcısı sıfırlanır |

Sınırlar: gerçek 130 motoru 100 Hz örneklemenin çok üstünde döner ve frekans katlanır; sanal cihaz
tepenin görünmesi için dönme frekansını 0–47 Hz'e ölçekler. Gerçek kartta FFT tepesi katlanmış frekansta
çıkar, RMS ve sağlık hesabı bundan etkilenmez. Sıcaklık modeli ve titreşim genlikleri temsilidir; gerçek
motorda test sınırları ilk ölçümlere göre ayarlanmalıdır.

---

## 8. Simülasyon (Windows, PICSimLab)

Derlenen hex, kart olmadan [PICSimLab](https://github.com/lcgamboa/picsimlab) içinde çalıştırılıp PC
arayüzüne sanal bir seri port çifti (com0com) üzerinden bağlanır. Aşağıdaki akış Windows'ta
PICSimLab 0.9.3 ve com0com 2.2.2.0 ile denenmiştir:

```
PICSimLab (PICGenios, PIC16F877A, 16 MHz) ── COM1 ⇄ COM2 ── PC arayüzü (gui/main.py)
```

### 8.1 com0com kurulumu (COM1 ↔ COM2)

1. SourceForge'daki com0com projesinden imzalı x64 paketi indirilir:
   `com0com/2.2.2.0/com0com-2.2.2.0-x64-fre-signed.zip`.
2. Paket `setupc` ile kurulur. Kurulum klasöründe yönetici komut isteminden tek bir port çifti oluşturulur:

   ```bat
   setupc install PortName=COM1 PortName=COM2
   ```

   `setupc list` mevcut çiftleri gösterir; fazladan çift `setupc remove <n>` ile kaldırılır.
3. **İki haneli port numarası kullanılmaz.** PICSimLab 0.9.3, COM20 gibi portları açamaz (durum
   çubuğunda `HWSerial: COM20 (ERROR)`); bu yüzden çift COM1 ↔ COM2 olarak kurulur.
4. com0com 2.2.2.0 portları Windows'un "Ports" sınıfına kaydetmez; pyserial bu portları listelemez.
   Arayüz Windows'ta `HKLM\HARDWARE\DEVICEMAP\SERIALCOMM` kayıt anahtarındaki portları da listeye
   ekler; com0com portları listede "Sanal seri port" açıklamasıyla görünür.

### 8.2 PICSimLab kart ve saat ayarı

1. PICSimLab'ı kurun ([sürümler](https://github.com/lcgamboa/picsimlab/releases), Windows kurulum dosyası).
2. **Board** menüsünden **PICGenios**, **Microcontroller** menüsünden **PIC16F877A** seçilir.
   (Breadboard (gpboard) kartına geçişte PICSimLab 0.9.3 çöktü; PICGenios kullanılır.)
3. Ana penceredeki frekans kutusundan saat **16 MHz** yapılır. Firmware'in bütün zamanlaması (baud,
   10 ms tick, PWM) 16 MHz'e göre hesaplanmıştır.
4. **File → Configure** penceresinde **HWSerial** alanı **COM1** yapılır (mikrodenetleyicinin donanım
   UART'ı bu porta bağlanır, 38400 8N1).
5. **File → Load Hex** → `firmware/build/main.hex` (veya MPLAB X çıktısı). **File → Reload Last** aynı
   hex'i yeniden yükler.

### 8.3 Parça bağlantıları

**Modules → Spare parts** penceresinden parçalar eklenir, sağ tık → **Properties** ile pinlere bağlanır.

| Parça (PICSimLab adı) | Parça pini | PIC pini | Not |
|---|---|---|---|
| Potentiometers | Pot 1 çıkışı | RA0/AN0 (2) | NTC yerine. 0–5 V arası; orta konum ≈ ham 127 (~25 °C) |
| Push Buttons | Buton 1 | RB0/INT (33) | Acil stop; **aktif-yüksek** olmalı |
| Push Buttons | Buton 2 | RB1 (34) | Yön değiştirme; **aktif-yüksek** olmalı |
| LEDs | LED 1 / 2 / 3 / 4 | RD2 (21), RD3 (22), RD4 (27), RD5 (28) | Kalp atışı / kırmızı / sarı / yeşil |
| LEDs | LED 5 / 6 | RD0 (19), RD1 (20) | IN1 / IN2 yön pinlerini görmek için |
| DC Motor | PWM / yön girişleri | RC2 (17), RD0 (19), RD1 (20) | H köprülü motor |
| MPU6050 | SDA / SCL | RC4 (23) / RC3 (18) | Adres 0x68 (AD0 düşük); yalnız ham değerler |

**Butonlar aktif-yüksek olmalıdır.** Firmware butonların harici pull-down ile bağlandığını, basılınca
1 okunduğunu varsayar ve RB0 kesmesi yükselen kenarda tetiklenir. Aktif-düşük bırakılırsa RB0 boştayken
1 okunur ve sistem açılışta **acil stop kilidine** girer.

Parça yerleşimi Spare parts penceresindeki **File → Save configuration** ile `.pcf` dosyasına, bütün
çalışma alanı ana penceredeki **File → Save Workspace** ile `.pzw` dosyasına kaydedilir. PWM'i görmek
için **Modules → Oscilloscope** kullanılabilir.

### 8.4 Arayüzü bağlama

PICSimLab, karşı uç açık değilken seri porta yazmaya çalışınca donar. Sıra bu yüzden önemlidir:

1. Arayüzü başlatın (`python main.py`, gui klasöründen), port listesinden **COM2**'yi seçip **Bağlan**'a basın.
2. Ardından PICSimLab'da **File → Reload Last** ile hex'i yeniden yükleyin; simülasyon baştan başlar.
3. Alternatif olarak komut satırı monitörü: `python tools/monitor.py --port COM2`.

### 8.5 Beklenen davranış

| Gözlem | Beklenen |
|---|---|
| Simülasyon başlayınca | RD2 LED'i 1 Hz yanıp söner (her durumda sürer); bağlantı yokken kırmızı (RD3) de 1 Hz, sarı (RD4) yanık |
| Bağlanınca | Akış başlar; PIC'i resetleyince `$I,MOTOR TEST v1.0` görülür; MPU6050 çalışıyorsa yeşil (RD5) yanar, sarı söner |
| MPU6050 parçası yoksa | ss `11` "sensör yok", `$V` sıfır, I2C sayacı her saniye artar (çalışma sürer) |
| Hız ve yön komutu | `$K` yanıtları; IN1/IN2 LED'leri yöne göre yanar; RC2'de PWM, DC Motor parçası döner |
| Potansiyometreyi çevirmek | `ttt` değişir; ısınınca ADC azaldığı için alt bölgede (≤ 59) uyarı, ≤ 38'de kritik |
| Buton 1 | Acil stop: ss `40`, kırmızı LED (RD3) sürekli, RD2 yanıp sönmeye devam eder; `$R` ile açılır |
| Arayüzü kapatmak | 1 s sonra ss `20`, kırmızı LED (RD3) 1 Hz |

PICSimLab'ın UART'ı gerçek zamandan yavaş çalışır: TX tamponu dolup `$T` paketleri atlanabilir (`$T`
bayrak bit4, `$E` dd sayacı). Gerçek donanımda bu görülmez.

### 8.6 Sık sorunlar

| Belirti | Kontrol |
|---|---|
| Durum çubuğunda `HWSerial: COM20 (ERROR)` | İki haneli port; com0com çiftini COM1 ↔ COM2 olarak kurun |
| PICSimLab donuyor | Arayüz COM2'ye bağlı değilken simülasyon çalıştırılmış; önce arayüzü bağlayın, sonra **Reload Last** |
| Arayüzün port listesinde COM2 yok | com0com çifti kurulu mu (`setupc list`); arayüz Windows kayıt anahtarından okur |
| Arayüzde hiç veri yok | HWSerial = COM1, arayüz COM2'de mi; iki uygulama aynı portu açmış olmasın |
| Anlamsız karakter, çok sayıda sağlama hatası | Saat 16 MHz değil |
| Açılışta hemen acil stop (ss `40`) | Butonlar aktif-düşük bırakılmış; RB0 boşta 1 okunuyor |
| Paket hızı 100 `$V`/s'nin altında, `$T` atlanıyor | PICSimLab UART'ı gerçek zamandan yavaş; simülasyona özgü |
| Breadboard kartına geçince çökme | PICGenios kartını kullanın |

---

## 9. Donanım testi ve kalibrasyon

Gerçek devrede kontroller **sırayla** yapılır; bir adım tutmuyorsa düzeltmeden sonrakine geçilmez.
İlk adımlarda motor L298N'den ayrılır veya L298N beslemesi bağlanmaz. Seri haberleşme, arayüz olmadan
komut satırı monitörüyle de izlenebilir (`pip install pyserial` gerekir):

```bash
python3 tools/monitor.py            # portları listeler, seçtirir
python3 tools/monitor.py --ham      # her paketi ham haliyle de yazar
```

Monitör 200 ms'de bir ping atar; komutlar `s 128`, `d f` / `d r` / `d s`, `x`, `r`, `ping` (otomatik
pingi aç/kapat), `ham`, `ozet`, `q`.

### Kontrol listesi

| # | Adım | Beklenen | Görülmezse |
|---|---|---|---|
| 1 | Yükleme (bölüm 6) | Write ve Verify başarılı | Bağlantı, besleme, MCLR pull-up |
| 2 | Açılış, PC bağlı değil | RD2 "sistem çalışıyor" LED'i 1 Hz yanıp söner (500 ms / 500 ms); ilk 1 s kırmızı (RD3) sönük; sonra bağlantı koptu: kırmızı 1 Hz, sarı (RD4) yanık; MPU6050 varsa yeşil (RD5) ilk 1 s yanar; IN1 = IN2 = 0, ENA = 0 V | RD2 hiç yanıp sönmüyorsa firmware çalışmıyor: kristal ve kondansatörleri, MCLR, VDD/VSS, yükleme; kırmızı sürekliyse RB0 pull-down |
| 3 | UART | Monitörde `$I`, saniyede ~100 `$V`; ping açıkken ss `00`/`11`; `ping` kapatılınca ~1 s'de ss `20`; `s 128` → `$K,S`; 1 dakikada sağlama hatası 0 | TX/RX çaprazlığı, GND, port, baud 38400, 5 V TTL |
| 4 | ADC (NTC) | Oda sıcaklığında ham ≈ 127; ısıtınca azalır | AO → AN0; 0/255'te sabitse modül beslemesi; gürültülüyse AN0–GND 100 nF |
| 5 | I2C (MPU6050) | Sensör var bayrağı; düz dururken Z ≈ +1,00 g (`0x2000`), X/Y ≈ 0; eğince eksenler değişir; kablo çekilince ss `11`, takınca ≤ 1 s'de geri gelir | SDA/SCL yer değişimi, AD0 = GND, modül beslemesi, pull-up'lar |
| 6 | PWM (motorsuz) | `s 64` + `d f`: RC2'de 15,6 kHz, ortalama ≈ 1,25 V; `s 255` → hız 204 (≈ 4,0 V); `d r` rampa → 200 ms → yön pinleri değişir | Yön DUR iken hız 0 tutulur; ss acil stop / kritik mi |
| 7 | Motor | Düşük hızdan başlayarak döner; dönerken `d r` önce durur sonra ters kalkar; `x` hızlı fren, `s` → `$N,3`; `r` sonrası yeni komutla kalkar; ping kesilince rampayla durur | L298N beslemesi, ENA jumper'ı, OUT1/OUT2; yön tersse motor uçları |
| 8 | Butonlar ve LED'ler | RB0: anında fren, ss `40`, kırmızı sürekli, RD2 yanıp sönmeye devam eder; basılıyken `r` → `$N,3`; PC yokken bırak + 2 s basılı tut → kilit açılır; RB1 bir basışta tek yön değişimi; LED öncelikleri bölüm 3'teki gibi | Pull-down'lar; RB0 kendiliğinden tetikleniyorsa RB0–GND 100 nF |
| 9 | Gürültü | Motor 204'te 2 dakika, birkaç yön değişimi: `$E` sayaçları artmaz, `$I` tekrar gelmez | Aşağıdaki öneriler |

`$I` paketinin tekrar gelmesi PIC'in resetlendiği anlamına gelir (besleme çökmesi veya gürültü).
Öneriler: motor uçlarına 100 nF seramik; PIC'in VDD–VSS pinlerinin yanına 100 nF + 10–100 µF; L298N
beslemesine 100 µF; motor akımı PIC'in GND yolundan geçmemeli, GND'ler tek noktada birleşmeli.

### Laboratuvar notları

Gerçek devredeki testlerden çıkan bulgular:

- Programlama PICkit 2 Programmer v2.61 ile yapıldı; MPLAB X 6.35 PICkit 2'yi desteklemiyor.
- PICkit 2 programında **Erase**'e basmak içe aktarılmış hex tamponunu da siler. Doğru akış:
  **Import Hex → Write → Verify**.
- Çip breadboard yerine kartın ZIF soketinde programlandı; uzun kabloyla programlama hatalı oldu.
- PIC16F877 (A'sız) ile de çalışır; PICkit 2'de cihaz doğru seçilmelidir.
- PIC ve sensörler gerçek bir 5 V kaynaktan beslenmelidir (USB-TTL modülünün 5 V çıkışından değil).
- Motor gürültüsü RB0 acil stopunu tetikleyebiliyordu: RB0–GND arasına ve motor uçlarına 100 nF eklendi.
- USB-TTL modülü (HW-597B, CH340): jumper VCC–5V konumunda; yalnızca TXD → RC7 (26), RXD → RC6 (25)
  ve GND bağlı.

### Sıcaklık kalibrasyonu

1. Oda sıcaklığındaki ham değeri not edin.
2. NTC'yi ısıtın: ham değerin azaldığını doğrulayın (ölçüldü: ısınınca azalır, `TEMP_RISES_WITH_ADC = 0`).
   Artıyorsa bölücü ters bağlanmıştır; `TEMP_RISES_WITH_ADC` 1 yapılır.
3. Normal çalışmadaki ve "fazla sıcak" kabul edilen sıcaklıktaki ham değerleri ölçün.
4. Uyarı ve kritik eşiklerini aralarında en az ~10 birim olacak şekilde seçin; `TEMP_HYST` ham değerin
   dalgalanmasından büyük kalmalıdır.
5. Doğrulama: uyarıda ss `10` (hız 102), kritikte ss `30` (`s` → `$N,3`), soğuyunca ss `00`.

Ham değer → direnç (NTC GND tarafında, devredeki bağlantı): `R_NTC = 10 kΩ × ham / (255 − ham)`. Arayüzün NTC ayarları
(β, R25, bölücü yönü) aynı devreyle uyumlu olmalıdır.

### Kalibre edilecek sabitler

Hepsi `firmware/src/main.asm` bölüm 3'tedir (satır numaraları yaklaşıktır). Değişiklikten sonra yeniden
derlenip yüklenir ve testler çalıştırılır; `tests/firmware/test_safety.sh` eşik beklentileri de güncellenmelidir.

| Sabit | Satır | Şimdiki | Ne zaman değişir |
|---|---|---|---|
| `TEMP_RISES_WITH_ADC` | ~126 | 0 (ölçüldü: ısınınca azalır) | Bölücü VDD tarafına bağlanırsa 1 |
| `OVERTEMP_WARN_RAW` | ~139 (yön 1: ~134) | 59 (196) | Ölçülen uyarı sıcaklığının ham değeri |
| `OVERTEMP_CRIT_RAW` | ~140 (yön 1: ~135) | 38 (217) | Ölçülen kritik sıcaklığın ham değeri |
| `TEMP_HYST` | ~132 | 8 | Ham değer gürültülüyse artırılır |
| `PWM_MAX` | ~150 | 204 (%80) | Motor ısınıyorsa azaltılır |
| `RAMP_STEP` | ~152 | 4 (0 → 204: 0,5 s) | Kalkışta besleme çöküyorsa azaltılır |
| `DIR_WAIT_TICKS` | ~153 | 20 (200 ms) | Motor yön değişiminde hâlâ dönüyorsa artırılır |
| `ESTOP_HOLD_TICKS` | ~167 | 200 (2 s) | Yerel kilit açma süresi |
| `BTN_STABLE` | ~169 | 3 (30 ms) | Buton zıplaması uzunsa artırılır |
| `RACE_DEMO` | ~130 | 0 | Değiştirilmez (yalnızca test varyantı) |

PC tarafında: NTC β ve R25 değerleri (Ayarlar sekmesi), ivme ölçeği 8192 LSB/g, test sınırları.

---

## 10. Testler

### Arayüz ve protokol (pytest)

```bash
cd gui
python -m pytest            # ~1,5 dk
```

| Dosya | Kapsam |
|---|---|
| `tests/test_protocol.py` | Bu README'deki **bütün örnek paketler** (belgeden otomatik çekilir, sağlamaları doğrulanır), bozuk sağlama, biçim hataları, yarım paket, `\r\n` kaybı, gürültü, rastgele bozulmuş akış |
| `tests/test_e2e_sim.py` | Sanal cihazla uçtan uca: bağlanma, `$K`/`$N`, güvenli yön değiştirme, acil stop kilidi, bekçi, tekrar/zaman aşımı, hat gürültüsü, sessiz PIC, otomatik test GEÇTİ / KALDI, FFT frekansı, sağlık, iptal |
| `tests/test_gui_smoke.py` | Pencere ekransız kurulur, sanal cihazla bütün düğmeler ve arıza senaryoları çalıştırılır; istisna olmamalı |

### Firmware (MPLAB X simülatörü)

Her betik firmware'i derleyip MPLAB X simülatöründe (mdb) SCL uyarı betikleriyle çalıştırır; sonuçlar
`tests/firmware/build/<test>/` altına yazılır. Gereksinim: macOS veya Linux'ta MPLAB X 6.35 ve XC8.

```bash
tests/firmware/test_protocol.sh
```

| Betik | Kontrol | Kapsam |
|---|---|---|
| `test.sh` | 5 | Kırmızı LED (RD3) ve RD2 kalp atışı: birlikte 1 Hz, aralık 500 ms ± 0,5 ms |
| `test_uart.sh` | 11 | USART alım/gönderim, `$I`, gürültülü alım, OERR/FERR kurtarma |
| `test_timer_adc.sh` | 16 | Timer1 periyodu (UART yükü altında 300 periyotta 0 çevrim sapma), ADC, LED zamanlaması |
| `test_motor.sh` | 17 | PWM periyodu ve görev, rampa süreleri, PWM_MAX, güvenli yön değişimi, yön butonu |
| `test_i2c.sh` | 25 | MSSP ayarları, sensör yokken zaman aşımı ve yeniden deneme, hat kurtarma, yazmaç seviyesinde sahte MPU6050 ile başlatma sırası ve veri |
| `test_protocol.sh` | 36 | Komutlar, bütün `$N` kodları, acil stop, bağlantı bekçisi, TX tamponu taşması, tick kaçırmama |
| `test_safety.sh` | 41 | RB0 acil stop gecikmesi, kilit, zıplama, yerel açma, yarış durumu taraması, sıcaklık uyarı/kritik/histerezis, LED öncelikleri, her durumda (acil stop dahil) 1 Hz kalp atışı, iki NTC yönü (varsayılan 0 ve `-D` ile 1) |
| **Toplam** | **151** | |

Simülatörde AN0 boşta 0 V okunduğundan (varsayılan NTC yönünde "çok sıcak"), testler AN0'ı kendileri
sürmüyorsa `test_lib.sh` AN0'a 2500 mV (ham 127, oda sıcaklığı) verir.

Simülatörde test edilemeyenler (bölüm 9'da devrede kontrol edilir): gerçek I2C elektriği ve MPU6050
verisi (simülatör MSSP master modunu çalıştırmaz), USART'ın gerçek baud zamanlaması, eşik
kalibrasyonu, L298N'nin fiziksel freni, motor gürültüsü ve brown-out, gerçek buton zıplaması.

---

## 11. Klasör yapısı

```
firmware/
  src/main.asm          Mikrodenetleyici yazılımı (saf Assembly)
  MotorTest.X/          MPLAB X projesi (src/main.asm'yi kullanır)
  build.sh              Komut satırından derleme → firmware/build/main.hex
gui/
  main.py               Arayüz giriş noktası
  link.py               Seri bağlantı iş parçacığı
  protocol.py           Paket oluşturma ve ayrıştırma
  sim_device.py         Sanal cihaz
  test_runner.py        Otomatik test
  health.py, units.py, settings.py
  widgets/              Arayüz bileşenleri
  tests/                pytest testleri
  requirements.txt, ayarlar.ornek.json, style.qss, pytest.ini
tools/
  monitor.py            Komut satırı seri monitör
tests/firmware/
  test*.sh              Simülatör testleri
  test_lib.sh, test_helpers.py
README.md
```
