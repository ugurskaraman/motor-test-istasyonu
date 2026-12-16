# Gerçek Devre Test Planı (Lab Günü)

Firmware v0.3 · PIC16F877A, 16 MHz · Protokol: [PROTOCOL.md](PROTOCOL.md) · Seri monitör: `tools/monitor.py`

Adımlar **sırayla** yapılır: her adım bir öncekinin çalıştığını varsayar. Bir adım tutmazsa
"Görülmezse" sütunundaki yerlere bakın, düzeltmeden sonrakine geçmeyin. Ölçtüğünüz değerleri
sondaki **kayıt tablosuna** yazın (eşik kalibrasyonu bunlarla yapılacak).

**Güvenlik:** İlk adımlarda motoru L298N'den **çıkarın** veya L298N'nin 7,4-9 V beslemesini
bağlamayın; motor 7. adımda takılır. Acil stop butonu her an erişilebilir olsun.

## 0. Hazırlık

| Ne | Not |
|---|---|
| Hex dosyası | Repoda yok, önce derleyin: MPLAB X'te **Clean and Build** → `firmware/MotorTest.X/dist/default/production/MotorTest.X.production.hex`, veya `firmware/build.sh` → `firmware/build/main.hex` (ikisi aynı) |
| Programlayıcı | **PICkit 2** + Windows'ta "PICkit 2 Programmer v2.61" (veya macOS/Linux'ta `pk2cmd`). MPLAB X 6.35 / IPE PICkit 2'yi desteklemez |
| Bilgisayar | `pip3 install pyserial` (bir kez); USB-UART sürücüsü (CH340 için macOS/Windows sürücüsü gerekebilir) |
| Ölçü aleti | Multimetre; varsa osiloskop (PWM için) |
| Isıtıcı | Saç kurutma makinesi veya parmak (NTC'yi ısıtmak için), mümkünse termometre |
| Kontrol | Tüm GND'ler ortak mı? Motor beslemesi PIC'in 5 V hattından ayrı mı? |

## 1. PIC'e yükleme (PICkit 2)

Labdaki programlayıcı **PICkit 2**. MPLAB X 6.35 ve MPLAB IPE PICkit 2'yi **desteklemiyor**; hex dosyası
MPLAB X / `firmware/build.sh` ile üretilir, yükleme PICkit 2'nin kendi yazılımıyla yapılır:
Windows'ta **PICkit 2 Programmer v2.61** (1a), macOS/Linux'ta komut satırı aracı **pk2cmd** (1b).
PIC16F877A, PICkit 2'nin cihaz listesinde var (Midrange ailesi).

PICkit 2 bağlantısı (6 pinli başlık, ok işareti pin 1): 1 VPP/MCLR → PIC pin 1, 2 VDD → pin 11/32,
3 VSS → pin 12/31, 4 PGD → RB7 (pin 40), 5 PGC → RB6 (pin 39), 6 AUX boş.
MCLR'de 10k pull-up (VDD'ye) olmalı. Kodda LVP = OFF: yüksek gerilimle (VPP ≈ 13 V, MCLR) programlanır,
RB3/PGM bağlanmaz.

**Besleme:** Kartı kendi 5 V'undan besleyin (önerilen); PICkit 2 hedefteki gerilimi kendisi algılar.
PICkit 2'den beslemek gerekirse en fazla ~25 mA verebilir: bu durumda L298N, motor, MPU6050 ve LED'ler
bağlı olmasın. **Motorun L298N beslemesi programlama sırasında kapalı olsun.**

### 1a. Windows: PICkit 2 Programmer v2.61

1. PICkit 2'yi USB'ye takın, **PICkit 2 Programmer v2.61**'i açın. Alt satırda
   "PICkit 2 found and connected" görülmeli. Kart beslemesini açın.
2. Cihaz: program Midrange ailesini kendiliğinden tarar ve **Device: PIC16F877A** yazmalı.
   Algılamazsa (ör. "No device detected"): menüden **Device Family → Midrange** seçin (alt menü çıkarsa
   **Standard**); gerekirse açılan **Device** listesinden `PIC16F877A`'yı seçin.
   Hâlâ algılanmıyorsa bağlantıyı ve beslemeyi kontrol edin (aşağıdaki tablo).
3. Kartı PICkit 2'den besleyecekseniz: **Programmer → Target VDD Source → Force PICkit 2**, VDD kutusuna
   5,0 yazıp sağ üstteki **VDD PICkit 2 → On** kutusunu işaretleyin. Kendi beslemesiyle çalışıyorsa
   **Auto-Detect** kalsın.
4. **File → Import Hex** → hex dosyası (`firmware/build/main.hex` veya
   `firmware/MotorTest.X/dist/default/production/MotorTest.X.production.hex`). Alt satırda "Hex file successfully
   imported" ve **Configuration** alanında `3F72` görülmeli (HS, WDT kapalı, PWRT ve BOR açık, LVP kapalı:
   konfigürasyon kelimesi hex'in içindedir, elle ayar gerekmez).
5. **Write** → "Programming Successful." (Write, yazmadan önce çipi siler ve yazdıktan sonra kendisi
   de doğrular.)
6. **Verify** → "Verify Successful."
7. Programı çalıştırmak için: sağ üstteki **/MCLR** kutusunun işaretsiz olduğundan emin olun (işaretliyse
   PIC resette tutulur) ya da PICkit 2'yi ayırıp kartı resetleyin. PICkit 2'den besleniyorsa VDD'yi kapatıp
   kartı kendi beslemesine geçirin.

İpucu: **Tools → Auto Import Hex + Write Device** seçeneği açıksa hex her yeniden derlendiğinde otomatik
yüklenir (kalibrasyon sırasında işe yarar). Ayrıca **Tools → Fast Programming** açık olsun.

### 1b. macOS / Linux: pk2cmd

`pk2cmd` (Microchip'in PICkit 2 komut satırı aracı, v1.20) derlenip kurulmuş olmalı; çalışması için
`PK2DeviceFile.dat` dosyası `pk2cmd` ile aynı klasörde veya `-B` ile verilen klasörde olmalı.
Linux'ta USB izni için `sudo` (veya udev kuralı) gerekebilir.

Önce bağlantıyı ve cihazı kontrol edin (cihaz kimliğini okur):

```bash
pk2cmd -PPIC16F877A -I
```

"Device ID = 0E20" civarı (16F877A, revizyon son hanede) ve "Operation Succeeded" görülmeli.
Cihazı otomatik bulmak için `pk2cmd -P -I` de kullanılabilir.

Yükleme (sil + yaz + doğrula):

```bash
pk2cmd -PPIC16F877A -Ffirmware/build/main.hex -M -Y
```

`-M` tüm belleği (program, EEPROM, konfigürasyon) yazar, `-Y` yazdıktan sonra doğrular; sonuçta
"Program Succeeded" ve "Verify Succeeded" yazmalı. Kartı PICkit 2'den beslemek için komuta `-T` ekleyin
(yalnız motor ve modüller bağlı değilken). Çalıştırmak için MCLR'yi bırakın:

```bash
pk2cmd -PPIC16F877A -R
```

(ya da PICkit 2'yi ayırıp kartı resetleyin). `-B<klasör>` cihaz dosyasının yerini gösterir, ör.
`pk2cmd -B/usr/share/pk2 -PPIC16F877A -Ffirmware/build/main.hex -M -Y`.

| Görülmezse | İlk bakılacak yer |
|---|---|
| "PICkit 2 not found" | USB kablosu, başka bir program (MPLAB 8 vb.) PICkit 2'yi kullanıyor mu; pk2cmd'de USB izni |
| "No device detected" / Device ID 0000 veya 3FFF | Kart besleniyor mu (VDD algılandı mı), VSS bağlı mı, MCLR pull-up, PGD/PGC yer değiştirmiş mi, pin 1 ok işaretiyle aynı yönde mi |
| Yanlış cihaz algılandı / "Device ID mismatch" | Çipin üzerindeki yazı (16F877 ile 16F877A farklı programlanır) |
| "VDD Error" / "Voltage error" | PICkit 2'den beslenirken akım fazla: kartın yükleri (motor sürücüsü, modüller) ayrılmalı ya da kart kendi beslemesine geçmeli |
| Write veya Verify hatası | Kablo uzunluğu (<15 cm), PGD/PGC'de kondansatör veya LED/yük olmamalı, MCLR'deki kondansatör VPP'yi yavaşlatıyor mu |
| Yükleme başarılı ama program çalışmıyor | /MCLR kutusu işaretli kalmış (PIC resette), konfigürasyon `3F72` değil (yanlış hex), kristal |

## 2. Açılış

PC bağlı değilken kartı besleyin.

| Beklenen | Süre |
|---|---|
| İlk ~1 s: kırmızı sönük; MPU6050 takılıysa yeşil (RD3) yanar, değilse sarı (RD4) | 0-1 s |
| Sonra PC ping göndermediği için **bağlantı koptu**: kırmızı 1 Hz yanıp söner, sarı yanar, yeşil söner | 1 s → |
| Motor pinleri: IN1 = IN2 = 0 (RD0, RD1 ≈ 0 V), RC2/ENA ≈ 0 V | sürekli |

(RD3/RD4 LED'leri henüz takılmadıysa sadece kırmızıya bakın.)

| Görülmezse | İlk bakılacak yer |
|---|---|
| Hiçbir LED tepkisi yok | Kristal 16 MHz mi, 15-22 pF kondansatörler, MCLR 5 V'ta mı, VDD/VSS (iki çift pin de bağlı mı) |
| Kırmızı yanıp sönüyor ama 1 Hz'den çok farklı | Kristal frekansı yanlış (ör. 4 MHz takılmış): tüm zamanlama ve baud kayar |
| Kırmızı sürekli yanık | Acil stop butonu (RB0) basılı okunuyor: pull-down direnci yok/yanlış, buton ters bağlı |

## 3. UART ve seri monitör

```
python3 tools/monitor.py            # portları listeler, numara sorar
python3 tools/monitor.py --ham      # paketleri ham haliyle de gösterir
```

| Adım | Beklenen |
|---|---|
| Monitörü açıp PIC'i resetleyin | `<< AÇILIŞ: MOTOR TEST v0.3` |
| Bekleyin | Her saniye `İVME ~100 $V/s ...` ve `DURUM ...` satırı; `HATA SAYAÇLARI` satırı 1 s'de bir |
| Monitör ping atıyor | Kırmızı LED yanıp sönmeyi bırakır; `ss=00` veya `ss=11` (sensör yok), bayrak "bağlantı koptu" yok |
| `ping` yazın (ping kapanır) | ~1 s sonra `ss=20 BAĞLANTI KOPTU`, kırmızı 1 Hz yanıp söner |
| Tekrar `ping` | Bağlantı geri gelir; motor kendiliğinden kalkmaz (bu adımda zaten motor yok) |
| `s 128`, `d f` | `<< KABUL ($K,S)`, `<< KABUL ($K,D)`, yanıt süresi tipik < 50 ms |
| `s 300` | Monitör göndermez, "Hız 0-255 arası..." uyarısı verir (aralık dışı) |
| Sayaçlar | 1 dakikada sağlama/biçim hatası **0** olmalı |

| Görülmezse | İlk bakılacak yer |
|---|---|
| Hiç veri yok ("1 s'dir PIC'ten hiç veri yok") | TX/RX çapraz mı (PIC TX pin 25 → çevirici RX), GND ortak mı, doğru port mu, çevirici 5 V TTL mi |
| Anlamsız karakterler, çok sayıda sağlama/biçim hatası | Baud: firmware **38400** (EEE dokümanındaki 9600 değil); kristal 16 MHz mi |
| Paketler geliyor ama `$K` gelmiyor | PC → PIC hattı (çevirici TX → PIC RX pin 26) |
| Sürekli `ss=20` ping açıkken | PC → PIC hattı kopuk; `HATA SAYAÇLARI` UART alım hatası artıyorsa gürültü/baud |

## 4. ADC (NTC) ve sıcaklık kalibrasyonu

1. Oda sıcaklığında `DURUM ... sıcaklık ham=` değerini not edin (10k NTC + 10k ile ~25 °C'de ≈ 127 beklenir).
2. NTC'yi ısıtın (parmak, saç kurutma makinesi): ham değer **artıyor mu, azalıyor mu?**
   - Artıyorsa: `TEMP_RISES_WITH_ADC = 1` (varsayılan) doğru.
   - Azalıyorsa: `firmware/src/main.asm` satır ~295'te `#define TEMP_RISES_WITH_ADC 0` yapın, yeniden derleyip yükleyin.
3. Motor normal çalışırken ve "fazla sıcak" kabul edeceğiniz sıcaklıkta ham değeri ölçün (termometreyle
   veya motor gövdesini elle tutulamayacak kadar ısındığında). Kayıt tablosuna yazın.
4. Eşikleri seçin (ham değer, ısınma yönünde): uyarı = rahatsız edici ama zararsız sıcaklık,
   kritik = motoru durdurmanız gereken sıcaklık. Aralarında en az ~10 birim olsun; `TEMP_HYST = 8`
   gürültü genliğinden (ham değerin dalgalanması) büyük kalmalı.
5. Kontrol: eşiği geçince `ss=10` (hız 102'ye iner), kritikte `ss=30` (motor durur, `s` → `$N,3`),
   soğuyunca `ss=00`; kritikten sonra motor için yeni `s ...` gerekir.

Ham değer → direnç (yön 1, NTC VDD tarafında): `R_NTC = 10k × (255 / ham − 1)`.
Python'daki °C çevirisi aynı formülü ve Beta denklemini kullanacak.

| Görülmezse | İlk bakılacak yer |
|---|---|
| Ham değer 0 veya 255'te sabit | AO çıkışı AN0'a (pin 2) gidiyor mu; modülün VCC/GND'si; DO değil AO kullanılmalı |
| Değer çok gürültülü (±5'ten fazla) | AN0'dan GND'ye 100 nF; NTC kablosu motor kablosundan uzak |
| Isıtınca hiç değişmiyor | Yanlış pin / modülün potu ile karışıklık (pot sadece DO eşiğidir) |

## 5. I2C (MPU6050)

| Adım | Beklenen |
|---|---|
| GY-521 bağlıyken açılış | Bayraklarda **"sensör var"** (bit0), `ss=11` görülmemeli; yeşil LED (ping açıkken) |
| Modül düz, yüzü yukarı | `İVME ... Z≈+1,00 g` (ham 0x2000 = 8192), X ve Y ≈ 0 (±0,05 g) |
| Modülü 90° X ekseni etrafında yatırın | Y veya Z ±1 g'ye kayar; ters çevirince Z ≈ −1 g |
| Çalışırken SDA veya SCL kablosunu çekin | ~10 ms içinde `ss=11`, `$V` sıfır, `I2C hatası` her saniye +1 artar; motor/UART çalışmaya devam eder |
| Kabloyu geri takın | ≤1 s içinde "sensör var" geri gelir (her saniye yeniden deneme) |

| Görülmezse | İlk bakılacak yer |
|---|---|
| Hep `ss=11`, I2C hatası artıyor | SDA (pin 23) / SCL (pin 18) yer değiştirmiş mi; GY-521'in VCC'si (5 V'u kabul eder) ve GND'si; AD0 = GND mi (adres 0x68) |
| Ara ara "sensör yok" | Pull-up zayıf/kablo uzun; motor gürültüsü (bkz. adım 9) |
| Z ≈ 0,5 g veya 2 g | Aralık ayarı: ACCEL_CONFIG = 0x08 (±4 g, 8192 LSB/g); Python ölçeği aynı olmalı |

## 6. PWM (motor bağlamadan)

| Adım | Beklenen |
|---|---|
| `s 64`, `d f` | RC2/ENA (pin 17): 15,6 kHz kare dalga, görev %25 → multimetre ortalaması ≈ 1,25 V; RD0 = 5 V, RD1 = 0 V |
| `s 255` | Hız 204'te kesilir: görev %79,7 → ≈ 4,0 V (`DURUM hız=204`) |
| `d r` | Hız rampayla 0'a iner (~0,5 s), 200 ms bekler, sonra RD0 = 0 V, RD1 = 5 V ve hız geri çıkar |
| `d s` | Hız rampayla 0, sonra RD0 = RD1 = 0 |

| Görülmezse | İlk bakılacak yer |
|---|---|
| RC2 hep 0 V | `d f` gönderildi mi (yön DUR iken hız 0 tutulur), `ss` acil stop/kritik mi |
| Frekans 15,6 kHz değil | Kristal |

## 7. Motor

Motoru takın, L298N'ye 7,4-9 V verin. **Düşük hızdan başlayın.**

| Adım | Beklenen |
|---|---|
| `s 60`, `d f` | Motor yavaşça döner (çok düşük görevde dönmeyebilir; 80-100'e çıkın) |
| Hızı 100 → 150 → 204 artırın | Hız rampayla artar, L298N aşırı ısınmamalı |
| Dönerken `d r` | Motor önce yavaşlar, ~200 ms durur, sonra ters yönde kalkar; ani ters dönme ve "çatırtı" olmamalı |
| `x` (acil stop) | Motor **hemen** frenlenerek durur (serbest dönmeden belirgin hızlı), `ss=40`, kırmızı sürekli |
| `s 100` | `$N,3` (kilitli) |
| `r`, sonra `s 100`, `d f` | Kilit açılır, motor yalnızca yeni komutlarla kalkar |
| Monitörde `ping` kapatın | ~1 s sonra motor rampayla durur; ping açılınca kendiliğinden kalkmaz |

| Görülmezse | İlk bakılacak yer |
|---|---|
| Motor hiç dönmüyor, ENA'da PWM var | L298N beslemesi, ENA jumper'ı çıkarılmış mı, OUT1/OUT2 bağlantısı, IN1/IN2 pinleri |
| Yön ters | Motor uçlarını değiştirin (yazılım değişmez) |
| Motor çalışınca PIC resetleniyor (`*** PIC YENİDEN BAŞLADI`) | Bkz. adım 9 |

## 8. Butonlar ve LED'ler

| Adım | Beklenen |
|---|---|
| Motor dönerken **acil stop butonu** (RB0) | Anında fren, `ss=40`, kırmızı sürekli; monitöre yanıt paketi gelmez (durum `$T`'de) |
| Buton basılıyken `r` | `$N,3` (buton bırakılmadan açılmaz) |
| Bırakıp `r` | `$K,R`, kilit açılır |
| PC bağlı değilken (monitörde `ping` kapalı) acil stop → bırak → **2 s basılı tut** | ~2 s sonra kilit açılır (kırmızı sürekli → 1 Hz); bırakınca tekrar kilitlenmez |
| PC bağlıyken 2 s basılı tutmak | Kilit açılmaz (PC'den `r` gerekir) |
| **Yön butonu** (RB1) bir kez | Motor güvenli sırayla yön değiştirir (`d r`/`d f` gibi); basılı tutmak tekrar değiştirmez |
| LED öncelikleri | acil stop (kırmızı sürekli) > aşırı sıcaklık (kırmızı 4 Hz) > bağlantı koptu (kırmızı 1 Hz) > normal (sönük); yeşil = sorun yok, sarı = herhangi bir uyarı |

| Görülmezse | İlk bakılacak yer |
|---|---|
| Buton hiç algılanmıyor | Harici 10k pull-down ve butonun 5 V'a bağlandığı (basınca 1) |
| Butona basmadan acil stop oluyor | RB0 havada (pull-down yok) veya motor gürültüsü RB0'a biniyor: RB0-GND 100 nF |
| Tek basış birden fazla yön değişimi | Buton zıplaması 30 ms'den uzun: `BTN_STABLE` artırılabilir |

## 9. Gürültü ve kararlılık

Motoru 204'te en az 2 dakika, birkaç kez yön değiştirerek çalıştırın.

| Gözlem | Değerlendirme |
|---|---|
| `HATA SAYAÇLARI` değerleri artmıyor | İyi |
| UART alım hatası artıyor | Seri hatta gürültü: USB-UART kablosu kısa, GND ortak |
| I2C hatası artıyor | Sensör kabloları motor kablolarından uzak, kısa; pull-up'lar |
| **`$I` tekrar geldi** (`*** PIC YENİDEN BAŞLADI`) | PIC resetlendi: besleme çöküyor (brown-out) veya gürültü |

PIC resetleniyorsa önerilenler:
- Motor uçlarına (motorun üstüne, iki uç arasına) **100 nF** seramik kondansatör.
- PIC beslemesine, VDD-VSS pinlerinin hemen yanına **100 nF** seramik + **10-100 µF** elektrolitik.
- Motor ve PIC beslemeleri ayrı, GND'ler tek noktada birleşik; motor akımı PIC'in GND yolundan geçmesin.
- L298N'nin besleme girişine de 100 µF.

## 10. Kalibrasyondan sonra değiştirilebilecek sabitler

Hepsi `firmware/src/main.asm` bölüm 3'te (satır numaraları yaklaşık). Değiştirdikten sonra `firmware/build.sh`
(veya MPLAB X'te Build) → yeniden yükleme → **testleri tekrar çalıştırın** (`tests/firmware/test_safety.sh` eşikleri
kendisi okumaz, değerler değişirse ilgili test beklentileri de güncellenmeli).

| Sabit | Satır | Şimdiki | Ne zaman değişir |
|---|---|---|---|
| `TEMP_RISES_WITH_ADC` | ~295 | 1 | NTC ısınınca ham değer azalıyorsa 0 |
| `OVERTEMP_WARN_RAW` | ~306 (yön 0: ~311) | 196 (59) | Ölçülen uyarı sıcaklığının ham değeri |
| `OVERTEMP_CRIT_RAW` | ~307 (yön 0: ~312) | 217 (38) | Ölçülen kritik sıcaklığın ham değeri |
| `TEMP_HYST` | ~304 | 8 | Ham değerin gürültüsü büyükse artırın |
| `PWM_MAX` | ~322 | 204 (%80) | Motor ısınıyorsa azaltın; besleme 7,4 V ise artırılabilir |
| `RAMP_STEP` | ~324 | 4 (0→204: 0,5 s) | Motor kalkışta besleme çöküyorsa azaltın |
| `DIR_WAIT_TICKS` | ~325 | 20 (200 ms) | Motor yön değişiminde hâlâ dönüyorsa artırın |
| `BTN_STABLE` | ~341 | 3 (30 ms) | Buton zıplaması uzunsa artırın |
| `ESTOP_HOLD_TICKS` | ~339 | 200 (2 s) | Yerel kilit açma süresi |
| `RACE_DEMO` | ~302 | 0 | **Değiştirmeyin** (sadece test varyantı) |

Ayrıca Python tarafında: NTC'nin Beta ve R25 değerleri (°C çevirisi), ivme ölçeği 8192 LSB/g.

## Kayıt tablosu

| Ölçüm | Değer |
|---|---|
| Oda sıcaklığı (°C) / ham | |
| Isıtınca ham değer artıyor mu? | |
| Motor normal çalışırken ham | |
| Seçilen uyarı / kritik ham | |
| Ham değerin dalgalanması (±) | |
| Z ekseni düzken (g) | |
| Motor kalkış görevi (en düşük dönen hız) | |
| 2 dk sonunda $E sayaçları | |
| PIC reset oldu mu? | |
