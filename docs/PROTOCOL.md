# Motor Test İstasyonu – Seri Haberleşme Protokolü (v0.3)

PIC16F877A firmware'i ile PC (Python arayüzü) arasındaki paket protokolü.
Bu doküman Python tarafını yazan ekip arkadaşı ve rapor için hazırlandı.
Firmware: `firmware/src/main.asm` (parser bölüm 14, gönderim bölüm 15, acil stop / sıcaklık / LED bölüm 13c-13e).
Test: `tests/firmware/test_protocol.sh`, `tests/firmware/test_safety.sh`; PC tarafı `gui/tests/test_protocol.py`.

v0.3 değişiklikleri (7. adım): `$T` ss alanına güvenlik durum kodları (10/11/20/30/40), bayrak bit3
(aşırı sıcaklık) gerçekten kuruluyor, `ttt` artık son 4 ölçümün ortalaması, RB0 acil stop butonu,
kritik sıcaklıkta `$S` → `$N,3`, sıcaklık uyarısında hız sınırı, LED anlamları (bölüm 7-8a).

## 1. Fiziksel katman

| Ayar | Değer |
|---|---|
| Baud | **38400** (EEE dokümanındaki 9600 değil, bkz. CLAUDE.md "Bilinçli sapmalar") |
| Çerçeve | 8 veri biti, parite yok, 1 stop biti (8N1) |
| Akış kontrolü | Yok |
| Seviye | 5 V TTL, USB-UART çevirici (CH340/CP2102/FT232) |
| Kapasite | 38400 / 10 bit = **3840 bayt/s** |

Python: `serial.Serial(port, 38400, bytesize=8, parity='N', stopbits=1, timeout=0.05)`.

## 2. Paket biçimi

```
$<tip>[,alan1,alan2,...]*<CS>\r\n
```

- `$` : paket başı. Paketin içinde başka bir yerde geçmez.
- `<tip>` : tek büyük harf (komut / paket tipi).
- Alanlar virgülle ayrılır. Sayılar **sabit genişlikte**: ondalık 3 hane (`000`-`255`) veya
  hex 4 hane (`0000`-`FFFF`, 16 bit ikiye tümleyen) / 2 hane (`00`-`FF`). Hex büyük harf.
- `*` : gövdenin sonu.
- `<CS>` : sağlama. `$` ile `*` ARASINDAKİ tüm karakterlerin (ikisi de hariç) XOR'u,
  2 haneli büyük harf hex.
- `\r\n` : paket sonu. PIC her paketi `\r\n` ile bitirir. PC'nin göndermesi şart değil
  (PIC `\r` ve `\n`'yi yok sayar), ama göndermesi önerilir.

Sağlama örneği: `S,128` → `'S' ^ ',' ^ '1' ^ '2' ^ '8'` = `0x53^0x2C^0x31^0x32^0x38` = `0x44` → `$S,128*44\r\n`.

```python
def checksum(body: str) -> int:
    cs = 0
    for ch in body.encode('ascii'):
        cs ^= ch
    return cs

def make_packet(body: str) -> bytes:
    return f"${body}*{checksum(body):02X}\r\n".encode('ascii')
```

PIC gelen pakette sağlamayı **büyük veya küçük harf** kabul eder (`*2e` = `*2E`).

## 3. PC → PIC komutları

Gövde (`$` ile `*` arası) **en fazla 16 karakter** olabilir.

| Paket | Örnek (sağlama doğru) | Anlamı | Yanıt |
|---|---|---|---|
| `$S,ddd` | `$S,128*44` | Hedef hız 0-255. PWM_MAX = 204'ün (%80) üstü 204'e kesilir. Hız rampayla (10 ms'de 4 adım) değişir. Sıcaklık uyarısındayken uygulanan hız 102 ile sınırlanır (bkz. 8a). | `$K,S*34` |
| `$D,F` | `$D,F*2E` | Yön ileri | `$K,D*23` |
| `$D,R` | `$D,R*3A` | Yön geri | `$K,D*23` |
| `$D,S` | `$D,S*3B` | Dur: hız rampayla 0'a iner, sonra sürücü serbest (IN1 = IN2 = 0) | `$K,D*23` |
| `$X` | `$X*58` | **Acil stop** (bkz. bölüm 7) | `$K,X*3F` |
| `$R` | `$R*52` | Acil stop kilidini aç | `$K,R*35` |
| `$P` | `$P*50` | Ping (bağlantı canlı). **Yanıt yok.** | — |

Notlar:
- `$S` alanı tam 3 hane olmalı: `$S,5` veya `$S,0128` biçim hatasıdır (`$N,4`). `000`-`255` dışı (`300`) da `$N,4`.
- Hız ile yön bağımsızdır: motor ancak yön F/R **ve** hız > 0 iken döner. `$S` tek başına motoru
  çalıştırmaz, `$D,F` tek başına da (hız 0 ise) çalıştırmaz.
- Motor dönerken ters yön istenirse PIC güvenli sırayı kendisi uygular: hız rampayla 0 → 200 ms bekleme →
  yön pinleri değişir → hız eski hedefe rampayla çıkar. PC beklemeye gerek duymaz.
- `$S` ve `$D` aynı paket içinde gönderilemez; iki ayrı paket gönderilir (arka arkaya olabilir).

## 4. Yanıtlar: `$K` ve `$N`

Her **geçerli** komuta `$K,<tip>` döner (ping hariç). Hatalı pakete `$N,<kod>` döner:

| Paket | Kod | Ne zaman |
|---|---|---|
| `$N,1*53` | 1 – sağlama hatası | `*`'tan sonraki iki hex hane hesaplanan XOR ile tutmuyor. `$E`'deki sayaç artar. |
| `$N,2*50` | 2 – bilinmeyen komut | Sağlama doğru ama tip S/D/X/R/P değil (ör. `$Q*51`). |
| `$N,3*51` | 3 – kilitli / reddedildi | Acil stop kilidi varken `$S` veya `$D` geldi; kritik sıcaklıktayken `$S` geldi; acil stop butonu hâlâ basılıyken `$R` geldi. |
| `$N,4*56` | 4 – biçim hatası | Gövde 16 karakterden uzun; paket bitmeden yeni `$` geldi (yarım paket); sağlama hanesi hex değil; alan sayısı/uzunluğu yanlış (`$S,5`, `$X,1`, `$D,Q`); `$S` 255'ten büyük. |

- Biçim, kilitten **önce** kontrol edilir: kilitliyken bozuk bir `$S` gelirse `$N,4` döner.
- `$` görülmeden gelen baytlar (gürültü, boş satır) sessizce yok sayılır; yanıt üretmez.
- Yarım paket + yeni `$` durumunda: yarım paket için `$N,4` gönderilir, yeni paket normal işlenir.
- Python tarafı her komuttan sonra `$K`'yı beklemeli; ~100 ms içinde gelmezse (veya `$N,1` gelirse)
  komutu **yeniden göndermeli**. (`$K`/`$N` da TX tamponu doluysa atlanabilir, bkz. bölüm 6.)
  Komutlar tekrar gönderilmeye uygundur: aynı `$S`/`$D`/`$X`/`$R`'yi iki kez almak zararsızdır.

## 5. PIC → PC paketleri

### 5.1 `$V` – ivme, her 10 ms (100 Hz)

```
$V,xxxx,yyyy,zzzz*CS
$V,1234,FEDC,2000*78
```

| Alan | Biçim | Anlamı |
|---|---|---|
| xxxx, yyyy, zzzz | 4 hex | MPU6050 ham ivme X, Y, Z (16 bit ikiye tümleyen). ±4 g aralığı (ACCEL_CONFIG = 0x08): **8192 LSB/g**. Örnek: `2000` = +8192 = +1,00 g; `FEDC` = −292 = −0,036 g |

Sensör yoksa / koptuysa: `$V,0000,0000,0000*7A` ve `$T` bayrak bit0 = 0.

```python
def s16(h): v = int(h, 16); return v - 65536 if v >= 32768 else v
g = s16("FEDC") / 8192.0
```

### 5.2 `$T` – durum, her 100 ms (10 Hz)

```
$T,ttt,hhh,D,ss,ff*CS
$T,087,128,F,00,01*3B
```

| Alan | Biçim | Anlamı |
|---|---|---|
| ttt | 3 ondalık | Sıcaklık, **ham ADC** 0-255 (AN0, NTC bölücü), **son 4 ölçümün (400 ms) ortalaması**. Koruma da bu ortalamayı kullanır. °C çevirisi Python'da (Beta denklemi). |
| hhh | 3 ondalık | Anlık PWM hızı 0-204 (rampanın o anki değeri, hedef değil) |
| D | 1 harf | Yön pinleri: `F` ileri, `R` geri, `S` serbest (dur), `B` fren (acil stop) |
| ss | 2 hex | Durum kodu (aşağıda). Birden fazla durum varsa **en öncelikli olan** yazılır. |
| ff | 2 hex | Bayraklar (aşağıda) |

Durum kodları (ss), öncelik sırasıyla (üstteki baskın):

| ss | Durum | Motor |
|---|---|---|
| `40` | Acil stop kilidi (`$X` veya RB0 butonu) | Fren (D = `B`), `$S`/`$D` → `$N,3` |
| `30` | Kritik sıcaklık | Rampayla durdu; soğuyana kadar `$S` → `$N,3` |
| `10` | Sıcaklık uyarısı | Hız 102 (PWM_MAX / 2) ile sınırlı |
| `20` | Bağlantı koptu (1 s geçerli paket yok) | Rampayla durdu (bkz. bölüm 8) |
| `11` | Sensör yok (MPU6050 cevap vermiyor) | Normal çalışır, `$V` sıfır |
| `00` | Normal, sabit hız | |
| `01` | Normal, yön değişimi – yavaşlıyor | |
| `02` | Normal, yön değişimi – 200 ms bekleme | |
| `03` | Normal, hedefe hızlanıyor (yön değişimi sonrası) | |

`00`-`03` yalnızca güvenlik durumu yokken görülür. Diğer durumlar bayraklardan da okunabilir (ss en
öncelikliyi gösterir, bayraklar hepsini).

Bayraklar (ff):

| Bit | Değer | Anlamı |
|---|---|---|
| 0 | 0x01 | sensor_ok: MPU6050 çalışıyor |
| 1 | 0x02 | Bağlantı koptu (1 s geçerli paket yok) |
| 2 | 0x04 | Acil stop kilidi aktif |
| 3 | 0x08 | Aşırı sıcaklık: uyarı **veya** kritik (hangisi olduğu ss'de: `10` / `30`) |
| 4 | 0x10 | Bir önceki `$T`'den beri en az bir paket TX tamponu dolu olduğu için atlandı |
| 5-7 | — | Ayrılmış, 0 |

Örnekler:

| Paket | Anlamı |
|---|---|
| `$T,087,128,F,00,01*3B` | Normal, ileri 128, sensör var |
| `$T,127,000,S,11,00*2F` | Sensör yok, motor duruyor |
| `$T,087,000,S,20,03*25` | Sensör var, bağlantı koptu |
| `$T,087,000,S,20,13*24` | Sensör var, bağlantı koptu, paket atlandı |
| `$T,201,102,F,10,09*36` | Sıcaklık uyarısı: hız 102'ye sınırlandı |
| `$T,224,000,F,30,09*30` | Kritik sıcaklık: motor durdu |
| `$T,000,000,B,40,04*3A` | Acil stop (sensör yok) |
| `$T,087,000,B,40,07*36` | Acil stop + bağlantı koptu + sensör var (ss yine `40`: en öncelikli) |

### 5.3 `$E` – hata sayaçları, her 1 s

```
$E,aa,bb,cc,dd*CS
$E,03,01,05,0C*31
```

| Alan | Anlamı |
|---|---|
| aa | Sağlama hatası sayısı (`$N,1` sayısı) |
| bb | UART alım hataları: OERR + FERR + RX tampon taşması |
| cc | I2C hata sayısı (sensör yokken her 1 s'lik başlatma denemesi de 1 sayılır) |
| dd | TX tamponu dolu olduğu için atlanan paket sayısı |

Hepsi 2 hex hane, açılıştan beri toplam, **255'te (FF) doyar**, geri sıfırlanmaz. Python farkına bakarak
"son 1 s'deki yeni hata" gösterebilir. `$E` ilk kez ~0,55 s'de, sonra 1 s'de bir gelir
(`$T` ile aynı 10 ms dilimine düşmesin diye kaydırıldı).

### 5.4 `$I` – açılış

```
$I,MOTOR TEST v0.3*63
```

Reset / açılışta bir kez. Python bunu görürse PIC'in yeniden başladığını anlar (hız/yön sıfırlandı,
acil stop kilidi kalktı); kullanıcıya göstermeli.

## 6. Zamanlama ve bant genişliği

| Paket | Uzunluk (bayt, `\r\n` dahil) | Sıklık | bayt/s |
|---|---|---|---|
| `$V` | 22 | 100 Hz | 2200 |
| `$T` | 23 | 10 Hz | 230 |
| `$E` | 19 | 1 Hz | 19 |
| **Toplam** | | | **2449 / 3840 = %63,8** |

Kalan ~%36 `$K`/`$N` yanıtları ve gecikmeler için pay. En yoğun 10 ms diliminde `$V`+`$T` = 45 bayt
(~11,7 ms'lik veri; tampon 64 bayt olduğu için bir sonraki dilimde erir).

- PIC gönderimi kesmeyle yapar: paketler 64 baytlık TX halka tamponuna yazılır, ana döngü UART'ı beklemez.
- Tamponda paketin **tamamına** yer yoksa paket hiç yazılmaz (yarım paket asla çıkmaz), `$E` dd artar ve
  sonraki `$T`'de bayrak bit4 = 1 olur. Python bu yüzden `$V` sırasında boşluk görebilir; zaman damgasını
  sayaca değil kendi alım zamanına göre tutmalı.
- PC → PIC: PIC 32 baytlık RX tamponuna kesmeyle alır, ana döngü her turda 1 bayt ayrıştırır. Komutları
  çok hızlı art arda (ör. 30 tanesini aralıksız) göndermek gereksizdir; normal kullanımda 200 ms'lik ping
  ve ara sıra komut yeterli.

## 7. Acil stop (`$X` / RB0 butonu / `$R`)

İki kaynak aynı kilidi kurar: PC'den `$X` veya karttaki **acil stop butonu (RB0)**.

Kilit kurulunca (hangi durumda olursa olsun):
1. Yön pinleri **IN1 = IN2 = 1**, sonra PWM kapatılır ve **ENA = 1** yapılır → L298N motoru **hızlı frenler**
   (iki uç da aynı potansiyele bağlanır). Rampa yok.
2. Hedef ve anlık hız 0. `$T`: `hhh = 000`, `D = B`, `ss = 40`, bayrak bit2 = 1.
3. Kırmızı LED (RD2) sürekli yanar.
4. Kilit: `$S` ve `$D` → `$N,3`. Yön butonu da yok sayılır. `$P`, `$X`, `$R` kabul edilir.

**RB0 butonu** (harici kesme, yükselen kenar): kesme rutini birkaç µs içinde (ölçüm: kenardan ~10-20 komut
çevrimi) IN1 = IN2 = 1 ve PWM görev döngüsü = 0 yapar; kilidin geri kalanını ana döngü hemen ardından kurar.
Buton yanıt paketi üretmez; PC durumu `$T`'den görür. Zıplama veya basılı tutma tekrar kesme üretse de
kilidi bir kez kurar, zararsızdır.

Kilidi açmak:
- **`$R`**: PWM tekrar açılır (görev döngüsü 0), IN1 = IN2 = 0 (serbest), hız 0, yön S, kilit kalkar,
  LED söner. Acil stop butonu **hâlâ basılıysa `$R` → `$N,3`** (buton bırakılmadan kilit açılmaz).
  Kilit yokken `$R` zararsızdır (`$K,R` döner, bir şey değişmez).
- **Yerel açma (PC yokken)**: bağlantı kopukken (bayrak bit1 = 1) buton bırakılıp tekrar **2 s basılı
  tutulursa** kilit açılır (süzülmüş okuma, zıplama sayılmaz). Kilidi koyan basış bırakılmadan, ya da
  PC bağlıyken uzun basış kilidi açmaz (o durumda kilidi PC'deki kullanıcı `$R` ile açar). Açıldıktan
  sonraki bırakma zıplaması yeniden kilitlemez; buton kararlı biçimde bırakılınca sonraki basış yine kilitler.

Her iki açmada da **motor kendiliğinden kalkmaz**: yeni `$S` + `$D` gerekir.

## 8. Bağlantı bekçisi (watchdog)

- **Sağlaması doğru her paket** (ping, komut, hatta `$N,2`/`$N,3`/biçimce yanlış ama sağlaması doğru paket)
  1 s'lik sayacı sıfırlar. Sağlaması yanlış veya yarım paketler sıfırlamaz.
- PC hiçbir şey göndermese bile bağlantıyı canlı tutmak için **200 ms'de bir `$P*50`** göndermeli.
- **1 s** boyunca geçerli paket gelmezse:
  - Hedef hız 0 → motor **rampayla** durur (~0,5 s), yön S olur, sürücü serbest kalır.
  - `$T` bayrak bit1 = 1.
  - `$T` ss = `20` (daha öncelikli bir durum yoksa).
  - Kırmızı LED yavaş yanıp söner (1 Hz: 500 ms yanık / 500 ms sönük), sarı LED yanar (bkz. 8b).
- Bağlantı geri gelince (ilk geçerli paket) bayrak hemen kalkar, LED söner, ama **motor kendiliğinden
  kalkmaz**: hız 0 ve yön S'de kalır; yeniden çalıştırmak için yeni `$S` **ve** `$D` gerekir.
  Python arayüzü yeniden bağlanınca kullanıcının tekrar "başlat" demesini beklemeli.
- Bağlantı kopukken yön butonu (RB1) yön değiştirebilir, ama hız 0 olduğu için motor dönmez.

## 8a. Aşırı sıcaklık koruması

Koruma `ttt`'deki 4'lü ortalama üzerinde, iki eşik ve histerezisle çalışır (eşikler **ham ADC**; şimdilik
tahmin, gerçek devrede kalibre edilecek; `firmware/src/main.asm` bölüm 3e):

| Sabit | Değer (ADC ısınınca artarsa) | Yaklaşık | Anlamı |
|---|---|---|---|
| OVERTEMP_WARN_RAW | 196 | ~55 °C | Uyarı: hız 102 (PWM_MAX / 2) ile sınırlanır |
| OVERTEMP_CRIT_RAW | 217 | ~70 °C | Kritik: motor rampayla durur |
| TEMP_HYST | 8 | ~3-4 °C | Çıkış eşiği = uyarı eşiği − 8 = 188 |

NTC bölücünün bağlantı yönüne göre ADC ısınınca azalıyorsa firmware `TEMP_RISES_WITH_ADC = 0` ile
derlenir (eşikler 59 / 38, çıkış 67; karşılaştırmalar ters çevrilir). Python °C'ye çevirirken aynı yönü kullanmalı.

- **Normal → uyarı** (ortalama ≥ uyarı eşiği): ss `10`, bayrak bit3. Hedef hız değişmez, sadece uygulanan hız
  102'de tutulur; uyarı bitince motor eski hedefe **kendiliğinden** döner.
- **→ kritik** (ortalama ≥ kritik eşik, uyarı veya normalden): ss `30`, bayrak bit3, hedef hız 0, motor
  rampayla durur. Kilit **yoktur** ama kritik sürdükçe `$S` → `$N,3`.
- **Uyarı / kritik → normal**: ortalama çıkış eşiğinin (188) altına inince. Kritik, uyarı eşiğinin altına
  inse bile çıkış eşiğine kadar sürer (histerezis: eşik çevresindeki gürültü durumu titretmez).
  Kritikten çıkınca motor duruyor kalır: yeniden çalıştırmak için **yeni `$S`** gerekir (yön korunur).
- Tek bir sıçrayan ölçüm (ör. 255) ortalamayı ancak ~1/4 oranında etkiler, korumayı tetiklemez.

## 8b. LED'ler

| LED | Pin | Anlamı |
|---|---|---|
| Kırmızı | RD2 | sönük = normal · yavaş yanıp sönme (1 Hz) = bağlantı koptu · hızlı yanıp sönme (4 Hz) = aşırı sıcaklık (uyarı veya kritik) · sürekli yanık = acil stop |
| Yeşil | RD3 | normal çalışma (hiçbir uyarı ve acil stop yok) |
| Sarı | RD4 | herhangi bir uyarı: bağlantı yok, sensör yok, sıcaklık uyarısı/kritik |

Kırmızı LED için öncelik: acil stop > aşırı sıcaklık > bağlantı koptu > sönük. RD3/RD4 henüz donanımda
onaylanmadı; bağlı olmasalar da sürülmeleri zararsızdır.

## 9. Python için önerilen akış

1. Portu aç, satır satır oku (`\n`'ye kadar). Her satırda: `$` ile başlıyor mu, `*` var mı, sağlama tutuyor mu?
   Tutmayanı say ve at (gürültü).
2. Arka planda 200 ms'de bir `$P*50` gönder.
3. Komut gönder → `$K,<tip>` bekle (≤100 ms) → gelmezse 2 kez daha dene → olmazsa kullanıcıya hata göster.
4. 1 s'den uzun süre hiç paket gelmezse (normalde 100 `$V`/s gelir) "PIC bağlantısı yok" göster.
5. `$T` bayrak bit1 = 1 görülürse: PIC PC'yi duymuyor (PC → PIC yönü kopuk) demektir.
6. `$I` görülürse PIC reset olmuştur: arayüzdeki hız/yön göstergelerini sıfırla.
7. `$T` ss `40` görülürse acil stop: kullanıcıya göster, "kilidi aç" (`$R`) düğmesi sun. `$R` `$N,3` ile
   dönerse karttaki buton hâlâ basılıdır. ss `30` / `10`: sıcaklık uyarısı göster; `30`'dan çıkınca
   motoru yeniden başlatmak için `$S` gönder.

## 10. Örnek oturum

```
PIC: $I,MOTOR TEST v0.3*63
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
PIC: $T,087,000,B,40,05*34         (fren, kilit, ss 40)
PC : $D,R*3A
PIC: $N,3*51                       (kilitli)
PC : $R*52
PIC: $K,R*35
```
