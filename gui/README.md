# Motor Test İstasyonu – PC Arayüzü

PIC16F877A motor test istasyonunun Python masaüstü arayüzü (PySide6 + pyqtgraph).
Seri protokol: [`docs/PROTOCOL.md`](../docs/PROTOCOL.md) (v0.3). Kart yokken **"Sanal cihaz"** portu PIC'i taklit eder.

## Kurulum

Python **3.10 veya üstü** gerekir.

### Windows (PowerShell)

```powershell
cd gui
py -3 -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python main.py
```

PowerShell betik çalıştırmayı engellerse: `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`
veya `.venv\Scripts\activate.bat` (cmd). USB-UART sürücüsü (CH340 / CP2102 / FT232) kurulu olmalı;
port Aygıt Yöneticisi'nde `COMx` olarak görünür.

### macOS / Linux

```bash
cd gui
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python main.py
```

macOS'ta port `/dev/cu.usbserial-…` veya `/dev/cu.wchusbserial-…` olarak görünür (`cu.` olanı seçin).
Linux'ta kullanıcı `dialout` grubunda olmalı.

Bağlantı yavaşsa (PySide6 büyük bir paket): `pip install --resume-retries 20 -r requirements.txt`.

### Testler

```bash
python -m pytest            # gui klasöründen; ~1,5 dk
```

| Dosya | Kapsam |
|---|---|
| `tests/test_protocol.py` | PROTOCOL.md'deki **bütün örnek paketler** (dokümandan otomatik çekilir), bozuk sağlama, biçim hataları, yarım paket, `\r\n` kaybı, gürültü, rastgele bozulmuş akış |
| `tests/test_e2e_sim.py` | Sanal cihazla uçtan uca (arayüzsüz): bağlan, `$K`/`$N`, güvenli yön değiştirme, acil stop kilidi, watchdog, tekrar/zaman aşımı, hat gürültüsü, sessiz PIC, otomatik test GEÇTİ, dengesizlikte KALDI + FFT frekansı + sağlık, iptal senaryoları |
| `tests/test_gui_smoke.py` | Pencere ekransız (offscreen) kurulur, sanal cihazla bütün düğmeler ve arıza senaryoları çalıştırılır; istisna olmamalı. Görsel kontrol değildir. |

## Kullanım

1. Üst çubuktan portu seçin (↻ yeniler), **Bağlan**. Kart yoksa **Sanal cihaz**.
2. **Canlı izleme**: hız kaydırıcısı (%100 = PWM_MAX), İleri / Geri / Dur, **ACİL STOP** (kısayol `Esc`),
   kilit açma. Kilitliyken hareket kontrolleri devre dışıdır. Durum kartları, bayraklar, titreşim,
   FFT (baskın frekans işaretli), sıcaklık (firmware eşikleriyle) ve hız grafikleri.
3. **Otomatik test**: motor adı/seri no, **Testi Başlat**. İleri %25-50-100 → dur → geri aynı → dur,
   her adımda 2 s oturma + 3 s ölçüm. Sonuç tablosu ve GEÇTİ / KALDI. Test kendiliğinden kaydedilir.
4. **Sağlık**: motor başına test geçmişi, referans (ilk geçen test), sağlık yüzdesi ve uyarılar.
5. **Ayarlar**: NTC (β, R25, seri direnç, bölücü yönü), PWM_MAX (204 / 255), test sınırları,
   yeniden bağlanma, kayıt klasörü. `gui/ayarlar.json` dosyasına kaydedilir (git'e girmez; ilk
   açılışta yoksa varsayılanlar kullanılır). Varsayılan değerler örnek olarak `gui/ayarlar.ornek.json`'da;
   istenirse `ayarlar.json` adıyla kopyalanabilir.
6. Alttaki **Günlük**: `$K`/`$N` yanıtları, alarmlar, bağlantı olayları; sağdaki sayaçlarda paket/s,
   PC tarafı sağlama/biçim hataları, komut tekrar/hata sayısı, `$N` kodları ve PIC'in `$E` sayaçları
   (son 1 s artışıyla). "200 ms ping" kutusu kapatılırsa PIC'in bekçisi gösterilebilir.

### Demo senaryoları (Sanal cihaz paneli)

| Senaryo | Görülen |
|---|---|
| Dengesizlik kaydırıcısı | Titreşim büyür, FFT'de dönme frekansında tepe. ~%10'da sağlık < %80, ~%20'de < %60, %50+ testte KALDI |
| Aşırı ısınma | Sıcaklık ~20 s'de uyarıya (ss 10, hız %50 ile sınırlı), ~40 s'de kritiğe (ss 30, motor durur, `$S` → `$N,3`) |
| Sensör arızası | `$V` sıfır, ss 11, I2C hata sayacı her saniye artar |
| Hat gürültüsü | Sağlama hataları sayılır, komutlar `$N,1` / zaman aşımı sonrası tekrarla yine geçer |
| PC→PIC kopuk | Komutlar 4 denemede yanıtsız → hata; 1 s sonra PIC bekçisi motoru durdurur (bayrak bit1, ss 20) |
| PIC sessiz | 1 s'de "PIC yanıt vermiyor"; düzelince akış kendiliğinden döner |
| RB0 butonu | Karttaki acil stop: kilit; basılıyken `$R` → `$N,3` ("buton hâlâ basılı") |
| PIC'i resetle | `$I` gelir, firmware sürümü görünür, hız kaydırıcısı sıfırlanır |

## Mimari

```
main.py ─ widgets/ (topbar, control, status_cards, charts, autotest_tab, health_tab, settings_tab, log_panel)
   │  olay kuyruğu (30 ms zamanlayıcı)  ← arayüz hiçbir zaman seri portu beklemez
link.py ── IO iş parçacığı: oku/ayrıştır, 200 ms $P, komut → $K bekle (100 ms) → 3 tekrar → hata,
   │       sessizlik bekçisi (1 s), port hatasında otomatik yeniden bağlanma
   ├─ serial.Serial (gerçek kart, 38400 8N1)
   └─ sim_device.SimSerial → SimDevice (firmware davranışı + fizik modeli)
protocol.py ─ make_packet / parse_packet / StreamParser (Qt'siz, testli)
test_runner.py ─ AutoTest (ayrı iş parçacığı)     health.py ─ kayıt + sağlık     units.py ─ °C, %
```

- **Sağlama**: `$` ile `*` arasındaki karakterlerin XOR'u. Sağlaması tutmayan paket atılır, sayılır.
- **Akış ayrıştırıcı**: `$` dışı baytları atar, yarım paketi yeni `$` görünce bırakır, paketi `*XX`
  gelince bitirir (`\r\n` kaybolsa da sonraki paket bozulmaz), aşırı uzun gövdeyi keser.
- **Komutlar**: aynı anda tek komut uçuştadır; `$X` sıra beklemez. Kaydırıcı sürüklenirken bekleyen
  `$S` yenisiyle değiştirilir. `$N,1` ve zaman aşımı tekrar edilir, `$N,2/3/4` edilmez (anlamlı mesaj).
- **Sıcaklık**: `R_ntc = Rs·(255/adc − 1)` (ADC ısınınca artar) veya `Rs·adc/(255 − adc)`,
  `1/T = 1/298,15 + ln(R/R25)/β`. Firmware eşikleri (ham 196/217/188) grafikte °C olarak çizilir.
- **Titreşim RMS**: her eksende ortalama çıkarılır (yerçekimi ve montaj eğimi titreşim değildir),
  bileşik RMS = √(X²+Y²+Z²). Tepe: ortalamadan en büyük sapma.
- **Sağlık**: oran = Σ RMS / Σ RMS_referans (aynı yön ve hızdaki adımlar), sağlık = 100 / oran
  (0-100). Referans motorun ilk geçen testi.

### Sanal cihazın sınırları

- Gerçek 130 motoru 100 Hz örneklemenin çok üstünde döner (frekans katlanır). Demoda tepenin görünmesi
  için sanal cihaz dönme frekansını 0-47 Hz'e ölçekler. Gerçek kartta FFT tepesi katlanmış frekansta
  çıkar; titreşim RMS'si ve sağlık hesabı bundan etkilenmez.
- Sıcaklık modeli ve titreşim genlikleri temsilidir; gerçek motorda test sınırları
  (Ayarlar → Otomatik test sınırları) ilk ölçümlere göre ayarlanmalıdır.

## Kayıtlar

`gui/kayitlar/<seri no veya ad>/` altında her test için `<zaman>.json` (tamamı) ve
`<zaman>_adimlar.csv`, ayrıca `gecmis.csv` (her test bir satır). CSV'ler `;` ayraçlı, UTF-8 BOM'lu
(Excel Türkçe karakterleri doğru açar). Teslim ZIP'ine `.venv/`, `kayitlar/`, `ayarlar.json`,
`__pycache__/` konmaz.
