"""Motor sağlık takibi: test kayıtları (JSON + CSV) ve referansa göre sağlık yüzdesi.

Klasör yapısı (data_dir altında, motor başına bir klasör):
  <motor>/<zaman>.json          testin tamamı (adımlar, sınırlar, ayarlar)
  <motor>/<zaman>_adimlar.csv   adım tablosu (Excel ile açılabilir)
  <motor>/gecmis.csv            her test bir satır (tarih, sonuç, sağlık …)

Referans: motorun İLK GEÇEN testi.
Sağlık:   oran r = Σ RMS_adım / Σ RMS_ref_adım  (aynı yön ve hızdaki adımlar eşlenir;
          toplam, yüksek hız adımlarına doğal olarak daha çok ağırlık verir; düşük
          hızda titreşim zaten gürültü seviyesindedir)
          sağlık = 100 / r, 0-100 arasına kırpılır. Titreşim %25 artarsa %80,
          %67 artarsa %60.
Sınıflar: ≥ %80 iyi · %60-80 bakım önerilir · < %60 acil bakım.
"""
from __future__ import annotations

import csv
import json
import re
from pathlib import Path
from typing import List, Optional, Tuple

from test_runner import TestResult

WARN_PCT = 80.0
CRIT_PCT = 60.0
RMS_FLOOR_G = 0.003          # sıfıra yakın referansla bölme hatası olmasın

STEP_FIELDS = ["name", "direction", "pct", "pwm", "rms_x", "rms_y", "rms_z", "rms", "peak",
               "temp_max_c", "temp_mean_c", "speed_mean", "dom_freq_hz", "n_samples",
               "passed", "reasons"]
HIST_FIELDS = ["started", "motor_name", "motor_serial", "verdict", "health_pct", "health_ratio",
               "rms_mean", "peak_max", "temp_max_c", "reference", "file"]


def motor_key(name: str, serial: str) -> str:
    key = (serial or name or "isimsiz").strip()
    return re.sub(r"[^\w.-]+", "_", key, flags=re.UNICODE)[:60] or "isimsiz"


def health_class(pct: Optional[float]) -> Tuple[str, str]:
    """-> (metin, seviye ok/warn/alarm)"""
    if pct is None:
        return "Referans yok", "info"
    if pct < CRIT_PCT:
        return "ACİL BAKIM", "alarm"
    if pct < WARN_PCT:
        return "Bakım önerilir", "warn"
    return "İyi", "ok"


def compute_health(res: TestResult, ref: TestResult) -> Tuple[Optional[float], Optional[float]]:
    # Adımlar yön ve gerçek PWM ile eşleşir: yüzde -> PWM eşlemesi (units.percent_to_pwm,
    # kalkış PWM'i ayarı) değişirse aynı yüzde farklı hız demektir, karşılaştırılmaz.
    refmap = {(s.direction, s.pwm): s.rms for s in ref.steps}
    num = den = 0.0
    for s in res.steps:
        r = refmap.get((s.direction, s.pwm))
        if r is None:
            continue
        num += max(s.rms, RMS_FLOOR_G)
        den += max(r, RMS_FLOOR_G)
    if den <= 0:
        return None, None
    ratio = num / den
    return max(0.0, min(100.0, 100.0 / ratio)), ratio


class HealthStore:
    def __init__(self, data_dir: str):
        self.root = Path(data_dir)

    def motor_dir(self, name, serial) -> Path:
        return self.root / motor_key(name, serial)

    def load_tests(self, name, serial) -> List[Tuple[Path, TestResult]]:
        d = self.motor_dir(name, serial)
        out = []
        if not d.is_dir():
            return out
        for f in sorted(d.glob("*.json")):
            try:
                out.append((f, TestResult.from_dict(json.loads(f.read_text(encoding="utf-8")))))
            except (OSError, ValueError, TypeError) as e:
                print(f"{f} okunamadı: {e}")
        out.sort(key=lambda x: x[1].started)
        return out

    def reference(self, name, serial) -> Optional[Tuple[Path, TestResult]]:
        for f, t in self.load_tests(name, serial):
            if t.passed and not t.aborted:
                return f, t
        return None

    def history(self, name, serial):
        """[(TestResult, sağlık%)] – sağlık her seferinde güncel referansa göre yeniden hesaplanır."""
        tests = self.load_tests(name, serial)
        ref = next(((f, t) for f, t in tests if t.passed and not t.aborted), None)
        out = []
        for f, t in tests:
            if t.aborted:
                continue
            h = compute_health(t, ref[1])[0] if ref else None
            out.append((t, h))
        return out

    def save(self, res: TestResult) -> Path:
        """Sağlığı hesaplar, sonucu JSON + CSV olarak kaydeder. JSON yolunu döner."""
        d = self.motor_dir(res.motor_name, res.motor_serial)
        d.mkdir(parents=True, exist_ok=True)
        if not res.aborted:
            ref = self.reference(res.motor_name, res.motor_serial)
            if ref is not None:
                res.health_pct, res.health_ratio = compute_health(res, ref[1])
                res.reference = ref[1].started
            elif res.passed:
                res.health_pct, res.health_ratio, res.reference = 100.0, 1.0, "(bu test referans)"
        stamp = res.started.replace(":", "-")
        jf = d / f"{stamp}.json"
        jf.write_text(json.dumps(res.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
        # adım tablosu
        with open(d / f"{stamp}_adimlar.csv", "w", newline="", encoding="utf-8-sig") as fh:
            w = csv.DictWriter(fh, fieldnames=STEP_FIELDS, delimiter=";")
            w.writeheader()
            for s in res.steps:
                row = {k: getattr(s, k) for k in STEP_FIELDS}
                row["reasons"] = " | ".join(s.reasons)
                w.writerow(row)
        # geçmiş
        hist = d / "gecmis.csv"
        new = not hist.exists()
        with open(hist, "a", newline="", encoding="utf-8-sig") as fh:
            w = csv.DictWriter(fh, fieldnames=HIST_FIELDS, delimiter=";")
            if new:
                w.writeheader()
            steps = res.steps or []
            w.writerow({
                "started": res.started, "motor_name": res.motor_name, "motor_serial": res.motor_serial,
                "verdict": res.verdict,
                "health_pct": "" if res.health_pct is None else f"{res.health_pct:.1f}",
                "health_ratio": "" if res.health_ratio is None else f"{res.health_ratio:.3f}",
                "rms_mean": f"{sum(s.rms for s in steps) / len(steps):.4f}" if steps else "",
                "peak_max": f"{max(s.peak for s in steps):.4f}" if steps else "",
                "temp_max_c": f"{max(s.temp_max_c for s in steps):.1f}" if steps else "",
                "reference": res.reference, "file": jf.name,
            })
        return jf
