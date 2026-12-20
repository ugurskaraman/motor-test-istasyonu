"""Kalıcı ayarlar (gui/ayarlar.json). Bozuk/eksik dosyada varsayılanlara döner."""
from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

GUI_DIR = Path(__file__).resolve().parent
SETTINGS_FILE = Path(os.environ.get("MOTORTEST_SETTINGS", GUI_DIR / "ayarlar.json"))


@dataclass
class TestLimits:
    __test__ = False
    rms_max_g: float = 0.10       # her adımda, eksenlerin bileşik RMS'i (ortalama çıkarılmış)
    peak_max_g: float = 0.50      # ortalamadan en büyük sapma
    temp_max_c: float = 60.0      # ölçüm sırasındaki en yüksek sıcaklık
    settle_s: float = 2.0         # her adımda oturma
    measure_s: float = 3.0        # her adımda ölçüm
    speeds_pct: list = field(default_factory=lambda: [25, 50, 100])


@dataclass
class Settings:
    beta: float = 3950.0
    r25: float = 10000.0
    r_series: float = 10000.0
    temp_rises_with_adc: bool = False
    pwm_max: int = 204            # firmware PWM_MAX (lab'da 204 veya 255)
    pwm_min: int = 165            # motor kalkış PWM'i: %1 buna eşlenir (units.percent_to_pwm)
    last_port: str = ""
    auto_reconnect: bool = True
    motor_name: str = ""
    motor_serial: str = ""
    data_dir: str = str(GUI_DIR / "kayitlar")
    limits: TestLimits = field(default_factory=TestLimits)

    # --- kayıt / yükleme -----------------------------------------------------
    def save(self, path: Path = None):
        path = Path(path or SETTINGS_FILE)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(asdict(self), indent=2, ensure_ascii=False), encoding="utf-8")
        tmp.replace(path)                 # yarım yazılmış dosya kalmasın

    @classmethod
    def load(cls, path: Path = None) -> "Settings":
        path = Path(path or SETTINGS_FILE)
        s = cls()
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return s
        _apply(s, data)
        return s

    def ntc_kwargs(self) -> dict:
        return dict(beta=self.beta, r25=self.r25, r_series=self.r_series,
                    rises_with_adc=self.temp_rises_with_adc)


def _apply(obj, data: dict):
    """Bilinen alanları tip kontrolüyle kopyalar; bilinmeyen/yanlış tipli alan atlanır."""
    for f in fields(obj):
        if f.name not in data:
            continue
        cur = getattr(obj, f.name)
        val = data[f.name]
        if hasattr(cur, "__dataclass_fields__") and isinstance(val, dict):
            _apply(cur, val)
        elif isinstance(cur, bool):
            if isinstance(val, bool):
                setattr(obj, f.name, val)
        elif isinstance(cur, (int, float)) and isinstance(val, (int, float)) and not isinstance(val, bool):
            setattr(obj, f.name, type(cur)(val))
        elif isinstance(cur, (str, list)) and isinstance(val, type(cur)):
            setattr(obj, f.name, val)
