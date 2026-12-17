"""Birim çevirileri: NTC ham ADC <-> °C (Beta denklemi), hız PWM <-> %.

NTC bölücü (10k NTC + 10k seri direnç), ADC 8 bit (ADRESH, 0-255):
  TEMP_RISES_WITH_ADC = True  : NTC üstte (5V–NTC–AO–Rs–GND). Isınınca NTC'nin
                                direnci düşer, AO yükselir.  R_ntc = Rs·(255/adc − 1)
  TEMP_RISES_WITH_ADC = False : NTC altta. Isınınca AO düşer. R_ntc = Rs·adc/(255 − adc)
Beta denklemi:  1/T = 1/T25 + ln(R/R25)/β   (T kelvin, T25 = 298.15 K)

Firmware ile aynı yönü kullanmak şarttır (README.md bölüm 3, aşırı sıcaklık).
"""
from __future__ import annotations

import math

T0_K = 273.15
T25_K = 298.15
ADC_MAX = 255


def adc_to_resistance(raw: float, r_series: float, rises_with_adc: bool) -> float:
    raw = min(max(raw, 0.5), ADC_MAX - 0.5)          # 0 ve 255'te bölme hatası olmasın
    if rises_with_adc:
        return r_series * (ADC_MAX / raw - 1.0)
    return r_series * raw / (ADC_MAX - raw)


def adc_to_celsius(raw: float, beta: float = 3950.0, r25: float = 10000.0,
                   r_series: float = 10000.0, rises_with_adc: bool = True) -> float:
    r = adc_to_resistance(raw, r_series, rises_with_adc)
    inv_t = 1.0 / T25_K + math.log(r / r25) / beta
    return 1.0 / inv_t - T0_K


def celsius_to_adc(t_c: float, beta: float = 3950.0, r25: float = 10000.0,
                   r_series: float = 10000.0, rises_with_adc: bool = True) -> float:
    """Ters çeviri (sanal cihaz ve eşik gösterimi için). Ondalıklı döner."""
    t_k = t_c + T0_K
    r = r25 * math.exp(beta * (1.0 / t_k - 1.0 / T25_K))
    if rises_with_adc:
        return ADC_MAX * r_series / (r + r_series)
    return ADC_MAX * r / (r + r_series)


def pwm_to_percent(pwm: int, pwm_max: int) -> float:
    return 100.0 * pwm / pwm_max if pwm_max > 0 else 0.0


def percent_to_pwm(pct: float, pwm_max: int) -> int:
    return int(round(max(0.0, min(100.0, pct)) * pwm_max / 100.0))
