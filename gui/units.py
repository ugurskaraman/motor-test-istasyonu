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


# Hız yüzdesi <-> PWM eşlemesi.
# Motor duruyorken PWM 163'ün altında kalkamıyor (ölçüldü: 8,7 V, 0,24 A). Bu yüzden yüzde,
# kalkış eşiğinin üstündeki kullanılabilir aralığa eşlenir:
#   %0      -> PWM 0 (durma)
#   %1-100  -> pwm_min .. pwm_max doğrusal: pwm_min + round((pwm_max - pwm_min) * (yüzde - 1) / 99)
# Kontrol paneli, otomatik test, sağlık takibi ve gösterimler yalnızca bu iki fonksiyonu kullanır.
PWM_MIN_DEFAULT = 165


def _lo(pwm_max: int, pwm_min: int) -> int:
    return max(0, min(int(pwm_min), int(pwm_max)))


def percent_to_pwm(pct: float, pwm_max: int, pwm_min: int = PWM_MIN_DEFAULT) -> int:
    pct = max(0.0, min(100.0, float(pct)))
    if pct <= 0.0:
        return 0
    pct = max(1.0, pct)
    lo = _lo(pwm_max, pwm_min)
    return lo + int(round((pwm_max - lo) * (pct - 1.0) / 99.0))


def pwm_to_percent(pwm: int, pwm_max: int, pwm_min: int = PWM_MIN_DEFAULT) -> float:
    """percent_to_pwm'nin tersi. Kalkış eşiğinin altındaki sıfır olmayan PWM (rampa) %1 gösterilir."""
    if pwm <= 0 or pwm_max <= 0:
        return 0.0
    lo = _lo(pwm_max, pwm_min)
    if pwm <= lo or pwm_max == lo:
        return 1.0 if pwm < pwm_max else 100.0
    return max(1.0, min(100.0, 1.0 + 99.0 * (pwm - lo) / (pwm_max - lo)))
