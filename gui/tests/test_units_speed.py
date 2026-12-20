"""Hız yüzdesi <-> PWM eşlemesi (units.percent_to_pwm / pwm_to_percent)."""
import pytest

from settings import Settings, TestLimits
from test_runner import build_plan
from units import PWM_MIN_DEFAULT, percent_to_pwm, pwm_to_percent


def test_default_is_165():
    assert PWM_MIN_DEFAULT == 165
    assert Settings().pwm_min == 165


@pytest.mark.parametrize("pct,pwm", [(0, 0), (1, 165), (50, 184), (100, 204),
                                     (25, 174), (-5, 0), (150, 204)])
def test_percent_to_pwm(pct, pwm):
    assert percent_to_pwm(pct, 204, 165) == pwm


def test_formula_matches_spec():
    for pct in range(1, 101):
        assert percent_to_pwm(pct, 204, 165) == 165 + round((204 - 165) * (pct - 1) / 99)


def test_inverse_roundtrip():
    for pct in range(0, 101):
        back = pwm_to_percent(percent_to_pwm(pct, 204, 165), 204, 165)
        assert abs(back - pct) <= 1.5          # 39 PWM adımı / 100 yüzde: ±1 hata


def test_ramp_below_min_shows_one_percent():
    assert pwm_to_percent(0, 204, 165) == 0.0
    for pwm in (4, 80, 164, 165):
        assert pwm_to_percent(pwm, 204, 165) == 1.0
    assert pwm_to_percent(204, 204, 165) == 100.0


def test_pwm_min_clamped_to_max():
    assert percent_to_pwm(1, 204, 250) == 204
    assert pwm_to_percent(204, 204, 250) == 100.0


def test_autotest_plan_uses_mapping():
    plan = build_plan(TestLimits(speeds_pct=[25, 50, 100]), 204, 165)
    pwms = {(d, pct): pwm for _, d, pct, pwm in plan if pct}
    assert pwms[("F", 25)] == 174 and pwms[("F", 50)] == 184 and pwms[("R", 100)] == 204
    assert all(pwm == 0 for _, _, pct, pwm in plan if pct == 0)
