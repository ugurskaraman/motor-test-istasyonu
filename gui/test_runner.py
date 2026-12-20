"""Otomatik motor testi.

Sıra (varsayılan): ileri %25, %50, %100 -> dur -> geri %25, %50, %100 -> dur.
Her adım: $S + $D, `settle_s` oturma, `measure_s` ölçüm. Ölçümde:
  * titreşim RMS: her eksende ORTALAMA ÇIKARILARAK (yerçekimi ve montaj eğimi
    sabit bileşendir, titreşim değildir), bileşik RMS = sqrt(rx² + ry² + rz²)
  * tepe: ortalamadan en büyük mutlak sapma (her eksen)
  * sıcaklık: ölçüm boyunca en yüksek ve ortalama °C
  * baskın titreşim frekansı (FFT), ortalama hız (PIC'in $T hhh alanı)
Ayrı bir iş parçacığında çalışır; arayüzü bekletmez. Acil stop, kritik sıcaklık,
bağlantı kopması veya kullanıcı iptali testi güvenle durdurur (motor durdurulur,
acil stop kilidi ise açılmaz).
"""
from __future__ import annotations

import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from typing import Callable, List, Optional

import numpy as np

import protocol as p
from link import Link, LinkState
from settings import Settings, TestLimits
from units import PWM_MIN_DEFAULT, adc_to_celsius, percent_to_pwm

SAMPLE_HZ = 100.0


class TestAborted(Exception):
    __test__ = False
    pass


@dataclass
class StepResult:
    name: str
    direction: str
    pct: int
    pwm: int
    rms_x: float = 0.0
    rms_y: float = 0.0
    rms_z: float = 0.0
    rms: float = 0.0
    peak: float = 0.0
    temp_max_c: float = 0.0
    temp_mean_c: float = 0.0
    speed_mean: float = 0.0
    dom_freq_hz: float = 0.0
    n_samples: int = 0
    passed: bool = False
    reasons: List[str] = field(default_factory=list)


@dataclass
class TestResult:
    __test__ = False
    motor_name: str
    motor_serial: str
    started: str
    duration_s: float = 0.0
    steps: List[StepResult] = field(default_factory=list)
    passed: bool = False
    aborted: bool = False
    abort_reason: str = ""
    limits: dict = field(default_factory=dict)
    pwm_max: int = 204
    pwm_min: int = 0
    firmware: str = ""
    health_pct: Optional[float] = None
    health_ratio: Optional[float] = None
    reference: str = ""

    @property
    def verdict(self) -> str:
        return "İPTAL" if self.aborted else ("GEÇTİ" if self.passed else "KALDI")

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> "TestResult":
        d = dict(d)
        d["steps"] = [StepResult(**s) for s in d.get("steps", [])]
        known = cls.__dataclass_fields__
        return cls(**{k: v for k, v in d.items() if k in known})


def build_plan(limits: TestLimits, pwm_max: int, pwm_min: int = PWM_MIN_DEFAULT):
    """[(ad, yön, yüzde, pwm)]; yüzde 0 = dur adımı (ölçüm yok)."""
    plan = []
    for d, dname in (("F", "İleri"), ("R", "Geri")):
        for pct in limits.speeds_pct:
            plan.append((f"{dname} %{pct}", d, int(pct), percent_to_pwm(pct, pwm_max, pwm_min)))
        plan.append(("Dur", "S", 0, 0))
    return plan


def vib_metrics(xyz: np.ndarray):
    """xyz: (N, 3) g. -> (rms_x, rms_y, rms_z, rms, peak, baskın frekans)."""
    if len(xyz) < 4:
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    ac = xyz - xyz.mean(axis=0)
    rx, ry, rz = np.sqrt((ac ** 2).mean(axis=0))
    rms = float(np.sqrt(rx * rx + ry * ry + rz * rz))
    peak = float(np.abs(ac).max())
    return float(rx), float(ry), float(rz), rms, peak, dominant_freq(ac)


def dominant_freq(ac: np.ndarray, fs: float = SAMPLE_HZ, fmin: float = 1.0) -> float:
    n = len(ac)
    if n < 16:
        return 0.0
    win = np.hanning(n)[:, None]
    spec = np.abs(np.fft.rfft(ac * win, n=max(1024, n), axis=0))
    mag = np.sqrt((spec ** 2).sum(axis=1))
    freqs = np.fft.rfftfreq(max(1024, n), 1.0 / fs)
    mag[freqs < fmin] = 0
    return float(freqs[int(np.argmax(mag))])


class AutoTest:
    """Kullanım: t = AutoTest(link, settings, on_event); t.start(); ... t.cancel()

    on_event(kind, data) IO dışında, test iş parçacığında çağrılır:
      'progress' (adım no, adım sayısı, metin, oran 0-1)
      'step'     StepResult
      'done'     TestResult
    """

    def __init__(self, link: Link, settings: Settings, on_event: Callable = None):
        self.link = link
        self.settings = settings
        self.limits: TestLimits = settings.limits
        self.on_event = on_event or (lambda *a: None)
        self._cancel = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._buf: list = []
        self._temps: list = []
        self._speeds: list = []
        self._collect = False
        self._abort_reason = ""
        self.result: Optional[TestResult] = None

    # ------------------------------------------------------------------
    def start(self):
        self._thread = threading.Thread(target=self._run, name="AutoTest", daemon=True)
        self._thread.start()

    def cancel(self, reason="Kullanıcı testi iptal etti"):
        if not self._abort_reason:
            self._abort_reason = reason
        self._cancel.set()

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def join(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)

    # --- veri toplama (link IO iş parçacığından) ---------------------
    def _listener(self, kind, *args):
        if kind == "packet":
            pkt = args[0]
            if isinstance(pkt, p.VPacket) and self._collect:
                self._buf.append(pkt.g)
            elif isinstance(pkt, p.TPacket):
                if self._collect:
                    self._temps.append(adc_to_celsius(pkt.temp_raw, **self.settings.ntc_kwargs()))
                    self._speeds.append(pkt.speed)
                if pkt.estop:
                    self.cancel("ACİL STOP – test iptal edildi")
                elif pkt.status == "30":
                    self.cancel("Kritik sıcaklık – test iptal edildi")
                elif pkt.link_lost:
                    self.cancel("PIC bağlantı kopması bildirdi (bekçi) – test iptal edildi")
            elif isinstance(pkt, p.IPacket):
                self.cancel("PIC reset oldu – test iptal edildi")
        elif kind == "state":
            st = args[0]
            if st not in (LinkState.CONNECTED,):
                self.cancel(f"Bağlantı koptu ({st.value}) – test iptal edildi")

    # ------------------------------------------------------------------
    def _check(self):
        if self._cancel.is_set():
            raise TestAborted(self._abort_reason or "iptal")

    def _sleep(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self._check()
            time.sleep(0.02)

    def _cmd(self, body):
        res = self.link.send_command(body).result(timeout=3.0)
        self._check()
        if not res.ok:
            raise TestAborted(f"${body} başarısız: {res.message}")
        return res

    def _progress(self, i, n, text, frac):
        self.on_event("progress", (i, n, text, frac))

    def _run(self):
        s = self.settings
        lim = self.limits
        res = TestResult(s.motor_name, s.motor_serial, datetime.now().isoformat(timespec="seconds"),
                         limits=asdict(lim), pwm_max=s.pwm_max, pwm_min=s.pwm_min, firmware=self.link.firmware)
        self.result = res
        t0 = time.monotonic()
        plan = build_plan(lim, s.pwm_max, s.pwm_min)
        self.link.add_listener(self._listener)
        try:
            if self.link.state != LinkState.CONNECTED:
                raise TestAborted("Bağlantı yok")
            t = self.link.last_t
            if t is not None and t.estop:
                raise TestAborted("Acil stop kilidi aktif: önce kilidi açın")
            if t is not None and t.status == "30":
                raise TestAborted("Kritik sıcaklık: motor soğumadan test başlatılamaz")
            for i, (name, d, pct, pwm) in enumerate(plan):
                self._check()
                if d == "S":
                    self._progress(i, len(plan), "Duruyor…", 0)
                    self._cmd(p.cmd_speed(0))
                    self._cmd(p.cmd_dir("S"))
                    self._wait_stopped(i, len(plan))
                    continue
                self._cmd(p.cmd_speed(pwm))
                self._cmd(p.cmd_dir(d))
                self._timed(i, len(plan), f"{name}: oturma", lim.settle_s)
                self._buf, self._temps, self._speeds = [], [], []
                self._collect = True
                self._timed(i, len(plan), f"{name}: ölçüm", lim.measure_s)
                self._collect = False
                step = self._evaluate(name, d, pct, pwm)
                res.steps.append(step)
                self.on_event("step", step)
            res.passed = all(st.passed for st in res.steps) and len(res.steps) > 0
        except TestAborted as e:
            res.aborted = True
            res.abort_reason = str(e)
            self._safe_stop()
        except Exception as e:                                   # beklenmeyen hata da güvenle bitsin
            res.aborted = True
            res.abort_reason = f"Beklenmeyen hata: {e}"
            self._safe_stop()
        finally:
            self._collect = False
            self.link.remove_listener(self._listener)
            res.duration_s = round(time.monotonic() - t0, 1)
            self.on_event("done", res)

    def _timed(self, i, n, text, sec):
        end = time.monotonic() + sec
        while True:
            left = end - time.monotonic()
            if left <= 0:
                break
            self._progress(i, n, text, 1 - left / sec if sec else 1)
            self._sleep(min(0.1, left))

    def _wait_stopped(self, i, n, timeout=4.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            t = self.link.last_t
            if t is not None and t.speed == 0:
                self._sleep(0.3)                  # motor fiziksel olarak da dursun
                return
            self._sleep(0.05)
        raise TestAborted("Motor durma komutuna rağmen durmadı")

    def _safe_stop(self):
        """İptalde motoru durdur. Acil stop kilidine dokunma (kilit kullanıcının kararı)."""
        t = self.link.last_t
        if self.link.state not in (LinkState.CONNECTED, LinkState.STALE):
            return
        if t is not None and t.estop:
            return
        for body in (p.cmd_speed(0), p.cmd_dir("S")):
            try:
                self.link.send_command(body).result(timeout=1.0)
            except Exception:
                pass

    def _evaluate(self, name, d, pct, pwm) -> StepResult:
        lim = self.limits
        xyz = np.array(self._buf, dtype=float).reshape(-1, 3)
        rx, ry, rz, rms, peak, fdom = vib_metrics(xyz)
        temps = self._temps or [float("nan")]
        sp = float(np.mean(self._speeds)) if self._speeds else 0.0
        st = StepResult(name, d, pct, pwm, rx, ry, rz, rms, peak,
                        float(np.max(temps)), float(np.mean(temps)), sp, fdom, len(xyz))
        expected = lim.measure_s * SAMPLE_HZ
        last_t = self.link.last_t
        if last_t is not None and not last_t.sensor_ok:
            st.reasons.append("İvme sensörü yok (MPU6050)")
        elif len(xyz) < 0.5 * expected:
            st.reasons.append(f"Yetersiz ivme örneği ({len(xyz)}/{int(expected)})")
        if rms > lim.rms_max_g:
            st.reasons.append(f"Titreşim RMS {rms:.3f} g > {lim.rms_max_g:.3f} g")
        if peak > lim.peak_max_g:
            st.reasons.append(f"Tepe {peak:.3f} g > {lim.peak_max_g:.3f} g")
        if st.temp_max_c > lim.temp_max_c:
            st.reasons.append(f"Sıcaklık {st.temp_max_c:.1f} °C > {lim.temp_max_c:.1f} °C")
        tol = max(6.0, 0.05 * pwm)
        if abs(sp - pwm) > tol:
            st.reasons.append(f"Hız hedefe ulaşmadı (ort. {sp:.0f}, hedef {pwm}; "
                              f"PWM_MAX ayarı veya sıcaklık sınırlaması?)")
        st.passed = not st.reasons
        return st
