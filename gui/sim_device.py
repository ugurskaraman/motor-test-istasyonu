"""Sanal cihaz: PIC16F877A firmware'ini PROTOKOL seviyesinde taklit eder.

Gerçek kart yokken arayüzü, otomatik testi ve demoyu çalıştırmak için.
Firmware'in (firmware/src/main.asm) davranışının birebir kopyası hedeflenmiştir:
  * 10 ms'lik tik (Timer1 karşılığı); her tikte gelen baytlar işlenir.
  * Hedef hız PWM_MAX'ta kesilir, anlık hız 10 ms'de 4 adım rampayla değişir.
  * Güvenli yön değiştirme: yavaşla (ss 01) -> 200 ms bekle (02) -> yön pinleri
    -> hızlan (03) -> sabit (00).
  * Acil stop kilidi ($X / RB0): fren (D = B), $S/$D -> $N,3, $R ile açılır.
  * Bağlantı bekçisi: 1 s sağlaması doğru paket yoksa hedef 0, yön S, bayrak bit1.
  * Sıcaklık: 100 ms'de bir ADC, son 4 ölçümün ortalaması, uyarı/kritik/histerezis.
  * Telemetri: $V 100 Hz, $T 10 Hz, $E 1 Hz (0,55 s kaydırmalı), açılışta $I.

Fiziksel model (yalnızca sanal cihazda):
  * İvme: yerçekimi (Z ≈ +1 g), sensör gürültüsü, dönme frekansında titreşim.
    Gerçek 130 motoru 100 Hz'in çok üstünde döner ve 100 Hz örneklemede katlanır
    (aliasing); demoda tepe görünür olsun diye dönme frekansı 0-47 Hz'e ölçeklenmiştir.
  * Sıcaklık: hızın karesiyle ısınan, ortama soğuyan birinci dereceden model.

Arıza senaryoları (SimFaults, arayüzden açılıp kapatılır):
  unbalance (0-1)  : dengesizlik, dönme frekansında güçlü sinüs (FFT'de tepe)
  overheat         : aşırı ısınma, sıcaklık uyarı ve kritik eşiklere tırmanır
  sensor_fail      : MPU6050 cevap vermiyor ($V sıfır, ss 11, I2C hata sayacı)
  sensor_glitch    : gürültülü I2C, ara ara tek okuma hatası: firmware gibi 1 s sensör yok
                     (ss 11, $V sıfır), sonra yeniden dener; 1,5-4 s'de bir tekrarlar
  line_noise       : hat gürültüsü, iki yönde de rastgele bozuk bayt
  rx_cut           : PC -> PIC hattı kopuk (PIC PC'yi duymaz, bekçi devreye girer)
  silent           : PIC hiçbir şey göndermez (kablo çıktı / PIC takıldı)
  estop_button     : RB0 acil stop butonu basılı

SimSerial, pyserial'ın Serial sınıfının kullandığımız kısmını taklit eder; link.py
onu gerçek bir port gibi açar.
"""
from __future__ import annotations

import math
import random
import threading
import time
from collections import deque
from dataclasses import dataclass

import protocol as p
from units import celsius_to_adc

SIM_PORT = "Sanal cihaz"
FW_TEXT = "MOTOR TEST v1.0 (SANAL)"

TICK = 0.010
RAMP_STEP = 4
DIR_WAIT_TICKS = 20
WATCHDOG_TICKS = 100
WARN_RAW, CRIT_RAW, HYST = 196, 217, 8          # "büyük = sıcak" ölçeğinde
EXIT_RAW = WARN_RAW - HYST

# motor_durum
RUN, SLOWING, WAITING, ACCEL = 0, 1, 2, 3


@dataclass
class SimFaults:
    unbalance: float = 0.0
    overheat: bool = False
    sensor_fail: bool = False
    sensor_glitch: bool = False
    line_noise: bool = False
    rx_cut: bool = False
    silent: bool = False
    estop_button: bool = False


class SimDevice:
    """Zaman adımlı model. tick() her çağrıda 10 ms ilerler; deterministik test edilebilir."""

    def __init__(self, faults: SimFaults = None, pwm_max: int = 204,
                 temp_rises_with_adc: bool = False, seed: int = None, ambient_c: float = 24.0):
        self.faults = faults or SimFaults()
        self.pwm_max = pwm_max
        self.rises = temp_rises_with_adc
        self.rnd = random.Random(seed)
        self.ambient = ambient_c
        self.out = bytearray()
        self.parser = p.StreamParser(max_body=p.CMD_MAX_BODY)
        self.reset()

    # ------------------------------------------------------------------
    def reset(self):
        """PIC reset'i: her şey sıfırlanır, $I gönderilir."""
        self.tick_no = 0
        self.target = 0
        self.speed = 0                  # anlık PWM
        self.dir_req = "S"
        self.dir_act = "S"
        self.state = RUN
        self.wait_cnt = 0
        self.estop = False
        self.btn_prev = self.faults.estop_button
        self.wd_cnt = 0
        self.link_lost = False
        self.temp_state = "normal"      # normal / warn / crit
        self.cs_err = self.uart_err = self.i2c_err = self.tx_drop = 0
        self.glitch_down = 0            # kalan sensör-yok tick'i (firmware 1 s yeniden dener)
        self.glitch_next = 150          # sonraki tek I2C hatasına kalan tick
        self.parser.reset()
        # fiziksel durum
        if not hasattr(self, "temp_c"):
            self.temp_c = self.ambient + 1.0
        self.rpm_frac = 0.0             # 0..1 (PWM 255 = 1)
        self.phase = 0.0
        self.adc_hist = deque([self._adc()] * 4, maxlen=4)
        self.emit(f"I,{FW_TEXT}")

    # ------------------------------------------------------------------
    def emit(self, body: str):
        if self.faults.silent:
            return
        pkt = bytearray(p.make_packet(body))
        if self.faults.line_noise and self.rnd.random() < 0.05:
            i = self.rnd.randrange(1, len(pkt) - 2)
            pkt[i] ^= 1 << self.rnd.randrange(7)
        self.out += pkt

    def feed(self, data: bytes):
        """PC'den gelen baytlar (tik içinde işlenir gibi hemen ayrıştırılır)."""
        if self.faults.rx_cut or self.faults.silent:
            return
        if self.faults.line_noise:
            data = bytearray(data)
            for i in range(len(data)):
                if data[i] != ord("$") and self.rnd.random() < 0.01:
                    data[i] ^= 1 << self.rnd.randrange(7)
            data = bytes(data)
        for item in self.parser.feed(data):
            self._handle(item)

    # ------------------------------------------------------------------
    def _handle(self, item):
        if isinstance(item, p.ParseError):
            valid_cs = False
            if item.kind in ("format", "unknown"):
                try:
                    p.split_frame(item.raw)
                    valid_cs = True
                except p.ParseError:
                    pass
            if valid_cs:
                self._wd_kick()
            if item.kind == "checksum":
                self.cs_err += 1
            self.emit(f"N,{item.nak_code}")
            return
        self._wd_kick()
        if isinstance(item, p.SpeedCmd):
            if self.estop or self.temp_state == "crit":
                return self.emit("N,3")
            self.target = min(item.value, self.pwm_max)
            return self.emit("K,S")
        if isinstance(item, p.DirCmd):
            if self.estop:
                return self.emit("N,3")
            self.dir_req = item.direction
            return self.emit("K,D")
        if isinstance(item, p.SimpleCmd):
            if item.kind == "P":
                return
            if item.kind == "X":
                self._estop_enter()
                return self.emit("K,X")
            if item.kind == "R":
                if self.faults.estop_button:
                    return self.emit("N,3")
                self._estop_release()
                return self.emit("K,R")
        self.emit("N,2")                 # PIC -> PC tipi PC'den geldi

    def _wd_kick(self):
        self.wd_cnt = 0
        self.link_lost = False

    def _estop_enter(self):
        self.estop = True
        self.target = self.speed = 0
        self.state = RUN
        self.dir_act = self.dir_req = "B"

    def _estop_release(self):
        if not self.estop:
            return
        self.estop = False
        self.target = 0
        self.dir_act = self.dir_req = "S"

    # ------------------------------------------------------------------
    def tick(self):
        self.tick_no += 1
        n = self.tick_no
        f = self.faults
        # RB0 yükselen kenar
        if f.estop_button and not self.btn_prev:
            self._estop_enter()
        self.btn_prev = f.estop_button
        # bekçi
        self.wd_cnt += 1
        if self.wd_cnt >= WATCHDOG_TICKS and not self.link_lost:
            self.link_lost = True
            self.target = 0
            if not self.estop:
                self.dir_req = "S"
        # sıcaklık: 100 ms'de bir ölçüm
        if n % 10 == 0:
            self.adc_hist.append(self._adc())
            self._temp_update()
        self._motor_update()
        self._physics()
        self._glitch_update()
        # telemetri
        self.emit(p.body_v(*self._accel()))
        if n % 10 == 5:
            self.emit(self._t_body())
        if n % 100 == 55:
            if self.sensor_down():
                self.i2c_err += 1
            self.emit(p.body_e(self.cs_err, self.uart_err, self.i2c_err, self.tx_drop))

    def _motor_update(self):
        if self.estop:
            return
        if self.state in (RUN, ACCEL):
            if self.dir_req != self.dir_act:
                self.state = SLOWING
            else:
                rt = 0 if self.dir_act == "S" else self.target
                if self.temp_state == "warn":
                    rt = min(rt, self.pwm_max // 2)
                self._ramp(rt)
                if self.speed == rt:
                    self.state = RUN
                return
        if self.state == SLOWING:
            self._ramp(0)
            if self.speed == 0:
                self.wait_cnt = DIR_WAIT_TICKS
                self.state = WAITING
            return
        if self.state == WAITING:
            self.wait_cnt -= 1
            if self.wait_cnt == 0:
                self.dir_act = self.dir_req
                self.state = ACCEL

    def _ramp(self, rt):
        if self.speed < rt:
            self.speed = min(rt, self.speed + RAMP_STEP)
        elif self.speed > rt:
            self.speed = max(rt, self.speed - RAMP_STEP)

    def _avg_hot(self):
        avg = sum(self.adc_hist) // 4
        return avg, (avg if self.rises else 255 - avg)

    def _temp_update(self):
        _, h = self._avg_hot()
        s = self.temp_state
        if h >= CRIT_RAW and s != "crit":
            self.temp_state = "crit"
            self.target = 0
        elif s == "normal" and h >= WARN_RAW:
            self.temp_state = "warn"
        elif s in ("warn", "crit") and h < EXIT_RAW:
            self.temp_state = "normal"

    def _status(self) -> str:
        if self.estop:
            return "40"
        if self.temp_state == "crit":
            return "30"
        if self.temp_state == "warn":
            return "10"
        if self.link_lost:
            return "20"
        if self.sensor_down():
            return "11"
        return f"{self.state:02d}"

    def _t_body(self) -> str:
        flags = 0
        if not self.sensor_down():
            flags |= p.FLAG_SENSOR_OK
        if self.link_lost:
            flags |= p.FLAG_LINK_LOST
        if self.estop:
            flags |= p.FLAG_ESTOP
        if self.temp_state != "normal":
            flags |= p.FLAG_OVERTEMP
        avg, _ = self._avg_hot()
        return p.body_t(avg, self.speed, self.dir_act, self._status(), flags)

    # --- fizik ---------------------------------------------------------
    def _physics(self):
        duty = self.speed / 255.0 if self.dir_act in ("F", "R") else 0.0
        tau = 0.05 if self.dir_act == "B" else 0.15        # fren hızlı durdurur
        self.rpm_frac += (duty - self.rpm_frac) * (TICK / tau)
        self.phase = (self.phase + 2 * math.pi * self.rot_freq() * TICK) % (2 * math.pi)
        # sıcaklık: ısı = k·duty² (+ arıza), soğuma ∝ (T - ortam); zaman sabiti ~40 s
        heat = 30.0 * self.rpm_frac ** 2
        if self.faults.overheat:
            heat += 75.0 * (0.4 + 0.6 * min(1.0, self.rpm_frac / 0.5))
        self.temp_c += (self.ambient + heat - self.temp_c) * (TICK / 40.0)

    def rot_freq(self) -> float:
        return 47.0 * self.rpm_frac

    def _adc(self) -> int:
        raw = celsius_to_adc(self.temp_c, rises_with_adc=self.rises) + self.rnd.gauss(0, 0.6)
        return int(min(255, max(0, round(raw))))

    def sensor_down(self) -> bool:
        return self.faults.sensor_fail or self.glitch_down > 0

    def _glitch_update(self):
        if self.glitch_down > 0:
            self.glitch_down -= 1
        if not self.faults.sensor_glitch:
            return
        self.glitch_next -= 1
        if self.glitch_next <= 0:
            self.glitch_down = 100                         # firmware: 1 s sonra yeniden dene
            self.glitch_next = self.rnd.randint(150, 400)

    def _accel(self):
        if self.sensor_down():
            return (0, 0, 0)
        g = self.rnd.gauss
        r = self.rpm_frac
        ph = self.phase
        x, y, z = 0.015, -0.010, 1.0                       # hafif eğik montaj
        noise = 0.006 + 0.012 * r                          # fırça / rulman gürültüsü
        x += g(0, noise); y += g(0, noise); z += g(0, noise)
        base = 0.03 * r * r                                # sağlıklı motorun titreşimi
        unb = 0.45 * self.faults.unbalance * r * r         # dengesizlik ∝ ω²
        a1 = base + unb
        x += a1 * math.cos(ph) + 0.25 * base * math.cos(2 * ph + 0.7)
        y += a1 * math.sin(ph)
        z += 0.3 * a1 * math.sin(ph + 1.1)
        clamp = lambda v: int(max(-32768, min(32767, round(v * p.LSB_PER_G))))
        return clamp(x), clamp(y), clamp(z)


class SimSerial:
    """pyserial Serial'ın link.py'nin kullandığı alt kümesi; arka planda gerçek zamanlı tik."""

    def __init__(self, faults: SimFaults = None, timeout: float = 0.05, **dev_kwargs):
        self.port = SIM_PORT
        self.timeout = timeout
        self.device = SimDevice(faults, **dev_kwargs)
        self._lock = threading.Condition()
        self._rx = bytearray()
        self.is_open = True
        self._thread = threading.Thread(target=self._run, name="SimDevice", daemon=True)
        self._thread.start()

    def _run(self):
        nxt = time.monotonic()
        while self.is_open:
            now = time.monotonic()
            if now < nxt:
                time.sleep(min(nxt - now, 0.005))
                continue
            steps = 0
            with self._lock:
                while nxt <= now and steps < 50:            # geride kaldıysa yetiş
                    self.device.tick()
                    nxt += TICK
                    steps += 1
                if nxt <= now:                              # çok geride: atla
                    nxt = now + TICK
                if self.device.out:
                    self._rx += self.device.out
                    self.device.out.clear()
                    if len(self._rx) > 65536:               # PC okumuyorsa taşmasın
                        del self._rx[:-65536]
                    self._lock.notify_all()

    # --- Serial arayüzü ---
    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def read(self, size: int = 1) -> bytes:
        self._check()
        deadline = time.monotonic() + (self.timeout or 0)
        with self._lock:
            while not self._rx and self.is_open:
                left = deadline - time.monotonic()
                if left <= 0:
                    break
                self._lock.wait(left)
            data = bytes(self._rx[:size])
            del self._rx[:size]
        return data

    def write(self, data: bytes) -> int:
        self._check()
        with self._lock:
            self.device.feed(bytes(data))
        return len(data)

    def reset_input_buffer(self):
        with self._lock:
            self._rx.clear()

    def flush(self):
        pass

    def close(self):
        self.is_open = False
        with self._lock:
            self._lock.notify_all()

    def pic_reset(self):
        with self._lock:
            self.device.reset()

    def _check(self):
        if not self.is_open:
            import serial
            raise serial.SerialException("sanal port kapalı")
