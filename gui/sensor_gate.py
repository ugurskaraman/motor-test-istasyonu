"""MPU6050 sensör durumu süzgeci (yalnızca arayüz tarafı; firmware değişmez).

Gerçek donanımda motor dönerken I2C okumaları gürültüden ara ara bozuluyor. Firmware tek
hatada sensor_ok = 0 yapıp ss = 11 bildiriyor ve 1 s sonra yeniden deniyor; bu sürede $V
örnekleri 0 geliyor. Arayüz bu kısa kesintileri hemen "sensör yok" diye göstermesin diye:

  * $T'de sensör 0 (bayrak bit0 = 0 veya ss = 11) GRACE_S saniyeden uzun sürerse "kayıp"
    kabul edilir; o zamana kadar gösterilen $T'de sensör var, ss 11 yerine 00 görünür.
    ss 11 firmware'de en düşük öncelikli durum olduğundan (40 > 30 > 10 > 20 > 11) bu
    değiştirme acil stop, sıcaklık veya bağlantı durumunu asla gizlemez.
  * Süre dolmadan sensör geri gelirse kesinti sayacı bir artar, günlüğe yazılmaz.
  * Sensör 0 iken gelen veya üç ekseni birden 0 olan $V örnekleri geçersizdir: grafiğe,
    RMS / tepe / FFT'ye, otomatik teste ve sağlık hesabına katılmaz. (Yerçekimi yüzünden
    çalışan bir ivmeölçer hiçbir zaman tam 0, 0, 0 okumaz; $T 10 Hz geldiği için kesintinin
    ilk ~100 ms'sindeki sıfır $V'ler ancak böyle yakalanır.)
"""
from __future__ import annotations

import dataclasses
from typing import Optional

import protocol as p

GRACE_S = 2.0


class SensorGate:
    def __init__(self, grace_s: float = GRACE_S):
        self.grace_s = grace_s
        self.reset()

    def reset(self):
        self.raw_ok: Optional[bool] = None     # son $T'nin ham sensör durumu
        self.down_since: Optional[float] = None
        self.lost = False                      # 2 s'den uzun kesinti (gösterilir)
        self.glitches = 0                      # kısa kesinti sayısı
        self.dropped_v = 0                     # atılan $V örneği

    @staticmethod
    def _raw_ok(t: p.TPacket) -> bool:
        return t.sensor_ok and t.status != "11"

    def update(self, t: p.TPacket, now: float) -> Optional[str]:
        """Her $T'de çağrılır. Döner: "lost", "restored", "glitch" veya None."""
        ok = self._raw_ok(t)
        self.raw_ok = ok
        if ok:
            if self.down_since is None:
                return None
            self.down_since = None
            if self.lost:
                self.lost = False
                return "restored"
            self.glitches += 1
            return "glitch"
        if self.down_since is None:
            self.down_since = now
        if not self.lost and now - self.down_since > self.grace_s:
            self.lost = True
            return "lost"
        return None

    def view(self, t: p.TPacket) -> p.TPacket:
        """Gösterilecek / dinleyicilere verilecek $T: kısa kesinti gizlenir."""
        if self.lost or self._raw_ok(t):
            return t
        return dataclasses.replace(t, flags=t.flags | p.FLAG_SENSOR_OK,
                                   status="00" if t.status == "11" else t.status)

    def v_valid(self, v: p.VPacket) -> bool:
        ok = self.raw_ok is not False and (v.x, v.y, v.z) != (0, 0, 0)
        if not ok:
            self.dropped_v += 1
        return ok
