"""Alt panel: zaman damgalı olay günlüğü + iletişim/hata sayaçları.

Rubrikteki "hata yönetimi" burada görünür: PC tarafındaki sağlama/biçim hataları,
komut tekrarları ve başarısızlıkları, $N kodları ve PIC'in kendi $E sayaçları
(toplam ve son 1 s'deki artış).
"""
from __future__ import annotations

import html
from datetime import datetime

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QCheckBox, QFileDialog, QGridLayout, QHBoxLayout, QPlainTextEdit,
                               QPushButton, QWidget)

from .common import LEVEL_COLOR, MUTED, TEXT, Card, label, set_level

LEVEL_TAG = {"info": "BİLGİ", "ok": "TAMAM", "warn": "UYARI", "alarm": "ALARM", "tx": "PC→", "rx": "PIC→"}


class LogPanel(QWidget):
    ping_toggled = Signal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(14, 0, 14, 10)
        lay.setSpacing(10)

        logc = Card("Günlük", margins=(10, 8, 10, 8), spacing=4)
        self.log = QPlainTextEdit()
        self.log.setObjectName("log")
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        self.log.setLineWrapMode(QPlainTextEdit.NoWrap)
        logc.body.addWidget(self.log, 1)
        clr = QPushButton("Temizle")
        clr.clicked.connect(self.log.clear)
        sv = QPushButton("Kaydet…")
        sv.clicked.connect(self._save)
        for b in (sv, clr):
            b.setObjectName("iconButton")
            b.setStyleSheet("font-size: 11px; padding: 2px 8px;")
            logc.head.addWidget(b)
        lay.addWidget(logc, 3)

        cc = Card("İletişim ve hatalar", margins=(12, 8, 12, 8), spacing=4)
        g = QGridLayout()
        g.setHorizontalSpacing(12)
        g.setVerticalSpacing(2)
        self.vals = {}
        # cmd: gönderilen deneme / zaman aşımı veya $N,1 tekrarı / başarısız komut
        # nak: PIC ret yanıtları 1 sağlama, 2 bilinmeyen, 3 kilitli, 4 biçim
        # e_*: PIC'in $E sayaçları aa/bb/cc/dd (Δ = son 1 s artışı)
        # sens: 2 s'den kısa MPU6050 kesintisi sayısı (günlüğe yazılmaz) ve atılan $V
        rows = [
            ("rate", "Paket/s"),
            ("cs", "Sağlama hatası (PC)"),
            ("fmt", "Biçim / yarım (PC)"),
            ("cmd", "Komut / tekrar / hata"),
            ("nak", "$N 1·2·3·4"),
            ("e_cs", "PIC sağlama hatası"),
            ("e_uart", "PIC UART hatası"),
            ("e_i2c", "PIC I2C hatası"),
            ("e_tx", "PIC TX atlanan"),
            ("sens", "Sensör kesintisi"),
        ]
        for i, (k, t) in enumerate(rows):
            lt = label(t, "hint")
            v = label("—", "mono", align=Qt.AlignRight)
            g.addWidget(lt, i, 0)
            g.addWidget(v, i, 1)
            self.vals[k] = v
        cc.body.addLayout(g)
        self.ping = QCheckBox("200 ms ping ($P)")
        self.ping.setChecked(True)
        self.ping.toggled.connect(self.ping_toggled.emit)
        cc.body.addWidget(self.ping)
        cc.setFixedWidth(300)
        lay.addWidget(cc)

    # --------------------------------------------------------------
    def add(self, level: str, text: str):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        col = LEVEL_COLOR.get(level, TEXT if level != "tx" else MUTED)
        tag = LEVEL_TAG.get(level, level.upper())
        self.log.appendHtml(
            f'<span style="color:{MUTED}">{ts}</span>&nbsp;'
            f'<span style="color:{col};font-weight:600">{tag:<5}</span>&nbsp;'
            f'<span style="color:{col if level in ("warn", "alarm") else TEXT}">{html.escape(text)}</span>')

    def set_val(self, key, text, level=None):
        w = self.vals[key]
        w.setText(text)
        set_level(w, level or "none")

    def _save(self):
        fn, _ = QFileDialog.getSaveFileName(self, "Günlüğü kaydet",
                                            f"gunluk_{datetime.now():%Y%m%d_%H%M%S}.txt", "Metin (*.txt)")
        if fn:
            with open(fn, "w", encoding="utf-8") as fh:
                fh.write(self.log.toPlainText())
