"""Ortak küçük bileşenler: kart, lamba, seviye (renk) ayarı, grafik teması."""
from __future__ import annotations

import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

# QSS ile aynı palet (grafikler QSS okumadığı için burada da tanımlı)
BG = "#0d1117"
CARD = "#151b23"
BORDER = "#262f3a"
TEXT = "#e6edf3"
MUTED = "#8b98a5"
ACCENT = "#38bdf8"
OK = "#3fb950"
WARN = "#e3b341"
ALARM = "#f85149"
SERIES = {"x": "#38bdf8", "y": "#c084fc", "z": "#e6edf3"}
LEVEL_COLOR = {"ok": OK, "warn": WARN, "alarm": ALARM, "info": ACCENT, "off": "#5b6673"}


def set_level(w: QWidget, level: str):
    """QSS'teki [level="..."] seçicisi için dinamik özelliği değiştirip stili yeniler."""
    if w.property("level") == level:
        return
    w.setProperty("level", level)
    w.style().unpolish(w)
    w.style().polish(w)


def label(text="", name=None, level=None, align=None) -> QLabel:
    lb = QLabel(text)
    if name:
        lb.setObjectName(name)
    if level:
        lb.setProperty("level", level)
    if align is not None:
        lb.setAlignment(align)
    return lb


class Card(QFrame):
    """Başlıklı, yuvarlatılmış kart. İçerik self.body (QVBoxLayout)."""

    def __init__(self, title: str = "", parent=None, margins=(14, 12, 14, 12), spacing=8):
        super().__init__(parent)
        self.setObjectName("card")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(*margins)
        lay.setSpacing(spacing)
        if title:
            head = QHBoxLayout()
            head.setSpacing(6)
            self.title = label(title.upper(), "cardTitle")
            head.addWidget(self.title)
            head.addStretch(1)
            self.head = head
            lay.addLayout(head)
        self.body = lay


class Lamp(QWidget):
    """Renkli nokta + metin."""

    def __init__(self, text: str, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(7)
        self.dot = label("", "lamp")
        self.text = label(text)
        lay.addWidget(self.dot, 0, Qt.AlignVCenter)
        lay.addWidget(self.text, 1)

    def set(self, level: str, text: str = None):
        set_level(self.dot, level)
        if text is not None:
            self.text.setText(text)


def setup_pyqtgraph():
    pg.setConfigOptions(antialias=True, background=CARD, foreground=MUTED)


def style_plot(pw: pg.PlotWidget, ylabel: str = "", xlabel: str = ""):
    pw.setBackground(CARD)
    pi = pw.getPlotItem()
    pi.showGrid(x=True, y=True, alpha=0.12)
    pi.setMenuEnabled(False)
    pi.hideButtons()
    for ax in ("left", "bottom"):
        a = pi.getAxis(ax)
        a.setPen(pg.mkPen(BORDER))
        a.setTextPen(pg.mkPen(MUTED))
    if ylabel:
        pi.setLabel("left", ylabel, color=MUTED)
    if xlabel:
        pi.setLabel("bottom", xlabel, color=MUTED)
    pw.setMouseEnabled(x=False, y=False)
    return pi
