"""Üst çubuk: port seçimi, bağlan/kes, bağlantı durumu, firmware sürümü."""
from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QComboBox, QFrame, QHBoxLayout, QPushButton

from link import LinkState, list_ports
from .common import Lamp, label

STATE_LEVEL = {
    LinkState.DISCONNECTED: "off",
    LinkState.CONNECTING: "info",
    LinkState.CONNECTED: "ok",
    LinkState.STALE: "warn",
    LinkState.RECONNECTING: "alarm",
}


class TopBar(QFrame):
    connect_requested = Signal(str)
    disconnect_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("topbar")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(16, 10, 16, 10)
        lay.setSpacing(10)

        lay.addWidget(label("MOTOR TEST İSTASYONU", "appTitle"))
        lay.addSpacing(18)

        lay.addWidget(label("Port", "hint"))
        self.port = QComboBox()
        self.port.setMinimumWidth(230)
        lay.addWidget(self.port)
        self.refresh = QPushButton("↻")
        self.refresh.setObjectName("iconButton")
        self.refresh.clicked.connect(self.refresh_ports)
        lay.addWidget(self.refresh)
        self.connect_btn = QPushButton("Bağlan")
        self.connect_btn.setObjectName("primary")
        self.connect_btn.setMinimumWidth(96)
        self.connect_btn.clicked.connect(self._on_connect)
        lay.addWidget(self.connect_btn)

        lay.addSpacing(14)
        self.status = Lamp("Bağlı değil")
        self.status.set("off")
        lay.addWidget(self.status)
        lay.addStretch(1)

        self.rate = label("— paket/s", "mono")
        lay.addWidget(self.rate)
        lay.addSpacing(14)
        self.fw = label("Firmware: —", "mono")
        lay.addWidget(self.fw)
        self._connected = False
        self.refresh_ports()

    def refresh_ports(self, select: str = None):
        cur = select or self.port.currentData()
        self.port.clear()
        for dev, desc in list_ports():
            text = dev if dev == desc else f"{dev}  –  {desc}"
            self.port.addItem(text, dev)
        if cur:
            i = self.port.findData(cur)
            if i >= 0:
                self.port.setCurrentIndex(i)

    def _on_connect(self):
        if self._connected:
            self.disconnect_requested.emit()
        else:
            dev = self.port.currentData()
            if dev:
                self.connect_requested.emit(dev)

    def set_state(self, st: LinkState, msg: str = ""):
        self._connected = st != LinkState.DISCONNECTED
        self.connect_btn.setText("Kes" if self._connected else "Bağlan")
        self.connect_btn.setObjectName("" if self._connected else "primary")
        self.connect_btn.style().unpolish(self.connect_btn)
        self.connect_btn.style().polish(self.connect_btn)
        self.port.setEnabled(not self._connected)
        self.refresh.setEnabled(not self._connected)
        self.status.set(STATE_LEVEL[st], st.value)
        if st == LinkState.DISCONNECTED:
            self.rate.setText("— paket/s")

    def set_firmware(self, text: str):
        self.fw.setText(f"Firmware: {text}" if text else "Firmware: —")
