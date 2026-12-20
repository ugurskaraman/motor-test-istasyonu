"""Port listesi: Windows'ta SERIALCOMM kayıt anahtarındaki portlar (com0com).

winreg yalnızca Windows'ta var; burada sahte bir winreg modülüyle denenir.
"""
import sys
import types

import link


def _fake_winreg(values, fail=False):
    m = types.ModuleType("winreg")
    m.HKEY_LOCAL_MACHINE = object()

    class _Key:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    def open_key(root, path):
        if fail:
            raise OSError("anahtar yok")
        assert path == r"HARDWARE\DEVICEMAP\SERIALCOMM"
        return _Key()

    def enum_value(key, i):
        if i >= len(values):
            raise OSError("son")
        return values[i]

    m.OpenKey = open_key
    m.EnumValue = enum_value
    return m


def test_registry_ports_added_when_missing(monkeypatch):
    monkeypatch.setitem(sys.modules, "winreg", _fake_winreg([
        (r"\Device\com0com10", "COM1", 1),
        (r"\Device\com0com20", "COM2", 1),
        (r"\Device\Serial0", "COM3", 1),
    ]))
    monkeypatch.setattr(link.sys, "platform", "win32")
    ports = link.list_ports()
    assert ports[0][0] == link.SIM_PORT
    devs = [d for d, _ in ports]
    for com in ("COM1", "COM2", "COM3"):
        assert devs.count(com) == 1
    assert dict(ports)["COM1"] == "Sanal seri port"


def test_registry_error_is_silent(monkeypatch):
    monkeypatch.setitem(sys.modules, "winreg", _fake_winreg([], fail=True))
    monkeypatch.setattr(link.sys, "platform", "win32")
    assert link._windows_registry_ports(set()) == []


def test_registry_skips_known(monkeypatch):
    monkeypatch.setitem(sys.modules, "winreg", _fake_winreg([
        (r"\Device\Serial0", "COM3", 1),
        (r"\Device\com0com10", "COM1", 1),
    ]))
    assert link._windows_registry_ports({"COM3"}) == [("COM1", "Sanal seri port")]
