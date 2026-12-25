"""USB interface number detection: sysfs (Linux), registry/location (Windows)."""
from __future__ import annotations

import sys
from types import ModuleType, SimpleNamespace

import pytest

import litearm
from litearm import usb_interface_number
from litearm import transport as tr
from litearm.transport import (
    _iface_from_hwid,
    _iface_from_location,
    _iface_from_sysfs,
    _windows_port_interfaces,
)


class _FakeKey:
    def __init__(self, data):
        self.data = data


class _FakeWinreg(ModuleType):
    HKEY_LOCAL_MACHINE = object()

    def __init__(self, tree):
        super().__init__("winreg")
        self.tree = tree

    def OpenKey(self, key, sub):
        data = self.tree if key is self.HKEY_LOCAL_MACHINE else key.data
        try:
            for part in sub.split("\\"):
                data = data[part]
        except KeyError as exc:
            raise FileNotFoundError(sub) from exc
        return _FakeKey(data)

    def EnumKey(self, key, i):
        names = list(key.data.keys())
        if i >= len(names):
            raise OSError("no more values")
        return names[i]

    def QueryValueEx(self, key, name):
        if name not in key.data:
            raise FileNotFoundError(name)
        return key.data[name], 1

    def CloseKey(self, key):
        pass


def _install_fake_winreg(monkeypatch, usb_tree):
    monkeypatch.setitem(sys.modules, "winreg", _FakeWinreg({
        "SYSTEM": {"CurrentControlSet": {"Enum": {"USB": usb_tree}}},
    }))


def _make_sysfs_tty(root, tty_name, content):
    dev = root / tty_name / "device"
    dev.mkdir(parents=True)
    if content is not None:
        (dev / "bInterfaceNumber").write_bytes(content)
    return dev


class TestSysfs:
    def test_reads_hex_interface_number(self, tmp_path):
        _make_sysfs_tty(tmp_path, "ttyACM0", b"01\n")
        _make_sysfs_tty(tmp_path, "ttyACM1", b"03")
        assert _iface_from_sysfs("/dev/ttyACM0", root=str(tmp_path)) == 1
        assert _iface_from_sysfs("/dev/ttyACM1", root=str(tmp_path)) == 3

    def test_accepts_bare_tty_name_and_dev_alias(self, tmp_path):
        _make_sysfs_tty(tmp_path, "ttyACM0", b"01\n")
        assert _iface_from_sysfs("ttyACM0", root=str(tmp_path)) == 1
        assert _iface_from_sysfs("/dev/ttyACM0", root=str(tmp_path)) == 1

    def test_missing_or_invalid_content_returns_none(self, tmp_path):
        assert _iface_from_sysfs("/dev/ttyACM9", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM0", None)
        assert _iface_from_sysfs("/dev/ttyACM0", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM1", b"zz\n")
        assert _iface_from_sysfs("/dev/ttyACM1", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM2", b"\n")
        assert _iface_from_sysfs("/dev/ttyACM2", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM3", b"\xff\xfe\n")
        assert _iface_from_sysfs("/dev/ttyACM3", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM4", b"100\n")
        assert _iface_from_sysfs("/dev/ttyACM4", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM5", b"0x01\n")
        assert _iface_from_sysfs("/dev/ttyACM5", root=str(tmp_path)) is None
        _make_sysfs_tty(tmp_path, "ttyACM6", b"+1\n")
        assert _iface_from_sysfs("/dev/ttyACM6", root=str(tmp_path)) is None

    def test_follows_device_symlink(self, tmp_path):
        # Real sysfs: /sys/class/tty/ttyACM0/device is a symlink to the USB
        # interface directory (e.g. .../1-4:1.3) which holds bInterfaceNumber.
        iface_dir = tmp_path / "usb" / "1-4:1.3"
        iface_dir.mkdir(parents=True)
        (iface_dir / "bInterfaceNumber").write_bytes(b"03\n")
        tty_dir = tmp_path / "ttyACM0"
        tty_dir.mkdir()
        (tty_dir / "device").symlink_to(iface_dir, target_is_directory=True)
        assert _iface_from_sysfs("/dev/ttyACM0", root=str(tmp_path)) == 3

    def test_resolves_symlink_alias(self, tmp_path):
        # /dev/serial/by-id/... and udev aliases are symlinks to the real tty node.
        _make_sysfs_tty(tmp_path, "ttyACM0", b"01\n")
        dev = tmp_path / "dev"
        dev.mkdir()
        alias = dev / "litearm-arm"
        alias.symlink_to(dev / "ttyACM0")
        assert _iface_from_sysfs(str(alias), root=str(tmp_path)) == 1

    def test_bad_paths_return_none(self, tmp_path, monkeypatch):
        assert _iface_from_sysfs("/dev/ttyACM0\x00", root=str(tmp_path)) is None
        assert _iface_from_sysfs("..", root=str(tmp_path)) is None
        assert _iface_from_sysfs("/dev/../../etc/passwd", root=str(tmp_path)) is None

        def bad_realpath(_path):
            raise OSError("realpath failed")
        monkeypatch.setattr(tr.os.path, "realpath", bad_realpath)
        assert _iface_from_sysfs("/dev/ttyACM0", root=str(tmp_path)) is None

    def test_realpath_value_error_returns_none(self, tmp_path, monkeypatch):
        def bad_realpath(_path):
            raise ValueError("embedded null byte")
        monkeypatch.setattr(tr.os.path, "realpath", bad_realpath)
        assert _iface_from_sysfs("/dev/ttyACM0", root=str(tmp_path)) is None


class TestLocation:
    @pytest.mark.parametrize("loc, expected", [
        ("1-4:x.1", 1),
        ("1-4:x.3", 3),
        ("1-4:x.0", 0),
        ("1-4:x.255", 255),
        # pyserial parses int(MI_xx) base-10 (MI_10 -> 10); for MI_01/MI_03
        # (1/3) that matches the interface number on current hardware.
        ("0-1.2:x.10", 10),
    ])
    def test_valid(self, loc, expected):
        assert _iface_from_location(loc) == expected

    @pytest.mark.parametrize("loc", ["1-4:x.256", "1-4:x.999999999999999999999"])
    def test_out_of_range_returns_none(self, loc):
        assert _iface_from_location(loc) is None


class TestHwid:
    @pytest.mark.parametrize("hwid, expected", [
        (r"USB\VID_1D50&PID_606F&MI_01", 1),
        (r"USB\VID_1D50&PID_606F&MI_03\5&abc&0&3", 3),
        (r"USB\VID_1d50&PID_606f&mi_01", 1),
        ("MI_03 something", 3),
        ("USB\\VID_1D50&PID_606F&MI_01XYZ", None),
        ("SER=XMI_01", None),
        ("SER=MI_01X", None),
        ("", None),
        (None, None),
        (123, None),
    ])
    def test_parse(self, hwid, expected):
        assert _iface_from_hwid(hwid) == expected

    @pytest.mark.parametrize("loc", [
        None, "", "garbage", "1-4", "1-4:x.", "1-4:x.abc", "1-4:x.300",
        "x.1", "1-4:y.1",
    ])
    def test_invalid_returns_none(self, loc):
        assert _iface_from_location(loc) is None


class TestWindows:
    @pytest.fixture
    def win(self, monkeypatch):
        monkeypatch.setattr(sys, "platform", "win32")

    def test_registry_mapping_by_device(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces",
                            lambda: {"COM5": 1, "COM6": 3})
        assert usb_interface_number(SimpleNamespace(device="COM6", location=None)) == 3
        assert usb_interface_number(SimpleNamespace(device="com6", location=None)) == 3
        assert usb_interface_number(SimpleNamespace(device="\\\\.\\COM6", location=None)) == 3
        assert usb_interface_number("COM5") == 1
        assert usb_interface_number("\\\\.\\com5") == 1

    def test_location_fallback_when_only_location(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces",
                            lambda: {"COM5": 1, "COM6": 3})
        assert usb_interface_number(SimpleNamespace(location="1-4:x.1")) == 1

    def test_location_fallback_when_port_not_in_registry(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces",
                            lambda: {"COM5": 1, "COM6": 3})
        p = SimpleNamespace(device="COM7", location="1-4:x.1")
        assert usb_interface_number(p) == 1

    def test_registry_wins_over_location_on_conflict(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces",
                            lambda: {"COM5": 1, "COM6": 3})
        p = SimpleNamespace(device="COM6", location="1-4:x.1")
        assert usb_interface_number(p) == 3

    def test_registry_failure_falls_back_to_location(self, win, monkeypatch):
        def boom():
            raise OSError("access denied")
        monkeypatch.setattr(tr, "_windows_port_interfaces", boom)
        p = SimpleNamespace(device="COM6", location="1-4:x.3")
        assert usb_interface_number(p) == 3

    def test_registry_mapping_empty_falls_back_to_location(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces", lambda: {})
        p = SimpleNamespace(device="COM6", location="1-4:x.1")
        assert usb_interface_number(p) == 1

    def test_unclassifiable_returns_none(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces", lambda: {})
        assert usb_interface_number(SimpleNamespace(device="COM6", location=None)) is None

    def test_registry_reader_traverses_interface_keys(self, win, monkeypatch):
        _install_fake_winreg(monkeypatch, {
            "VID_1D50&PID_606F&MI_01": {
                "5&abc&0&1": {"Device Parameters": {"PortName": "COM5"}},
            },
            "VID_1D50&PID_606F&MI_03": {
                "5&def&0&3": {"Device Parameters": {"PortName": "com6"}},
                "5&stale&0&0": {"Device Parameters": {}},
            },
            "VID_1234&PID_5678&MI_01": {
                "5&other&0&1": {"Device Parameters": {"PortName": "COM9"}},
            },
        })
        assert _windows_port_interfaces() == {"COM5": 1, "COM6": 3}

    @pytest.mark.parametrize("mi_order", [
        ("MI_01", "MI_03"),
        ("MI_03", "MI_01"),
    ])
    def test_registry_conflicting_com_is_dropped(self, win, monkeypatch, mi_order):
        entries = {
            "MI_01": {
                "5&abc&0&1": {"Device Parameters": {"PortName": "COM5"}},
                "5&keep&0&1": {"Device Parameters": {"PortName": "COM6"}},
            },
            "MI_03": {
                "5&ghost&0&3": {"Device Parameters": {"PortName": "COM5"}},
            },
        }
        usb_tree = {f"VID_1D50&PID_606F&{tag}": entries[tag] for tag in mi_order}
        _install_fake_winreg(monkeypatch, usb_tree)
        assert _windows_port_interfaces() == {"COM6": 1}

    def test_conflicting_com_falls_back_to_location(self, win, monkeypatch):
        entries = {
            "VID_1D50&PID_606F&MI_01": {
                "5&abc&0&1": {"Device Parameters": {"PortName": "COM5"}},
            },
            "VID_1D50&PID_606F&MI_03": {
                "5&ghost&0&3": {"Device Parameters": {"PortName": "COM5"}},
            },
        }
        _install_fake_winreg(monkeypatch, entries)
        p = SimpleNamespace(device="COM5", location="1-4:x.3")
        assert usb_interface_number(p) == 3

    def test_registry_duplicate_same_interface_kept(self, win, monkeypatch):
        _install_fake_winreg(monkeypatch, {
            "VID_1D50&PID_606F&MI_01": {
                "5&a&0&1": {"Device Parameters": {"PortName": "COM5"}},
                "5&b&0&1": {"Device Parameters": {"PortName": "com5"}},
            },
        })
        assert _windows_port_interfaces() == {"COM5": 1}

    def test_windows_map_injection_avoids_registry_read(self, win, monkeypatch):
        def boom():
            raise AssertionError("registry must not be read")
        monkeypatch.setattr(tr, "_windows_port_interfaces", boom)
        p = SimpleNamespace(device="COM6", location=None)
        assert usb_interface_number(p, windows_map={"COM6": 3}) == 3
        assert usb_interface_number(p, windows_map={}) is None

    def test_location_then_hwid_fallback_priority(self, win, monkeypatch):
        monkeypatch.setattr(tr, "_windows_port_interfaces", lambda: {})
        p = SimpleNamespace(device="COM7", location="1-4:x.3",
                            hwid=r"USB\VID_1D50&PID_606F&MI_01")
        assert usb_interface_number(p) == 3
        p2 = SimpleNamespace(device="COM7", location=None,
                             hwid=r"USB\VID_1D50&PID_606F&MI_01")
        assert usb_interface_number(p2) == 1
        p3 = SimpleNamespace(device="COM7", location="1-4:x.300",
                             hwid=r"USB\VID_1D50&PID_606F&MI_01")
        assert usb_interface_number(p3) == 1

    def test_registry_reader_unreadable_returns_empty(self, win, monkeypatch):
        class _DeniedWinreg(ModuleType):
            HKEY_LOCAL_MACHINE = object()

            def __init__(self):
                super().__init__("winreg")

            def OpenKey(self, key, sub):
                raise PermissionError("denied")

        monkeypatch.setitem(sys.modules, "winreg", _DeniedWinreg())
        assert _windows_port_interfaces() == {}


class TestPlatformDispatch:
    def test_linux_uses_sysfs_ignores_location(self, monkeypatch):
        monkeypatch.setattr(sys, "platform", "linux")
        calls = []

        def fake_sysfs(device, root="/sys/class/tty"):
            calls.append((device, root))
            return 1

        monkeypatch.setattr(tr, "_iface_from_sysfs", fake_sysfs)
        p = SimpleNamespace(device="/dev/ttyACM0", location="1-4:x.3")
        assert usb_interface_number(p) == 1
        assert calls == [("/dev/ttyACM0", "/sys/class/tty")]
        assert usb_interface_number("/dev/ttyACM0") == 1
        assert calls[-1] == ("/dev/ttyACM0", "/sys/class/tty")

    def test_linux_without_device_returns_none(self, monkeypatch):
        monkeypatch.setattr(sys, "platform", "linux")
        monkeypatch.setattr(tr, "_iface_from_sysfs", lambda *a, **k: 1)
        assert usb_interface_number(SimpleNamespace(location="1-4:x.1")) is None
        assert usb_interface_number(SimpleNamespace(device=123, location="1-4:x.1")) is None

    def test_bad_port_attribute_returns_none(self, monkeypatch):
        class _BadPort:
            @property
            def device(self):
                raise RuntimeError("property blew up")

        monkeypatch.setattr(sys, "platform", "linux")
        assert usb_interface_number(_BadPort()) is None

    def test_non_linux_non_windows_returns_none(self, monkeypatch):
        monkeypatch.setattr(sys, "platform", "darwin")
        p = SimpleNamespace(device="/dev/cu.usbmodem1", location="1-4:x.1")
        assert usb_interface_number(p) is None
        assert usb_interface_number("/dev/cu.usbmodem1") is None

    def test_registry_reader_empty_off_windows(self, monkeypatch):
        monkeypatch.setattr(sys, "platform", "linux")
        assert _windows_port_interfaces() == {}


def test_exported_from_package():
    assert litearm.usb_interface_number is usb_interface_number
    assert "usb_interface_number" in litearm.__all__
