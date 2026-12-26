"""find_cdc_port(): auto-select the arm CDC interface (interface 1) only."""
from __future__ import annotations

import sys
from types import ModuleType, SimpleNamespace

import pytest

from litearm import Arm, TransportError, find_cdc_port
from litearm import transport as tr

_VID = 0x1D50
_PID = 0x606F


@pytest.fixture
def fake_list_ports(monkeypatch):
    """Install a fake `serial.tools.list_ports` (no pyserial dependency)."""
    serial = ModuleType("serial")
    tools = ModuleType("serial.tools")
    list_ports = ModuleType("serial.tools.list_ports")
    list_ports.comports = lambda: []
    tools.list_ports = list_ports
    serial.tools = tools
    monkeypatch.setitem(sys.modules, "serial", serial)
    monkeypatch.setitem(sys.modules, "serial.tools", tools)
    monkeypatch.setitem(sys.modules, "serial.tools.list_ports", list_ports)
    return list_ports


def _port(device, vid=_VID, pid=_PID):
    return SimpleNamespace(device=device, vid=vid, pid=pid)


def _patch_ports(monkeypatch, list_ports, ports):
    monkeypatch.setattr(list_ports, "comports", lambda: list(ports))


def _patch_ifaces(monkeypatch, mapping):
    monkeypatch.setattr(tr, "usb_interface_number",
                        lambda p, **kwargs: mapping.get(p.device))


class TestFindCdcPort:
    def test_two_onboard_ports_returns_arm_interface_1(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1, "/dev/ttyACM1": 3})
        assert find_cdc_port() == "/dev/ttyACM0"

    def test_arm_port_found_regardless_of_enumeration_order(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 3, "/dev/ttyACM1": 1})
        assert find_cdc_port() == "/dev/ttyACM1"

    def test_single_arm_port_returns_it(self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [_port("/dev/ttyACM0")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1})
        assert find_cdc_port() == "/dev/ttyACM0"

    def test_only_gripper_port_returns_none(self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [_port("/dev/ttyACM0")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 3})
        assert find_cdc_port() is None

    def test_single_unknown_candidate_falls_back_to_it(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [_port("/dev/ttyACM0")])
        _patch_ifaces(monkeypatch, {})
        assert find_cdc_port() == "/dev/ttyACM0"

    def test_two_unknown_candidates_returns_none(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {})
        assert find_cdc_port() is None

    def test_two_arm_interfaces_two_boards_returns_none(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1, "/dev/ttyACM1": 1})
        assert find_cdc_port() is None

    def test_mixed_known_arm_and_unknown_returns_none(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1})
        assert find_cdc_port() is None

    def test_mixed_known_gripper_and_unknown_returns_none(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 3})
        assert find_cdc_port() is None

    def test_known_non_arm_interface_returns_none(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [_port("/dev/ttyACM0")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 0})
        assert find_cdc_port() is None

    def test_no_candidates_returns_none(self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [])
        assert find_cdc_port() is None

    @pytest.mark.parametrize("port", [
        _port("/dev/ttyUSB0", vid=0x1366, pid=0x0101),   # J-Link
        _port("/dev/ttyUSB0", vid=0x1234, pid=_PID),     # wrong VID
        _port("/dev/ttyUSB0", vid=_VID, pid=0x1234),     # wrong PID
        SimpleNamespace(device="/dev/ttyUSB0", vid=None, pid=None),
    ])
    def test_non_board_vid_pid_never_returned(
            self, monkeypatch, fake_list_ports, port):
        _patch_ports(monkeypatch, fake_list_ports, [port])
        _patch_ifaces(monkeypatch, {"/dev/ttyUSB0": 1})
        assert find_cdc_port() is None

    def test_non_board_port_ignored_when_board_present(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [
            _port("/dev/ttyUSB0", vid=0x1366, pid=0x0101),
            _port("/dev/ttyACM0"),
            _port("/dev/ttyACM1"),
        ])
        _patch_ifaces(monkeypatch, {
            "/dev/ttyUSB0": 1,
            "/dev/ttyACM0": 3,
            "/dev/ttyACM1": 1,
        })
        assert find_cdc_port() == "/dev/ttyACM1"

    def test_comports_exception_returns_none(
            self, monkeypatch, fake_list_ports):
        def boom():
            raise OSError("enumeration failed")
        monkeypatch.setattr(fake_list_ports, "comports", boom)
        assert find_cdc_port() is None

    def test_missing_pyserial_returns_none(self, monkeypatch):
        monkeypatch.setitem(sys.modules, "serial", None)
        monkeypatch.setitem(sys.modules, "serial.tools", None)
        monkeypatch.setitem(sys.modules, "serial.tools.list_ports", None)
        assert find_cdc_port() is None

    def test_unusable_comports_result_returns_none(
            self, monkeypatch, fake_list_ports):
        monkeypatch.setattr(fake_list_ports, "comports", lambda: None)
        assert find_cdc_port() is None

    def test_bad_port_attributes_are_skipped(
            self, monkeypatch, fake_list_ports):
        class _BadPort:
            @property
            def vid(self):
                raise RuntimeError("vid blew up")

        class _BadDevicePort:
            device = object()
            vid, pid = _VID, _PID

        _patch_ports(monkeypatch, fake_list_ports, [
            _BadPort(), _BadDevicePort(), _port("/dev/ttyACM0"),
        ])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1})
        assert find_cdc_port() == "/dev/ttyACM0"

    def test_empty_and_non_string_devices_are_filtered(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [
            _port(None), _port(""), _port(123), _port("/dev/ttyACM0"),
        ])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1})
        assert find_cdc_port() == "/dev/ttyACM0"

    def test_only_empty_device_candidates_is_no_board(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [
            _port(None), _port(""), _port(123),
        ])
        _patch_ifaces(monkeypatch, {})
        assert tr._find_cdc_port_with_reason() == (None, "no_board")

    def test_probe_exception_is_ambiguous(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])

        def boom(_p, **kwargs):
            raise RuntimeError("probe failed")
        monkeypatch.setattr(tr, "usb_interface_number", boom)
        assert tr._find_cdc_port_with_reason() == (None, "ambiguous")

    def test_windows_registry_mapping_read_once_per_find(
            self, monkeypatch, fake_list_ports):
        monkeypatch.setattr(sys, "platform", "win32")
        calls = []

        def fake_map():
            calls.append(1)
            return {"COM5": 1, "COM6": 3}
        monkeypatch.setattr(tr, "_windows_port_interfaces", fake_map)
        _patch_ports(monkeypatch, fake_list_ports, [
            _port("COM5"), _port("COM6"),
        ])
        assert find_cdc_port() == "COM5"
        assert len(calls) == 1


def test_find_cdc_port_exports():
    import litearm
    import litearm.arm as arm_mod
    assert litearm.find_cdc_port is tr.find_cdc_port
    assert "find_cdc_port" in litearm.__all__
    assert arm_mod.find_cdc_port is tr.find_cdc_port


def test_explicit_port_connect_does_not_call_discovery(monkeypatch):
    import litearm.arm as arm_mod
    from litearm.testing import FakeTransport

    def boom():
        raise AssertionError("discovery must not be called with explicit port")
    monkeypatch.setattr(arm_mod, "_find_cdc_port_with_reason", boom)
    seen = []
    arm = Arm(transport_factory=lambda p: seen.append(p) or FakeTransport())
    arm.connect("/dev/ttyACM7")
    try:
        assert seen == ["/dev/ttyACM7"]
    finally:
        arm.close()


def test_explicit_port_is_remembered_for_reconnect_and_reopen(monkeypatch):
    import litearm.arm as arm_mod
    from litearm.testing import FakeTransport

    def boom():
        raise AssertionError("discovery must not be called for explicit port")
    monkeypatch.setattr(arm_mod, "_find_cdc_port_with_reason", boom)
    seen = []
    arm = Arm(transport_factory=lambda p: seen.append(p) or FakeTransport())
    try:
        arm.connect("/dev/ttyACM7")
        arm.reconnect()
        arm.close()
        arm.connect()
        assert seen == ["/dev/ttyACM7", "/dev/ttyACM7", "/dev/ttyACM7"]
        assert arm._port == "/dev/ttyACM7"
    finally:
        arm.close()


def test_auto_discovered_port_is_rediscovered(monkeypatch):
    import litearm.arm as arm_mod
    from litearm.testing import FakeTransport

    discovered = iter(["/dev/ttyACM0", "/dev/ttyACM1"])
    monkeypatch.setattr(arm_mod, "_find_cdc_port_with_reason",
                        lambda: (next(discovered), "ok"))
    seen = []
    arm = Arm(transport_factory=lambda p: seen.append(p) or FakeTransport())
    try:
        arm.connect()
        assert arm._port is None
        arm.reconnect()
        assert seen == ["/dev/ttyACM0", "/dev/ttyACM1"]
        assert arm._port is None
    finally:
        arm.close()


class TestConnectDiscoveryError:
    def test_no_board_error_names_missing_device_and_port_override(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [])
        with pytest.raises(TransportError) as ei:
            Arm().connect()
        msg = str(ei.value)
        assert "未找到 STM32 CDC 设备" in msg
        assert "port=" in msg and "--port" in msg

    def test_ambiguous_multiple_boards_error_is_not_not_found(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports,
                     [_port("/dev/ttyACM0"), _port("/dev/ttyACM1")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 1, "/dev/ttyACM1": 1})
        with pytest.raises(TransportError) as ei:
            Arm().connect()
        msg = str(ei.value)
        assert "无法唯一定位臂口 (interface 1)" in msg
        assert "多块板" in msg
        assert "未找到" not in msg
        assert "port=" in msg and "--port" in msg

    def test_only_gripper_interface_is_reported_as_ambiguous(
            self, monkeypatch, fake_list_ports):
        _patch_ports(monkeypatch, fake_list_ports, [_port("/dev/ttyACM0")])
        _patch_ifaces(monkeypatch, {"/dev/ttyACM0": 3})
        with pytest.raises(TransportError) as ei:
            Arm().connect()
        msg = str(ei.value)
        assert "无法唯一定位臂口 (interface 1)" in msg
        assert "未找到" not in msg

    def test_pyserial_unavailable_reports_enumeration_failure(
            self, monkeypatch):
        monkeypatch.setitem(sys.modules, "serial", None)
        monkeypatch.setitem(sys.modules, "serial.tools", None)
        monkeypatch.setitem(sys.modules, "serial.tools.list_ports", None)
        with pytest.raises(TransportError) as ei:
            Arm().connect()
        msg = str(ei.value)
        assert "无法枚举串口" in msg
        assert "port=" in msg and "--port" in msg
