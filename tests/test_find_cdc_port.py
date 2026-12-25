"""find_cdc_port(): auto-select the arm CDC interface (interface 1) only."""
from __future__ import annotations

import sys
from types import ModuleType, SimpleNamespace

import pytest

from litearm import Arm, find_cdc_port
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
                        lambda p: mapping.get(p.device))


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


def test_explicit_port_connect_does_not_call_discovery(monkeypatch):
    import litearm.arm as arm_mod
    from litearm.testing import FakeTransport

    def boom():
        raise AssertionError("find_cdc_port must not be called with explicit port")
    monkeypatch.setattr(arm_mod, "find_cdc_port", boom)
    seen = []
    arm = Arm(transport_factory=lambda p: seen.append(p) or FakeTransport())
    arm.connect("/dev/ttyACM7")
    try:
        assert seen == ["/dev/ttyACM7"]
    finally:
        arm.close()
