"""Regression tests for the second independent 20-round audit."""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from litearm import Arm, _protocol as P
from litearm import errors as E
from litearm import transport as tr
from litearm.testing import FakeTransport


def test_all_overrides_are_title_action_tuples():
    for key, value in E._OVERRIDES.items():
        for loc in ("zh-CN", "en-US"):
            assert isinstance(value[loc], tuple) and len(value[loc]) == 2, (key, loc)


@pytest.mark.parametrize("cmd,code,words", [
    (0x25, 0x06, ("夹爪", "SLCAN", "can0", "C")),
    (0x25, 0x05, ("忙", "稍后重试")),
    (0x15, 0x06, ("夹爪", "SLCAN", "DFU")),
    (0x10, 0x09, ("motor caps", "0x1D")),
    (0x10, 0x0A, ("可重试", "RID")),
])
def test_audit_error_codes_are_actionable(cmd, code, words):
    d = E.describe(cmd, code, locale="zh-CN")
    text = d.title + " " + d.action
    for w in words:
        assert w in text, (cmd, code, w, text)
    en = E.describe(cmd, code, locale="en-US")
    assert en.title and en.action
    assert E.err_reason(cmd, code)


def test_0x25_06_no_longer_says_drop_hold_or_reset_only():
    for loc in ("zh-CN", "en-US"):
        d = E.describe(0x25, 0x06, locale=loc)
        blob = (d.title + " " + d.action).lower()
        assert "锁存" not in blob and "drop_hold" not in blob
        assert "can0" in blob and "slcan" in blob


def test_save_params_default_timeout_matches_firmware_window(monkeypatch):
    t = FakeTransport(fw="Litearm1.17.0-7J")
    arm = Arm(transport_factory=lambda _p: t, move_timeout=2.0).connect("fake")
    calls = []
    try:
        monkeypatch.setattr(arm, "_cmd",
                            lambda cmd, payload, name, timeout=0: calls.append((cmd, timeout)))
        arm.save_params()
        arm.save_params(timeout=4.5)
    finally:
        arm.close()
    assert calls == [(P.CMD_PARAM_SAVE, 6.0), (P.CMD_PARAM_SAVE, 4.5)]


def test_connect_uses_public_find_cdc_port_hook(monkeypatch):
    import litearm.arm as arm_mod
    seen = []
    monkeypatch.setattr(arm_mod, "find_cdc_port", lambda: "/dev/stub")
    arm = Arm(transport_factory=lambda p: seen.append(p) or FakeTransport())
    try:
        arm.connect()
        assert seen == ["/dev/stub"]
    finally:
        arm.close()


def test_auto_discovered_session_connect_same_path_stays_auto(monkeypatch):
    import litearm.arm as arm_mod
    ports = iter(["/dev/ttyACM0", "/dev/ttyACM1"])
    monkeypatch.setattr(arm_mod, "find_cdc_port", lambda: next(ports))
    seen = []

    def make(p):
        seen.append(p)
        t = FakeTransport()
        t.port = p
        return t

    arm = Arm(transport_factory=make)
    try:
        arm.connect()
        arm.connect("/dev/ttyACM0")      # idempotent no-op
        assert arm._port is None
        arm.reconnect()
        assert seen == ["/dev/ttyACM0", "/dev/ttyACM1"]
    finally:
        arm.close()


def test_usb_interface_number_windows_conflicting_map_returns_none(monkeypatch):
    monkeypatch.setattr(tr.sys, "platform", "win32")
    p = SimpleNamespace(device="COM5", location=None, hwid=None)
    assert tr.usb_interface_number(
        p, windows_map={"COM5": 1, "\\\\.\\COM5": 3}) is None
    assert tr.usb_interface_number(
        p, windows_map={"COM5": 1, "com5": 1}) == 1


def test_iface_from_location_rejects_huge_digits():
    assert tr._iface_from_location("1-4:x." + "9" * 5000) is None
    assert tr._iface_from_location("1-4:x.1") == 1
