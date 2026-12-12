"""CMD 0x0C motor_zero 的离线契约 —— 掩码、失能门禁、本地校验、老固件。"""
try:
    import pytest
except ImportError:
    import unittest
    raise unittest.SkipTest("pytest is not installed")

from litearm import (Arm, CommandRejectedError, InvalidCommandError,
                     UnsupportedByFirmwareError)
from litearm import _protocol as P
from litearm.testing import FakeTransport


def _arm(fw: str = "Litearm1.14.0-7J"):
    t = FakeTransport(fw=fw)
    arm = Arm(transport_factory=lambda _p: t, move_timeout=2.0).connect("fake")
    return arm, t


def _sent(t):
    return [p for c, p in t.tx_log if c == P.CMD_MOTOR_ZERO]


def test_all_axes_sends_7f():
    arm, t = _arm()
    try:
        arm.motor_zero()
        assert _sent(t) == [b"\x7f"]
    finally:
        arm.close()


def test_subset_mask():
    arm, t = _arm()
    try:
        arm.motor_zero([0, 3])
        assert _sent(t) == [b"\x09"]
    finally:
        arm.close()


def test_requires_disabled():
    arm, t = _arm()
    try:
        arm.enable()
        with pytest.raises(CommandRejectedError) as ei:
            arm.motor_zero()
        assert ei.value.code == 0x04
        assert ei.value.cmd == P.CMD_MOTOR_ZERO
    finally:
        arm.close()


def test_invalid_axes_rejected_locally():
    arm, t = _arm()
    try:
        with pytest.raises(InvalidCommandError):
            arm.motor_zero([7])
        with pytest.raises(InvalidCommandError):
            arm.motor_zero([])
        assert _sent(t) == []
    finally:
        arm.close()


def test_non_integer_axes_rejected_locally():
    arm, t = _arm()
    try:
        for bad in ([2.9], [0.0], [True], ["1"]):
            with pytest.raises(InvalidCommandError):
                arm.motor_zero(bad)
        assert _sent(t) == []
    finally:
        arm.close()


def test_old_firmware_reports_unsupported():
    arm, t = _arm(fw="Litearm1.12.3-7J")
    t.unknown_cmds.add(P.CMD_MOTOR_ZERO)
    try:
        with pytest.raises(UnsupportedByFirmwareError) as ei:
            arm.motor_zero()
        assert ei.value.code == 0x00
    finally:
        arm.close()


def test_zero_outside_limits():
    arm, t = _arm()
    t.joint_params[0]["q_min"] = 0.1
    t.joint_params[0]["q_max"] = 0.2
    try:
        with pytest.raises(CommandRejectedError) as ei:
            arm.motor_zero([0])
        assert ei.value.code == 0x06
    finally:
        arm.close()
