"""ERR{0x25,0x06}: SLCAN owner blocks PARAM_SAVE (firmware 1.17.0+)."""
try:
    import pytest
except ImportError:
    import unittest
    raise unittest.SkipTest("pytest is not installed")

from litearm import Arm, CommandRejectedError
from litearm import _protocol as P
from litearm import errors as E
from litearm.testing import FakeTransport


def _arm():
    t = FakeTransport(fw="Litearm1.17.0-7J")
    arm = Arm(transport_factory=lambda _p: t, move_timeout=2.0).connect("fake")
    return arm, t


def test_save_params_rejected_while_slcan_open():
    arm, t = _arm()
    try:
        t.slcan_open = True
        with pytest.raises(CommandRejectedError) as ei:
            arm.save_params()
        assert ei.value.cmd == P.CMD_PARAM_SAVE
        assert ei.value.code == 0x06
    finally:
        arm.close()


def test_describe_0x25_0x06_is_actionable_and_not_drop_hold():
    zh = E.describe(P.CMD_PARAM_SAVE, 0x06, locale="zh-CN")
    assert "夹爪" in zh.title and "SLCAN" in zh.title and "can0" in zh.title
    assert "先关闭夹爪串口" in zh.action and "发 C" in zh.action
    assert "锁存" not in zh.title and "reset" not in zh.title.lower()
    en = E.describe(P.CMD_PARAM_SAVE, 0x06, locale="en-US")
    assert "gripper" in en.title.lower() and "SLCAN" in en.title
    assert "close the gripper serial port" in en.action.lower()
    assert "send c" in en.action.lower()
    assert "reset" not in en.title.lower() and "latched" not in en.title.lower()
    # err_reason uses the same registered text (no generic 0x06 fallback)
    reason = E.err_reason(P.CMD_PARAM_SAVE, 0x06)
    assert "SLCAN" in reason and "锁存" not in reason
