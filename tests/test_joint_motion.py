"""0x0D/0x0E 逐关节运动限制的离线契约 —— 桩必须存值、回读一致、非法值原子拒绝。"""
try:
    import pytest
except ImportError:
    import unittest
    raise unittest.SkipTest("pytest is not installed")

import math

from litearm import Arm, CommandRejectedError
from litearm.testing import FakeTransport


def _arm():
    t = FakeTransport()
    arm = Arm(transport_factory=lambda _p: t, move_timeout=1.0).connect("fake")
    return arm, t


def test_set_get_restore_roundtrip():
    arm, _ = _arm()
    try:
        orig = arm.params.get_joint_motion(0).value
        arm.params.set_joint_motion(0, 1.0, 2.0, 100.0, 1000.0)
        got = arm.params.get_joint_motion(0).value
        assert got.idx == 0
        assert (got.speed_limit, got.vel_max, got.acc_max, got.jerk) == (
            1.0, 2.0, 100.0, 1000.0)

        arm.params.set_joint_motion(
            0, orig.speed_limit, orig.vel_max, orig.acc_max, orig.jerk)
        back = arm.params.get_joint_motion(0).value
        assert math.isclose(back.speed_limit, orig.speed_limit)
        assert math.isclose(back.vel_max, orig.vel_max)
        assert math.isclose(back.acc_max, orig.acc_max)
        assert math.isclose(back.jerk, orig.jerk)
    finally:
        arm.close()


def test_all_seven_axes_roundtrip():
    arm, _ = _arm()
    try:
        for i in range(arm.n):
            orig = arm.params.get_joint_motion(i).value
            new_speed = orig.speed_limit * 0.5
            arm.params.set_joint_motion(
                i, new_speed, orig.vel_max, orig.acc_max, orig.jerk)
            got = arm.params.get_joint_motion(i).value
            assert got.idx == i
            assert math.isclose(got.speed_limit, new_speed)

            arm.params.set_joint_motion(
                i, orig.speed_limit, orig.vel_max, orig.acc_max, orig.jerk)
            back = arm.params.get_joint_motion(i).value
            assert math.isclose(back.speed_limit, orig.speed_limit)
    finally:
        arm.close()


@pytest.mark.parametrize("vals", [
    (0.0, 2.0, 100.0, 1000.0),          # speed_limit 必须 > 0
    (2.1, 2.0, 100.0, 1000.0),          # speed_limit > vel_max
    (1.0, 6.3, 100.0, 1000.0),          # vel_max > J1 硬件上限 6.283
    (1.0, 2.0, 1000.1, 1000.0),         # acc_max > 1000
    (1.0, 2.0, 100.0, 10000.1),         # jerk > 10000
    (float("nan"), 2.0, 100.0, 1000.0),  # NaN
    (1.0, float("inf"), 100.0, 1000.0),  # Inf
])
def test_invalid_set_is_rejected_atomically(vals):
    arm, _ = _arm()
    try:
        orig = arm.params.get_joint_motion(0).value
        with pytest.raises(CommandRejectedError):
            arm.params.set_joint_motion(0, *vals)
        got = arm.params.get_joint_motion(0).value
        assert math.isclose(got.speed_limit, orig.speed_limit)
        assert math.isclose(got.vel_max, orig.vel_max)
        assert math.isclose(got.acc_max, orig.acc_max)
        assert math.isclose(got.jerk, orig.jerk)
    finally:
        arm.close()
