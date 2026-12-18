"""Firmware 1.14.4 sync: KIN_BENCH 3-frame reply, status rate tracking, error text."""
from __future__ import annotations

import litearm as pa
from litearm import _protocol as P
from litearm import errors as E
from litearm.testing import FakeTransport


def test_kin_bench_reads_third_links_frame(offline_arm):
    res = offline_arm.diag.kin_bench(timeout=1.0).value
    assert res.reg_requests == 41
    assert res.reg_replies == 39
    assert res.reg_rx_rejected == 2
    assert res.reg_save_aa == 3
    assert res.cmode_unseen == 1
    assert res.rx_status_counts == (101, 102, 103, 104, 105, 106, 107)


def test_kin_bench_old_two_frame_firmware_still_works(offline_arm, monkeypatch):
    from litearm import diagnostics as D
    monkeypatch.setattr(D, "_KIN_BENCH_MORE_S", 0.05)
    t = offline_arm._tr
    t.kin_bench_text = t.kin_bench_text.split("LINKS")[0]
    res = offline_arm.diag.kin_bench(timeout=1.0).value
    assert res.crc_errors == 3
    assert res.rx_status_counts == (0,) * 7


def test_status_rate_tracked_from_connect_and_writes():
    t = FakeTransport()
    t.ff_scalar[(34, 0)] = 300.0
    arm = pa.Arm(transport_factory=lambda _p: t, move_timeout=1.0).connect("fake")
    try:
        assert arm._status_hz == 300.0
        arm.set_ff_scalar(34, 0, 100.0)
        assert arm._status_hz == 100.0
        arm.set_ff_scalar(34, 0, 300.0)
        assert arm._status_hz == 300.0
        arm.params.reset_factory()
        assert arm._status_hz == 100.0
    finally:
        arm.close()


def test_describe_per_command_semantics():
    t = E.describe(0x0C, 0x05, "zh-CN")
    assert "标零失败" in t.title and "稍后重试" not in t.title
    assert "不要自动重试" in t.action

    t = E.describe(0x10, 0x03, "zh-CN")
    assert "可重试" in t.title and "未使能" not in t.title

    t = E.describe(0x23, 0x03, "zh-CN")
    assert "新限位" in t.title and "先使能" not in t.action

    t = E.describe(0x3F, 0x02, "zh-CN")
    assert "聚合档" in t.title and "license" in t.action

    t = E.describe(0x25, 0x04, "zh-CN")
    assert "须先失能" in t.title and "disable" in t.action

    t = E.describe(0x25, 0x03, "zh-CN")
    assert "异步保存失败" in t.title and "先使能" not in t.action

    t = E.describe(0x10, 0x06, "zh-CN")
    assert "EMERGENCY" in t.title and "掉线" not in t.title

    t = E.describe(0x02, 0x03, "zh-CN")
    assert "0.35" in t.title

    assert E.describe(0x0D, 0x02, "zh-CN").title.startswith("SET_JOINT_MOTION:")
    assert E.describe(0x0E, 0x02, "zh-CN").title.startswith("GET_JOINT_MOTION:")
    assert E.describe(0x51, 0x00, "zh-CN").title.startswith("GET_FAULT:")
    assert E.describe(0x51, 0x00, "zh-CN").action


def test_every_error_code_covers_all_cmd_names_and_actions():
    names = [n for n in dir(P) if n.startswith("CMD_")]
    for n in names:
        cmd = getattr(P, n)
        assert cmd in E.CMD_NAMES, n
        assert cmd in P.COMMAND_COVERAGE, n
    for code in E._CODE_TEXT["zh-CN"]:
        assert code in E._CMD_ACTION["zh-CN"]
    assert set(E._CODE_TEXT["zh-CN"]) == set(E._CODE_TEXT["en-US"])
    assert set(E._CODE_TEXT["zh-CN"]) == set(E.ERR_CODE_TEXT)
