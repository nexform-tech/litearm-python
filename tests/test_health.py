"""STM32 health snapshot (0x64 -> RSP_HEALTH 0x65) SDK tests."""
from __future__ import annotations

import struct
from types import SimpleNamespace

import litearm as pa
from litearm import _protocol as P
from litearm import state as ST


def _payload(**over):
    vals = dict(
        ver=2, rsv=0, uptime=123456, last=1000, mx=2000, ovr=3, budget=1600000,
        rxl0=11, rxl1=22, tx_f=33, urd=44, utd=55, ucrc=66,
        bad=77, unexp=88, ecr=0x1234, psr=0x56,
        e0=1, e1=2, e2=3, e3=4, e4=5,
        logs=17, logcap=2400, f_used=0xFFFFFFFF, f_tot=786432,
        r_used=0xFFFFFFFF, r_tot=327680,
        ik_last=111, ik_max=222, ik_avg=150,
    )
    vals.update(over)
    size = 106 if vals['ver'] == 1 else P.HEALTH_LEN
    b = bytearray(size)
    b[0] = vals['ver']
    b[1] = vals['rsv']
    for off, key in ((2, 'uptime'), (6, 'last'), (10, 'mx'), (14, 'ovr'),
                     (18, 'budget'), (22, 'rxl0'), (26, 'rxl1'), (30, 'tx_f'),
                     (34, 'urd'), (38, 'utd'), (42, 'ucrc'), (46, 'bad'),
                     (50, 'unexp'), (54, 'ecr'), (58, 'psr'),
                     (62, 'e0'), (66, 'e1'), (70, 'e2'), (74, 'e3'), (78, 'e4'),
                     (82, 'logs'), (86, 'logcap'), (90, 'f_used'),
                     (94, 'f_tot'), (98, 'r_used'), (102, 'r_tot'),
                     (106, 'ik_last'), (110, 'ik_max'), (114, 'ik_avg')):
        if off + 4 <= size:
            struct.pack_into('<I', b, off, vals[key])
    return bytes(b)


def _arm_with(payload):
    calls = []
    arm = pa.Arm.__new__(pa.Arm)
    arm._write_query = lambda cmd, pl=b"": calls.append((cmd, bytes(pl)))
    arm._require = lambda: SimpleNamespace(
        expect=lambda *a, **k: (None, payload))
    return arm, calls


def test_get_health_parses_all_fields():
    arm, calls = _arm_with(_payload())
    h = arm.get_health()
    assert calls == [(P.CMD_GET_HEALTH, b"")]
    assert h.version == 2 and h.uptime_ticks == 123456
    assert (h.loop_last_cyc, h.loop_max_cyc, h.loop_overrun_cnt) == (1000, 2000, 3)
    assert h.loop_budget_cyc == 1600000
    assert (h.can_rx_lost0, h.can_rx_lost1, h.can_tx_fail) == (11, 22, 33)
    assert (h.usb_reply_dropped, h.usb_tx_dropped, h.usb_crc_err) == (44, 55, 66)
    assert (h.can_rx_badlen, h.can_rx_unexpected) == (77, 88)
    assert (h.can_ecr, h.can_psr) == (0x1234, 0x56)
    assert h.can_err_events == [1, 2, 3, 4, 5]
    assert (h.log_capture_samples, h.log_capture_capacity) == (17, 2400)
    assert h.flash_used_bytes == 0xFFFFFFFF and h.flash_total_bytes == 786432
    assert h.ram_static_used_bytes == 0xFFFFFFFF and h.ram_total_bytes == 327680
    assert (h.ik_last_cyc, h.ik_max_cyc, h.ik_avg_cyc) == (111, 222, 150)


def test_get_health_v1_backward_compatible():
    arm, _ = _arm_with(_payload(ver=1))
    h = arm.get_health()
    assert h.version == 1 and h.uptime_ticks == 123456
    assert (h.ik_last_cyc, h.ik_max_cyc, h.ik_avg_cyc) == (0, 0, 0)


def test_get_health_rejects_short_or_bad_version():
    arm, _ = _arm_with(_payload()[:80])
    try:
        arm.get_health()
    except pa.TransportError:
        pass
    else:
        raise AssertionError("short RSP_HEALTH must raise")
    arm, _ = _arm_with(_payload(ver=3))
    try:
        arm.get_health()
    except pa.TransportError:
        pass
    else:
        raise AssertionError("unknown version must raise")


def test_health_dataclass_defaults():
    h = ST.HealthSnapshot()
    assert h.version == 0 and h.can_err_events == []
    assert h.flash_used_bytes == 0xFFFFFFFF
