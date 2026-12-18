"""`_arrive` 在"不可能到位"时提前中止的离线回归 (issue #60, FakeTransport)。

覆盖两种收场:

* 运动途中失能 —— 臂不可能再继续到位, 不应再等满 `move_timeout`;
* 臂已静止但残差仍在 `q_tol` 之外 (软限位端点/物理阻挡) —— 同样不应等满预算。

两种都必须抛 `MotionStalledError` (`MotionTimeoutError` 的子类, 既有调用方仍能
按超时处理), 并立即释放 `_motion_serial`, 让下一条 `movej`/`stop_jog` 能开始。
"""
from __future__ import annotations

import threading
import time

import pytest

from litearm import _protocol as P
from litearm import Arm, MotionStalledError, MotionTimeoutError
from litearm.testing import FakeTransport


def _connected_arm(**kwargs):
    transport = FakeTransport()
    arm = Arm(transport_factory=lambda _port: transport, move_timeout=5.0,
              **kwargs)
    arm.connect("fake")
    arm.enable()
    return arm, transport


def _feed_movej(transport, frames):
    """拦截 `CMD_MOVE_J`, 回 ACK, 然后按 `frames` 里的节奏推状态帧。

    `frames` 是一个 `(delay_s, q)` 序列; `q` 为 None 表示"继续用当前 q"。
    返回 (restore, stop_event, feeder)。
    """
    real_write = transport.write_frame
    stop = threading.Event()
    feeder_ref = []

    def feed():
        try:
            for delay, q in frames:
                if stop.wait(delay):
                    return
                if q is not None:
                    transport.q = list(q)
                transport._push(transport._status_frame(
                    transport.q, dq=[0.0] * transport.n))
        except Exception:  # noqa: BLE001 - 桩在读线程退出后可能写失败
            pass

    def write(cmd, payload=b""):
        if cmd != P.CMD_MOVE_J:
            return real_write(cmd, payload)
        transport.tx_log.append((cmd, bytes(payload)))
        transport.tx_stamps.append(time.monotonic())
        transport._push(P.pack_frame(P.RSP_ACK, bytes([cmd])))
        th = threading.Thread(target=feed, daemon=True)
        feeder_ref.append(th)
        th.start()

    transport.write_frame = write

    def restore():
        stop.set()
        transport.write_frame = real_write
        for th in feeder_ref:
            th.join(1.0)

    return restore, stop


def test_disabled_mid_move_aborts_before_the_budget():
    """失能后立即中止, 而不是等满 5s 的 move_timeout。"""
    arm, transport = _connected_arm()
    n = transport.n
    target = [1.0] * n
    # 先推几拍"停在起点"(使能还在), 再把桩的使能位打掉。
    frames = [(0.01, None)] * 8
    restore, _ = _feed_movej(transport, frames)
    real_status = transport._status_frame

    def status_after_disable(q, dq=None):
        transport.enabled = False
        return real_status(q, dq=dq)

    transport._status_frame = status_after_disable
    try:
        t0 = time.monotonic()
        with pytest.raises(MotionStalledError) as caught:
            arm.movej(target, speed=0.5)
        elapsed = time.monotonic() - t0
    finally:
        transport._status_frame = real_status
        restore()
    assert caught.value.reason == "disabled"
    assert isinstance(caught.value, MotionTimeoutError)
    assert elapsed < 1.0, f"失能后仍等了 {elapsed:.2f}s"
    # 锁必须已经释放, 否则下一条运动会被挡在 5s 预算后面。
    assert arm._motion_serial.acquire(timeout=0.1)
    arm._motion_serial.release()
    arm.close()


def test_stationary_outside_tolerance_aborts_before_the_budget():
    """臂停在限位外 (残差 > q_tol) 时按停滞提前中止, 并报出轴与残差。"""
    arm, transport = _connected_arm()
    arm.stall_grace = 0.02
    arm.stall_window = 0.05
    arm.stall_eps = 1e-4
    n = transport.n
    target = [1.0] * n
    plateau = [0.9] * n
    # 起点停 5 拍, 然后停在离目标 0.1 rad 处 ~0.3s (远小于 5s 预算)。
    frames = [(0.01, [0.0] * n)] * 5 + [(0.002, plateau)] * 150
    restore, _ = _feed_movej(transport, frames)
    try:
        t0 = time.monotonic()
        with pytest.raises(MotionStalledError) as caught:
            arm.movej(target, speed=0.5)
        elapsed = time.monotonic() - t0
    finally:
        restore()
    assert caught.value.reason == "stalled"
    assert caught.value.axis == 0
    assert caught.value.residual == pytest.approx(0.1, abs=1e-6)
    assert elapsed < 1.0, f"停滞判定用了 {elapsed:.2f}s"
    assert arm._motion_serial.acquire(timeout=0.1)
    arm._motion_serial.release()
    arm.close()


def test_normal_move_still_arrives_without_a_stall_error():
    """正常到位不能被停滞判据误伤。"""
    arm, transport = _connected_arm()
    target = [0.1] * transport.n
    state = arm.movej(target, speed=0.5)
    assert state is not None
    assert all(abs(state.q[i] - target[i]) < arm.q_tol
               for i in range(transport.n))
    arm.close()
