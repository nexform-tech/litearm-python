"""关节级运行时参数 —— 固件 `CMD_SET_JOINT_PARAM(0x22)` / `SET_JOINT_LIMITS(0x23)` /
`GET_JOINT_PARAM(0x24)` / `PARAM_RESET(0x36)` 的面向对象封装;
另含 `CMD_SET_JOINT_MOTION(0x0D)` / `CMD_GET_JOINT_MOTION(0x0E)`
(speed/vel/acc/jerk, **RAM-only**, 重启回固件默认)。

与 FF/动力学调参族 (留在 `Arm` 上) 的分工: 那一族是**前馈/控制律**参数
(0x26/0x27/0x28/0x31 + 读回 0x2B/0x2C); 本模块是**关节级** MIT 刚度/阻尼/力矩钳幅与
软限位。0x22/0x23 的改动可经 `Arm.save_params()` (0x25) 持久化; 0x0D/0x0E 的
四项**不在 flash 的可持久化子集里**, 重启回固件默认。
⚠ `save_params()` 是**不可逆的 flash 写**且须先失能, 调用前先读它的警告。

固件侧载荷与错误码见 `litearm-stm32/User/litearm/hal/usb_cmd.c` 的
`CMD_SET_JOINT_PARAM`/`CMD_SET_JOINT_LIMITS`/`CMD_GET_JOINT_PARAM`/`CMD_PARAM_RESET` 分支。
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import TYPE_CHECKING

from litearm import _protocol as P
from litearm.errors import InvalidCommandError, TransportError

if TYPE_CHECKING:                       # 避免与 arm 循环导入
    from litearm.arm import Arm, Msg

__all__ = ["JointParam", "JointMotion", "JointParams"]


@dataclass(frozen=True)
class JointParam:
    """固件 `RSP_JOINT_PARAM(0x49)` 的 21B 应答: idx + kp,kd,tau_max,q_min,q_max。"""

    idx: int
    kp: float
    kd: float
    tau_max: float
    q_min: float
    q_max: float

    @classmethod
    def decode(cls, payload: bytes) -> "JointParam":
        if len(payload) < 21:
            raise TransportError(f"RSP_JOINT_PARAM 帧短 ({len(payload)}B, 期望 21B)")
        idx = payload[0]
        kp, kd, tm, lo, hi = struct.unpack_from("<fffff", payload, 1)
        return cls(idx, kp, kd, tm, lo, hi)


@dataclass(frozen=True)
class JointMotion:
    """固件 `RSP_JOINT_MOTION(0x58)` 的 17B 应答: idx + speed/vel/acc/jerk。

    ⚠ 这四项是 **RAM-only** (2026-12-01 起; flash v13 的可持久化子集仍不含它们):
    重启回固件默认, 不会随 `save_params()` 持久化。需要长期值请改 `defaults.c`
    的逐关节表。
    """

    idx: int
    speed_limit: float
    vel_max: float
    acc_max: float
    jerk: float

    @classmethod
    def decode(cls, payload: bytes) -> "JointMotion":
        if len(payload) < 17:
            raise TransportError(f"RSP_JOINT_MOTION 帧短 ({len(payload)}B, 期望 17B)")
        idx = payload[0]
        sp, vm, am, jk = struct.unpack_from("<ffff", payload, 1)
        return cls(idx, sp, vm, am, jk)


class JointParams:
    """`arm.params` —— 关节级参数的读写入口 (RAM 生效)。"""

    def __init__(self, arm: "Arm"):
        self._arm = arm

    # ---- 内部 ----
    def _check_idx(self, idx: int) -> int:
        idx = int(idx)
        n = self._arm.n
        if not 0 <= idx < max(n, 1):
            raise InvalidCommandError(f"关节索引越界: {idx} (有效 0..{n - 1})")
        return idx

    # ---- 0x22 ----
    def set_joint_param(self, idx: int, kp: float, kd: float, tau_max: float) -> None:
        """改写单关节 MIT 刚度/阻尼/力矩钳幅 (RAM; 须 `save_params()` 才持久化)。

        固件侧还有一道值合法性校验 (`params_set_joint_ctrl`), 非法时回 `ERR{0x22,0x02}`。
        """
        idx = self._check_idx(idx)
        payload = bytes([idx]) + struct.pack("<fff", float(kp), float(kd), float(tau_max))
        self._arm._cmd(P.CMD_SET_JOINT_PARAM, payload, f"set_joint_param(J{idx + 1})")

    # ---- 0x0D/0x0E (RAM-only) ----
    def set_joint_motion(self, idx: int, speed_limit: float, vel_max: float,
                         acc_max: float, jerk: float) -> None:
        """改写单关节运动限制 (0x0D, **RAM-only**; 重启回默认)。

        固件校验 (1.14.3 起): 全部有限且 >0;
        `speed_limit <= vel_max <= speed_hw_max`，其中逐关节硬件上限为
        **6.283 / 6.283 / 5.864 / 5.864 / 20.944 / 20.944 / 20.944 rad/s**
        (24V 空载最大转速; 不是 MIT 量化量程 `limits.dq_max`)；
        `acc_max <= 1000 rad/s²`; `jerk <= 10000 rad/s³`; 任一非法回
        `ERR{0x0D,0x02}` 且一个字段都不改 (原子)。
        ⚠ `save_params()` **不会**保存这四项 (不在 flash v13 的可持久化子集);
        长期值改 `defaults.c` 的逐关节表。`tau_max` 仍走 `set_joint_param`。
        """
        idx = self._check_idx(idx)
        payload = bytes([idx]) + struct.pack(
            "<ffff", float(speed_limit), float(vel_max), float(acc_max), float(jerk))
        self._arm._cmd(P.CMD_SET_JOINT_MOTION, payload, f"set_joint_motion(J{idx + 1})")

    # ---- 0x23 ----
    def set_joint_limits(self, idx: int, q_min: float, q_max: float) -> None:
        """改写单关节软限位 (立即生效于 RAM; 收窄后的值可经 :meth:`Arm.save_params` 持久化)。

        固件 **1.14.1 起允许放宽** (1.14.2 起两个边界先各自钳到本关节的 ±PMAX:
        J1/J2 为 12.566 rad, 其余为 12.5 rad), 再要求 `q_min < q_max`。
        更老的固件仍是"只许收窄"语义 —— 放宽请求 (**包括写回当前值**) 会被
        **接受、回 ACK、但值不变**。

        `ERR{0x23,0x02}`: NaN / ±Inf、钳位后区间为空 (`q_min >= q_max`)、idx 越界,
        或 **新限位关不住当前反馈位** ([P2-12] 当前位守卫, 失能态也生效)。
        `ERR{0x23,0x03}`: 武装中且该轴的当前参考/在途轨迹目标落在新区间之外。
        ⚠ 写入后仍建议 :meth:`get_joint_param` 回读, 确认实际值 (尤其被 ±PMAX 钳位时)。
        ⚠ **放宽只对 RAM 有效**: 固件从 flash 载入时会把 q_min/q_max 重新钳回编译期
        默认范围 (`flash_store.c` 的 `apply_loaded`)；即使随后调用 `save_params()`,
        重启后放宽过的边界仍会回到默认范围。不要把放宽后的值当成可持久化配置。
        ⚠ 不调用 `save_params()` 则重启回编译期默认; 调用它会把当前收窄后的限位写进
        flash (0x25 整扇区擦写, 须先失能, 不可逆)。
        """
        idx = self._check_idx(idx)
        if not float(q_min) < float(q_max):
            raise InvalidCommandError(f"软限位需 q_min < q_max (给的是 {q_min}, {q_max})")
        payload = bytes([idx]) + struct.pack("<ff", float(q_min), float(q_max))
        self._arm._cmd(P.CMD_SET_JOINT_LIMITS, payload, f"set_joint_limits(J{idx + 1})")

    # ---- 0x24 ----
    def get_joint_param(self, idx: int, timeout: float = 1.0) -> "Msg[JointParam]":
        """读回单关节参数 (与 `set_joint_param`/`set_joint_limits` 构成写→读回闭环)。

        返回 :class:`Msg` 信封 (帧 id `RSP_JOINT_PARAM`)。单发请求/应答式 ⇒ 第一次调用
        `hz == 0.0`, 第二次起等于本调用方自己的轮询频率 (见 `Msg`)。
        """
        idx = self._check_idx(idx)
        arm = self._arm
        arm._write_query(P.CMD_GET_JOINT_PARAM, bytes([idx]))      # 查询类: 不受守卫限制
        _, p = arm._require().expect(P.RSP_JOINT_PARAM, timeout,
                                     f"get_joint_param(J{idx + 1})",
                                     echo_cmd=P.CMD_GET_JOINT_PARAM)
        return arm._msg(JointParam.decode(p), P.RSP_JOINT_PARAM)

    def get_joint_motion(self, idx: int, timeout: float = 1.0) -> "Msg[JointMotion]":
        """读回单关节运动限制 (0x0E -> `RSP_JOINT_MOTION(0x58)`)。

        ⚠ 返回的是**当前 RAM 生效值**; 重启回固件默认 (flash v13 起仍不含这四项)。
        """
        idx = self._check_idx(idx)
        arm = self._arm
        arm._write_query(P.CMD_GET_JOINT_MOTION, bytes([idx]))
        _, p = arm._require().expect(P.RSP_JOINT_MOTION, timeout,
                                     f"get_joint_motion(J{idx + 1})",
                                     echo_cmd=P.CMD_GET_JOINT_MOTION)
        return arm._msg(JointMotion.decode(p), P.RSP_JOINT_MOTION)

    def all_joint_params(self) -> list:
        """逐关节读回全部参数 (N 次往返)。

        ⚠ 返回 `list[JointParam]` —— **不是** `list[Msg]`: 它是 N 次往返的**聚合**
        (N 帧、N 个到达时刻), 一个 `hz`/`timestamp` 描述不了它; 要单帧的信封请调
        `get_joint_param(i)`。
        """
        return [self.get_joint_param(i).value for i in range(self._arm.n)]

    # ---- 0x36 ----
    def reset_factory(self) -> None:
        """恢复出厂默认 + 失效 flash (固件 0x36)。

        ⚠ 固件**要求失能态** (擦写窗口 CPU 停顿, 电机不能在无监督下保持使能),
        已武装时回 `ERR{0x36,0x04}`; 本方法不代劳 `disable()`, 以免替调用方做安全决策。
        ⚠ 失败时固件保持 RAM 与 flash 一致 (先失效 flash 再重载 RAM), 回出的 ERR 是真话。
        """
        self._arm._cmd(P.CMD_PARAM_RESET, b"", "reset_factory", timeout=2.5)
        # 固件恢复出厂后 status_rate_hz 回默认 100Hz (flash 也失效了)
        self._arm._status_hz = P.STATUS_HZ
