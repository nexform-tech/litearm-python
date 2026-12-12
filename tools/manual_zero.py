#!/usr/bin/env python3
"""手动贴挡标零 (P1)。

失能 -> 放宽目标轴软限位 -> 操作员推到两侧挡块 -> 算 q_zero
-> 操作员把关节挪到 q_zero -> 0x0C 写电机零点 -> 恢复原限位。

⚠ 不调用 0x25；放宽值只在 RAM。
⚠ 0x0C 不可逆，执行前必须确认。
⚠ 结束必须 close()；否则进程会挂住。
"""
from __future__ import annotations

import argparse
import math
import time

import litearm as pa

# 名义挡块角 (rad, 相对 URDF 零位)，来自 2026-09-08 spec 的图纸表。索引 1..7。
STOPS = {
    1: (-2.827433, +2.827433),
    2: (-1.745329, +1.745329),
    3: (-2.827433, +2.827433),
    4: (-3.089233, +0.034907),   # J4 正侧仅 ~2°，只用负侧
    5: (-2.827433, +2.827433),
    6: (-1.570796, +1.570796),
    7: (-1.570796, +1.570796),
}
SIDES = {
    1: (+1, -1), 2: (+1, -1), 3: (+1, -1), 4: (-1,),
    5: (+1, -1), 6: (+1, -1), 7: (+1, -1),
}


def state_q(arm, j):
    st = arm.get_state(refresh=True).value
    if st is None or len(st.joints) <= j:
        raise RuntimeError("状态帧不可用")
    return st.joints[j].q, st.joints[j].dq


def wait_stable(arm, j, timeout=2.0):
    t0 = time.monotonic()
    ok_since = None
    while time.monotonic() - t0 < timeout:
        q, dq = state_q(arm, j)
        if abs(dq) < 0.02:
            ok_since = ok_since or time.monotonic()
            if time.monotonic() - ok_since >= 0.3:
                return q
        else:
            ok_since = None
        time.sleep(0.02)
    raise RuntimeError("关节未稳定")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--axis", type=int, required=True, choices=range(1, 8),
                    metavar="1..7")
    ap.add_argument("--yes", action="store_true", help="跳过最终 YES 确认")
    args = ap.parse_args()

    j = args.axis - 1
    lo, hi = STOPS[args.axis]
    sides = SIDES[args.axis]

    arm = None
    orig = None
    try:
        arm = pa.Arm(port=args.port).connect()
        print(f"固件: {arm.firmware}")

        arm.disable()
        arm.reset()

        orig = arm.params.get_joint_param(j).value
        print(f"J{args.axis} 原软限位: [{orig.q_min:.6f}, {orig.q_max:.6f}]")

        try:
            arm.params.set_joint_limits(j, -1e6, 1e6)   # 固件钳到电机 PMAX
            wide = arm.params.get_joint_param(j).value
            print(f"J{args.axis} 已放宽到 [{wide.q_min:.6f}, {wide.q_max:.6f}] "
                  f"(PMAX, RAM-only)")

            qs = {}
            for sign in sides:
                name = "+" if sign > 0 else "-"
                input(f"把 J{args.axis} 推到 {name} 挡块，保持不动，然后按 Enter...")
                q_stop = wait_stable(arm, j)
                qs[sign] = q_stop
                print(f"  记录 q{name} = {q_stop:.6f}")

            errs = {}
            for sign, q_stop in qs.items():
                theta = hi if sign > 0 else lo
                errs[sign] = q_stop - theta
                tag = "+" if sign > 0 else "-"
                print(f"  e{tag} = {errs[sign]:+.6f} rad")

            if len(errs) == 2:
                diff = abs(errs[+1] - errs[-1])
                print(f"  双侧一致性 |e+ - e-| = {diff:.6f} rad "
                      f"({math.degrees(diff):.3f} deg)")
                if diff > 0.0087:
                    print("  警告: 一致性超过 0.5 deg，建议检查挡块/推法后重来")
                e = (errs[+1] + errs[-1]) / 2.0
            else:
                e = errs[-1]
            q_zero = e
            print(f"  e_final = {e:+.6f} rad; q_zero = {q_zero:+.6f} rad")

            while True:
                input(f"把失能关节挪到 q~{q_zero:+.6f}，保持不动，然后按 Enter...")
                q_now = wait_stable(arm, j)
                delta = q_now - q_zero
                print(f"  当前 q = {q_now:+.6f}, 与 q_zero 差 {delta:+.6f} rad")
                if abs(delta) <= 0.02:
                    break
                print("  还差得远，请再调一下")

            if not args.yes:
                ans = input(f"确认对 J{args.axis} 执行 0x0C 写电机零点？(输入 YES): ")
                if ans != "YES":
                    print("已取消；0x0C 未执行")
                    return

            arm.motor_zero([j])
            time.sleep(3.0)
            q_after, _ = state_q(arm, j)
            print(f"0x0C 后 J{args.axis} q = {q_after:+.6f} (应~0)")
        finally:
            # ⚠ 恢复必须覆盖正常结束、取消 (return) 与中途异常 —— 否则 RAM 里会留下
            # 放宽后的限位，直到重启。固件的当前位守卫可能拒绝恢复 (例如关节还停在
            # 挡块上、已越出原限位)，这时只能明确告警，不能静默吞掉。
            if orig is not None:
                try:
                    arm.params.set_joint_limits(j, orig.q_min, orig.q_max)
                    print(f"J{args.axis} 软限位已恢复: "
                          f"[{orig.q_min:.6f}, {orig.q_max:.6f}]")
                except Exception as exc:  # noqa: BLE001 - 收尾不能掩盖原始异常
                    print(f"⚠ J{args.axis} 恢复原限位失败: {exc}")
                    print("  RAM 里可能仍是放宽值；请把关节挪回原限位内后手动恢复，"
                          "或重启固件回默认。")

    finally:
        if arm is not None:
            arm.close()


if __name__ == "__main__":
    main()
