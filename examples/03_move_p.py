#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""样例 03 · move_p 位姿运动 (单 pose, 固件内置 IK + S 曲线)。

演示:
  arm.get_tcp()               读当前末端 pos[3]+rpy[3]
  arm.move_p(pose, speed)     一次下发 pose; 固件后台 DLS-IK 求 q → S 曲线到位
                              后端轮询 get_tcp 至 TCP≈目标 (pos 容差/rpy 容差) 判定到位。

注意: move_p 是【点到点】**关节空间**插值 (非笛卡尔直线), 且**只收单个位姿** ——
要末端走直线/圆弧/多路点见 06_cartesian.py (`move_l`/`move_c`/`move_path`, 固件规划);
多路点传进 move_p 会抛 InvalidCommandError (旧 movep 的序列重载已移除)。

⚠ **move_p 的固件解跳变闸（1.10.2 起）**: 后台 IK 解与当前关节反馈逐轴差
`> CART_MAX_IK_STEP (0.35 rad)` 或 IK 无解时, 固件先回 ACK 再异步补发
`ERR{0x02,0x03}`; SDK 的 `move_p()` 会在等待期间消费并立刻抛 `CommandRejectedError`
(更老固件不发这条 ERR, 退化为 `MotionTimeoutError`)。因此 `move_p` 只适合**近场点动**,
别指望它从近奇异位形(开机零位就是)大步挪走 —— 更老固件(如 Litearm1.10.0-7J)没有这道
闸时, 实测一个 1cm 目标就能让 IK 选到远支 (J1 74° / J3 52°, 末端只动 1cm)。健康位形下
同一个调用是 5° 量级 (实测 dq 0.095 rad / 20mm), 所以这不是"move_p 不能用", 是
"**别从奇异位形发**"。本样例因此**先离开奇异位形**再发目标。

安全: 需 --go; 先把臂送到一个明显弯折的位形, 再在当前 TCP 上沿 +X 平移 1cm。
      结束时保持使能持位 (不 disable) —— 失能后臂会因自重下垂。

运行:
  python3 examples/03_move_p.py --go
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _common import final_enabled, make_arm, parse_args

#: 发笛卡尔命令前的安全起点 —— 明显弯折, 远离零位(伸直)那个奇异位形。
#: 与 README 的 Quick start 同一处置 (那里也是先 `movej` 弯一个关节再发笛卡尔)。
AWAY_FROM_SINGULAR = [0.0, -0.5, 0.0, -1.0, 0.0, 0.0, 0.0]


def main():
    args = parse_args(__doc__)
    arm = make_arm(args)
    try:
        tcp = arm.get_tcp().value
        print("当前 TCP:", [round(v, 4) for v in tcp])
        if not args.go:
            print("只读连接: 加 --go 才会执行 move_p (跳过)")
            return
        arm.enable()
        arm.movej(AWAY_FROM_SINGULAR, speed=0.3)   # 先离开奇异位形
        tcp = arm.get_tcp().value
        target = list(tcp)
        target[0] += 0.01                      # 世界 +X 1cm 小步
        print("move_p 目标:", [round(v, 4) for v in target])
        arm.move_p(target, speed=args.speed)
        tcp2 = arm.get_tcp().value
        print("move_p 到位  TCP:", [round(v, 4) for v in tcp2])
    finally:
        held = final_enabled(arm)
        arm.close()
        if held is True:
            print("已断开 (使能持位中, 未失能)")
        elif held is False:
            print("已断开 (未使能)")
        else:
            print("已断开 (最终使能状态未知)")


if __name__ == "__main__":
    main()
