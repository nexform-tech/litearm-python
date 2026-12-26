# litearm-python

LiteArm 机械臂的 Python SDK：从 PC 经一根 USB 串口线直连固件驱动机械臂 ——
不需要服务端或中间件。固件负责实时控制和 S 曲线；SDK 可选在本地计算
FK/IK/Jacobian，并在安全预检后下发同步关节 PTP。

> 完整接口说明见 [docs/DEVELOPER_GUIDE.zh-CN.md](docs/DEVELOPER_GUIDE.zh-CN.md)。

## 特性

- **纯 Python**：Python 3.9+，位姿就是普通的 list / tuple，不需要 numpy
- **默认轻依赖**：普通串口安装只有 `pyserial`
- **USB 直连**：一根线接到固件，不经过任何服务端
- **本地运动学可选**：Pinocchio 使用随包 URDF 算 FK/IK/Jacobian；默认串口安装不变
- **执行仍在固件里**：速度、加速度、jerk 限幅和同步 S 曲线由 STM32 完成
- **完整运动接口**：关节运动、笛卡尔直线 / 圆弧 / 多路点、拖动示教
- **负载辨识**：从臂自身的力矩里量出末端负载的质量与质心，结果直接交给 `set_payload()`
- **可选自碰检测**：Pinocchio/hpp-fcl 用随包 URDF 网格做规划前检查；默认串口 SDK
  仍保持轻依赖
- **安全兜底**：子进程 fail-closed，急停独立入口，不可逆命令逐个标注

## 安装

| 项目 | 要求 |
| --- | --- |
| Python | 3.9 及以上 |
| 默认依赖 | `pyserial >= 3.4`（`robotics` 为可选重依赖） |
| 固件 | `Litearm1.5.0` 及以上（`1.17.0` 起为双 CDC 布局，见[兼容性](#兼容性)） |
| 连接 | USB CDC 串口，VID:PID `1d50:606f` |
| SDK / 自动发现 | `litearm-python >= 1.8.0`（在固件 `1.17.0`+ 上选择臂 CDC interface 1） |

从 PyPI 安装：

```bash
pip install litearm-python
python3 -c "import litearm; print(litearm.__version__)"    # 验证
```

或在仓库根目录以可编辑方式安装：

```bash
pip install -e .
```

本地运动学与碰撞检测是可选的重依赖能力，按需安装：

```bash
pip install "litearm-python[robotics]"
```

若当前终端 source 过 ROS，ROS 的 `PYTHONPATH` / `LD_LIBRARY_PATH` 可能把另一 Python
版本的 Pinocchio 动态库注入虚拟环境。遇到 `pinocchio_pywrap_default` 缺失或
`undefined symbol` 时，用
`env -u PYTHONPATH -u LD_LIBRARY_PATH .venv/bin/python your_script.py` 运行。

`CollisionModel()` 会自动加载 wheel 内的 URDF 与 9 个碰撞网格。`in_collision(q)` 返回
是否自碰，`colliding_pairs(q)` 返回全部碰撞几何名称对，`minimum_distance(q)` 返回非相邻
连杆的最小间隙；三者都严格要求 7 个有限关节角。
每个 checker 独占 Pinocchio 的可变模型数据，同一实例的查询会串行化，因此可跨线程共享。

它只用于规划/下发前检查，不应进入实时控制环。路径检测必须沿路径采样每个构型：
`movej_sync` 的中间轨迹是关节空间直线，可以据此检查；普通 `movej` 各轴使用独立 S 曲线，
中间路径不可预测，只检查起终点不能证明整段无碰撞。

```text
collision = pa.CollisionModel()
collision.in_collision([0.0] * 7)
collision.colliding_pairs(q)
```

VR/伺服控制所需的 `lite-vr` 精确微分逆解也已独立提供，不会覆盖固件位姿逆解
`Arm.ik()`：

```bash
pip install "litearm-python[ik]"
```

向 `litearm.exact_ik.exact_task_velocity(J, twist, lower, upper)` 传雅可比、任务速度和
关节速度/行程盒；它要么完整交付 twist，要么返回零速度及结构化失败原因。不可完整交付时
若希望继续做阻尼降级跟随，可调用 `bounded_task_velocity(...)`。雅可比与 twist 必须采用
同一参考坐标系。

Linux 需要串口权限 —— 先看设备节点本身怎么说：

```bash
ls -l /dev/ttyACM0
```

是 `crw-rw-rw-` 就不必再加组，直接能开。是 `crw-rw----` 才需要把自己加进 `dialout`：

```bash
sudo usermod -aG dialout $USER      # 重新登录后生效
```

`crw-rw-rw-` 一般来自一条 udev 规则，而不是 `dialout` 组：

```
# /etc/udev/rules.d/99-litearm.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", MODE="0666"
```

这条规则**不属于任何软件包**，是装机时放进去的。`MODE="0666"` 意味着
**这台机器上任何本地用户都能驱动机械臂** —— 这是刻意的选择，不是疏漏。

## 兼容性

### 固件 `1.17.0` 与主机包

固件 `1.17.0` 在同一 `1d50:606f` VID:PID 下增加了第二个 USB CDC 功能：

| 固件 | USB CDC 布局 | `litearm-python` 行为 |
| --- | --- | --- |
| `Litearm1.5.0` – `1.16.x` | 单个臂 CDC（interface 1/2，`...&MI_01`） | 行为不变（选 interface 1，或单候选未知时沿用旧兜底） |
| `Litearm1.17.0`+ | 臂 CDC interface 1（`...&MI_01`）**和**夹爪/slcan CDC interface 3（`...&MI_03`） | `litearm-python >= 1.8.0` 只选 interface 1；无法唯一确定时返回 `None` |

- **旧 SDK 配固件 `1.17.0+`**：`litearm-python <= 1.7.x` 会取枚举到的第一个 `1d50:606f`
  端口，可能选到**夹爪 interface 3**。请升级到 `litearm-python >= 1.8.0`，或显式指定臂口
  （`port=` / `--port`）。Windows 上未绑定驱动的 vendor interface（interface 0）可能显示为
  未知设备，属正常现象。
- **新 SDK 配旧固件**：`litearm-python 1.8.0` 支持 `Litearm1.5.0` 及以上；单 CDC 板按
  interface 1（或单候选未知兜底）选中，行为与以前一致。
- **其它自行枚举 `1d50:606f` 的主机包**需要同步更新，才能在固件 `1.17.0` 上安全选到臂口：
  `litearm-cpp`、`litearm-studio`、`litearm-ros2`、`litearm-teleop-isomorphic`、
  `pylitearm_stm32`，以及 `litearm-tool-stm32-slcan`（与 `litearm-python >= 1.8.0` 对齐）。
  夹爪 slcan 通道需要 `litegrip-python[serial] >= 1.4.0`。对应包升级前，请让它继续搭配
  `1.17.0` 以下固件，或显式指定臂口。

### 1.8.0 发布说明

- `find_cdc_port()` 选择臂 CDC **interface 1**（`bInterfaceNumber` 1 / `MI_01`），多候选
  无法唯一确定时拒绝猜测；`usb_interface_number(port)` 作为公开 helper 导出
  （见[端口发现](#端口发现)）。
- `Arm.connect(port=...)` 记住显式传入的端口，`close()` / `reconnect()` 后继续复用；自动
  发现的会话（`port=None`）重连时重新发现。
- `litearm.arm.find_cdc_port` 仍可导入，保持向后兼容。

## 快速开始

```python
import litearm as pa

# 连接：自动找串口 + 校验固件版本
with pa.Arm().connect() as arm:
    print(arm.firmware, arm.n)                  # 版本串、关节数

    # 上电后第一次必须先 reset()：臂上电就停在 EMERGENCY 锁存，
    # 不解开它，enable() 一律被拒 ERR{0x10,0x06}
    arm.reset()

    # 使能（运动之前必须）
    arm.enable()

    # 关节运动：固件规划 S 曲线并自己走完
    # 起手摆到一个各关节都远离限位的位形：全伸直（q ≈ 0）是奇异位形，
    # 从那里出发的笛卡尔运动一条都规划不出来
    arm.movej([0.0, 0.4, -0.8, -1.2, 0.0, 0.6, 0.0], speed=0.3)

    # 笛卡尔直线运动：位姿 = 位置 3 个数（m）+ 姿态 3 个数（rad）
    # 拿刚读到的实测位姿当起点，只改位置、姿态照抄 —— 省得自己配一套姿态
    tcp = arm.get_tcp().value
    arm.move_l((tcp[0], tcp[1], tcp[2] - 0.05, *tcp[3:]), speed=0.5)

    # 读状态
    print(arm.get_state().value.q)              # 当前关节角
    print(arm.get_tcp().value)                  # 当前末端位姿

    # 逆解：位姿 → 关节角
    print(arm.ik((tcp[0], tcp[1], tcp[2] - 0.07, *tcp[3:])))

    # 回零
    arm.home()
# 退出 with 即断开
```

`reset()` 是上电后的前置步骤，不是可选项：臂一上电就处于 `EMERGENCY` 锁存
（`mode_name == "EMERGENCY"`、`flags` 含 `FAULT`、`joint_fault` 非 0），
不先解开它，`enable()` 会**立刻**抛 `ERR{0x10,0x06}`，一次重试都不发。
`reset()` 之后 `mode` 回到 `INIT`、故障位清零，整段快速开始即可跑通。

`Arm().connect()` 是唯一入口。每个会话背后有一条读线程，**用完必须 `close()`**，`with` 会自动关。
串口由 `port` 参数指定，不传则自动发现（VID:PID `1d50:606f`）。SDK **不读任何环境变量**。
`port` 也可以是网络目标，见[走 TCP](#走-tcp)。

自动发现**只选臂的 CDC 接口**：`bInterfaceNumber` 1（Windows 硬件 ID `...&MI_01`）。
双入口固件会在同一 VID:PID 下暴露两个 CDC 串口 —— 臂口 interface 1、夹爪/slcan 口
interface 3（`...&MI_03`）—— 系统里会出现两个 `ttyACM*` / `COM*` 节点，接口号可判定时只
自动连接臂口，interface 3 的夹爪口**绝不会**被选中。自动发现**不猜**：候选多于一个且无法
唯一定位到 interface 1 口（同机插了多块板，或接口号探测不到）时，`find_cdc_port()` 返回
`None`、`connect()` 抛 `TransportError` —— 此时请显式传 `port`。唯一例外是**单个**候选且
接口号未知时的旧兜底（兼容只有单 CDC 的旧固件）。只有单 CDC 的旧固件行为与以前完全一致。
完整 API 契约见[端口发现](#端口发现)。

下面各节的 `arm` 都指这个已连好的会话对象，片段只写该节要讲的那几步。

## API 参考

### 连接管理

```python
arm = pa.Arm(port="/dev/ttyACM0").connect()     # 不传 port 则自动发现
print(arm.firmware)                             # 版本串，如 "Litearm1.8.0-7J"
print(arm.n)                                    # 关节数
arm.close()                                     # 断开（用 with 会自动调）
```

#### 走 TCP

`port` 也可以填**网络目标** —— 同一份脚本就能驱动一个"固件替身"（MuJoCo 后端仿真，或任何
按本协议实现的对方），连接那一行以下一个字都不用改：

```text
pa.Arm(port="tcp://127.0.0.1:5601").connect()
```

认三种写法：`tcp://host:port`、`sim://host:port`、以及裸的 `host:port`（只有一个冒号、
冒号后是纯数字）。串口路径不会被误判：

```python
from litearm.transport import is_tcp_target

is_tcp_target("tcp://127.0.0.1:5601")      # True
is_tcp_target("127.0.0.1:5601")            # True —— 裸 host:port
is_tcp_target("/dev/ttyACM0")              # False —— 仍走串口
is_tcp_target("COM5")                      # False
```

它**不是"另一个后端"**：帧格式、时序假设、错误分类全部与串口那套一致，只是载体从 USB CDC
换成了 socket —— 所以 `Arm` 的每个方法行为都相同。有区别的只有这几条：

- **自动发现不适用。** 它只枚举臂的 USB CDC 接口（`1d50:606f`，interface 1），没插臂时
  `Arm().connect()` 直接抛 `TransportError`。网络目标必须显式写出来。
- 不用多装任何东西：只用标准库 `socket` / `select`，`pyserial` 仍是唯一依赖。
- 目标不可达时在 `connect()` 里抛 `TransportError`（连接超时 2 s）；对端关掉 socket 也抛
  `TransportError` —— 不会让链路"看起来只是没数据"，等到别处的超时才归因错。
- 目标串原样保存，所以已连上的会话再 `connect()` 仍是空操作，不会被判成"换了目标"而把在途
  记账与保活推倒重来。

`connect()` 选载体的顺序：注入的 `transport_factory` > 像 TCP 的目标 > `SerialTransport`。

#### 端口发现

```python
import litearm as pa

pa.find_cdc_port()                       # 臂 CDC 端口路径，或 None
pa.usb_interface_number("/dev/ttyACM0")  # bInterfaceNumber（int），或 None
pa.usb_interface_number(port_info)       # ListPortInfo 样对象：.device / .location / .hwid
```

`find_cdc_port() -> Optional[str]` 枚举 `serial.tools.list_ports.comports()`，只保留带有效
`.device` 的 `1d50:606f` 候选，并且仅当恰好一个候选位于 USB interface 1 时返回其路径。以下
情况返回 `None`：

- 没找到板子（`no_board`）；
- 只找到夹爪 interface 3；
- 多个候选无法区分（多个 interface 1、多个接口未知、已知/未知混杂）；接口探测异常也按
  ambiguous 处理；
- pyserial 缺失，或 `comports()` 抛异常 / 返回不可用结果（`no_pyserial`）。

旧行为兜底：**单个**候选且接口号探测不到时原样返回它（兼容只有单 CDC 的旧固件/受限平台）。
候选多于一个时接口未知即视为歧义；自动发现从不在多块板之间猜测。

`usb_interface_number(port, *, windows_map=None) -> Optional[int]` 是**通用** helper：不校验
VID/PID，只关心本仓库板子时请先自行按 `1d50:606f` 过滤（`find_cdc_port()` 已这样做）。
`port` 可以是设备字符串或 `ListPortInfo` 样对象（`.device`、`.location`、`.hwid`）。
平台行为与优先级：

| 平台 | 顺序 |
| --- | --- |
| Linux | 先 `realpath` 解析软链（`/dev/serial/by-id/...` 与 udev 别名可用），再读 `/sys/class/tty/<tty>/device/bInterfaceNumber`（十六进制）。路径不可读/非法 → `None` |
| Windows | 注册表 `HKLM\SYSTEM\CurrentControlSet\Enum\USB\VID_1d50&PID_606f&MI_xx\*\Device Parameters\PortName` → 按 `COMx` 匹配（大小写不敏感，`COM5` / `\\.\COM5` 均可）；同一 COM 被陈旧/幽灵实例映射到冲突接口号时从映射中丢弃；再解析 pyserial `.location` 的 `:x.<N>`（十进制，0–255）；最后用 `.hwid` 里带分隔符的 `MI_xx`（十六进制）兜底 |
| 其它 | `None` |

`windows_map` 是可选的 `{COM: interface}` 映射，用于在多个候选间复用一次注册表读取；
`find_cdc_port()` 每次调用只读一次 Windows 注册表。属性访问异常等的坏端口对象会被跳过或
视为探测不到，不会把异常抛出。

### 关节运动

三个入口都要先 `enable()`：`movej` 单发（固件规划 S 曲线、自己走完），
`movej_sync` 同步点到点（各轴一起到位），`home` 回零。

```python
arm.enable()                                                        # 运动前必须先使能
arm.movej([0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], speed=0.3)          # 单发
arm.home()                                                          # 回零
```

⚠ **别在 `enable()` 的下一行读 `get_state().enabled`。** 它在状态帧反映之前就返回——
实测它 **2.0~3.1 ms** 就返回了，而那个标志变真要到 **17.6~48.5 ms**（n=11；同一台机
另有一轮量到 7.0~7.8 ms——滞后随臂/固件状态而变，但**始终是好几拍**，不是一拍）。
所以读到的是 `False`，那个值没有任何意义。判据请**轮询到它变真**——
⚠ 写"固定等一拍（约 10 ms）"不够，照那个做仍会误判。

### 电机标零

```python
arm.motor_zero()            # 全部轴（7J -> axis_mask 0x7F）
arm.motor_zero([0, 3])      # 只标 J1 和 J4（0-based）
```

`motor_zero(axes=None, *, timeout=5.0)` 把所选电机的**当前位姿**设为编码器零点，并写入电机
Flash（`CMD_MOTOR_ZERO 0x0C`）。

- `axes` 是 **0-based** 索引；`None` = 全部关节；至少选一个轴。
- **须先失能**。本方法**不代劳 `disable()`** —— 失能会让臂掉力；请先托住/垫好臂。
- **不可逆**：电机 Flash 里的旧零点被覆盖；唯一回退是机械零位重新标定。
- 固件延迟 ACK 约 2.0~2.5 s（超时 5 s）。报错/超时后**不要自动重试**：重试会在可能已移动的
  新姿态上二次置零。
- ACK 只表示序列完成；是否真写进 Flash，请断电重启后回读 `q≈0` 验证。
- 需固件 ≥1.14.0；老固件回 `ERR{0x0C,0x00}`（`UnsupportedByFirmwareError`）。

### 笛卡尔运动

```python
# 在**实测**位姿上做偏移。可达性由臂的几何决定，不由请求决定，
# 写死的绝对位姿可能根本没有逆解。
p = arm.get_tcp().value
P1 = (p[0] + 0.02, p[1], p[2], p[3], p[4], p[5])
P2 = (p[0] + 0.04, p[1], p[2], p[3], p[4], p[5])
P3 = (p[0] + 0.06, p[1], p[2], p[3], p[4], p[5])

arm.move_l(P1, speed=0.3)                       # 直线
arm.move_p(P1)                                  # 关节空间点到点 —— 末端不走直线
arm.move_path([P1, P2, P3], speed=0.3)          # 依次经过多个路点，转角是尖角
arm.move_c(arm.get_tcp().value, P1, P2)         # 圆弧 —— 起点必须是实测 TCP

plan = arm.move_l(P2, wait=False)               # 仍会阻塞到规划应答到达
print(plan.settled)                             # False —— 我们没等臂停稳
arm.set_speed(50)                               # 全局调速：整数百分比 0..100
```

⚠ **机械臂开机停在零位，那是完全伸展的奇异位形。** 从那里发笛卡尔命令没有可用逆解，
会被拒成 `IKError`（`err=1`）。先弯一个关节
（`arm.movej([0.0, -0.5, 0.0, -1.0, 0.0, 0.0, 0.0], speed=0.3)`）—— 见「快速开始」。

### 状态 / 运动学

```python
state = arm.get_state().value
print(state.q, state.dq, state.tau)             # 关节角 / 速度 / 力矩
print(state.enabled, state.faulted)             # 使能中？有故障？
print(arm.get_tcp().value)                      # 法兰位姿（固件正运动学）
print(arm.ik((0.30, 0.0, 0.35, 3.1416, 0.0, 0.0)))   # 固件远程 IK

q = state.q
print(arm.kinematics.fk(q, frame="flange"))           # SDK 本地 FK，不发命令
print(arm.kinematics.jacobian(q).sigma_min)           # SDK 本地 Jacobian
q_seed = [0.0, -0.5, 0.0, -1.0, 0.0, 0.5, 0.0]
target_pose = arm.kinematics.fk(q_seed, frame="flange")
solution = arm.kinematics.ik(target_pose, q_seed=q_seed, frame="flange")
# arm.kinematics.move_pose(target_pose, speed=0.2)    # 预检后仅发一条 0x07
```

`arm.kinematics.move_pose()` 使用当前状态为种子、读取 STM32 运行时软限位，并对实际将执行的
关节直线按不大于 0.02 rad 的步长检查限位余量、自碰/5 mm 间隙和
`sigma_min >= 0.05`。预检期间起点变化会重算一次，再变化则拒绝。通过后只调用一次
`movej_sync`；STM32 继续负责速度、加速度和 jerk 限制。该检查只覆盖机械臂自碰，**不检测
工作台、人员和外部障碍物**。

IK 残差表示数值求解收敛，不等于真机 TCP 到位精度。`move_pose()` 仍按现有的关节空间
`q_tol` / `dq_tol` 判据等待，最终误差还包含跟踪、编码器和标定误差；对精度敏感时请对返回的
`RobotState.q` 再调用 `arm.kinematics.fk()`。本次真机 review 的 2–10 mm 小步运动误差约
0.7–1.1 mm，该数据仅供参考，不是规格承诺。

### 工具点（TCP）偏移

固件的 TCP 就是法兰。想控工具尖就声明一次偏移 —— 之后 `move_p` / `move_l` / `move_c` /
`move_path` / `ik()` 的位姿入参按**工具位姿**解释（含 `move_c` 的起点校验与 `move_p` 的到位
判据），而 `get_tcp()` 仍返回法兰：

```python
arm.set_tcp_offset((0.0, 0.0, 0.18))            # 米 / 弧度，法兰系
print(arm.get_tcp().value)                      # 法兰 —— 固件真值，不变
print(arm.get_tool_tcp().value)                 # 该位姿套上偏移
arm.clear_tcp_offset()                          # 回到直接控法兰
```

工具的重量是另一件事 —— `set_payload()`。这一层不碰固件。

### 末端负载辨识

`set_payload(mass, com)` 写的是**你自己量出来**的那个数。`litearm.payload` 负责把它量出来：
按一份空载基线的构型逐个持位采样，与基线逐构型相减，解出质量与法兰系质心，再用
`litearm.payload.apply(arm, result)` 采纳。

```bash
# 1) 把旧脚本的空载基准 CSV 转成本包读的 JSON（只做一次）
python3 -c "
from litearm.payload import Baseline
Baseline.from_csv('runs/20260918_151253_空载基准/noload_baseline.csv').save('empty.json')"

# 2) 夹上负载后量一次（会按基线构型移动机械臂）
python3 examples/09_payload_identify.py --empty-baseline empty.json --go
```

回归矩阵取自固件（`0x39` 能在任意 `q` 上算 `G(q)`，而负载是以点质量复合进去的），所以 PC 侧
不需要任何动力学模型，也没有新增依赖。**基线不是可选项**：相减才是抵消臂自身模型误差的那一步 ——
绝对法会把模型误差整体冲进结果。探针的副作用与验收门槛见[开发指南](docs/DEVELOPER_GUIDE.zh-CN.md) §5.16。

### 生命 / 安全

```python
arm.emergency_stop()                            # 急停：唯一没有前置条件的入口
arm.reset()                                     # 清故障 + 重锚控制环（不是 MCU 重启）
arm.clear_faults()                              # 只清 FAULT 一位，清不掉锁存态
arm.disable()                                   # 失能后不再被位置环托住
```

`clear_faults()` **清不掉锁存态**：`FAULT` 位会被清掉，`EMERGENCY` 模式与
`FB_STALE` 立刻回来，臂仍然使能不了。这两种情况只有 `reset()` 能恢复 ——
`clear_faults()` 只清 `ARM_FLAG_FAULT` 这一位，使能门禁看的是 `reset()` 才清的
锁存判据。

### 前馈 / 动力学调参

```python
arm.set_payload(1.0)                            # 换负载必须调，否则有恒定偏移
arm.set_gravity_scale([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
arm.ff_preset(1)                                # 0 全关 / 1 出厂 / 2 全开
print(arm.get_ff_scalar(4).value)               # 读回 payload_mass
```

### 拖动示教

```python
with arm.zero_g():
    input("拖动机械臂，然后回车")
```

### 透传 / 伺服

```python
arm.send_mit(0, 0.0, 0.0, 30.0, 1.0, 0.0)       # 绕过规划，需 ≥10 Hz 自己保活
arm.joint_follow([0.0]*7, [0.0]*7, [30.0]*7, [1.0]*7)   # 帧里没有 tau，前馈由固件算
```

### 参数（`arm.params.*`）

```python
p = arm.params.get_joint_param(0).value         # J1 的 kp / kd / tau_max / 软限位
arm.params.set_joint_param(0, 30.0, 1.0, 20.0)  # idx, kp, kd, tau_max
for jp in arm.params.all_joint_params():
    print(jp.idx, jp.kp, jp.q_min, jp.q_max)

m = arm.params.get_joint_motion(0).value        # 0x0E: speed/vel/acc/jerk
arm.params.set_joint_motion(0, 3.0, 6.283, 16.0, 320.0)  # 0x0D, RAM-only，重启回默认
```

### 动力学模型（`arm.model.*`）

```python
print(arm.model.probe())                        # 固件是否支持
print(arm.model.status().value)                 # override / staged_mask / dirty
print(arm.model.get_gravity([0.0] * 7).value)   # G(q)
```

### 数据采集（`arm.log.*`）

```python
arm.log.start(300)                              # 开始录 300 拍后自停
r = arm.log.reader()
print(r.total())                                # 已落盘的拍数
for s in r.samples()[:3]:
    print(s.tick, s.q_ref, s.dq, s.tau)
```

### 固件自检（`arm.diag.*`）

```python
print(arm.diag.kin_bench().value)               # CAN 链路诊断计数
```

### 参数持久化

```python
arm.disable()                                   # 须先失能，使能中调用会被固件拒
arm.save_params()                               # 写入 flash，不可逆
arm.enable()
```

`save_params()` **要求先失能**：使能中（或 `enable` 在途）调用回 `ERR{0x25,0x04}`。
而 `disable()` 的那一刻臂不再被位置环托住 —— **侧装或带负载时先托住臂，或先走到低位**，
否则它会因自重落下。

固件 1.17.0+ 在夹爪 slcan 串口占用共享 FDCAN1 总线时还会回 `ERR{0x25,0x06}`：
单 bank Flash 擦写会让 CPU/所有 ISR 停顿约 1.86 s，夹爪会触发 100 ms 通信丢失故障，
固件因此拒绝保存。先关闭夹爪串口（`C\r` / 断开夹爪页）再调用 `save_params()`。

### 只读属性

```python
print(arm.n, arm.firmware, arm.fw_version)      # 关节数 / 版本串 / 版本元组
print(arm.q_tol, arm.dq_tol, arm.move_timeout)  # 到位判据与运动超时
print(arm.zero_g_active, arm.last_reset_reason)
```

## 命令行

```bash
litearm-python status                          # 只读
litearm-python fw                              # 版本串 + 轴数
litearm-python tcp                             # 当前位姿 + 帧率
litearm-python movej -0.1 0 0 0 0 0 0 --speed 0.3
litearm-python home

# 对着 TCP 仿真固件跑同一套命令
litearm-python --port tcp://127.0.0.1:5601 status
```

`status` / `fw` / `tcp` 只读，其余会真的驱动机械臂。

⚠ **别指望照抄的 `litearm-python` 这个名字能解析得到**：控制台脚本装在
`~/.local/bin`，那个目录默认**不在 `PATH` 上**（见「安装」），照抄会报"未找到命令"。
用 `python3 -m litearm <子命令>`（等价写法），或把 `~/.local/bin` 加进 `PATH`。

## 注意事项

先看一份[现场排障](TROUBLESHOOTING.zh-CN.md)：串口被占用怎么定位占用方、
`enable()` 被拒的每个码怎么处置、笛卡尔报错怎么分辨，那里都有现成命令。

### 读值要走 `.value`

12 个"读一帧"接口返回的是信封 `Msg(value, hz, timestamp)` —— `.value` 才是数据本身，
`hz` / `timestamp` 是这类帧的到达频率与最近到达时刻。两者**同时为 0** 表示这类帧从没到过。

```python
print(arm.get_state())              # Msg(value=RobotState(...), hz=100.2, timestamp=...)
print(arm.get_state().value.q)      # [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

**"同时为 0"这条判据有例外**：进程内读到的**第一帧**，`hz` 按 0 算 ——
刚连上就 `print(arm.get_state())` 会看到 `hz=0.0`，但那帧是真的，几秒后同一个会话再读就是
`hz≈98.7`。要判断"这类帧有没有到过"，看 `timestamp`（或者隔一会儿再读一次），别看单次 `hz`。

### `mode` / `flags` 怎么读

`RobotState.mode_name` 是固件的运动模式，取值只有这 8 个：

| `mode` | `mode_name` | 含义 |
| --- | --- | --- |
| 0 | `INIT` | 启动 / 未使能。`reset()` 之后没有运动时就是它 |
| 1 | `MOVE_J` | 关节轨迹在途（`movej` / `home`） |
| 2 | `MOVE_P` | 笛卡尔点到点 |
| 3 | `MOVE_JS` | 关节透传 / 伺服在途 |
| 4 | `MOVE_MIT` | `send_mit` 在途 |
| 5 | `MIT_ALL` | `send_mit_all` 在途 |
| 6 | `EMERGENCY` | 急停锁存。**臂上电就停在这里**，见[快速开始](#快速开始) |
| 7 | `ZERO_G` | 零重力拖动示教中 |

表外的值直接显示成数字。真机上常见的是 `INIT` / `MOVE_J` / `EMERGENCY` / `ZERO_G`；
`MOVE_P` 在固件里标注为"B3 前由 PC 算 IK 转 `move_j`"，所以通常看不到它。

`flags` / `flag_names` 是安全位，取值 `FAULT` / `WD_TRIPPED` / `FB_STALE` /
`TEMP_WARN` / `POS_VIOL` / `OVERSPEED`。其中两个别读错：

- **`WD_TRIPPED` 是常态，不是故障。** 臂使能但空闲（`mode != MOVE_J`）时它一直亮着 ——
  那是固件的命令看门狗（0.1 s）在"没有运动命令续命"时的正常状态。
- **`FB_STALE` 是活条件**，只清故障位清不掉，见[生命 / 安全](#生命--安全)。

`mode == ZERO_G` 说的是**臂**在零重力里，由固件持有；`arm.zero_g_active` 说的是
**本进程**还在不在保活。两者可以不一致：进程被硬杀之后臂仍在 `ZERO_G`，
而新进程读到的 `zero_g_active` 是 `False`。

### 多进程：`fork` 之后子进程不能用继承来的 `Arm`

命令会**真的发出去**，但应答被父进程的读线程吃掉 —— 你只看到"无应答"超时，
一重试就是**重复下发**。读状态更隐蔽：它不报错，只是**永远返回陈旧值**。

所以本库 **fail-closed**：子进程里任何命令立刻抛 `ForkedSessionError`，一个字节都不下发。

子进程要用机械臂，**父进程必须先 `close()` 释放串口**，再 `fork`，然后在子进程里新建 `Arm`：

```python
import multiprocessing

def worker():
    a = pa.Arm().connect()        # 在子进程里新建

a = pa.Arm().connect()
a.close()                          # 不释放，子进程连不上
p = multiprocessing.Process(target=worker)
p.start()
```

子进程里 `close()` 仍可调（它只清会话状态、不碰传输层，不会挂死），但别指望靠它释放串口。

### 安全红线

1. **`disable()` 之后机械臂不再被位置环托住** —— 有负载就会往下垂。
2. **`movej` 不校验关节限位** —— 越限目标会被固件截断后**照走满行程**。
3. **`move_js` / `send_mit` 需 ≥10 Hz 自己保活** —— 否则 0.1 s 看门狗降刚度，臂缓慢塌下去。
4. **`enter_dfu()` 是终端态操作** —— 执行后所有入口失效，烧完固件要新建一个 `Arm`。

### 不可逆命令：不要在标定过的机械臂上执行

下列入口会覆盖不可逆的逐台状态（动力学模型和/或电机编码器零点），**没有撤销**：

| 入口 | 作用 |
| --- | --- |
| `save_params()` | 当前 RAM 写入 flash |
| `motor_zero()` | 把当前位置设为电机编码器零点并写入电机 Flash |
| `arm.model.commit()` | 应用暂存的动力学模型改动 |
| `arm.model.revert()` | 回滚动力学模型（不动 flash，重新上电会复活） |
| `arm.params.reset_factory()` | 恢复出厂 |

只在一台没有标定价值的板子上做。**`arm.model.set_jm()` 建议永不调用** ——
改错关节映射有乱飞风险，而没有可依赖的退路。

压测 CAN 链路时只开 `candump`（只读），绝不 `cangen` —— `can0` 就是电机总线。

## 示例

见 [examples/README.zh-CN.md](examples/README.zh-CN.md)：

- `01_hello.py` — 连接握手 + 固件版本 + 读状态
- `02_movej.py` — 关节运动
- `03_move_p.py` — 笛卡尔点到点
- `04_ik_tcp.py` — 逆解与当前位姿
- `10_local_kinematics.py` — SDK 本地 FK/IK/Jacobian 与安全位姿 PTP
- `06_cartesian.py` — 笛卡尔直线 / 圆弧 / 多路点
- `07_vel_jitter_trace.py` — 300 Hz 逐拍采集
- `08_tcp_offset.py` — 多点法量工具 TCP 偏移
- `09_payload_identify.py` — 末端负载质量/质心辨识

样例**默认只读**，会运动的必须加 `--go`。会动的样例结束时保持使能持位（不失能）。
都在仓库根目录执行：

```bash
source env.sh                       # 导出 PYTHONPATH / PYTHON_BIN / LITEARM_PORT
python3 examples/01_hello.py
./run_example.sh 02_movej.py --go
```

## 开发

仓库随包提供离线测试套件（`tests/`），CI 执行 `python -m pytest -q`。安装后跑：

```bash
pip install -e . pytest numpy
python -m pytest -q
```

跨仓对拍用例（`tests/test_smoke.py::FirmwareItemSetTest` 与
`tests/test_firmware_model_consistency.py`）需 `LITEARM_FW_DIR` 指向固件源码或同级存在
`litearm-stm32` 仓，否则自动 skip。最小冒烟与打包验证：

```bash
python3 -c "import litearm; print(litearm.__version__)"
python3 -m build                     # 先 pip install build
```

`litearm.testing.FakeTransport` 随包发布。要写自己的离线测试，用它替换
`SerialTransport` 即可，不需要真机。

Windows 用 `env.ps1` / `env.cmd` 与 `run_example.ps1` / `run_example.cmd`。

## License

Apache License 2.0，见 [LICENSE](LICENSE)。
