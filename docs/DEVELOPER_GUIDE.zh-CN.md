# litearm-python 开发者指南

LiteArm 机械臂的 Python SDK，USB 串口直连固件。

实时控制、S 曲线和动力学在固件里；SDK 还可选提供基于随包 URDF 的本地
FK/IK/Jacobian 与安全关节 PTP。位姿是 6 个数（list 或 tuple），默认安装只依赖
`pyserial`。

## 目录

1. [环境要求与安装](#1-环境要求与安装)
2. [快速开始](#2-快速开始)
3. [连接管理](#3-连接管理)
4. [读一帧的返回值 `Msg`](#4-读一帧的返回值-msg)
5. [API 参考](#5-api-参考)
6. [异常](#6-异常)
7. [注意事项](#7-注意事项)
8. [架构](#8-架构)
9. [命令行](#9-命令行)
10. [测试](#10-测试)

---

## 1. 环境要求与安装

- Python **3.9 及以上**
- `pyserial >= 3.4`（默认安装唯一依赖）
- 固件 **`Litearm1.5.0` 及以上**，版本串为 `Litearm<主.次.修>-{7J|1J}`
- Linux 需串口权限：`sudo usermod -aG dialout $USER`（重新登录生效）

```bash
pip install -e .            # 安装
pip install -e ".[robotics]" # 本地运动学、自碰与间隙检查
```

`pip` 与 `python` 指向不同解释器时用 `python -m pip`。

---

## 2. 快速开始

```python
import litearm as pa

arm = pa.Arm().connect()          # 找串口 + 校验固件版本
arm.enable()                      # 运动前必须先使能
arm.movej([0.1, 0, 0, 0, 0, 0, 0], speed=0.3)
print(arm.get_tcp().value)        # 读值要走 .value，见 §4
arm.close()
```

`connect()` 返回时握手已完成，`arm.n` / `arm.firmware` 一定可用。

每个会话有后台读线程，**用完必须 `close()`**，`with` 会自动关：

```python
with pa.Arm().connect() as arm:
    print(arm.get_state().value.q)
```

下面各节出现的 `arm` 都指这个已连好的会话对象；片段只写该节要讲的那几步。

子进程不能用继承来的会话，见 [README](../README.zh-CN.md#多进程fork-之后子进程不能用继承来的-arm)。

---

## 3. 连接管理

```python
Arm(port=None, *, transport_factory=None, min_firmware=MIN_FW,
    q_tol=0.03, dq_tol=0.10, arrive_frames=3, move_timeout=15.0)

connect(port=None) -> Arm
close() -> None
disconnect() -> None                 # close() 的别名
reconnect(port=None) -> Arm          # 等于 close() 再 connect()
__enter__()                          # with 用法
__exit__(*exc)                       # 返回 False，不吞异常
__del__()                            # 回收兜底
```

### 构造参数

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `port` | `None` | 串口路径。`None` 表示自动发现臂的 CDC 接口（`bInterfaceNumber` 1 / `...&MI_01`），接口号可判定时绝不选夹爪口（interface 3 / `...&MI_03`）；单个候选且接口号未知时沿用旧兜底。显式 `port` 会被记住并用于 `reconnect()`。SDK **不读环境变量**；`LITEARM_PORT` 只被 `examples/_common.py` 使用 |
| `transport_factory` | `None` | 注入传输层（测试用），需同时传占位 `port` |
| `min_firmware` | `(1, 5, 0)` | 版本门下限 |
| `q_tol` | `0.03` | 到位判据：关节角容差（rad） |
| `dq_tol` | `0.10` | 到位判据：关节速度容差 |
| `arrive_frames` | `3` | 到位判据：连续满足的帧数 |
| `move_timeout` | `15.0` | 运动超时（s） |

自动发现**不猜**。双入口固件会在同一 VID:PID 下暴露两个 CDC 串口——臂口 interface 1、
夹爪/slcan 口 interface 3——只自动选臂口。候选多于一个且无法唯一定位到 interface 1 口
（同机多块板，或接口号探测不到）时，`find_cdc_port()` 返回 `None`、`connect()` 抛异常——
此时请显式传 `port`。**单个**候选且接口号探测不到时沿用旧兜底，原样返回它（兼容只有单 CDC
的旧固件）。只有单 CDC 的旧固件行为与以前一致。
显式传入的 `connect(port)` 目标会被记住，之后的 `reconnect()` / close+`connect()` 复用同一
目标；自动发现的会话（`port=None`）重连时重新发现。

### 端口发现 API

```python
find_cdc_port() -> Optional[str]
usb_interface_number(port, *, windows_map=None) -> Optional[int]
```

两者都从包顶层导出（`litearm.find_cdc_port`、`litearm.usb_interface_number`）；
`litearm.arm.find_cdc_port` 仍可导入，保持向后兼容。

`find_cdc_port()` 只保留带有效 `.device` 的 `1d50:606f` 候选，返回唯一的 interface 1 端口。
以下情况返回 `None`：没有板子；只有夹爪 interface 3；多个候选无法区分（多块 interface 1
板、多个接口未知、已知/未知混杂，或探测异常）；pyserial 缺失 / `comports()` 失败或枚举
结果不可用。恰好一个候选且接口号未知时原样返回（旧兜底）。属性访问异常的坏端口对象会被
跳过而不会抛出。

`usb_interface_number(port, *, windows_map=None)` 接受设备字符串或 `ListPortInfo` 样对象
（`.device`、`.location`、`.hwid`）。它是**通用** helper，**不**校验 VID/PID；只关心本仓库
板子时请自行按 `1d50:606f` 过滤。平台优先级：

| 平台 | 顺序 |
| --- | --- |
| Linux | 先对设备路径 `realpath`（`/dev/serial/by-id/...` 与 udev 别名可用），再读 `/sys/class/tty/<tty>/device/bInterfaceNumber`（十六进制）；不可读/非法 → `None` |
| Windows | 注册表 `Enum\USB\VID_1d50&PID_606f&MI_xx\*\Device Parameters\PortName` → 按 COM 匹配（大小写不敏感，`COM5` / `\\.\COM5`）；同一 COM 出现冲突接口号（陈旧/幽灵实例）时丢弃该 COM；再解析 `.location` 的 `:x.<N>`（十进制，0–255）；最后用 `.hwid` 里带分隔符的 `MI_xx`（十六进制）兜底 |
| 其它 | `None` |

`windows_map` 可注入已读好的 `{COM: interface}` 映射，供批量调用避免重复读注册表；
`find_cdc_port()` 每次调用只读一次。

### 与固件 1.17.0+ 的兼容性

固件 `1.17.0` 在 interface 1（`MI_01`）提供臂 CDC、interface 3（`MI_03`）提供夹爪/slcan
CDC。SDK `1.8.0+` 能安全选择 interface 1；旧 SDK（`<= 1.7.x`）取第一个 `1d50:606f` 端口，
在 `1.17.0+` 上可能选到夹爪口——请升级或显式传 `port`。`1.8.0` 仍兼容 `Litearm1.5.0` 及以上
固件（单 CDC 旧固件行为不变）。自行枚举 `1d50:606f` 的其它主机包——`litearm-cpp`、
`litearm-studio`、`litearm-ros2`、`litearm-teleop-isomorphic`、`pylitearm_stm32`、
`litearm-tool-stm32-slcan`——需要同步发布支持接口号的版本；夹爪 slcan 需要
`litegrip-python[serial] >= 1.4.0`。

### 会话方法

| 方法 | 注意 |
| --- | --- |
| `connect()` | 幂等。任何一步失败都**先关链路再抛**，不会留下半开的会话 |
| `close()` | 幂等。停读线程 → 关传输。之后所有入口抛 `NotConnectedError` |
| `reconnect()` | 换会话：读线程重起，`Msg.hz` 统计归零 |

模块常量：`litearm.MIN_FW`、`litearm.FIRMWARE_PREFIX`。

### 固件版本约定

`firmware` 返回 `Litearm<主.次.修>-{7J|1J}`（如 `Litearm1.8.0-7J`）。

| 固件 | 结果 |
| --- | --- |
| `Litearm1.5.x-*` 及以上 | 接受 |
| `Litearm1.4.x-*` 或更早 | `FirmwareMismatchError` |
| 其它命名 | `FirmwareMismatchError` |

---

## 4. 读一帧的返回值 `Msg`

下面 12 个「读一帧」接口返回 `Msg[T]`：

| # | 入口 | 帧 |
| --- | --- | --- |
| 1 | `get_state()` | `RSP_STATUS` |
| 2 | `get_status_now()` | `RSP_STATUS` |
| 3 | `get_tcp()` | `RSP_TCP` |
| 4 | `get_ff_vec(item)` | `RSP_FF_VEC` |
| 5 | `get_ff_scalar(item, sub)` | `RSP_FF_SCALAR` |
| 6 | `params.get_joint_param(idx)` | `RSP_JOINT_PARAM` |
| 7 | `model.get_body(idx)` | `RSP_MODEL_PARAM` |
| 8 | `model.get_jm()` | `RSP_MODEL_JM` |
| 9 | `model.status()` | `RSP_MODEL_STATUS` |
| 10 | `model.get_gravity(q)` | `RSP_GRAVITY` |
| 11 | `diag.kin_bench()` | `RSP_KIN_BENCH` |
| 12 | `get_drag_gain()` | `RSP_FF_VEC` |

```python
@dataclass(frozen=True)
class Msg(Generic[T]):
    value: T          # 原始返回值（取不到帧时是 None）
    hz: float         # 这类帧在本会话的平均到达频率
    timestamp: float  # 最近一帧的本地 time.monotonic()（从未收到为 0.0）
```

`hz` = 该类帧自本会话首次到达起的平均频率，**样本不足 2 条时为 `0.0`**。

- 被动连续流（`RSP_STATUS`，默认 100 Hz；固件 1.14.3+ 可设 300 Hz）：两三帧后收敛到实际帧率，链路空闲不会衰减。
- 单发请求/应答式的 4 个：一次调用只到一帧，**第一次调用必然 `hz == 0.0`**。
- `diag.kin_bench()` **不在**上面那一组：它的回执是**连续三帧**（耗时帧 + LINK 帧 + LINKS 逐轴帧；旧固件 1~2 帧，靠短超时兼容），所以 `hz` 在它上面没有意义。
- `reconnect()` 后归零。

那 4 个请求/应答式入口是 `params.get_joint_param`、`model.get_body`、`model.get_jm` 与
`model.get_gravity`；第二次起 `hz` 等于**你自己的轮询频率**。`diag.kin_bench()` 则是分子被拆帧放大、
分母还是调用间隔，判"有没有读到"要看 `timestamp`。

**`hz == 0.0` 且 `timestamp == 0.0` 表示这类帧从没到过**，不是链路慢。

### 不返回 `Msg` 的入口

- `move_*` 与 `home()` —— 返回动作结果（`RobotState` / `CartPlan`）
- `n` / `firmware` / `last_reset_reason` / `zero_g_active` —— 没有帧
- `ik()` —— 计算请求
- `get_ff_mask()` 返回裸 `int`；`params.all_joint_params()` 返回 `list[JointParam]`
- `license()` 返回裸 `LicenseInfo`（见 §5.15）—— 它是请求/应答式的**设备身份记录**，没有固件发起的流量，逐类 `hz` / `timestamp` 只会度量你自己轮询的频率
- `get_fault_detail()` 返回裸 `FaultDetail`（见 §5.17）—— 请求/应答式的故障快照，同样没有固件发起的流量

### `RobotState`

```python
get_state(refresh=False, timeout=0.5) -> Msg[Optional[RobotState]]
get_status_now(timeout=0.5)           -> Msg[RobotState]
```

| 字段 | 说明 |
| --- | --- |
| `mode` / `mode_name` | 当前模式 |
| `flags` / `flag_names` | 标志位与名字 |
| `seq` | 状态帧到达序号，用来判断数据流是否还在动 |
| `joints` | `list[JointState]` |
| `joint_fault` | 逐轴掉线位图 |
| `fault_reason` / `drop_hold_reason` | **仅 1.12.2 的 161B 帧**携带；1.12.3 起恒为空，原因改用 `get_fault_detail()`（见 §5.17） |

派生属性：`n`、`enabled`、`cart_busy`、`q`、`dq`、`tau`、`fault_axes`、`fault_reasons`、
`faulted`、`fault_detail`、`fault_detail_available`、`drop_hold_inferred`。

`JointState`：`q`、`dq`、`tau`、`t_mos`、`t_coil`、`err`。

`get_status_now()` 会**主动发一条 `GET_STATUS`**，与只消费被动流的 `get_state()` 不同，
可用来确认链路活性。

`get_status_now(timeout=0.0)` **不是**"非阻塞探一帧"——它的意思是**立刻返回当前缓存**。
本会话还**一帧都没收到过**时它抛 `MotionTimeoutError`。

---

## 5. API 参考

位姿是 6 个数：位置 3（m）+ 姿态 3（rad，RPY）。list 和 tuple 都收。

```python
pose = [0.30, 0.0, 0.35, 3.1416, 0, 0]

arm.move_p(pose)
```

也接受「位置 3 个数 + 3×3 旋转矩阵」这种写法：

```python
arm.move_p(([0.30, 0.0, 0.35], [[1, 0, 0], [0, 1, 0], [0, 0, 1]]))
```

返回类型不统一，每个入口的 docstring 都写明了自己是哪一种：

| 返回类型 | 入口 |
| --- | --- |
| `Msg[...]` | 上面 12 个「读一帧」接口 |
| `RobotState` | `movej` `movej_sync` `move_p` `home` |
| `CartPlan` | `move_l` `move_c` `move_path` |
| `list[float]` | `ik` |

### 5.1 生命 / 安全

```python
enable(attempts=12)
disable()
emergency_stop()
reset()
clear_faults()
set_motion_mode(mode)
park()
```

| 方法 | 注意 |
| --- | --- |
| `enable(attempts=12)` | 使能全部关节。重试是白名单，**只有 `(0x10, 0x03)` 会重试**。⚠ **它在状态帧反映之前就返回**——实测返回耗时 **2.0~3.1 ms**，而 `get_state().enabled` 变真要到 **17.6~48.5 ms**（n=11；同一台机另有一轮量到 7.0~7.8 ms——随状态而变，但始终是好几拍），所以 `enable(); get_state().value.enabled` 读到的是 `False`，那个值没有任何意义。判据请**轮询到它变真**——固定等 10 ms 不够 |
| `disable()` | 切断位置环。此后机械臂不再被托住。与 `enable()` 不同，它**没有长滞后**——实测返回 2.9~3.1 ms、`enabled` 读到 `False` 是 3.0~3.1 ms。但紧接着单读一次仍可能拿到上一帧（≤1 拍），要紧就轮询 |
| `emergency_stop()` | 单帧、单向、不读状态，唯一没有前置条件的入口 |
| `reset()` | 软件状态复位，**不是 MCU 重启**，同一对象仍可用 |
| `clear_faults()` | 只清 RAM 故障位，不写 flash |
| `set_motion_mode(mode)` | 固件只认 `0`，其它值本地抛 `InvalidCommandError` |
| `park()` | 等价于 `set_motion_mode(0)` |

### 5.2 关节运动

```python
movej(q, speed=1.0) -> RobotState
movej_sync(q, speed=1.0) -> RobotState
move_js(q, dq=None, tau_ff=None) -> None
home(*, timeout=None) -> RobotState
```

| 方法 | 注意 |
| --- | --- |
| `movej(q, speed=1.0)` | 单发：固件规划 S 曲线并走完，到位后静止保持。`speed` ∈ `0..1`。**不校验关节限位**，越限目标会被截断后走满行程 |
| `movej_sync(q, speed=1.0)` | 同步点到点，各轴一起到位 |
| `move_js(q, dq=None, tau_ff=None)` | 低层关节流，绕过规划。`dq` 是速度参考不是限位；需调用方 ≥10 Hz 重发 |
| `home(*, timeout=None)` | 回零。**须先 `enable()`**，否则 `ERR{0x2A,0x03}`。`timeout` 关键字专用；固件把速度写死 0.10，不接受 `speed`。固件**允许**从越软限 / 贴端位姿发起 |

`home(speed=0.3)` 会抛 `TypeError`，写 `arm.home()` 或 `arm.home(timeout=30.0)`。

### 5.3 笛卡尔运动

```python
move_p(pose, speed=1.0, pos_tol=0.006, rpy_tol=0.03) -> RobotState
move_l(pose, speed=1.0, wait=True) -> CartPlan
move_c(pose_start, pose_via, pose_goal, speed=1.0, wait=True) -> CartPlan
move_path(poses, speed=1.0, wait=True) -> CartPlan
poll_cart() -> Optional[CartPlan]
set_speed(percent)
```

规划全在固件里，PC 只发点、收 `0x4E` 结果帧。

| 方法 | 末端走什么 |
| --- | --- |
| `move_p(pose)` | 关节空间插值，点到点，**不是直线** |
| `move_l(pose)` | 直线（位置线性 + 姿态球面插值） |
| `move_c(start, via, goal)` | 圆弧（三点定圆，`via` 的姿态被忽略） |
| `move_path(poses)` | 依次经过多个路点，**尖角** |

| 方法 | 注意 |
| --- | --- |
| `move_p` | 只收单个位姿，传序列抛 `InvalidCommandError`。到位判据是 TCP 容差。⚠ 固件 1.10.2 起有**解跳变闸**：IK 解与当前关节差 >0.35 rad 直接拒；后台 IK 失败/被拒会先 ACK 再异步回 `ERR{0x02,code}`，SDK 会立刻抛 `CommandRejectedError`（更老固件不发该 ERR，才退化为超时）。只适合近场点动；远目标用 `move_l` / `move_path` |
| `move_l` / `move_c` / `move_path` | 返回 `CartPlan`。`wait` **只决定要不要等臂"停稳"**：`wait=True`（默认）阻塞到停稳并填好 `settled` / `q_final` / `settle_err_rad`；`wait=False` 在固件的规划应答一到就返回——此时臂**还在动**，那三个字段是"**没等**"，不是"没到位"。**两种取值都会阻塞到那条应答**，`wait=False` 不是非阻塞调用 |
| `move_c` | `start` 必须与调用时的实测 TCP 一致（容差 6 mm / 0.03 rad），写成 `arm.get_tcp().value`。超差是**本地**校验，抛 `InvalidCommandError` —— 上面那句 `CartesianPlanError` 只管固件自己的拒绝（err 1/2/3）。⚠ 共线判据（`err=2`）有**尺度门槛**：三点相距 20 mm 会被接受并规划出来，相距 100 mm 才拒 |
| `poll_cart()` | 只读收集器的待认领队列，不碰链路。⚠ **它不是"取 `wait=False` 结果"的手段**——压根没有可取的结果：两种 `wait` 取值都在返回前把应答消费掉了，所以调用它只会拿到 `None`。它唯一的真实用途是取回**入口 ACK 超时**（`MotionTimeoutError`）那条命令的结局——那条路径刻意留下了没人认领的 token |
| `set_speed(percent)` | 全局、**持续**的调速器。`percent` 是 **0..100 的整数百分比**——`set_speed(1)` 就是 **1% 速度**，不是"满速"；它和 `movej(speed=0..1)` 的单条轨迹倍率不是一回事 |

能力边界：无拐角倒角，无下发前预览，速度预检只在固件里。

失败都抛 `CartesianPlanError`，整条拒绝、臂一步没动：
`err=1` 逆解无解 / `err=2` 三点共线 / `err=3` 超容量、不可达。

### 5.4 位姿 / 运动学

```python
get_tcp(timeout=0.6) -> Msg[Optional[tuple]]
get_tool_tcp(timeout=0.6) -> Msg[Optional[tuple]]
ik(pose, q_seed=None, timeout=3.0) -> list[float]
kinematics.fk(q, frame="tool") -> tuple[6]
kinematics.jacobian(q, frame="tool") -> JacobianResult
kinematics.ik(pose, q_seed=None, frame="tool") -> IKSolution
kinematics.move_pose(pose, speed=0.2, frame="tool") -> RobotState
set_tcp_offset(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0), *, payload_mass=None, payload_com=None)
clear_tcp_offset()
tcp_offset
tool_config_path()
save_tool(path=None) -> str
load_tool(path=None) -> bool
```

| 方法 | 注意 |
| --- | --- |
| `get_tcp()` | **法兰**（`ee_link`）位姿，来自固件正运动学，6 个数。**不受 `set_tcp_offset()` 影响** |
| `get_tool_tcp()` | 同一姿态套上工具偏移 —— 工具点此刻在哪 |
| `ik(pose, q_seed=None)` | 反解。可能返回另一个同样有效的分支，与 `q_seed` 差得远未必是错误 |
| `kinematics.fk/ik/jacobian` | 使用随包 URDF 在 SDK 本地计算，不发送固件 IK/FK 命令；`frame="tool"` 应用当前 TCP offset |
| `kinematics.move_pose()` | 本地连续 IK + 完整关节直线预检，通过后只发一次 `CMD_MOVE_J_SYNC 0x07` |
| `set_tcp_offset(xyz, rpy)` | 声明工具点位置。这是**宿主侧**一层换算，不是固件能力 —— 见下 |

`Arm.ik()` 与 `get_tcp()` 保持为固件远程接口；`arm.kinematics.*` 明确表示 SDK 本地模型，
`litearm.exact_ik.exact_task_velocity()` 则是速度级微分 IK，三者不要混用。

`move_pose()` 要求设备已使能、无故障、非零重力且没有外部笛卡尔规划在途。它每次读取
STM32 运行时软限位，沿实际执行的 `q(s)=q0+s(q1-q0)` 以最多 0.02 rad 步长检查 0.01 rad
限位余量、非相邻连杆 5 mm 间隙、自碰和 `sigma_min >= 0.05`。预检后起点漂移超过
0.03 rad 会重算一次，再漂移即拒绝。任何非有限值、模型异常或距离不可得都在发运动帧前
失败。这里只能保证自碰安全，**不能检测工作台、人员或外部障碍物**。

IK 返回的位置/姿态残差表示数值求解是否收敛，**不是机械臂物理到位精度承诺**。
`move_pose()` 最终仍按 `movej_sync` 的关节空间判据（`q_tol`、`dq_tol`、`arrive_frames`）
等待，因此最终 TCP 误差还包含编码器、跟踪、标定和固件到位容差。对精度敏感时，应对返回的
`RobotState.q` 再调用 `kinematics.fk()` 评估实测终点。本次真机 review 的 2–10 mm 小步运动
测得约 0.7–1.1 mm TCP 误差；该结果仅供参考，不是所有机械臂的统一规格。

#### 工具点（TCP）偏移

固件没有工具坐标系：`get_tcp()` 就是 `ee_link` 的 FK，`move_*` / `ik()` 收的、以及到位判据
比对的，全是法兰位姿。`set_tcp_offset()` 在宿主侧补上这一层：

```python
arm.set_tcp_offset((0.0, 0.0, 0.18))                 # 沿法兰 +z 18 cm，单位米
print(arm.tcp_offset.xyz)                            # (0.0, 0.0, 0.18)
print(arm.get_tcp().value)                           # 法兰 —— 固件真值，不变
print(arm.get_tool_tcp().value)                      # 该位姿套上偏移
arm.move_p((0.48, 0.0, 0.35, 0.0, 1.5707963, 0.0))   # 入参是工具位姿，线上是法兰位姿
```

- `xyz` 单位米、`rpy` 单位弧度，都在**法兰系**（`ee_link`）—— 与 `payload_com` 同一参考系，
  换工具时两者要一起改。
- 设了偏移后，`move_p` / `move_l` / `move_c` / `move_path` / `ik()` 的位姿入参按**工具位姿**
  解释，`move_c` 的「`start` 对实测 TCP」本地校验与 `move_p` 的到位判据也在工具位姿上，
  所以传工具起点能通过。`get_tcp()` 仍返回法兰。
- 默认 `(0, 0, 0)` = 直接控法兰：各入口的行为与没有这层功能时**逐字节相同**。
- 只存在**本进程内存**里，不写固件（协议里没有这条命令）。`save_tool()` / `load_tool()`
  落到 `~/.config/litearm/tool.json`（`$LITEARM_TOOL_FILE` 可改路径）。`load_tool()` 只恢复
  偏移，**不会**把文件里的负载值重新下发 —— 那会给臂上力。
- 工具的重量是**另一件事**：用 `set_payload()`（§5.5）。给 `set_tcp_offset()` 传
  `payload_mass=` / `payload_com=` 可以一次做完。
- **不要**指望 `set_tcp_offset()` 让 `movej()` 也认工具点 —— 关节目标没有位姿可换算。

偏移值本身要自己标：本仓不提供标定例程。把工具点顶在固定参考点上、换姿态、用若干次
`get_tcp()` 采样解出来（见 [examples/08_tcp_offset.py](../examples/08_tcp_offset.py)）。
标完先验证再信它：偏移错多少，每一个笛卡尔目标就整体错多少。

### 5.5 前馈 / 动力学调参

```python
set_ff_mask(mask)
ff_preset(preset)                        # 0 / 1 / 2
set_ff_vec(item, values)                 # values 长度必须 = n
set_ff_scalar(item, sub, value)
get_ff_vec(item, timeout=1.0) -> Msg[list[float]]
get_ff_scalar(item, sub=0, timeout=1.0) -> Msg[float]
get_ff_mask(timeout=1.0) -> int          # 裸 int，不是 Msg
set_gravity_scale(gs)                    # 长度 = n
set_inertia_scale(isc)                   # 长度 = n
set_drag_gain(gains)                     # 长度 = n；逐关节拖动摩擦补偿比例（0x26 item16）
get_drag_gain(timeout=1.0) -> Msg[list[float]]
set_payload(mass, com=(0.0, 0.0, 0.0))
set_gravity_vector(g)                    # 长度 3
```

`get_ff_mask()` 返回裸 `int`，要信封就调 `get_ff_scalar`。

`set_ff_vec` 的 item 15 只有通用入口：`15 kd_extra`（软件微分阻尼，可治 `movej` 起步振铃）。
**`kd_extra` 的腕部 J5–J7 必须留 0**（出厂 `[6,6,6,6,0,0,0]`）。

`set_ff_vec` 的 **item 16 = 逐关节拖动摩擦补偿比例**（`drag_gain`，默认全 0.6）；
便捷入口是 `set_drag_gain(gains)` / `get_drag_gain()`。

**固件 1.14.3** 新增 `set_ff_vec` 的 **item 17–31**（逐关节安全/限制参数）和
`set_ff_scalar` 的 **item 32–34**（整臂看门狗 / 反馈陈旧 / 状态帧速率）。它们都走通用入口，
没有额外的便捷方法：

| item | 字段 | 范围（逐关节） |
|---|---|---|
| 17 | `temp_warning_c` | 60..120 °C |
| 18 | `temp_warning_cycles` | 2..50 拍（整数） |
| 19 | `fb_stable_frames` | 4..50 帧（整数） |
| 20 | `pos_margin_rad` | 0..0.2 rad |
| 21 | `pos_recover_band_rad` | 0.05..0.5 rad |
| 22 | `overspeed_factor` | 1.1..2.0 |
| 23–26 | 位置/超速/跟随/电机err 去抖 | 3..20 / 3..20 / 2..20 / 5..50 拍（整数） |
| 27–28 | `hold_kp_scale` / `hold_kd_scale` | 0.2..2.0 |
| 29 | `zg_drag_kd` | 0.01..1.0 Nm·s/rad |
| 30 | `following_error` | 0.05..2.0 rad（1.14.3 默认 2.0 是测量占位） |
| 31 | `jf_vel_max` | 0.1..该关节 `speed_hw_max` rad/s |

全局项：32 `watchdog_timeout_s` 0.05..2.0 s，33 `fb_stale_s` 0.08..0.5 s，
34 `status_rate_hz` **只接受 100 或 300**（`sub` 必须为 0）。item 17–31 越界或整数项
非整数时**整组拒绝**，不钳位。⚠ 34 会持久化到 flash；SDK 在 `connect()` 时读回
实际帧率、在 `set_ff_scalar(34, ...)` / `reset_factory()` 后同步，用它换算到位判据的
帧间位移阈值。若把 32 调小到 0.1 s 以下，流式命令的重发周期与零重力保活周期（默认
0.04 s）也要相应缩短。

item 12~14（`zg_kp` / `zg_kd` / `zg_damping`）与 `set_ff_scalar` 的 item 12~16
（`drag_kd_margin`、`zg_vel_thr`、`zg_engage_*`）随**固件 1.11.0 的零重力无状态律**
一并删除，编号留空不复用，固件对它们回 `ERR{cmd,0x02}`；1.10.x 固件仍可读写。

**1.14.3+（1.14.4 对拍一致）的精确可写集**（由 `tests/test_smoke.py` 的 `FirmwareItemSetTest` 从固件源码现解后对拍；需设 `LITEARM_FW_DIR`）：

- `0x26`：**1..11、15..31**（12..14 已删）
- `0x28`：**1..8、11、17、18、32..34**（item 9 保留给 `0x2C` 读 `ff_mask`；10 与 12..16 已删）
- `0x2B` 与 `0x26` 同集合；`0x2C` 与 `0x28` 同集合。
  `0x2C` 的 **19..31** 显式拒绝（它们只存在于逐关节的 `0x26`/`0x2B`）。

⚠ **item 15（`kd_extra`）没有符号拒绝**：负值不报错，会被静默钳到 0。
item 9/10/16 要求 ≥0，item 11 要求 ≤0 —— 违反这些才回 `ERR{0x26,0x02}`。

**固件 1.12.0** 又删除了 `set_ff_scalar` 的 **item 10（原全局 `drag_gain`）**，
改为 `0x26` item16 逐关节写入（写/读均回 `ERR{0x28,0x02}` / `ERR{0x2C,0x02}`）；
同时 flash 布局升到 v11，刷 1.12.0 后需重新导入模型与参数。

`Arm` 上的 item 名表**只是文档对照表，不是校验白名单**：`FF_VEC_ITEMS`、
`FF_SCALAR_ITEMS`、`FF_SCALAR_RO_ITEMS`（只有 9）。`1..255` 全部透传，是否支持由固件
判定 —— 这样同一份 SDK 同时适配两代固件。

写的是 RAM，要持久化得调 `save_params()`。

`set_ff_vec` 写入时，**任一分量是 `NaN` 会被固件整组拒绝**（`ERR{0x26,0x02}`）；
幅值超限则**静默钳制**到该 item 的合法区间，不报错。

### 5.6 拖动示教

```python
zero_g(period=0.04)              # 上下文管理器
zero_g_start(period=0.04)
zero_g_stop(raise_on_lost=False)
```

`zero_g()` 是客户端组合（`zero_g_start` + `zero_g_stop`），不是单条命令。

```python
with arm.zero_g():
    input("拖动机械臂，然后回车")
```

- 保活由 SDK 后台线程自动重发，`period` 必须在 `[0.005, 0.10)` 内。
- 保活期拒绝其它动作命令，查询类不受限，急停 / 失能例外。
- 退出是异步的，`zero_g_stop()` 返回后固件侧还要一点时间收尾。
- 固件 1.12.1 起，退出后的 `INIT` 持位带重力前馈，不再按 `G/kp` 下沉；但需要受控停到指定位姿时，仍应显式 `movej`。
- 保活因写失败中断时，退出抛异常而不是静默。
- 只读属性 `zero_g_active` / `zero_g_error` 可查状态。

### 5.7 透传 / 伺服

```python
send_mit(idx, q, dq, kp, kd, tau)
send_mit_all(q, dq, kp, kd, tau)
joint_follow(q, dq, kp, kd)
```

绕过运动规划，**调用方必须自己保活**：需 ≥10 Hz 重发，否则 0.1 s 看图门狗进入 fail-soft
（降刚度 + τ=0），机械臂在重力下缓慢塌下去。

`send_mit_all` 的五个数组长度必须都等于 `n`（本地校验），且**必须是有限数** ——
`NaN` / `Inf` 会被**固件**整帧拒收，回 `ERR{cmd,0x02}`。`send_mit` / `move_js` 同样校验有限性。

`joint_follow` 就是**帧里不带前馈**的 `send_mit_all`：前馈由固件每个控制拍自己算
`tau_ff = clamp(G(q_measured) + wall, ±tau_max)`，跟随环因此省掉每拍一次 `get_gravity()` 往返。
帧里只有四段（少一段 `tau`）。

| 段 | 含义 |
| --- | --- |
| `q` | 位置目标。固件会钳到本关节软限位内 |
| `dq` | 送进固件 MIT 环的**速度参考**，不是速率上限 |
| `kp` / `kd` | MIT 增益，固件按自己的 `MIT_KP_MAX` / `MIT_KD_MAX` 钳制 |

四段长度都必须等于 `n`（本地校验）；有限性同本组其余入口，由固件判。

固件用逐关节 `jf_vel_max`（`0x26` item31）对位置参考做斜率限制，并同样钳 `dq`。
固件 1.14.3 的默认值是关节硬件上限（6.283 / 6.283 / 5.864 / 5.864 / 20.944 × 3 rad/s）；
更老的固件是 2.8 / 3.4 / 5.0 / 5.0 / 10.0 / 8.0 / 13.0 rad/s。它与其余运动命令用的
`vel_max` **不是同一张表**，所以跟随会话允许比 `send_mit_all` 跑得快。

- `enable()` 是前提：否则受理路径回 `ERR{0x08,0x03}`，EMERGENCY 锁存时同样是这个码。
- 拖动示教（零重力）进行中回 `ERR{0x08,0x04}`；掉线刚性持位（drop_hold）锁存中回 `ERR{0x08,0x06}`。⚠ 若零重力是**本客户端**开的，`0x08,0x04` **从 SDK 不可达** —— `zero_g()` 自己的守卫会在**发帧之前**就在本地抛 `InvalidCommandError` 拒掉其它下行命令。要看到它，得有**另一个主机/进程**进入了零重力。
- 早于本命令的固件回 `ERR{0x08,0x00}` —— 不会静默。
- **任何其它运动/停止命令都会结束本会话** —— 下一条 `movej` 或 `move_js` 接管。
- 状态帧仍报 `mode = MOVE_MIT_ALL`，但那是**固件枚举名**；SDK 把 mode 5 渲染成 **`MIT_ALL`**（`_protocol.MODE_NAMES`），所以 `state.mode_name == "MOVE_MIT_ALL"` **永远为假**。`send_mit_all` 报的也是 `MIT_ALL` —— 两者从状态帧**分不开**，这正是本条警告的意义：**不要**从 `state.mode` 判断跟随是否在进行。（`send_mit` 是另一个 mode，`MOVE_MIT`。）

本组入口在真机上未经完整验证，见[排障指南 §16](../TROUBLESHOOTING.zh-CN.md#16-尚未验证的部分)。

### 5.8 `arm.params.*` —— 关节级参数

```python
set_joint_param(idx, kp, kd, tau_max)
set_joint_limits(idx, q_min, q_max)
set_joint_motion(idx, speed_limit, vel_max, acc_max, jerk)
get_joint_motion(idx, timeout=1.0) -> Msg[JointMotion]
get_joint_param(idx, timeout=1.0) -> Msg[JointParam]
all_joint_params() -> list[JointParam]
reset_factory()
```

`JointParam`：`idx`、`kp`、`kd`、`tau_max`、`q_min`、`q_max`。
`JointMotion`：`idx`、`speed_limit`、`vel_max`、`acc_max`、`jerk`。

`set_joint_limits()` 写的是 RAM 中的逐关节软限位，**收窄后的值可通过 `save_params()` 持久化**
（0x25 整扇区擦写，须先失能，不可逆）；不保存则重启回编译期默认。
⚠ **放宽只对 RAM 有效**：固件 flash 载入时会把 `q_min/q_max` 钳回编译期默认范围
（`apply_loaded`），所以放宽过的值即使 `save_params()` 也会在重启后回到默认范围。

固件 1.14.1 起**允许放宽**（1.14.2 起两个边界先各自钳到本关节的 ±PMAX：
J1/J2 12.566 rad，其余 12.5 rad），再要求 `q_min < q_max`。更老的固件仍是“只许收窄”：
放宽请求（包括写回当前值）会被接受、回 ACK，但值不变。
`ERR{0x23,0x02}`：NaN / ±Inf、钳位后区间为空、`idx` 越界，或**新限位关不住当前反馈位**（`[P2-12]` 当前位守卫，失能态也生效）。`ERR{0x23,0x03}`：武装中且该轴当前参考/在途轨迹目标在新区间外。写入后仍建议 `get_joint_param()` 回读，确认实际值（尤其被 ±PMAX 钳位时）。

**逐关节运动限制（0x0D/0x0E，RAM-only）**：

```python
arm.params.set_joint_motion(idx, speed_limit, vel_max, acc_max, jerk)
m = arm.params.get_joint_motion(idx).value   # JointMotion
```

四项均须 finite 且 > 0，且 `speed_limit <= vel_max <= 该关节硬件上限`（6.283 / 6.283 / 5.864 / 5.864 / 20.944×3 rad/s）、`acc_max <= 1000`、`jerk <= 10000`；任一非法整帧拒绝（`ERR{0x0D,0x02}`，原子，一个字段都不改）。`idx` 为 0-based。**这四项不进 flash**：`save_params()` 不保存它们，重启回固件默认值。

### 5.9 `arm.model.*` —— 动力学模型在线导入

```python
probe() -> bool
get_body(idx, timeout=1.0) -> Msg[list[float]]
set_body(idx, vals)              # 需 10 个值
get_jm(timeout=1.0) -> Msg[list[float]]
set_jm(vals)                     # 需 7 个值
status(timeout=1.0) -> Msg[ModelStatus]
get_gravity(q, timeout=1.0) -> Msg[list[float]]
commit(expected_mask)
revert()
```

`ModelStatus`：`override`、`staged_mask`、`dirty`。

写入进 staging 层，不立即生效，判据看 `staged_mask`。`commit(expected_mask)` 才应用，
`revert()` 丢弃。**两者都要求失能态**，已使能时分别回 `ERR{0x32,0x04}` / `ERR{0x37,0x04}`。

`revert()` **只回退 RAM，不动 flash**，三条后果必须知道：

1. flash 里那份导入模型还在，**重新上电会复活**；
2. 此后任何一次 `save_params()` 会把 flash 里那份**一并抹掉**（整扇区擦除，不可恢复）；
3. 回退后 `status().dirty == 1`（RAM ≠ flash），但**别**据此提示"补固化"。

**`set_jm()` 建议永不调用**：它改关节映射（含符号），改错有乱飞风险，
而本机唯一的恢复手段本身也不可逆。

### 5.10 `arm.log.*` —— 300 Hz 控制拍采集

```python
start(n_ticks)
stop()
reader(timeout=1.0, retries=3) -> LogReader
capture(n_ticks, timeout=1.0, retries=3, record_timeout=None) -> list[LogSample]
dump(path, wait=True, timeout=1.0, retries=3, record_timeout=None) -> int
```

`r = arm.log.reader()` 拿到的 `LogReader` 提供：

```python
r.total()                              # 已落盘的拍数
r.wait_for(n_ticks, timeout=None, poll=0.05) -> int
r.read_all() -> bytes
r.samples() -> list[LogSample]
r.iter_chunks() -> Iterator[bytes]
r.total_bytes                          # 属性
```

`LogSample`：`tick`、`q_ref`、`dq`、`tau`。
常量：`LOG_MAX_SAMPLES = 2400`（约 8 s @300 Hz，记满自停）、`CTRL_HZ = 300`——两者都在 **`litearm.log`**。与 `LogSample` / `LogReader` / `parse_samples` 不同，它们**没有**在包级再导出，所以 `litearm.LOG_MAX_SAMPLES` 会抛 `AttributeError`。

`reader()` 按固件游标分块读回，掉帧自动重试。`dump()` 落盘原始字节流。

### 5.11 `arm.diag.*` —— 固件自检

```python
kin_bench(timeout=8.0) -> Msg[KinBenchResult]
```

`KinBenchResult`：`raw`、`timings`、`link`，以及 `crc_errors`、`reply_dropped`、
`can_tx_fail`、`loop_max_kcycle`、`loop_overruns`、`rx_fifo_lost_motor`、
`rx_fifo_lost_bridge`、`gsusb_ring_drops`；固件 1.14.4 新增 `reg_requests`、
`reg_replies`、`reg_rx_rejected`、`reg_save_aa`、`cmode_unseen` 与
`rx_status_counts`（`rxs0..rxs6` 逐轴合法状态帧计数）。

它是回链路诊断计数的唯一来源，但**计数器全 0 可能是根本没读到**，
见[排障 §11](../TROUBLESHOOTING.zh-CN.md#11-kin_bench-的计数器全是-0)。

### 5.12 固件升级（DFU）

```python
enter_dfu(timeout=0.3) -> None
```

唯一的终端态操作，免探针进 ROM bootloader。

- 两段式：`ACK{0x15}` 只表示已登记，还要等设备真的从 CDC 上消失。
- 使能中本地拒绝（跳转会停 TIM3，电机 100 ms 松开）。
- 成功后本 `Arm` 不可再用：所有入口抛 `ArmIsInDfuError`，`close()` 例外。
- 设备重新枚举成 `0483:DF11`，烧完固件新建一个 `Arm`。
- 超时未消失则抛异常，对象照旧可用。

进 DFU 后不能立刻刷，要等 USB 重新枚举。

### 5.13 参数持久化

```python
save_params() -> None
```

写 flash，不可逆。须先失能（否则 `ERR{0x25,0x04}`）；固件 1.17.0+ 在夹爪 slcan
串口占用共享总线时回 `ERR{0x25,0x06}`，先关闭夹爪串口再保存。

### 5.14 只读属性

```python
params / model / log / diag      # 子对象
last_reset_reason                # "normal" / "iwdg-rst" / None
zero_g_active / zero_g_error

n                                # 关节数
firmware / fw_version            # 版本串 / 元组
min_firmware / q_tol / dq_tol / arrive_frames / move_timeout
bench_model_axis                 # 台架标定轴
```

`last_reset_reason` 常态是 `None`，那是正确行为：开机签名只在真 MCU 复位后发一次，
`reset()` 不会让它重发。

### 5.15 授权与激活

```python
license(timeout=1.0) -> LicenseInfo
activate(*, cust_id, issued, flags=0, mac, timeout=2.0) -> None
```

设备出厂即锁定，直到被激活：`enable()` 回 `ERR{0x10,0x08}`，**其余命令一律照常**，
这样现场仍然可诊断。激活记录**写一次、永不擦除**。

`license()` 读这条记录：

| 字段 | 说明 |
| --- | --- |
| `state` / `state_name` | `0` 未激活、`1` 已激活、`2` 已激活且产线模式 |
| `activated` | `state != 0` |
| `factory_mode` | 产线码位。它**不表示**"已激活"，判断请用 `activated` |
| `ver` | 记录版本 |
| `uid` / `uid_hex` | 12 字节 MCU UID（原始寄存器序）。签发工具要的是 `uid_hex` 这个形态 |
| `cust_id` / `issued` / `flags` | 客户号、签发日 `YYYYMMDD`、标志位 —— 未激活时全为 `0` |

**不要**把 `activated` 当成"这台臂能用"：未激活的臂除 `enable()` 外全部回 `ACK`，
所以一个跳过了使能步骤的跟随环看起来一切正常，直到它试图运动。

`activate()` 提交厂商签发的凭据。`mac` 是 16 字节（两个 SipHash-2-4 标签），由**厂商侧**
签发工具产出；本包既不产生也不需要签名密钥。

- 必须先失能，否则固件回 `ERR{0x3F,0x04}` —— 与 `save_params()` 同一个理由：写 flash 期间电机不得在无监督下保持使能。
- `ERR{0x3F,0x02}` 是**聚合档**：固件把"flags 保留位非 0 / 已经激活过 / MAC 不符 / 密钥非法 / 写或读回失败"全折进它。
- 因此 `activate()` 见到 `0x02` 会**回读一次 `license()`**，只有 state 确实仍是 `0` 才抛 —— ACK 丢失后重发不该被当成失败。
- 判据用 `license()` 而不是 `ACK`：`ACK` 只说明固件收下了帧，读回来的记录才是"已落位"的证据。

### 5.16 `litearm.payload` —— 末端负载辨识

```python
payload.identify(arm, baseline, *, speed=0.3, settle=0.4, frames=25, period=0.04, dq_tol=0.05, move_tol=0.05) -> PayloadResult
payload.apply(arm, result, *, com=True)
payload.sample_hold(arm, *, frames=25, period=0.04, dq_tol=0.05, tau_max=None) -> HoldSample
payload.regressor(arm, q) -> list[list[float]]
payload.gravity(arm, q) -> list[float]
```

`set_payload()` 只是把**你告诉它**的质量写进固件。本模块负责把它量出来：在一组构型上
持位采样，与**空载基线**逐构型相减，解 `Δτ = Y_g(q)·[m, m·cx, m·cy, m·cz]`，得到负载的
质量与法兰系质心。

`identify()` 会**移动机械臂**到基线里的各个构型，并要求臂已使能 —— 它靠固件的位置环持位，
不是靠机械支撑。失能、报故障、或台架（`arm.n != 7`）都会被直接拒掉。

负载上车而固件里还没有对应前馈时，静态下垂常常正好落在到位判据（`q_tol`，0.03 rad）之外，
`movej` 于是走满时间预算报 `MotionTimeoutError`。`move_tol`（0.05 rad）是"实测构型残差在
多大以内还算到位"的口径 —— 本方法用的**始终是实测构型**，落在这一带里的残差不是问题；
超过它才说明真的没走过去（负载太重 / 构型太远）。

**基线是方法的一半，而它不在本函数里测。** 相减才是抵消臂自身模型误差的那一步；绝对法
会把模型误差整体冲进结果。基线用 `Baseline` 存一次、反复复用；`identify()` 只做带载那半边。

```json
{
  "schema": "litearm.payload_baseline.v1",
  "created": "2026-09-16T09:29:53",
  "firmware": "Litearm1.10.0-7J",
  "poses": [[0.0, 0.6, 0.0, -1.0, 0.0, 0.5, 0.0]],
  "q": [[0.0, 0.5999, 0.0, -0.9996, 0.0, 0.5003, 0.0]],
  "tau": [[-0.076, -9.022, -0.417, 3.477, -0.025, 0.375, -0.037]]
}
```

`poses` 是下发目标，`q` 是当时**实测**的构型（重力项按实测构型算，带载下垂让两者差一点点），
`tau` 是持位均值。读用 `Baseline.load(path)` —— 它会核对 `schema`，别的 JSON 一律拒。
手上只有旧脚本的 `noload_baseline.csv` 时，用 `Baseline.from_csv(path)` 转一次即可。

`PayloadResult`：`mass`、`com`、`sigma_mass`、`sigma_com`、`rank`、`cond`、`residual_rms`、
`pose_residual`（逐构型）、`quality`（逐构型力矩峰峰值）、`n_rows`、`poses`、`warnings`，
另有 `ok` 与 `as_dict()`。

**回归矩阵来自固件，不是 PC 侧模型。** `0x39` 能在任意 `q` 上算 `G(q)`，而固件把 payload
以**点质量**复合进 body8，于是 `G(q | payload=(m,c)) − G(q | payload=0)` 正是这个点质量的
重力矩。读五组 payload（`0`、`(m,0)`、再沿法兰各轴各一次）做差即得 `Y_g(q)` 的四列，
与固件递推所用的是同一份模型。

**不要**以为 `identify()` 没有副作用：

- 探针会真的写 `payload`（`0x28`），这会立刻改变控制律正在使用的重力前馈 —— 探针质量取
  `0.02 kg`、力臂 `0.2 m`，幻影力矩 < `0.14 N·m`，且每个探针只存在一个往返的时间；
- 探针前读到的原 payload 在 `finally` 里写回，中途抛错也不会把台架留在幻影负载上；
- 这些写会标 flash dirty（`model.status().dirty`），与手工 `set_payload()` 一样。

`apply()` 写 `set_payload(mass, com)`，并在本地拒掉超出固件钳制范围的值（`mass` 在
`(0, 20]`、`com` 每轴在 `[-1, 1]`）—— 固件是**静默钳制**的，被它改过的值你永远发现不了。

判据看 `ok`（满秩、`sigma_mass` 在 `MASS_TOL = 0.05 kg` 内、质量在可写区间）与
`residual_rms` 对 `RESIDUAL_TOL = 0.5 N·m`。`warnings` 逐条指出越界的判据，质量与质心仍然
照常返回 —— 先打印再决定。质心模长超过 `COM_TOL = 0.3 m` 基本只有一个原因：姿态跨度不够，
把噪声解成了质心。

至少需要**两个不同姿态**：单一姿态下 `Y_g` 的秩只有 3（`m·c` 那三列的像最多 2 维，因为
`g × ω` 恒 ⟂ 重力），质量与质心分不开。完整流程见 `examples/09_payload_identify.py`。

---

### 5.17 故障详情与错误描述

#### 按轴故障原因（固件 1.12.3 起）

```python
from litearm import describe_fault

st = arm.get_state().value
if st.fault_detail_available:          # flags bit11
    d = arm.get_fault_detail()         # CMD_GET_FAULT 0x51
    for axis, reason in d.fault_reasons:
        print(axis, describe_fault(reason).title)
```

`get_fault_detail()` 返回 `FaultDetail`：

| 字段 | 说明 |
| --- | --- |
| `fault_tick` | 最近锁存的控制拍；`0` = 无锁存 |
| `fault_cause` | 锁存当拍 `flags` 低 6 位快照（原始位图，不翻译） |
| `fault_reason` | 每轴原因码（`FAULT_R_*`；`0` = 未锁存） |
| `drop_hold_reason` | 整臂掉线刚性持位原因：`0` / `1`(CAN 丢失) / `2`(电机自保护) |

**版本差异：**

- **1.12.2**：原因塞在 161B 状态帧尾部，`RobotState.fault_reasons` 可用。
- **1.12.3**：状态帧回到 153B，原因改走 `0x51`；`RobotState.fault_reasons` **恒为空**，
  必须用 `get_fault_detail()`。
- **旧固件**：`fault_detail_available` 恒 `False`；若强调查询，回 `ERR{0x51,0x00}`，
  抛 `UnsupportedByFirmwareError`。

#### 错误码文案

```python
from litearm import describe, describe_fault, describe_exc
```

| 入口 | 输入 | 说明 |
| --- | --- | --- |
| `describe(cmd, code)` | 固件 `ERR` 的二元组 | 命令名 + 通用码义 + 处置 |
| `describe_fault(reason)` | `FAULT_R_*` | 按轴故障原因 + 原因 + 处置 |
| `describe_exc(exc)` | 任意异常 | 沿 `__cause__` / `__context__` 找结构化来源 |

三者都返回 `ErrorText`：`code` / `title` / `cause` / `action`。
码形如 `2B-02`（命令-码）、`FF-01`（故障原因）、`E-03`（本地错误）；
**未登记的码也会渲染**，不会空白。

`CommandRejectedError` 另有可编程字段 `.cmd` / `.code`。本地守卫用
`ZeroGActiveError(E-17)` / `CartInFlightError(E-18)` 区分“状态不允许”与“参数非法”。

---

## 6. 异常

全部继承 `LiteArmError`。

```python
from litearm import (
    LiteArmError, NotConnectedError, ForkedSessionError, TransportError,
    FirmwareMismatchError, InvalidCommandError, MotorFaultError,
    MotionTimeoutError, IKError, CommandRejectedError, UnsupportedByFirmwareError,
    CartesianPlanError, MotionSupersededError, CartReplyLostError,
    ArmIsInDfuError,
)
```

| 异常 | 何时抛 |
| --- | --- |
| `NotConnectedError` | 未连接时调用，或 `close()` 之后调用 |
| `ForkedSessionError` | 子进程里使用继承来的会话（`NotConnectedError` 子类），零下发 |
| `TransportError` | 串口读写失败，或帧 CRC 校验不过 |
| `FirmwareMismatchError` | 固件不符合命名约定，或低于下限 |
| `InvalidCommandError` | 参数非法（长度、越界、类型），大多在本地就拦下 |
| `MotorFaultError` | 状态帧出现 FAULT 标志或 EMERGENCY |
| `MotionTimeoutError` | 运动在 `move_timeout` 内未到位 |
| `IKError` | 反解失败 / 目标不可达 |
| `CommandRejectedError` | 固件明确回 `ERR`，带 `.cmd` / `.code` |
| `UnsupportedByFirmwareError` | 固件没实现这条命令（`code == 0x00`），是 `CommandRejectedError` 的子类 |
| `CartesianPlanError` | 固件规划被拒。直挂 `LiteArmError`，**不**继承 `InvalidCommandError` |
| `MotionSupersededError` | 笛卡尔请求被新请求取代，是预期内的接管，不是失败 |
| `CartReplyLostError` | `0x4E` 应答丢失，结局未知 |
| `ArmIsInDfuError` | 本 `Arm` 已把设备交给 ROM bootloader，终端态 |

`except InvalidCommandError` 不覆盖 `CartesianPlanError`，固件回的是规划结果，
不是命令被拒绝。

错误码 `ERR{cmd, code}` 里 `code == 0x00` 恒表示固件没有这条命令。
可读文案与结构化解析（`describe` / `describe_fault` / `describe_exc`）见 §5.17。

---

## 7. 注意事项

1. **臂绝不能飞出去。** 这是硬线，也是每次安全改动的验收判据。
2. **子进程不能用继承来的会话**，fail-closed，零下发。父进程必须先释放端口。
3. **`movej` 返回 ≠ 停稳**，残差约 0.012 rad，在 `q_tol` 内。
4. **`movej` / `movej_sync` 不校验关节限位**，发之前自己比对。
5. **`disable()` 之后臂不再被托住。**
6. **`save_params()` 没有撤销。**

### 不可逆命令：不要在标定过的臂上执行

下面四条会覆盖或抹掉该台设备逐台辨识的动力学模型，唯一解锁方式是在一台没有标定价值的板子上做：

| 命令 | 入口 |
| --- | --- |
| `0x25` | `save_params()` |
| `0x32` | `arm.model.commit()` |
| `0x36` | `arm.params.reset_factory()` |
| `0x37` | `arm.model.revert()` |

`model.set_jm()` 建议永不调用，改错关节映射有乱飞风险，而没有可依赖的退路。

压测 CAN 链路只开 `candump`（只读），绝不 `cangen`：`can0` 就是电机总线。

尚未验证的部分见[排障指南 §16](../TROUBLESHOOTING.zh-CN.md#16-尚未验证的部分)。

---

## 8. 架构

每个会话在 `connect()` 时起一条后台读线程（`litearm-reader`，daemon）。
它是全包唯一碰传输层读口的地方，只做两件事：**把帧投递到该去的队列、死了要响亮。**

```text
一条读线程：  帧来了 → 按 (帧号, 回显码) 放进对应的队列
其余所有人：  发命令 → 在自己那几条队列上等
```

帧的归属由它落在哪条队列决定，不由线程决定。`ACK{0x10}` 与 `ACK{0x11}` 天然落在两条队列，
所以并发命令不会互吃应答。`RSP_STATUS`（100 Hz 连续流）不进队列，它进单槽 + 到达序号。

两条规矩：**读线程只投递不判定**；**读线程死了要响亮**，异常存进 `_reader_error`
唤醒所有等待者，绝不静默退出。

代价是每个会话多一条线程，这也是子进程不能继承会话的原因。

不解决的：线上没有请求 id，两条完全相同的命令并发时无法配对；固件只装一条待执行的
笛卡尔规划，所以笛卡尔并发深度是 1。

### 文件

```text
src/litearm/
  _protocol.py     帧编解码 + 命令/应答常量 + 状态帧解析 + 命令覆盖契约
  transport.py     pyserial CDC 读写 / 自动发现
  state.py         RobotState / JointState
  errors.py        异常体系 + 错误码文案
  arm.py           Arm 核心 + 命令行 + 读线程 + fork 守卫
  cart.py          笛卡尔：结果帧配对 + 到位判据
  params.py        arm.params.*
  model.py         arm.model.*
  log.py           arm.log.*
  diagnostics.py   arm.diag.*
  tool.py          工具点 (TCP) 偏移：换算 + 本地 JSON
  payload.py       末端负载辨识（固件探针 + 差分解算）
  _rot.py          旋转 / 位姿纯数学
  testing.py       离线桩（FakeTransport）
```

固件里每条已实现的下行命令都有对应入口，契约落在 `_protocol.COMMAND_COVERAGE`。
跨仓漂移校验在 `tests/test_smoke.py::FirmwareItemSetTest`（需 `LITEARM_FW_DIR`）与
`tests/test_firmware_model_consistency.py`。

---

## 9. 命令行

```bash
litearm-python [--port PORT] [ACTION] [TARGETS...] [--speed SPEED]
python -m litearm ...                 # 等价
```

`ACTION` ∈ `status`（默认）/ `fw` / `enable` / `disable` / `reset` / `emergency` /
`movej` / `home` / `tcp`。

```bash
litearm-python status                          # 只读
litearm-python fw                              # 版本串 + 轴数
litearm-python tcp                             # 当前位姿 + 帧率
litearm-python movej -0.1 0 0 0 0 0 0 --speed 0.3
```

`movej` 要求 `TARGETS` 个数正好等于 `arm.n`；`home` 的 `--speed` 被忽略（固件写死 0.10）。

---

## 10. 测试

仓库随包提供离线测试套件（`tests/`），CI 执行 `python -m pytest -q`。

```bash
pip install -e . pytest numpy
python -m pytest -q
```

跨仓对拍用例（`tests/test_smoke.py::FirmwareItemSetTest` 与
`tests/test_firmware_model_consistency.py`）需 `LITEARM_FW_DIR` 指向固件源码或同级存在
`litearm-stm32` 仓，否则自动 skip。

要写自己的离线测试，用随包发布的 `litearm.testing.FakeTransport` 替换 `SerialTransport`：

```python
import litearm.arm as arm_mod
from litearm.testing import FakeTransport

arm_mod.SerialTransport = lambda port, timeout=0.2: FakeTransport(port="fake", timeout=timeout)
```

这只用于测试，不要在生产代码里改 `SerialTransport`。真机验证需要接臂并自行控制风险；
无人在场时绝不调用 `enter_dfu()` / `reset_factory()`。
