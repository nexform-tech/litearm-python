# litearm-python developer guide

Python SDK for the LiteArm robotic arm, talking straight to the firmware over USB serial.

Real-time control, S-curves and dynamics live in firmware. The optional SDK model adds local
FK/IK/Jacobians and guarded joint PTP using the packaged URDF. A pose is 6 numbers (list or
tuple), and the default install still depends only on `pyserial`.

## Contents

1. [Requirements and install](#1-requirements-and-install)
2. [Quick start](#2-quick-start)
3. [Connection management](#3-connection-management)
4. [The read envelope `Msg`](#4-the-read-envelope-msg)
5. [API reference](#5-api-reference)
6. [Exceptions](#6-exceptions)
7. [Things to watch out for](#7-things-to-watch-out-for)
8. [Architecture](#8-architecture)
9. [Command line](#9-command-line)
10. [Testing](#10-testing)

---

## 1. Requirements and install

- Python **3.9 or later**
- `pyserial >= 3.4` (the only dependency)
- Firmware **`Litearm1.5.0` or later**, version string `Litearm<major.minor.patch>-{7J|1J}`
- Linux needs serial permissions: `sudo usermod -aG dialout $USER`, then log in again

```bash
pip install -e .            # install
pip install -e ".[robotics]" # local kinematics, self-collision and clearance checks
```

When `pip` and `python` point at different interpreters, use `python -m pip`.

---

## 2. Quick start

```python
import litearm as pa

arm = pa.Arm().connect()          # find the port, check the firmware version
arm.enable()                      # the arm must be enabled before it moves
arm.movej([0.1, 0, 0, 0, 0, 0, 0], speed=0.3)
print(arm.get_tcp().value)        # read the payload via .value, see §4
arm.close()
```

When `connect()` returns, the handshake is done and `arm.n` / `arm.firmware` are available.

Every session carries a read thread, so **you must `close()` it**; `with` does that for you:

```python
with pa.Arm().connect() as arm:
    print(arm.get_state().value.q)
```

Every `arm` in the sections below refers to this connected session object; the snippets show
only the steps that section is about.

A child process cannot inherit the session, see
[README](../README.md#multiprocessing-a-forked-child-must-not-use-an-inherited-arm).

---

## 3. Connection management

```python
Arm(port=None, *, transport_factory=None, min_firmware=MIN_FW,
    q_tol=0.03, dq_tol=0.10, arrive_frames=3, move_timeout=15.0)

connect(port=None) -> Arm
close() -> None
disconnect() -> None                 # alias for close()
reconnect(port=None) -> Arm          # close() then connect()
__enter__()                          # with support
__exit__(*exc)                       # returns False, never swallows
__del__()                            # last-resort cleanup
```

### Constructor arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `port` | `None` | Serial port path. `None` auto-discovers the arm CDC interface (`bInterfaceNumber` 1 / `...&MI_01`), never the gripper interface (3 / `...&MI_03`) when interfaces can be determined; a single candidate with an undetermined interface keeps the legacy fallback. An explicit `port` is remembered across `reconnect()`. The SDK reads **no** environment variables; `LITEARM_PORT` is used only by `examples/_common.py` |
| `transport_factory` | `None` | Inject a transport (tests), needs a placeholder `port` too |
| `min_firmware` | `(1, 5, 0)` | Lower bound of the version gate |
| `q_tol` | `0.03` | Arrival criterion: joint angle tolerance (rad) |
| `dq_tol` | `0.10` | Arrival criterion: joint velocity tolerance |
| `arrive_frames` | `3` | Arrival criterion: consecutive frames required |
| `move_timeout` | `15.0` | Motion timeout (s) |

Auto-discovery never guesses. Dual-entry firmware exposes two `1d50:606f` CDC ports — arm on
interface 1, gripper/slcan on interface 3 — and only the arm port is selected automatically. If
several candidates remain and no single interface-1 port can be isolated (multiple boards, or
interfaces that cannot be determined), `find_cdc_port()` returns `None` and `connect()` raises —
pass `port` explicitly. A single candidate whose interface cannot be determined keeps the legacy
fallback and is returned (old single-CDC firmware). Single-CDC firmware behaves as before.
An explicit `connect(port)` target is remembered and reused by `reconnect()` / `close()` +
`connect()`; an auto-discovered session (`port=None`) re-discovers on reconnect.

### Port discovery APIs

```python
find_cdc_port() -> Optional[str]
usb_interface_number(port, *, windows_map=None) -> Optional[int]
```

Both are re-exported from the package top level (`litearm.find_cdc_port`,
`litearm.usb_interface_number`); `litearm.arm.find_cdc_port` remains importable for backwards
compatibility.

`find_cdc_port()` keeps only `1d50:606f` candidates with a non-empty `.device` and returns the
unique interface-1 port. It returns `None` for: no board; only gripper interface 3; several
candidates that are ambiguous (multiple interface-1 boards, multiple unknown interfaces, a
known/unknown mix, or a probe exception); missing pyserial / `comports()` failure or unusable
enumeration result. Exactly one candidate with an unknown interface is returned as the legacy
fallback. Bad port objects (attribute access raising) are skipped instead of raising.

`usb_interface_number(port, *, windows_map=None)` accepts a device string or a
`ListPortInfo`-like object (`.device`, `.location`, `.hwid`). It is a **generic** helper and
does **not** check VID/PID; filter `1d50:606f` yourself when you need this board. Priority:

| Platform | Order |
| --- | --- |
| Linux | `realpath` the device path (symlinks such as `/dev/serial/by-id/...` and udev aliases work), then `/sys/class/tty/<tty>/device/bInterfaceNumber` (hex); unreadable/invalid → `None` |
| Windows | registry `Enum\USB\VID_1d50&PID_606f&MI_xx\*\Device Parameters\PortName` → COM match (case-insensitive, `COM5` or `\\.\COM5`); conflicting interface numbers for one COM (ghost/stale instances) drop that COM; then `.location` `:x.<N>` (decimal, 0–255); then delimiter-guarded `.hwid` `MI_xx` (hex) |
| Other | `None` |

`windows_map` injects an already-read `{COM: interface}` map so batch callers avoid re-reading
the registry; `find_cdc_port()` reads it once per call.

### Compatibility with firmware 1.17.0+

Firmware `1.17.0` exposes arm CDC on interface 1 (`MI_01`) and gripper/slcan CDC on interface 3
(`MI_03`). SDK `1.8.0+` selects interface 1 safely. Older SDKs (`<= 1.7.x`) pick the first
`1d50:606f` port and may select the gripper interface on `1.17.0+`; upgrade or pass `port`
explicitly. `1.8.0` remains compatible with firmware `>= 1.5.0` (old single-CDC firmware works
as before). Host packages that enumerate `1d50:606f` themselves — `litearm-cpp`,
`litearm-studio`, `litearm-ros2`, `litearm-teleop-isomorphic`, `pylitearm_stm32`,
`litearm-tool-stm32-slcan` — need synchronized interface-aware releases; gripper slcan requires
`litegrip-python[serial] >= 1.4.0`.

### Session methods

| Method | Caveat |
| --- | --- |
| `connect()` | Idempotent. Any failing step **closes the link before raising**, so no half-open session is left behind |
| `close()` | Idempotent. Stops the read thread, then closes the transport. Every entry point afterwards raises `NotConnectedError` |
| `reconnect()` | Starts a new session: the read thread restarts and `Msg.hz` resets |

Module constants: `litearm.MIN_FW`, `litearm.FIRMWARE_PREFIX`.

### Firmware version convention

`firmware` returns `Litearm<major.minor.patch>-{7J|1J}` (for example `Litearm1.8.0-7J`).

| Firmware | Result |
| --- | --- |
| `Litearm1.5.x-*` or later | Accepted |
| `Litearm1.4.x-*` or earlier | `FirmwareMismatchError` |
| Anything else | `FirmwareMismatchError` |

---

## 4. The read envelope `Msg`

These 12 "read one frame" getters return `Msg[T]`:

| # | Entry point | Frame |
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
    value: T          # the payload (None if no frame could be obtained)
    hz: float         # average arrival rate of this frame kind in this session
    timestamp: float  # local time.monotonic() of the latest frame (0.0 if never seen)
```

`hz` is the average rate since the first frame of that kind arrived in this session, and it is
**`0.0` with fewer than 2 samples**.

- Passive streams (`RSP_STATUS`, 100 Hz): converge to about 100 after two or three frames; an idle link does not make it decay.
- The 4 request/response getters: one call yields one frame, so **the first call is always `hz == 0.0`**.
- `diag.kin_bench()` is **not** in that group: its reply is **three consecutive frames**
  (timing + LINK + per-axis LINKS; older firmware sends 1–2 frames and the short timeout
  covers it), so `hz` is meaningless on it.
- `reconnect()` resets it.

The 4 request/response getters are `params.get_joint_param`, `model.get_body`, `model.get_jm` and
`model.get_gravity`; from the second call on, `hz` reports **your own polling rate**. For
`diag.kin_bench()` the numerator is inflated by the split frame while the denominator is still
the call interval, so read `timestamp` to tell whether a frame ever arrived.

**`hz == 0.0` and `timestamp == 0.0` mean no frame of this kind has ever arrived**, not a slow
link.

### Entry points that do not return `Msg`

- `move_*` and `home()` — they return an action result (`RobotState` / `CartPlan`)
- `n` / `firmware` / `last_reset_reason` / `zero_g_active` — no frame at all
- `ik()` — a computation request
- `get_ff_mask()` returns a bare `int`; `params.all_joint_params()` returns `list[JointParam]`
- `license()` returns a bare `LicenseInfo` (see §5.15): no firmware-initiated traffic to measure, so `hz` is your own polling rate
- `get_fault_detail()` returns a bare `FaultDetail` (see §5.17): a request/response fault
  snapshot, again with no firmware-initiated traffic

### `RobotState`

```python
get_state(refresh=False, timeout=0.5) -> Msg[Optional[RobotState]]
get_status_now(timeout=0.5)           -> Msg[RobotState]
```

| Field | Meaning |
| --- | --- |
| `mode` / `mode_name` | Current mode |
| `flags` / `flag_names` | Flag bits and their names |
| `seq` | Arrival sequence number, for telling whether the stream is still moving |
| `joints` | `list[JointState]` |
| `joint_fault` | Per-axis drop-out bitmap |
| `fault_reason` / `drop_hold_reason` | Carried **only by the 1.12.2 161-byte frame**; always empty on 1.12.3 — use `get_fault_detail()` (see §5.17) |

Derived properties: `n`, `enabled`, `cart_busy`, `q`, `dq`, `tau`, `fault_axes`, `fault_reasons`,
`faulted`, `fault_detail`, `fault_detail_available`, `drop_hold_inferred`.

`JointState`: `q`, `dq`, `tau`, `t_mos`, `t_coil`, `err`.

`get_status_now()` **actively sends a `GET_STATUS`**, unlike `get_state()` which only consumes
the passive stream — that makes it useful for confirming the link is alive.

`get_status_now(timeout=0.0)` is **not** a non-blocking poll; it means **return the current
cached value immediately**. It raises `MotionTimeoutError` if this session has not received a
single state frame yet.

---

## 5. API reference

A pose is 6 numbers: 3 of position (m) plus 3 of orientation (rad, RPY). Lists and tuples both
work.

```python
pose = [0.30, 0.0, 0.35, 3.1416, 0, 0]

arm.move_p(pose)
```

A "3 position values + 3×3 rotation matrix" pair is accepted too:

```python
arm.move_p(([0.30, 0.0, 0.35], [[1, 0, 0], [0, 1, 0], [0, 0, 1]]))
```

Return types are not uniform; each entry point's docstring states which one it uses:

| Return type | Entry points |
| --- | --- |
| `Msg[...]` | The 12 "read one frame" getters above |
| `RobotState` | `movej` `movej_sync` `move_p` `home` |
| `CartPlan` | `move_l` `move_c` `move_path` |
| `list[float]` | `ik` |

### 5.1 Life / safety

```python
enable(attempts=12)
disable()
emergency_stop()
reset()
clear_faults()
set_motion_mode(mode)
park()
```

| Method | Caveat |
| --- | --- |
| `enable(attempts=12)` | Enables all joints. Retries are whitelisted: **only `(0x10, 0x03)` is retried**. ⚠ **It returns before the state stream confirms it** — measured **2.0-3.1 ms** to return against **17.6-48.5 ms** for `get_state().enabled` to turn true (n=11; an earlier run on the same unit read 7.0-7.8 ms — state-dependent, but always several frames), so `enable(); get_state().value.enabled` reads `False` and means nothing. **Poll until it flips** — a fixed ~10 ms wait is not enough |
| `disable()` | Cuts the position loop. The arm is no longer held. Unlike `enable()` it has **no long lag** — measured 2.9-3.1 ms to return against 3.0-3.1 ms for `enabled` to read `False`. A single immediate read can still return the previous frame (≤1 status frame), so poll if the answer matters |
| `emergency_stop()` | Single frame, one-way, does not read state — the only entry point with no preconditions |
| `reset()` | A software state reset, **not an MCU reboot**; the same object stays usable |
| `clear_faults()` | Clears RAM fault bits only, does not write flash |
| `set_motion_mode(mode)` | The firmware only accepts `0`; anything else raises `InvalidCommandError` locally |
| `park()` | Equivalent to `set_motion_mode(0)` |

### 5.2 Joint motion

```python
movej(q, speed=1.0) -> RobotState
movej_sync(q, speed=1.0) -> RobotState
move_js(q, dq=None, tau_ff=None) -> None
home(*, timeout=None) -> RobotState
```

| Method | Caveat |
| --- | --- |
| `movej(q, speed=1.0)` | Single shot: the firmware plans an S-curve, completes it and holds position. `speed` ∈ `0..1`. **Joint limits are not checked** — an out-of-range target is clamped and still travels the full stroke |
| `movej_sync(q, speed=1.0)` | Synchronised point to point, all axes arrive together |
| `move_js(q, dq=None, tau_ff=None)` | Low-level joint stream, bypasses planning. `dq` is a velocity reference, not a limit; the caller must resend at ≥10 Hz |
| `home(*, timeout=None)` | Go home. **Requires `enable()` first**, otherwise `ERR{0x2A,0x03}`. `timeout` is keyword-only; the firmware hard-codes the speed at 0.10 and rejects `speed`. The firmware **does** allow homing from a pose beyond the soft limits or against an end stop |

`home(speed=0.3)` raises `TypeError`; write `arm.home()` or `arm.home(timeout=30.0)`.

### 5.3 Cartesian motion

```python
move_p(pose, speed=1.0, pos_tol=0.006, rpy_tol=0.03) -> RobotState
move_l(pose, speed=1.0, wait=True) -> CartPlan
move_c(pose_start, pose_via, pose_goal, speed=1.0, wait=True) -> CartPlan
move_path(poses, speed=1.0, wait=True) -> CartPlan
poll_cart() -> Optional[CartPlan]
set_speed(percent)
```

All planning happens in the firmware; the PC sends points and receives a `0x4E` result frame.

| Method | What the tool travels along |
| --- | --- |
| `move_p(pose)` | Joint-space interpolation, point to point, **not a straight line** |
| `move_l(pose)` | A straight line (linear position + spherical orientation interpolation) |
| `move_c(start, via, goal)` | An arc (three points define the circle; the orientation of `via` is ignored) |
| `move_path(poses)` | Visits several waypoints in turn, **sharp corners** |

| Method | Caveat |
| --- | --- |
| `move_p` | Accepts a single pose only; a sequence raises `InvalidCommandError`. Arrival is judged by TCP tolerance. ⚠ Firmware 1.10.2+ has an **IK jump gate** (a solution differing by >0.35 rad is rejected); on IK failure/rejection the firmware ACKs then sends a late `ERR{0x02,code}`, which the SDK consumes and raises immediately as `CommandRejectedError` (older firmware sends no ERR and still times out). For short-range jogging; use `move_l` / `move_path` for distant targets |
| `move_l` / `move_c` / `move_path` | Return a `CartPlan`. `wait` decides **only** whether to wait for the arm to *stop*: `wait=True` (default) blocks until it has settled and fills `settled` / `q_final` / `settle_err_rad`; `wait=False` returns as soon as the firmware's plan reply arrives — the arm is still moving and those three fields are left as "not waited for", **not** as "did not arrive". **Both block until that reply**; `wait=False` is not a non-blocking call |
| `move_c` | `start` must match the measured TCP at call time (tolerance 6 mm / 0.03 rad); write `arm.get_tcp().value`. A mismatch is checked **locally** and raises `InvalidCommandError` — the `CartesianPlanError` above is for the firmware's own rejections (err 1/2/3). ⚠ The collinear check (`err=2`) has a **scale threshold**: three collinear points 20 mm apart are accepted and planned; 100 mm apart is rejected |
| `poll_cart()` | Reads only the collector's unclaimed queue, does not touch the link. ⚠ **It is not how you collect a `wait=False` result** — there is none to collect: both `wait` values consume the reply before returning, so `poll_cart()` returns `None` after them. Its one real use is recovering the result of a call whose **ACK timed out** (`MotionTimeoutError`) and which therefore left its token unclaimed |
| `set_speed(percent)` | A global, **persistent** governor. `percent` is an **integer percentage 0..100** — `set_speed(1)` means **1% speed**, not "full speed"; it is not the same thing as the per-trajectory factor in `movej(speed=0..1)` |

Capability boundaries: no corner blending, no pre-flight preview, and the speed pre-check exists
only inside the firmware.

Failures raise `CartesianPlanError` and reject the whole move — the arm does not budge:
`err=1` no IK solution / `err=2` three collinear points / `err=3` over capacity, unreachable.

### 5.4 Pose / kinematics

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

| Method | Caveat |
| --- | --- |
| `get_tcp()` | The **flange** (`ee_link`) pose from firmware forward kinematics, 6 numbers. Never affected by `set_tcp_offset()` |
| `get_tool_tcp()` | The same pose with the tool offset applied — where the tool point actually is |
| `ik(pose, q_seed=None)` | Inverse kinematics. It may return another equally valid branch, so a result far from `q_seed` is not necessarily an error |
| `kinematics.fk/ik/jacobian` | SDK-local calculations using the packaged URDF; no firmware IK/FK command is sent. `frame="tool"` applies the current TCP offset |
| `kinematics.move_pose()` | Local continuation IK plus full joint-line preflight, then exactly one `CMD_MOVE_J_SYNC 0x07` |
| `set_tcp_offset(xyz, rpy)` | Declares where the tool point sits. See below: this is a host-side layer, not a firmware feature |

`Arm.ik()` and `get_tcp()` remain firmware-remote APIs. `arm.kinematics.*` explicitly selects
the SDK-local model, while `litearm.exact_ik.exact_task_velocity()` is differential velocity IK.

`move_pose()` requires an enabled, fault-free arm outside zero-gravity and Cartesian planning.
It reads the STM32 runtime soft limits and samples the actual joint line at at most 0.02 rad,
checking a 0.01 rad limit margin, self-collision/non-adjacent-link 5 mm clearance, and
`sigma_min >= 0.05`. It replans once if the start drifts over 0.03 rad and rejects a second
drift. Non-finite values, model errors, and unavailable distances all fail before a motion frame
is sent. This protects against **self-collision only**, not benches, people, or external obstacles.

The IK position/orientation residuals report numerical solver convergence; they are not a promise
of physical arrival accuracy. `move_pose()` ultimately waits with the same joint-space criteria as
`movej_sync` (`q_tol`, `dq_tol`, and `arrive_frames`), so encoder, tracking, calibration, and firmware
arrival tolerance remain in the final TCP error. Use `kinematics.fk(returned_state.q)` to evaluate
the measured final pose when accuracy matters. Hardware review observed roughly 0.7-1.1 mm TCP
error for 2-10 mm test moves; that measurement is informative, not a universal specification.

#### Tool point (TCP) offset

The firmware has no tool frame: `get_tcp()` is the `ee_link` FK, and `move_*` / `ik()` take —
and judge arrival against — flange poses. `set_tcp_offset()` adds the missing layer on the host:

```python
arm.set_tcp_offset((0.0, 0.0, 0.18))                 # 18 cm along the flange +z, metres
print(arm.tcp_offset.xyz)                            # (0.0, 0.0, 0.18)
print(arm.get_tcp().value)                           # flange — firmware truth, unchanged
print(arm.get_tool_tcp().value)                      # that pose plus the offset
arm.move_p((0.48, 0.0, 0.35, 0.0, 1.5707963, 0.0))   # tool pose in, flange pose on the wire
```

- `xyz` is in metres and `rpy` in radians, both in the **flange frame** (`ee_link`) — the same
  frame as `payload_com`. Change both when you change the tool.
- With an offset set, `move_p` / `move_l` / `move_c` / `move_path` / `ik()` interpret their poses
  as **tool** poses. That includes `move_c`'s `start`-versus-measured-TCP check and `move_p`'s
  arrival test, so a tool-space `start` is accepted. `get_tcp()` keeps returning the flange.
- The default `(0, 0, 0)` means "control the flange": every entry point then behaves
  byte-identically to a build without this feature.
- It lives in **this process only** — nothing is written to the firmware (there is no command for
  it). `save_tool()` / `load_tool()` persist it in `~/.config/litearm/tool.json`
  (`$LITEARM_TOOL_FILE` overrides the path). `load_tool()` restores the offset only; it never
  re-sends the stored payload, because that powers the motors.
- The weight of the tool is a **separate** setting: use `set_payload()` (§5.5). Pass
  `payload_mass=` / `payload_com=` to `set_tcp_offset()` to do both in one call.
- **Do not** expect `set_tcp_offset()` to make `movej()` tool-aware — joint targets have no pose
  to convert.

The offset itself has to be measured; this repository ships no routine for that. Put the tool
point on a fixed reference, vary the orientation, and solve from several `get_tcp()` samples
(see [examples/08_tcp_offset.py](../examples/08_tcp_offset.py)). Until that is done, verify the
result before trusting it: a wrong offset moves every cartesian target by the same wrong amount.

### 5.5 Feed-forward / dynamics tuning

```python
set_ff_mask(mask)
ff_preset(preset)                        # 0 / 1 / 2
set_ff_vec(item, values)                 # len(values) must equal n
set_ff_scalar(item, sub, value)
get_ff_vec(item, timeout=1.0) -> Msg[list[float]]
get_ff_scalar(item, sub=0, timeout=1.0) -> Msg[float]
get_ff_mask(timeout=1.0) -> int          # a bare int, not a Msg
set_gravity_scale(gs)                    # length = n
set_inertia_scale(isc)                   # length = n
set_drag_gain(gains)                     # length = n; per-joint drag-friction gain (0x26 item16)
get_drag_gain(timeout=1.0) -> Msg[list[float]]
set_payload(mass, com=(0.0, 0.0, 0.0))
set_gravity_vector(g)                    # length 3
```

`get_ff_mask()` returns a bare `int`; call `get_ff_scalar` if you want the envelope.

Item 15 of `set_ff_vec` has only the generic entry point: `15 kd_extra` (a software
derivative damping that cures `movej` start-up ringing). **`kd_extra` must stay 0 for the
wrist joints J5–J7** (factory value `[6,6,6,6,0,0,0]`).

Item **16 of `set_ff_vec` is the per-joint drag-friction compensation gain**
(`drag_gain`, default 0.6 on every joint); the convenience entry points are
`set_drag_gain(gains)` / `get_drag_gain()`.

**Firmware 1.14.3** adds items **17–31 of `set_ff_vec`** (per-joint safety/limit
parameters) and items **32–34 of `set_ff_scalar`** (arm-wide watchdog / feedback-stale /
status-frame rate). They use the same generic entry points — there are no extra
convenience methods:

| item | field | range (per joint) |
|---|---|---|
| 17 | `temp_warning_c` | 60..120 °C |
| 18 | `temp_warning_cycles` | 2..50 ticks (integer) |
| 19 | `fb_stable_frames` | 4..50 frames (integer) |
| 20 | `pos_margin_rad` | 0..0.2 rad |
| 21 | `pos_recover_band_rad` | 0.05..0.5 rad |
| 22 | `overspeed_factor` | 1.1..2.0 |
| 23–26 | `pos/overspeed/follow/motor_err` debounce | 3..20 / 3..20 / 2..20 / 5..50 ticks (integer) |
| 27–28 | `hold_kp_scale` / `hold_kd_scale` | 0.2..2.0 |
| 29 | `zg_drag_kd` | 0.01..1.0 Nm·s/rad |
| 30 | `following_error` | 0.05..2.0 rad (1.14.3 default 2.0 is a measurement placeholder) |
| 31 | `jf_vel_max` | 0.1..that joint's `speed_hw_max` rad/s |

Global items: 32 `watchdog_timeout_s` 0.05..2.0 s, 33 `fb_stale_s` 0.08..0.5 s,
34 `status_rate_hz` **only 100 or 300** (`sub` must be 0). Items 17–31 reject the whole
group on any out-of-range value or non-integer tick/frame value; they are not clamped.
⚠ Item 34 is persisted to flash; the SDK reads the actual rate at `connect()` and tracks
`set_ff_scalar(34, ...)` / `reset_factory()` to compute the per-frame displacement threshold
for arrival checks. If item 32 is lowered below 0.1 s, shorten streaming resend periods and
the zero-G keepalive period (default 0.04 s) accordingly.

Items 12–14 (`zg_kp` / `zg_kd` / `zg_damping`) and items 12–16 of `set_ff_scalar`
(`drag_kd_margin`, `zg_vel_thr`, `zg_engage_*`) were **removed in firmware 1.11.0** together
with the spring-based zero-gravity law; the numbers are retired and the firmware answers
`ERR{cmd,0x02}`. Firmware 1.10.x still accepts them.

**Firmware 1.12.0** also removed item **10 of `set_ff_scalar`** (the former global
`drag_gain`) in favour of the per-joint `0x26` item 16. Both the write and read paths answer
`ERR{0x28,0x02}` / `ERR{0x2C,0x02}`. The flash layout moved to v11, so re-import the model
and parameters after flashing 1.12.0.

**Exact item sets as of 1.14.3+ (unchanged in 1.14.4)** (derived from the firmware source and checked by
`FirmwareItemSetTest` in `tests/test_smoke.py`; set `LITEARM_FW_DIR`):

- `0x26`: **1..11, 15..31** (12..14 removed)
- `0x28`: **1..8, 11, 17, 18, 32..34** (item 9 is reserved for reading `ff_mask` via
  `0x2C`; 10 and 12..16 are removed)
- `0x2B` uses the same set as `0x26`; `0x2C` uses the same set as `0x28`.
  `0x2C` items **19..31** are explicitly rejected (they are per-joint-only items).

⚠ **Item 15 (`kd_extra`) has no sign rejection**: a negative value does not raise, it is
silently clamped to 0. Items 9/10/16 require ≥0 and item 11 requires ≤0 — violating those
is what returns `ERR{0x26,0x02}`.

The item name tables on `Arm` are documentation only, not a validation whitelist:
`FF_VEC_ITEMS`, `FF_SCALAR_ITEMS`, `FF_SCALAR_RO_ITEMS` (only 9). Every item in `1..255` is
passed through and the firmware decides support — this keeps the SDK working against both
firmware generations.

These write RAM; call `save_params()` to persist.

When writing through `set_ff_vec`, **any `NaN` component makes the firmware reject the whole
group** (`ERR{0x26,0x02}`); a magnitude outside the item's range is **silently clamped**
instead of raising.

### 5.6 Hand-guiding

```python
zero_g(period=0.04)              # context manager
zero_g_start(period=0.04)
zero_g_stop(raise_on_lost=False)
```

`zero_g()` is a client-side composition (`zero_g_start` + `zero_g_stop`), not a single command.

```python
with arm.zero_g():
    input("Drag the arm, then press Enter")
```

- Keep-alive is resent by a background SDK thread; `period` must be within `[0.005, 0.10)`.
- Other motion commands are rejected while keep-alive runs; queries are unaffected, and emergency stop / disable are exceptions.
- The exit is asynchronous; the firmware needs a moment after `zero_g_stop()` returns.
- From firmware 1.12.1 on, the post-exit `INIT` hold includes gravity feed-forward, so the arm
  no longer sags by `G/kp`; for a controlled stop at a specific pose, still issue an explicit `movej`.
- If keep-alive breaks on a write failure, the exit raises rather than failing silently.
- The read-only `zero_g_active` / `zero_g_error` report the state.

### 5.7 Passthrough / servo

```python
send_mit(idx, q, dq, kp, kd, tau)
send_mit_all(q, dq, kp, kd, tau)
joint_follow(q, dq, kp, kd)
```

These bypass motion planning, and **the caller must keep them alive**: resend at ≥10 Hz, or the
0.1 s command watchdog drops into fail-soft (reduced stiffness + τ=0) and the arm sags slowly
under gravity.

The five arrays of `send_mit_all` must all have length `n` (checked locally), and they **must be
finite** — a `NaN` / `Inf` makes the **firmware** reject the whole frame with `ERR{cmd,0x02}`.
`send_mit` and `move_js` get the same finiteness check.

`joint_follow` is `send_mit_all` with the feedforward left out of the frame: the firmware
computes `tau_ff = clamp(G(q_measured) + wall, ±tau_max)` on every control tick, so a follow
loop does not spend one `get_gravity()` round trip per tick. Four arrays travel instead of five.

| Array | Meaning |
| --- | --- |
| `q` | Position target. The firmware clamps it to the joint's soft limits |
| `dq` | Velocity reference for the firmware's MIT loop, **not** a rate limit |
| `kp` / `kd` | MIT gains, clamped by the firmware to its own `MIT_KP_MAX` / `MIT_KD_MAX` |

All four arrays must have length `n`, checked locally. Being finite is the firmware's call, as
for the rest of this group.

The firmware slews the position reference toward `q` at the per-joint `jf_vel_max`
(`0x26` item 31). Firmware 1.14.3 defaults it to the joint hardware limit
(6.283 / 6.283 / 5.864 / 5.864 / 20.944 × 3 rad/s); older firmware used
2.8 / 3.4 / 5.0 / 5.0 / 10.0 / 8.0 / 13.0 rad/s. It is separate from the `vel_max` used by
the other motion commands, so a follow session may run faster than `send_mit_all`.

- `enable()` is required: otherwise the accept path answers `ERR{0x08,0x03}`, also when EMERGENCY is latched.
- `ERR{0x08,0x04}` while hand-guiding runs; `ERR{0x08,0x06}` while the drop-hold latch is set. ⚠ `0x08,0x04` is **unreachable from this SDK** when the hand-guiding was started by this client: `zero_g()`'s own guard rejects every other downstream command locally with `InvalidCommandError` **before the frame is sent**. Seeing it needs another host or process to have entered zero-g.
- A firmware that predates this command answers `ERR{0x08,0x00}` — it does not fail silently.
- **Any other motion or stop command ends the session** — the next `movej` or `move_js` takes over.
- The state frame still reports `mode = MOVE_MIT_ALL` **in firmware terms**; the SDK renders mode 5 as **`MIT_ALL`** (`_protocol.MODE_NAMES`), so `state.mode_name == "MOVE_MIT_ALL"` is never true. `send_mit_all` reports `MIT_ALL` as well — the two are **indistinguishable** from the state frame, which is the point: **do not** detect joint following from `state.mode`. (`send_mit` is a different mode, `MOVE_MIT`.)

This group has not been fully verified on hardware, see
[troubleshooting §16](../TROUBLESHOOTING.md#16-not-yet-verified).

### 5.8 `arm.params.*` — per-joint parameters

```python
set_joint_param(idx, kp, kd, tau_max)
set_joint_limits(idx, q_min, q_max)
set_joint_motion(idx, speed_limit, vel_max, acc_max, jerk)
get_joint_motion(idx, timeout=1.0) -> Msg[JointMotion]
get_joint_param(idx, timeout=1.0) -> Msg[JointParam]
all_joint_params() -> list[JointParam]
reset_factory()
```

`JointParam`: `idx`, `kp`, `kd`, `tau_max`, `q_min`, `q_max`.
`JointMotion`: `idx`, `speed_limit`, `vel_max`, `acc_max`, `jerk`.

`set_joint_limits()` writes the per-joint soft limits in RAM; **narrowed values can be persisted
with `save_params()`** (0x25 full-sector erase, requires the disabled state, irreversible).
Without saving, a reboot restores the compile-time defaults. ⚠ **Widening is RAM-only**: the
firmware flash loader clamps `q_min/q_max` back to the compile-time default range
(`apply_loaded`), so widened bounds revert on reboot even if `save_params()` was called.

Firmware 1.14.1 and later **allows widening** (since 1.14.2 each bound is clamped to the
joint's ±PMAX: 12.566 rad for J1/J2, 12.5 for the others), then `q_min < q_max` is required.
Older firmware still narrows only — a widening request (including writing the current values
back) is accepted with an ACK but does not change the value.
`ERR{0x23,0x02}`: NaN / ±Inf, an empty interval after clamping, an out-of-range `idx`, or **the
new interval does not contain the current feedback position** (the `[P2-12]` guard, active even
when disabled). `ERR{0x23,0x03}`: armed, and the axis's current reference or in-flight
trajectory target lies outside the new interval. Read back with `get_joint_param()` to confirm
the actual value (especially after ±PMAX clamping).

**Per-joint motion limits (0x0D/0x0E, RAM-only):**

```python
arm.params.set_joint_motion(idx, speed_limit, vel_max, acc_max, jerk)
m = arm.params.get_joint_motion(idx).value   # JointMotion
```

All four values must be finite and > 0, with `speed_limit <= vel_max <=` that joint's hardware
limit (6.283 / 6.283 / 5.864 / 5.864 / 20.944×3 rad/s), `acc_max <= 1000`, and
`jerk <= 10000`; any invalid value rejects the whole frame (`ERR{0x0D,0x02}`, atomic — no field
is changed). `idx` is 0-based. **These four fields are not in flash**: `save_params()` does not
persist them, and a reboot restores the firmware defaults.

### 5.9 `arm.model.*` — online dynamics model import

```python
probe() -> bool
get_body(idx, timeout=1.0) -> Msg[list[float]]
set_body(idx, vals)              # needs 10 values
get_jm(timeout=1.0) -> Msg[list[float]]
set_jm(vals)                     # needs 7 values
status(timeout=1.0) -> Msg[ModelStatus]
get_gravity(q, timeout=1.0) -> Msg[list[float]]
commit(expected_mask)
revert()
```

`ModelStatus`: `override`, `staged_mask`, `dirty`.

Writes land in a staging layer and do not take effect immediately; judge by `staged_mask`.
`commit(expected_mask)` applies them, `revert()` discards them. **Both require the disabled
state**; while enabled they return `ERR{0x32,0x04}` / `ERR{0x37,0x04}` respectively.

`revert()` **rolls back RAM only — it does not touch flash.** Three consequences you need to
know:

1. the imported model in flash is still there, so it **comes back on the next power cycle**;
2. any subsequent `save_params()` **wipes it as well** (whole-sector erase, unrecoverable);
3. after the rollback `status().dirty == 1` (RAM ≠ flash), but do **not** read that as "needs
   committing".

**`set_jm()` should never be called**: it rewrites the joint mapping (including signs), a
mistake there can make the arm flail, and the only local recovery options are themselves
irreversible.

### 5.10 `arm.log.*` — 300 Hz control-tick capture

```python
start(n_ticks)
stop()
reader(timeout=1.0, retries=3) -> LogReader
capture(n_ticks, timeout=1.0, retries=3, record_timeout=None) -> list[LogSample]
dump(path, wait=True, timeout=1.0, retries=3, record_timeout=None) -> int
```

The `LogReader` you get from `r = arm.log.reader()` provides:

```python
r.total()                              # ticks written so far
r.wait_for(n_ticks, timeout=None, poll=0.05) -> int
r.read_all() -> bytes
r.samples() -> list[LogSample]
r.iter_chunks() -> Iterator[bytes]
r.total_bytes                          # property
```

`LogSample`: `tick`, `q_ref`, `dq`, `tau`.
Constants: `LOG_MAX_SAMPLES = 2400` (about 8 s @300 Hz, stops when full) and `CTRL_HZ = 300`,
both in **`litearm.log`** — unlike `LogSample` / `LogReader` / `parse_samples` they are **not**
re-exported at package level, so `litearm.LOG_MAX_SAMPLES` raises `AttributeError`.

`reader()` reads back in chunks following the firmware cursor, retrying automatically on a
dropped chunk. `dump()` writes the raw byte stream to disk.

### 5.11 `arm.diag.*` — firmware self-test

```python
kin_bench(timeout=8.0) -> Msg[KinBenchResult]
```

`KinBenchResult`: `raw`, `timings`, `link`, plus `crc_errors`, `reply_dropped`, `can_tx_fail`,
`loop_max_kcycle`, `loop_overruns`, `rx_fifo_lost_motor`, `rx_fifo_lost_bridge`,
`gsusb_ring_drops`; firmware 1.14.4 adds `reg_requests`, `reg_replies`, `reg_rx_rejected`,
`reg_save_aa`, `cmode_unseen` and `rx_status_counts` (`rxs0..rxs6` per-axis status counts).

It is the only source of return-link diagnostic counters, but **all-zero counters may mean
nothing was actually read** — see
[troubleshooting §11](../TROUBLESHOOTING.md#11-every-kin_bench-counter-reads-0).

### 5.12 Firmware update (DFU)

```python
enter_dfu(timeout=0.3) -> None
```

The only terminal-state operation: enters the ROM bootloader without a probe.

- Two-stage: `ACK{0x15}` only means registered; you still wait for the device to disappear from CDC.
- Rejected locally while enabled (the jump stops TIM3, motors release within 100 ms).
- Afterwards this `Arm` is unusable: every entry point raises `ArmIsInDfuError`, `close()` excepted.
- The device re-enumerates as `0483:DF11`; after flashing you create a new `Arm`.
- If the device does not disappear before the timeout it raises, and the object stays usable.

You cannot flash immediately after entering DFU; wait for USB re-enumeration.

### 5.13 Persistence

```python
save_params() -> None
```

Writes flash, irreversible. Requires the arm disabled (`ERR{0x25,0x04}` otherwise);
on firmware 1.17.0+ it is also refused with `ERR{0x25,0x06}` while the gripper slcan
serial port owns the shared bus — close the gripper serial port first.

### 5.14 Read-only properties

```python
params / model / log / diag      # sub-objects
last_reset_reason                # "normal" / "iwdg-rst" / None
zero_g_active / zero_g_error

n                                # joint count
firmware / fw_version            # version string / tuple
min_firmware / q_tol / dq_tol / arrive_frames / move_timeout
bench_model_axis                 # bench calibration axis
```

`last_reset_reason` is `None` in normal use, and that is correct: the boot signature is sent
once, only after a real MCU reset, and `reset()` does not make it repeat.

### 5.15 License and activation

```python
license(timeout=1.0) -> LicenseInfo
activate(*, cust_id, issued, flags=0, mac, timeout=2.0) -> None
```

A unit ships locked until it is activated: `enable()` answers `ERR{0x10,0x08}` and every other
command keeps working, so the arm stays diagnosable in the field. The activation record is
written once and is never erased.

`license()` reads that record:

| Field | Meaning |
| --- | --- |
| `state` / `state_name` | `0` not activated, `1` activated, `2` activated with a factory code |
| `activated` | `state != 0` |
| `factory_mode` | The factory bit. It does **not** mean "activated"; use `activated` |
| `ver` | Record version |
| `uid` / `uid_hex` | The 12-byte MCU UID in raw register order. `uid_hex` is the form the issuing tool needs |
| `cust_id` / `issued` / `flags` | Customer number, issue date `YYYYMMDD`, flags — all `0` while unactivated |

**Do not** read `activated` as "this arm is usable": an unactivated arm answers `ACK` to
everything except `enable()`, so a follow loop that skips the enable step looks healthy until it
tries to move.

`activate()` submits a vendor-issued credential. `mac` is 16 bytes (two SipHash-2-4 tags)
produced by the vendor-side issuing tool; this package neither produces nor needs the signing
key.

- The arm must be disabled first, otherwise the firmware answers `ERR{0x3F,0x04}`.
- `ERR{0x3F,0x02}` is an **aggregate code**, not a specific failure.
- Verify with `license()`, not with the `ACK`: only the record read back proves the write landed.

The `0x02` aggregate covers a reserved flag bit, an already-activated unit, a MAC mismatch, a
bad key and a failed write. A resend after a lost `ACK` lands in it too, with the unit already
unlocked, so `activate()` re-reads `license()` on `0x02` and raises only if `state` is still
`0` — which is also what the vendor-side tool does.

Disabling first is the same rule as `save_params()`: flash must not be written while the motors
hold the arm under supervision.

### 5.16 `litearm.payload` — end-of-arm payload identification

```python
payload.identify(arm, baseline, *, speed=0.3, settle=0.4, frames=25, period=0.04, dq_tol=0.05, move_tol=0.05) -> PayloadResult
payload.apply(arm, result, *, com=True)
payload.sample_hold(arm, *, frames=25, period=0.04, dq_tol=0.05, tau_max=None) -> HoldSample
payload.regressor(arm, q) -> list[list[float]]
payload.gravity(arm, q) -> list[float]
```

`set_payload()` writes the mass *you* measured. This module measures it: hold at a set of
configurations, subtract the **empty-load baseline** configuration by configuration, and solve
`Δτ = Y_g(q)·[m, m·cx, m·cy, m·cz]` for the load's mass and centre of mass, in the flange frame.

`identify()` **moves the arm** through the poses of the baseline and needs it enabled — it holds
position through the firmware's position loop, not on a mechanical support. It refuses to run on
a disabled arm, on a faulted arm, or on a bench unit (`arm.n != 7`).

With the load on and no matching feedforward yet in the firmware, static sag often lands just
outside the arm's arrival criterion (`q_tol`, 0.03 rad), so `movej` runs out its budget and
raises `MotionTimeoutError`. `move_tol` (0.05 rad) is how far the *measured* configuration may
miss the target before `identify()` gives up: the method only ever uses measured configurations,
so a residual inside that band is not a problem. A bigger residual means the arm really did not
get there — reduce the load or pick closer baseline poses.

**The baseline is half of the method, and it is not measured here.** Subtraction is what cancels
the arm's own model error; an absolute solve feeds that error straight into the answer. Keep a
baseline from a `Baseline` object and reuse it — `identify()` only does the loaded half.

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

`poses` are the commanded targets, `q` the configurations actually measured (gravity is
evaluated at the measured pose; load sag makes the two differ), `tau` the hold means. Read it
with `Baseline.load(path)` — it checks `schema` and refuses anything else. `Baseline.from_csv(path)`
imports the legacy `noload_baseline.csv` once if that is what you have.

`PayloadResult`: `mass`, `com`, `sigma_mass`, `sigma_com`, `rank`, `cond`, `residual_rms`,
`pose_residual` (per pose), `quality` (per-pose peak-to-peak torque), `n_rows`, `poses`,
`warnings`, plus `ok` and `as_dict()`.

**The regression matrix comes from the firmware, not from a PC-side model.** `0x39` evaluates
`G(q)` at any `q`, and the firmware composites the payload into body 8 as a point mass, so
`G(q | payload=(m,c)) − G(q | payload=0)` *is* that point mass's gravity torque. Five payload
readings (zero, `(m, 0)`, then `(m, c)` along each flange axis) recover all four columns of
`Y_g(q)`, from the same model the firmware recurses with.

**Do not** expect `identify()` to be free of side effects:

- the probes write `payload` for real (`0x28`), which changes the gravity feedforward the control
  law is using — the probe mass is `0.02 kg` at `0.2 m`, so the phantom torque stays below
  `0.14 N·m` for one round trip per probe;
- the payload the probe found is written back in a `finally` block, so a raise mid-probe does not
  leave a phantom load behind;
- the writes mark flash dirty (`model.status().dirty`), exactly as `set_payload()` does.

`apply()` writes `set_payload(mass, com)` and refuses values outside the firmware's clamp ranges
(`mass` in `(0, 20]`, each `com` axis in `[-1, 1]`) — the firmware clamps silently, so a value it
would clip is a value you would never notice.

Judge the result by `ok` (full rank, `sigma_mass` within `MASS_TOL = 0.05 kg`, mass in range) and
by `residual_rms` against `RESIDUAL_TOL = 0.5 N·m`. `warnings` names each criterion that failed;
the mass and COM are still returned, so print them before deciding. A COM whose norm exceeds
`COM_TOL = 0.3 m` is almost always insufficient pose spread, not a real tool.

At least **two different poses** are required: one pose gives `Y_g` rank 3 (the `m·c` block can
only span two dimensions, because `g × ω` is always perpendicular to gravity), so mass and COM
cannot be separated. See `examples/09_payload_identify.py` for the end-to-end flow.

---

### 5.17 Fault detail and error descriptions

#### Per-axis fault reasons (firmware 1.12.3+)

```python
from litearm import describe_fault

st = arm.get_state().value
if st.fault_detail_available:          # flags bit11
    d = arm.get_fault_detail()         # CMD_GET_FAULT 0x51
    for axis, reason in d.fault_reasons:
        print(axis, describe_fault(reason).title)
```

`get_fault_detail()` returns a `FaultDetail`:

| Field | Meaning |
| --- | --- |
| `fault_tick` | Control tick of the most recent latch; `0` = none |
| `fault_cause` | Snapshot of the low 6 `flags` bits at latch time (raw bitmap, untranslated) |
| `fault_reason` | Per-axis reason codes (`FAULT_R_*`; `0` = not latched) |
| `drop_hold_reason` | Whole-arm drop-hold reason: `0` / `1` (CAN lost) / `2` (motor self-protection) |

**Version differences:**

- **1.12.2**: reasons were appended to the 161-byte state frame; `RobotState.fault_reasons` works.
- **1.12.3**: the state frame is back to 153 bytes and reasons moved to `0x51`;
  `RobotState.fault_reasons` is **always empty** — use `get_fault_detail()`.
- **Older firmware**: `fault_detail_available` is always `False`; querying returns
  `ERR{0x51,0x00}` and raises `UnsupportedByFirmwareError`.

#### Error-code text

```python
from litearm import describe, describe_fault, describe_exc
```

| Entry point | Input | Meaning |
| --- | --- | --- |
| `describe(cmd, code)` | a firmware `ERR` pair | command name + generic code meaning + action |
| `describe_fault(reason)` | `FAULT_R_*` | per-axis fault reason + cause + action |
| `describe_exc(exc)` | any exception | walks `__cause__` / `__context__` for a structured source |

All three return `ErrorText`: `code` / `title` / `cause` / `action`.
Codes look like `2B-02` (command-code), `FF-01` (fault reason) and `E-03` (local error);
**unregistered codes still render** instead of going blank.

`CommandRejectedError` also carries the programmable `.cmd` / `.code` fields. Local guards use
`ZeroGActiveError(E-17)` / `CartInFlightError(E-18)` to separate "state does not allow it" from
"invalid argument".

---

## 6. Exceptions

All inherit from `LiteArmError`.

```python
from litearm import (
    LiteArmError, NotConnectedError, ForkedSessionError, TransportError,
    FirmwareMismatchError, InvalidCommandError, MotorFaultError,
    MotionTimeoutError, IKError, CommandRejectedError, UnsupportedByFirmwareError,
    CartesianPlanError, MotionSupersededError, CartReplyLostError,
    ArmIsInDfuError,
)
```

| Exception | Raised when |
| --- | --- |
| `NotConnectedError` | Called while not connected, or after `close()` |
| `ForkedSessionError` | An inherited session is used in a child process (`NotConnectedError` subclass), sends nothing |
| `TransportError` | Serial read/write failure, or a frame fails its CRC check |
| `FirmwareMismatchError` | The firmware does not match the naming convention, or is below the lower bound |
| `InvalidCommandError` | Invalid argument (length, range, type), mostly caught locally |
| `MotorFaultError` | A FAULT flag or EMERGENCY appears in the state frames |
| `MotionTimeoutError` | The motion did not arrive within `move_timeout` |
| `IKError` | Inverse kinematics failed / the target is unreachable |
| `CommandRejectedError` | The firmware explicitly replied `ERR`, carries `.cmd` / `.code` |
| `UnsupportedByFirmwareError` | The firmware does not implement this command (`code == 0x00`), a subclass of `CommandRejectedError` |
| `CartesianPlanError` | The firmware rejected the plan. Hangs directly off `LiteArmError`, and does **not** inherit `InvalidCommandError` |
| `MotionSupersededError` | A Cartesian request was superseded — expected takeover, not a failure |
| `CartReplyLostError` | The `0x4E` reply was lost, outcome unknown |
| `ArmIsInDfuError` | This `Arm` has handed the device to the ROM bootloader, a terminal state |

`except InvalidCommandError` does not cover `CartesianPlanError`; what the firmware returned is
a planning result, not a rejected command.

In `ERR{cmd, code}`, `code == 0x00` always means the firmware does not have this command.
For readable text and structured parsing (`describe` / `describe_fault` / `describe_exc`),
see §5.17.

---

## 7. Things to watch out for

1. **The arm must never fly off.** This is the hard line, and the acceptance criterion for every
   safety-related change.
2. **A child process must not use an inherited session** — fail-closed, nothing sent. The parent
   must release the port first.
3. **`movej` returning does not mean it has settled** — a residual of about 0.012 rad, within
   `q_tol`.
4. **`movej` / `movej_sync` do not check joint limits** — compare against them yourself.
5. **After `disable()` the arm is no longer held.**
6. **`save_params()` cannot be undone.**

### Irreversible commands: do not run these on a calibrated arm

All four overwrite or erase that unit's per-arm identified dynamics model. The only way to be
safe is to do it on a board whose calibration has no value:

| Command | Entry point |
| --- | --- |
| `0x25` | `save_params()` |
| `0x32` | `arm.model.commit()` |
| `0x36` | `arm.params.reset_factory()` |
| `0x37` | `arm.model.revert()` |

`model.set_jm()` should never be called; a wrong joint mapping can make the arm flail, and there
is no dependable way back.

When stress-testing the CAN link, run `candump` (read-only) only, never `cangen`: `can0` is the
motor bus.

What has not been verified is listed in
[troubleshooting §16](../TROUBLESHOOTING.md#16-not-yet-verified).

---

## 8. Architecture

Each session starts one background read thread at `connect()` (`litearm-reader`, daemon). It is
the only place in the package that touches the transport's read side, and it does two things:
**deliver each frame to its queue, and be loud when it dies.**

```text
One read thread:  a frame arrives → file it into the matching queue by (frame id, echo code)
Everyone else:    send a command → wait on their own queues
```

A frame's ownership is decided by which queue it lands in, not by any thread. `ACK{0x10}` and
`ACK{0x11}` land in two different queues, so concurrent commands cannot eat each other's
replies. `RSP_STATUS` (a 100 Hz stream) does not go into a queue; it goes into a single slot
plus an arrival sequence number.

Two rules: **the read thread only delivers, it never judges**; and **the read thread must die
loudly** — the exception goes into `_reader_error`, waking every waiter, never exiting silently.

The cost is one extra thread per session, which is also why a child process cannot inherit the
session.

What it does not solve: there is no request id on the wire, so two identical concurrent commands
cannot be paired; and the firmware holds only one pending Cartesian plan, so Cartesian
concurrency depth is 1.

### Files

```text
src/litearm/
  _protocol.py     frame codec + command/reply constants + state parsing + coverage contract
  transport.py     pyserial CDC read/write / auto-discovery
  state.py         RobotState / JointState
  errors.py        exception hierarchy + error-code text
  arm.py           Arm core + CLI + read thread + fork guard
  cart.py          Cartesian: result-frame pairing + arrival criterion
  params.py        arm.params.*
  model.py         arm.model.*
  log.py           arm.log.*
  diagnostics.py   arm.diag.*
  tool.py          tool point (TCP) offset: conversion + local JSON
  payload.py       end-of-arm payload identification (probe + differential solve)
  _rot.py          pure rotation / pose math
  testing.py       offline stub (FakeTransport)
```

Every implemented downstream command in the firmware has an entry point. The contract lives in
`_protocol.COMMAND_COVERAGE`; cross-repo drift checks live in
`tests/test_smoke.py::FirmwareItemSetTest` (needs `LITEARM_FW_DIR`) and
`tests/test_firmware_model_consistency.py`.

---

## 9. Command line

```bash
litearm-python [--port PORT] [ACTION] [TARGETS...] [--speed SPEED]
python -m litearm ...                 # equivalent
```

`ACTION` ∈ `status` (default) / `fw` / `enable` / `disable` / `reset` / `emergency` /
`movej` / `home` / `tcp`.

```bash
litearm-python status                          # read-only
litearm-python fw                              # version string + axis count
litearm-python tcp                             # current pose + frame rate
litearm-python movej -0.1 0 0 0 0 0 0 --speed 0.3
```

`movej` requires exactly `arm.n` values in `TARGETS`; `home` ignores `--speed` (the firmware
hard-codes 0.10).

---

## 10. Testing

The repository ships an offline test suite under `tests/`; CI runs `python -m pytest -q`.

```bash
pip install -e . pytest numpy
python -m pytest -q
```

Cross-repo tests (`FirmwareItemSetTest` in `tests/test_smoke.py` and
`tests/test_firmware_model_consistency.py`) run when `LITEARM_FW_DIR` points at a firmware
checkout or a sibling `litearm-stm32` tree is present, and are skipped otherwise.

To write your own offline tests, use the shipped
`litearm.testing.FakeTransport` in place of `SerialTransport`:

```python
import litearm.arm as arm_mod
from litearm.testing import FakeTransport

arm_mod.SerialTransport = lambda port, timeout=0.2: FakeTransport(port="fake", timeout=timeout)
```

Use it only in tests; never replace `SerialTransport` in production code. Hardware verification
requires a connected arm and is the operator's responsibility; never call `enter_dfu()` /
`reset_factory()` with nobody present.
