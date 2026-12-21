# Rokae ROS2 Control

## 1. Interfaces

Required hardware interfaces:

* command:
    * joint position
* state:
    * joint effort
    * joint position
    * joint velocity

## 2. Build

Tested environment:

* Ubuntu 24.04 ROS2 Jazzy

```bash
cd ~/ros2_ws
colcon build --packages-up-to rokae_ros2_control --symlink-install
```

### Bundled xCore SDK

The driver and `rokae_shutdown_guard` statically link xCore SDK
`0.7.1.ar_17`. Both Linux architectures (x86_64 and aarch64) use the matching
`libxCoreSDK.a` and `libxMateModel.a` archives plus system zlib.
The bundled `libxMateModel.a` and `libxCoreSDK.so.0.7.1` omit vendor debug
information to keep each file below the 100 MiB GitHub file limit.
Rebuild both targets when changing SDK headers or archives.
All three control modes use the same 1 ms `JointPosition` callback. The driver
does not enable ServoJ or send `CartesianPosition` commands.

### Real-time state ownership

The SDK receives state at a configured 1 ms interval. With
`setControlLoop(callback, 50, true)`, the SDK updates state before each callback;
the driver does not start an additional state-update thread or call
`updateRobotState()` from ROS reads or control-mode changes. The callback reads
position, velocity and effort into local arrays, validates them, and publishes
one mutex-protected snapshot. ROS `read()` only copies that snapshot. The SDK
filter settings, receive timeout and realtime CPU affinity are unchanged.
The obsolete `state_cpu_affinity` hardware parameter is ignored with a warning.

Activation seeds the snapshot from the initial `jointPos()` RPC so that state
is available before the first realtime write. A mode change with no running
move uses a snapshot no older than 50 ms, or queries `jointPos()` by RPC if the
snapshot is missing or stale. A mode change that stops a running move always
queries `jointPos()` after stopping. The driver checks the joint count and
finite positions, then seeds the next move at the measured angles and discards
queued commands from the previous move. If obtaining a valid position after
stopping fails, the driver latches a fault instead of restarting with old commands. Shutdown joins the realtime loop before
invalidating the snapshot and closing state reception.

Deactivation, shutdown, cleanup and activation rollback stop every arm in the
same `startup_group` (default: `default`). The driver first cancels both arms,
joins all realtime workers, and stops/joins all tool communication workers.
It then stops state reception and attempts Idle and power-off for every arm
before disconnecting or releasing any SDK session. Parameter callbacks are
serialized with this sequence. Repeated lifecycle callbacks are supported.
An exception on one arm is logged and does not skip the other arm's cleanup;
failed cleanup returns an error rather than reporting successful deactivation.
A failed stop RPC does not imply a live worker: each tool reports whether its
worker and deferred SDK access have actually ended. For example, ERG32 clears
its transport before the final stop RPC so an RPC exception cannot leave a
destructor that later calls a freed robot. Arms in different startup groups
are not stopped together during normal cleanup.

Every activation first runs `rokae_shutdown_guard --startup-reset` in a separate
process, before creating the driver's SDK connection or powering on. Only an
idle or realtime-controlling robot is accepted for recovery. The helper tries
to stop the previous realtime move, stops state reception, requests Idle and
power-off, verifies both the idle operation state and power-off, then disconnects.
The driver creates a fresh SDK session only after the helper succeeds; it then
performs the normal automatic-mode, RtCommand, state-reception and power-on
sequence. This also handles an abandoned realtime session after a previous
program crashed. It runs on every activation without an extra parameter.

An active non-realtime operation or unknown state refuses recovery. On refusal
the helper exits without SDK stop/disconnect/destructors, because those can
stop another client's motion (the [SDK method documentation](https://docs.rokae.com/docs/SDK--0-7-x-AR/cpp/cpp_method/#disconnectfromrobot)
also specifies that disconnect stops robot motion). Only the helper exits; the controller process
receives an activation error and rolls back its own startup group. A missing
helper, SDK error or 5-second timeout also prevents activation. A timeout leaves
the physical controller state unconfirmed; it is not reported as a successful
power-off. This sequence does not change the pendant's RCI switch, clear alarms
or authorize concurrent clients controlling the same arm.

After successful startup reset, each arm starts an independent process-lifetime
monitor before creating its new SDK connection or powering on. It runs in a
separate session and watches both the owner pidfd and a close-on-exec socket.
It ignores SIGPIPE so losing the ROS launch/terminal log reader cannot stop
emergency power-off while it writes diagnostics.
Owner death (including terminal SIGHUP, SIGKILL, a crash or `_Exit`) invokes
emergency power-off even when no lifecycle cleanup callback ran. The running
monitor has no elapsed-time deadline; it does not diagnose a live process hang
or protect against the entire host/monitor losing power.

On normal cleanup, a bounded group supervisor is armed before retiring the
running monitors, so supervision covers the handoff. The normal cleanup budget
is 3 seconds, including callback
locks, SDK calls, joins and SDK destruction. An unresolved worker or session
also triggers the emergency path immediately; cleanup does not return into
unsafe destructors. The supervisor starts one fresh power-off process per
connected arm, concurrently, with a shared 2-second deadline. It then kills
the controller-manager process using a pidfd, skipping all SDK/thread
destructors. The supervisor also reacts if the controller process dies before
reporting completion. It survives ROS launch signals sent to the original
process group. This abnormal exit affects the entire controller process.

Normal shutdown reads back both `OperationState::idle` and `PowerState::off`
before logging success and releasing SDK sessions. A failed state confirmation
still allows the other arm's power-off attempt, then invokes supervised
emergency shutdown instead of treating an accepted request as verified power-off.

Emergency power-off is best effort: a separate SDK connection may be rejected
or time out. Success is logged only after reading back `PowerState::off`;
failures/timeouts explicitly leave the physical power state unconfirmed.
Install the helper with the library (`lib/rokae_ros2_control/rokae_shutdown_guard`);
it is a required build dependency, not an optional debugging tool. If the
supervisor cannot start, the driver exits without attempting SDK destruction
and reports the failure. Linux pidfd support is required.

## 3. Rokae end-tool RS485 gripper

The hardware plugin can control a gripper joint through the robot end-tool
RS485 Modbus RTU bridge. Add a joint whose name contains `gripper` or `hand`,
then select the protocol with hardware parameters.

AG2F90C/AG2F90D example:

```xml
<hardware>
  <plugin>rokae_ros2_control/RokaeHardware</plugin>
  <param name="arm_ip">192.168.0.160</param>
  <param name="local_ip">192.168.0.233</param>
  <param name="gripper_type">ag2f90_c</param>
  <param name="gripper_slave_id">1</param>
  <param name="gripper_close_pos">9000</param>
  <param name="gripper_max_opening_distance">0.09</param>
  <param name="gripper_configure_xpanel">false</param>
  <param name="gripper_read_interval_ms">500</param>
  <param name="tool_torque">1.0</param>
  <param name="tool_velocity">1.0</param>
</hardware>
```

`gripper_configure_xpanel=false` keeps the current controller/RobotAssist
end-tool 24V and RS485 settings. Set it to `true` only when the robot model and
controller firmware support configuring xPanel RS485 from the SDK.

Supported ChangingTek aliases are `ag2f90_c`, `ag2f90c`, `ag2f90`,
`changingtek90c`, `ag2f90_d`, `ag2f90d`, and `changingtek90d`. The driver uses
the matching feedback register for the C/D variant; `gripper_feedback_reg` can
override it for unusual firmware. Each Rokae hardware instance exposes `tool_torque` and `tool_velocity`.
These are normalized `0.0` to `1.0` values and can be updated at
runtime with `ros2 param set`. AG2F90 maps velocity and torque to registers
`0x0104` and `0x0105`; these, plus acceleration/deceleration registers, can be
overridden with `gripper_velocity_reg`, `gripper_torque_reg`,
`gripper_acceleration_reg`, and `gripper_deceleration_reg`. The AG2F90 command
and state are normalized: `0.0` is closed, and `1.0` is fully open. If a
configured gripper is not connected, the exported state stays at `0.0` instead
of an invalid sentinel value.

### LinkerHand O6 / O7 / L6

`gripper_type` 支持 `linkerhand_o6`、`linkerhand_o7`、`linkerhand_l6`，
也支持短名 `o6`、`o7`、`l6`。通过机械臂末端 RS485 的 Modbus RTU
桥接通信，左右手默认地址分别为 `0x28`、`0x27`。

| 型号 | 主控关节数 | 位置寄存器 | 力矩寄存器 | 速度寄存器 |
| --- | --- | --- | --- | --- |
| O6 / L6 | 6 | 0–5 | 6–11 | 12–17 |
| O7 | 7 | 0–6 | 7–13 | 14–20 |

`FC04` 读取位置，`FC16` 写入位置、力矩和速度。Rokae SDK 单次最多操作
3 个 `int16` 寄存器；O7 每个寄存器区按 `3 + 3 + 1` 分帧，避免越界写入下一区。
O7 的寄存器顺序为 `thumb_joint3`、`thumb_joint2`、`index_joint`、
`middle_joint`、`ring_joint`、`pinky_joint`、`thumb_joint1`，与现有 USB-Modbus
驱动一致。命令和反馈使用 URDF 关节弧度范围，按型号转换到原始值 0–255
（0 为弯曲端，255 为伸直端）；O6 拇指横摆范围区分左右手。

可选参数为 `hand_slave_id`、`hand_configure_xpanel`（默认 `false`）和
`hand_read_interval_ms`（默认 100）。`tool_torque`、`tool_velocity`
使用 0–1 的归一化值。保持 `hand_configure_xpanel=false` 时，需要提前在
RobotAssist 中配置末端供电和 RS485 通信参数。

WCE3 示例（右手 O7，O6 时将两处 `o7` 改为 `o6`）：

```bash
ros2 launch ocs2_arm_controller full_body.launch.py robot:=fiveages_wce3 \
  right_type:=linkerhand_o7 hardware:=real xacro_right_ee_drive_type:=rokae_rs485
```

控制器为 `right_hand_controller`（左手为 `left_hand_controller`），不是
`adaptive_gripper_controller`。RViz 的 `GripperControlPanel` 是共用的开合面板，
也会向灵巧手控制器发送命令。

配置需要包含 7 个机械臂关节，随后是该型号完整的主控手指关节；驱动按名称映射
手指关节，允许手指关节在末尾任意排序。缺失、重复、混合左右手的关节及未知末端型号
会使初始化失败，避免把手指关节计入机械臂自由度。

## 4. Runtime faults and retries

首次启动或主动切换控制模式时，`startMove()` 最多尝试 5 次，失败间隔为 100 ms。
尝试耗尽、实时循环异常/意外停止、实时线程启动失败或状态更新异常后，驱动锁定故障，
尝试停止 SDK 实时运动。之后 `read()` / `write()` 返回 `ERROR`，不再重建控制线程，
也不接受控制参数更新或再次激活。正常停用不清除该故障。

排除故障后需要重启运控进程，重新初始化硬件；驱动不会在故障消失后自动恢复运动。
主动修改 `ctrl_mode` 产生的正常停止和重启仍然保留。

当前为 `JOINT_IMPEDANCE` 模式时，禁止通过参数接口修改 `joint_impedance`，
即使实时控制尚未启动或参数值未变化也会拒绝，且不会调用 SDK 停止或重启运动。
需要先单独切换到 `POSITION`，修改刚度，再切换回 `JOINT_IMPEDANCE`。
同一原子参数请求中同时切出阻抗模式并修改刚度也会被拒绝。
初始化时仍可通过配置指定刚度。

### 笛卡尔阻抗（关节角命令）

`CARTESIAN_IMPEDANCE` 使用控制柜的笛卡尔阻抗，ROS 仍写 7 个关节的
`position` 命令（rad），SDK 每周期发送 `JointPosition`，不上发末端位姿。
原有默认模式仍是 `POSITION`；不选新模式时，不向控制柜下发笛卡尔刚度。

在 AR5 CCS、S2R、W2R 或 WCE3 的 Rokae 真机 profile 中可设置：

```yaml
hardware:
  arm_hardware_driver: rokae
  arm_ctrl_mode: cartesian_impedance
```

和现有的 `joint_impedance` 一样，`cartesian_impedance` 直接写在 Rokae xacro
的硬件块里，不通过 YAML 或 xacro 参数覆盖。生成的 `ros2_control` URDF 为：

```xml
<param name="ctrl_mode">CARTESIAN_IMPEDANCE</param>
<param name="joint_impedance">200,200,200,200,100,100,100</param>
<param name="cartesian_impedance">3000,3000,3000,300,300,300</param>
```

两套刚度独立，只会应用当前模式对应的参数。笛卡尔刚度的六轴顺序为 `[X, Y, Z, Rx, Ry, Rz]`，平移单位 `N/m`、
旋转单位 `N·m/rad`；值必须有限、大于零且不超过对应默认上限。最大值不是
真机调试推荐值；首次验收宜在无接触条件下、按下文方法先设置经设备确认的较低刚度，
先确认目标固件支持关节角输入，并核对 TCP、负载及柔顺方向。启动此模式前，
驱动调用 `setFcCoor(I₄, FrameType::world)`，使用 4×4 单位阵，按原顺序下发刚度数组。
珞石在 xCore `v3.2.1.C224.20261215` 固件中修复了世界坐标系下的力控方向问题。
仅更新 SDK 不会更新控制器固件。请核对控制器版本，并按实际安装方式重新验证各轴
柔顺方向及其与 ROS `arm_base` 的关系，避免沿用旧固件的轴映射。

运行时对各 Rokae 硬件节点分别切换（替换 `/YOUR_ROKAE_NODE`）：

```bash
ros2 param set /YOUR_ROKAE_NODE ctrl_mode CARTESIAN_IMPEDANCE
ros2 run rokae_ros2_control return_to_position --left   # 仅左臂
ros2 run rokae_ros2_control return_to_position --right  # 仅右臂
ros2 run rokae_ros2_control return_to_position --all    # 双臂
ros2 run rokae_ros2_control return_to_position          # 默认双臂
```

从任一阻抗模式切回 `POSITION` 前，请先结束运动任务并停止外部持续发目标。
左右臂分别对应 `ar5_left_system`、`ar5_right_system`，默认与 `/controller_manager`
同命名空间。使用 `-c /robot/controller_manager` 时会查找 `/robot/ar5_left_system`
和 `/robot/ar5_right_system`。三个选项互斥。若节点名称不同，仍可直接指定单个节点，
例如 `ros2 run rokae_ros2_control return_to_position /ar5System`。

双臂模式先检查两侧服务、硬件和关节接口，缺少一侧时退出。脚本按硬件节点短名匹配
`list_hardware_components` 返回的组件，并用 `list_controllers` 查询活动 OCS2 Arm 或 WBC
控制器占用的位置接口。每个组件必须恰好匹配一个控制器的七个位置接口，独立夹爪和
灵巧手接口不计入。自定义硬件节点的短名需与组件名一致。脚本在一次请求中停用需要切换的控制器，保持硬件 ACTIVE。随后并发请求两侧切换，
已经处于 POSITION 的一侧只检查就绪状态。两台控制柜独立执行，不保证同一时刻切换。
全部就绪后统一激活原控制器，重新进入 HOLD。若一侧切换失败，不自动回滚另一侧，
也不自动激活已停用的控制器。

**共享控制器只重启一次。即便指定单臂，另一只手臂、腰部等由同一控制器管理的关节
也会暂停并重新初始化目标**。独立的夹爪控制器不受影响。

驱动拒绝在机械臂位置接口仍被占用时通过参数直接切回 POSITION。释放接口后，
驱动保持切换时的实测位置。命令轮询硬件节点的 `~/position_ready`（`std_srvs/srv/Trigger`），
等待本次 SDK 运动的新反馈进入 read()、位置回写进入 write()，再激活原控制器。
反馈超过 50 ms 视为过期。等待 5 秒仍未就绪时退出，不自动恢复旧目标。
失败后用 `ros2 control list_controllers`、`ros2 control list_hardware_components` 和
`ros2 service call /YOUR_ROKAE_NODE/position_ready std_srvs/srv/Trigger '{}'` 核对状态。
若已处于 POSITION，重复执行命令只检查就绪状态，不会启动已停用的控制器。

`cartesian_impedance` 只能在已选 `POSITION` 时单独修改，不能和模式切换
放在同一参数请求中；ROS 参数与 `joint_impedance` 一样是浮点数组（例如
`'[3000.0, 3000.0, 3000.0, 300.0, 300.0, 300.0]'`），设置本身不会重启运动。
切换前应停止上层轨迹并在确认新模式启动后重新发目标：驱动清理旧缓存，但不会取消上层仍在发布的轨迹。
参数设置成功表示驱动接受请求，不代表控制柜已切换；可检查
`Started Cartesian impedance with joint position commands` 日志，该日志表示
`startMove()` 已被接受。SDK 拒绝设置力控坐标系、设置刚度或启动时，按现有有界重试及故障锁定
机制处理，不静默降级到位置控制。

## 5. Load Configuration

The plugin applies an xCoreSDK `setLoad()` setting when it initializes the
real-time motion controller. The default load is zero for every gripper type
and for configurations without a gripper. Configure identified load data
explicitly in hardware parameters. For an AG2F90 with the currently identified
values:

```xml
<param name="load_mass">1.2874</param>
<param name="load_cog">[-0.030145, -0.010147, 0.14785]</param>
<param name="load_inertia">[0.0, 0.0, 0.0]</param>
```

The three parameters may also be provided partially; unspecified components
remain zero. This keeps newly identified grippers configurable without a
driver code change.

Jodell RG75 example:

```xml
<param name="gripper_type">jodell</param>
<param name="tool_torque">1.0</param>
<param name="tool_velocity">1.0</param>
```

For RG75, position remains the physical opening distance in meters
(`0.0` to `0.038372`) for the RViz prismatic joint. The preferred dynamics
parameters are the normalized instance-local `tool_torque` and
`tool_velocity`; they are converted to the RG75 force and velocity bytes
(`0` to `255`). The `velocity` state reports the low byte of `0x07D2`.
The `effort` state reports object detection from bits 7–6 of `0x07D0`
as 0 or 1.

The initial position seeds the command baseline. During operation, only a
successful SDK write advances it. The driver tracks queued and in-flight
targets separately, including force and velocity. An acknowledgement
does not establish that motion has finished.

After an SDK error or exception, the next control cycle can submit the same
target again. Repeated failures of that target leave 1, 2, 4, then 8 slots
for status reads between writes within the shared 15 Hz limit. A changed
target bypasses the delay. Retries continue while the control loop keeps
requesting the target. A lost acknowledgement can cause a duplicate write,
and a held command may execute when communication recovers.

## ERG32-150 rotating gripper (absolute position)

`gripper_type=erg32` (`ERG32` also accepted) controls two joints through Rokae
end-tool RS485. The seven arm joints must come first, followed by the matching
`left_hand_rotate_joint` / `left_hand_gripper_joint` pair (or `right_hand_`, or
unprefixed names); the last two joints may appear in either order.

Rotation uses radians in `[-pi, pi]`, encoded as signed integer degrees. Grip
uses **single-finger travel** in meters, `0.0` closed to `0.016` open, corresponding
to 32 mm total finger travel. Only absolute rotation is sent; turn count and the
unused relative-position register are zero. Multi-turn motion is not enabled.
Use the existing `*_hand_controller` and ERG32 controller template; ordinary grip
targets retain the rotation target.

```xml
<param name="gripper_type">erg32</param>
<param name="gripper_slave_id">9</param>
<param name="gripper_configure_xpanel">false</param>
<param name="gripper_read_interval_ms">100</param>
<param name="gripper_feedback_timeout_ms">1000</param>
<param name="gripper_activation_timeout_ms">10000</param>
<param name="tool_torque">0.2</param>
<param name="tool_velocity">0.2</param>
```

Set dynamics on the hardware node that owns the tool. Torque and velocity apply to both
axes, use normalized 0–1 device scales, and can be changed at runtime. **Zero is
the device's minimum force/speed, not a stop command.** Set up compatible RS485
settings and end-tool power in RobotAssist when `gripper_configure_xpanel=false`.
Read interval must be at least 20 ms; feedback timeout must exceed read interval.
The default interval is a starting point, not a guaranteed communication rate.

Activation first reads status. An already ready device is preserved; otherwise
both axes are reset and activated, and the driver waits for both `gSTA` fields.
Activation can physically move the gripper. A device reporting faults must be
serviced/reset explicitly; the driver does not automatically clear faults.
Targets start from measured positions. Current-position parameters are staged
with both triggers cleared before releasing stop; no startup motion is triggered. An initial
angle outside the supported range or a nonzero turn-count feedback is rejected. Deactivation stops and joins the
worker and writes `rSTOP` on both axes while retaining `rACT`.

FC16 writes are split into grip parameters/trigger (2 registers), rotation
parameters (3), then absolute trigger (1); only changed axes are triggered.
FC03 status reads use three blocks of 3 registers, so feedback is not an atomic
snapshot. The communication worker publishes private snapshots; ROS `read()`
copies them into the exported interfaces. Position-derived velocity uses the
steady-clock sampling interval. Effort is unavailable (`NaN`), since raw current
bytes are not calibrated physical force/torque. Object-state/drop transitions and
device fault bytes are logged; raw speed/current are not exposed as SI values.

Initialization failure prevents hardware activation. Motion-transfer failures,
device faults/loss of activation, out-of-range rotation feedback, and stale
feedback stop both axes on a best-effort basis and propagate an error to the
hardware's latched fault path. Restart the control process after resolving a
runtime fault. A disconnected device cannot acknowledge the stop request.


Each `RokaeHardware` node owns one arm and uses `tool_torque` / `tool_velocity`
without side prefixes. For example:

```bash
ros2 param set /ar5_right_system tool_velocity 0.2
ros2 param set /ar5_right_system tool_torque 0.3
```

The `left_tool_*` / `right_tool_*` names are removed for Rokae. Update custom
hardware XML and scripts that explicitly set those names. Tianji's dual-arm
`MarvinHardware` and separate USB/CAN end-effector drivers retain their existing
parameter names. Controller topics, actions, joint names, and position commands
are unchanged. The inspected `fa-py-libraries/ros2_robot_interface` checkout does
not hard-code the removed parameters; its generic parameter-setting API still
requires callers to supply the new names when addressing a Rokae hardware node.


## ChangingTek 120S / 120S-D through Rokae RS485

`gripper_type=ag2f120s` and `ag2f120s_d` use the same ChangingTek transaction
implementation as 90C/90D. The driver selects model defaults before applying
explicit register overrides:

| Type | Closed position raw value | Position feedback | Speed / torque full scale |
| --- | ---: | --- | ---: |
| `ag2f90_c` | 9000 | `0x060D` | 255 |
| `ag2f90_d` | 9000 | `0x0418` | 255 |
| `ag2f120s` | 12000 | `0x060D` | 100 |
| `ag2f120s_d` | 1000 | `0x0418` | 100 |

Both initial settings and runtime `tool_velocity` / `tool_torque` updates use
the selected model's full scale. Position command/state remain normalized:
0.0 closed, 1.0 open. `gripper_max_opening_distance` does not scale these ROS
values. Existing Xacro/model/controller selection can be used directly.
`gripper_close_pos`, `gripper_feedback_reg`, and existing dynamics register
address overrides are still applied after selecting the model.

These defaults match the existing Marvin model definitions; 120S/120S-D support
has been checked with configuration/conversion tests, not verified on hardware.
Confirm initialization, acceleration/deceleration values, feedback word order,
and physical motion with the actual device before production use. No iNexus or
USB-Modbus 120S driver is added by this change.

### Optional dynamic mounting gravity

Set the mode in the machine profile when the description exposes this option:

```yaml
hardware:
  rokae_dynamic_gravity: "off"   # off | external | body
```

- `off` (default): no pose input or calls to `updateGravity()`. The controller's
  installation settings are left untouched. This does not undo a previously
  accepted dynamic update.
- `external`: start an independent pose estimator before activating the arms.
  It publishes a reliable `geometry_msgs/msg/PoseStamped`, such as
  `/arm_base_pose`, carrying the orientation of `arm_base` in the reference
  convention expected by the controller, with its acquisition timestamp.
  The driver ignores translation and `header.frame_id`.
- `body`: start normally using the controller's existing installation settings.
  After activation, the driver listens directly to the existing
  `base_footprint → arm_base` TF and starts sending updates only once that TF is
  fresh. It does not read the waist hardware or use `/arm_base_pose`. This
  assumes a level chassis; it cannot measure chassis tilt. The standalone
  dual-arm launch does not support this mode.

Only `external` gates startup: it requires at least four fresh, strictly
increasing samples spanning at least 250 ms, with no gap over 200 ms and
within 1 degree of the first sample. Each wait has a 5-second timeout. First
`updateGravity()` runs after power-on and must succeed before realtime motion
starts. `body` does not gate startup and may be active before any dynamic
update has succeeded.

In either enabled mode, `gravity_update_enabled` defaults to `true` on each
arm. Each arm composes the input orientation with `gravity_mount_rpy`
(relative to `arm_base`, space-separated radians), then sends SDK RPY at most
once per 100 ms per arm, outside the realtime loop. The first valid pose is
sent regardless of angle; later updates require at least 0.1 degrees change
from the last accepted orientation. Zero-stamped, future, repeated, or stale
inputs (over 250 ms old) do not produce new updates. Disabling runtime updates
does not undo the last accepted setting. Loss of input after activation is
logged; it is not an automatic motion interlock.

For custom descriptions, pass `dynamic_gravity_enabled=true`, the
`gravity_mount_rpy` and `gravity_pose_source` (`external` or `body`) to the
hardware plugin. Set `gravity_pose_topic` only for `external`.
