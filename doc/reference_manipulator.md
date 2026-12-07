# Manipulator Reference

The manipulator stack is five standalone rclcpp lifecycle nodes
(`wmx_r2_package/src/joint_state_broadcaster.cpp`,
`joint_trajectory_controller.cpp`, `joint_position_controller.cpp`,
`dynamic_trajectory_controller.cpp`, `gripper_controller.cpp`) that sit on top of the general WMX nodes and expose the
MoveIt2 contract: a `FollowJointTrajectory` action in, `/joint_states` out, plus two
streaming paths (MoveIt Servo and the cuRoboV2 MPC) and a gripper service. Each attaches to the WMX3 device
itself and talks to CoreMotion / AdvancedMotion / IO directly — the general nodes
own the engine, not the motion these controllers command.

```
                             ┌───────────────────────────────┐
 MoveIt2 move_group ────────▶│ joint_trajectory_controller   │──▶ WMX3 AdvancedMotion
  (FollowJointTrajectory)    │  (lifecycle) C-spline, planned│    StartCSplinePos
                             └───────────────────────────────┘
                                  │ /moveit2_trajectory/execution_active (Bool, latched)
                                  ▼
 MoveIt Servo ──────────────▶┌───────────────────────────────┐
  (JointTrajectory stream)   │ joint_position_controller     │──▶ WMX3 CyclicBuffer
                             │  (lifecycle) cubic stream     │    AbsolutePos per cycle
                             └───────────────────────────────┘
 cuRoboV2 MPC ──────────────▶┌───────────────────────────────┐
  (JointTrajectory, 20 Hz,   │ dynamic_trajectory_controller │──▶ WMX3 CyclicBuffer
   each one a replan)        │  (lifecycle) slicer + stream  │    AbsolutePos per cycle
                             └───────────────────────────────┘
        JPC ◀── /<node>/stream_active (Bool, latched) ──▶ DTC   (each blocks the other)
                             ┌───────────────────────────────┐
 configure / activate ──────▶│ joint_state_broadcaster       │──▶ /joint_states  (JointState)
  from                       │  (lifecycle) @ rate (100 Hz)  │──▶ isaacsim topic (JointState)
  wmx_lifecycle_manager_node │  clears alarms + servo on     │──▶ gazebo topic   (Float64MultiArray)
                             └───────────────────────────────┘
                             ┌───────────────────────────────┐
 /wmx/set_gripper ──────────▶│ gripper_controller (lifecycle)│──▶ WMX3 IO SetOutBit
  (std_srvs/SetBool)         └───────────────────────────────┘
```

| Node | Role | Started |
|---|---|---|
| `joint_state_broadcaster` | Encoder feedback → `/joint_states`; clears amp alarms and switches servos on at activate | always |
| `joint_trajectory_controller` | `FollowJointTrajectory` action → WMX3 time-based C-spline | always |
| `joint_position_controller` | MoveIt Servo's streamed `JointTrajectory` → WMX3 CyclicBuffer | always |
| `dynamic_trajectory_controller` | cuRoboV2 MPC `JointTrajectory` topic, each message replacing the running trajectory → sliced → its own stream → WMX3 CyclicBuffer | always |
| `gripper_controller` | Gripper open/close over a WMX IO output bit | only with `use_gripper:=true` |

"Started" is for `wmx_r2_manipulator.launch.py`.
`wmx_r2_control_manipulator.launch.py` starts the same trajectory, position,
dynamic trajectory and gripper nodes, but **not** this `joint_state_broadcaster`: feedback there comes
from `ros2_control_node` with `WmxSystemHardware` plus a spawned
`joint_state_broadcaster/JointStateBroadcaster` of the same name, and the
hardware interface itself clears alarms and switches the servos on at activate
(hardware param `auto_servo_on`, default `true`).

---

## Launch arguments

`wmx_r2_manipulator.launch.py`:

| Argument | Default | Description |
|---|---|---|
| `use_sim_time` | `false` | Use simulation clock |
| `config_file` | **required** | YAML with the manipulator node parameters, e.g. `example/cr3a_manipulator_config.yaml` |
| `wmx_param_file` | `""` | WMX3 parameter XML imported at engine start, e.g. `example/cr3a_wmx_parameters.xml`; empty imports nothing |
| `use_gripper` | `false` | Start `gripper_controller` |

`wmx_r2_control_manipulator.launch.py` takes the same four, with two additions
and one tightening:

| Argument | Default | Description |
|---|---|---|
| `wmx_param_file` | **required** | Also fed to the xacro, so an empty value would blank the description's own default |
| `urdf_file` | **required** | Robot description xacro, e.g. `urdf/cr3a.wmx.urdf.xacro` |
| `controllers_file` | **required** | `ros2_control` controller manager YAML, e.g. `config/cr3a_controllers.yaml` |

No robot is baked into either launch file: any EtherCAT manipulator differs
only by the paths passed on the command line, see
[launch_manipulator.md](launch_manipulator.md) for worked examples.

## Parameters

All parameters are read **once at node construction** (`setRosParameter()`); there
is no parameter-set callback. A runtime `ros2 param set` is accepted by rclcpp but
has no effect on behaviour — restart the node to apply new values.

Unlike the differential-drive controller, the defaults here are **deliberate
non-values**: topic/action names default to `/<name>/no_param` and the axis lists
default to empty, so an unconfigured node is loud and inert rather than silently
wrong. Every deployment supplies a YAML.

### A. `joint_state_broadcaster`

| Parameter | Type | Default | Unit | Description |
|---|---|---|---|---|
| `joint_axes` | int[] | `[]` | – | WMX3 axis index per joint, in the same order as `joint_name`. An index outside `[0, maxAxes)` fails the whole status read with `ArgumentOutOfRange` and the cycle publishes nothing (throttled warn). |
| `joint_name` | string[] | `[j1..j6]` | – | Joint names published in `JointState.name`. A list shorter than `joint_axes` is not an error: the extra axes are dropped at configure with a warning, so the two always line up in the publish loop. |
| `joint_feedback_rate` | int | `0` | Hz | Feedback publish rate. The timer period is `1000 / joint_feedback_rate` truncated to whole milliseconds, so prefer rates that divide 1000 (100, 125, 200, 250, 500). A value of `0` or less falls back to 100 Hz with a warning, but set it explicitly (both shipped configs use `100`). |
| `encoder_joint_topic` | string | `/encoder_joint_topic/no_param` | – | Real-robot feedback topic; the deployment sets it to `/joint_states` (MoveIt / robot_state_publisher input). |
| `isaacsim_joint_topic` | string | `/isaacsim_joint_topic/no_param` | – | Mirror of the same message for Isaac Sim (`/isaacsim/joint_command`). Published **before** the header stamp is filled in, i.e. with a zero stamp — Isaac consumes positions by name, not by time. |
| `gazebo_position_joint_topic` | string | `""` | – | Joint **positions** as `Float64MultiArray`, for a Gazebo position controller. Empty means the publisher is never created. |
| `gazebo_position_joint_axes` | int[] | `[]` | – | Which axes go on that topic, as axis numbers from `joint_axes`, in the order the Gazebo controller lists its own `joints:`. Must be set together with the topic. `gripper_joint_name` entries come from an IO bit, not an axis, so they cannot be listed here — they are appended after the axis values automatically. |
| `gazebo_velocity_joint_topic` | string | `""` | – | Joint **velocities** as `Float64MultiArray`, for a Gazebo velocity controller. Sending positions here would command a continuous joint its own accumulated angle. |
| `gazebo_velocity_joint_axes` | int[] | `[]` | – | As above, for the velocity topic. A mobile manipulator sets all four: wheel axes on the velocity topic, arm axes on the position topic. |
| `gripper_joint_name` | string[] | `[]` | – | Extra joint names appended to the feedback message so the gripper shows up in RViz/MoveIt. Empty = no gripper. |
| `degree_to_radian_axes` | int[] | `[]` | – | Axes, by WMX axis number as listed in `joint_axes`, whose user unit is the **degree** (`AxisGearRatioDenominator` 360). Position and velocity for these axes are multiplied by pi/180 before anything is published, so `/joint_states`, `/isaacsim/joint_command` and both Gazebo topics stay in rad and rad/s. Needed by the robot option stack, which the WMX3 SDK requires to run on degree/mm axes — see [reference_robot_option.md](reference_robot_option.md). Listing an axis in both `degree_to_radian_axes` and `rpm_to_radian_axes` warns and treats it as degrees. |
| `rpm_to_radian_axes` | int[] | `[]` | – | Axes, by WMX axis number as listed in `joint_axes`, whose user unit is the rpm convention: `AxisGearRatioDenominator` 60, so 60 user units make one revolution and an axis velocity of `1.0` is 1 rpm. Position and velocity for these axes are multiplied by 2*pi/60 before anything is published, so `/joint_states`, `/isaacsim/joint_command` and both Gazebo topics stay in rad and rad/s. Empty (the default) converts nothing, which is right for the 2*pi-scaled arm files. An axis not in `joint_axes` is ignored. |
| `gripper_address` | int[2] | `[0, 0]` | – | `[byte, bit]` of the WMX **output** bit read back for gripper state. |
| `gripper_open_value` | double | `0.0` | m or rad | Joint value reported for every `gripper_joint_name` while the output bit is 0. |
| `gripper_close_value` | double | `0.0` | m or rad | Joint value reported while the bit is 1, e.g. `0.045`. |

### B. `joint_trajectory_controller`

| Parameter | Type | Default | Unit | Description |
|---|---|---|---|---|
| `joint_axes` | int[] | `[]` | – | WMX3 axis index per trajectory joint. |
| `joint_name` | string[] | `[]` | – | Joint name per entry of `joint_axes`, same order. When the goal carries `joint_names`, each goal column is matched to its axis by name and a goal that names an unknown joint, repeats one, or leaves one out is rejected. Leave empty only to keep the old positional mapping, which the node warns about at startup. A length that does not match `joint_axes` is logged as an error and the list is dropped. |
| `joint_trajectory_action` | string | `/joint_trajectory_action/no_param` | – | Name of the `FollowJointTrajectory` action server. Must equal the controller name MoveIt2 is configured to call (e.g. `/movensys_manipulator_arm_controller/follow_joint_trajectory`). |

`kMaxTrajectoryPoints` (1000) is a compile-time constant, not a parameter: it
sizes the WMX spline buffer allocated at `configure` (channel `kSplineChannel` =
0) and caps the accepted goal length.

### C. `joint_position_controller`

| Parameter | Type | Default | Unit | Description |
|---|---|---|---|---|
| `joint_axes` | int[] | `[]` | – | WMX3 axis index per joint. |
| `joint_name` | string[] | `[j1..j6]` | – | Name→axis map for the incoming `joint_names`; pairs positionally with `joint_axes`. An unknown name or a joint count mismatch drops the message (throttled warn). |
| `joint_position_topic` | string | `/joint_position_topic/no_param` | – | Streamed trajectory input from MoveIt Servo (e.g. `/movensys_manipulator_arm_controller/joint_trajectory`). |
| `buffer_cycles` | int | `2048` | commands | `OpenCyclicBuffer` capacity. |
| `cycle_time` | double | `0.001` | s | Engine cycle. Used only when the engine does not report one; a mismatch with the engine warns and the engine's value wins. |
| `sample_cycles` | int | `1` | engine cycles | `intervalCycles` of each queued command. |
| `publish_period` | double | `0.025` | s | Servo `publish_period`. Wall-clock length of each segment. |
| `lead_time` | double | `0.025` | s | Hold queued at stream start and the buffer depth the stream is steered to. |
| `stream_timeout` | double | `0.1` | s | No new point for this long ends the stream with a stop segment. |
| `stop_deceleration` | double | `2.0` | rad/s² | Sets the stop segment length, `T = max(0.05, 2·|v|/stop_deceleration)`. |
| `interpolation` | string | `cubic` | – | `cubic` (position, velocity), `quintic` (adds acceleration; needs a Servo smoother that publishes it) or `linear`. |
| `max_velocity` | double[] | `[2.0]` | rad/s | Per-joint speed cap on the streamed command, in `joint_name` order; one value applies to all joints, `0` disables. The command never runs faster than this, including while it catches up after `max_acceleration` made it lag. |
| `max_acceleration` | double[] | `[2.0]` | rad/s² | Per-joint limit on the streamed command, in `joint_name` order; one value applies to all joints, `0` disables. Within the limit Servo's motion passes unchanged; beyond it the command lags and catches up without overshoot. |

### C2. `dynamic_trajectory_controller` (DTC)

`dynamic_trajectory_controller.{hpp,cpp}` is standalone and shares no code with JPC
(`joint_position_controller.{hpp,cpp}`). It carries its own copy of the stream: depth
regulation, per-cycle interpolation, acceleration/velocity limiter, CyclicBuffer and
`stream_active` arbitration, plus the trajectory slicer. The slicer calls the stream
directly; there is no topic between the stages.

- **Stage 1 (slicer).** Holds the whole trajectory. Every `slice_period` stage 2 picks the
  next segment length from the buffer depth, and the slicer samples the trajectory at
  that segment's end: position linear between waypoints, velocity interpolated from the
  waypoints (or the segment slope if they carry none). Trajectory time advances by the
  time actually queued, so the planned timing is kept.
- **Input.** `joint_position_topic` only (what the cuRobo demo publishes at 20 Hz). Each
  message is a replan.
- **Replacement.** A new trajectory replaces the current one at the next slice. It starts from the last **commanded** state; waypoints at
  `time_from_start <= 1 sample` are dropped (a planner usually repeats the current state as
  point 0). The ~`lead_time` already queued still plays first. With a non-zero
  `header.stamp` the takeover is placed at `t = now + lead_time − stamp` on the
  trajectory's time axis (cuRobo stamps the time of point 0); with a zero stamp it is `t = 0`.
  Publisher and DTC must use the same clock (`use_sim_time` on both or neither); see
  `max_stamp_offset`.
- **End.** After the last point the end position is held and the stream drains and closes.
  An empty message is ignored; cuRobo stops by sending its own deceleration trajectory.

Takes every JPC parameter above except `publish_period`, plus:

| Parameter | Type | Default | Unit | Description |
|---|---|---|---|---|
| `joint_position_topic` | string | `/joint_position_topic/no_param` | – | cuRobo trajectory topic. Shipped configs: `/dynamic_trajectory_controller/joint_trajectory`. |
| `slice_period` | double | `0.01` | s | Stage-1 period and nominal segment length. |
| `max_stamp_offset` | double | `1.0` | s | A `header.stamp` further than this from the node's clock is ignored (treated as zero) with a warning. Catches a `use_sim_time` mismatch between cuRobo and this node, which would otherwise skip the whole trajectory or freeze at its start. |

### D. `gripper_controller`

| Parameter | Type | Default | Unit | Description |
|---|---|---|---|---|
| `wmx_gripper_topic` | string | `/wmx_gripper_topic/no_param` | – | Name of the `std_srvs/SetBool` **service** (the parameter is named "topic" for historical reasons), e.g. `/wmx/set_gripper`. |
| `gripper_address` | int[2] | `[0, 0]` | – | `[byte, bit]` of the WMX output bit driven by the service. A list shorter than 2 falls back to `[0, 0]` with a warning. |
| `pre_setup_io` | bool | `false` | – | When true, `configure` runs a gripper power-up sequence (`SetOutByte(28, 113)`, then a readback of output byte 28 and input bit 0.1). Those addresses are compiled in, so leave it `false` unless the gripper matches them. |

---

## Topics, actions and services

| Name (deployment default) | Dir | Type | QoS | Rate | Notes |
|---|---|---|---|---|---|
| `/movensys_manipulator_arm_controller/follow_joint_trajectory` | action server | `control_msgs/FollowJointTrajectory` | action default | per goal | Name from `joint_trajectory_action`. Every goal is `ACCEPT_AND_EXECUTE`d on a detached thread, because `handleGoal` accepts unconditionally. The server only exists while the node is `active`, so an inactive node has no server to call at all. |
| `/movensys_manipulator_arm_controller/joint_trajectory` | sub | `trajectory_msgs/JointTrajectory` | default, depth 1 | producer | Name from `joint_position_topic`. Only the **last point** of each message is used — this is a streaming target, not a queued trajectory. |
| `/dynamic_trajectory_controller/joint_trajectory` | sub (DTC) | `trajectory_msgs/JointTrajectory` | default, depth 10 | producer (cuRoboV2: 20 Hz) | Name from DTC's `joint_position_topic`. The **whole trajectory** is used and each message replaces the running one; `header.stamp` places the takeover, see C2. |
| `/moveit2_trajectory/execution_active` | pub (JTC) / sub (JPC, DTC) | `std_msgs/Bool` | **transient_local**, depth 1 | on change | Arbitration latch: `true` for the duration of a planned goal. Latched so a controller that joins late sees the current state. |
| `/joint_position_controller/stream_active` | pub (JPC) / sub (DTC, JTC) | `std_msgs/Bool` | **transient_local**, depth 1 | on change | `true` from JPC's stream open to close. DTC drops its input while it is `true`; JTC waits for it to be `false` before a goal. |
| `/dynamic_trajectory_controller/stream_active` | pub (DTC) / sub (JPC, JTC) | `std_msgs/Bool` | **transient_local**, depth 1 | on change | `true` from DTC's stream open to close. JPC drops its input while it is `true`; JTC waits for it to be `false` before a goal. |
| `/servo_node/delta_joint_cmds` | pub (JTC) | `control_msgs/JointJog` | default, depth 10 | on goal exit | Zero-velocity jog for the goal's joint names, published on *every* exit path (success, abort, cancel) so MoveIt Servo does not resume with a stale delta. Hardcoded, not a parameter. |
| `/joint_states` | pub | `sensor_msgs/JointState` | default, depth 1 | `joint_feedback_rate` | Name from `encoder_joint_topic`. `name` = `joint_name` + `gripper_joint_name`; `position`/`velocity` = `actualPos`/`actualVelocity`; no `effort`. Header stamped from the node clock. |
| `/isaacsim/joint_command` | pub | `sensor_msgs/JointState` | default, depth 1 | `joint_feedback_rate` | Same content, **zero header stamp** (published before stamping). |
| `/gazebo_position_controller/commands` | pub | `std_msgs/Float64MultiArray` | default, depth 1 | `joint_feedback_rate` | Name from `gazebo_position_joint_topic`. `data` = `actualPos` of `gazebo_position_joint_axes`, then the gripper values. |
| `/velocity_controller/commands` | pub | `std_msgs/Float64MultiArray` | default, depth 1 | `joint_feedback_rate` | Name from `gazebo_velocity_joint_topic`. `data` = `actualVelocity` of `gazebo_velocity_joint_axes`; no gripper entries. |
| `/wmx/set_gripper` | service | `std_srvs/SetBool` | default | on call | Name from `wmx_gripper_topic`. `data: true` = close (bit 1), `false` = open (bit 0). Returns `success: false` when the node is not `active`. |
| `wmx/axes/clear_amp_alarm`, `wmx/axes/set_servo_on` | client (broadcaster) | `wmx_r2_message/SetAxes` | services QoS | at activate | Served by `wmx_core_motion_node`. See the lifecycle section. |
| `wmx/engine/get_axis_param` | client (broadcaster) | `wmx_r2_message/GetAxisParam` | services QoS | at configure | Served by `wmx_engine_node`. The dump for `joint_axes` is logged at INFO so the axis setup is captured in the startup log; a missing engine service only warns, configuration still succeeds. |

**Namespaces.** The data-topic defaults resolve to *absolute* names in the shipped
configs, so launching in a ROS namespace does **not** namespace them — override the
topic/action parameters explicitly for multi-robot deployments. The lifecycle
services (`~/change_state`, `~/get_state`) do follow the namespace; the lifecycle
manager discovers each node under its fully-qualified name, and
`wmx/lifecycle/set_node_state` takes that same name.

---

## Units and conventions

- Joint values are passed through **unconverted**: `JointState.position` is the raw
  WMX `actualPos`, and a goal position is written straight into the spline /
  interpolation command. The WMX axis user-unit scaling (encoder counts, gear
  ratio) must be configured WMX-side — via the axis parameter XML — so that one
  axis user unit = 1 rad at the joint, matching the URDF. There is no gear-ratio
  or offset parameter in any of these nodes.
- The shipped arm files do exactly that: `example/cr3a_wmx_parameters.xml` and
  `cr5a_wmx_parameters.xml` set `AxisGearRatioDenominator` to
  `6.283185307179586` (2*pi), so **one user unit is one radian** and everything
  below is already in ROS units — no conversion anywhere in the chain:

  | Field | Unit |
  |---|---|
  | `JointState.position`, arm joints (`/joint_states`, `/isaacsim/joint_command`) | **rad** |
  | `JointState.velocity`, arm joints | **rad/s** |
  | `JointState.effort` | never filled, always empty |
  | `JointState.position`, gripper joints | **m** — `picker_*_joint` is prismatic, `gripper_open_value` 0.0 to `gripper_close_value` 0.045 |
  | `FollowJointTrajectory` / `JointTrajectory` `positions` | **rad** (arm), **m** (gripper) |
  | `time_from_start` | ROS duration, converted to **ms** for WMX |
  | `Float64MultiArray.data` on the Gazebo position topic | **rad**, then the gripper values in **m** |
  | `Float64MultiArray.data` on the Gazebo velocity topic | **rad/s**, no gripper entries |
  | `joint_feedback_rate` | Hz |
  | `lead_time`, `stream_timeout` (`joint_position_controller`, `dynamic_trajectory_controller`) | s |
  | `slice_period`, `max_stamp_offset` (`dynamic_trajectory_controller`) | s |
  | `max_velocity`, `max_acceleration`, `stop_deceleration` (`joint_position_controller`, `dynamic_trajectory_controller`) | rad/s, rad/s², rad/s² |

  This is why MoveIt, RViz, Isaac Sim and Gazebo all read correctly without a
  conversion step: they expect radians and metres, and the axes deliver them.
- Velocity feedback is the servo's `actualVelocity` (same user unit per second,
  so rad/s here), not a numerical derivative of position.
- `joint_trajectory_controller` is **time-based**: it consumes `positions` and
  `time_from_start` only. `velocities` and `accelerations` in the goal are logged
  and discarded — the WMX C-spline derives the profile from the position/time
  sequence. `time_from_start` is converted to milliseconds; the first point is
  forced to `t = 0`, and a final point less than 1 ms after its predecessor is
  dropped (planners routinely emit such a duplicate endpoint).
- `joint_position_controller` is **cycle-based**: each Servo message adds its
  newest point as one `publish_period` segment from the last queued point,
  sampled every `sample_cycles` engine cycles with a cubic Hermite that matches
  `positions` and `velocities` at both ends. Point stamps are
  ignored: Servo publishes on a wall-clock timer but stamps in sim time under
  `use_sim_time`. Segment length is nudged up to ±50 % to hold the buffer at
  `lead_time`. Each command then passes a per-joint `max_acceleration` and
  `max_velocity` limit. A
  stream starts from the **commanded** position (`posCmd`) and closes only after the
  limited command has settled on the final point.
- `dynamic_trajectory_controller` is **time-based in, cycle-based out**: it keeps the
  whole `JointTrajectory` (`positions`, `velocities` and `time_from_start`) and every
  `slice_period` samples it one segment ahead, then queues that segment through the
  same interpolation, depth regulation and `max_acceleration` / `max_velocity` limiter
  as JPC. Unlike JPC it uses `header.stamp` to place a replan on the time axis.
- Gripper state is a single IO **bit**, so feedback is two-valued: the broadcaster
  reports `gripper_close_value` or `gripper_open_value`, never anything between.

---

## Lifecycle and runtime behaviour

**Startup.** All five are managed (lifecycle) nodes. They start `unconfigured` and
do nothing until `wmx_lifecycle_manager_node` drives them — automatically once
`wmx_engine_node` reports `Communicating`, or on demand through
`wmx/lifecycle/set_node_state` / `ros2 lifecycle set`. The manipulator configs list
them in `managed_nodes` **after** the device-level nodes, so
`wmx_core_motion_node` is already active and serving `wmx/axes/*` by the time the
broadcaster activates and calls it.

`on_configure` is the same shape everywhere:

1. `CreateDevice(WMX3_SDK_PATH, DeviceTypeNormal, 10 s)` — any error fails the
   transition and leaves the node `unconfigured` (the manager logs it and retries
   on the next discovery sweep).
2. `SetDeviceName("<node name>")`.
3. Build the API wrappers (`CoreMotion`, plus `AdvancedMotion` +
   `CreateSplineBuffer(0, 1000)` for the trajectory controller, `IO` for the
   broadcaster and gripper).

The ROS interfaces are **not** created here. Publishers, subscriptions, services,
action servers and timers are created in `on_activate` and destroyed in
`on_deactivate`, so a configured-but-inactive node advertises nothing.

Per-node activation:

- **`joint_state_broadcaster`** — `on_configure` reads `wmx/engine/get_axis_param`
  for its `joint_axes` and logs the dump (informational: a failure only warns).
  `on_activate` is the only place in the stack that touches servo power. It calls `wmx/axes/clear_amp_alarm` then
  `wmx/axes/set_servo_on` for every `joint_axes` entry, with up to 5 attempts
  (10 s service wait, 15 s per call, 2 s backoff when the server answers "not
  active" / "not initialized"); a hard failure fails the transition and leaves the
  node `inactive`. Only then does the feedback timer start. `on_deactivate` stops
  the timer and switches the servos **off** directly through CoreMotion — so
  deactivating the broadcaster drops the arm's holding torque.
- **`joint_trajectory_controller`** — `on_activate` creates the action server and
  publishes `execution_active: false`. `on_deactivate` stops the axes, republishes
  `false` and destroys the action server, so no new goal can arrive; a goal already
  running on its detached thread sees the deactivation, stops the axes and aborts,
  and `on_deactivate` waits for it (warning if it outlasts the stop timeout).
- **`joint_position_controller`**: the buffer opens on the first streamed point and
  closes once the stop segment drains. `on_deactivate` aborts and closes it.
- **`dynamic_trajectory_controller`**: `on_activate` creates the trajectory
  subscription and the `slice_period` timer. The buffer opens on the first accepted
  trajectory and closes once the end position is held and the buffer drains.
  `on_deactivate` aborts and closes it and drops the stored trajectory.
- **`gripper_controller`** — `on_activate`/`on_deactivate` only flip the gate that
  the service checks; the output bit is left as-is.

`on_cleanup` drops the interfaces and closes the WMX device in every node;
`on_shutdown` delegates to `on_cleanup`. A failed `configure` is not terminal: the
node stays alive and `unconfigured`, and the transition is retried on the next
sweep. No node exits with an error code on init failure — supervise via logs,
lifecycle state, or topic liveness (`/joint_states` at `joint_feedback_rate`), not
exit codes.

**Manual vs. controller arbitration.** `wmx_core_motion_node` refuses its own motion
services (`start_pos`, `start_mov`, `start_vel`, `start_jog`, `start_home`) while any
node in its `motion_controllers` list is ACTIVE, so a manual jog cannot fight a running
controller. `wmx/axes/stop` is never blocked, and the servo/config services stay open —
the broadcaster needs `set_servo_on` to activate. See `reference_general_nodes.md`.

**Controller arbitration.** JTC (move_group), JPC (MoveIt Servo) and DTC (cuRobo) command
the same axes; only one moves them at a time:

- JPC and DTC publish a latched `<node>/stream_active` (`true` from stream open to close) and
  each drops its input while the other's is `true`.
- No node starts motion unless every one of its axes reports `opState == Idle` in WMX
  (a running spline or an open cyclic buffer is not idle).
- JTC rejects a goal while another goal runs, and before starting waits up to 1 s for both
  `stream_active` to be `false` and the axes to be idle, else aborts the goal.
- JTC has priority over the streams, through `/moveit2_trajectory/execution_active`:

1. A `FollowJointTrajectory` goal publishes `true` on entry.
2. `joint_position_controller` and `dynamic_trajectory_controller` abort and close an
   open stream (DTC also drops its stored trajectory), then drop every incoming
   trajectory while it holds.
3. On exit (success, abort, or cancel) the trajectory controller publishes `false`
   and sends a zero `JointJog` to `/servo_node/delta_joint_cmds`.

A servo stream in flight is aborted, not decelerated, when a planned goal starts.

**Goal execution** (`joint_trajectory_controller`, on a detached thread per goal):

1. Publish `execution_active: true`, set the `goalRunning_` flag.
2. Abort with `INVALID_GOAL` if the goal carries no points, more than 1000 points,
   a `joint_names` list that does not match `joint_name`, or a point with fewer
   positions than there are axes. Nothing moves.
3. Map each goal column to its axis by `joint_name`, then fill the spline buffer
   from `positions` + `time_from_start`, force the first timestamp to 0, drop a
   final point less than 1 ms after its predecessor.
4. `StartCSplinePos(buffer 0, ...)`; a WMX error aborts the goal with
   `result.error_code` set to the raw WMX code.
5. Poll every 10 ms until `inPos` is set on every `joint_axes` entry, then
   `succeed`. A cancel request issues `Stop` + `Wait` and reports `canceled`;
   deactivation mid-goal issues `Stop` and aborts with `INVALID_GOAL`.
6. On every exit path: publish `execution_active: false`, send the zero `JointJog`,
   clear `goalRunning_`.

No feedback messages are published during execution, and there is no tolerance
check, no timeout, and no `motionComplete` check: completion is `inPos` alone.

**Process model.** Each node ships as its own executable, one process per node.
`joint_state_broadcaster` runs on a `MultiThreadedExecutor` (its activate-time
service calls need it); the other four run on the default single-threaded
executor. The trajectory controller runs each goal on a **detached** thread; it is
never joined. `on_deactivate` and `on_cleanup` call `waitForGoalToFinish()`, which
polls the `goalRunning_` flag up to `kGoalStopTimeoutMs` and warns if the goal
outlasts it. The destructor does not wait at all. None is built as a composable
component.

---

## Known limitations

- **No engine gate in the feedback loop.** `publishJointState()` checks the
  `GetStatus` return and skips the cycle when it fails, but it does not check the
  engine state, so an engine that stops without failing the read leaves the
  broadcaster publishing the last values it saw. Watch the engine through
  `wmx/engine/get_engine_status` (the lifecycle manager already does, and takes
  these nodes down when it stops).
- **Gripper power-up is gated by `pre_setup_io`, which defaults to false.**
  Running `gripper_controller` without it set true skips the power-up sequence,
  and the service then toggles a bit on an unpowered gripper. The shipped configs
  set it `true`.
- **Concurrent trajectory goals are not rejected.** `handleGoal` accepts every
  goal, and `goalRunning_` is never checked there, so a second goal arriving mid
  execution starts a second thread that overwrites the spline buffer. MoveIt2
  sends one goal at a time; a custom client must serialize its own goals.
- **A goal can outlive `on_deactivate`.** `waitForGoalToFinish()` gives up after
  `kGoalStopTimeoutMs` and only warns, and the destructor does not wait, so a
  wedged goal thread can still hold the WMX device handle.

---

## Configuration files

A deployment is one YAML plus the launch wiring
(example: `launch/wmx_r2_manipulator.launch.py`):

1. **ROS parameter YAML** — the manipulator config (examples:
   `example/cr3a_manipulator_config.yaml`, `example/cr5a_manipulator_config.yaml`),
   with one key per node (all tables above) **plus** the `wmx_engine_node`,
   `wmx_core_motion_node` and `wmx_lifecycle_manager_node` keys: the manipulator
   launch passes this same file down to the included general-nodes launch as
   `config_file`, so engine core/affinity (`core`, `affinity_mask`), the WMX
   parameter XML path (`wmx_param_file_path`), the `motion_controllers`
   arbitration list, and the bring-up order all live in it.
2. **WMX parameter XML** — the axis file (example:
   `example/cr3a_wmx_parameters.xml`): axis-level
   gear/feedback/limit/`inPos` setup. This is where the "axis user unit = joint
   rad" scaling and the hardware-level motion limits live. Loaded by
   `wmx_engine_node` via `wmx_param_file_path`, or on demand through
   `wmx/engine/import_and_set_all`.
3. **Launch** — includes the general nodes, then starts the manipulator nodes as
   `LifecycleNode`s (unconfigured; the manager drives them) and injects
   `use_sim_time`. `config_file` is a required launch argument, so the same YAML
   reaches the manipulator nodes and the general nodes.

```yaml
joint_state_broadcaster:
  ros__parameters:
    joint_feedback_rate: 100          # Hz — must be > 0
    joint_axes: [0, 1, 2, 3, 4, 5]
    joint_name: ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
    gripper_joint_name: ["picker_1_joint", "picker_2_joint"]   # omit when no gripper
    gripper_address: [0, 0]           # [byte, bit]
    gripper_open_value: 0.00
    gripper_close_value: 0.045
    encoder_joint_topic: /joint_states
    isaacsim_joint_topic: /isaacsim/joint_command
    gazebo_position_joint_topic: /gazebo_position_controller/commands
    gazebo_position_joint_axes: [0, 1, 2, 3, 4, 5]

joint_trajectory_controller:
  ros__parameters:
    joint_axes: [0, 1, 2, 3, 4, 5]
    joint_name: ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
    joint_trajectory_action: /movensys_manipulator_arm_controller/follow_joint_trajectory

joint_position_controller:
  ros__parameters:
    joint_axes: [0, 1, 2, 3, 4, 5]
    joint_name: ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
    joint_position_topic: /movensys_manipulator_arm_controller/joint_trajectory
    buffer_cycles: 2048
    cycle_time: 0.001
    sample_cycles: 1
    publish_period: 0.025
    lead_time: 0.025
    stream_timeout: 0.1
    stop_deceleration: 2.0
    interpolation: cubic
    max_velocity: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0]
    max_acceleration: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0]

gripper_controller:                   # only when there is a gripper
  ros__parameters:
    wmx_gripper_topic: /wmx/set_gripper
    gripper_address: [0, 0]
    pre_setup_io: true                # gripper power-up sequence

wmx_engine_node:
  ros__parameters:
    core: -1                          # RT engine CPU core (-1 = SDK default)
    affinity_mask: 0                  # CPU affinity bitmask (0 = SDK default)
    wmx_param_file_path: ""           # injected by launch

wmx_core_motion_node:
  ros__parameters:
    axes_status_rate: 100
    motion_controllers:               # these own the axes while active
      - joint_trajectory_controller
      - joint_position_controller
    controller_resync_period: 0.2

wmx_lifecycle_manager_node:
  ros__parameters:
    managed_nodes:                    # device-level nodes first
      - wmx_core_motion_node
      - wmx_io_node
      - wmx_ethercat_node
      - joint_state_broadcaster
      - joint_trajectory_controller
      - joint_position_controller
      - gripper_controller
```

The action name is also the MoveIt2 integration point: it must match the
controller name in the MoveIt controllers YAML on the planning side.

---

## Toolkit integration checklist

What the Toolkit needs to template per robot / per deployment:

- **Always per robot:** `joint_axes` and `joint_name` (identical lists across the
  four motion nodes), `joint_feedback_rate`, and the WMX parameter XML
  (`wmx_param_file_path`) that defines the joint unit scaling and limits.
- **Per gripper:** `gripper_address`, `gripper_open_value`/`gripper_close_value`,
  `gripper_joint_name`, `wmx_gripper_topic`, `pre_setup_io` — and on gripperless
  arms drop `gripper_controller` from `managed_nodes` entirely and leave
  `use_gripper` at its `false` default.
- **Per planning stack:** `joint_trajectory_action` and JPC's `joint_position_topic`,
  which must match the MoveIt2 controller configuration and the Servo output topic,
  and DTC's `joint_position_topic`, which must match cuRoboV2's `output_topic`.
- **Usually defaults:** `buffer_cycles`, `sample_cycles`, `lead_time`, `stream_timeout`, `interpolation`,
  DTC's `slice_period` and `max_stamp_offset`, and the
  simulator mirror topics (leave them at the shipped values unless Isaac/Gazebo is
  in the loop).
- **Not parameterized (by design):** the lifecycle gate
  (`wmx_lifecycle_manager_node` owns it), the arbitration topic
  `/moveit2_trajectory/execution_active`, the stream latches
  `/joint_position_controller/stream_active` and
  `/dynamic_trajectory_controller/stream_active`, and servo reset topic
  `/servo_node/delta_joint_cmds`, the 1000-point spline buffer size, the
  clear-alarm/servo-on sequence (fixed to activate), and any gear-ratio scaling
  (WMX XML owns it).

## Build

`wmx_r2_package` compiles against the WMX3 SDK at the CMake cache path
`WMX3_SDK_PATH` (default `/opt/wmx3`); the same path (with a trailing `/` appended
by CMake) is compiled in and passed to `CreateDevice` at runtime by every node.
The trajectory controller additionally links `advancedmotionapi` for the C-spline
path.

At **runtime** the dynamic linker must be able to find the SDK's shared libraries
(`libimdll.so` etc.): either an `ld.so.conf.d` entry for `/opt/wmx3/lib` (the SDK
installer's default) or `LD_LIBRARY_PATH=/opt/wmx3/lib` — relevant when running in
containers that only mount the SDK.

The manipulator launches need **root** for real-time scheduling. `wros`
(`docker/wros.bash`) already execs into the container as root, which is how
[launch_manipulator.md](launch_manipulator.md) starts them.

`joint_position_controller` has a launch test
(`test/test_joint_position_controller.py`, no hardware required) exercised by
`colcon test --packages-select wmx_r2_package`. The startup service sequence the
broadcaster depends on is documented in
[reference_general_nodes.md](reference_general_nodes.md).
