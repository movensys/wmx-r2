# WMX R2: One-Chip Physical AI

[![CI](https://github.com/movensys/wmx-r2/actions/workflows/ci.yml/badge.svg)](https://github.com/movensys/wmx-r2/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org)
[![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE.txt)
[![Docs](https://img.shields.io/badge/docs-wmx--r2-brightgreen)](https://movensys.github.io/wmx-r2-doc/)

![WMX R2: One-Chip Physical AI](images/one_chip_physical_ai.png)

> **New to WMX R2? Start at the [documentation site](https://movensys.github.io/wmx-r2-doc/).**
> It guides you from a bare PC to a machine in motion.
>
> - **Getting Started:** prepare the computer and install the WMX runtime and the WMX R2 packages
> - **Example Applications:** pick-and-place with perception and obstacle avoidance, plus SLAM mapping and autonomous navigation
> - **Try Your Robot:** configure your axis parameters and run the first motion on real hardware
> - **Integration Scenarios:** connect MoveIt2, Isaac cuMotion, Nav2, your own planner or a VLM/LLM
> - **API Reference and Troubleshooting:** every service, topic and action, with fixes for common errors

WMX R2 is **real-time robotics execution for ROS 2**. It is built on the
[WMX3](https://www.movensys.com/en/products/software_motion_control/wmx_en)
motion engine. It runs the robot kinematics, the real-time motion control loop
and the EtherCAT master. It also speaks ROS 2 natively, so MoveIt2 and Nav2
command it through standard actions, topics and services.

WMX R2 runs on **the same SoC** as perception, reasoning and planning. One chip
handles the whole See-Think-Act loop of Physical AI, and WMX R2 is the
industrial-grade *Act* layer. You need no external motion controller and no
TCP/IP link between the AI stack and the drives.

![WMX R2: Pipeline](images/WMX_R2_Physical_AI_Pipeline.png)

**WMX R2 drives any EtherCAT machine from any brand.** It controls **axes** over
EtherCAT instead of a fixed robot model. A six-axis arm, a mobile base and a
custom multi-axis machine are all driven the same way. To switch between them
you change only three files: the axis parameter XML, the URDF and the planning
config.

The host is an ordinary **x86-64 or arm64** PC running Ubuntu with a
**PREEMPT_RT** kernel. The EtherCAT master is software and runs on a standard network port, 
so you do not need motion-control card.

## Demo

### Physical AI powered by WMX R2 on Intel Core Ultra Series 3

[![Physical AI powered by WMX R2 on Intel Core Ultra Series 3](https://img.youtube.com/vi/2JlqxwyMN_E/maxresdefault.jpg)](https://www.youtube.com/watch?v=2JlqxwyMN_E)

### Physical AI powered by WMX R2 on NVIDIA Jetson Thor

[![Physical AI powered by WMX R2 on NVIDIA Jetson Thor](https://img.youtube.com/vi/h-G9vtAGAIU/maxresdefault.jpg)](https://www.youtube.com/watch?v=h-G9vtAGAIU)

## License

The ROS2 interface in this repository is [MIT](LICENSE.txt). It builds against
and runs on the proprietary WMX3 motion engine, which is free to develop with in
6-hour sessions renewed by restarting the engine; production use needs a
commercial licence. **"WMX R2" as a whole is therefore not MIT.** See the
[licensing boundary](https://movensys.github.io/wmx-r2-doc/licensing.html).

## Why WMX R2

| | |
|---|---|
| **ROS 2 and AI on the industrial machine** | MoveIt2, MoveIt Servo and Nav2 command EtherCAT servos directly through standard ROS 2 interfaces |
| **Production-grade, not bench-grade** | Deterministic cycle timing and servo-level error handling keep path accuracy over long runs without drift |
| **Any EtherCAT machine** | No robot is baked into the launch files. Each machine differs only by its WMX parameter and wmx-r2 configuration |
| **Down to the register** | Axis, IO, EtherCAT master and engine control are all ROS 2 services, so commissioning needs no extra tools |
| **Proven engine** | WMX3 has 25+ years of development, 40+ patents, 40,000+ licences and 500+ customers in semiconductor and industrial automation |
| **Two distros, CI-tested** | ROS 2 Humble and Jazzy on x86-64 and arm64 |
| **Free to develop with** | The motion engine runs free in **6-hour sessions**. Restart it to begin a new session. A commercial licence removes the limit for production |

## Documentation

| Doc | Description |
|-----|-------------|
| [doc/first_setup.md](doc/first_setup.md) | Environment setup, Docker setup, dependencies, build |
| [doc/launch_general_nodes.md](doc/launch_general_nodes.md) | Launch the WMX general nodes |
| [doc/launch_manipulator.md](doc/launch_manipulator.md) | Launch a manipulator |
| [doc/launch_differential.md](doc/launch_differential.md) | Launch the differential-drive base |
| [doc/reference_general_nodes.md](doc/reference_general_nodes.md) | Every service and topic of the general nodes, with the startup sequence |
| [doc/reference_manipulator.md](doc/reference_manipulator.md) | Manipulator node reference: parameters, arbitration, lifecycle |
| [doc/reference_differential.md](doc/reference_differential.md) | Differential node reference: parameters, kinematics, odometry |

Full documentation, application examples and integration scenarios:
**[movensys.github.io/wmx-r2-doc](https://movensys.github.io/wmx-r2-doc/)**

## What's included

- [x] Engine, lifecycle, axis, IO, and EtherCAT master control nodes
- [x] Lifecycle manager that follows the engine state and drives every controller
- [x] Manipulator stack: joint state feedback, trajectory action, streamed position, dynamic trajectory, gripper
- [x] Differential-drive stack: velocity command, wheel feedback, dead-reckoned odometry
- [x] MoveIt2 integration: `FollowJointTrajectory` action plus a MoveIt Servo streaming path
- [x] cuRoboV2 integration: a replanned-trajectory streaming path (`dynamic_trajectory_controller`)
- [x] `ros2_control` hardware interface (`wmx_system_hardware`) for both stacks
- [x] Hardware-agnostic launch files: config, WMX parameters, URDF and controllers are all arguments
- [x] Digital-twin mirror topics for Isaac Sim and Gazebo
- [x] Containerised setup for x86-64 and arm64
- [x] CI on ROS2 Humble and Jazzy: lint, message build/test, launch-description checks

## Requirements

> This package drives real motion hardware in real time. It is beyond a simulator.

- **WMX Linux** (real-time patched) with the WMX3 SDK installed. See [WMX installation](https://movensys.github.io/wmx-r2-doc/getting_started/index.html).
- EtherCAT servo drives / IO reachable from the WMX3 master.
- ROS2 **Humble** or **Jazzy**, with `rmw_cyclonedds` as the RMW.
- Root for real-time scheduling: `wros` execs into the container as root.

## Quickstart

Set up `~/.bashrc`, clone and start the container first: see
[doc/first_setup.md](doc/first_setup.md). `wros` runs a command inside the
container as root with ROS and the workspace sourced. It passes the command on
as one string, so the container's shell parses it a second time: a YAML payload
needs its double quotes to survive that pass, hence the `'"{...}"'` spelling in
every service call below. A payload run from a shell already inside the
container takes plain `"{...}"`.

```bash
# 1. Build (messages first, then the rest)
wros colcon build --packages-select wmx_r2_message
wros colcon build

# 2. Launch the low-level nodes (engine, core motion, IO, EtherCAT)
wros ros2 launch wmx_r2_package wmx_r2_general_nodes.launch.py \
    use_sim_time:=false \
    'config_file:=$(ros2 pkg prefix --share wmx_r2_package)/config/wmx_r2_general_nodes_config.yaml' \
    'wmx_param_file:=$(ros2 pkg prefix --share wmx_r2_package)/config/wmx_parameters.xml'

# 3. Bring axes online and command a move
wros ros2 service call /wmx/axes/set_servo_on wmx_r2_message/srv/SetAxes '"{axis: [0,1], data: [1,1]}"'
wros ros2 service call /wmx/axes/start_pos wmx_r2_message/srv/StartAxesPose \
    '"{axis: [0,1], target: [8388608, 10000], velocity: [1000000, 5000], acc: [100000, 1000], dec: [100000, 1000]}"'
```

`target`, `velocity`, `acc` and `dec` are in the **axis user unit**, set by the
gear ratio in the axis parameter XML. `config/wmx_parameters.xml` leaves it at
1:1, so these numbers are raw encoder counts and counts per second, which is why
they look so large — they are not degrees. The robot files
(`example/cr3a_wmx_parameters.xml` and friends) use 2*pi instead, which makes the
same fields **radians** and **rad/s**. See
[doc/reference_general_nodes.md](doc/reference_general_nodes.md#units-and-conventions).

Full startup sequence and the complete service/topic catalog:
[doc/reference_general_nodes.md](doc/reference_general_nodes.md).

## Packages

| Package | Description |
|---------|-------------|
| [wmx_r2_message](wmx_r2_message/) | Custom messages and services for axis, IO, EtherCAT, and engine control |
| [wmx_r2_package](wmx_r2_package/) | Main nodes, launch files, and robot configurations |
| [wmx_r2_control](wmx_r2_control/) | `ros2_control` hardware interface, URDF xacros, and controller configs |

This repository is the **execution layer**. It implements the interfaces the
planners drive, but ships no planner configuration of its own. The planning and
perception stacks live in companion repositories:

| Repository | Provides |
|------------|----------|
| [movensys-manipulator](https://github.com/movensys/movensys-manipulator) | MoveIt2, Isaac cuMotion and cuRoboV2 planning, Nvblox / YOLO / AprilTag perception |
| [movensys-navigation](https://github.com/movensys/movensys-navigation) | Nav2 configuration, EKF odometry and SLAM for a differential-drive base |
| [movensys-intelligence](https://github.com/movensys/movensys-intelligence) | VLM / LLM voice layer built on the manipulator stack |
| [movensys-simulation](https://github.com/movensys/movensys-simulation) | Isaac Sim scenes for the manipulator and navigation scenarios |

## Nodes

| Node | Role |
|------|------|
| `wmx_engine_node` | Owns the WMX3 engine: device creation, EtherCAT communication, parameter import, engine status |
| `wmx_lifecycle_manager_node` | Drives every lifecycle node below, following the engine's status |
| `wmx_core_motion_node` | Per-axis servo, alarm, gear-ratio, homing, point-to-point, velocity and jog services plus `wmx/axes/status` (lifecycle) |
| `wmx_io_node` | IO control for input/output bits and bytes (lifecycle) |
| `wmx_ethercat_node` | EtherCAT master operations, network scan and slave management (lifecycle) |
| `joint_trajectory_controller` | Receives `FollowJointTrajectory` goals and executes them via WMX3 C-spline (lifecycle) |
| `joint_position_controller` | Streams MoveIt Servo's `JointTrajectory` (position, velocity, acceleration) into a WMX3 CyclicBuffer (lifecycle) |
| `dynamic_trajectory_controller` | Follows a continuously replanned `JointTrajectory` (cuRoboV2 MPC), slicing it into a WMX3 CyclicBuffer; each message replaces the running trajectory (lifecycle) |
| `differential_drive_controller` | Differential-drive command and dead-reckoned odometry loop (lifecycle) |
| `joint_state_broadcaster` | Publishes encoder feedback to `/joint_states`; clears alarms and switches the servos on when activated (lifecycle) |
| `gripper_controller` | Gripper open/close over a WMX IO output bit (lifecycle) |

## Launch files

| Launch file | Purpose | Nodes started |
|-------------|---------|---------------|
| [wmx_r2_general_nodes.launch.py](wmx_r2_package/launch/wmx_r2_general_nodes.launch.py) | Low-level axis / IO / EtherCAT control | `wmx_engine_node`, `wmx_lifecycle_manager_node`, `wmx_core_motion_node`, `wmx_io_node`, `wmx_ethercat_node` |
| [wmx_r2_manipulator.launch.py](wmx_r2_package/launch/wmx_r2_manipulator.launch.py) | Manipulator trajectory control | general nodes + `joint_state_broadcaster`, `joint_trajectory_controller`, `joint_position_controller`, `dynamic_trajectory_controller`, and `gripper_controller` when `use_gripper:=true` |
| [wmx_r2_differential.launch.py](wmx_r2_package/launch/wmx_r2_differential.launch.py) | Differential-drive base control | general nodes + `joint_state_broadcaster`, `differential_drive_controller` |
| [wmx_r2_control_manipulator.launch.py](wmx_r2_control/launch/wmx_r2_control_manipulator.launch.py) | Manipulator through `ros2_control` | general nodes + `joint_trajectory_controller`, `joint_position_controller`, `dynamic_trajectory_controller`, `robot_state_publisher`, `ros2_control_node` (`WmxSystemHardware`), a `joint_state_broadcaster` spawner and an Isaac Sim relay |
| [wmx_r2_control_differential.launch.py](wmx_r2_control/launch/wmx_r2_control_differential.launch.py) | Differential base through `ros2_control` | general nodes + `robot_state_publisher`, `ros2_control_node` (`WmxSystemHardware`), `joint_state_broadcaster` and `diff_drive_controller` spawners, and an Isaac Sim relay |

No robot is baked into any launch file. Each takes its paths as launch
arguments (`config_file` and `wmx_param_file`, plus `urdf_file` and
`controllers_file` on the `ros2_control` ones), so one launch file serves every
robot of that kind. The per-robot examples live in
[wmx_r2_package/example/](wmx_r2_package/example/).

## Architecture

### Low-level control ([wmx_r2_general_nodes.launch.py](wmx_r2_package/launch/wmx_r2_general_nodes.launch.py))

```mermaid
---
title: Low-level Control
---
flowchart LR;
    A[ROS2 Services/Topics] --> B[wmx_engine_node];
    A --> M[wmx_lifecycle_manager_node];
    A --> C["wmx_core_motion_node (lifecycle)"];
    A --> D["wmx_io_node (lifecycle)"];
    A --> E["wmx_ethercat_node (lifecycle)"];
    B -->|engine status| M;
    M -->|configure / activate| C;
    M -->|configure / activate| D;
    M -->|configure / activate| E;
    B --> F[WMX3 API];
    C --> F;
    D --> F;
    E --> F;
    F --> G[WMX Engine];
```

`wmx_engine_node` owns the WMX3 engine and nothing else.
`wmx_lifecycle_manager_node` watches it and drives every other WMX node, each a
[managed (lifecycle) node](https://design.ros2.org/articles/node_lifecycle.html)
that starts `unconfigured` and only attaches to the device at `configure`.

**The managed nodes follow the engine.** While the engine is communicating, every
node found on the graph is brought up to `active`; a node that joins late or
respawns is picked up on a later sweep. When the engine stops or its device is
closed, they are all deactivated and cleaned back to `unconfigured` (their device
handles are dead), and brought up again when the engine returns. This is not
limited to WMX nodes: any managed node in the same namespace (a lifecycle
`joint_state_publisher`, a nav2 node, your own) is driven the same way. Order it
with the manager's `managed_nodes` parameter, or drive nodes by hand:

```bash
# Lifecycle nodes the manager can see, and their states
ros2 service call /wmx/lifecycle/get_node_states wmx_r2_message/srv/GetNodeStates "{}"

# Drive one node by name
ros2 service call /wmx/lifecycle/set_node_state wmx_r2_message/srv/SetNodeState \
  "{node_name: 'wmx_io_node', transition: 'deactivate'}"

# Drive every node at once: leave node_name empty
ros2 service call /wmx/lifecycle/set_node_state wmx_r2_message/srv/SetNodeState \
  "{node_name: '', transition: 'bringdown'}"
```

`transition` is one of `configure`, `activate`, `deactivate`, `cleanup`,
`shutdown`, `bringup` (configure + activate) or `bringdown` (deactivate).
Transitions that take nodes down are applied in reverse bring-up order. The
standard `ros2 lifecycle` CLI works on the nodes directly as well.

### Manipulator control ([wmx_r2_manipulator.launch.py](wmx_r2_package/launch/wmx_r2_manipulator.launch.py))

```mermaid
---
title: Manipulator Control
---
flowchart LR;
    A["MoveIt2 move_group"] -->|FollowJointTrajectory| B[joint_trajectory_controller];
    S["MoveIt Servo"] -->|JointTrajectory| P[joint_position_controller];
    U["cuRoboV2 MPC"] -->|JointTrajectory| T[dynamic_trajectory_controller];
    K["/wmx/set_gripper"] -->|SetBool| R[gripper_controller];
    B -->|execution_active| P;
    B -->|execution_active| T;
    P <-->|stream_active| T;
    B --> C[WMX3 API];
    P --> C;
    T --> C;
    R --> C;
    C --> D[WMX Engine];
    D --> E[Robot];
    E --> D;
    D --> C;
    C --> F[joint_state_broadcaster];
    F --> G["/joint_states"];
```

Five nodes, each attaching to the WMX3 device itself:

- `joint_trajectory_controller` takes planned goals from MoveIt2 as a
  `FollowJointTrajectory` action and runs them as a WMX3 time-based C-spline.
- `joint_position_controller` takes MoveIt Servo's streamed `JointTrajectory` and
  feeds it to a WMX3 CyclicBuffer, one cubic segment per Servo point.
- `dynamic_trajectory_controller` takes cuRoboV2's MPC output, a full
  `JointTrajectory` republished at 20 Hz. Each message replaces the running
  trajectory, which is sliced every `slice_period` into a WMX3 CyclicBuffer with
  the same acceleration and velocity limits as the Servo stream.
- `gripper_controller` drives one WMX IO output bit from a `std_srvs/SetBool`
  service. Started only with `use_gripper:=true`.
- `joint_state_broadcaster` publishes encoder feedback to `/joint_states`. It also
  clears amp alarms and switches the servos on when it activates.

The three motion controllers interlock. While a planned goal runs, JTC latches
`/moveit2_trajectory/execution_active` and both stream controllers abort their
stream and drop their input, so a stream cannot fight a running trajectory. The
two stream controllers each publish a latched `stream_active` and drop their input
while the other one streams, and JTC waits for both to be idle before a goal. See
[doc/reference_manipulator.md](doc/reference_manipulator.md).

### Differential-drive control ([wmx_r2_differential.launch.py](wmx_r2_package/launch/wmx_r2_differential.launch.py))

```mermaid
---
title: Differential-drive Control
---
flowchart LR;
    A["Nav2 / teleop"] -->|"/cmd_vel_safe"| B[differential_drive_controller];
    B --> C[WMX3 API];
    C --> D[WMX Engine];
    D --> E[Wheels];
    E --> D[WMX Engine];
    D --> C[WMX3 API];
    C --> B;
    B --> F["/odom_enc, /omega_enc"];
```

- `TwistStamped` on `/cmd_vel_safe` -> `differential_drive_controller` -> WMX3 API -> WMX Engine -> wheels
- Wheels -> WMX Engine -> WMX3 API -> `differential_drive_controller` -> `/odom_enc` (`nav_msgs/Odometry`), `/omega_enc`

The controller holds the kinematics and the dead-reckoning. It converts body
velocity to wheel velocity, drives both wheels with `StartVel`, and integrates
the encoder velocities back into an odometry pose. A stale command stops the
wheels within `cmd_vel_timeout`. See
[doc/reference_differential.md](doc/reference_differential.md).

## MoveIt2 integration

`joint_trajectory_controller` serves a `FollowJointTrajectory` action, and
`joint_position_controller` subscribes to the `JointTrajectory` stream MoveIt
Servo publishes. To connect with `movensys-manipulator`, set the names in the
manipulator config (example: `example/cr3a_manipulator_config.yaml`) to what
MoveIt2 is configured to call:

```yaml
joint_trajectory_action: /movensys_manipulator_arm_controller/follow_joint_trajectory
joint_position_topic: /movensys_manipulator_arm_controller/joint_trajectory
```

The action name must match the controller name in the MoveIt2 controllers YAML
on the planning side. See
[doc/reference_manipulator.md](doc/reference_manipulator.md).

## cuRoboV2 integration

`dynamic_trajectory_controller` subscribes to the trajectory cuRoboV2's MPC
publishes. In `movensys-manipulator`, `curobo_node.py` publishes on the topic set
by its `output_topic` parameter; set DTC's `joint_position_topic` to the same name:

```yaml
dynamic_trajectory_controller:
  ros__parameters:
    joint_position_topic: /dynamic_trajectory_controller/joint_trajectory
```

Run both with the same clock (`use_sim_time` on both or neither): DTC uses the
message's `header.stamp` to place each replan, and ignores a stamp further than
`max_stamp_offset` from its own clock.

## Nav2 integration

`differential_drive_controller` implements the interface Nav2 drives a base
through. It takes `geometry_msgs/TwistStamped` velocity commands and publishes
`nav_msgs/Odometry`, so the Nav2 controller server and the `robot_localization`
EKF both connect without a bridge. To connect with `movensys-navigation`, set the
topic names in the differential config (example:
`example/diffbot_differential_config.yaml`):

```yaml
cmd_vel_topic: /cmd_vel_safe          # TwistStamped in, from the Nav2 controller
encoder_odometry_topic: /odom_enc     # nav_msgs/Odometry out, the EKF odom0 input
encoder_omega_topic: /omega_enc       # per-wheel velocity, JointState
```

Set `publish_tf: true` only when no EKF is running, otherwise two publishers
fight over `odom -> base_link`. The `ros2_control` path is an alternative:
`wmx_r2_control_differential.launch.py` spawns
`diff_drive_controller/DiffDriveController` on `WmxSystemHardware` instead of
this node. See [doc/reference_differential.md](doc/reference_differential.md).

Both integrations are plain parameters, so no topic remapping is needed on either
side.
