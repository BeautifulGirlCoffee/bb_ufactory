<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

<img src="https://github.com/beam-bots/bb/blob/main/logos/beam_bots_logo.png?raw=true" alt="Beam Bots Logo" width="250" />

# Beam Bots UFactory xArm control

[![License: Apache 2.0](https://img.shields.io/badge/License-Apache--2.0-green.svg)](https://opensource.org/licenses/Apache-2.0)
[![Hex version badge](https://img.shields.io/hexpm/v/bb_ufactory.svg)](https://hex.pm/packages/bb_ufactory)

# BB.Ufactory

BB integration for UFactory xArm robotic arms.

This library provides controller, actuator, and sensor modules for integrating UFactory
xArm arms with the Beam Bots robotics framework. The arm is commanded over two TCP
connections using UFactory's custom Modbus-TCP protocol: a command socket (port 502) and
a real-time report socket (port 30003) that pushes joint state at ~100Hz.

## Features

- **Joint-space motion** — Command individual joints; batched at 100Hz via ETS
- **Cartesian-space motion** — Command end-effector pose directly; IK solved on-arm
- **Gripper support** — Gripper G2 position control (pulse units 0–850)
- **Force/torque sensor** — F/T data streamed from 135-byte report frames (Fx/Fy/Fz/Tx/Ty/Tz)
- **Collision detection** — Configurable sensitivity, rebound, and self-collision check; publishes collision events
- **Linear track** — RS485-proxied linear axis position control
- **Safety integration** — Arm is stopped/disabled automatically on disarm; `disarm/1` runs on a fresh TCP connection even if the GenServer has crashed
- **BB feedback** — Joint and tool velocity, filtered wrench, contact estimates and stream health
- **xArm6 geometry** — Nominal forward kinematics, URDF export and optional link collision boxes
- **Push-based state** — Joint angles, Cartesian pose, and torques arrive via the report socket
- **Hardware configuration** — TCP offset, payload, reduced mode, workspace fence configured on init
- **Automatic reconnection** — Report socket reconnects with exponential backoff on disconnect

## Supported Arms

- xArm5 (5 joints)
- xArm6 (6 joints)
- xArm7 (7 joints)
- Lite6 (6 joints)
- xArm850 (6 joints)

## Installation

Add `bb_ufactory` to your list of dependencies in `mix.exs`:

```elixir
def deps do
  [
    {:bb_ufactory, "~> 0.2"}
  ]
end
```

The BB 0.39 examples below use the current source tree. Until a release
includes these changes, use a path dependency such as
`{:bb_ufactory, path: "../bb_ufactory"}` to try them from a sibling project.

## Requirements

- UFactory xArm arm connected via Ethernet
- Elixir 1.20 and Beam Bots `~> 0.39.0` for this checkout

## Usage

### Quick Start with the Pre-Built xArm6 Robot

`BB.Ufactory.Robots.XArm6` provides a ready-made robot definition with correct joint
limits, effort values, and actuator wiring. Use it as a base and pass your arm's
address (and any accessories) as options:

```elixir
defmodule MyRobot do
  use BB.Ufactory.Robots.XArm6,
    host: "192.168.1.111",
    gripper: true               # optional; also :linear_track
end
```

### Adding sensors

Declare sensors alongside the template. This example assumes an installed
force/torque sensor.

```elixir
defmodule InstrumentedArm do
  use BB.Ufactory.Robots.XArm6, host: "192.168.1.111"

  sensors do
    sensor :wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm}
    sensor :collision, {BB.Ufactory.Sensor.Collision, controller: :xarm, sensitivity: 3}

    sensor :tool_pose, {BB.Ufactory.Sensor.CartesianPose, controller: :xarm} do
      estimator :velocity, BB.Ufactory.Estimator.Velocity
    end
  end
end
```

For a custom topology, see [Getting started](documentation/tutorials/01-getting-started.md).
For forward kinematics and collision checks, see
[xArm6 geometry](documentation/tutorials/05-xarm6-geometry.md).

## Sending Commands

**Review the [BB 0.39 migration and safety guide](documentation/tutorials/04-feedback-and-safety.md)
before operating an arm.** The controller now latches BB in `:error` for new
unsuppressed hardware faults by default. There is no post-clear grace period
unless configured. A replacement controller never resumes an old arm session.

For a running robot with the real driver or firmware simulator, arm once
and wait for local setup and fresh reports. Request disarm if setup fails.
Kinematic simulation skips the driver readiness check.

```elixir
:ok = BB.Safety.arm(MyRobot)
:ok = BB.Ufactory.await_ready(MyRobot)
```

### Joint-Space Motion

```elixir
# Returns :ok on acceptance or {:error, reason} on refusal
:ok = BB.Actuator.set_position(MyRobot, :j1_motor, 0.5)

# BB.Motion uses joint names and radians for a group of targets.
:ok = BB.Motion.send_positions(MyRobot, %{j1: 0.125, j2: -0.25}, velocity: 0.5)

# Brake a joint at its current position / actively hold it there
BB.Actuator.stop(MyRobot, :j1_motor, delivery: :pubsub)
BB.Actuator.hold(MyRobot, :j1_motor, delivery: :pubsub)
```

`BB.Motion.send_positions/3` sends individual commands concurrently. The
driver batches accepted targets each tick. The group can straddle a tick
and one command may fail after another succeeded. Use measured joint
feedback to track movement.

### Cartesian Motion

```elixir
pose = [x: 300.0, y: 0.0, z: 400.0, roll: 0.0, pitch: 0.0, yaw: 0.0]
{:ok, :accepted} = BB.Ufactory.move_cartesian(MyRobot, :cartesian, pose)
```

The helper validates the pose and supplies the current arm epoch.
Use `position_unit: :meter` for SI linear inputs and `delivery: :direct`
for correlated asynchronous refusals. Check feedback for actual arrival
and call `BB.Safety.disarm/1` when finished. See
[Cartesian motion](documentation/tutorials/03-cartesian-motion.md).

### Subscribing to State

```elixir
# Joint angles + torques from every report frame
BB.subscribe(MyRobot, [:sensor, :xarm])

# TCP pose from every report frame
BB.subscribe(MyRobot, [:sensor, :xarm, :tcp_pose])

# Arm state/mode/fault changes
BB.subscribe(MyRobot, [:sensor, :xarm, :arm_status])

# F/T readings (when sensor is enabled)
BB.subscribe(InstrumentedArm, [:sensor, :wrench])

# Collision events
BB.subscribe(InstrumentedArm, [:sensor, :collision])
```

`BB.Ufactory.feedback_health(MyRobot)` returns separate report and F/T
statuses and ages. `BB.Ufactory.to_geometry/1` converts a TCP pose or wrench
message to standard BB geometry while keeping its timestamps and frame.

## Components

### Controller

`BB.Ufactory.Controller` manages both TCP connections and the 100Hz control loop.

| Option | Type | Default | Description |
|--------|------|---------|-------------|
| `host` | string | required | Arm IP address or hostname |
| `port` | integer | `502` | Command socket port |
| `report_port` | integer | `30003` | Real-time report socket port |
| `normal_report_port` | integer | `30001` | Motor-disable readback if the command acknowledgement is missing |
| `model` | atom | `:xarm6` | Arm model (`:xarm5`, `:xarm6`, `:xarm7`, `:lite6`, `:xarm850`) |
| `loop_hz` | integer | `100` | Control loop frequency in Hz |
| `heartbeat_interval_ms` | integer | `1000` | Heartbeat interval in ms |
| `disarm_action` | atom | `:stop` | Action on disarm. `:stop` clears queued motion. `:hold` disables joint motors |
| `report_stale_ms` | integer | `250` | Maximum report age for fresh feedback |
| `feedback_loss_fatal_ms` | integer | `3000` | Continuous staleness while armed before a fault and restart |
| `hardware_fault_action` | atom | `:latch` | Latch active session errors or delegate to the application with `:report` |
| `auto_clear_errors` | boolean | `true` | Send a firmware clear at arm setup |
| `error_report_grace_ms` | integer | `0` | Fault suppression after the automatic clear |
| `ignore_error_codes` | list | `[]` | Codes excluded from latching and fault notifications |
| `tcp_offset` | tuple or `nil` | `nil` | TCP offset `{x_mm, y_mm, z_mm, roll_rad, pitch_rad, yaw_rad}` |
| `tcp_load` | tuple or `nil` | `nil` | Tool payload `{mass_kg, com_x_mm, com_y_mm, com_z_mm}` |
| `reduced_mode` | boolean | `false` | Enable firmware reduced mode (lower speed limits + optional fence) |
| `reduced_tcp_speed` | float or `nil` | `nil` | Max TCP linear speed in mm/s (reduced mode) |
| `reduced_joint_speed` | float or `nil` | `nil` | Max joint speed in rad/s (reduced mode) |
| `reduced_joint_ranges` | list or `nil` | `nil` | Per-joint angle limits `[{lower, upper}]` × 7 (reduced mode) |
| `tcp_boundary` | tuple or `nil` | `nil` | Cartesian workspace fence `{x_min, x_max, y_min, y_max, z_min, z_max}` in mm |
| `fence_on` | boolean | `false` | Activate the fence after the controller reads back the configured `tcp_boundary` |

### Actuators

| Module | Description |
|--------|-------------|
| `BB.Ufactory.Actuator.Joint` | Joint-space position (radians), via ETS + 100Hz loop |
| `BB.Ufactory.Actuator.Cartesian` | Cartesian pose (mm + radians), direct command |
| `BB.Ufactory.Actuator.Gripper` | Gripper G2 position (pulse units 0–850) |
| `BB.Ufactory.Actuator.LinearTrack` | Linear track position (mm), RS485-proxied |

### Sensors

| Module | Description |
|--------|-------------|
| `BB.Ufactory.Sensor.JointState` | Direct estimator source for the existing joint stream |
| `BB.Ufactory.Sensor.ForceTorque` | 6-axis F/T streamed from report socket (Fx/Fy/Fz/Tx/Ty/Tz) |
| `BB.Ufactory.Sensor.CartesianPose` | Declared TCP pose source for BB estimators |
| `BB.Ufactory.Sensor.Collision` | Collision detection with configurable sensitivity (0–5); publishes on error codes 22, 31, 35 |

### Messages

| Message | Published to | Description |
|---------|-------------|-------------|
| `BB.Message.Sensor.JointState` | `[:sensor, controller_name]` | Joint angles + torques, every report frame |
| `BB.Ufactory.Message.CartesianPose` | `[:sensor, controller_name, :tcp_pose]` | TCP position (mm) + orientation (rad RPY), every report frame |
| `BB.Ufactory.Message.ArmStatus` | `[:sensor, controller_name, :arm_status]` | Arm state, mode, error/warn codes; published on change |
| `BB.Ufactory.Message.Contact` | Contact estimator output | Force and torque magnitudes with a contact flag |
| `BB.Ufactory.Message.Wrench` | `[:sensor, controller_name, :wrench]` | F/T reading; present only when F/T sensor is enabled |

## Protocol

UFactory uses a custom Modbus-TCP variant:

- **Header:** Transaction ID (u16 BE) + Protocol 0x0002 (u16 BE) + Length (u16 BE)
- **Body:** Register (u8) + Parameters (fp32 fields, **little-endian**)
- **Angles:** Always radians on the wire
- **Exception:** Linear track position uses int32 big-endian (not fp32 LE)

The real-time report socket (port 30003) pushes frames at ~100Hz containing joint angles,
Cartesian pose, and joint torques. Force/torque data (`ft_filtered`) is present only in
frames that are 135+ bytes, which requires the F/T sensor to be enabled via
`cmd_ft_sensor_enable`.

Error codes are not included in real-time report frames; they are polled from the command
socket (register 0x0F) once per second alongside the heartbeat.

## Code quality

Run `mix deps.get --check-locked` and `mix check --no-retry` from the
repository root. This runs the same checks as CI, including Plumbline and
an independent randomized ExCoveralls run. Docker is needed for REUSE.
The quality checks use local TCP peers and require no arm or simulator.

We enforce **Type checked**, the highest level in Plumbline 0.9, with
strict Credo, a zero-clone ExDNA check, 100% Doctor coverage for
documentation and specs, and Dialyzer. The native Mix coverage floor
is 98% and ExCoveralls requires 99% on production code. The reviewed
lock in `test/plumbline/standard.lock` can raise the native minimum.
We also check public APIs, named behavior tests for arm sessions, feedback and motion,
the offline geometry example, usage rules, component guides, and report
processing under load.

Use `mix plumbline.ci` to rerun just Plumbline, `mix plumbline --report`
to inspect the last run and `mix plumbline.climb` for suggested repairs.
Pull requests are checked against the base branch's lock once it exists.
Review intentional changes to the contracts or the standard with a
maintainer. To preview stronger protection after a full run, use
`mix plumbline.lock`.

## Testing

Three tiers, from fastest to closest-to-production:

```sh
# 1. Unit + kinematic-sim tests (no hardware, no Docker) — the default
mix test

# 2. Integration tests against UFACTORY's firmware simulator in Docker.
#    Runs the real controller and wire protocol against the real firmware —
#    the closest thing to hardware without an arm. Studio UI for visual
#    verification at http://127.0.0.1:18333.
mix bb_ufactory.sim start       # defaults to xarm6
mix test --include simulator
mix bb_ufactory.sim stop

#    The simulator ships firmware for every supported model; CI runs the
#    suite against all five. Locally, pick one:
mix bb_ufactory.sim start lite6 # or xarm5 | xarm7 | xarm850
SIM_MODEL=lite6 mix test --include simulator

# 3. Hardware tests against a physical arm (clear the workspace first!)
XARM_HOST=192.168.1.224 mix test --include hardware
```

The simulator image (`danielwang123321/uf-ubuntu-docker`) is amd64-only and
runs under emulation on Apple Silicon; `mix bb_ufactory.sim` handles the
platform flag, firmware startup, and protocol-level readiness automatically.

Building simulator tests for your own robot application? This library ships
`BB.Ufactory.SimulatorCase` (an ExUnit case template) and
`BB.Ufactory.Simulator` (protocol-level helpers that also work against a
physical arm) — see the *Testing against the UFACTORY simulator* tutorial
on HexDocs.

## Documentation

Full documentation is available at [HexDocs](https://hexdocs.pm/bb_ufactory).
