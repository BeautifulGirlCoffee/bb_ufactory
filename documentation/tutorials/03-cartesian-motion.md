<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# Cartesian Motion

The xArm can accept commands in two distinct coordinate spaces:

- **Joint-space** — specify a target angle for each of the six joints
- **Cartesian space** — specify a target pose (x, y, z, roll, pitch, yaw) for the
  end-effector (TCP). The arm's on-board controller solves inverse kinematics internally.

`bb_ufactory` provides a separate actuator for each approach.

## Joint-Space Commands — `BB.Ufactory.Actuator.Joint`

Joint-space is the default and is what most robot programs use. One `Actuator.Joint`
instance is declared per joint in the topology, each identified by its hardware
joint index (1–6 for the xArm6).

### How it works

1. A position command arrives at the actuator (via `BB.Actuator.set_position/4`, pubsub, or cast).
2. The angle is clamped to the joint's configured limits.
3. The target angle is written into the controller's **ETS table** under the key
   for that joint.
4. On a 100 Hz tick with fresh feedback, the controller reads all pending
   positions from ETS and sends a single `MOVE_JOINT` frame (register 0x17)
   covering all joints simultaneously.

This batching means that sending commands to multiple joints in rapid succession
does **not** produce multiple wire frames — they all coalesce into one frame per
tick. The arm moves all joints concurrently, which is the expected behaviour for
smooth multi-joint motion.

### Sending a joint-space command

```elixir
# Move J1 to 45° and J2 to -30° (commands are independent; both land in ETS).
# set_position/4 is synchronous: :ok means the command was accepted.
:ok = BB.Actuator.set_position(MyRobot, :j1_motor, :math.pi() / 4)
:ok = BB.Actuator.set_position(MyRobot, :j2_motor, -:math.pi() / 6)

# An optional velocity hint caps the batch speed for the move (rad/s):
:ok = BB.Actuator.set_position(MyRobot, :j1_motor, 0.5, velocity: 0.2)
```

Commands received before the same tick share a `MOVE_JOINT` frame.
The driver applies the tightest speed and acceleration limits of the
active joint motor profiles. A velocity hint can further reduce the batch
speed. Acceptance does not confirm that the arm reached its target.

### Reading joint positions back

The controller's report handler (port 30003) updates `current_position` in ETS
for each joint on every push frame (~100 Hz) and publishes
`BB.Message.Sensor.JointState`:

```elixir
BB.subscribe(MyRobot, [:sensor, :xarm], message_types: [BB.Message.Sensor.JointState])

receive do
  {:bb, [:sensor, :xarm], %BB.Message{payload: %{names: names, positions: positions}}} ->
    IO.inspect(Map.new(Enum.zip(names, positions))[:j1], label: "J1 (rad)")
end
```

---

## Cartesian-Space Commands — `BB.Ufactory.Actuator.Cartesian`

The Cartesian actuator lets you command the TCP pose directly without computing
joint angles yourself. The arm's on-board IK solver handles the conversion.

The xArm6 template provides a `:cartesian` actuator by default on a
fixed joint at the flange. Override its default rates if needed.

```elixir
defmodule ToolArm do
  use BB.Ufactory.Robots.XArm6,
    host: "192.168.1.111",
    cartesian: [speed: 100.0, acceleration: 2000.0]
end
```

### How it works

1. A `BB.Ufactory.Message.Command.CartesianMove` command arrives at the
   actuator through BB's gated command pipeline (the actuator declares the
   payload via `c:BB.Actuator.command_payloads/1`, so the framework checks
   the robot is armed and the message belongs to the current arming session).
2. A `MOVE_LINE` frame (register 0x15) is built immediately with the pose and
   the configured (or per-command) speed/acceleration.
3. The frame is forwarded **directly** to the controller via `BB.Process.call/3`
   and sent to the arm over port 502.

Cartesian commands **bypass the ETS batch loop**. Each command produces exactly
one wire frame, dispatched synchronously before the call returns.

### Sending a Cartesian command

The following examples assume an armed controller with fresh feedback.
`BB.Ufactory.move_cartesian/4` validates the command and stamps the arm
epoch when sending it. The default units are millimetres and radians.

```elixir
pose = [x: 300.0, y: 0.0, z: 400.0, roll: 0.0, pitch: 0.0, yaw: 0.0]
{:ok, :accepted} = BB.Ufactory.move_cartesian(MyRobot, :cartesian, pose)
```

Use `position_unit: :meter` to provide all three linear coordinates in metres
and optional speed and acceleration in m/s and m/s². Orientation remains
fixed-axis roll, pitch and yaw in radians. Omitted rates use the actuator's
defaults in mm/s and mm/s².

```elixir
move = [x: 0.2, y: 0.1, z: 0.25, roll: 0.0, pitch: 0.0, yaw: 0.0,
        speed: 0.05, acceleration: 0.5]

{:ok, id} = BB.Ufactory.move_cartesian(MyRobot, :cartesian, move,
  position_unit: :meter, delivery: :direct)

receive do
  {:bb, :command_rejected, :cartesian, ^id, reason} ->
    IO.inspect(reason, label: "Move refused")
after
  1_000 -> :no_reply_yet
end
```

Direct dispatch returns a correlation reference. It can also return an
immediate error, for example on invalid input. Silence leaves acceptance
and arrival unconfirmed. For custom transport
code, build `BB.Ufactory.Message.Command.CartesianMove.new!/2` and set the
envelope's `arm_epoch` to the current `BB.Safety.epoch/1` value at send time.

### Reading the current Cartesian pose

The controller publishes `BB.Ufactory.Message.CartesianPose` from each report
frame. Subscribe to the TCP pose path:

```elixir
BB.subscribe(MyRobot, [:sensor, :xarm, :tcp_pose])

receive do
  {:bb, [:sensor, :xarm, :tcp_pose], %BB.Message{payload: pose}} ->
    IO.puts("TCP position: x=#{pose.x}mm y=#{pose.y}mm z=#{pose.z}mm")
    IO.puts("TCP orientation: roll=#{pose.roll} pitch=#{pose.pitch} yaw=#{pose.yaw} (rad)")
end
```

---

## Command acknowledgement and arm sessions

`BB.Actuator.set_position/4` with the default `delivery: :pubsub` waits for
the actuator to accept the target. A joint target is staged for the next
controller tick. A Cartesian or accessory acceptance confirms the TCP send.
Use joint-state or device feedback to observe completion.

`BB.Error.State.CommandPending` means the actuator did not answer by the
deadline. The command can still reach the wire in the same arm session.
Wait for feedback or issue an explicit stop before sending a replacement.
With standard actuator commands use `delivery: :direct`,
`reply_on_reject?: true` and a `command_id` reference to receive correlated
BB and driver rejections. The reason may be any term. Use `inspect/1` when
logging it. For synchronous Stop or Hold, request `delivery: :pubsub`.

Disarm invalidates the targets and queued motion sends from that session.
The legacy `{:move_cartesian, ...}` casts are retired. Use a
`CartesianMove` message stamped with the arm epoch when you send it.

## Aligning sensor data with joint history

BB records joint configurations from `JointState` reports by default. To
project a sensor reading through the robot's earlier configuration, use its
local monotonic timestamp after the relevant joint reports have been processed.

```elixir
state = BB.Robot.Runtime.get_robot_state(MyRobot)

BB.Robot.State.get_all_configurations_at(state, sensor_message.monotonic_time)
```

Joint state, TCP pose, and wrench from the same firmware frame share a host
receipt timestamp. Multiple frames in one TCP chunk get consecutive
monotonic nanoseconds in wire order so history retains every frame.
Their shared wall time records host receipt. The protocol supplies no
synchronized device capture time.
History can return the last sample after a stream stops, so validate freshness
separately. In a custom BB robot definition, declare pose and wrench as
sensor sources so BB can resolve them during estimator wiring. Place the
estimator on the link that consumes those inputs.

```elixir
sensors do
  sensor :tool_pose, {BB.Ufactory.Sensor.CartesianPose, controller: :xarm}
  sensor :tool_wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm}
end

topology do
  link :base do
    estimator :contact_pose, MyApp.ContactPoseEstimator do
      input :wrench, [:sensor, :tool_wrench], driver?: true,
        max_input_age: ~u(50 millisecond)

      input :pose, [:sensor, :tool_pose],
        max_input_age: ~u(50 millisecond)

      sync_tolerance ~u(20 millisecond)
      lost_after ~u(100 millisecond)
    end

    # Define the arm's joints here.
  end
end
```

Import `BB.Unit` for the time literals. Tune the intervals to the measured report
rate and application. BB rejects
estimator inputs stamped on other BEAM nodes. The robot DSL can also set the
joint-history retention and interpolation gap.

## Joint-Space vs Cartesian — When to Use Each

| Consideration | Joint-Space | Cartesian |
|---------------|-------------|-----------|
| **Ease of programming** | Requires knowing target joint angles | Intuitive — specify where the hand should be |
| **IK singularities** | None — joints move directly | Arm may reject commands near singularities |
| **Multi-joint coordination** | Batched at 100 Hz — all joints move together | Single command moves TCP; arm handles coordination |
| **Trajectory smoothness** | Depends on your rate of ETS writes | Arm's motion planner handles interpolation |
| **Speed/accel control** | Joint profile limits and velocity hints | Per-actuator and per-command override |
| **Accessories** | Works alongside gripper, track | Works alongside gripper, track |
| **Best for** | Repeatable joint configurations, learning poses, simulation | Pick-and-place, task-space programming, reactive control |

### Mixing both approaches

The xArm6 template declares both actuators. A successful Cartesian send
retires the old joint targets. A new joint command restarts joint streaming.
Avoid overlapping commands and verify convergence before switching modes.
For pose, velocity and contact estimates see
[Feedback and safety](04-feedback-and-safety.md).

---

## Protocol Reference

| Actuator | Register | Encoding |
|----------|----------|----------|
| `Actuator.Joint` | 0x17 `MOVE_JOINT` | 10× fp32 LE: angles[7] + speed + accel + mvtime |
| `Actuator.Cartesian` | 0x15 `MOVE_LINE` | 9× fp32 LE: pose[6] + speed + accel + mvtime |

Both registers produce a response with a status byte. Motion dispatch
does not wait for a firmware acknowledgement. Monitor `ArmStatus`, safety
notifications and measured motion separately.

Do not confuse register 0x15 (`MOVE_LINE`, Cartesian linear) with register 0x18
(`MOVE_LINE_AA`, arc-blending variant). `Actuator.Cartesian` always uses 0x15.
