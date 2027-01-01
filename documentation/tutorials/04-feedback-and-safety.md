<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# Feedback and safety with BB 0.39

This guide covers the driver changes since BB 0.33.2. Review the
[BB upgrade guide](https://hexdocs.pm/bb/0.39.0/upgrade-bb.html) when
porting a robot with custom commands, controllers or estimators.

## Before arming

**Review the two changed defaults.** By default a new, unsuppressed
hardware error during an armed session now latches BB in `:error`.
The post-clear grace period is now zero. Previous releases suppressed
fault reports for three seconds after an automatic clear.

| Event | Driver behavior |
| --- | --- |
| New nonzero `GET_ERROR` code | Publish a `BB.Safety.HardwareError` at `[:safety, :error]`. With `hardware_fault_action: :latch`, revoke local motion and request disarm of that arm epoch. |
| Repeated code | Report once until the code changes, clears or a new session begins. Warnings alone do not trigger the latch. |
| Code in `ignore_error_codes` or during `error_report_grace_ms` | Keep codes visible in `ArmStatus`. Suppress notification and latching. Recheck persistent faults on the next poll after grace expires. |
| Missing or stale reports | Pause joint dispatch and refuse Cartesian commands. Joint Stop and Hold discard pending targets when they cannot brake from fresh feedback. |
| Continuous stale reports while armed | After `feedback_loss_fatal_ms` of staleness, request disarm for the failing epoch and restart the controller. This applies even with no pending joint moves. |
| Command transport failure or replacement controller while armed | Revoke the session and request disarm. Reconnection never enables a replacement under an existing epoch. |

`BB.Safety.report_error/3` is a notification. The driver makes a separate,
epoch-checked transition to `:error`. `hardware_fault_action: :report` delegates
the hardware-code response to the application. Use this only with a deliberate
fault policy. It leaves the transport and report-loss protections in place.
A declared collision sensor still forwards matching `ArmStatus` events,
including suppressed codes.

`auto_clear_errors` defaults to `true`. Set it to `false` to omit the automatic
firmware clear. The grace period only applies after that automatic clear.
Configure a value in milliseconds if a particular controller needs time to
clear a prior error. Grace suppresses real faults during that interval too.

## Arm and disarm

On the real driver, including a firmware simulator, wait for setup and
recent reports before sending motion.

```elixir
:ok = BB.Safety.arm(MyRobot)
:ok = BB.Ufactory.await_ready(MyRobot, :xarm, 5_000)
```

The second call waits within the current epoch. It can return
`{:error, :not_armed}`, `{:error, :arming_ended}` or `{:error, :timeout}`.
A timeout leaves BB's arm state unchanged. Check the driver and request
disarm if readiness fails. Readiness confirms that setup frames were sent
and feedback is recent. Physical enable and motion completion require
separate verification. Kinematic simulation has no driver sockets or
readiness table.

BB runs registered disarm callbacks concurrently. The controller requests
stop on a fresh connection, or disables the motors for `disarm_action: :hold`.
The latter differs from an actuator's per-joint Hold. Gripper and track
disable writes require an RS485 echo. The driver gives its controller one
second to respond, leaving time within BB's default five-second callback
timeout for an independent connection if the transport fails. Expired
requests are discarded when the controller resumes. The F/T disable is
best effort.

An abrupt kill of the BB safety process bypasses its callbacks. If the
driver is still armed when its supervisor stops it, the driver attempts
the configured disarm and accessory disables on the existing socket.
Those final writes are unconfirmed. They require a surviving driver,
socket and VM. A replacement robot starts disarmed in software. Verify
the physical system separately after any such failure.

Call `BB.Safety.disarm/1` when finished. If disarm fails or BB latches
`:error`, treat the physical state as unconfirmed. Investigate the reported
cause, restore connectivity and have the operator verify the equipment.
`BB.Safety.force_disarm/1` acknowledges the error and can restart a stopped
topology. Never automate that acknowledgement. A fresh arm is required for
further motion.

Ordinary command execution, cancellation and custom pre-disarm work can
share BB's state topic. A parking command may move until hardware disarm
begins. It must actually disarm within BB's timeout. If it finishes with
the robot still armed, BB latches an error. Await command completion or
a final `BB.Command.Event` before starting dependent work. Cancellation
can kill a slow command without running its termination callback. Keep
hardware shutdown in registered disarm callbacks.

## Live parameters

Use BB parameter references in the component options.

```elixir
defmodule TunableArm do
  use BB.Ufactory.Robots.XArm6,
    host: "127.0.0.1",
    controller: [report_stale_ms: param([:stale_ms])],
    cartesian: [speed: param([:tcp_speed])]

  parameters do
    param :stale_ms, type: :integer, default: 250
    param :tcp_speed, type: :float, default: 100.0
  end
end
```

For an already started, disarmed robot, subscribe before editing.

```elixir
BB.subscribe(TunableArm, [:param_rejected])
:ok = BB.Parameter.set(TunableArm, [:tcp_speed], 80.0)
```

BB delivers parameter changes asynchronously. A refused change produces
`{:bb, [:param_rejected, :tcp_speed], %BB.Message{payload: %BB.Parameter.Rejected{}}}`
and BB restores the retained value. A successful `set/3` alone does not
confirm application. Verify the resulting setting and driver behavior
before arming. Use conservative parameter defaults since BB can fall back
to them at startup.

| Component | Changes accepted while disarmed |
| --- | --- |
| Controller | `loop_hz`, `heartbeat_interval_ms`, `report_stale_ms`, `feedback_loss_fatal_ms`, `disarm_action`, `auto_clear_errors`, `hardware_fault_action`, `ignore_error_codes`, `error_report_grace_ms` |
| Cartesian actuator | `speed` and `acceleration` |
| Gripper | `speed`, applied in the next arm sequence |
| Linear track | `speed` and `stroke_mm` |
| Contact estimator | Force and torque thresholds and release ratio |

Restart for endpoint, model, joint or sensor binding, calibration,
unit and persistent hardware changes. Invalid configuration is rejected
before writing persistent controller settings. The fence is read back
before enable. Verify tool settings and reduced-mode limits on the device.

## Estimators and reactive control

This example targets a simulator or bench with an F/T source. Declaring
`ForceTorque` requests F/T enable. Omit that sensor and its dependent
controller on an arm without F/T. The numbers below illustrate the API.
Choose thresholds and timing from the application and measured sensor
behavior. Software estimates and reactions cannot replace hardware
safeguards.

```elixir
defmodule ObservedArm do
  use BB.Ufactory.Robots.XArm6, host: "127.0.0.1"

  sensors do
    sensor :joints, {BB.Ufactory.Sensor.JointState, controller: :xarm} do
      estimator :joint_velocity, BB.Ufactory.Estimator.Velocity
    end

    sensor :tool_pose, {BB.Ufactory.Sensor.CartesianPose, controller: :xarm} do
      estimator :velocity, {BB.Ufactory.Estimator.Velocity, max_rate: ~u(50 hertz)} do
        max_input_age ~u(50 millisecond)
        lost_after ~u(250 millisecond)
      end
    end

    sensor :tool_wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm} do
      estimator :filtered, {BB.Ufactory.Estimator.FilteredWrench, time_constant_ms: 50}

      estimator :contact, {BB.Ufactory.Estimator.Contact,
        force_threshold_n: 5.0, torque_threshold_nm: 2.0, release_ratio: 0.8} do
        max_input_age ~u(50 millisecond)
        lost_after ~u(250 millisecond)
        on_lost :disarm
      end
    end
  end

  controllers do
    controller :force_limit, {BB.Controller.Threshold,
      topic: [:sensor, :tool_wrench, :contact],
      message_types: [BB.Ufactory.Message.Contact],
      field: :force_n, max: 10.0, action: command(:disarm)}
  end

  commands do
    command :disarm do
      handler BB.Command.Disarm
      allowed_states [:idle]
    end
  end
end
```

The joint sensor uses `BB.Estimator.Source` to subscribe directly to
`[:sensor, :xarm]`. Reposting the same joint positions would risk overwriting
newer values in BB's runtime. All outputs retain the source timestamp.

| Topic | Payload and units |
| --- | --- |
| `[:sensor, :joints, :joint_velocity]` | `BB.Message.Sensor.JointState` with names and velocities in rad/s. Positions and efforts stay empty. |
| `[:sensor, :tool_pose, :velocity]` | `BB.Message.Geometry.Twist` in the base frame, m/s and rad/s |
| `[:sensor, :tool_wrench, :filtered]` | `BB.Message.Geometry.Wrench` in the sensor frame, N and N·m |
| `[:sensor, :tool_wrench, :contact]` | `BB.Ufactory.Message.Contact` with `force_n`, `torque_nm` and `active?` |

Velocity uses the shortest angular rotation between poses. A gap over
`max_gap_ms` (250 by default) resets the derivative and filter. Velocity
skips intervals shorter than 1 ms so coalesced reports cannot turn a
nanosecond ordering difference into a velocity spike. These estimates use
host receipt time and are subject to TCP jitter. Set `max_gap_ms` above
the expected interval when limiting input rate.

The filter and contact detector are siblings. Both receive the firmware's
`ft_filtered` wrench. The extra low-pass filter delays peaks. The contact
estimator processes each delivered input, activates at either threshold and
releases below both scaled thresholds. The example's separate disarm rule
checks **force above 10 N**. Reaching the contact threshold alone only
changes `active?`.

BB filters by payload type before evaluating a threshold. A missing field
is ignored, a `nil` reading trips by default, and silence produces no
threshold check. `lost_after` detects silence independently. Health commands
are dispatched on transitions and can be refused by BB. A source already
lost before arming may stay lost without another transition. Check F/T
availability before work that requires it, and monitor recovery.

For a policy based on typed arm faults, the following controller selects
one error code. Pair it with a declared disarm command and an explicit
application policy for all other codes. Leave `:latch` enabled when all
unsuppressed faults should stop the session.

```elixir
controllers do
  controller :contact_watch, {BB.Controller.PatternMatch,
    topic: [:safety, :error],
    message_types: [BB.Safety.HardwareError],
    match: fn msg ->
      match?(%BB.Safety.HardwareError{
        path: [:xarm],
        error: %BB.Error.Protocol.Ufactory.HardwareFault{error_code: 31}
      }, msg.payload)
    end,
    action: command(:disarm)}
end
```

## Diagnostics

`BB.Ufactory.feedback_health(MyRobot)` returns `{:ok, health}` with separate
`report` and `wrench` statuses and ages in milliseconds. Both use the
controller's `report_stale_ms`. A short report can be fresh while the
wrench is `:unavailable` or `:stale`. Never interpret silence as zero force.
An unavailable controller returns an error.

Inspect `[:bb, :loop, :tick]` telemetry with `label: :joint_control` for
elapsed time, skipped periods and deadline error. BB emits
`[:bb, :estimator, :dropped]` with `reason: :rate_limited` when an input
arrives before the next allowed slot. Watch `[:bb, :estimator, :transition]`
for degraded, lost and healthy states. Recovery from loss first moves to
degraded, then to healthy after enough good inputs.
