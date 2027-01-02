# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory do
  @moduledoc """
  Beam Bots integration for UFactory xArm robotic arms.

  `BB.Ufactory` provides controller, actuator, and sensor modules that plug into
  the [BB robotics framework](https://hex.pm/packages/bb) for UFactory xArm arms:
  **xArm5, xArm6, xArm7, Lite6, and xArm850**.

  ## Architecture

  The arm communicates over two independent TCP connections:

  | Socket | Port | Direction | Purpose |
  |--------|------|-----------|---------|
  | Command | 502 | Client → Arm | Send register commands; receive responses |
  | Report | 30003 | Arm → Client | Arm pushes joint state at ~100 Hz |

  `BB.Ufactory.Controller` owns both connections. An ETS table acts as a shared
  blackboard — joint actuators write target positions into it, and the controller's
  100 Hz loop batches all pending positions into a single `MOVE_JOINT` frame each
  tick. Cartesian and accessory commands (gripper, linear track) bypass the ETS
  loop and are sent immediately via `BB.Process.call/3`.

  ```
  Actuator.Joint  ──writes set_position──▶  ETS table
                                                │
  Controller loop (100 Hz) ──reads ETS──▶  cmd_move_joints frame ──▶ arm:502
  arm:30003 ──pushes report──▶ Controller ──updates ETS current_position
                                         ──publishes JointState, CartesianPose
  ```

  ## Quick Start

  The fastest path to a working xArm6 is to `use BB.Ufactory.Robots.XArm6`,
  which provides the complete six-joint topology and only requires a host address:

      defmodule MyRobot do
        use BB.Ufactory.Robots.XArm6, host: "192.168.1.111"
      end

  Accessories and controller configuration are options of the same macro
  (`gripper:`, `linear_track:`, `controller:`) — see
  `BB.Ufactory.Robots.XArm6` for the full list.

  After `BB.Safety.arm/1`, use `await_ready/3` before hardware motion.
  Use `move_cartesian/4` to stamp Cartesian commands with the active epoch.
  `feedback_health/2` reports the age of the joint and wrench streams.
  Review the [BB 0.39 migration guide](documentation/tutorials/04-feedback-and-safety.md)
  before arming. Hardware faults latch an active session by default.

  ## Full Robot Definition Example

  For a topology `use BB.Ufactory.Robots.XArm6` cannot express (renamed
  joints, the arm composed into a larger robot), define it with `use BB`
  directly. Accessory actuators (Cartesian, gripper, linear track) hang off
  **fixed mount joints** — bb's DSL only allows actuators under joints:

      defmodule MyRobot do
        use BB
        import BB.Unit

        controllers do
          controller :xarm, {BB.Ufactory.Controller,
            host: "192.168.1.111",
            model: :xarm6,
            loop_hz: 100
          }
        end

        topology do
          link :base do
            joint :j1 do
              type :revolute

              limit do
                lower ~u(-360 degree)
                upper ~u(360 degree)
                effort ~u(50 newton_meter)
                velocity ~u(180 degree_per_second)
              end

              actuator :j1_motor, {BB.Ufactory.Actuator.Joint, joint: 1, controller: :xarm}

              link :link1 do
                # ... joints j2–j6 nest here exactly like j1, ending in :link6.
                # Copy the full chain (with per-joint limits) from the source
                # of BB.Ufactory.Robots.XArm6.

                joint :cartesian_mount do
                  type :fixed

                  # Optional: Cartesian actuator — commands end-effector pose
                  actuator :cartesian, {BB.Ufactory.Actuator.Cartesian,
                    controller: :xarm,
                    speed: 100.0,
                    acceleration: 2000.0
                  }

                  link :cartesian_body do
                  end
                end

                joint :gripper_mount do
                  type :fixed

                  # Optional: Gripper G2 — position in pulse units (0–850)
                  actuator :gripper, {BB.Ufactory.Actuator.Gripper,
                    controller: :xarm,
                    speed: 1500
                  }

                  link :gripper_body do
                  end
                end
              end
            end

            joint :track_mount do
              type :fixed

              # Optional: Linear track — position in millimetres
              actuator :track, {BB.Ufactory.Actuator.LinearTrack,
                controller: :xarm,
                speed: 200
              }

              link :track_body do
              end
            end
          end
        end

        sensors do
          # Optional: UFactory Force/Torque sensor — publishes BB.Ufactory.Message.Wrench
          sensor :wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm}
        end
      end


  ## Module Inventory

  | Module | Role |
  |--------|------|
  | `BB.Ufactory.Controller` | `BB.Controller` — TCP sockets, ETS table, 100 Hz loop, heartbeat, pubsub |
  | `BB.Ufactory.Protocol` | Frame builder and parser for port 502 commands |
  | `BB.Ufactory.Report` | Report frame parser for port 30003 push data |
  | `BB.Ufactory.Registers` | Module-attribute constants for all register addresses |
  | `BB.Ufactory.Model` | Per-model joint counts and limits (xArm5/6/7, Lite6, xArm850) |
  | `BB.Ufactory.Actuator.Joint` | `BB.Actuator` — joint-space position via ETS + 100 Hz loop |
  | `BB.Ufactory.Actuator.Cartesian` | `BB.Actuator` — Cartesian end-effector pose via `MOVE_LINE` |
  | `BB.Ufactory.Actuator.Gripper` | `BB.Actuator` — Gripper G2 position (pulse units 0–850) |
  | `BB.Ufactory.Actuator.LinearTrack` | `BB.Actuator` — linear track position in mm (RS485 proxy) |
  | `BB.Ufactory.Sensor.JointState` | Direct estimator source for joint feedback |
  | `BB.Ufactory.Sensor.CartesianPose` | Forwards TCP pose to a declared sensor topic |
  | `BB.Ufactory.Sensor.Collision` | Publishes matching collision and fence faults |
  | `BB.Ufactory.Estimator.Velocity` | Joint angular velocities or base-frame TCP twist |
  | `BB.Ufactory.Estimator.FilteredWrench` | Time-based low-pass filter for wrench samples |
  | `BB.Ufactory.Estimator.Contact` | Force and torque thresholds with hysteresis |
  | `BB.Ufactory.Message.Contact` | Contact state, force and torque magnitudes |
  | `BB.Ufactory.Sensor.ForceTorque` | `BB.Sensor` — forwards report-stream F/T data, publishes `Wrench` |
  | `BB.Ufactory.Message.ArmStatus` | Reported state and mode with polled error and warning codes |
  | `BB.Ufactory.Message.CartesianPose` | TCP pose (x/y/z/roll/pitch/yaw) from report socket |
  | `BB.Ufactory.Message.Wrench` | Fx/Fy/Fz/Tx/Ty/Tz from the F/T sensor |
  | `BB.Ufactory.Robots.XArm6` | Pre-built `BB` robot definition for the xArm6 |
  | `BB.Error.Protocol.Ufactory.HardwareFault` | Structured error for xArm hardware fault codes |
  | `BB.Error.Protocol.Ufactory.ConnectionError` | TCP connection failure |
  | `BB.Error.Protocol.Ufactory.CommandRejected` | Firmware error or invalid-command status for a checked write |

  ## Protocol Notes

  - **Angles on the wire are always radians.** BB also uses radians, so no conversion is needed.
  - **Mixed endianness:** u16 header fields are big-endian; fp32 payload fields are little-endian.
    The only exception is the linear track position, which is int32 big-endian.
  - By default the controller sends a `GET_STATE` heartbeat every second.
    `BB.Ufactory.Protocol.heartbeat/0` returns the frame before transaction stamping.
  - **Modbus-TCP variant:** The protocol identifier in the header is `0x0002` (not the standard
    Modbus `0x0000`). The developer manual is the authoritative spec.
  """

  alias BB.Error.State.ActuatorNotRunning
  alias BB.Error.State.CommandPending
  alias BB.Math.Transform
  alias BB.Math.Vec3
  alias BB.Message
  alias BB.Message.Geometry
  alias BB.Ufactory.ArmSession
  alias BB.Ufactory.CommandSocket
  alias BB.Ufactory.FeedbackHealth
  alias BB.Ufactory.Message.CartesianPose
  alias BB.Ufactory.Message.Command.CartesianMove
  alias BB.Ufactory.Message.Wrench
  alias BB.Ufactory.Options

  @doc """
  Wait for the local driver to finish arm setup and have fresh feedback.

  Call after `BB.Safety.arm/1` when using the real controller or firmware
  simulator. `timeout_ms` bounds the wait, and zero checks once. A disarm
  or re-arm ends this wait. The check sends no command and cannot confirm
  the physical motor state or completion of a move.
  """
  @spec await_ready(module(), atom(), non_neg_integer()) ::
          :ok | {:error, :not_armed | :arming_ended | :timeout}
  def await_ready(robot, controller \\ :xarm, timeout_ms \\ 5_000)
      when is_atom(controller) and is_integer(timeout_ms) and timeout_ms >= 0 do
    ArmSession.await_ready(robot, controller, timeout_ms)
  end

  @doc """
  Read the current `BB.Ufactory.FeedbackHealth` of an xArm controller.

  No hardware command is sent. The controller may be unavailable during
  startup or supervision restart.
  """
  @spec feedback_health(module(), atom()) :: {:ok, FeedbackHealth.t()} | {:error, term()}
  def feedback_health(robot, controller \\ :xarm) do
    CommandSocket.call(robot, controller, :feedback_health)
  end

  @move_options [
    delivery: [type: {:in, [:call, :direct]}, default: :call],
    position_unit: [type: {:in, [:millimeter, :meter]}, default: :millimeter]
  ]

  @doc """
  Send a validated Cartesian move under the current BB arm epoch.

  Pass `attrs` as the fields of `BB.Ufactory.Message.Command.CartesianMove`. The
  default linear units are mm, mm/s and mm/s². `position_unit: :meter` accepts
  m, m/s and m/s² instead. Angles always use radians. Omitted rates use
  the actuator's configured defaults.

  A synchronous call returns `{:ok, :accepted}` on driver acceptance. With
  `delivery: :direct` the caller gets `{:ok, id}` after dispatch and can receive
  `{:bb, :command_rejected, actuator, id, reason}`. Supply a `command_id`
  reference or use the generated one. Neither delivery confirms physical
  arrival. A timeout leaves delivery uncertain, so do not blindly retry.
  If the robot registry or actuator is absent, both modes return
  `{:error, %BB.Error.State.ActuatorNotRunning{}}`.
  """
  @spec move_cartesian(module(), atom(), keyword(), keyword()) ::
          {:ok, :accepted | reference()} | {:error, term()}
  def move_cartesian(robot, actuator, attrs, opts \\ []) do
    with {:ok, opts} <- Spark.Options.validate(opts, @move_options),
         {:ok, message} <-
           CartesianMove.new(actuator, in_millimeters(attrs, opts[:position_unit])) do
      message =
        case BB.Safety.epoch(robot) do
          {:ok, epoch} -> %{message | arm_epoch: epoch}
          :error -> message
        end

      deliver(robot, actuator, message, opts[:delivery])
    end
  end

  defp in_millimeters(attrs, :millimeter), do: attrs

  defp in_millimeters(attrs, :meter) do
    Enum.map(attrs, fn
      {key, value} when key in [:x, :y, :z, :speed, :acceleration] ->
        # Invalid values are refused by CartesianMove.validate/1.
        {key, if(Options.fp32?(value), do: value * 1000, else: value)}

      field ->
        field
    end)
  end

  # Registry raises for an absent table before startup and during
  # shutdown. Keep the rescue local to delivery, after validation.
  defp deliver(robot, actuator, message, mode) do
    send_cartesian(robot, actuator, message, mode)
  rescue
    ArgumentError -> not_running(robot, actuator)
  end

  defp send_cartesian(robot, actuator, message, :direct) do
    if BB.Process.whereis(robot, actuator) == :undefined do
      not_running(robot, actuator)
    else
      id = message.payload.command_id || make_ref()
      message = put_in(message.payload.command_id, id)
      :ok = BB.cast(robot, actuator, {:command, message, self()})
      {:ok, id}
    end
  end

  defp send_cartesian(robot, actuator, message, :call) do
    BB.call(robot, actuator, {:command, message}, 5_000)
  catch
    :exit, {:timeout, _} ->
      {:error,
       CommandPending.exception(
         robot: robot,
         actuator: actuator,
         command: CartesianMove,
         timeout_ms: 5_000
       )}

    :exit, {:noproc, _} ->
      not_running(robot, actuator)
  end

  defp not_running(robot, actuator) do
    {:error,
     ActuatorNotRunning.exception(robot: robot, actuator: actuator, command: CartesianMove)}
  end

  @doc """
  Convert a TCP pose or wrench report into a standard BB geometry message.

  Keeps the source frame, envelope and timestamps. Translation is converted
  to metres, orientation is a rigid transform and force and torque stay in
  N and N·m. This does not transform a wrench into another coordinate frame.
  """
  @spec to_geometry(Message.t()) :: Message.t()
  def to_geometry(%Message{payload: %CartesianPose{} = pose} = message) do
    # xArm reports translation in the base frame and fixed-axis RPY.
    # Compose T * Rz * Ry * Rx so the tool rotation never rotates its position.
    transform =
      Transform.compose_all([
        Transform.translation(Vec3.new(pose.x / 1000, pose.y / 1000, pose.z / 1000)),
        Transform.rotation_z(pose.yaw),
        Transform.rotation_y(pose.pitch),
        Transform.rotation_x(pose.roll)
      ])

    %{message | payload: %Geometry.Pose{transform: transform}}
  end

  def to_geometry(%Message{payload: %Wrench{} = wrench} = message) do
    force = Vec3.new(wrench.fx, wrench.fy, wrench.fz)
    torque = Vec3.new(wrench.tx, wrench.ty, wrench.tz)
    %{message | payload: %Geometry.Wrench{force: force, torque: torque}}
  end
end
