# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.Joint do
  @moduledoc """
  Joint-space position actuator for xArm joints.

  One instance runs per joint. On receiving a `%BB.Message.Actuator.Command.Position{}`
  command, the actuator clamps the angle to joint limits and writes the target
  `set_position` into the controller's ETS table. The controller's 100 Hz loop
  reads all pending `set_position` values and batches them into a single
  `cmd_move_joints` frame.

  All command transports (`BB.Actuator.set_position/4` over pubsub, direct
  cast, synchronous call) converge on `c:BB.Actuator.handle_command/2` —
  `BB.Actuator.Server` subscribes to the command topic, checks that the robot
  is armed, and gates payload types before the driver sees them.

  ## Accepted commands

  - `Command.Position` — clamp to joint limits, write `set_position` to ETS.
  - `Command.Stop` — brake this joint by latching its current reported
    position as the target. The 100 Hz loop keeps commanding that position, so
    the firmware decelerates the joint and it stays put. If no report frame
    has arrived yet, the pending target is cleared instead — nothing has been
    dispatched, so clearing it cancels the motion.
  - `Command.Hold` — same latch as `Stop`; in position mode, holding the
    current angle actively resists external force. Refused when the current
    position is unknown (no report frame yet).

  Per-joint "passive" stop does not exist on this hardware (motor enable is
  arm-wide), so both `Stop` and `Hold` brake at the current position. Making
  the whole arm safe is the controller's `disarm/1`.

  ## Capabilities

  Declares `:position_feedback` and `:effort_feedback`: the controller
  publishes `BB.Message.Sensor.JointState` (angles + torques from every
  ~100 Hz report frame) on `[:sensor, controller_name]`, so joints driven by
  this actuator do not need a separate position sensor.

  ## ETS Write

  The actuator reads the current ETS row first to preserve `current_position`
  and `current_torque` written by the controller's report socket handler, then
  writes only the `set_position` field.

  ## BeginMotion

  A `BB.Message.Actuator.BeginMotion` message is published to
  `[:actuator | bb.path]` after each position command so that the open-loop
  position estimator can track expected arrival.
  """

  use BB.Actuator,
    options_schema: [
      joint: [
        type: {:in, 1..7},
        required: true,
        doc: "1-based joint index (1 = base joint)"
      ],
      controller: [
        type: :atom,
        required: true,
        doc: "Name of the xArm controller in the robot's registry"
      ]
    ]

  require Logger

  alias BB.Actuator.MotorProfile
  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Message
  alias BB.Message.Actuator.BeginMotion
  alias BB.Message.Actuator.Command
  alias BB.Ufactory.ArmSession
  alias BB.Ufactory.Options

  # ── init/1 ──────────────────────────────────────────────────────────────────

  # The hardware binding and the sensor or joint configuration are fixed
  # for this process. A changed binding requires a controlled restart.
  @impl BB.Actuator
  def handle_options(_opts, _state), do: {:error, :restart_required}

  @impl BB.Actuator
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    joint = Keyword.fetch!(opts, :joint)
    controller = Keyword.fetch!(opts, :controller)

    ets = BB.Process.call(bb.robot, controller, :get_ets)
    model_config = BB.Process.call(bb.robot, controller, :get_model_config)

    cond do
      joint > model_config.joints ->
        # Fail at init instead of crash-looping with a MatchError on the first
        # position command (Enum.at below would return nil limits).
        {:stop, {:invalid_joint, joint, model_config.joints}}

      transmission_declared?(bb) ->
        # bb converts Position commands into MOTOR space before
        # handle_command, but this driver streams the value to the firmware
        # as a JOINT angle — with any non-identity transmission the two
        # spaces differ and every command would be silently wrong. xArm
        # joints are directly driven; refuse the configuration outright.
        {:stop, {:unsupported_transmission, List.last(bb.path)}}

      true ->
        profile = Keyword.get(opts, :motor_profile) || %MotorProfile{}
        model_limits = Enum.at(model_config.limits, joint - 1)
        state = %{bb: bb, joint: joint, controller: controller, ets: ets}
        configure_limits(state, profile, model_limits, model_config.max_speed_rads)
    end
  end

  # ── disarm/1 — controller handles hardware stop ──────────────────────────────

  @impl BB.Actuator
  def disarm(_opts), do: :ok

  # ── Capabilities and accepted command payloads ──────────────────────────────

  # The controller reads position and torque back from every report frame and
  # publishes them as JointState, so the joints this actuator drives need no
  # separate position sensor. Velocity is not present in report frames.
  @impl BB.Actuator
  def capabilities(_opts), do: [:position_feedback, :effort_feedback]

  @impl BB.Actuator
  def command_payloads(_opts), do: [Command.Position, Command.Stop, Command.Hold]

  # ── handle_command/2 — all transports converge here ─────────────────────────

  @impl BB.Actuator
  def handle_command(%Message{arm_epoch: epoch} = message, state) do
    # Pin this command to the current table, keeping its registered name
    # in long-lived state for future arm sessions.
    with {:ok, table} <- ArmSession.table(state.ets, epoch),
         :ok <- apply_command(message, %{state | ets: table}) do
      {:noreply, state}
    else
      :error -> {:reply, CommandFailed.reply(:motion, :inactive_arm_epoch), state}
      {:error, _} = error -> {:reply, error, state}
    end
  rescue
    # The controller can die between the epoch check and the ETS write.
    ArgumentError -> {:reply, CommandFailed.reply(:motion, :controller_unavailable), state}
  end

  defp apply_command(message, state) do
    # Refresh the limits before the target in case the controller and its
    # table were replaced. Stop/Hold use the same profile as Position.
    :ets.insert(state.ets, {{:rate_limits, state.joint}, {state.max_speed, state[:max_acceleration]}})
    dispatch(message, state)
  end

  defp dispatch(%Message{payload: %Command.Position{} = cmd, arm_epoch: epoch}, state) do
    apply_position_command(cmd, epoch, state)
  end

  # Both :immediate and :decelerate stop modes brake at the current position —
  # the firmware's own planner always decelerates smoothly, so the distinction
  # has no hardware expression here.
  defp dispatch(%Message{payload: %Command.Stop{}, arm_epoch: epoch}, state) do
    case brake_at_current(state, epoch) do
      :ok ->
        :ok

      :no_feedback ->
        # No report frame yet means the loop has never dispatched a move
        # (it skips ticks while any joint's position is unknown), so
        # clearing the pending target cancels the motion outright.
        clear_set_position(state.ets, state.joint)

      :stale ->
        CommandFailed.reply(:stop, :stale_feedback)
    end
  end

  defp dispatch(%Message{payload: %Command.Hold{}, arm_epoch: epoch}, state) do
    case brake_at_current(state, epoch) do
      :ok ->
        :ok

      :no_feedback ->
        # A pending target must not start moving when the first report
        # arrives after an unsuccessful Hold.
        clear_set_position(state.ets, state.joint)
        # Log for callers that did not request a correlated rejection.
        Logger.warning(
          "[BB.Ufactory.Actuator.Joint] J#{state.joint} Hold refused: current position unknown"
        )

        CommandFailed.reply(:hold, :position_unknown)

      :stale ->
        CommandFailed.reply(:hold, :stale_feedback)
    end
  end

  defp dispatch(%Message{payload: payload}, _state) do
    {:error, {:unsupported_command, payload.__struct__}}
  end

  # ── Private helpers ──────────────────────────────────────────────────────────

  # bb resolves the topology's `limit do ... end` block into a MotorProfile
  # and injects it into the resolved opts, so a user who tightens a joint's
  # range in their robot module gets that range enforced by the clamp.
  # Topology limits can only narrow, never widen, the factory range (the
  # firmware enforces the factory limits regardless). Hand-built option
  # lists (tests, scripts) carry no profile — fall back to the model limits.
  # Motor space equals joint space here because init refuses transmissions.
  defp configure_limits(state, profile, {model_lower, model_upper}, model_speed) do
    lower = max(model_lower, profile.motor_lower || model_lower)
    upper = min(model_upper, profile.motor_upper || model_upper)
    speed = min(model_speed, profile.motor_velocity_limit || model_speed)
    accel = profile.motor_acceleration_limit

    if lower <= upper and Options.rate?(speed) and (is_nil(accel) or Options.rate?(accel)) do
      BB.Safety.register(__MODULE__, robot: state.bb.robot, path: state.bb.path)
      {:ok, Map.merge(state, %{limits: {lower, upper}, max_speed: speed, max_acceleration: accel})}
    else
      {:stop, {:invalid_joint_limits, state.joint}}
    end
  end

  # True when the robot's topology declares a transmission on this actuator.
  # The `function_exported?` guard covers hand-built robots in tests that
  # never define `robot/0`.
  defp transmission_declared?(bb) do
    Code.ensure_loaded?(bb.robot) and function_exported?(bb.robot, :robot, 0) and
      match?(
        %{transmission: transmission} when not is_nil(transmission),
        Map.get(bb.robot.robot().actuators, List.last(bb.path))
      )
  end

  defp apply_position_command(%Command.Position{position: position} = cmd, epoch, state) do
    {lower, upper} = state.limits
    clamped = position |> max(lower) |> min(upper)

    if clamped != position do
      Logger.debug(
        "[BB.Ufactory.Actuator.Joint] J#{state.joint} position #{position} clamped to #{clamped}"
      )
    end

    # The velocity hint travels with the target; cmd_move_joints takes one
    # speed for the whole batch, so the loop uses the slowest pending hint.
    cur_pos = write_set_position(state.ets, state.joint, clamped, cmd.velocity, epoch)
    publish_begin_motion(cmd, clamped, cur_pos, state)
    :ok
  end

  # Latches the joint's current reported position as its target, so the 100 Hz
  # loop brakes the joint there. The velocity hint is cleared — braking should
  # happen at the model's full speed, not at a leisurely pace a previous move
  # requested. Returns :no_feedback when no report frame has populated
  # current_position yet.
  defp brake_at_current(state, epoch) do
    case :ets.lookup(state.ets, state.joint) do
      [{_joint, cur_pos, _cur_torq, _sp, _sv, _epoch}] when is_number(cur_pos) ->
        expiry = :ets.lookup_element(state.ets, :feedback_until, 2, nil)
        if is_integer(expiry) and System.monotonic_time(:millisecond) <= expiry do
          write_set_position(state.ets, state.joint, cur_pos, nil, epoch)
          :ok
        else
          # Do not resume the old target if reports come back.
          clear_set_position(state.ets, state.joint)
          :stale
        end

      _ ->
        :no_feedback
    end
  end

  # The controller's report handler writes the current_position and
  # current_torque columns of the same rows at ~100 Hz from its own process.
  # Writes here must therefore touch ONLY the set_position/set_velocity
  # columns — a read-whole-row-then-insert could interleave with a report
  # update and clobber a fresh angle (or let the controller resurrect a stale
  # target). :ets.update_element/3 is atomic per row.
  defp clear_set_position(ets, joint) do
    :ets.update_element(ets, joint, [{4, nil}, {5, nil}, {6, nil}])
    :ok
  end

  # Writes only the set_position/set_velocity columns. Returns
  # current_position (may be nil); the read is advisory (BeginMotion's
  # initial-position estimate), so a report frame landing between the lookup
  # and the update is harmless.
  defp write_set_position(ets, joint, set_pos, set_vel, epoch) do
    cur_pos =
      case :ets.lookup(ets, joint) do
        [{^joint, cp, _ct, _sp, _sv, _epoch}] -> cp
        [] -> nil
      end

    :ets.update_element(ets, joint, [{4, set_pos}, {5, set_vel}, {6, epoch}]) ||
      :ets.insert(ets, {joint, nil, nil, set_pos, set_vel, epoch})

    cur_pos
  end

  defp publish_begin_motion(%Command.Position{} = cmd, target, cur_pos, state) do
    initial = cur_pos || target
    travel = abs(target - initial)
    speed = min(max(cmd.velocity || state.max_speed, 0.01), state.max_speed)
    travel_ms = round(travel / speed * 1000)
    expected_arrival = System.monotonic_time(:millisecond) + travel_ms

    actuator_name = List.last(state.bb.path)

    extra = if cmd.command_id, do: [command_id: cmd.command_id], else: []

    case Message.new(
           BeginMotion,
           actuator_name,
           [
             initial_position: initial * 1.0,
             target_position: target * 1.0,
             expected_arrival: expected_arrival,
             command_type: :position
           ] ++ extra
         ) do
      {:ok, msg} ->
        BB.publish(state.bb.robot, [:actuator | state.bb.path], msg)

      {:error, reason} ->
        Logger.warning(
          "[BB.Ufactory.Actuator.Joint] J#{state.joint} failed to build BeginMotion: #{inspect(reason)}"
        )
    end
  end
end
