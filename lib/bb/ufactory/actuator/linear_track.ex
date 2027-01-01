# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.LinearTrack do
  @moduledoc """
  Linear track position actuator for xArm arms.

  Controls the UFactory linear track via the xArm RS485 RTU proxy. The track
  position is expressed in **millimetres** and converted internally to the
  hardware's native int32 encoding (`round(mm * 2000)`). Set
  `position_unit: :meter` to send commands in metres and apply motor
  profile bounds. Stroke and configured speed remain in mm and mm/s.

  Unlike joint positions which are batched at 100 Hz via ETS, linear track
  commands are forwarded immediately to the controller via
  `BB.Process.call/3`.

  ## Lifecycle

  The track motor is **not** enabled during `init/1`. Instead, the actuator
  registers its enable frame with the controller, which sends it at the end
  of its own arm sequence on every `:armed` transition. This guarantees no
  RS485 command reaches the bus before the arm controller is fully
  initialized (mode 0, state 0) — ordering a separate state-machine
  subscription could not provide, since pubsub dispatch order across
  subscribers is unspecified.

  ## Protocol Note

  The linear track uses big-endian int32 encoding for position — the only
  place in the UFactory protocol where position is not little-endian fp32.
  This is handled transparently by `BB.Ufactory.Protocol.cmd_linear_track_move/3`,
  which returns `{pos_frame, spd_frame}`. Both frames are sent sequentially:
  speed first, then position.

  ## Command Interface

  All transports converge on `c:BB.Actuator.handle_command/2`. Accepted
  commands:

  - `Command.Position` — target in the configured units, clamped to
    the usable stroke.
  - `Command.Stop` — reads the track's current position over RS485 and
    re-targets it, braking the carriage in place. Refused when the position
    read fails or lies outside the configured travel limits.

  A synchronous caller (`BB.Actuator.set_position/4`) receives
  `{:error, reason}` when the controller cannot deliver the frames.
  """

  use BB.Actuator,
    options_schema: [
      controller: [
        type: :atom,
        required: true,
        doc: "Name of the xArm controller in the robot's registry"
      ],
      position_unit: [
        type: {:in, [:millimeter, :meter]},
        default: :millimeter,
        doc: "Position command and feedback units. Use :meter for BB.Motion on a prismatic joint."
      ],
      speed: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [9829]},
        default: 200,
        doc: "Linear track speed in mm/s (default: 200)"
      ],
      stroke_mm: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [1_073_741]},
        default: 700,
        doc:
          "Track stroke length in millimetres; position commands are clamped to " <>
            "[0, stroke_mm]. UFactory tracks ship in 700 mm and 1000 mm variants " <>
            "(default: 700)"
      ]
    ]

  require Logger

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Message
  alias BB.Message.Actuator.Command
  alias BB.Ufactory.Accessory
  alias BB.Ufactory.CommandSocket
  alias BB.Ufactory.Options
  alias BB.Ufactory.Protocol

  # ── init/1 ──────────────────────────────────────────────────────────────────

  @impl BB.Actuator
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    controller = Keyword.fetch!(opts, :controller)
    speed = Keyword.get(opts, :speed, 200)
    stroke_mm = Keyword.get(opts, :stroke_mm, 700)
    mm_per_unit = if Keyword.get(opts, :position_unit) == :meter, do: 1000.0, else: 1.0

    state = %{
      bb: bb,
      options: Map.new(opts),
      controller: controller,
      speed: speed,
      stroke_mm: stroke_mm,
      mm_per_unit: mm_per_unit
    }

    case apply_limits(state) do
      {:ok, state} ->
        Accessory.register_disarm(__MODULE__, opts)
        register_arm_frames(bb.robot, controller)
        {:ok, state}

      {:error, reason} ->
        {:stop, CommandFailed.exception(operation: :linear_track_configuration, reason: reason)}
    end
  end

  @impl BB.Actuator
  def handle_options(opts, state) do
    with {:ok, next} <- Options.change(opts, state, [:speed, :stroke_mm]) do
      apply_limits(next)
    end
  end

  defp apply_limits(state) do
    scale = if state.mm_per_unit == 1000.0, do: 0.001
    Accessory.limit_motion(state, scale, state.stroke_mm, 2_000)
  end

  # ── disarm/1 — disable track motor when arm disarms ──────────────────────────

  @impl BB.Actuator
  def disarm(opts) do
    Accessory.disable(opts, Protocol.cmd_linear_track_enable(0, false))
  end

  # ── Accepted command payloads ────────────────────────────────────────────────

  @impl BB.Actuator
  def command_payloads(_opts), do: [Command.Position, Command.Stop]

  # ── handle_command/2 — all transports converge here ─────────────────────────

  @impl BB.Actuator
  def handle_command(%Message{payload: %Command.Position{position: position}} = message, state) do
    initial =
      case read_track_position(state.bb.robot, state.controller) do
        {:ok, pos} -> pos
        :error -> nil
      end

    # Clamp before multiplying so even an extreme metre value cannot overflow.
    {lower, upper} = limits(state)
    bounded = min(max(position, lower / state.mm_per_unit), upper / state.mm_per_unit)

    case apply_track_position(bounded * state.mm_per_unit, initial, message, state) do
      :ok -> {:noreply, state}
      {:error, reason} -> {:reply, CommandFailed.reply(:linear_track_move, reason), state}
    end
  end

  # Braking the carriage means re-targeting its current position — the servo
  # tracks the most recent target, so the write preempts the move in flight.
  # Refused when the position read fails: commanding an assumed position
  # (e.g. 0.0) would MOVE the track rather than stop it. The read doubles as
  # BeginMotion's initial position so a Stop performs exactly one RS485
  # round-trip — braking latency must not pay for a second read.
  def handle_command(%Message{payload: %Command.Stop{}} = message, state) do
    {lower, upper} = limits(state)

    case read_track_position(state.bb.robot, state.controller) do
      {:ok, pos_mm} when pos_mm < lower or pos_mm > upper ->
        # Clamping a brake to a different position would command travel.
        {:reply, CommandFailed.reply(:linear_track_stop, :outside_limits), state}

      {:ok, pos_mm} ->
        case apply_track_position(pos_mm, pos_mm, message, state) do
          :ok -> {:noreply, state}
          {:error, reason} -> {:reply, CommandFailed.reply(:linear_track_stop, reason), state}
        end

      :error ->
        Logger.warning(
          "[BB.Ufactory.Actuator.LinearTrack] Stop refused: position read failed — " <>
            "the carriage may still be moving"
        )

        {:reply, CommandFailed.reply(:linear_track_stop, :position_unknown), state}
    end
  end

  def handle_command(%Message{payload: payload}, state) do
    {:reply, {:error, {:unsupported_command, payload.__struct__}}, state}
  end

  # ── Private helpers ──────────────────────────────────────────────────────────

  defp limits(state), do: state[:limits] || {0.0, state.stroke_mm}

  defp apply_track_position(pos_mm, initial_position, message, state) do
    {pos_frame, spd_frame} = Protocol.cmd_linear_track_move(0, pos_mm, state.speed)

    # Speed must be set before position so the arm uses the new speed for this move.
    with :ok <-
           CommandSocket.call(
             state.bb.robot,
             state.controller,
             {:send_motion, message.arm_epoch, spd_frame}
           ),
         :ok <-
           CommandSocket.call(
             state.bb.robot,
             state.controller,
             {:send_motion, message.arm_epoch, pos_frame}
           ) do
      publish_begin_motion(pos_mm, initial_position, message.payload.command_id, state)
      :ok
    else
      {:error, reason} = error ->
        Logger.warning(
          "[BB.Ufactory.Actuator.LinearTrack] send_command failed: #{inspect(reason)}"
        )

        error
    end
  end

  # Registers the enable frame with the controller, which sends it at the end
  # of its arm sequence (or immediately if already armed).
  defp register_arm_frames(robot, controller) do
    frames = [Protocol.cmd_linear_track_enable(0, true)]

    case Accessory.register(robot, controller, :linear_track, frames) do
      :ok ->
        :ok

      {:error, reason} ->
        Logger.warning(
          "[BB.Ufactory.Actuator.LinearTrack] arm-frame registration failed: #{inspect(reason)}"
        )
    end
  end

  defp read_track_position(robot, controller) do
    frame = Protocol.cmd_linear_track_read_position(0)

    case CommandSocket.call(robot, controller, {:send_and_recv, frame}) do
      {:ok, {_reg, 0x00, params}, _rest} ->
        case Protocol.parse_linear_track_position(params) do
          {:ok, pos_mm} -> {:ok, pos_mm}
          _ -> :error
        end

      _ ->
        :error
    end
  end

  # A failed initial-position read falls back to the target (zero travel
  # estimate) rather than fabricating a 0.0 start the carriage never held.
  defp publish_begin_motion(pos_mm, initial_position, command_id, state) do
    initial_position = initial_position || pos_mm
    travel_distance = abs(pos_mm - initial_position)
    travel_ms = round(travel_distance / max(state.speed, 1) * 1000)
    expected_arrival = System.monotonic_time(:millisecond) + travel_ms

    fields = [
      initial_position: initial_position / state.mm_per_unit,
      target_position: pos_mm / state.mm_per_unit,
      expected_arrival: expected_arrival,
      command_type: :position
    ]

    fields = if command_id, do: Keyword.put(fields, :command_id, command_id), else: fields

    BB.Actuator.publish_begin_motion(state.bb.robot, state.bb.path, fields)
  end
end
