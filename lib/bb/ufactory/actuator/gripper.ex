# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.Gripper do
  @moduledoc """
  Gripper G2 position actuator for xArm arms.

  Controls the UFactory Gripper G2 via the xArm RS485 RTU proxy (register
  0x7C). Position is expressed in **pulse units** (0–850, where 850 is
  fully open) by default. Supply a calibrated `meters_per_pulse` for
  position commands in metres. In calibrated mode, motor profile bounds
  further restrict the position and speed to representable pulse values.
  The configured speed is always in pulses per second.

  ## Lifecycle

  The gripper is **not** enabled during `init/1`. Instead, the actuator
  registers its `cmd_gripper_enable(true)` and `cmd_gripper_speed` frames
  with the controller, which sends them at the end of its own arm sequence
  on every `:armed` transition. This guarantees no RS485 command reaches the
  bus before the arm controller is fully initialized (mode 0, state 0) —
  ordering a separate state-machine subscription could not provide, since
  pubsub dispatch order across subscribers is unspecified.

  ## Command Interface

  Receives standard `%BB.Message.Actuator.Command.Position{}` commands, where
  `position` is the target in the configured units. Commands are rounded
  to the nearest allowed pulse. All transports converge on
  `c:BB.Actuator.handle_command/2`; only `Command.Position` is declared, so
  the framework refuses other payload types before the driver sees them. A
  synchronous caller (`BB.Actuator.set_position/4`) receives `{:error, reason}`
  when the controller cannot deliver the frame.

  ## Disarm

  On disarm, the actuator sends `cmd_gripper_enable(false)` through the
  controller. If that transport fails, it uses an independent connection
  to the endpoint saved at registration. A device refusal is final.
  """

  use BB.Actuator,
    options_schema: [
      controller: [
        type: :atom,
        required: true,
        doc: "Name of the xArm controller in the robot's registry"
      ],
      meters_per_pulse: [
        type: {:or, [{:in, [nil]}, :float]},
        default: nil,
        doc: "Calibrated positive scale for metre-based position commands. Omit for pulse units."
      ],
      speed: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [65_535]},
        default: 1500,
        doc: "Gripper speed in pulse units per second (default: 1500)"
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
    speed = Keyword.get(opts, :speed, 1500)

    meters_per_pulse = Keyword.get(opts, :meters_per_pulse)

    state = %{
      bb: bb,
      options: Map.new(opts),
      controller: controller,
      speed: speed,
      meters_per_pulse: meters_per_pulse,
      last_commanded: nil
    }

    with :ok <- validate_scale(meters_per_pulse),
         {:ok, state} <- Accessory.limit_motion(state, meters_per_pulse, 850, 1) do
      Accessory.register_disarm(__MODULE__, opts)
      register_arm_frames(bb.robot, controller, state.speed)
      {:ok, state}
    else
      {:error, reason} ->
        {:stop, CommandFailed.exception(operation: :gripper_configuration, reason: reason)}
    end
  end

  defp validate_scale(nil), do: :ok

  defp validate_scale(scale) do
    if Options.rate?(scale), do: :ok, else: {:error, :invalid_scale}
  end

  @impl BB.Actuator
  def handle_options(opts, state) do
    with {:ok, next} <- Options.change(opts, state, [:speed]),
         {:ok, next} <- Accessory.limit_motion(next, next.meters_per_pulse, 850, 1),
         :ok <-
           Accessory.replace(state.bb.robot, state.controller, :gripper, arm_frames(next.speed)) do
      {:ok, next}
    end
  end

  defp arm_frames(speed),
    do: [Protocol.cmd_gripper_enable(0, true), Protocol.cmd_gripper_speed(0, speed)]

  # ── disarm/1 — disable gripper via controller ───────────────────────────────

  @impl BB.Actuator
  def disarm(opts) do
    Accessory.disable(opts, Protocol.cmd_gripper_enable(0, false))
  end

  # ── Accepted command payloads ────────────────────────────────────────────────

  # There is no genuine gripper stop or hold on the RS485 proxy (no position
  # read-back is implemented), so only Position is declared; the framework
  # refuses everything else before the driver sees it.
  @impl BB.Actuator
  def command_payloads(_opts), do: [Command.Position]

  # ── handle_command/2 — all transports converge here ─────────────────────────

  @impl BB.Actuator
  def handle_command(%Message{payload: %Command.Position{}} = message, state) do
    case apply_gripper_position(message, state) do
      {:ok, new_state} -> {:noreply, new_state}
      {:error, reason} -> {:reply, CommandFailed.reply(:gripper_move, reason), state}
    end
  end

  def handle_command(%Message{payload: payload}, state) do
    {:reply, {:error, {:unsupported_command, payload.__struct__}}, state}
  end

  # ── Private helpers ──────────────────────────────────────────────────────────

  # Registers the enable + speed frames with the controller, which sends them
  # at the end of its arm sequence (or immediately if already armed).
  defp register_arm_frames(robot, controller, speed) do
    frames = arm_frames(speed)

    case Accessory.register(robot, controller, :gripper, frames) do
      :ok ->
        :ok

      {:error, reason} ->
        Logger.warning(
          "[BB.Ufactory.Actuator.Gripper] arm-frame registration failed: #{inspect(reason)}"
        )
    end
  end

  defp apply_gripper_position(message, state) do
    scale = state.meters_per_pulse || 1.0
    {lower, upper} = state[:limits] || {0, 850}
    pos_int = round(min(max(message.payload.position, lower * scale), upper * scale) / scale)

    frame = Protocol.cmd_gripper_position(0, pos_int)

    case CommandSocket.call(
           state.bb.robot,
           state.controller,
           {:send_motion, message.arm_epoch, frame}
         ) do
      :ok ->
        publish_begin_motion(pos_int, message.payload.command_id, state)
        {:ok, %{state | last_commanded: pos_int}}

      {:error, reason} = error ->
        Logger.warning(
          "[BB.Ufactory.Actuator.Gripper] gripper_position(#{pos_int}) failed: #{inspect(reason)}"
        )

        error
    end
  end

  defp publish_begin_motion(pos_int, command_id, state) do
    # The last commanded target is the initial-position estimate; before the
    # first command the jaw position is unknown, so fall back to the old
    # worst-case-from-0 travel estimate rather than claiming zero travel.
    initial = state.last_commanded || 0
    travel_ms = round(abs(pos_int - initial) / max(state.speed, 1) * 1000)
    expected_arrival = System.monotonic_time(:millisecond) + travel_ms

    scale = state.meters_per_pulse || 1.0

    fields = [
      initial_position: initial * scale,
      target_position: pos_int * scale,
      expected_arrival: expected_arrival,
      command_type: :position
    ]

    fields = if command_id, do: Keyword.put(fields, :command_id, command_id), else: fields

    BB.Actuator.publish_begin_motion(state.bb.robot, state.bb.path, fields)
  end
end
