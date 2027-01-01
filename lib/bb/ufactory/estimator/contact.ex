# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Estimator.Contact do
  @moduledoc """
  Estimate contact from `BB.Ufactory.Message.Wrench` or `BB.Message.Geometry.Wrench`.

  Set at least one positive threshold appropriate to the tool, payload and
  task. Either threshold activates contact. An optional `release_ratio`
  provides hysteresis. For example, at 0.8 each monitored magnitude must
  fall below 80% of its threshold to release. This estimator processes
  every delivered reading and emits `BB.Ufactory.Message.Contact`.

  It does not tare the sensor, compensate for gravity, monitor missing
  data or command the arm. Configure BB's `lost_after` and reaction
  controllers separately. Threshold changes require the robot to be disarmed.
  """

  use BB.Estimator,
    options_schema: [
      force_threshold_n: [type: {:or, [:float, :integer]}, doc: "Force threshold in N"],
      torque_threshold_nm: [type: {:or, [:float, :integer]}, doc: "Torque threshold in N·m"],
      release_ratio: [type: :float, default: 1.0, doc: "Release fraction in (0, 1]"]
    ]

  alias BB.Math.Vec3
  alias BB.Message
  alias BB.Message.Geometry
  alias BB.Ufactory
  alias BB.Ufactory.Message.Contact
  alias BB.Ufactory.Message.Wrench

  @impl BB.Estimator
  def init(opts) do
    force = opts[:force_threshold_n]
    torque = opts[:torque_threshold_nm]
    ratio = Keyword.get(opts, :release_ratio, 1.0)

    cond do
      is_nil(force) and is_nil(torque) -> {:error, :missing_threshold}
      not valid_threshold?(force) or not valid_threshold?(torque) -> {:error, :invalid_threshold}
      not (is_number(ratio) and ratio > 0 and ratio <= 1) -> {:error, :invalid_release_ratio}
      true -> {:ok, %{force: force, torque: torque, ratio: ratio, active?: false, last_ns: nil}}
    end
  end

  @impl BB.Estimator
  def handle_options(opts, _state) do
    if BB.Safety.state(opts[:bb].robot) == :disarmed,
      do: init(opts),
      else: {:error, :disarm_required}
  end

  @impl BB.Estimator
  def handle_input(%Message{monotonic_time: time}, %{last_ns: last} = state)
      when is_integer(last) and time <= last, do: {:noreply, state}

  def handle_input(%Message{payload: %Wrench{}} = msg, state),
    do: handle_input(Ufactory.to_geometry(msg), state)

  def handle_input(%Message{payload: %Geometry.Wrench{} = reading} = msg, state) do
    force = Vec3.magnitude(reading.force)
    torque = Vec3.magnitude(reading.torque)
    ratio = if state.active?, do: state.ratio, else: 1.0
    active? = reached?(force, state.force, ratio) or reached?(torque, state.torque, ratio)
    output = %Contact{force_n: force, torque_nm: torque, active?: active?}

    {:reply, [out: %{msg | payload: output}],
     %{state | active?: active?, last_ns: msg.monotonic_time}}
  end

  def handle_input(_, state), do: {:noreply, state}

  defp valid_threshold?(value), do: is_nil(value) or Ufactory.Options.rate?(value)
  defp reached?(_value, nil, _ratio), do: false
  defp reached?(value, threshold, ratio), do: value >= threshold * ratio
end
