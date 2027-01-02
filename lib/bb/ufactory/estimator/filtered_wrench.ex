# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Estimator.FilteredWrench do
  @moduledoc """
  Apply an additional first-order low-pass filter to the firmware's F/T signal.

  Emits a `BB.Message.Geometry.Wrench` in the original sensor frame in N and
  N·m. The filter uses elapsed sample time, including when `max_rate` limits
  delivery. The first reading after a gap seeds the filter directly.
  Filtering delays peaks. Use the original wrench for reactions to fast contact.
  """

  import BB.Unit
  alias BB.Unit.Option

  use BB.Estimator,
    options_schema: [
      time_constant_ms: [type: :pos_integer, default: 50, doc: "Filter time constant in ms"],
      max_gap_ms: [type: :pos_integer, default: 250, doc: "Reset after this gap in ms"],
      max_rate: [
        type: Option.unit_type(compatible: :hertz, min: ~u(1 hertz)),
        doc: "Optional input rate limit, e.g. ~u(50 hertz)"
      ]
    ]

  alias BB.Math.Vec3
  alias BB.Message
  alias BB.Message.Geometry
  alias BB.Ufactory
  alias BB.Ufactory.Message.Wrench

  @impl BB.Estimator
  def init(opts) do
    {:ok,
     %{
       previous: nil,
       tau_ns: Keyword.get(opts, :time_constant_ms, 50) * 1_000_000,
       max_gap_ns: Keyword.get(opts, :max_gap_ms, 250) * 1_000_000
     }}
  end

  @impl BB.Estimator
  def handle_options(opts, _state), do: init(opts)

  @impl BB.Estimator
  def max_rate(opts), do: opts[:max_rate]

  @impl BB.Estimator
  def handle_input(%Message{payload: %Wrench{}} = msg, state) do
    input = Ufactory.to_geometry(msg)
    time = msg.monotonic_time
    source = {msg.node, msg.robot, msg.frame_id}

    case state.previous do
      {^source, then_ns, _} when time <= then_ns ->
        {:noreply, state}

      {^source, then_ns, previous} when time - then_ns <= state.max_gap_ns ->
        weight = 1 - :math.exp((then_ns - time) / state.tau_ns)

        output = %Geometry.Wrench{
          force: blend(previous.force, input.payload.force, weight),
          torque: blend(previous.torque, input.payload.torque, weight)
        }

        emit(%{input | payload: output}, source, state)

      _ ->
        emit(input, source, state)
    end
  end

  def handle_input(_, state), do: {:noreply, state}

  defp emit(msg, source, state) do
    {:reply, [out: msg], %{state | previous: {source, msg.monotonic_time, msg.payload}}}
  end

  defp blend(previous, current, weight) do
    Vec3.add(previous, Vec3.scale(Vec3.subtract(current, previous), weight))
  end
end
