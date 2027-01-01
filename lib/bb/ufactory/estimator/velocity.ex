# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Estimator.Velocity do
  @moduledoc """
  Estimate velocity from successive reports using their monotonic timestamps.

  Under `BB.Ufactory.Sensor.CartesianPose` this emits a `BB.Message.Geometry.Twist`
  in the base frame (m/s and rad/s). The angular component uses the shortest
  rotation between the orientations. Under `BB.Ufactory.Sensor.JointState`
  this emits `BB.Message.Sensor.JointState` with only names and velocities
  (rad/s), allowing BB to update velocity without replaying positions.

  One sample seeds the estimate. Gaps over `max_gap_ms` start a new baseline.
  Out-of-order samples are ignored. Samples less than 1 ms apart, including
  coalesced frames ordered a nanosecond apart, update the baseline without
  producing a derivative. These are host-side estimates subject to TCP jitter.
  Joint differences assume continuous reported angles.
  """

  import BB.Unit
  alias BB.Unit.Option

  use BB.Estimator,
    options_schema: [
      max_gap_ms: [type: :pos_integer, default: 250, doc: "Maximum sample interval in ms"],
      max_rate: [
        type: Option.unit_type(compatible: :hertz, min: ~u(1 hertz)),
        doc: "Optional input rate limit, e.g. ~u(50 hertz)"
      ]
    ]

  alias BB.Math.{Quaternion, Transform, Vec3}
  alias BB.Message
  alias BB.Message.Geometry.Twist
  alias BB.Message.Sensor.JointState
  alias BB.Ufactory
  alias BB.Ufactory.Message.CartesianPose

  @impl BB.Estimator
  def init(opts),
    do: {:ok, %{previous: nil, max_gap_ns: Keyword.get(opts, :max_gap_ms, 250) * 1_000_000}}

  @impl BB.Estimator
  def handle_options(opts, _state), do: init(opts)

  @impl BB.Estimator
  def max_rate(opts), do: opts[:max_rate]

  @impl BB.Estimator
  def handle_input(%Message{payload: %CartesianPose{}} = msg, state) do
    sample(msg, Ufactory.to_geometry(msg).payload.transform, state)
  end

  def handle_input(
        %Message{payload: %JointState{names: names, positions: positions}} = msg,
        state
      )
      when is_list(positions) and positions != [] and length(names) == length(positions) do
    if Enum.all?(positions, &is_number/1),
      do: sample(msg, {names, positions}, state),
      else: {:noreply, state}
  end

  def handle_input(_, state), do: {:noreply, state}

  defp sample(msg, reading, state) do
    time = msg.monotonic_time
    source = {msg.node, msg.robot, msg.frame_id}
    next = %{state | previous: {source, time, reading}}

    case state.previous do
      {^source, then_ns, _} when time <= then_ns ->
        {:noreply, state}

      {^source, then_ns, previous} when (time - then_ns) in 1_000_000..state.max_gap_ns//1 ->
        case velocity(previous, reading, 1.0e9 / (time - then_ns)) do
          nil -> {:noreply, next}
          payload -> {:reply, [out: %{msg | payload: payload}], next}
        end

      _ ->
        {:noreply, next}
    end
  end

  defp velocity({names, before}, {names, current}, rate) do
    velocities = Enum.zip_with(before, current, fn a, b -> (b - a) * rate end)
    %JointState{names: names, velocities: velocities, positions: [], efforts: []}
  end

  defp velocity(%Transform{} = before, %Transform{} = current, rate) do
    displacement =
      Vec3.subtract(Transform.get_translation(current), Transform.get_translation(before))

    delta = Quaternion.multiply(orientation(current), Quaternion.inverse(orientation(before)))
    {axis, angle} = Quaternion.to_axis_angle(delta)
    angle = if angle > :math.pi(), do: angle - 2 * :math.pi(), else: angle
    %Twist{linear: Vec3.scale(displacement, rate), angular: Vec3.scale(axis, angle * rate)}
  end

  defp velocity(_, _, _), do: nil

  defp orientation(pose), do: Quaternion.from_rotation_matrix(Transform.get_rotation_list(pose))
end
