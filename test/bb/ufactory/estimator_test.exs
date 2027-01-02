# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.EstimatorTest do
  use ExUnit.Case, async: true

  import BB.Unit

  alias BB.Message
  alias BB.Message.Geometry
  alias BB.Message.Sensor.JointState
  alias BB.Ufactory
  alias BB.Ufactory.Estimator.{Contact, FilteredWrench, Velocity}
  alias BB.Ufactory.Message.{CartesianPose, Wrench}

  defp pose(ms, x, yaw) do
    Message.new!(CartesianPose, :xarm, [x: x, y: 0.0, z: 0.0, roll: 0.0, pitch: 0.0, yaw: yaw],
      monotonic_time: ms * 1_000_000
    )
  end

  defp wrench(ms, fx, ty) do
    Message.new!(Wrench, :xarm, [fx: fx, fy: 0.0, fz: 0.0, tx: 0.0, ty: ty, tz: 0.0],
      monotonic_time: ms * 1_000_000
    )
  end

  test "base-frame velocity crosses the yaw wrap by the shortest rotation" do
    assert {:ok, state} = Velocity.init([])
    assert {:noreply, state} = Velocity.handle_input(pose(1, 100.0, :math.pi() - 0.01), state)
    msg = pose(21, 102.0, -:math.pi() + 0.01)
    assert {:reply, [out: out], _} = Velocity.handle_input(msg, state)
    assert %Geometry.Twist{linear: linear, angular: angular} = out.payload
    assert %{out | payload: msg.payload} == msg
    assert_in_delta linear.x, 0.1, 1.0e-9
    assert_in_delta angular.z, 1.0, 1.0e-9
    assert_in_delta angular.x, 0.0, 1.0e-9
  end

  test "velocity resets on long gaps, ignores old input and never divides by a logical tick" do
    assert {:ok, state} = Velocity.init(max_gap_ms: 30)
    assert {:noreply, state} = Velocity.handle_input(pose(10, 100.0, 0.0), state)
    assert {:noreply, ^state} = Velocity.handle_input(pose(5, -200.0, 0.0), state)
    same_chunk = %{pose(10, 120.0, 0.0) | monotonic_time: 10_000_001}
    assert {:noreply, state} = Velocity.handle_input(same_chunk, state)
    assert {:reply, [out: out], state} = Velocity.handle_input(pose(30, 122.0, 0.0), state)
    assert_in_delta out.payload.linear.x, 0.1, 1.0e-6
    assert {:noreply, state} = Velocity.handle_input(pose(65, 500.0, 0.0), state)
    assert {:noreply, ^state} = Velocity.handle_input(:other, state)
    assert {:ok, %{previous: nil}} = Velocity.handle_options([max_gap_ms: 15], state)
    assert Velocity.max_rate(max_rate: ~u(50 hertz)) == ~u(50 hertz)
  end

  test "joint source accepts the original envelope only on its controller topic" do
    source = [:sensor, :xarm]
    msg = JointState.new!(:xarm, names: [:j1], positions: [0.0])
    assert {:input, ^msg} = Ufactory.Sensor.JointState.input_event(source, {:bb, source, msg})
    refute Ufactory.Sensor.JointState.input_event(source, {:bb, [:sensor, :other], msg})
    refute Ufactory.Sensor.JointState.input_event(source, {:bb, source, pose(10, 0.0, 0.0)})
  end

  test "joint estimates require matching names and a full set of numeric positions" do
    {:ok, state} = Velocity.init([])
    msg = JointState.new!(:xarm, names: [:j1], positions: [0.0])
    assert {:noreply, state} = Velocity.handle_input(msg, state)
    msg2 = %{msg | monotonic_time: msg.monotonic_time + 20_000_000}
    assert {:noreply, ^state} = Velocity.handle_input(put_in(msg2.payload.positions, []), state)

    assert {:noreply, ^state} =
             Velocity.handle_input(put_in(msg2.payload.positions, [nil]), state)

    assert {:noreply, _} = Velocity.handle_input(put_in(msg2.payload.names, [:j2]), state)

    assert {:reply, [out: out], _} =
             Velocity.handle_input(put_in(msg2.payload.positions, [0.02]), state)

    assert %JointState{names: [:j1], positions: [], velocities: [1.0], efforts: []} = out.payload
  end

  test "filter uses elapsed sample time, resets after a gap and preserves the input frame" do
    {:ok, state} = FilteredWrench.init(time_constant_ms: 10, max_gap_ms: 50)
    assert {:reply, [out: first], state} = FilteredWrench.handle_input(wrench(0, 0.0, 2.0), state)
    assert %Geometry.Wrench{torque: %{y: 2.0}} = first.payload
    msg = wrench(10, 1.0, 0.0)
    assert {:reply, [out: out], state} = FilteredWrench.handle_input(msg, state)
    assert_in_delta out.payload.force.x, 1 - :math.exp(-1), 1.0e-12
    assert_in_delta out.payload.torque.y, 2 * :math.exp(-1), 1.0e-12
    assert %{out | payload: msg.payload} == msg
    assert {:noreply, ^state} = FilteredWrench.handle_input(msg, state)
    assert {:noreply, ^state} = FilteredWrench.handle_input(:other, state)
    assert {:reply, [out: reset], _} = FilteredWrench.handle_input(wrench(100, 4.0, 0.0), state)
    assert reset.payload.force.x == 4.0
    assert {:ok, %{previous: nil}} = FilteredWrench.handle_options([], state)
    assert FilteredWrench.max_rate([]) == nil
  end

  test "contact telemetry distinguishes an inactive estimate from a missing status" do
    attrs = [force_n: 0.0, torque_nm: 0.0]

    assert {:error, _} = Ufactory.Message.Contact.new(:xarm, attrs)
    assert {:ok, message} = Ufactory.Message.Contact.new(:xarm, [active?: false] ++ attrs)

    assert message.payload == %Ufactory.Message.Contact{
             active?: false,
             force_n: 0.0,
             torque_nm: 0.0
           }
  end

  test "contact uses magnitudes, torque and hysteresis with no implicit limit" do
    assert {:error, :missing_threshold} = Contact.init([])
    assert {:error, :invalid_threshold} = Contact.init(force_threshold_n: -2)
    assert {:error, :invalid_threshold} = Contact.init(torque_threshold_nm: 0)

    assert {:error, :invalid_release_ratio} =
             Contact.init(force_threshold_n: 4, release_ratio: 1.1)

    {:ok, state} = Contact.init(force_threshold_n: 5, torque_threshold_nm: 2, release_ratio: 0.8)
    msg = put_in(wrench(10, -3.0, 0.0).payload.fy, 4.0)
    assert {:reply, [out: out], state} = Contact.handle_input(msg, state)
    assert %Ufactory.Message.Contact{force_n: 5.0, torque_nm: +0.0, active?: true} = out.payload
    assert {:noreply, ^state} = Contact.handle_input(wrench(5, 0.0, 0.0), state)
    assert {:noreply, ^state} = Contact.handle_input(:other, state)

    assert {:reply, [out: %{payload: %{active?: true}}], state} =
             Contact.handle_input(wrench(20, 4.1, 0.0), state)

    assert {:reply, [out: %{payload: %{active?: false}}], state} =
             Contact.handle_input(wrench(30, 3.9, 1.0), state)

    torque = Ufactory.to_geometry(wrench(40, 0.0, -2.0))
    assert {:reply, [out: %{payload: %{active?: true}}], _} = Contact.handle_input(torque, state)
  end
end
