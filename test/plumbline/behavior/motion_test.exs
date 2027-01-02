# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Contracts.MotionTest do
  use ExUnit.Case, async: true
  use Mimic

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.State.CommandPending
  alias BB.Message
  alias BB.Ufactory
  alias BB.Ufactory.Message.Command.CartesianMove

  @moduletag obligation: "motion"
  @target [x: 0.25, y: -0.125, z: 0.5, roll: 0.125, pitch: -0.5, yaw: 1.0]

  setup :verify_on_exit!

  @tag scenario: "units"
  test "SI conversion leaves the reference, arm epoch and angles intact" do
    id = make_ref()
    attrs = Keyword.merge(@target, speed: 0.125, acceleration: 0.25, command_id: id)
    expect(BB.Safety, :epoch, fn TestRobot -> {:ok, 42} end)

    expect(BB, :call, fn TestRobot,
                         :tool,
                         {:command, %Message{arm_epoch: 42, payload: move}},
                         5_000 ->
      assert move == %CartesianMove{
               x: 250.0,
               y: -125.0,
               z: 500.0,
               roll: 0.125,
               pitch: -0.5,
               yaw: 1.0,
               speed: 125.0,
               acceleration: 250.0,
               command_id: id
             }

      {:ok, :accepted}
    end)

    assert {:ok, :accepted} =
             Ufactory.move_cartesian(TestRobot, :tool, attrs, position_unit: :meter)
  end

  @tag scenario: "overflow"
  test "conversion cannot turn a finite coordinate into an invalid wire value" do
    reject(&BB.call/4)
    reject(&BB.cast/3)
    attrs = Keyword.put(@target, :x, 1.0e37)

    for delivery <- [:call, :direct] do
      assert {:error, %CommandFailed{reason: {:invalid_field, :x}}} =
               Ufactory.move_cartesian(TestRobot, :tool, attrs,
                 position_unit: :meter,
                 delivery: delivery
               )
    end
  end

  @tag scenario: "timeout"
  test "timeout preserves delivery uncertainty and never causes a second send" do
    expect(BB.Safety, :epoch, fn TestRobot -> {:ok, 42} end)
    reject(&BB.cast/3)

    expect(BB, :call, fn TestRobot, :tool, {:command, %Message{}}, 5_000 ->
      exit({:timeout, {GenServer, :call, []}})
    end)

    assert {:error,
            %CommandPending{
              robot: TestRobot,
              actuator: :tool,
              command: CartesianMove,
              timeout_ms: 5_000
            }} =
             Ufactory.move_cartesian(TestRobot, :tool, @target)
  end
end
