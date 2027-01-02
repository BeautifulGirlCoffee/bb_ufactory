# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Contracts.ArmSessionTest do
  use BB.Ufactory.ControllerCase, async: false

  alias BB.StateMachine.Transition
  alias BB.Ufactory.Controller
  alias BB.Ufactory.Protocol

  @moduletag obligation: "arm_session"

  setup do
    {client, peer} = tcp_pair()
    {:ok, message} = Transition.new(:disarmed, from: :disarmed, to: :armed)
    %{state: make_state(client), peer: peer, event: {:bb, [:state_machine], message}}
  end

  @tag scenario: "revoked"
  test "a queued activation loses authority before its first write", ctx do
    BB.Safety
    |> expect(:epoch, fn TestRobot -> {:ok, 7} end)
    |> expect(:epoch, fn TestRobot -> {:ok, 8} end)

    assert {:noreply, %{pending_arm: token} = waiting} =
             Controller.handle_info(ctx.event, ctx.state)

    assert_receive {:activate_arm, ^token, 7} = activation

    assert {:noreply, %{arm_epoch: nil, pending_arm: nil}} =
             Controller.handle_info(activation, waiting)

    assert [{:arm_epoch, nil}] = :ets.lookup(waiting.ets, :arm_epoch)
    assert {:error, :timeout} = :gen_tcp.recv(ctx.peer, 0, 30)
  end

  @tag scenario: "blocked"
  test "a replacement controller cannot adopt the fenced epoch", ctx do
    expect(BB.Safety, :epoch, fn TestRobot -> {:ok, 7} end)
    state = %{ctx.state | blocked_epoch: 7}
    assert {:noreply, ^state} = Controller.handle_info(ctx.event, state)
    refute_received {:activate_arm, _, _}
    assert {:error, :timeout} = :gen_tcp.recv(ctx.peer, 0, 30)
  end

  @tag scenario: "late_disable"
  test "an unexpired accessory disable cannot cross a re-arm", ctx do
    expect(BB.Safety, :epoch, fn TestRobot -> {:ok, 8} end)
    deadline = System.monotonic_time(:millisecond) + 1_000
    disable = {:send_command, Protocol.cmd_gripper_enable(0, false)}
    state = %{ctx.state | arm_epoch: 8}

    assert {:reply, {:error, :expired_disarm_request}, ^state} =
             Controller.handle_call(
               {:disarm_request, deadline, disable},
               {self(), make_ref()},
               state
             )

    assert {:error, :timeout} = :gen_tcp.recv(ctx.peer, 0, 30)
  end
end
