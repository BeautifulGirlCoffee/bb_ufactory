# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.SafetyTest do
  use ExUnit.Case, async: false

  import BB.Ufactory.Loopback

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.Protocol.Ufactory.HardwareFault
  alias BB.Robot.Runtime
  alias BB.Safety
  alias BB.Ufactory.Protocol

  @moduletag capture_log: true

  test "ordinary commands, cancellation and declared disarm use distinct safety edges" do
    extra =
      quote do
        commands do
          command :arm do
            handler BB.Command.Arm
            allowed_states [:disarmed]
          end

          command :work do
            handler BB.Test.AsyncCommand
            allowed_states [:idle]
          end

          command :disarm do
            handler BB.Command.Disarm
            allowed_states [:idle]
          end
        end
      end

    %{robot: robot, cmd: cmd} = peer = start_robot(__MODULE__.Commands, [], extra)
    arm(robot, cmd)
    {:ok, epoch} = Safety.epoch(robot)
    publish_report(robot, peer.report)

    {:ok, work} = Runtime.execute(robot, :work, %{})
    assert {:ok, :completed} = BB.Command.await(work)
    {:ok, running} = Runtime.execute(robot, :work, %{notify: self()})
    assert_receive {:executing, ^running}
    BB.Command.cancel(running)
    assert eventually(fn -> Runtime.state(robot) == :idle end)

    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.3)
    assert {0x17, _} = await_frame(cmd, [0x17, 0x0C, 0x0B])
    assert Safety.epoch(robot) == {:ok, epoch}
    {:ok, running} = Runtime.execute(robot, :work, %{notify: self()})
    assert_receive {:executing, ^running}
    assert :ok = disarm_with_ack(robot, peer.listener)
    refute Process.alive?(running)
    assert Safety.state(robot) == :disarmed
    assert {0x0C, <<4>>} = await_frame(cmd, [0x0C])
    assert {0x0C, <<4>>} = await_frame(cmd, [0x0C])
    assert :timeout = await_frame(cmd, [0x17, 0x0C, 0x0B], 50)
    shutdown_robot(peer)
  end

  test "a custom pre-disarm state permits motion until a failed disarm latches error" do
    extra =
      quote do
        states do
          pre_disarm_state :parking
        end

        commands do
          command :park do
            handler BB.Test.AsyncCommand
            allowed_states [:idle]
            disarm true
          end
        end
      end

    %{robot: robot, cmd: cmd} = peer = start_robot(__MODULE__.Parking, [], extra)
    arm(robot, cmd)
    publish_report(robot, peer.report)
    {:ok, parking} = Runtime.execute(robot, :park, %{notify: self()})
    assert_receive {:executing, ^parking}
    assert Runtime.state(robot) == :parking
    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.125)
    assert {0x17, _} = await_frame(cmd, [0x17, 0x0C])
    # The command claims success without actually disarming.
    send(parking, :complete)
    acknowledge_stop(peer.listener)
    assert Safety.state(robot) == :error
    assert {0x0C, <<4>>} = await_frame(cmd, [0x0C])
    assert :timeout = await_frame(cmd, [0x17, 0x0C], 50)
    shutdown_robot(peer)
  end

  test "a delayed controller never replays an earlier enable across a complete disarm" do
    %{robot: robot, cmd: cmd} = peer = start_robot(__MODULE__.Delayed)
    controller = BB.Process.whereis(robot, :xarm)
    :ok = :sys.suspend(controller)
    assert :ok = Safety.arm(robot)
    assert :ok = disarm_with_ack(robot, peer.listener)
    assert :ok = Safety.arm(robot)
    assert :ok = :sys.resume(controller)

    assert {0x0C, <<4>>} = await_frame(cmd, [0x0B, 0x0C])
    assert {0x0C, <<4>>} = await_frame(cmd, [0x0B, 0x0C])
    assert {0x0B, <<8, 1>>} = await_frame(cmd, [0x0B, 0x0C])
    assert {0x0C, <<0>>} = await_frame(cmd, [0x0B, 0x0C])
    assert :timeout = await_frame(cmd, [0x0B, 0x0C], 30)
    assert :ok = disarm_with_ack(robot, peer.listener)
    shutdown_robot(peer)
  end

  test "readiness waits for current feedback and cannot cross an arm session" do
    %{robot: robot} = peer = start_robot(__MODULE__.Readiness)
    assert {:error, :not_armed} = BB.Ufactory.await_ready(robot)
    arm(robot, peer.cmd)
    assert {:error, :timeout} = BB.Ufactory.await_ready(robot, :xarm, 5)
    waiting = Task.async(fn -> BB.Ufactory.await_ready(robot) end)

    assert eventually(fn ->
             match?(
               {:current_function, {Process, :sleep, 1}},
               Process.info(waiting.pid, :current_function)
             )
           end)

    assert :ok = disarm_with_ack(robot, peer.listener)
    arm(robot, peer.cmd)
    publish_report(robot, peer.report)
    assert {:error, :arming_ended} = Task.await(waiting)
    assert :ok = BB.Ufactory.await_ready(robot, :xarm, 0)
    shutdown_robot(peer)
  end

  test "driver refusal is correlated on direct delivery before feedback" do
    %{robot: robot} = peer = start_robot(__MODULE__.Refusal)
    arm(robot, peer.cmd)
    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.5)
    id = make_ref()

    assert :ok =
             BB.Actuator.hold(robot, :j1_motor,
               delivery: :direct,
               reply_on_reject?: true,
               command_id: id
             )

    assert_receive {:bb, :command_rejected, :j1_motor, ^id,
                    %CommandFailed{operation: :hold, reason: :position_unknown}},
                   1_000

    publish_report(robot, peer.report)
    assert :timeout = await_frame(peer.cmd, [0x17], 40)
    assert :ok = disarm_with_ack(robot, peer.listener)
    shutdown_robot(peer)
  end

  test "a collision latches one epoch and rechecks a persistent fault after recovery" do
    %{robot: robot} = peer = start_robot(__MODULE__.Collision)
    BB.subscribe(robot, [:safety, :error])

    for _ <- 1..2 do
      arm(robot, peer.cmd)
      poll(peer, 31)

      assert_receive {:bb, [:safety, :error],
                      %{payload: %{path: [:xarm], error: %HardwareFault{error_code: 31}}}},
                     1_000

      acknowledge_stop(peer.listener)
      assert {0x0C, <<4>>} = await_frame(peer.cmd, [0x0C])
      assert Safety.state(robot) == :error
      assert {:error, :in_error} = Safety.arm(robot)
      # Simulates operator verification on this loopback peer.
      assert :ok = Safety.force_disarm(robot)
    end

    shutdown_robot(peer)
  end

  test "report-only faults and ignored codes leave the epoch intact" do
    %{robot: robot} =
      peer =
      start_robot(__MODULE__.Policy,
        controller: [hardware_fault_action: :report, ignore_error_codes: [11]]
      )

    BB.subscribe(robot, [:safety, :error])
    arm(robot, peer.cmd)
    {:ok, epoch} = Safety.epoch(robot)
    for code <- [11, 31, 31, 0, 31], do: poll(peer, code)

    for _ <- 1..2 do
      assert_receive {:bb, [:safety, :error],
                      %{payload: %{error: %HardwareFault{error_code: 31}}}},
                     1_000
    end

    refute_receive {:bb, [:safety, :error], _}, 30
    assert {:ok, ^epoch} = Safety.epoch(robot)
    assert :ok = disarm_with_ack(robot, peer.listener)
    shutdown_robot(peer)
  end

  for failure <- [:killed, :command_closed, :stale] do
    @failure failure
    test "#{failure} latches the hardware session without enabling the replacement" do
      peer =
        start_robot(Module.concat(__MODULE__, @failure),
          controller: [report_stale_ms: 500, feedback_loss_fatal_ms: 100]
        )

      arm(peer.robot, peer.cmd)
      {:ok, epoch} = Safety.epoch(peer.robot)
      old = BB.Process.whereis(peer.robot, :xarm)
      fail_session(@failure, peer, old)

      # The fresh disarm and supervisor reconnect can arrive in either order.
      {:ok, a} = :gen_tcp.accept(peer.listener, 2_000)
      {:ok, b} = :gen_tcp.accept(peer.listener, 2_000)
      {:ok, report} = :gen_tcp.accept(peer.reports, 2_000)
      replacement = confirm_one_stop(peer.robot, a, b)
      assert Safety.state(peer.robot) == :error
      assert {:error, :in_error} = Safety.arm(peer.robot)

      assert {:error, %BB.Error.State.NotArmed{}} =
               BB.Actuator.set_position(peer.robot, :j1_motor, 0.5)

      assert BB.Process.whereis(peer.robot, :xarm) != old
      assert :timeout = await_frame(replacement, [0x0B, 0x17], 50)

      assert :ok = Safety.force_disarm(peer.robot)
      arm(peer.robot, replacement)
      assert {:error, :arming_ended} = Safety.Controller.transition_to_error(peer.robot, epoch)
      publish_report(peer.robot, report)
      assert :timeout = await_frame(replacement, [0x17], 30)
      publish_report(peer.robot, report)
      assert :ok = BB.Actuator.set_position(peer.robot, :j1_motor, 0.125)
      assert {0x17, <<0.125::float-little-32, _::binary>>} = await_frame(replacement, [0x17])
      assert :ok = disarm_with_ack(peer.robot, peer.listener)
      shutdown_robot(peer)
    end
  end

  test "abrupt safety process loss still attempts a stop and both accessory disables on shutdown" do
    %{robot: robot, cmd: cmd} =
      peer = start_robot(__MODULE__.SafetyLost, gripper: true, linear_track: true)

    arm(robot, cmd)
    for _ <- 1..3, do: assert({0x7C, _} = await_frame(cmd, [0x7C]))
    old = BB.Process.whereis(robot, Safety.Controller)
    Process.exit(old, :kill)

    # No BB safety callback survives :kill. The driver has one last
    # chance on its original command socket before the supervisor restarts it.
    assert {0x0C, <<4>>} = await_frame(cmd, [0x0C])

    for frame <- [
          Protocol.cmd_gripper_enable(0, false),
          Protocol.cmd_linear_track_enable(0, false)
        ] do
      assert {0x7C, wire_payload(frame)} == await_frame(cmd, [0x7C])
    end

    {:ok, replacement} = :gen_tcp.accept(peer.listener, 2_000)
    {:ok, _} = :gen_tcp.accept(peer.reports, 2_000)
    assert BB.Process.whereis(robot, Safety.Controller) != old
    assert Safety.state(robot) == :disarmed
    assert :timeout = await_frame(replacement, [0x0B, 0x17, 0x7C], 50)
    shutdown_with_accessories(peer, replacement)
  end

  test "shutdown while armed confirms the independent stop" do
    peer = start_robot(__MODULE__.Shutdown)
    arm(peer.robot, peer.cmd)
    shutdown_robot(peer)
    assert :error = Safety.epoch(peer.robot)
  end

  defp fail_session(:killed, _, old), do: Process.exit(old, :kill)
  defp fail_session(:command_closed, peer, _), do: :gen_tcp.close(peer.cmd)

  defp fail_session(:stale, peer, _) do
    publish_report(peer.robot, peer.report)
    assert :ok = BB.Actuator.set_position(peer.robot, :j1_motor, 0.5)
    assert {0x17, _} = await_frame(peer.cmd, [0x17])
    :gen_tcp.close(peer.report)
  end

  defp confirm_one_stop(robot, a, b) do
    # A replacement subscribed before the latch may ALSO send stop on its
    # own socket. Only the independent callback waits for acknowledgement.
    cmd = :sys.get_state(BB.Process.whereis(robot, :xarm)).user_state.cmd_socket
    {replacement, socket} = if :inet.peername(a) == :inet.sockname(cmd), do: {a, b}, else: {b, a}
    assert {0x0C, <<4>>} = await_frame(socket, [0x0C])
    :ok = :gen_tcp.send(socket, <<0::16, 2::16, 2::16, 0x0C, 0>>)
    :gen_tcp.close(socket)
    replacement
  end
end
