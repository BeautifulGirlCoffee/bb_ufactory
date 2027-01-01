# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ArmSessionTest do
  use ExUnit.Case, async: false

  import BB.Ufactory.Loopback

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Message
  alias BB.Ufactory.Message.Command.CartesianMove
  alias BB.Ufactory.Protocol

  @moduletag capture_log: true

  test "re-arming does not replay cached, legacy, or controller-queued motion" do
    %{listener: listener, report: report, cmd: cmd, robot: robot} =
      peer = start_robot(__MODULE__.Robot)

    arm(robot, cmd)
    {:ok, epoch} = BB.Safety.epoch(robot)
    publish_report(robot, report)

    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.75)
    assert {0x17, <<0.75::float-little-32, _::binary>>} = await_frame(cmd, [0x17])

    controller = BB.Process.whereis(robot, :xarm)
    assert :ok = :sys.suspend(controller)
    assert :timeout = await_frame(cmd, [], 20)

    assert :ok =
             BB.cast(robot, :cartesian, {:move_cartesian, {100.0, 0.0, 100.0, 0.0, 0.0, 0.0}})

    message =
      Message.new!(CartesianMove, :cartesian,
        x: 100.0,
        y: 0.0,
        z: 100.0,
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0
      )

    # Let BB authorize the typed command before disarm. The pending controller
    # call outlives that authorization while the controller is suspended.
    task =
      Task.async(fn ->
        BB.call(robot, :cartesian, {:command, %{message | arm_epoch: epoch}})
      end)

    assert eventually(fn ->
             {:messages, messages} = Process.info(controller, :messages)
             Enum.any?(messages, &match?({:"$gen_call", _, {:send_motion, ^epoch, _}}, &1))
           end)

    assert :ok = disarm_with_ack(robot, listener)
    assert :ok = BB.Safety.arm(robot)
    assert {:ok, next_epoch} = BB.Safety.epoch(robot)
    refute next_epoch == epoch

    assert :ok = :sys.resume(controller)
    assert {:error, %CommandFailed{reason: :inactive_arm_epoch}} = Task.await(task)

    assert {0x0C, <<4>>} = await_frame(cmd, [0x0C, 0x15, 0x17])
    assert {0x0C, <<4>>} = await_frame(cmd, [0x0C, 0x15, 0x17])
    assert {0x0C, <<0>>} = await_frame(cmd, [0x0C, 0x15, 0x17])

    publish_report(robot, report)
    assert :timeout = await_frame(cmd, [0x15, 0x17], 50)

    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.5)
    assert {0x17, <<0.5::float-little-32, _::binary>>} = await_frame(cmd, [0x17])

    disconnect =
      Task.async(fn ->
        {:ok, socket} = :gen_tcp.accept(listener, 1_000)
        assert {0x0C, <<4>>} = await_frame(socket, [0x0C])
        :gen_tcp.close(socket)
      end)

    assert {:error, {:disarm_failed, [{[:xarm], {:returned_error, %CommandFailed{}}}]}} =
             BB.Safety.disarm(robot)

    assert BB.Safety.state(robot) == :error
    assert :ok = Task.await(disconnect)
    shutdown_robot(peer)
  end

  test "Cartesian dispatch retires earlier joint targets in the same arm session" do
    %{listener: listener, report: report, cmd: cmd, robot: robot} =
      peer = start_robot(__MODULE__.Cartesian)

    arm(robot, cmd)
    publish_report(robot, report)
    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.75)
    assert {0x17, <<0.75::float-little-32, _::binary>>} = await_frame(cmd, [0x17])

    message =
      Message.new!(CartesianMove, :cartesian, x: 100, y: 0, z: 100, roll: 0, pitch: 0, yaw: 0)

    {:ok, epoch} = BB.Safety.epoch(robot)

    assert {:ok, :accepted} =
             BB.call(robot, :cartesian, {:command, %{message | arm_epoch: epoch}})

    assert {0x15, _} = await_frame(cmd, [0x15])
    assert :timeout = await_frame(cmd, [0x17], 50)
    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.25)
    assert {0x17, <<0.25::float-little-32, _::binary>>} = await_frame(cmd, [0x17])
    assert :ok = disarm_with_ack(robot, listener)
    shutdown_robot(peer)
  end

  test "surviving accessories re-enable after controller restart and confirm their own disarm" do
    %{listener: listener, robot: robot} =
      peer = start_robot(__MODULE__.Accessories, gripper: true, linear_track: true)

    gripper = BB.Process.whereis(robot, :gripper)
    track = BB.Process.whereis(robot, :track)
    :ok = GenServer.stop(BB.Process.whereis(robot, :xarm))
    {:ok, cmd} = :gen_tcp.accept(listener, 1000)
    arm(robot, cmd)
    assert BB.Process.whereis(robot, :gripper) == gripper
    assert BB.Process.whereis(robot, :track) == track

    setup_frames =
      for _ <- 1..3 do
        {0x7C, payload} = await_frame(cmd, [0x7C])
        payload
      end

    expected = [
      Protocol.cmd_gripper_enable(0, true),
      Protocol.cmd_gripper_speed(0, 1500),
      Protocol.cmd_linear_track_enable(0, true)
    ]

    assert Enum.sort(setup_frames) == Enum.sort(Enum.map(expected, &wire_payload/1))

    replies = Task.async(fn -> acknowledge_disables(cmd, :ok) end)
    assert :ok = disarm_with_ack(robot, listener)
    Task.await(replies)

    arm(robot, cmd)
    for _ <- 1..3, do: assert({0x7C, _} = await_frame(cmd, [0x7C]))
    replies = Task.async(fn -> acknowledge_disables(cmd, :reject_track) end)

    assert {:error, {:disarm_failed, [{path, {:returned_error, %CommandFailed{}}}]}} =
             disarm_with_ack(robot, listener)

    assert List.last(path) == :track
    assert BB.Safety.state(robot) == :error
    Task.await(replies)
    shutdown_with_accessories(peer, cmd)
  end

  test "a stalled controller leaves time for independent accessory disables and drops late writes" do
    extra =
      quote do
        sensors do
          sensor :wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm}
        end
      end

    %{listener: listener, robot: robot, cmd: cmd} =
      peer = start_robot(__MODULE__.Stalled, [gripper: true, linear_track: true], extra)

    <<_::48, enable_ft, _::binary>> = Protocol.cmd_ft_sensor_enable(0, true)
    assert {^enable_ft, _} = await_frame(cmd, [enable_ft])
    arm(robot, cmd)
    for _ <- 1..4, do: assert({_, _} = await_frame(cmd, [0x7C, enable_ft]))

    controller = BB.Process.whereis(robot, :xarm)
    :ok = :sys.suspend(controller)

    try do
      disarm = Task.async(fn -> BB.Safety.disarm(robot) end)
      acknowledge_stop(listener)
      writes = for _ <- 1..2, do: confirm_independent_disable(listener)

      expected = [
        Protocol.cmd_gripper_enable(0, false),
        Protocol.cmd_linear_track_enable(0, false)
      ]

      assert Enum.sort(writes) == Enum.sort(Enum.map(expected, &wire_payload/1))
      assert :ok = Task.await(disarm, 2_000)
    after
      :ok = :sys.resume(controller)
    end

    # The original controller may send safety stops on resume, but its
    # expired accessory calls must not disable hardware in the next epoch.
    :sys.get_state(controller)
    assert :timeout = await_frame(cmd, [0x7C, enable_ft], 50)
    shutdown_with_accessories(peer, cmd)
  end

  defp confirm_independent_disable(listener) do
    {:ok, socket} = :gen_tcp.accept(listener, 2_000)
    assert {0x7C, payload} = await_frame(socket, [0x7C])
    echo = binary_part(payload, 0, 7)
    :ok = :gen_tcp.send(socket, Protocol.build_frame(0, 0x7C, <<0, echo::binary>>))
    :gen_tcp.close(socket)
    payload
  end

  test "report processing and ticks proceed while a heartbeat poll is unanswered" do
    %{listener: listener, report: report, cmd: cmd, robot: robot} =
      peer = start_robot(__MODULE__.Polling)

    arm(robot, cmd)
    controller = BB.Process.whereis(robot, :xarm)
    send(controller, :heartbeat)
    assert {0x0F, _} = await_frame(cmd, [0x0F])
    publish_report(robot, report)
    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.25)
    assert {0x17, _} = await_frame(cmd, [0x17], 200)
    assert map_size(:sys.get_state(controller).user_state.pending) == 1
    assert :ok = disarm_with_ack(robot, listener)
    shutdown_robot(peer)
  end

  test "feedback retains its receive time across a suspended controller" do
    %{report: report, robot: robot} = peer = start_robot(__MODULE__.Feedback)
    controller = BB.Process.whereis(robot, :xarm)
    :ok = :sys.suspend(controller)
    :ok = :gen_tcp.send(report, <<87::32, 0::664>>)

    assert eventually(fn ->
             {:messages, messages} = Process.info(controller, :messages)
             Enum.any?(messages, &match?({:report_bytes, _, _, _}, &1))
           end)

    before_resume = System.monotonic_time(:nanosecond)
    :ok = :sys.resume(controller)
    assert_receive {:bb, [:sensor, :xarm], %Message{monotonic_time: received}}, 1000
    assert received <= before_resume

    assert :sys.get_state(controller).user_state.last_report_at ==
             System.convert_time_unit(received, :nanosecond, :millisecond)

    shutdown_robot(peer)
  end
end
