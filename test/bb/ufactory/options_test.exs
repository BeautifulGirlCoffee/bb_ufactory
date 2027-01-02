# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.OptionsTest do
  use ExUnit.Case, async: false

  import BB.Ufactory.Loopback

  alias BB.Parameter
  alias BB.Ufactory.Protocol

  @moduletag capture_log: true

  test "timers change once, the live controller agrees with BB and unsafe updates roll back" do
    extra =
      quote do
        parameters do
          param :stale, type: :integer, default: 250
          param :hz, type: :integer, default: 100
          param :interval, type: :integer, default: 60_000
          param :host, type: :string, default: "127.0.0.1"
        end
      end

    controller = [
      report_stale_ms: quote(do: param([:stale])),
      loop_hz: quote(do: param([:hz])),
      heartbeat_interval_ms: quote(do: param([:interval])),
      host: quote(do: param([:host]))
    ]

    %{robot: robot} = peer = start_robot(__MODULE__.Timing, [controller: controller], extra)
    BB.subscribe(robot, [:param_rejected])
    pid = BB.Process.whereis(robot, :xarm)
    original = user(pid)
    publish_report(robot, peer.report)
    sample = user(pid).last_report_at
    set(robot, :stale, 125)
    assert eventually(fn -> user(pid).report_stale_ms == 125 end)
    assert :sys.get_state(pid).resolved_opts[:report_stale_ms] == 125
    assert :ets.lookup(user(pid).ets, :feedback_until) == [{:feedback_until, sample + 125}]
    assert {:ok, 125} = Parameter.get(robot, [:stale])

    set(robot, :interval, 30_000)
    assert eventually(fn -> user(pid).heartbeat_interval_ms == 30_000 end)
    refute Process.read_timer(original.heartbeat_ref)
    send(pid, {:timeout, original.heartbeat_ref, :heartbeat})
    set(robot, :hz, 50)
    assert eventually(fn -> user(pid).loop.clock == {:rate, 50.0} end)
    refute Process.read_timer(original.loop.tick_ref)
    assert user(pid).loop.label == :joint_control

    reject(robot, :stale, 0, 125)
    reject(robot, :interval, 4_294_967_296, 30_000)
    reject(robot, :hz, 1001, 50)
    reject(robot, :host, "localhost", "127.0.0.1")
    assert user(pid).cmd_socket == original.cmd_socket
    assert user(pid).report_stale_ms == 125
    assert :timeout = await_frame(peer.cmd, [0x0D, 0x0F], 30)
    arm(robot, peer.cmd)
    reject(robot, :stale, 1_000, 125)
    assert user(pid).report_stale_ms == 125
    assert :ok = disarm_with_ack(robot, peer.listener)
    shutdown_robot(peer)
  end

  test "changing the disarm action replaces the registered safety callback" do
    extra =
      quote do
        parameters do
          param :action, type: :atom, default: :stop
        end
      end

    controller = [disarm_action: quote(do: param([:action]))]
    %{robot: robot} = peer = start_robot(__MODULE__.Action, [controller: controller], extra)
    pid = BB.Process.whereis(robot, :xarm)
    set(robot, :action, :hold)
    assert eventually(fn -> user(pid).disarm_action == :hold end)
    arm(robot, peer.cmd)
    task = Task.async(fn -> BB.Safety.disarm(robot) end)
    {:ok, socket} = :gen_tcp.accept(peer.listener, 1_000)
    frame = Protocol.cmd_enable(0, false)
    assert {:ok, ^frame} = :gen_tcp.recv(socket, byte_size(frame), 1_000)
    :ok = :gen_tcp.send(socket, Protocol.build_frame(0, 0x0B, <<0>>))
    assert :ok = Task.await(task)
    shutdown_robot(peer, :hold)
  end

  test "accessory speeds survive a controller restart and motion defaults reach the wire" do
    extra =
      quote do
        parameters do
          param :grip, type: :integer, default: 500
          param :rail, type: :integer, default: 200
          param :cart, type: :float, default: 100.0
        end
      end

    opts = [
      gripper: [speed: quote(do: param([:grip]))],
      linear_track: [speed: quote(do: param([:rail]))],
      cartesian: [speed: quote(do: param([:cart]))]
    ]

    %{robot: robot} = peer = start_robot(__MODULE__.Speeds, opts, extra)
    BB.subscribe(robot, [:param_rejected])

    for {key, actuator, speed} <- [
          {:grip, :gripper, 800},
          {:rail, :track, 175},
          {:cart, :cartesian, 42.0}
        ] do
      set(robot, key, speed)
      assert eventually(fn -> user(BB.Process.whereis(robot, actuator)).speed == speed end)
    end

    reject(robot, :grip, 70_000, 800)
    assert :ok = GenServer.stop(BB.Process.whereis(robot, :xarm))
    {:ok, cmd} = :gen_tcp.accept(peer.listener, 1_000)
    {:ok, report} = :gen_tcp.accept(peer.reports, 1_000)
    arm(robot, cmd)
    payloads = for _ <- 1..3, do: await_frame(cmd, [0x7C])
    <<_::56, speed::binary>> = Protocol.cmd_gripper_speed(0, 800)
    assert {0x7C, speed} in payloads
    reject(robot, :grip, 900, 800)
    publish_report(robot, report)

    pose = [x: 100, y: 0, z: 20, roll: 0, pitch: 0, yaw: 0]
    assert {:ok, :accepted} = BB.Ufactory.move_cartesian(robot, :cartesian, pose)
    assert {0x15, <<_::binary-24, 42.0::float-little-32, _::binary>>} = await_frame(cmd, [0x15])
    task = Task.async(fn -> BB.Actuator.set_position(robot, :track, 100.0) end)
    assert {0x7C, <<_, _, 3, _::binary>>} = await_frame(cmd, [0x7C])
    {_, <<_::56, track_speed::binary>>} = Protocol.cmd_linear_track_move(0, 100.0, 175)
    assert {0x7C, ^track_speed} = await_frame(cmd, [0x7C])
    assert {0x7C, _} = await_frame(cmd, [0x7C])
    assert :ok = Task.await(task)

    shutdown_with_accessories(peer, cmd)
  end

  test "fixed hardware bindings and firmware writes require a restart" do
    for module <- [
          BB.Ufactory.Actuator.Joint,
          BB.Ufactory.Sensor.CartesianPose,
          BB.Ufactory.Sensor.JointState,
          BB.Ufactory.Sensor.Collision,
          BB.Ufactory.Sensor.ForceTorque
        ] do
      assert {:error, :restart_required} = module.handle_options([controller: :other], %{})
    end
  end

  defp user(pid), do: :sys.get_state(pid).user_state
  defp set(robot, key, value), do: assert(:ok = Parameter.set(robot, [key], value))

  defp reject(robot, key, value, retained) do
    set(robot, key, value)

    assert_receive {:bb, [:param_rejected, ^key], %{payload: %Parameter.Rejected{value: ^value}}},
                   1_000

    assert eventually(fn -> Parameter.get(robot, [key]) == {:ok, retained} end)
  end
end
