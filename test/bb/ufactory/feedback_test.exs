# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.FeedbackTest do
  use ExUnit.Case, async: false

  import BB.Ufactory.Loopback

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.State.ActuatorNotRunning
  alias BB.Math.Transform
  alias BB.Math.Vec3
  alias BB.Message
  alias BB.Message.Geometry
  alias BB.Robot.Runtime
  alias BB.Robot.State
  alias BB.Ufactory
  alias BB.Ufactory.Actuator.Cartesian
  alias BB.Ufactory.Message.CartesianPose
  alias BB.Ufactory.Message.Command.CartesianMove
  alias BB.Ufactory.Message.Wrench
  alias BB.Ufactory.Protocol

  @moduletag capture_log: true
  @pose [x: 0.25, y: -0.1, z: 0.4, roll: 0.5, pitch: 0, yaw: 0]

  test "coalesced reports retain independent history and agree across all streams" do
    %{robot: robot} = peer = start_robot(__MODULE__.History)
    pid = BB.Process.whereis(robot, :xarm)
    socket = :sys.get_state(pid).user_state.report_socket
    received = System.monotonic_time(:nanosecond) - 5_000_000
    wall = System.system_time(:nanosecond)

    frames =
      for angle <- [0.125, 0.25],
          into: <<>>,
          do: <<135::32, 0::24, angle::float-little-32, 0::992>>

    # Force one reader delivery. TCP alone does not guarantee chunking.
    send(pid, {:report_bytes, socket, frames, {received, wall}})

    times =
      for angle <- [0.125, 0.25] do
        assert_receive {:bb, [:sensor, :xarm],
                        %Message{
                          payload: %{positions: [^angle | _]},
                          monotonic_time: time,
                          wall_time: ^wall
                        }},
                       1_000

        assert_receive {:bb, [:sensor, :xarm, :tcp_pose],
                        %Message{
                          payload: %CartesianPose{},
                          monotonic_time: ^time,
                          wall_time: ^wall
                        }}

        assert_receive {:bb, [:sensor, :xarm, :wrench],
                        %Message{payload: %Wrench{}, monotonic_time: ^time, wall_time: ^wall}}

        time
      end

    assert times == [received, received + 1]

    assert :sys.get_state(pid).user_state.last_report_at ==
             System.convert_time_unit(received, :nanosecond, :millisecond)

    state = Runtime.get_robot_state(robot)

    for {time, angle} <- Enum.zip(times, [0.125, 0.25]) do
      assert eventually(fn ->
               match?({:ok, %{j1: ^angle}}, State.get_all_configurations_at(state, time))
             end)
    end

    shutdown_robot(peer)
  end

  test "BB.Motion joint maps reach one batched move, preserving the measured configuration" do
    %{robot: robot} = peer = start_robot(__MODULE__.Positions)
    BB.subscribe(robot, [:actuator])
    arm(robot, peer.cmd)
    :ok = :gen_tcp.send(peer.report, <<87::32, 0::120, 0.375::float-little-32, 0::512>>)

    assert_receive {:bb, [:sensor, :xarm], %Message{payload: %{positions: [_, _, _, 0.375 | _]}}},
                   1_000

    positions = %{j1: 0.125, j2: -0.25, j3: -0.5}
    id = make_ref()
    assert :ok = BB.Motion.send_positions(robot, positions, command_id: id, velocity: 0.5)

    for {joint, target} <- positions do
      assert_receive {:bb, [:actuator | _],
                      %Message{
                        frame_id: ^joint,
                        payload: %BB.Message.Actuator.BeginMotion{
                          command_id: ^id,
                          target_position: ^target
                        }
                      }},
                     1_000
    end

    # Commands can straddle a tick. The complete target must reach the
    # wire, and untouched joints must keep their measured positions.
    expected = Protocol.cmd_move_joints(0, [0.125, -0.25, -0.5, 0.375, 0.0, 0.0], 0.5, 5.0)
    frame = {0x17, wire_payload(expected)}
    assert ^frame = await_frame(peer.cmd, [frame])
    measured = robot |> Runtime.get_robot_state() |> State.get_all_configurations()
    assert Map.take(measured, [:j1, :j2, :j3, :j4]) == %{j1: 0.0, j2: 0.0, j3: 0.0, j4: 0.375}

    assert :ok = disarm_with_ack(robot, peer.listener)
    assert {:error, %BB.Error.State.NotArmed{}} = BB.Motion.send_positions(robot, positions)
    shutdown_robot(peer)
  end

  test "both Cartesian delivery modes handle an absent robot registry" do
    robot = __MODULE__.Stopped

    for delivery <- [:call, :direct] do
      assert {:error,
              %ActuatorNotRunning{robot: ^robot, actuator: :cartesian, command: CartesianMove}} =
               Ufactory.move_cartesian(robot, :cartesian, @pose, delivery: delivery)
    end
  end

  test "direct Cartesian delivery returns a correlated driver refusal without feedback" do
    %{robot: robot} = peer = start_robot(__MODULE__.Direct)
    arm(robot, peer.cmd)
    BB.subscribe(robot, [:actuator])
    assert {:ok, id} = Ufactory.move_cartesian(robot, :cartesian, @pose, delivery: :direct)
    assert is_reference(id)

    assert_receive {:bb, :command_rejected, :cartesian, ^id,
                    %CommandFailed{reason: :stale_feedback}},
                   1_000

    assert :timeout = await_frame(peer.cmd, [0x15], 30)

    publish_report(robot, peer.report)
    move = Keyword.merge(@pose, speed: 0.05, acceleration: 0.5)

    assert {:ok, :accepted} =
             Ufactory.move_cartesian(robot, :cartesian, move, position_unit: :meter)

    <<_::56, expected::binary>> =
      Protocol.cmd_move_cartesian(0, {250.0, -100.0, 400.0, 0.5, 0.0, 0.0}, 50.0, 500.0)

    assert {0x15, ^expected} = await_frame(peer.cmd, [0x15])

    assert_receive {:bb, [:actuator | _],
                    %Message{
                      frame_id: :cartesian_mount,
                      payload: %BB.Message.Actuator.BeginMotion{target_position: distance}
                    }},
                   1_000

    assert_in_delta distance, :math.sqrt(0.25 * 0.25 + 0.1 * 0.1 + 0.4 * 0.4), 1.0e-8
    assert :ok = disarm_with_ack(robot, peer.listener)

    assert {:error, %BB.Error.State.NotArmed{}} =
             Ufactory.move_cartesian(robot, :cartesian, @pose)

    ref = make_ref()

    assert {:ok, ^ref} =
             Ufactory.move_cartesian(robot, :cartesian, [command_id: ref] ++ @pose,
               delivery: :direct
             )

    assert_receive {:bb, :command_rejected, :cartesian, ^ref, %BB.Error.State.NotArmed{}}

    for delivery <- [:call, :direct] do
      assert {:error, %ActuatorNotRunning{}} =
               Ufactory.move_cartesian(robot, :missing, @pose, delivery: delivery)
    end

    shutdown_robot(peer)
  end

  test "a stale brake never stages a return to the last reported position" do
    %{robot: robot} = peer = start_robot(__MODULE__.Brake, controller: [report_stale_ms: 250])
    arm(robot, peer.cmd)
    publish_report(robot, peer.report)
    assert :ok = BB.Actuator.set_position(robot, :j1_motor, 0.5)
    assert {0x17, _} = await_frame(peer.cmd, [0x17])
    pid = BB.Process.whereis(robot, :xarm)
    socket = :sys.get_state(pid).user_state.report_socket
    times = {System.monotonic_time(:nanosecond) - 500_000_000, System.system_time(:nanosecond)}
    send(pid, {:report_bytes, socket, <<87::32, 0::664>>, times})
    assert_receive {:bb, [:sensor, :xarm], %Message{}}, 1_000
    assert :timeout = await_frame(peer.cmd, [], 30)

    assert {:error, %CommandFailed{reason: :stale_feedback}} =
             BB.Actuator.stop(robot, :j1_motor, delivery: :pubsub)

    assert {:error, %CommandFailed{reason: :stale_feedback}} =
             BB.Actuator.hold(robot, :j1_motor, delivery: :pubsub)

    publish_report(robot, peer.report)
    assert :timeout = await_frame(peer.cmd, [0x17], 35)
    assert :ok = disarm_with_ack(robot, peer.listener)
    shutdown_robot(peer)
  end

  test "invalid Cartesian rates or non-encodable coordinates fail before reaching the actuator" do
    for {key, value} <- [
          speed: 0,
          acceleration: -5,
          acceleration: 1.0e-60,
          x: 1.0e50,
          roll: 1.0e60
        ] do
      fields = Keyword.put(@pose, key, value)

      assert {:error, %CommandFailed{reason: {:invalid_field, ^key}}} =
               CartesianMove.new(:tcp, fields)

      assert_raise CommandFailed, fn -> CartesianMove.new!(:tcp, fields) end
    end

    assert {:stop, %CommandFailed{reason: :invalid_rate}} =
             Cartesian.init(
               bb: %{robot: TestRobot, path: [:tcp]},
               controller: :xarm,
               speed: -10.0
             )
  end

  test "standard BB geometry retains the report envelope and uses SI coordinates" do
    pose =
      CartesianPose.new!(:xarm, x: 250.0, y: -100.0, z: 400.0, roll: 0.5, pitch: 0.0, yaw: 0.0)

    assert %Message{payload: %Geometry.Pose{transform: transform}} =
             converted = Ufactory.to_geometry(pose)

    assert %{converted | payload: pose.payload} == pose
    assert Transform.get_translation(transform) == Vec3.new(0.25, -0.1, 0.4)
    wrench = Wrench.new!(:xarm, fx: 1.0, fy: 2.0, fz: 3.0, tx: 4.0, ty: 5.0, tz: 6.0)

    assert %Message{payload: %Geometry.Wrench{force: %{z: 3.0}, torque: %{x: 4.0}}} =
             converted = Ufactory.to_geometry(wrench)

    assert %{converted | payload: wrench.payload} == wrench
  end
end
