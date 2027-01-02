# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.LinearTrackTest do
  use ExUnit.Case, async: false
  use Mimic

  setup :verify_on_exit!

  setup do
    start_supervised!({Registry, keys: :unique, name: TestRobot.Registry})
    :ok
  end

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Message
  alias BB.Message.Actuator.BeginMotion
  alias BB.Message.Actuator.Command
  alias BB.Ufactory.Accessory
  alias BB.Ufactory.Actuator.LinearTrack
  alias BB.Ufactory.Protocol

  describe "handle_command with an undeclared payload" do
    test "replies {:error, {:unsupported_command, module}}" do
      state = make_state()
      msg = Message.new!(Command.Hold, :linear_track, [])

      assert {:reply, {:error, {:unsupported_command, Command.Hold}}, ^state} =
               LinearTrack.handle_command(msg, state)
    end
  end

  defp make_state(opts \\ []) do
    %{
      bb: %{robot: TestRobot, path: [:linear_track]},
      controller: :xarm,
      mm_per_unit: Keyword.get(opts, :mm_per_unit, 1.0),
      speed: Keyword.get(opts, :speed, 200),
      stroke_mm: Keyword.get(opts, :stroke_mm, 700)
    }
  end

  defp position_msg(pos_mm) do
    Message.new!(Command.Position, :linear_track, position: pos_mm * 1.0)
  end

  # Response params for a successful RS485 position read of `pos_mm`.
  defp track_read_response(pos_mm) do
    raw = round(pos_mm * 2000)
    {:ok, {0x7C, 0x00, <<0x0B, 0x01, 0x03, 0x04, raw::signed-32>>}, <<>>}
  end

  # ── Protocol encoding ────────────────────────────────────────────────────────

  describe "Protocol.cmd_linear_track_move/3 encoding" do
    test "returns a tuple of {pos_frame, spd_frame}" do
      {pos_frame, spd_frame} = Protocol.cmd_linear_track_move(1, 500.0, 200)
      assert is_binary(pos_frame)
      assert is_binary(spd_frame)
    end

    test "encodes position as round(mm * 2000) in a big-endian int32" do
      pos_mm = 100.0
      expected_units = round(pos_mm * 2000)
      {pos_frame, _spd_frame} = Protocol.cmd_linear_track_move(1, pos_mm, 200)

      # Extract the RS485 payload from the frame (skip 6-byte header + 1-byte register)
      # Then skip the RS485 write header (8 bytes: host_id, dev_id, 0x10, reg_addr(2), count(2), byte_count)
      <<_header::binary-size(7), rs485_payload::binary>> = pos_frame
      # RS485 write frame: 8 header bytes + 4 data bytes for int32
      <<_rs485_header::binary-size(8), pos_bytes::binary-size(4)>> = rs485_payload
      <<actual_units::signed-32>> = pos_bytes
      assert actual_units == expected_units
    end

    test "encodes speed as round(mm_s * 6.667) unsigned 16-bit in the speed frame" do
      speed = 350
      {_pos_frame, spd_frame} = Protocol.cmd_linear_track_move(1, 500.0, speed)

      <<_header::binary-size(7), rs485_payload::binary>> = spd_frame
      <<_rs485_header::binary-size(8), spd_bytes::binary-size(2)>> = rs485_payload
      <<actual_speed::unsigned-16>> = spd_bytes
      assert actual_speed == round(speed * 6.667)
    end

    test "handles zero position correctly" do
      {pos_frame, _} = Protocol.cmd_linear_track_move(0, 0.0, 200)
      <<_header::binary-size(7), rs485_payload::binary>> = pos_frame
      <<_rs485_header::binary-size(8), pos_bytes::binary-size(4)>> = rs485_payload
      <<actual_units::signed-32>> = pos_bytes
      assert actual_units == 0
    end
  end

  # ── init/1 ───────────────────────────────────────────────────────────────────

  describe "init/1" do
    test "stores bb, controller, speed, and stroke in state" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :linear_track, _frames} ->
        :ok
      end)

      opts = [
        bb: %{robot: TestRobot, path: [:linear_track]},
        controller: :xarm,
        speed: 300,
        stroke_mm: 1000
      ]

      assert {:ok, state} = LinearTrack.init(opts)
      assert state.bb == %{robot: TestRobot, path: [:linear_track]}
      assert state.controller == :xarm
      assert state.speed == 300
      assert state.stroke_mm == 1000
    end

    test "metre limits constrain both encoded track writes" do
      profile = %BB.Actuator.MotorProfile{motor_upper: 0.3500004, motor_velocity_limit: 0.1104}

      opts = [
        bb: %{robot: TestRobot, path: [:linear_track]},
        controller: :xarm,
        position_unit: :meter,
        motor_profile: profile
      ]

      {pos, speed} = Protocol.cmd_linear_track_move(0, 350.0, 110)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:register_arm_frames, :linear_track, _} -> :ok end)
      |> expect(:call, fn TestRobot, :xarm, {:send_and_recv, _} -> track_read_response(50.0) end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, ^speed} -> :ok end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, ^pos} -> :ok end)

      BB
      |> expect(:publish, fn _, _, msg ->
        assert msg.payload.target_position == 0.35
        :ok
      end)

      assert {:ok, state} = LinearTrack.init(opts)
      assert {:noreply, _} = LinearTrack.handle_command(position_msg(1.0e308), state)
    end

    test "rejects an empty intersection with the configured stroke" do
      profile = %BB.Actuator.MotorProfile{motor_lower: 0.75}

      opts = [
        bb: %{robot: TestRobot, path: [:linear_track]},
        controller: :xarm,
        position_unit: :meter,
        motor_profile: profile
      ]

      assert {:stop, %CommandFailed{reason: :unrepresentable_motor_limits}} =
               LinearTrack.init(opts)
    end

    test "defaults speed to 200 mm/s and stroke to 700 mm" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :linear_track, _frames} ->
        :ok
      end)

      opts = [bb: %{robot: TestRobot, path: [:linear_track]}, controller: :xarm]
      assert {:ok, state} = LinearTrack.init(opts)
      assert state.speed == 200
      assert state.stroke_mm == 700
    end

    test "does not subscribe to its own command topic (BB.Actuator.Server owns it)" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :linear_track, _frames} ->
        :ok
      end)

      BB
      |> reject(:subscribe, 2)
      |> reject(:subscribe, 3)

      opts = [bb: %{robot: TestRobot, path: [:linear_track]}, controller: :xarm]
      assert {:ok, _state} = LinearTrack.init(opts)
    end

    test "a lost controller leaves the setup frame registered for its replacement" do
      expect(BB.Process, :call, fn TestRobot, :xarm, {:register_arm_frames, :linear_track, _} ->
        exit(:noproc)
      end)

      assert {:ok, _} =
               LinearTrack.init(bb: %{robot: TestRobot, path: [:linear_track]}, controller: :xarm)

      assert Accessory.registrations(TestRobot, :xarm) ==
               [linear_track: [Protocol.cmd_linear_track_enable(0, true)]]
    end

    test "registers the enable frame with the controller instead of eagerly enabling" do
      expected_frame = Protocol.cmd_linear_track_enable(0, true)
      test_pid = self()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:register_arm_frames, :linear_track, frames} ->
        send(test_pid, {:registered, frames})
        :ok
      end)

      opts = [bb: %{robot: TestRobot, path: [:linear_track]}, controller: :xarm]
      assert {:ok, _state} = LinearTrack.init(opts)
      assert_receive {:registered, [^expected_frame]}, 500
    end
  end

  # ── command_payloads/1 ───────────────────────────────────────────────────────

  describe "command_payloads/1" do
    test "declares Position and Stop" do
      assert LinearTrack.command_payloads([]) == [Command.Position, Command.Stop]
    end
  end

  # ── handle_command: Command.Position ─────────────────────────────────────────

  describe "handle_command(%Command.Position{}, state)" do
    test "sends speed frame then position frame via sequential controller calls" do
      state = make_state()
      pos_mm = 500.0
      {expected_pos_frame, expected_spd_frame} = Protocol.cmd_linear_track_move(0, pos_mm, 200)

      test_pid = self()
      send_calls = :counters.new(1, [:atomics])

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} ->
            track_read_response(0.0)

          {:send_motion, nil, frame} ->
            idx = :counters.get(send_calls, 1)
            :counters.add(send_calls, 1, 1)

            case idx do
              0 -> send(test_pid, {:frame_sent, :first, frame})
              1 -> send(test_pid, {:frame_sent, :second, frame})
            end

            :ok
        end
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(pos_mm)
      assert {:noreply, ^state} = LinearTrack.handle_command(msg, state)

      assert_receive {:frame_sent, :first, first_frame}, 500
      assert_receive {:frame_sent, :second, second_frame}, 500
      assert first_frame == expected_spd_frame
      assert second_frame == expected_pos_frame
    end

    test "publishes BeginMotion with initial_position from track read and target_position in mm" do
      state = make_state()
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} -> track_read_response(100.0)
          {:send_motion, nil, _frame} -> :ok
        end
      end)

      BB
      |> expect(:publish, fn TestRobot,
                             [:actuator | _path],
                             %Message{
                               payload: %BeginMotion{} = bm
                             } ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      msg = position_msg(500.0)
      LinearTrack.handle_command(msg, state)

      assert_receive {:begin_motion, bm}, 500
      assert_in_delta bm.target_position, 500.0, 0.001
      assert_in_delta bm.initial_position, 100.0, 0.001
    end

    test "replies with the error and skips BeginMotion when the speed frame send fails" do
      state = make_state()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} -> track_read_response(0.0)
          {:send_motion, nil, _frame} -> {:error, :closed}
        end
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg ->
        flunk("publish should not be called on send failure")
      end)

      msg = position_msg(500.0)

      assert {:reply, {:error, %CommandFailed{operation: :linear_track_move, reason: :closed}},
              ^state} = LinearTrack.handle_command(msg, state)
    end

    test "converts metres at the wire boundary and reports positions in metres" do
      state = make_state(mm_per_unit: 1000.0)
      {position_frame, speed_frame} = Protocol.cmd_linear_track_move(0, 500.0, 200)
      command_id = make_ref()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_and_recv, _} -> track_read_response(100.0) end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, 12, ^speed_frame} -> :ok end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, 12, ^position_frame} -> :ok end)

      BB
      |> expect(:publish, fn TestRobot, [:actuator, :linear_track], %Message{payload: feedback} ->
        assert %BeginMotion{command_id: ^command_id, initial_position: 0.1, target_position: 0.5} =
                 feedback

        :ok
      end)

      message =
        Message.new!(Command.Position, :linear_track, position: 0.5, command_id: command_id)

      assert {:noreply, ^state} = LinearTrack.handle_command(%{message | arm_epoch: 12}, state)
    end

    test "clamps commands beyond the stroke to the stroke limit" do
      state = make_state(stroke_mm: 700)
      {expected_pos_frame, _} = Protocol.cmd_linear_track_move(0, 700.0, 200)
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} ->
            track_read_response(0.0)

          {:send_motion, nil, frame} ->
            send(test_pid, {:frame_sent, frame})
            :ok
        end
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(5_000.0)
      assert {:noreply, ^state} = LinearTrack.handle_command(msg, state)

      # Speed frame first, then the position frame clamped to 700 mm.
      assert_receive {:frame_sent, _spd_frame}, 500
      assert_receive {:frame_sent, ^expected_pos_frame}, 500
    end

    test "clamps negative commands to zero" do
      state = make_state()
      {expected_pos_frame, _} = Protocol.cmd_linear_track_move(0, 0.0, 200)
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} ->
            track_read_response(0.0)

          {:send_motion, nil, frame} ->
            send(test_pid, {:frame_sent, frame})
            :ok
        end
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(-50.0)
      assert {:noreply, ^state} = LinearTrack.handle_command(msg, state)

      assert_receive {:frame_sent, _spd_frame}, 500
      assert_receive {:frame_sent, ^expected_pos_frame}, 500
    end
  end

  # ── handle_command: Command.Stop ─────────────────────────────────────────────

  describe "handle_command(%Command.Stop{}, state)" do
    test "re-targets the current position to brake the carriage" do
      state = make_state()
      # Track is at 320 mm; stopping must command 320 mm, not the old target.
      {expected_pos_frame, _} = Protocol.cmd_linear_track_move(0, 320.0, 200)
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} ->
            track_read_response(320.0)

          {:send_motion, nil, frame} ->
            send(test_pid, {:frame_sent, frame})
            :ok
        end
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = Message.new!(Command.Stop, :linear_track, mode: :immediate)
      assert {:noreply, ^state} = LinearTrack.handle_command(msg, state)

      assert_receive {:frame_sent, _spd_frame}, 500
      assert_receive {:frame_sent, ^expected_pos_frame}, 500
    end

    test "a truncated position response cannot trigger a brake movement" do
      expect(BB.Process, :call, fn TestRobot, :xarm, {:send_and_recv, _} ->
        {:ok, {0x7C, 0, <<0x0B, 1, 3, 4>>}, <<>>}
      end)

      state = make_state()
      stop = Command.Stop.new!(:linear_track, mode: :immediate)

      assert {:reply, {:error, %CommandFailed{reason: :position_unknown}}, ^state} =
               LinearTrack.handle_command(stop, state)
    end

    test "a rejected speed write aborts Stop before sending a position or announcing motion" do
      {_, speed} = Protocol.cmd_linear_track_move(0, 25.0, 200)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_and_recv, _} -> track_read_response(25.0) end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, ^speed} -> {:error, :closed} end)

      reject(&BB.publish/3)
      stop = Command.Stop.new!(:linear_track, mode: :immediate)
      state = make_state()

      assert {:reply, {:error, %CommandFailed{operation: :linear_track_stop, reason: :closed}},
              ^state} =
               LinearTrack.handle_command(stop, state)
    end

    test "an out-of-stroke read cannot turn Stop into a move to the nearest limit" do
      state = make_state()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_and_recv, _} -> track_read_response(750.0) end)

      msg = Command.Stop.new!(:linear_track, mode: :immediate)

      assert {:reply,
              {:error, %CommandFailed{operation: :linear_track_stop, reason: :outside_limits}},
              ^state} = LinearTrack.handle_command(msg, state)
    end

    test "refuses when the position read fails (never assumes a position)" do
      state = make_state()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, msg ->
        case msg do
          {:send_and_recv, _frame} -> {:error, :timeout}
          {:send_motion, nil, _frame} -> flunk("must not command a move when position is unknown")
        end
      end)

      msg = Message.new!(Command.Stop, :linear_track, mode: :immediate)

      assert {:reply,
              {:error, %CommandFailed{operation: :linear_track_stop, reason: :position_unknown}},
              ^state} =
               LinearTrack.handle_command(msg, state)
    end
  end

  # ── disarm/1 ────────────────────────────────────────────────────────────────

  describe "disarm/1" do
    test "sends track disable command via controller" do
      expected_frame = Protocol.cmd_linear_track_enable(0, false)
      test_pid = self()

      BB.Process
      |> expect(:call, fn TestRobot,
                          :xarm,
                          {:disarm_request, _, {:send_and_recv, frame}},
                          1_000 ->
        send(test_pid, {:disable_sent, frame})
        {:ok, {0x7C, 0, binary_part(frame, 7, 7)}, <<>>}
      end)

      assert :ok =
               LinearTrack.disarm(
                 bb: %{robot: TestRobot, path: [:linear_track]},
                 controller: :xarm
               )

      assert_receive {:disable_sent, ^expected_frame}, 500
    end

    test "returns an error when controller call fails" do
      BB.Process
      |> stub(:call, fn _robot, _ctrl, _msg, _timeout -> {:error, :closed} end)

      assert {:error, %CommandFailed{}} =
               LinearTrack.disarm(
                 bb: %{robot: TestRobot, path: [:linear_track]},
                 controller: :xarm
               )
    end
  end
end
