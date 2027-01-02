# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.GripperTest do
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
  alias BB.Ufactory.Actuator.Gripper
  alias BB.Ufactory.ArmSession
  alias BB.Ufactory.Protocol

  defp make_state(opts \\ []) do
    %{
      bb: %{robot: TestRobot, path: [:gripper]},
      controller: :xarm,
      speed: Keyword.get(opts, :speed, 1500),
      meters_per_pulse: Keyword.get(opts, :meters_per_pulse),
      last_commanded: Keyword.get(opts, :last_commanded)
    }
  end

  defp position_msg(pos) do
    Message.new!(Command.Position, :gripper, position: pos * 1.0)
  end

  # ── init/1 ───────────────────────────────────────────────────────────────────

  test "an undeclared Hold payload cannot move the gripper" do
    state = make_state()
    reject(&BB.Process.call/3)

    assert {:reply, {:error, {:unsupported_command, Command.Hold}}, ^state} =
             Gripper.handle_command(Command.Hold.new!(:gripper, []), state)
  end

  test "a speed update cannot silently lose the accessory's re-arm registration" do
    opts = [speed: 1500]
    state = Map.put(make_state(), :options, Map.new(opts))
    assert {:error, :accessory_not_registered} = Gripper.handle_options(opts, state)
  end

  describe "init/1" do
    test "stores controller and speed in state without sending hardware commands" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :gripper, _frames} -> :ok end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]
      assert {:ok, state} = Gripper.init(opts)
      assert state.controller == :xarm
      assert state.speed == 1500
    end

    test "calibrated limits round toward representable positions and cap the setup speed" do
      profile = %BB.Actuator.MotorProfile{
        motor_lower: 0.01001,
        motor_upper: 0.04009,
        motor_velocity_limit: 0.01205
      }

      opts = [
        bb: %{robot: TestRobot, path: [:gripper]},
        controller: :xarm,
        meters_per_pulse: 0.0001,
        motor_profile: profile
      ]

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:register_arm_frames, :gripper, [_, speed]} ->
        assert speed == Protocol.cmd_gripper_speed(0, 120)
        :ok
      end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        assert frame == Protocol.cmd_gripper_position(0, 101)
        :ok
      end)
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        assert frame == Protocol.cmd_gripper_position(0, 400)
        :ok
      end)

      BB |> stub(:publish, fn _, _, _ -> :ok end)
      assert {:ok, state} = Gripper.init(opts)
      assert {:noreply, state} = Gripper.handle_command(position_msg(-1.0), state)
      assert {:noreply, _} = Gripper.handle_command(position_msg(1.0e308), state)
    end

    test "invalid scales and limits that contain no whole pulse fail before registration" do
      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]

      for scale <- [-0.1, 0.0, 1.0e-300, 1.0e308] do
        assert {:stop, %CommandFailed{reason: :invalid_scale}} =
                 Gripper.init([meters_per_pulse: scale] ++ opts)
      end

      profile = %BB.Actuator.MotorProfile{motor_lower: 0.01001, motor_upper: 0.01009}

      assert {:stop, %CommandFailed{reason: :unrepresentable_motor_limits}} =
               Gripper.init([meters_per_pulse: 0.0001, motor_profile: profile] ++ opts)
    end

    test "stores custom speed from options" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :gripper, _frames} -> :ok end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm, speed: 800]
      assert {:ok, state} = Gripper.init(opts)
      assert state.speed == 800
    end

    test "does not subscribe to its own command topic (BB.Actuator.Server owns it)" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :gripper, _frames} -> :ok end)

      BB
      |> reject(:subscribe, 2)
      |> reject(:subscribe, 3)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]
      assert {:ok, _state} = Gripper.init(opts)
    end

    test "registers enable + speed frames with the controller's arm sequence" do
      expected_enable = Protocol.cmd_gripper_enable(0, true)
      expected_speed = Protocol.cmd_gripper_speed(0, 800)
      test_pid = self()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:register_arm_frames, :gripper, frames} ->
        send(test_pid, {:registered, frames})
        :ok
      end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm, speed: 800]
      assert {:ok, _state} = Gripper.init(opts)

      assert_receive {:registered, [^expected_enable, ^expected_speed]}, 500
    end

    test "completes init even when arm-frame registration fails" do
      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:register_arm_frames, :gripper, _} ->
        {:error, :closed}
      end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]
      assert {:ok, _state} = Gripper.init(opts)
    end
  end

  # ── command_payloads/1 ───────────────────────────────────────────────────────

  describe "command_payloads/1" do
    test "declares only Position (no genuine gripper stop on the RS485 proxy)" do
      assert Gripper.command_payloads([]) == [Command.Position]
    end
  end

  # ── handle_command: Command.Position ─────────────────────────────────────────

  describe "handle_command(%Command.Position{}, state)" do
    test "sends cmd_gripper_position frame with rounded integer position" do
      state = make_state()
      expected_frame = Protocol.cmd_gripper_position(0, 420)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        assert frame == expected_frame
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(420.0)
      assert {:noreply, new_state} = Gripper.handle_command(msg, state)
      assert new_state.last_commanded == 420
    end

    test "BeginMotion uses the last commanded position as initial estimate" do
      state = make_state(last_commanded: 700)
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} -> :ok end)

      BB
      |> expect(:publish, fn TestRobot, [:actuator, :gripper], msg ->
        send(test_pid, {:begin_motion, msg.payload})
        :ok
      end)

      assert {:noreply, _new_state} = Gripper.handle_command(position_msg(100.0), state)

      assert_receive {:begin_motion, bm}
      assert bm.initial_position == 700.0
      assert bm.target_position == 100.0
    end

    test "rounds float position to nearest integer" do
      state = make_state()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        expected = Protocol.cmd_gripper_position(0, 421)
        assert frame == expected
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(420.7)
      Gripper.handle_command(msg, state)
    end

    test "clamps position above 850 to 850" do
      state = make_state()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        expected = Protocol.cmd_gripper_position(0, 850)
        assert frame == expected
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(1000.0)
      Gripper.handle_command(msg, state)
    end

    test "clamps position below 0 to 0" do
      state = make_state()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        expected = Protocol.cmd_gripper_position(0, 0)
        assert frame == expected
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(-50.0)
      Gripper.handle_command(msg, state)
    end

    test "publishes BeginMotion with correct target_position" do
      state = make_state()
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} -> :ok end)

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
      Gripper.handle_command(msg, state)

      assert_receive {:begin_motion, bm}, 500
      assert_in_delta bm.target_position, 500.0, 0.001
    end

    test "replies with the error when the controller cannot deliver the frame" do
      state = make_state()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} ->
        {:error, :closed}
      end)

      msg = position_msg(300.0)

      assert {:reply, {:error, %CommandFailed{operation: :gripper_move, reason: :closed}}, ^state} =
               Gripper.handle_command(msg, state)
    end

    test "converts calibrated metres to pulses and echoes the command ID in feedback" do
      state = make_state(meters_per_pulse: 0.0001)
      command_id = make_ref()
      frame = Protocol.cmd_gripper_position(0, 400)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, 12, ^frame} -> :ok end)

      BB
      |> expect(:publish, fn TestRobot, [:actuator, :gripper], %Message{payload: feedback} ->
        assert %BeginMotion{command_id: ^command_id} = feedback
        assert_in_delta feedback.target_position, 0.04, 1.0e-8
        :ok
      end)

      message = Message.new!(Command.Position, :gripper, position: 0.04, command_id: command_id)

      assert {:noreply, %{last_commanded: 400}} =
               Gripper.handle_command(%{message | arm_epoch: 12}, state)
    end
  end

  # ── disarm/1 ────────────────────────────────────────────────────────────────

  describe "disarm/1" do
    test "sends cmd_gripper_enable(false) via controller call" do
      expected_frame = Protocol.cmd_gripper_enable(0, false)

      BB.Process
      |> expect(:call, fn TestRobot,
                          :xarm,
                          {:disarm_request, _, {:send_and_recv, frame}},
                          1_000 ->
        assert frame == expected_frame
        {:ok, {0x7C, 0, binary_part(frame, 7, 7)}, <<>>}
      end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]
      assert :ok = Gripper.disarm(opts)
    end

    test "disables over a fresh socket after the controller and its table are lost" do
      {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false, ip: {127, 0, 0, 1}])
      {:ok, port} = :inet.port(listener)
      table = :ets.new(ArmSession.table_name(TestRobot, :xarm), [:named_table])
      :ets.insert(table, {:endpoint, {"127.0.0.1", port}})
      owner = self()

      BB.Safety
      |> expect(:register, fn Gripper, registration ->
        send(owner, {:disarm, registration[:opts]})
        :ok
      end)

      BB.Process |> expect(:call, fn _, _, {:register_arm_frames, _, _} -> :ok end)
      assert {:ok, _} = Gripper.init(bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm)
      assert_receive {:disarm, opts}
      :ets.delete(table)
      BB.Process |> expect(:call, fn _, _, _, _ -> exit(:noproc) end)
      frame = Protocol.cmd_gripper_enable(0, false)

      server =
        Task.async(fn ->
          {:ok, socket} = :gen_tcp.accept(listener, 1_000)
          assert {:ok, ^frame} = :gen_tcp.recv(socket, byte_size(frame), 1_000)
          echo = binary_part(frame, 7, 7)
          :gen_tcp.send(socket, Protocol.build_frame(0, 0x7C, <<0, echo::binary>>))
        end)

      assert :ok = Gripper.disarm(opts)
      assert :ok = Task.await(server)
    end

    test "does not retry an explicit accessory rejection on a fresh socket" do
      {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false, ip: {127, 0, 0, 1}])
      {:ok, port} = :inet.port(listener)
      BB.Process |> expect(:call, fn _, _, _, _ -> {:ok, {0x7C, 0x40, <<>>}, <<>>} end)

      assert {:error, %CommandFailed{reason: {:unconfirmed, _}}} =
               Gripper.disarm(
                 bb: %{robot: TestRobot},
                 controller: :xarm,
                 endpoint: {"127.0.0.1", port}
               )

      assert {:error, :timeout} = :gen_tcp.accept(listener, 25)
    end

    test "returns an error even when controller call fails" do
      BB.Process
      |> expect(:call, fn TestRobot,
                          :xarm,
                          {:disarm_request, _, {:send_and_recv, _frame}},
                          1_000 ->
        {:error, :noproc}
      end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]
      assert {:error, %CommandFailed{}} = Gripper.disarm(opts)
    end

    test "returns an error even when controller process is down" do
      BB.Process
      |> expect(:call, fn TestRobot,
                          :xarm,
                          {:disarm_request, _, {:send_and_recv, _frame}},
                          1_000 ->
        raise "process down"
      end)

      opts = [bb: %{robot: TestRobot, path: [:gripper]}, controller: :xarm]
      assert {:error, %CommandFailed{}} = Gripper.disarm(opts)
    end
  end
end
