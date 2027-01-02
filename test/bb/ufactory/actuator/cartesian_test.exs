# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.CartesianTest do
  use ExUnit.Case, async: false
  use Mimic

  setup :verify_on_exit!

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Message
  alias BB.Message.Actuator.BeginMotion
  alias BB.Message.Actuator.Command
  alias BB.Ufactory.Actuator.Cartesian
  alias BB.Ufactory.Message.Command.CartesianMove
  alias BB.Ufactory.Protocol

  defp make_state(opts \\ []) do
    ets = Keyword.get_lazy(opts, :ets, fn -> make_ets() end)

    %{
      bb: %{robot: TestRobot, path: [:cartesian]},
      controller: :xarm,
      speed: Keyword.get(opts, :speed, 100.0),
      acceleration: Keyword.get(opts, :acceleration, 2000.0),
      ets: ets
    }
  end

  defp make_ets(pose \\ nil) do
    ets = :ets.new(:test_cartesian_ets, [:public, :set])
    :ets.insert(ets, {:arm, 0, 0, pose})
    ets
  end

  # ── init/1 ───────────────────────────────────────────────────────────────────

  describe "init/1" do
    test "an unavailable ETS lookup does not cache an error tuple as a table" do
      expect(BB.Process, :call, fn TestRobot, :xarm, :get_ets -> {:error, :not_ready} end)

      assert {:ok, %{ets: nil}} =
               Cartesian.init(bb: %{robot: TestRobot, path: [:cartesian]}, controller: :xarm)
    end

    test "stores bb, controller, speed, acceleration, and ets in state" do
      ets = make_ets()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, :get_ets -> ets end)

      opts = [
        bb: %{robot: TestRobot, path: [:cartesian]},
        controller: :xarm,
        speed: 150.0,
        acceleration: 3000.0
      ]

      assert {:ok, state} = Cartesian.init(opts)
      assert state.bb == %{robot: TestRobot, path: [:cartesian]}
      assert state.controller == :xarm
      assert state.speed == 150.0
      assert state.acceleration == 3000.0
      assert state.ets == ets
    end

    test "uses default speed and acceleration when not provided" do
      BB.Process
      |> expect(:call, fn TestRobot, :xarm, :get_ets -> nil end)

      opts = [bb: %{robot: TestRobot, path: [:cartesian]}, controller: :xarm]

      assert {:ok, state} = Cartesian.init(opts)
      assert state.speed == 100.0
      assert state.acceleration == 2000.0
    end
  end

  # ── command_payloads/1 ───────────────────────────────────────────────────────

  describe "command_payloads/1" do
    test "declares only CartesianMove (no scoped stop exists for MOVE_LINE)" do
      assert Cartesian.command_payloads([]) == [CartesianMove]
    end
  end

  # ── handle_command: CartesianMove ────────────────────────────────────────────

  describe "handle_command(%CartesianMove{}, state)" do
    defp cartesian_move_msg(pose, opts \\ []) do
      {x, y, z, roll, pitch, yaw} = pose

      Message.new!(
        CartesianMove,
        :cartesian,
        [x: x, y: y, z: z, roll: roll, pitch: pitch, yaw: yaw] ++ opts
      )
    end

    test "sends cmd_move_cartesian with the configured default speed/acceleration" do
      state = make_state()
      pose = {300.0, 0.0, 200.0, 0.0, 0.0, 0.0}
      expected_frame = Protocol.cmd_move_cartesian(0, pose, 100.0, 2000.0)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        assert frame == expected_frame
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = cartesian_move_msg(pose)
      assert {:noreply, ^state} = Cartesian.handle_command(msg, state)
    end

    test "accepts integer pose fields and normalizes them to floats" do
      state = make_state()
      # `x: 300` is as natural as `x: 300.0` — the schema takes both, and
      # the encoder must receive floats.
      expected_frame =
        Protocol.cmd_move_cartesian(0, {300.0, 0.0, 200.0, 0.0, 0.0, 0.0}, 80.0, 2000.0)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        assert frame == expected_frame
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg =
        Message.new!(CartesianMove, :cartesian,
          x: 300,
          y: 0,
          z: 200,
          roll: 0,
          pitch: 0,
          yaw: 0,
          speed: 80
        )

      assert {:noreply, ^state} = Cartesian.handle_command(msg, state)
    end

    test "uses per-command speed and acceleration from the payload" do
      state = make_state()
      pose = {300.0, 0.0, 200.0, 0.0, 0.0, 0.0}
      expected_frame = Protocol.cmd_move_cartesian(0, pose, 50.0, 1000.0)

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, {:send_motion, nil, frame} ->
        assert frame == expected_frame
        :ok
      end)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = cartesian_move_msg(pose, speed: 50.0, acceleration: 1000.0)
      assert {:noreply, ^state} = Cartesian.handle_command(msg, state)
    end

    test "publishes BeginMotion after sending the command" do
      state = make_state()
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} -> :ok end)

      BB
      |> expect(:publish, fn TestRobot, [:actuator | _], %Message{payload: %BeginMotion{} = bm} ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      msg = cartesian_move_msg({300.0, 0.0, 0.0, 0.0, 0.0, 0.0})
      Cartesian.handle_command(msg, state)

      assert_receive {:begin_motion, bm}, 500
      assert_in_delta bm.target_position, 0.3, 1.0e-6
    end

    test "a scoped Stop cannot stop the whole arm" do
      state = make_state()
      reject(&BB.Process.call/3)

      assert {:reply, {:error, {:unsupported_command, Command.Stop}}, ^state} =
               Cartesian.handle_command(Command.Stop.new!(:cartesian, mode: :immediate), state)
    end

    test "loss of the feedback table after dispatch does not retry a move" do
      ets = make_ets()
      state = make_state(ets: ets)

      expect(BB.Process, :call, fn TestRobot, :xarm, {:send_motion, nil, _} ->
        :ets.delete(ets)
        :ok
      end)

      expect(BB, :publish, fn TestRobot,
                              [:actuator | _],
                              %Message{payload: %BeginMotion{} = motion} ->
        assert_in_delta motion.target_position, 0.5, 1.0e-6
        :ok
      end)

      pose = {300.0, 400.0, 0.0, 0.0, 0.0, 0.0}
      assert {:noreply, ^state} = Cartesian.handle_command(cartesian_move_msg(pose), state)
    end

    test "replies with the error when the controller cannot deliver the frame" do
      state = make_state()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} -> {:error, :closed} end)

      BB
      |> stub(:publish, fn _robot, _path, _msg ->
        flunk("publish should not be called on controller error")
      end)

      msg = cartesian_move_msg({300.0, 0.0, 200.0, 0.0, 0.0, 0.0})

      assert {:reply, {:error, %CommandFailed{operation: :cartesian_move, reason: :closed}},
              ^state} = Cartesian.handle_command(msg, state)
    end

    test "BeginMotion target_position is the travel distance in metres" do
      state = make_state(ets: nil)
      # No ETS → current position falls back to {0,0,0}; distance = 300 mm.
      pose = {300.0, 0.0, 0.0, 0.0, 0.0, 0.0}
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} -> :ok end)

      BB
      |> expect(:publish, fn TestRobot, [:actuator | _], %Message{payload: %BeginMotion{} = bm} ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      Cartesian.handle_command(cartesian_move_msg(pose), state)

      assert_receive {:begin_motion, bm}, 500
      assert_in_delta bm.target_position, 0.3, 1.0e-6
      assert bm.initial_position == 0.0
    end

    test "BeginMotion expected_arrival uses the per-command speed override" do
      state = make_state()
      # 300 mm at the 10 mm/s override → 30 s travel, not 3 s at the
      # configured default of 100 mm/s.
      pose = {300.0, 0.0, 0.0, 0.0, 0.0, 0.0}
      test_pid = self()

      BB.Process
      |> stub(:call, fn TestRobot, :xarm, {:send_motion, nil, _frame} -> :ok end)

      BB
      |> expect(:publish, fn TestRobot, [:actuator | _], %Message{payload: %BeginMotion{} = bm} ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      id = make_ref()
      before = System.monotonic_time(:millisecond)
      Cartesian.handle_command(cartesian_move_msg(pose, speed: 10.0, command_id: id), state)

      assert_receive {:begin_motion, bm}, 500
      assert bm.command_id == id
      travel_ms = bm.expected_arrival - before
      assert travel_ms >= 29_000
      assert travel_ms <= 31_000
    end
  end

  describe "retired Cartesian casts" do
    test "ignores both unstamped move forms" do
      state = make_state()
      pose = {300.0, 0.0, 200.0, 0.0, 0.0, 0.0}

      BB.Process
      |> stub(:call, fn _, _, _ -> flunk("legacy casts must not reach the controller") end)

      assert {:noreply, ^state} = Cartesian.handle_cast({:move_cartesian, pose}, state)

      assert {:noreply, ^state} =
               Cartesian.handle_cast({:move_cartesian, pose, 10.0, 1000.0}, state)
    end
  end

  # ── disarm/1 ────────────────────────────────────────────────────────────────

  describe "disarm/1" do
    test "returns :ok" do
      assert :ok = Cartesian.disarm([])
    end
  end
end
