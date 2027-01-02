# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Actuator.JointTest do
  use ExUnit.Case, async: false
  use Mimic

  @epoch 42

  setup :verify_on_exit!

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Message
  alias BB.Message.Actuator.BeginMotion
  alias BB.Message.Actuator.Command
  alias BB.Ufactory.Actuator.Joint

  @pi :math.pi()
  @two_pi 2 * :math.pi()

  # xArm6 joint 2 limits: -2.059 to 2.094 rad
  @j2_lower -2.059488
  @j2_upper 2.094395

  defp make_ets do
    ets = TestRobot.make_ets()
    :ets.insert(ets, {:arm_epoch, @epoch})
    :ets.insert(ets, {:feedback_until, System.monotonic_time(:millisecond) + 1000})
    ets
  end

  defp make_state(ets, joint \\ 2) do
    %{
      bb: %{robot: TestRobot, path: [:j2, :motor]},
      joint: joint,
      controller: :xarm,
      ets: ets,
      limits: TestRobot.joint_limits(joint),
      max_speed: TestRobot.max_speed()
    }
  end

  defp position_msg(position, opts \\ []) do
    Message.new!(Command.Position, :motor,
      position: position * 1.0,
      velocity: opts[:velocity],
      command_id: opts[:command_id]
    )
  end

  # ── init/1 ───────────────────────────────────────────────────────────────────

  describe "init/1" do
    test "fetches ETS ref and model config from controller via BB.Process.call" do
      ets = make_ets()

      BB.Process
      |> expect(:call, fn TestRobot, :xarm, :get_ets -> ets end)
      |> expect(:call, fn TestRobot, :xarm, :get_model_config -> TestRobot.model_config() end)

      opts = [bb: %{robot: TestRobot, path: [:j2, :motor]}, joint: 2, controller: :xarm]
      assert {:ok, state} = Joint.init(opts)

      assert state.ets == ets
      assert state.joint == 2
      assert state.controller == :xarm
      assert state.limits == {@j2_lower, @j2_upper}
      assert state.max_speed == @pi
    end

    test "sets limits for the correct joint index (1-based)" do
      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TestRobot, :xarm, :get_ets -> ets
        TestRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      # Joint 1 should have ±2π limits
      opts = [bb: %{robot: TestRobot, path: [:j1, :motor]}, joint: 1, controller: :xarm]
      assert {:ok, state} = Joint.init(opts)
      assert state.limits == {-@two_pi, @two_pi}
    end

    test "narrows the model limits by the injected motor profile" do
      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TestRobot, :xarm, :get_ets -> ets
        TestRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      # bb builds this from the robot topology's `limit do ... end` block —
      # a user-narrowed range must be enforced by the clamp.
      profile = %BB.Actuator.MotorProfile{motor_lower: -1.0, motor_upper: 1.5}

      opts = [
        bb: %{robot: TestRobot, path: [:j2, :motor]},
        joint: 2,
        controller: :xarm,
        motor_profile: profile
      ]

      assert {:ok, state} = Joint.init(opts)
      assert state.limits == {-1.0, 1.5}
    end

    test "one-sided position and rate limits survive in the batch, invalid profiles refuse startup" do
      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TestRobot, :xarm, :get_ets -> ets
        TestRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      BB |> stub(:publish, fn _, _, _ -> :ok end)

      profile = %BB.Actuator.MotorProfile{
        motor_lower: -0.5,
        motor_velocity_limit: 0.2,
        motor_acceleration_limit: 0.7
      }

      opts = [bb: %{robot: TestRobot, path: [:j2, :motor]}, joint: 2, controller: :xarm]

      assert {:ok, state} = Joint.init([motor_profile: profile] ++ opts)
      assert state.limits == {-0.5, @j2_upper}

      assert {:noreply, _} =
               Joint.handle_command(%{position_msg(-1.0) | arm_epoch: @epoch}, state)

      assert [{2, _, _, -0.5, _, _}] = :ets.lookup(ets, 2)
      assert [{{:rate_limits, 2}, {0.2, 0.7}}] = :ets.lookup(ets, {:rate_limits, 2})

      for invalid <- [
            %{profile | motor_lower: 4.0},
            %{profile | motor_velocity_limit: 0.0},
            %{profile | motor_acceleration_limit: -1.0}
          ] do
        assert {:stop, {:invalid_joint_limits, 2}} = Joint.init([motor_profile: invalid] ++ opts)
      end
    end

    test "a motor profile wider than the model limits does not widen them" do
      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TestRobot, :xarm, :get_ets -> ets
        TestRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      profile = %BB.Actuator.MotorProfile{motor_lower: -100.0, motor_upper: 100.0}

      opts = [
        bb: %{robot: TestRobot, path: [:j2, :motor]},
        joint: 2,
        controller: :xarm,
        motor_profile: profile
      ]

      assert {:ok, state} = Joint.init(opts)
      assert state.limits == {@j2_lower, @j2_upper}
    end

    test "refuses a robot that declares a transmission on the actuator" do
      defmodule TransmissionRobot do
        # Minimal robot/0 shape — init only reads .actuators[name].transmission.
        def robot do
          %{actuators: %{motor: %{name: :motor, joint: :j2, transmission: %{reduction: 2.0}}}}
        end
      end

      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TransmissionRobot, :xarm, :get_ets -> ets
        TransmissionRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      opts = [bb: %{robot: TransmissionRobot, path: [:j2, :motor]}, joint: 2, controller: :xarm]

      # bb hands handle_command MOTOR-space values, but this driver streams
      # joint angles to the firmware — a non-identity transmission would be
      # silently wrong on every command.
      assert {:stop, {:unsupported_transmission, :motor}} = Joint.init(opts)
    end

    test "does not subscribe to its own command topic (BB.Actuator.Server owns it)" do
      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TestRobot, :xarm, :get_ets -> ets
        TestRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      # A manual subscription would double-deliver every pubsub command: the
      # framework's server already subscribes and dispatches to
      # handle_command/2. Mimic raises here if BB.subscribe is called.
      BB
      |> reject(:subscribe, 2)
      |> reject(:subscribe, 3)

      opts = [bb: %{robot: TestRobot, path: [:j2, :motor]}, joint: 2, controller: :xarm]
      assert {:ok, _state} = Joint.init(opts)
    end

    test "stops at init when the joint index exceeds the model's joint count" do
      ets = make_ets()

      BB.Process
      |> stub(:call, fn
        TestRobot, :xarm, :get_ets -> ets
        TestRobot, :xarm, :get_model_config -> TestRobot.model_config()
      end)

      # joint 7 on a 6-joint model: previously init succeeded with nil limits
      # and every position command crash-looped with a MatchError.
      opts = [bb: %{robot: TestRobot, path: [:j7, :motor]}, joint: 7, controller: :xarm]
      assert {:stop, {:invalid_joint, 7, 6}} = Joint.init(opts)
    end
  end

  # ── capabilities/1 and command_payloads/1 ────────────────────────────────────

  describe "capabilities/1" do
    test "declares position and effort feedback (controller publishes JointState)" do
      assert Joint.capabilities([]) == [:position_feedback, :effort_feedback]
    end
  end

  describe "command_payloads/1" do
    test "declares Position, Stop, and Hold" do
      assert Joint.command_payloads([]) == [Command.Position, Command.Stop, Command.Hold]
    end
  end

  # ── handle_command: Command.Position ─────────────────────────────────────────

  describe "handle_command(%Command.Position{}, state)" do
    test "an absent or stale epoch cannot write a target and a missing table fails closed" do
      ets = make_ets()
      state = make_state(ets)
      message = position_msg(0.25)
      reject(&BB.publish/3)

      for epoch <- [nil, @epoch - 1] do
        assert {:reply, {:error, %CommandFailed{reason: :inactive_arm_epoch}}, ^state} =
                 Joint.handle_command(%{message | arm_epoch: epoch}, state)
      end

      assert [{2, nil, nil, nil, nil, nil}] = :ets.lookup(ets, 2)
      :ets.delete(ets)

      assert {:reply, {:error, %CommandFailed{reason: :inactive_arm_epoch}}, ^state} =
               Joint.handle_command(%{message | arm_epoch: @epoch}, state)
    end

    test "an epoch check alone cannot authorize a write after table access is lost" do
      ets = make_ets()
      :ets.setopts(ets, protection: :protected)
      state = make_state(ets)
      msg = %{position_msg(0.25) | arm_epoch: @epoch}

      # A non-owner can read this epoch but gets the same write failure
      # as a controller table disappearing between the lookup and insert.
      command = Task.async(fn -> Joint.handle_command(msg, state) end)

      assert {:reply, {:error, %CommandFailed{reason: :controller_unavailable}}, ^state} =
               Task.await(command)

      assert [{2, nil, nil, nil, nil, nil}] = :ets.lookup(ets, 2)
      refute :ets.member(ets, {:rate_limits, 2})
    end

    test "a target for a missing row has no fabricated position or torque" do
      ets = make_ets()
      :ets.delete(ets, 2)
      state = make_state(ets)

      expect(BB, :publish, fn TestRobot, [:actuator | _], %Message{payload: %BeginMotion{}} ->
        :ok
      end)

      message = %{position_msg(0.25) | arm_epoch: @epoch}

      assert {:noreply, ^state} = Joint.handle_command(message, state)
      assert [{2, nil, nil, 0.25, nil, @epoch}] = :ets.lookup(ets, 2)
    end

    test "writes set_position to ETS for an in-range position" do
      ets = make_ets()
      :ets.insert(ets, {2, 0.5, 0.1, nil, nil, nil})
      state = make_state(ets)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(1.0)
      assert {:noreply, ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert [{2, 0.5, 0.1, 1.0, nil, @epoch}] = :ets.lookup(ets, 2)
    end

    test "preserves current_position and current_torque when writing set_position" do
      ets = make_ets()
      :ets.insert(ets, {2, 0.3, 0.05, nil, nil, nil})
      state = make_state(ets)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(1.5)
      Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      [{2, cur_pos, cur_torq, set_pos, _set_vel, @epoch}] = :ets.lookup(ets, 2)
      assert cur_pos == 0.3
      assert cur_torq == 0.05
      assert set_pos == 1.5
    end

    test "clamps position above upper limit to upper limit" do
      ets = make_ets()
      state = make_state(ets)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(@j2_upper + 1.0)
      Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      [{2, _cur_pos, _cur_torq, set_pos, _set_vel, @epoch}] = :ets.lookup(ets, 2)
      assert_in_delta set_pos, @j2_upper, 0.0001
    end

    test "clamps position below lower limit to lower limit" do
      ets = make_ets()
      state = make_state(ets)

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      msg = position_msg(@j2_lower - 1.0)
      Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      [{2, _cur_pos, _cur_torq, set_pos, _set_vel, @epoch}] = :ets.lookup(ets, 2)
      assert_in_delta set_pos, @j2_lower, 0.0001
    end

    test "publishes BeginMotion with correct initial_position, target_position, expected_arrival" do
      ets = make_ets()
      :ets.insert(ets, {2, 0.0, 0.0, nil, nil, nil})
      state = make_state(ets)

      test_pid = self()

      BB
      |> expect(:publish, fn _robot,
                             [:actuator | _path],
                             %Message{payload: %BeginMotion{} = bm} ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      msg = position_msg(1.0)

      before_ms = System.monotonic_time(:millisecond)
      Joint.handle_command(%{msg | arm_epoch: @epoch}, state)
      after_ms = System.monotonic_time(:millisecond)

      assert_receive {:begin_motion, bm}, 500
      assert_in_delta bm.initial_position, 0.0, 0.0001
      assert_in_delta bm.target_position, 1.0, 0.0001
      # expected_arrival should be in the future relative to the time of the call
      travel_ms = round(abs(1.0 - 0.0) / @pi * 1000)
      assert bm.expected_arrival >= before_ms + travel_ms
      assert bm.expected_arrival <= after_ms + travel_ms + 5
    end

    test "publishes BeginMotion with initial_position = target when current_position is nil" do
      ets = make_ets()
      state = make_state(ets)

      test_pid = self()

      BB
      |> expect(:publish, fn _robot, _path, %Message{payload: %BeginMotion{} = bm} ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      msg = position_msg(0.5)
      Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert_receive {:begin_motion, bm}, 500
      assert_in_delta bm.initial_position, 0.5, 0.0001
      assert_in_delta bm.target_position, 0.5, 0.0001
    end

    test "passes command_id through to BeginMotion" do
      ets = make_ets()
      state = make_state(ets)
      ref = make_ref()
      test_pid = self()

      BB
      |> expect(:publish, fn _robot, _path, %Message{payload: %BeginMotion{} = bm} ->
        send(test_pid, {:begin_motion, bm})
        :ok
      end)

      msg = position_msg(0.5, command_id: ref)
      Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert_receive {:begin_motion, bm}, 500
      assert bm.command_id == ref
    end
  end

  describe "velocity hints" do
    setup do
      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      :ok
    end

    test "stores the velocity hint alongside the target" do
      ets = make_ets()
      :ets.insert(ets, {2, 0.0, 0.0, nil, nil, nil})
      state = make_state(ets)

      msg = position_msg(1.0, velocity: 0.25)
      assert {:noreply, ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert [{2, +0.0, +0.0, 1.0, 0.25, @epoch}] = :ets.lookup(ets, 2)
    end

    test "a hint-less command clears a previous velocity hint" do
      ets = make_ets()
      :ets.insert(ets, {2, 0.0, 0.0, 0.5, 0.25, @epoch})
      state = make_state(ets)

      assert {:noreply, ^state} =
               Joint.handle_command(%{position_msg(1.0) | arm_epoch: @epoch}, state)

      assert [{2, +0.0, +0.0, 1.0, nil, @epoch}] = :ets.lookup(ets, 2)
    end

    test "Stop's brake latch clears the velocity hint" do
      ets = make_ets()
      # Slow move in progress: braking must happen at full model speed, not
      # at the leisurely pace the interrupted move requested.
      :ets.insert(ets, {2, 0.7, 0.1, 1.5, 0.1, @epoch})
      state = make_state(ets)

      msg = Message.new!(Command.Stop, :motor, mode: :immediate)
      assert {:noreply, ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert [{2, 0.7, 0.1, 0.7, nil, @epoch}] = :ets.lookup(ets, 2)
    end
  end

  describe "handle_command with an undeclared payload" do
    test "replies {:error, {:unsupported_command, module}}" do
      # Unreachable through the pipeline (command_payloads gates first);
      # pins the defensive fallback for direct callers.
      state = make_state(make_ets())
      msg = Message.new!(Command.Velocity, :motor, velocity: 1.0)

      assert {:reply, {:error, {:unsupported_command, Command.Velocity}}, ^state} =
               Joint.handle_command(%{msg | arm_epoch: @epoch}, state)
    end
  end

  # ── handle_command: Command.Stop ─────────────────────────────────────────────

  describe "handle_command(%Command.Stop{}, state)" do
    test "latches the current reported position as the target" do
      ets = make_ets()
      # Joint travelling: current 0.7, commanded target 1.5
      :ets.insert(ets, {2, 0.7, 0.1, 1.5, nil, @epoch})
      state = make_state(ets)

      msg = Message.new!(Command.Stop, :motor, mode: :immediate)
      assert {:noreply, ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      # Target becomes the current position, so the 100 Hz loop brakes there.
      assert [{2, 0.7, 0.1, 0.7, nil, @epoch}] = :ets.lookup(ets, 2)
    end

    test "clears the pending target when no report frame has arrived yet" do
      ets = make_ets()
      # set_position written, but current_position never reported: the loop
      # has been skipping ticks, so nothing was dispatched.
      :ets.insert(ets, {2, nil, nil, 1.5, nil, @epoch})
      state = make_state(ets)

      msg = Message.new!(Command.Stop, :motor, mode: :immediate)
      assert {:noreply, ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert [{2, nil, nil, nil, nil, nil}] = :ets.lookup(ets, 2)
    end
  end

  # ── handle_command: Command.Hold ─────────────────────────────────────────────

  describe "handle_command(%Command.Hold{}, state)" do
    test "latches the current reported position as the target" do
      ets = make_ets()
      :ets.insert(ets, {2, -0.4, 0.0, 1.0, nil, @epoch})
      state = make_state(ets)

      msg = Message.new!(Command.Hold, :motor, [])
      assert {:noreply, ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      assert [{2, -0.4, +0.0, -0.4, nil, @epoch}] = :ets.lookup(ets, 2)
    end

    test "refuses when the current position is unknown" do
      ets = make_ets()
      state = make_state(ets)

      msg = Message.new!(Command.Hold, :motor, [])

      assert {:reply, {:error, %CommandFailed{operation: :hold, reason: :position_unknown}},
              ^state} = Joint.handle_command(%{msg | arm_epoch: @epoch}, state)

      # Nothing written
      assert [{2, nil, nil, nil, nil, nil}] = :ets.lookup(ets, 2)
    end
  end

  # ── disarm/1 ────────────────────────────────────────────────────────────────

  describe "disarm/1" do
    test "returns :ok without doing anything" do
      assert :ok = Joint.disarm([])
    end
  end
end
