# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ControllerFeedbackTest do
  use BB.Ufactory.ControllerCase, async: false

  alias BB.Message
  alias BB.Message.Actuator.Command
  alias BB.Message.Sensor.JointState
  alias BB.StateMachine.Transition
  alias BB.Ufactory.Actuator.Joint, as: JointActuator
  alias BB.Ufactory.Controller
  alias BB.Ufactory.Message.CartesianPose
  alias BB.Ufactory.Message.Wrench
  alias BB.Ufactory.Protocol

  @epoch 42

  # ── handle_info({:tcp, ...}) — report ingestion ──────────────────────────────

  describe "handle_info({:tcp, ...})" do
    setup do
      {cmd_client, _cmd_server} = tcp_pair()

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      BB.Safety
      |> stub(:armed?, fn _robot -> false end)

      state = make_state(cmd_client)
      on_exit(fn -> :gen_tcp.close(cmd_client) end)
      %{state: state}
    end

    test "a missing joint row is restored from feedback without a target or epoch", %{
      state: state
    } do
      :ets.delete(state.ets, 2)

      frame =
        build_87_byte_frame(angles: List.duplicate(0.125, 7), torques: List.duplicate(-0.25, 7))

      assert {:noreply, _} = deliver_report(frame, state)
      assert :ets.lookup(state.ets, 2) == [{2, 0.125, -0.25, nil, nil, nil}]
    end

    test "updates ETS joint rows from report angles", %{state: state} do
      angles = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
      frame = build_87_byte_frame(angles: angles)

      assert {:noreply, new_state} = deliver_report(frame, state)
      assert new_state.buffer == <<>>

      for {angle, i} <- Enum.with_index(Enum.take(angles, 6), 1) do
        [{^i, read_pos, _torq, _set, _vel, nil}] = :ets.lookup(new_state.ets, i)
        assert_in_delta read_pos, angle, 1.0e-5
      end
    end

    test "updates ETS joint rows from report torques", %{state: state} do
      torques = [1.1, 2.2, 3.3, 4.4, 5.5, 6.6, 7.7]
      frame = build_87_byte_frame(torques: torques)

      assert {:noreply, new_state} = deliver_report(frame, state)

      for {torque, i} <- Enum.with_index(Enum.take(torques, 6), 1) do
        [{^i, _pos, read_torq, _set, _vel, nil}] = :ets.lookup(new_state.ets, i)
        assert_in_delta read_torq, torque, 1.0e-5
      end
    end

    test "updates arm-level ETS row with state and mode", %{state: state} do
      frame = build_87_byte_frame(state: 4, mode: 1)

      assert {:noreply, new_state} = deliver_report(frame, state)

      assert [{:arm, 4, 1, _pose}] = :ets.lookup(new_state.ets, :arm)
    end

    test "updates arm-level ETS row with TCP pose", %{state: state} do
      pose = [100.0, 200.0, 300.0, 0.1, 0.2, 0.3]
      frame = build_87_byte_frame(pose: pose)

      assert {:noreply, new_state} = deliver_report(frame, state)

      [{:arm, _st, _mode, {x, y, z, roll, pitch, yaw}}] = :ets.lookup(new_state.ets, :arm)
      assert_in_delta x, 100.0, 1.0e-3
      assert_in_delta y, 200.0, 1.0e-3
      assert_in_delta z, 300.0, 1.0e-3
      assert_in_delta roll, 0.1, 1.0e-5
      assert_in_delta pitch, 0.2, 1.0e-5
      assert_in_delta yaw, 0.3, 1.0e-5
    end

    test "preserves set_position in ETS when report arrives", %{state: state} do
      :ets.insert(state.ets, {1, nil, nil, 1.57, nil, @epoch})

      frame = build_87_byte_frame(angles: [0.1 | List.duplicate(0.0, 6)])

      assert {:noreply, new_state} = deliver_report(frame, state)

      [{1, _cur, _torq, set_pos, _set_vel, @epoch}] = :ets.lookup(new_state.ets, 1)
      assert set_pos == 1.57
    end

    test "report ingestion never clobbers a concurrently written set_position", %{state: state} do
      # Regression: update_from_report used to read the whole row and insert
      # it back, racing the Joint actuator's set_position writes from another
      # process — a lost write is a silently dropped command, or an undone
      # Stop/Hold brake latch.
      frame = build_87_byte_frame(angles: List.duplicate(0.25, 7))

      :ets.insert(state.ets, {:arm_epoch, @epoch})

      joint_state = %{
        bb: %{robot: TestRobot, path: [:j1, :motor]},
        joint: 1,
        controller: :xarm,
        ets: state.ets,
        limits: {-6.28, 6.28},
        max_speed: :math.pi()
      }

      test_pid = self()

      reporter =
        Task.async(fn ->
          receive do
            :go -> :ok
          end

          Enum.each(1..1_000, fn _ ->
            deliver_report(frame, state)
          end)
        end)

      BB |> allow(test_pid, reporter.pid)
      BB.Safety |> allow(test_pid, reporter.pid)
      send(reporter.pid, :go)

      for i <- 1..1_000 do
        target = i / 10_000
        msg = Message.new!(Command.Position, :motor, position: target)

        assert {:noreply, _} =
                 JointActuator.handle_command(%{msg | arm_epoch: @epoch}, joint_state)

        assert [{1, _cur, _torq, ^target, _vel, @epoch}] = :ets.lookup(state.ets, 1)
      end

      Task.await(reporter, 30_000)
    end

    test "publishes JointState message", %{state: state} do
      angles = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
      frame = build_87_byte_frame(angles: angles)

      BB
      |> expect(:publish, fn TestRobot, [:sensor, :xarm], %Message{payload: %JointState{} = js} ->
        # fp32 encoding introduces small rounding errors — use delta comparison
        Enum.zip(js.positions, Enum.take(angles, 6))
        |> Enum.each(fn {got, want} -> assert_in_delta got, want, 1.0e-5 end)

        assert js.names == [:j1, :j2, :j3, :j4, :j5, :j6]
        :ok
      end)
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      assert {:noreply, _state} = deliver_report(frame, state)
    end

    test "publishes CartesianPose message", %{state: state} do
      pose = [100.0, 200.0, 300.0, 0.1, 0.2, 0.3]
      frame = build_87_byte_frame(pose: pose)

      BB
      |> stub(:publish, fn
        TestRobot, [:sensor, :xarm, :tcp_pose], %Message{payload: %CartesianPose{} = cp} ->
          assert_in_delta cp.x, 100.0, 1.0e-3
          assert_in_delta cp.y, 200.0, 1.0e-3
          assert_in_delta cp.z, 300.0, 1.0e-3
          :ok

        _robot, _path, _msg ->
          :ok
      end)

      assert {:noreply, _state} = deliver_report(frame, state)
    end

    test "publishes Wrench message when ft_filtered data is present", %{state: state} do
      ft_values = [1.0, 2.0, 3.0, 0.1, 0.2, 0.3]
      frame = build_135_byte_frame(ft_filtered: ft_values)

      BB
      |> stub(:publish, fn
        TestRobot, [:sensor, :xarm, :wrench], %Message{payload: %Wrench{} = w} ->
          assert_in_delta w.fx, 1.0, 1.0e-4
          assert_in_delta w.fy, 2.0, 1.0e-4
          assert_in_delta w.fz, 3.0, 1.0e-4
          assert_in_delta w.tx, 0.1, 1.0e-4
          assert_in_delta w.ty, 0.2, 1.0e-4
          assert_in_delta w.tz, 0.3, 1.0e-4
          :ok

        _robot, _path, _msg ->
          :ok
      end)

      assert {:noreply, _state} = deliver_report(frame, state)
    end

    test "joint, TCP, and wrench messages from one frame share their timestamps", %{state: state} do
      recipient = self()

      BB
      |> stub(:publish, fn TestRobot, path, message ->
        send(recipient, {path, message})
        :ok
      end)

      assert {:noreply, _state} =
               deliver_report(build_135_byte_frame([]), state)

      assert_receive {[:sensor, :xarm], %Message{monotonic_time: monotonic, wall_time: wall}}

      assert_receive {[:sensor, :xarm, :tcp_pose],
                      %Message{monotonic_time: ^monotonic, wall_time: ^wall}}

      assert_receive {[:sensor, :xarm, :wrench],
                      %Message{monotonic_time: ^monotonic, wall_time: ^wall}}
    end

    test "does not publish Wrench when ft_filtered is absent (87-byte frame)", %{state: state} do
      frame = build_87_byte_frame()

      BB
      |> stub(:publish, fn
        TestRobot, [:sensor, :xarm, :wrench], _msg ->
          flunk("Wrench should not be published for 87-byte frames")

        _robot, _path, _msg ->
          :ok
      end)

      assert {:noreply, _state} = deliver_report(frame, state)
    end

    test "accumulates partial frames in buffer", %{state: state} do
      frame = build_87_byte_frame()
      <<first_half::binary-size(40), second_half::binary>> = frame

      assert {:noreply, partial_state} =
               deliver_report(first_half, state)

      assert byte_size(partial_state.buffer) == 40

      assert {:noreply, full_state} =
               deliver_report(second_half, partial_state)

      assert full_state.buffer == <<>>
    end

    test "drains multiple complete frames from a single TCP chunk", %{state: state} do
      frame = build_87_byte_frame()
      two_frames = frame <> frame

      # Two frames → 2× JointState + 2× CartesianPose + 1× ArmStatus (only on first frame,
      # second frame has same state/mode so ArmStatus is not re-published) = 5 publish calls total
      BB
      |> expect(:publish, 5, fn TestRobot, _path, %Message{} -> :ok end)

      assert {:noreply, new_state} = deliver_report(two_frames, state)
      assert new_state.buffer == <<>>
    end
  end

  # ── handle_info — report socket error paths ──────────────────────────────────

  describe "handle_info({:tcp_closed, ...})" do
    setup do
      {cmd_client, _cmd_server} = tcp_pair()
      state = make_state(cmd_client, %{report_socket: :fake_report_socket})
      on_exit(fn -> :gen_tcp.close(cmd_client) end)
      %{state: state}
    end

    test "sets report_socket to nil and schedules reconnect", %{state: state} do
      assert {:noreply, new_state} =
               Controller.handle_info({:tcp_closed, :fake_report_socket}, state)

      assert new_state.report_socket == nil
      assert new_state.reconnect_attempts == 0
      assert_receive :reconnect_report, 2_000
    end
  end

  describe "handle_info({:tcp_error, ...})" do
    setup do
      {cmd_client, _cmd_server} = tcp_pair()
      state = make_state(cmd_client, %{report_socket: :fake_report_socket})
      on_exit(fn -> :gen_tcp.close(cmd_client) end)
      %{state: state}
    end

    test "sets report_socket to nil and schedules reconnect", %{state: state} do
      assert {:noreply, new_state} =
               Controller.handle_info({:tcp_error, :fake_report_socket, :econnreset}, state)

      assert new_state.report_socket == nil
      assert new_state.reconnect_attempts == 0
      assert_receive :reconnect_report, 2_000
    end
  end

  describe "handle_info(:reconnect_report)" do
    test "does nothing if report_socket is already connected" do
      {cmd_client, _cmd_server} = tcp_pair()
      state = make_state(cmd_client, %{report_socket: :some_socket})
      on_exit(fn -> :gen_tcp.close(cmd_client) end)

      assert {:noreply, ^state} = Controller.handle_info(:reconnect_report, state)
    end

    test "a pending retry keeps its backoff and revokes feedback on another loss" do
      {cmd_client, _peer} = tcp_pair()

      state =
        make_state(cmd_client, %{
          report_socket: :report,
          report_reconnect_pending: true,
          reconnect_attempts: 3
        })

      :ets.insert(state.ets, {:feedback_until, System.monotonic_time(:millisecond) + 1_000})
      assert {:noreply, next} = Controller.handle_info({:tcp_closed, :report}, state)
      assert next == %{state | report_socket: nil}
      assert [{:feedback_until, nil}] = :ets.lookup(state.ets, :feedback_until)
    end

    test "increments reconnect_attempts on failure" do
      {cmd_client, _cmd_server} = tcp_pair()

      state =
        make_state(cmd_client, %{
          report_socket: nil,
          report_port: 1,
          reconnect_attempts: 0
        })

      on_exit(fn -> :gen_tcp.close(cmd_client) end)

      assert {:noreply, new_state} = Controller.handle_info(:reconnect_report, state)
      assert new_state.reconnect_attempts == 1
      assert new_state.report_socket == nil
    end
  end

  describe "handle_info({:tcp, ...}) — malformed report data" do
    setup do
      {cmd_client, _cmd_server} = tcp_pair()

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      BB.Safety
      |> stub(:armed?, fn _robot -> false end)

      state = make_state(cmd_client)
      on_exit(fn -> :gen_tcp.close(cmd_client) end)
      %{state: state}
    end

    test "resets the report connection on an impossible frame length", %{state: state} do
      # A corrupted length prefix (4 GiB frame) means the stream is
      # desynchronized: frame boundaries cannot be recovered, so the buffer
      # is dropped and a reconnect is scheduled instead of buffering forever.
      garbage = <<0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x10>>

      assert {:noreply, new_state} = deliver_report(garbage, state)
      assert new_state.buffer == <<>>
      assert new_state.report_socket == nil
      assert new_state.report_reconnect_pending
      assert_receive :reconnect_report, 2_000
    end

    test "resets the report connection on a frame length below the 87-byte minimum",
         %{state: state} do
      garbage = <<0, 0, 0, 10, 1, 2, 3, 4, 5, 6>>

      assert {:noreply, new_state} = deliver_report(garbage, state)
      assert new_state.buffer == <<>>
      assert new_state.report_reconnect_pending
    end

    test "valid frame after partial garbage is processed normally", %{state: state} do
      valid_frame = build_87_byte_frame(angles: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])

      assert {:noreply, new_state} = deliver_report(valid_frame, state)
      assert new_state.buffer == <<>>

      [{1, pos, _torq, _set, _vel, nil}] = :ets.lookup(new_state.ets, 1)
      assert_in_delta pos, 0.1, 1.0e-5
    end
  end

  describe "error code in report triggers safety reporting" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "calls BB.Safety.report_error when heartbeat poll returns non-zero error code",
         %{state: state, cmd_server: cmd_server} do
      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.__struct__ == BB.Error.Protocol.Ufactory.HardwareFault
        assert error.error_code == 22
        :ok
      end)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 22
    end

    test "does not re-report the same error code on consecutive heartbeats",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | last_error_code: 22}

      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      BB.Safety
      |> reject(:report_error, 3)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 22
    end

    test "clears last_error_code when heartbeat poll returns zero",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | last_error_code: 22}

      ok_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 0, 0x00>>

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, ok_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 0
    end
  end

  describe "error reporting grace period" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "suppresses report_error during grace period without recording the code",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | error_report_grace_until: System.monotonic_time(:millisecond) + 60_000}

      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      BB.Safety
      |> reject(:report_error, 3)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      # The suppressed code must NOT be recorded as last_error_code: recording
      # it would permanently silence a fault that persists past the grace
      # window (the reporting guard skips codes equal to last_error_code).
      assert new_state.last_error_code == 0
    end

    test "reports a fault first seen during grace once the grace period expires",
         %{state: state, cmd_server: cmd_server} do
      # Phase 1: fault appears during grace — suppressed.
      state = %{state | error_report_grace_until: System.monotonic_time(:millisecond) + 200}

      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      # A single expectation for the whole test: if phase 1 wrongly reported
      # the suppressed fault, phase 2's call would exceed it and fail.
      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.error_code == 22
        :ok
      end)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, state} = heartbeat_exchange(state)
      assert state.last_error_code == 0

      # Phase 2: grace expires while the same fault persists — it must be
      # reported on the next poll, not silenced forever.
      Process.sleep(250)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, Protocol.build_frame(3, 0x0F, <<0, 22, 0>>))
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 22
    end

    test "reports error after grace period expires",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | error_report_grace_until: System.monotonic_time(:millisecond) - 5_000}

      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.error_code == 22
        :ok
      end)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 22
    end

    test "arm_init_sequence sets error_report_grace_until when auto_clear_errors is true",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | error_report_grace_until: nil, error_report_grace_ms: 5_000}

      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)
      bb_msg = {:bb, [:state_machine], msg}

      before = System.monotonic_time(:millisecond)
      assert {:noreply, new_state} = deliver_arm(bb_msg, state, @epoch)

      assert new_state.error_report_grace_until >= before + 5_000
      assert new_state.error_report_grace_until <= before + 5_100

      {:ok, _data} = recv_at_least(cmd_server, 1)
    end

    test "arm_init_sequence does not set grace period when auto_clear_errors is false",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | auto_clear_errors: false, error_report_grace_until: nil}

      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)
      bb_msg = {:bb, [:state_machine], msg}

      assert {:noreply, new_state} = deliver_arm(bb_msg, state, @epoch)
      assert new_state.error_report_grace_until == nil

      {:ok, _data} = recv_at_least(cmd_server, 1)
    end
  end

  describe "ignore_error_codes" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "does not call report_error for ignored error codes",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | ignore_error_codes: [11, 22]}

      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 11, 0x00>>

      BB.Safety
      |> reject(:report_error, 3)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 11
    end

    test "reports error codes not in the ignore list",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | ignore_error_codes: [11], error_report_grace_until: nil}

      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.error_code == 22
        :ok
      end)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 22
    end
  end
end
