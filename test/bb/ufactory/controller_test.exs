# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ControllerTest do
  use BB.Ufactory.ControllerCase, async: false

  alias BB.Error.Protocol.Ufactory.ConnectionError
  alias BB.StateMachine.Transition
  alias BB.Ufactory.Controller
  alias BB.Ufactory.Protocol

  @epoch 42

  defp command_exchange(request, state) do
    tag = make_ref()

    case Controller.handle_call(request, {self(), tag}, state) do
      {:noreply, state} ->
        state = pump_responses(state)
        assert_receive {^tag, reply}
        {:reply, reply, state}

      stopped ->
        stopped
    end
  end

  # Receives all pending bytes from `socket` within `timeout_ms`.
  defp recv_all(socket, timeout_ms) do
    :gen_tcp.recv(socket, 0, timeout_ms)
  end

  describe "command response correlation" do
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

    test "rollover skips a pending ID and an old timer cannot expire its next use", %{
      state: state
    } do
      from = {self(), make_ref()}
      request = {:send_and_recv, Protocol.cmd_get_error(0), 1_000}
      assert {:noreply, waiting} = Controller.handle_call(request, from, state)

      assert {:reply, :ok, rolled} =
               Controller.handle_call({:send_command, Protocol.heartbeat()}, from, %{
                 waiting
                 | txn_id: 65_535
               })

      assert rolled.txn_id == 1
      assert Map.has_key?(rolled.pending, 0)

      assert {:noreply, ^rolled} =
               Controller.handle_info({:timeout, make_ref(), {:command_timeout, 0}}, rolled)

      assert {:noreply, ^rolled} = Controller.handle_info({:tcp, :retired, <<0>>}, rolled)

      reply = Protocol.build_frame(0, 0x0F, <<0, 1, 2>>)

      assert {:noreply, %{pending: empty}} =
               Controller.handle_info({:tcp, rolled.cmd_socket, reply}, rolled)

      assert empty == %{}
      {_, tag} = from
      assert_received {^tag, {:ok, {0x0F, 0, <<1, 2>>}, <<>>}}
    end

    test "full request queues keep sequence numbers for polling and reject writes before sending",
         %{state: state, cmd_server: server} do
      pending = Map.new(0..65_533, &{&1, :reserved})
      full = %{state | pending: pending, txn_id: 65_534}
      request = {:send_and_recv, Protocol.cmd_get_error(0)}

      assert {:reply, {:error, :busy}, ^full} =
               Controller.handle_call(request, {self(), make_ref()}, full)

      assert {:error, :timeout} = :gen_tcp.recv(server, 0, 30)
    end

    test "a bad response releases every caller before the controller stops", %{state: state} do
      first = make_ref()
      second = make_ref()
      request = {:send_and_recv, Protocol.cmd_get_error(0)}
      {:noreply, state} = Controller.handle_call(request, {self(), first}, state)
      {:noreply, state} = Controller.handle_call(request, {self(), second}, state)
      reason = {:bad_protocol_id, 42}

      expect(BB.Safety, :report_error, fn TestRobot, [:xarm], %ConnectionError{reason: ^reason} ->
        :ok
      end)

      assert {:stop, %ConnectionError{reason: ^reason}, _} =
               Controller.handle_info(
                 {:tcp, state.cmd_socket, <<0::16, 42::16, 2::16, 15, 0>>},
                 state
               )

      assert_received {^first, {:error, ^reason}}
      assert_received {^second, {:error, ^reason}}
    end

    test "only the active heartbeat timer issues a poll and a refused read preserves codes", %{
      state: state
    } do
      timer = make_ref()
      state = %{state | heartbeat_ref: timer, polled_codes: {31, 5}}

      assert {:noreply, ^state} =
               Controller.handle_info({:timeout, make_ref(), :heartbeat}, state)

      assert {:noreply, waiting} = Controller.handle_info({:timeout, timer, :heartbeat}, state)
      assert waiting.heartbeat_ref == nil
      assert Map.keys(waiting.pending) == [1]
      refused = Protocol.build_frame(1, 0x0F, <<0x08, 0, 0>>)

      assert {:noreply, result} =
               Controller.handle_info({:tcp, state.cmd_socket, refused}, waiting)

      assert result.polled_codes == {31, 5}
      assert is_reference(result.heartbeat_ref)
      assert result.pending == %{}
    end

    test "retains split frames and routes overlapping RS485 reads by transaction", %{state: state} do
      frame = Protocol.cmd_linear_track_read_position(0)
      first = make_ref()
      second = make_ref()
      {:noreply, state} = Controller.handle_call({:send_and_recv, frame}, {self(), first}, state)
      {:noreply, state} = Controller.handle_call({:send_and_recv, frame}, {self(), second}, state)
      stale = Protocol.build_frame(99, 0x7C, <<0, 99>>)
      foreign = Protocol.build_frame(0, 0x0F, <<0, 0, 0>>)
      <<head::binary-4, tail::binary>> = Protocol.build_frame(1, 0x7C, <<0, 2>>)

      {:noreply, state} =
        Controller.handle_info({:tcp, state.cmd_socket, stale <> foreign <> head}, state)

      assert map_size(state.pending) == 2
      final = Protocol.build_frame(0, 0x7C, <<0, 1>>)
      {:noreply, state} = Controller.handle_info({:tcp, state.cmd_socket, tail <> final}, state)
      assert_receive {^second, {:ok, {0x7C, 0, <<2>>}, <<>>}}
      assert_receive {^first, {:ok, {0x7C, 0, <<1>>}, <<>>}}
      assert state.pending == %{}
      assert state.command_buffer == <<>>
    end

    test "polled collision and clear are published once despite intervening real-time reports", %{
      state: state
    } do
      parent = self()
      BB |> stub(:publish, fn _, path, msg -> send(parent, {path, msg.payload}) end)
      BB.Safety |> expect(:report_error, fn _, _, %{error_code: 31} -> :ok end)
      {:noreply, state} = deliver_report(build_87_byte_frame(), state)
      assert_receive {[:sensor, :xarm, :arm_status], %{error_code: 0, warn_code: 0}}
      {:noreply, state} = Controller.handle_info(:heartbeat, state)
      poll = Protocol.build_frame(1, 0x0F, <<0x40, 31, 9>>)
      {:noreply, state} = Controller.handle_info({:tcp, state.cmd_socket, poll}, state)
      assert_receive {[:sensor, :xarm, :arm_status], %{error_code: 31, warn_code: 9}}
      {:noreply, state} = deliver_report(build_87_byte_frame(), state)
      refute_receive {[:sensor, :xarm, :arm_status], _}, 10
      {:noreply, state} = Controller.handle_info(:heartbeat, state)
      clear = Protocol.build_frame(3, 0x0F, <<0, 0, 0>>)
      {:noreply, _} = Controller.handle_info({:tcp, state.cmd_socket, clear}, state)
      assert_receive {[:sensor, :xarm, :arm_status], %{error_code: 0, warn_code: 0}}
    end

    test "poll ignores earlier RS485 responses",
         %{state: state, cmd_server: cmd_server} do
      # Pre-load the buffer with a stale RS485 response. Register 0x7C, params
      # starting with host_id 0x0B (= decimal 11). Without transaction and register
      # matching, this would be misinterpreted as error code 11.
      stale_rs485_response = Protocol.build_frame(0, 0x7C, <<0x00, 0x0B, 0x01, 0x10>>)
      :gen_tcp.send(cmd_server, stale_rs485_response)
      Process.sleep(10)

      ok_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 0x00, 0x00>>

      BB.Safety
      |> reject(:report_error, 3)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, ok_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 0
    end

    test "skips multiple responses accumulated from the 100 Hz loop",
         %{state: state, cmd_server: cmd_server} do
      # Simulate several cmd_move_joints responses sitting in the buffer
      for _ <- 1..10 do
        stale_move_response = Protocol.build_frame(0, 0x17, <<0x00>>)
        :gen_tcp.send(cmd_server, stale_move_response)
      end

      Process.sleep(10)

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

    test "ignores earlier responses during an actuator read",
         %{state: state, cmd_server: cmd_server} do
      # Pre-load buffer with stale data
      stale_response = Protocol.build_frame(0, 0x17, <<0x00>>)
      :gen_tcp.send(cmd_server, stale_response)
      Process.sleep(10)

      frame = Protocol.cmd_get_error(0)
      expected_response = Protocol.build_frame(0, 0x0F, <<0x00, 0x00>>)

      task =
        Task.async(fn ->
          {:ok, _data} = :gen_tcp.recv(cmd_server, 0, 2_000)
          :gen_tcp.send(cmd_server, expected_response)
        end)

      assert {:reply, {:ok, {0x0F, 0x00, <<0x00>>}, _rest}, _new_state} =
               command_exchange({:send_and_recv, frame}, state)

      Task.await(task, 2_000)
    end

    test "send_and_recv skips in-flight responses for other registers",
         %{state: state, cmd_server: cmd_server} do
      # An RS485 read racing the 100 Hz move stream: a move-ack (0x1D) lands
      # before the RS485 (0x7C) response. The reply must
      # be the 0x7C frame, not the move-ack.
      rs485_frame = Protocol.build_frame(0, 0x7C, <<0x0B, 0x01, 0x03>>)
      move_ack = Protocol.build_frame(0, 0x1D, <<0x00>>)

      rs485_response =
        Protocol.build_frame(0, 0x7C, <<0x00, 0x0B, 0x01, 0x03, 0x04, 0, 0, 0x0F, 0x42>>)

      task =
        Task.async(fn ->
          {:ok, _data} = :gen_tcp.recv(cmd_server, 0, 2_000)
          :gen_tcp.send(cmd_server, move_ack <> rs485_response)
        end)

      assert {:reply, {:ok, {0x7C, 0x00, <<0x0B, 0x01, 0x03, 0x04, _::binary>>}, <<>>},
              _new_state} =
               command_exchange({:send_and_recv, rs485_frame}, state)

      Task.await(task, 2_000)
    end

    test "send_and_recv reassembles a response split across TCP segments",
         %{state: state, cmd_server: cmd_server} do
      frame = Protocol.cmd_get_error(0)
      response = Protocol.build_frame(0, 0x0F, <<0x00, 0x00>>)
      <<first::binary-size(4), second::binary>> = response

      task =
        Task.async(fn ->
          {:ok, _data} = :gen_tcp.recv(cmd_server, 0, 2_000)
          :gen_tcp.send(cmd_server, first)
          Process.sleep(30)
          :gen_tcp.send(cmd_server, second)
        end)

      assert {:reply, {:ok, {0x0F, 0x00, <<0x00>>}, <<>>}, _new_state} =
               command_exchange({:send_and_recv, frame}, state)

      Task.await(task, 2_000)
    end

    test "send_and_recv times out when only foreign responses arrive",
         %{state: state, cmd_server: cmd_server} do
      frame = Protocol.build_frame(0, 0x7C, <<0x0B, 0x01, 0x03>>)
      move_ack = Protocol.build_frame(0, 0x1D, <<0x00>>)

      task =
        Task.async(fn ->
          {:ok, _data} = :gen_tcp.recv(cmd_server, 0, 2_000)
          :gen_tcp.send(cmd_server, move_ack)
        end)

      assert {:reply, {:error, :timeout}, _new_state} =
               command_exchange({:send_and_recv, frame, 150}, state)

      Task.await(task, 2_000)
    end
  end

  # ── handle_info(:tick) — control loop ────────────────────────────────────────

  describe "handle_info(:tick)" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()

      BB.Safety
      |> stub(:epoch, fn _robot -> {:ok, @epoch} end)

      # Healthy report feedback: the loop refuses to dispatch on a downed
      # report socket or stale last_report_at (see the freshness-gate tests).
      state =
        make_state(cmd_client, %{
          report_socket: :fake_report_socket,
          arm_epoch: @epoch,
          last_report_at: System.monotonic_time(:millisecond)
        })

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "skips joint moves while the report socket is down", %{
      state: state,
      cmd_server: cmd_server
    } do
      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, nil, @epoch})
      state = %{state | report_socket: nil}

      assert {:noreply, new_state} = Controller.handle_info(:tick, state)
      assert new_state.feedback_stale_logged
      assert is_integer(new_state.feedback_stale_since)
      assert {:error, :timeout} = recv_all(cmd_server, 50)
    end

    test "skips joint moves when the last report frame is stale", %{
      state: state,
      cmd_server: cmd_server
    } do
      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, nil, @epoch})
      state = %{state | last_report_at: System.monotonic_time(:millisecond) - 1_000}

      assert {:noreply, _new_state} = Controller.handle_info(:tick, state)
      assert {:error, :timeout} = recv_all(cmd_server, 50)
    end

    test "stops the controller after prolonged feedback loss with motion pending",
         %{state: state} do
      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.__struct__ == BB.Error.Protocol.Ufactory.ConnectionError
        assert error.reason == :report_feedback_loss
        :ok
      end)

      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, nil, @epoch})

      state = %{
        state
        | report_socket: nil,
          feedback_stale_since: System.monotonic_time(:millisecond) - 4_000
      }

      assert {:stop, %BB.Error.Protocol.Ufactory.ConnectionError{}, _state} =
               Controller.handle_info(:tick, state)
    end

    test "resumes dispatch once report feedback is fresh again", %{
      state: state,
      cmd_server: cmd_server
    } do
      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, nil, @epoch})

      stale = %{state | report_socket: nil}
      assert {:noreply, stale_state} = Controller.handle_info(:tick, stale)
      assert {:error, :timeout} = recv_all(cmd_server, 50)

      fresh = %{
        stale_state
        | report_socket: :fake_report_socket,
          arm_epoch: @epoch,
          last_report_at: System.monotonic_time(:millisecond)
      }

      assert {:noreply, resumed} = Controller.handle_info(:tick, fresh)
      assert resumed.feedback_stale_since == nil
      assert {:ok, data} = recv_all(cmd_server, 200)
      assert byte_size(data) > 0
    end

    test "sends cmd_move_joints when set_positions are pending and robot is armed",
         %{state: state, cmd_server: cmd_server} do
      # Write set_position for all 6 joints
      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, nil, @epoch})

      assert {:noreply, new_state} = Controller.handle_info(:tick, state)

      # A joint move frame should have been sent
      assert {:ok, data} = recv_all(cmd_server, 200)
      assert byte_size(data) > 0

      # Frame should be 47 bytes: 6-byte header + 1-byte reg + 10 fp32 params (40 bytes)
      assert byte_size(data) == 47

      # txn_id should have incremented
      assert new_state.txn_id == 1
    end

    test "honors the slowest pending velocity hint for the batch", %{
      state: state,
      cmd_server: cmd_server
    } do
      # Two hints (0.9 and 0.3 rad/s): the batch moves at the SLOWEST one —
      # a joint can be as slow as asked, never faster than allowed.
      :ets.insert(state.ets, {1, 0.0, 0.0, 0.5, 0.9, @epoch})
      :ets.insert(state.ets, {2, 0.0, 0.0, 0.5, 0.3, @epoch})
      for i <- 3..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, nil, @epoch})

      assert {:noreply, _new_state} = Controller.handle_info(:tick, state)

      assert {:ok, data} = recv_all(cmd_server, 200)
      positions = List.duplicate(0.5, 6)
      assert data == Protocol.cmd_move_joints(0, positions, 0.3, 3.0)
    end

    test "velocity hints are clamped to the model's maximum speed", %{
      state: state,
      cmd_server: cmd_server
    } do
      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, 100.0, @epoch})

      assert {:noreply, _new_state} = Controller.handle_info(:tick, state)

      assert {:ok, data} = recv_all(cmd_server, 200)
      max_speed = state.model_config.max_speed_rads
      positions = List.duplicate(0.5, 6)
      assert data == Protocol.cmd_move_joints(0, positions, max_speed, max_speed * 10.0)
    end

    test "limits the whole batch by the tightest active velocity and acceleration caps",
         %{state: state, cmd_server: cmd_server} do
      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 0.5, 1.0, @epoch})
      :ets.insert(state.ets, {{:rate_limits, 1}, {0.2, nil}})
      :ets.insert(state.ets, {{:rate_limits, 2}, {1.0, 0.7}})
      assert {:noreply, _} = Controller.handle_info(:tick, state)
      assert {:ok, data} = recv_all(cmd_server, 200)
      assert data == Protocol.cmd_move_joints(0, List.duplicate(0.5, 6), 0.2, 0.7)
    end

    test "does not send when no set_positions are pending", %{
      state: state,
      cmd_server: cmd_server
    } do
      # All set_position remain nil
      assert {:noreply, _new_state} = Controller.handle_info(:tick, state)

      assert {:error, :timeout} = recv_all(cmd_server, 50)
    end

    test "does not send when robot is not armed", %{state: state, cmd_server: cmd_server} do
      BB.Safety
      |> expect(:epoch, fn TestRobot -> :error end)

      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 1.0, nil, @epoch})

      assert {:noreply, _new_state} = Controller.handle_info(:tick, state)

      assert {:error, :timeout} = recv_all(cmd_server, 50)
    end

    test "uses current_position for joints where set_position is nil",
         %{state: state, cmd_server: cmd_server} do
      # Only joint 1 has a pending set_position; others have current from report
      :ets.insert(state.ets, {1, 0.1, 0.0, 0.5, nil, @epoch})

      for i <- 2..6, do: :ets.insert(state.ets, {i, 0.2, 0.0, nil, nil, nil})

      assert {:noreply, _new_state} = Controller.handle_info(:tick, state)

      # Should still send a joint move since joint 1 has set_position
      assert {:ok, data} = recv_all(cmd_server, 200)
      assert byte_size(data) == 47

      # Decode the commanded positions: joint 1 = its set_position, joints
      # 2–6 = their current positions (never a substituted default).
      <<_header::binary-6, _reg::8, params::binary>> = data
      positions = Protocol.decode_fp32s(params, 7)
      assert_in_delta Enum.at(positions, 0), 0.5, 1.0e-5
      for i <- 1..5, do: assert_in_delta(Enum.at(positions, i), 0.2, 1.0e-5)
    end

    test "skips the tick when any joint's current position is unknown",
         %{state: state, cmd_server: cmd_server} do
      # Joint 1 has a pending command, but joints 2–6 have neither a report
      # position nor a set_position (fresh ETS after a controller restart).
      # Sending would command those joints to a substituted default — an
      # uncommanded sweep on real hardware — so the tick must be skipped.
      :ets.insert(state.ets, {1, nil, nil, 0.5, nil, @epoch})

      assert {:noreply, new_state} = Controller.handle_info(:tick, state)
      assert new_state.move_skip_logged
      assert {:noreply, %{move_skip_logged: true}} = Controller.handle_info(:tick, new_state)
      assert {:error, :timeout} = recv_all(cmd_server, 50)
    end
  end

  # ── handle_info(:heartbeat) ──────────────────────────────────────────────────

  describe "handle_info(:heartbeat)" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "sends the heartbeat frame and polls error code over the command socket",
         %{state: state, cmd_server: cmd_server} do
      # Respond to the GET_ERROR poll with a zero error/warn code
      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 0x00, 0x00>>

      spawn_link(fn ->
        # Wait for heartbeat + error poll frames to arrive
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.txn_id == 2
    end

    test "still finds the GET_ERROR reply behind an in-flight stale response",
         %{state: state, cmd_server: cmd_server} do
      # A response to the heartbeat (or a recent move frame) can land after
      # the poll is sent but before its reply; the scanner must walk past
      # it rather than dropping the fault-detection cycle.
      stale = Protocol.build_frame(0, 0x0D, <<0x00, 0x02>>)
      error_response = <<0, 1, 0, 2, 0, 4, 0x0F, 0x00, 22, 0x00>>

      BB
      |> stub(:publish, fn _robot, _path, _msg -> :ok end)

      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.error_code == 22
        :ok
      end)

      spawn_link(fn ->
        {:ok, _data} = recv_at_least(cmd_server, 7 + 7, 1_000)
        :gen_tcp.send(cmd_server, stale <> error_response)
      end)

      assert {:noreply, new_state} = heartbeat_exchange(state)
      assert new_state.last_error_code == 22
    end
  end

  # ── Command socket failure ───────────────────────────────────────────────────
  #
  describe "command socket failure" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      # Close both ends so every send on cmd_client fails.
      :gen_tcp.close(cmd_server)
      :gen_tcp.close(cmd_client)

      %{state: state}
    end

    test "a socket reset is reported even without a pending call", %{state: state} do
      expect(BB.Safety, :report_error, fn TestRobot,
                                          [:xarm],
                                          %ConnectionError{reason: :econnreset} ->
        :ok
      end)

      assert {:stop, %ConnectionError{reason: :econnreset}, _} =
               Controller.handle_info({:tcp_error, state.cmd_socket, :econnreset}, state)
    end

    test "a failed synchronous read replies to its caller and stops", %{state: state} do
      expect(BB.Safety, :report_error, fn TestRobot, [:xarm], %ConnectionError{} -> :ok end)
      request = {:send_and_recv, Protocol.cmd_get_error(0)}

      assert {:stop, %ConnectionError{reason: reason}, {:error, reason}, _} =
               Controller.handle_call(request, {self(), make_ref()}, state)
    end

    test "a closed command socket prevents motion even with a current epoch", %{state: state} do
      BB.Safety
      |> expect(:epoch, fn TestRobot -> {:ok, @epoch} end)
      |> expect(:report_error, fn TestRobot, [:xarm], %ConnectionError{} -> :ok end)

      state = %{state | arm_epoch: @epoch}
      :ets.insert(state.ets, {:arm_epoch, @epoch})
      request = {:send_motion, @epoch, Protocol.cmd_gripper_position(0, 100)}

      assert {:stop, %ConnectionError{reason: reason}, {:error, reason}, _} =
               Controller.handle_call(request, {self(), make_ref()}, state)

      assert [{:arm_epoch, nil}] = :ets.lookup(state.ets, :arm_epoch)
    end

    test "disarm still closes the gate when the stop write fails", %{state: state} do
      expect(BB.Safety, :report_error, fn TestRobot, [:xarm], %ConnectionError{} -> :ok end)
      {:ok, transition} = Transition.new(:armed, from: :armed, to: :disarmed)
      state = %{state | arm_epoch: @epoch}

      assert {:stop, %ConnectionError{}, %{arm_epoch: nil}} =
               Controller.handle_info({:bb, [:state_machine], transition}, state)

      assert [{:arm_epoch, nil}] = :ets.lookup(state.ets, :arm_epoch)
    end

    test "shutdown on a dead connection abandons the remaining disable writes", %{state: state} do
      state = %{
        state
        | arm_epoch: @epoch,
          arm_frames: [gripper: [Protocol.cmd_gripper_enable(0, true)]]
      }

      assert :ok = Controller.terminate(:shutdown, state)
    end

    test "heartbeat send failure stops the controller and reports to safety", %{state: state} do
      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], error ->
        assert error.__struct__ == BB.Error.Protocol.Ufactory.ConnectionError
        :ok
      end)

      assert {:stop, %BB.Error.Protocol.Ufactory.ConnectionError{}, _state} =
               heartbeat_exchange(state)
    end

    test "joint-move send failure stops the controller", %{state: state} do
      BB.Safety
      |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      |> expect(:report_error, fn TestRobot, [:xarm], _error -> :ok end)

      state = %{
        state
        | report_socket: :fake_report_socket,
          arm_epoch: @epoch,
          last_report_at: System.monotonic_time(:millisecond)
      }

      for i <- 1..6, do: :ets.insert(state.ets, {i, 0.0, 0.0, 1.0, nil, @epoch})

      assert {:stop, %BB.Error.Protocol.Ufactory.ConnectionError{}, _state} =
               Controller.handle_info(:tick, state)
    end

    test "arm-sequence send failure stops the controller", %{state: state} do
      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], _error -> :ok end)

      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)

      assert {:stop, %BB.Error.Protocol.Ufactory.ConnectionError{}, _state} =
               deliver_arm({:bb, [:state_machine], msg}, state, @epoch)
    end

    test "send_command call replies with the error and stops", %{state: state} do
      BB.Safety
      |> expect(:report_error, fn TestRobot, [:xarm], _error -> :ok end)

      frame = Protocol.cmd_gripper_position(0, 100)

      assert {:stop, %BB.Error.Protocol.Ufactory.ConnectionError{}, {:error, _reason}, _state} =
               Controller.handle_call({:send_command, frame}, {self(), make_ref()}, state)
    end
  end

  describe "send_and_recv timeout is not fatal" do
    test "replies {:error, :timeout} without stopping" do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      frame = Protocol.cmd_get_error(0)

      # Server never responds; a slow arm must not kill the controller.
      assert {:reply, {:error, :timeout}, _state} =
               command_exchange({:send_and_recv, frame, 50}, state)
    end
  end

  # ── terminate/2 ──────────────────────────────────────────────────────────────

  describe "terminate/2" do
    test "cancels the loop and closes both sockets" do
      {cmd_client, cmd_server} = tcp_pair()
      {report_client, report_server} = tcp_pair()

      state =
        make_state(cmd_client, %{
          report_socket: report_client,
          loop: BB.Loop.new(%{robot: TestRobot, path: [:xarm]}, clock: {:rate, 100})
        })

      assert :ok = Controller.terminate(:shutdown, state)

      assert :erlang.port_info(cmd_client) == :undefined
      assert :erlang.port_info(report_client) == :undefined

      :gen_tcp.close(cmd_server)
      :gen_tcp.close(report_server)
    end

    test "tolerates a state with no report socket" do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      assert :ok = Controller.terminate(:shutdown, state)
      assert :erlang.port_info(cmd_client) == :undefined

      :gen_tcp.close(cmd_server)
    end
  end

  # ── handle_call({:register_arm_frames, label, frames}) ──────────────────────

  describe "handle_call({:register_arm_frames, label, frames})" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client, %{arm_epoch: @epoch})

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "stores frames without sending when the robot is not armed",
         %{state: state, cmd_server: cmd_server} do
      BB.Safety
      |> expect(:epoch, fn TestRobot -> :error end)

      frame = Protocol.cmd_gripper_enable(0, true)

      assert {:reply, :ok, new_state} =
               Controller.handle_call(
                 {:register_arm_frames, :gripper, [frame]},
                 {self(), make_ref()},
                 state
               )

      assert new_state.arm_frames == [gripper: [frame]]
      assert {:error, :timeout} = recv_all(cmd_server, 50)
    end

    test "sends frames immediately when the robot is already armed",
         %{state: state, cmd_server: cmd_server} do
      BB.Safety
      |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)

      frame = Protocol.cmd_gripper_enable(0, true)

      assert {:reply, :ok, _new_state} =
               Controller.handle_call(
                 {:register_arm_frames, :gripper, [frame]},
                 {self(), make_ref()},
                 state
               )

      assert {:ok, data} = recv_all(cmd_server, 200)
      assert data == frame
    end

    test "replies with the error when an armed-time send fails",
         %{state: state, cmd_server: cmd_server} do
      BB.Safety
      |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      |> expect(:report_error, fn TestRobot, [:xarm], _error -> :ok end)

      :gen_tcp.close(cmd_server)
      :gen_tcp.close(state.cmd_socket)

      frame = Protocol.cmd_gripper_enable(0, true)

      # The accessory must not be told :ok when its enable frames never
      # reached the arm; the controller still stops (dead command socket).
      assert {:stop, %BB.Error.Protocol.Ufactory.ConnectionError{}, {:error, _reason}, _state} =
               Controller.handle_call(
                 {:register_arm_frames, :gripper, [frame]},
                 {self(), make_ref()},
                 state
               )
    end

    test "re-registration under the same label replaces the previous frames",
         %{state: state} do
      BB.Safety
      |> stub(:epoch, fn TestRobot -> :error end)

      frame_a = Protocol.cmd_gripper_enable(0, true)
      frame_b = Protocol.cmd_gripper_enable(0, false)

      {:reply, :ok, state} =
        Controller.handle_call(
          {:register_arm_frames, :gripper, [frame_a]},
          {self(), make_ref()},
          state
        )

      {:reply, :ok, state} =
        Controller.handle_call(
          {:register_arm_frames, :gripper, [frame_b]},
          {self(), make_ref()},
          state
        )

      assert state.arm_frames == [gripper: [frame_b]]
    end

    test "registered frames are sent at the end of the arm sequence",
         %{state: state, cmd_server: cmd_server} do
      accessory_frame = Protocol.cmd_gripper_enable(0, true)
      state = %{state | arm_frames: [gripper: [accessory_frame]]}

      state = %{state | arm_epoch: nil}
      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)

      assert {:noreply, new_state} = deliver_arm({:bb, [:state_machine], msg}, state, @epoch)

      expected =
        Protocol.cmd_clean_error(0) <>
          Protocol.cmd_enable(1, true) <>
          Protocol.cmd_set_mode(2, 0) <>
          Protocol.cmd_set_state(3, 0) <>
          Protocol.cmd_gripper_enable(4, true)

      assert {:ok, data} = recv_at_least(cmd_server, byte_size(expected))
      assert data == expected
      assert new_state.txn_id == 5
    end
  end

  # ── handle_info(state machine) ───────────────────────────────────────────────

  describe "handle_info(state machine transition)" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "a revoked transition invalidates local permission and queued activation", %{
      state: state
    } do
      expect(BB.Safety, :epoch, fn TestRobot -> :error end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)
      state = %{state | pending_arm: make_ref(), arm_epoch: @epoch}

      assert {:noreply, %{pending_arm: nil, arm_epoch: nil}} =
               Controller.handle_info({:bb, [:state_machine], msg}, state)

      assert [{:arm_epoch, nil}] = :ets.lookup(state.ets, :arm_epoch)
    end

    test "ignores unrelated messages but propagates abnormal linked exits", %{state: state} do
      assert {:noreply, ^state} = Controller.handle_info(:unrelated, state)
      assert {:noreply, ^state} = Controller.handle_info({:EXIT, self(), :normal}, state)

      assert {:stop, {:linked_process_exit, :reader_failed}, ^state} =
               Controller.handle_info({:EXIT, self(), :reader_failed}, state)
    end

    test "sends clean_error + enable + set_mode(0) + set_state(0) on transition to :armed",
         %{state: state, cmd_server: cmd_server} do
      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)
      bb_msg = {:bb, [:state_machine], msg}

      assert {:noreply, new_state} = deliver_arm(bb_msg, state, @epoch)

      clean_frame = Protocol.cmd_clean_error(0)
      enable_frame = Protocol.cmd_enable(1, true)
      mode_frame = Protocol.cmd_set_mode(2, 0)
      state_frame = Protocol.cmd_set_state(3, 0)

      expected =
        clean_frame <> enable_frame <> mode_frame <> state_frame

      assert {:ok, data} = recv_at_least(cmd_server, byte_size(expected))
      assert data == expected

      # txn_id advances by 4 (one per frame sent)
      assert new_state.txn_id == 4
    end

    test "skips clean_error when auto_clear_errors is false",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | auto_clear_errors: false}
      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)
      bb_msg = {:bb, [:state_machine], msg}

      assert {:noreply, new_state} = deliver_arm(bb_msg, state, @epoch)

      enable_frame = Protocol.cmd_enable(0, true)
      mode_frame = Protocol.cmd_set_mode(1, 0)
      state_frame = Protocol.cmd_set_state(2, 0)

      expected = enable_frame <> mode_frame <> state_frame

      assert {:ok, data} = recv_at_least(cmd_server, byte_size(expected))
      assert data == expected

      assert new_state.txn_id == 3
    end

    test "sends cmd_stop on transition away from :armed when disarm_action is :stop",
         %{state: state, cmd_server: cmd_server} do
      {:ok, msg} = Transition.new(:armed, from: :armed, to: :disarmed)
      bb_msg = {:bb, [:state_machine], msg}

      assert {:noreply, new_state} = Controller.handle_info(bb_msg, state)

      assert {:ok, data} = recv_all(cmd_server, 200)
      assert data == Protocol.cmd_stop(0)
      assert new_state.txn_id == 1
    end

    test "sends cmd_enable(false) on transition away from :armed when disarm_action is :hold",
         %{state: state, cmd_server: cmd_server} do
      state = %{state | disarm_action: :hold}

      {:ok, msg} = Transition.new(:armed, from: :armed, to: :disarmed)
      bb_msg = {:bb, [:state_machine], msg}

      assert {:noreply, _new_state} = Controller.handle_info(bb_msg, state)

      assert {:ok, data} = recv_all(cmd_server, 200)
      assert data == Protocol.cmd_enable(0, false)
    end
  end

  # ── handle_call({:send_command, frame}) ──────────────────────────────────────

  describe "handle_call({:send_command, frame})" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "sends frame over command socket and returns :ok",
         %{state: state, cmd_server: cmd_server} do
      frame = Protocol.cmd_gripper_position(1, 420)

      assert {:reply, :ok, new_state} =
               Controller.handle_call({:send_command, frame}, {self(), make_ref()}, state)

      assert {:ok, data} = recv_all(cmd_server, 200)
      assert data == Protocol.cmd_gripper_position(0, 420)
      assert new_state.txn_id == 1
    end

    test "increments txn_id on each send", %{state: state} do
      frame = Protocol.cmd_get_ft_data(0)

      {:reply, :ok, state1} =
        Controller.handle_call({:send_command, frame}, {self(), make_ref()}, state)

      {:reply, :ok, state2} =
        Controller.handle_call({:send_command, frame}, {self(), make_ref()}, state1)

      assert state2.txn_id == 2
    end
  end

  # ── handle_call({:send_and_recv, frame}) ────────────────────────────────────

  describe "handle_call({:send_and_recv, frame})" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()
      state = make_state(cmd_client)

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "sends frame, receives response, and returns parsed result",
         %{state: state, cmd_server: cmd_server} do
      frame = Protocol.cmd_get_error(0)

      task =
        Task.async(fn ->
          {:ok, data} = :gen_tcp.recv(cmd_server, 0, 2_000)
          response = Protocol.build_frame(0, 0x0F, <<0x00, 0x00>>)
          :gen_tcp.send(cmd_server, response)
          data
        end)

      assert {:reply, {:ok, {0x0F, 0x00, <<0x00>>}, _rest}, new_state} =
               command_exchange({:send_and_recv, frame}, state)

      Task.await(task, 2_000)
      assert new_state.txn_id == 1
    end

    test "supports custom timeout via 3-element tuple",
         %{state: state, cmd_server: cmd_server} do
      frame = Protocol.cmd_get_error(0)

      task =
        Task.async(fn ->
          {:ok, _data} = :gen_tcp.recv(cmd_server, 0, 2_000)
          response = Protocol.build_frame(0, 0x0F, <<0x00, 0x00>>)
          :gen_tcp.send(cmd_server, response)
        end)

      assert {:reply, {:ok, {0x0F, 0x00, _params}, _rest}, _new_state} =
               command_exchange({:send_and_recv, frame, 10_000}, state)

      Task.await(task, 2_000)
    end
  end

  # ── handle_call(:get_ets) ────────────────────────────────────────────────────

  describe "handle_call(:get_ets)" do
    test "returns the ETS table reference" do
      {cmd_client, _cmd_server} = tcp_pair()
      state = make_state(cmd_client)
      on_exit(fn -> :gen_tcp.close(cmd_client) end)

      assert {:reply, ets, ^state} =
               Controller.handle_call(:get_ets, {self(), make_ref()}, state)

      assert ets == state.ets
    end
  end

  # ── txn_id rollover ───────────────────────────────────────────────────────────

  describe "txn_id rollover" do
    setup do
      {cmd_client, cmd_server} = tcp_pair()

      BB.Safety
      |> stub(:epoch, fn _robot -> {:ok, @epoch} end)

      state = make_state(cmd_client, %{txn_id: 65_535})

      on_exit(fn ->
        :gen_tcp.close(cmd_client)
        :gen_tcp.close(cmd_server)
      end)

      %{state: state, cmd_server: cmd_server}
    end

    test "wraps txn_id from 65535 to 0", %{state: state, cmd_server: cmd_server} do
      frame = Protocol.cmd_get_ft_data(0)

      assert {:reply, :ok, new_state} =
               Controller.handle_call({:send_command, frame}, {self(), make_ref()}, state)

      assert new_state.txn_id == 0
      assert {:ok, _data} = recv_all(cmd_server, 200)
    end
  end
end
