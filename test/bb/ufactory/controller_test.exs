# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ControllerTest do
  use ExUnit.Case, async: false
  use Mimic

  import Bitwise

  alias BB.Error.Protocol.Ufactory.CommandFailed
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

  setup :verify_on_exit!

  setup do
    start_supervised!({Registry, keys: :unique, name: TestRobot.Registry})
    :ok
  end

  # ── TCP socket pair helper ───────────────────────────────────────────────────
  # Creates two connected TCP sockets over the loopback interface.
  # `client` is the controller's end; `server` is the test's end.
  defp tcp_pair(active \\ false) do
    {:ok, listen} =
      :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

    {:ok, port} = :inet.port(listen)
    {:ok, client} = :gen_tcp.connect(~c"127.0.0.1", port, [:binary, active: active, packet: :raw])
    {:ok, server} = :gen_tcp.accept(listen, 1_000)
    :gen_tcp.close(listen)
    {client, server}
  end

  defp deliver_report(bytes, state) do
    times = {System.monotonic_time(:nanosecond), System.system_time(:nanosecond)}
    Controller.handle_info({:report_bytes, state.report_socket, bytes, times}, state)
  end

  defp heartbeat_exchange(state) do
    case Controller.handle_info(:heartbeat, state) do
      {:noreply, state} -> {:noreply, pump_responses(state)}
      stopped -> stopped
    end
  end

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

  defp pump_responses(%{pending: pending} = state) when map_size(pending) == 0, do: state

  defp pump_responses(state) do
    :ok = :inet.setopts(state.cmd_socket, active: true)

    receive do
      {:tcp, _, _} = msg ->
        {:noreply, state} = Controller.handle_info(msg, state)
        pump_responses(state)

      {:timeout, _, {:command_timeout, _}} = msg ->
        {:noreply, state} = Controller.handle_info(msg, state)
        pump_responses(state)
    after
      2000 -> flunk("missing command reply or timeout")
    end
  end

  # Receives all pending bytes from `socket` within `timeout_ms`.
  defp recv_all(socket, timeout_ms) do
    :gen_tcp.recv(socket, 0, timeout_ms)
  end

  # Accumulates TCP data until at least `min_bytes` have arrived or `timeout_ms` elapses.
  defp recv_at_least(socket, min_bytes, timeout_ms \\ 500) do
    recv_at_least(socket, min_bytes, timeout_ms, <<>>)
  end

  defp recv_at_least(_socket, min_bytes, _timeout_ms, acc)
       when byte_size(acc) >= min_bytes do
    {:ok, acc}
  end

  defp recv_at_least(socket, min_bytes, timeout_ms, acc) do
    case :gen_tcp.recv(socket, 0, timeout_ms) do
      {:ok, data} -> recv_at_least(socket, min_bytes, timeout_ms, acc <> data)
      {:error, _reason} when acc != <<>> -> {:ok, acc}
      {:error, reason} -> {:error, reason}
    end
  end

  # ── Report frame helpers ─────────────────────────────────────────────────────

  defp fp32s(floats), do: for(f <- floats, into: <<>>, do: <<f::float-little-32>>)

  defp build_87_byte_frame(opts \\ []) do
    state = Keyword.get(opts, :state, 0)
    mode = Keyword.get(opts, :mode, 0)
    cmd_count = Keyword.get(opts, :cmd_count, 0)
    angles = Keyword.get(opts, :angles, List.duplicate(0.0, 7))
    pose = Keyword.get(opts, :pose, List.duplicate(0.0, 6))
    torques = Keyword.get(opts, :torques, List.duplicate(0.0, 7))

    state_mode = mode <<< 4 ||| (state &&& 0x0F)
    payload = <<state_mode::8, cmd_count::16>> <> fp32s(angles) <> fp32s(pose) <> fp32s(torques)
    frame_length = byte_size(payload) + 4
    <<frame_length::32>> <> payload
  end

  # Builds a 135-byte real-time report frame that includes ft_filtered and ft_raw
  # fields (bytes 87–110 and 111–134 respectively). This is the format sent by the
  # arm when the F/T sensor is enabled.
  defp build_135_byte_frame(opts) do
    state = Keyword.get(opts, :state, 0)
    mode = Keyword.get(opts, :mode, 0)
    cmd_count = Keyword.get(opts, :cmd_count, 0)
    angles = Keyword.get(opts, :angles, List.duplicate(0.0, 7))
    pose = Keyword.get(opts, :pose, List.duplicate(0.0, 6))
    torques = Keyword.get(opts, :torques, List.duplicate(0.0, 7))
    ft_filtered = Keyword.get(opts, :ft_filtered, List.duplicate(0.0, 6))
    ft_raw = Keyword.get(opts, :ft_raw, List.duplicate(0.0, 6))

    state_mode = mode <<< 4 ||| (state &&& 0x0F)

    payload =
      <<state_mode::8, cmd_count::16>> <>
        fp32s(angles) <>
        fp32s(pose) <>
        fp32s(torques) <>
        fp32s(ft_filtered) <>
        fp32s(ft_raw)

    frame_length = byte_size(payload) + 4
    <<frame_length::32>> <> payload
  end

  # ── Shared state builder ─────────────────────────────────────────────────────

  defp make_state(cmd_socket, extra \\ %{}) do
    ets = :ets.new(:test_controller_ets, [:public, :set])
    # Pre-populate 6-joint rows (xarm6)
    for i <- 1..6, do: :ets.insert(ets, {i, nil, nil, nil, nil, nil})
    :ets.insert(ets, {:arm, 0, 0, nil})

    base = %{
      bb: %{robot: TestRobot, path: [:xarm]},
      host: "127.0.0.1",
      port: 502,
      report_port: 30_003,
      model_config: %{joints: 6, max_speed_rads: :math.pi(), limits: []},
      controller_name: :xarm,
      loop: BB.Loop.new(%{robot: TestRobot, path: [:xarm]}, clock: {:rate, 100}),
      heartbeat_ref: nil,
      heartbeat_interval_ms: 1_000,
      disarm_action: :stop,
      cmd_socket: cmd_socket,
      report_socket: nil,
      buffer: <<>>,
      command_buffer: <<>>,
      pending: %{},
      polled_codes: {0, 0},
      ets: ets,
      txn_id: 0,
      last_error_code: 0,
      last_arm_status: nil,
      reconnect_attempts: 0,
      report_reconnect_pending: false,
      move_skip_logged: false,
      last_report_at: nil,
      last_wrench_at: nil,
      last_sample_ns: nil,
      feedback_stale_since: nil,
      feedback_stale_logged: false,
      report_stale_ms: 250,
      feedback_loss_fatal_ms: 3_000,
      arm_frames: [],
      arm_epoch: nil,
      pending_arm: nil,
      blocked_epoch: nil,
      hardware_fault_action: :latch,
      tcp_offset: nil,
      tcp_load: nil,
      reduced_mode: false,
      reduced_tcp_speed: nil,
      reduced_joint_speed: nil,
      reduced_joint_ranges: nil,
      tcp_boundary: nil,
      fence_on: false,
      auto_clear_errors: true,
      error_report_grace_ms: 3_000,
      error_report_grace_until: nil,
      ignore_error_codes: []
    }

    Map.merge(base, extra)
  end

  defp deliver_arm(event, state) do
    assert {:noreply, %{pending_arm: token} = waiting} = Controller.handle_info(event, state)
    assert_receive {:activate_arm, ^token, @epoch} = activate
    Controller.handle_info(activate, waiting)
  end

  # Starts stub TCP listeners for both cmd and report ports, calls Controller.init/1
  # with `extra_opts`, and returns all bytes received by the cmd server during init.
  #
  # The loopback peer records writes and answers fence verification requests.
  defp init_for_config_test(extra_opts, readback \\ {-400, 400, -400, 400, 0, 800}) do
    {:ok, cmd_listen} =
      :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

    {:ok, cmd_port} = :inet.port(cmd_listen)

    {:ok, report_listen} =
      :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

    {:ok, report_port} = :inet.port(report_listen)

    cmd_accept_task =
      Task.async(fn ->
        {:ok, server} = :gen_tcp.accept(cmd_listen, 2_000)
        record_config(server, readback, <<>>)
      end)

    Task.start(fn -> :gen_tcp.accept(report_listen, 2_000) end)

    BB
    |> stub(:subscribe, fn _robot, _path -> :ok end)

    BB.Safety
    |> stub(:register, fn _module, _opts -> :ok end)

    base_opts = [
      bb: %{robot: TestRobot, path: [:xarm]},
      host: "127.0.0.1",
      port: cmd_port,
      report_port: report_port,
      model: :xarm6
    ]

    result = Controller.init(base_opts ++ extra_opts)

    case result do
      {:ok, state} -> Controller.terminate(:normal, state)
      _ -> :ok
    end

    received = Task.await(cmd_accept_task)
    :gen_tcp.close(cmd_listen)
    :gen_tcp.close(report_listen)

    case result do
      {:ok, _} -> received
      {:stop, reason} -> {:stop, reason, received}
    end
  end

  defp record_config(socket, readback, bytes) do
    case :gen_tcp.recv(socket, 6, 1000) do
      {:ok, <<id::16, 2::16, size::16>> = header} ->
        {:ok, <<register, _::binary>> = body} = :gen_tcp.recv(socket, size, 1000)

        case register do
          0x35 ->
            {xmin, xmax, ymin, ymax, zmin, zmax} = readback

            params =
              <<0, 0, xmax::signed-16, xmin::signed-16, ymax::signed-16, ymin::signed-16,
                zmax::signed-16, zmin::signed-16, 0::64>>

            :gen_tcp.send(socket, Protocol.build_frame(id, register, params))

          reg when reg in [0x34, 0x3B] ->
            :gen_tcp.send(socket, Protocol.build_frame(id, register, <<0>>))

          _ ->
            :ok
        end

        record_config(socket, readback, bytes <> header <> body)

      {:error, _} ->
        bytes
    end
  end

  # ── disarm/1 ────────────────────────────────────────────────────────────────

  describe "disarm/1" do
    test "matches a fragmented stop acknowledgement by transaction and register" do
      assert :ok =
               disarm_exchange(:stop, fn socket ->
                 assert {:ok, data} = recv_at_least(socket, 8)
                 assert data == Protocol.cmd_stop(0)
                 :ok = :gen_tcp.send(socket, <<9::16, 2::16, 2::16, 0x0C, 0, 0::16, 2::16>>)
                 :ok = :gen_tcp.send(socket, <<2::16, 0x0C, 0x10>>)
               end)
    end

    test "matches the disable acknowledgement for hold" do
      assert :ok =
               disarm_exchange(:hold, fn socket ->
                 frame = Protocol.cmd_enable(0, false)
                 assert {:ok, ^frame} = recv_at_least(socket, byte_size(frame))
                 :gen_tcp.send(socket, <<0::16, 2::16, 2::16, 0x0B, 0>>)
               end)
    end

    test "confirms an unacknowledged hold from a fresh normal motor report" do
      {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false])
      {:ok, port} = :inet.port(listener)

      report_task =
        Task.async(fn ->
          {:ok, report_socket} = :gen_tcp.accept(listener, 1_000)
          <<_size::32, base::binary>> = build_87_byte_frame()
          # The two high bits do not correspond to joints on an xArm6.
          :gen_tcp.send(report_socket, <<133::32, base::binary, 0, 0xC0, 0::352>>)
        end)

      assert :ok =
               disarm_exchange(:hold, [normal_report_port: port], fn socket ->
                 frame = Protocol.cmd_enable(0, false)
                 assert {:ok, ^frame} = recv_at_least(socket, byte_size(frame))
                 :ok
               end)

      assert :ok = Task.await(report_task)
      :gen_tcp.close(listener)
    end

    test "checks stopped state when the arm returns an existing error" do
      assert :ok =
               disarm_exchange(:stop, fn socket ->
                 assert {:ok, _stop} = recv_at_least(socket, 8)
                 :ok = :gen_tcp.send(socket, <<0::16, 2::16, 2::16, 0x0C, 0x40>>)
                 request = Protocol.build_frame(1, 0x0D, <<>>)
                 assert {:ok, ^request} = recv_at_least(socket, byte_size(request))
                 :gen_tcp.send(socket, <<1::16, 2::16, 3::16, 0x0D, 0x40, 4>>)
               end)
    end

    test "reports an unconfirmed stop when a wrong transaction is followed by a ready state" do
      assert {:error, %CommandFailed{operation: :disarm, reason: {:stop_unconfirmed, _, _}}} =
               disarm_exchange(:stop, fn socket ->
                 assert {:ok, _stop} = recv_at_least(socket, 8)
                 :ok = :gen_tcp.send(socket, <<3::16, 2::16, 2::16, 0x0C, 0>>)
                 assert {:ok, _get_state} = recv_at_least(socket, 7, 1_000)
                 :gen_tcp.send(socket, <<1::16, 2::16, 3::16, 0x0D, 0, 0>>)
               end)
    end

    test "reports connection failure" do
      {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false])
      {:ok, port} = :inet.port(listener)
      :ok = :gen_tcp.close(listener)

      assert {:error, %CommandFailed{operation: :disarm, reason: {:connect, :econnrefused}}} =
               Controller.disarm(host: "127.0.0.1", port: port)
    end
  end

  defp disarm_exchange(action, readback_opts \\ [], exchange) do
    {:ok, listen} = :gen_tcp.listen(0, [:binary, active: false])
    {:ok, port} = :inet.port(listen)

    task =
      Task.async(fn ->
        {:ok, socket} = :gen_tcp.accept(listen, 1_000)
        :ok = exchange.(socket)
        :gen_tcp.close(socket)
      end)

    opts = [host: "127.0.0.1", port: port, disarm_action: action] ++ readback_opts
    result = Controller.disarm(opts)
    :ok = Task.await(task, 2_000)
    :ok = :gen_tcp.close(listen)
    result
  end

  # ── init/1 ──────────────────────────────────────────────────────────────────

  describe "init/1" do
    setup do
      BB
      |> stub(:subscribe, fn _robot, _path -> :ok end)

      BB.Safety
      |> stub(:register, fn _module, _opts -> :ok end)

      :ok
    end

    test "connects to both TCP sockets and returns :ok state" do
      # Start stub servers for both the command and report ports
      {:ok, cmd_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, cmd_port} = :inet.port(cmd_listen)

      {:ok, report_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, report_port} = :inet.port(report_listen)

      # Accept connections asynchronously
      cmd_task = Task.async(fn -> :gen_tcp.accept(cmd_listen, 2_000) end)
      report_task = Task.async(fn -> :gen_tcp.accept(report_listen, 2_000) end)

      opts = [
        bb: %{robot: TestRobot, path: [:xarm]},
        host: "127.0.0.1",
        port: cmd_port,
        report_port: report_port,
        model: :xarm6
      ]

      assert {:ok, state} = Controller.init(opts)

      assert {:ok, _} = Task.await(cmd_task, 2_000)
      assert {:ok, _} = Task.await(report_task, 2_000)

      assert state.controller_name == :xarm
      assert state.cmd_socket != nil
      assert state.report_socket != nil
      assert state.buffer == <<>>
      assert state.txn_id == 0
      assert state.last_error_code == 0

      :gen_tcp.close(state.cmd_socket)
      :gen_tcp.close(state.report_socket)
      :gen_tcp.close(cmd_listen)
      :gen_tcp.close(report_listen)
    end

    test "populates ETS with joint rows for the model" do
      {:ok, cmd_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, cmd_port} = :inet.port(cmd_listen)

      {:ok, report_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, report_port} = :inet.port(report_listen)

      Task.start(fn -> :gen_tcp.accept(cmd_listen, 2_000) end)
      Task.start(fn -> :gen_tcp.accept(report_listen, 2_000) end)

      opts = [
        bb: %{robot: TestRobot, path: [:xarm]},
        host: "127.0.0.1",
        port: cmd_port,
        report_port: report_port,
        model: :xarm6
      ]

      assert {:ok, state} = Controller.init(opts)

      # xArm6 has 6 joints
      for i <- 1..6 do
        assert [{^i, nil, nil, nil, nil, nil}] = :ets.lookup(state.ets, i)
      end

      assert [{:arm, 0, 0, nil}] = :ets.lookup(state.ets, :arm)

      :gen_tcp.close(state.cmd_socket)
      :gen_tcp.close(state.report_socket)
      :gen_tcp.close(cmd_listen)
      :gen_tcp.close(report_listen)
    end

    test "registers with safety system" do
      {:ok, cmd_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, cmd_port} = :inet.port(cmd_listen)

      {:ok, report_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, report_port} = :inet.port(report_listen)

      Task.start(fn -> :gen_tcp.accept(cmd_listen, 2_000) end)
      Task.start(fn -> :gen_tcp.accept(report_listen, 2_000) end)

      BB.Safety
      |> expect(:register, fn Controller, opts ->
        assert Keyword.get(opts, :robot) == TestRobot
        assert Keyword.get(opts, :path) == [:xarm]
        :ok
      end)

      opts = [
        bb: %{robot: TestRobot, path: [:xarm]},
        host: "127.0.0.1",
        port: cmd_port,
        report_port: report_port
      ]

      assert {:ok, state} = Controller.init(opts)

      :gen_tcp.close(state.cmd_socket)
      :gen_tcp.close(state.report_socket)
      :gen_tcp.close(cmd_listen)
      :gen_tcp.close(report_listen)
    end

    test "subscribes to state machine transitions" do
      {:ok, cmd_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, cmd_port} = :inet.port(cmd_listen)

      {:ok, report_listen} =
        :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

      {:ok, report_port} = :inet.port(report_listen)

      Task.start(fn -> :gen_tcp.accept(cmd_listen, 2_000) end)
      Task.start(fn -> :gen_tcp.accept(report_listen, 2_000) end)

      BB
      |> expect(:subscribe, fn TestRobot, [:state_machine] -> :ok end)

      opts = [
        bb: %{robot: TestRobot, path: [:xarm]},
        host: "127.0.0.1",
        port: cmd_port,
        report_port: report_port
      ]

      assert {:ok, state} = Controller.init(opts)

      :gen_tcp.close(state.cmd_socket)
      :gen_tcp.close(state.report_socket)
      :gen_tcp.close(cmd_listen)
      :gen_tcp.close(report_listen)
    end

    test "stops with reason when command TCP connection fails" do
      # Use a port that nobody is listening on
      opts = [
        bb: %{robot: TestRobot, path: [:xarm]},
        host: "127.0.0.1",
        port: 1,
        report_port: 30_003
      ]

      assert {:stop, _reason} = Controller.init(opts)
    end
  end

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
      assert {:noreply, new_state} = deliver_arm(bb_msg, state)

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

      assert {:noreply, new_state} = deliver_arm(bb_msg, state)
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
               deliver_arm({:bb, [:state_machine], msg}, state)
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

      assert {:noreply, new_state} = deliver_arm({:bb, [:state_machine], msg}, state)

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

    test "sends clean_error + enable + set_mode(0) + set_state(0) on transition to :armed",
         %{state: state, cmd_server: cmd_server} do
      BB.Safety |> stub(:epoch, fn TestRobot -> {:ok, @epoch} end)
      {:ok, msg} = Transition.new(:disarmed, from: :disarmed, to: :armed)
      bb_msg = {:bb, [:state_machine], msg}

      assert {:noreply, new_state} = deliver_arm(bb_msg, state)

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

      assert {:noreply, new_state} = deliver_arm(bb_msg, state)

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

  # ── apply_hardware_config (via init/1) ───────────────────────────────────────

  describe "hardware config options applied during init/1" do
    test "sends cmd_set_tcp_offset when tcp_offset is provided" do
      offset = {0.0, 0.0, 172.0, 0.0, 0.0, 0.0}
      received = init_for_config_test(tcp_offset: offset)

      expected = Protocol.cmd_set_tcp_offset(0, 0.0, 0.0, 172.0, 0.0, 0.0, 0.0)
      assert binary_part(received, 0, byte_size(expected)) == expected
    end

    test "sends cmd_set_tcp_load when tcp_load is provided" do
      load = {0.82, 0.0, 0.0, 48.0}
      received = init_for_config_test(tcp_load: load)

      expected = Protocol.cmd_set_tcp_load(0, 0.82, 0.0, 0.0, 48.0)
      assert binary_part(received, 0, byte_size(expected)) == expected
    end

    test "sends cmd_set_tcp_offset before cmd_set_tcp_load when both are provided" do
      received =
        init_for_config_test(
          tcp_offset: {0.0, 0.0, 172.0, 0.0, 0.0, 0.0},
          tcp_load: {0.82, 0.0, 0.0, 48.0}
        )

      offset_frame = Protocol.cmd_set_tcp_offset(0, 0.0, 0.0, 172.0, 0.0, 0.0, 0.0)
      offset_size = byte_size(offset_frame)

      assert binary_part(received, 0, offset_size) == offset_frame

      # Second frame uses txn_id 1
      load_frame = Protocol.cmd_set_tcp_load(1, 0.82, 0.0, 0.0, 48.0)
      assert binary_part(received, offset_size, byte_size(load_frame)) == load_frame
    end

    test "refuses a malformed configuration before any persistent hardware write" do
      for {key, value} <- [
            tcp_offset: {1, 2},
            tcp_load: {-1.0, 0, 0, 0},
            tcp_load: {0, nil, 0, 0},
            reduced_joint_ranges: [{0, 1}],
            reduced_joint_ranges: List.duplicate({1.0, -1.0}, 7),
            reduced_joint_ranges: List.duplicate(:invalid, 7),
            reduced_tcp_speed: 0,
            reduced_joint_speed: 1.0e40,
            tcp_boundary: {-1, 1, 2, 1, 0, 1},
            tcp_boundary: {-1, 1, 0, 2, 0, 40_000}
          ] do
        opts = Keyword.put([tcp_offset: {0, 0, 10, 0, 0, 0}], key, value)
        assert {:stop, %CommandFailed{operation: ^key}, <<>>} = init_for_config_test(opts)
      end
    end

    test "sends cmd_set_reduced_tcp_speed when provided" do
      received = init_for_config_test(reduced_tcp_speed: 250.0)

      expected = Protocol.cmd_set_reduced_tcp_speed(0, 250.0)
      assert binary_part(received, 0, byte_size(expected)) == expected
    end

    test "sends cmd_set_reduced_joint_speed when provided" do
      received = init_for_config_test(reduced_joint_speed: 1.0)

      expected = Protocol.cmd_set_reduced_joint_speed(0, 1.0)
      assert binary_part(received, 0, byte_size(expected)) == expected
    end

    test "sends cmd_set_reduced_joint_ranges when provided" do
      ranges = [
        {-6.2832, 6.2832},
        {-2.059, 2.094},
        {-3.927, 0.192},
        {-6.2832, 6.2832},
        {-1.693, 3.142},
        {-6.2832, 6.2832},
        {-6.2832, 6.2832}
      ]

      received = init_for_config_test(reduced_joint_ranges: ranges)

      expected = Protocol.cmd_set_reduced_joint_ranges(0, ranges)
      assert binary_part(received, 0, byte_size(expected)) == expected
    end

    test "sends cmd_set_tcp_boundary when provided" do
      boundary = {-400, 400, -400, 400, 0, 800}
      received = init_for_config_test(tcp_boundary: boundary)

      expected = Protocol.cmd_set_tcp_boundary(0, -400, 400, -400, 400, 0, 800)
      assert binary_part(received, 0, byte_size(expected)) == expected
    end

    test "verifies configured limits before enabling the fence" do
      opts = [fence_on: true, tcp_boundary: {-400, 400, -400, 400, 0, 800}]

      prefix =
        Protocol.cmd_set_tcp_boundary(0, -400, 400, -400, 400, 0, 800) <>
          Protocol.build_frame(1, 0x35, <<>>)

      assert init_for_config_test(opts) == prefix <> Protocol.cmd_set_fence_on(2, true)

      assert {:stop, %CommandFailed{reason: :readback_mismatch}, ^prefix} =
               init_for_config_test(opts, {-400, 400, -400, 400, 0, 700})

      assert {:stop, %CommandFailed{reason: :invalid_limits}, <<>>} =
               init_for_config_test(fence_on: true)
    end

    test "sends cmd_set_reduced_mode last, after speed limits, when reduced_mode is true" do
      received =
        init_for_config_test(
          reduced_mode: true,
          reduced_tcp_speed: 250.0
        )

      speed_frame = Protocol.cmd_set_reduced_tcp_speed(0, 250.0)
      speed_size = byte_size(speed_frame)

      assert binary_part(received, 0, speed_size) == speed_frame

      reduced_frame = Protocol.cmd_set_reduced_mode(1, true)
      assert binary_part(received, speed_size, byte_size(reduced_frame)) == reduced_frame
    end

    test "sends no config frames when no hardware config options are provided" do
      received = init_for_config_test([])
      assert received == <<>>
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
