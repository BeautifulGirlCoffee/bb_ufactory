# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ControllerSetupTest do
  use BB.Ufactory.ControllerCase, async: false

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.Protocol.Ufactory.CommandRejected
  alias BB.Ufactory.Controller
  alias BB.Ufactory.HardwareConfig
  alias BB.Ufactory.Protocol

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

    test "an explicit motor disable rejection is preserved" do
      assert {:error, %CommandRejected{register: 0x0B, status_byte: 0x40}} =
               disarm_exchange(:hold, fn socket ->
                 disable = Protocol.cmd_enable(0, false)
                 assert {:ok, ^disable} = :gen_tcp.recv(socket, byte_size(disable), 1_000)
                 :gen_tcp.send(socket, Protocol.build_frame(0, 0x0B, <<0x40>>))
               end)
    end

    test "hold fails with the readback reason when the normal report port is closed" do
      {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false])
      {:ok, port} = :inet.port(listener)
      :ok = :gen_tcp.close(listener)

      assert {:error,
              %CommandFailed{
                reason: {:hold_unconfirmed, :closed, {:report_connect, :econnrefused}}
              }} =
               disarm_exchange(:hold, [normal_report_port: port], &silent_hold/1)
    end

    test "a malformed normal report cannot confirm a motor disable" do
      {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false])
      {:ok, port} = :inet.port(listener)

      peer =
        Task.async(fn ->
          {:ok, socket} = :gen_tcp.accept(listener, 1_000)
          :gen_tcp.send(socket, <<1::32>>)
        end)

      assert {:error,
              %CommandFailed{reason: {:hold_unconfirmed, :closed, {:bad_frame_length, 1}}}} =
               disarm_exchange(:hold, [normal_report_port: port], &silent_hold/1)

      assert :ok = Task.await(peer)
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
               disarm_exchange(:hold, [normal_report_port: port], &silent_hold/1)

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

  defp silent_hold(socket) do
    frame = Protocol.cmd_enable(0, false)
    assert {:ok, ^frame} = :gen_tcp.recv(socket, byte_size(frame), 1_000)
    :ok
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

  describe "hardware configuration failures" do
    setup do
      {client, server} = tcp_pair()
      state = make_state(client, %{fence_on: true, tcp_boundary: {-400, 400, -400, 400, 0, 800}})
      %{state: state, server: server}
    end

    test "stops at a rejected limit write before enabling the fence", %{
      state: state,
      server: server
    } do
      :ok = :gen_tcp.send(server, Protocol.build_frame(0, 0x34, <<0x08>>))

      assert {:error, %CommandRejected{register: 0x34, status_byte: 0x08}} =
               HardwareConfig.configure(state)

      limits = Protocol.cmd_set_tcp_boundary(0, -400, 400, -400, 400, 0, 800)
      assert {:ok, ^limits} = :gen_tcp.recv(server, byte_size(limits), 1_000)
      assert {:error, :timeout} = :gen_tcp.recv(server, 0, 30)
    end

    test "a malformed response preserves the failed operation and parser reason", %{
      state: state,
      server: server
    } do
      :ok = :gen_tcp.send(server, <<0::16, 2::16, 1::16, 0x34>>)

      assert {:error, %CommandFailed{operation: :fence_configuration, reason: {:bad_length, 1}}} =
               HardwareConfig.configure(state)
    end

    test "logs an unconfirmed setup write and fails the required fence check", %{state: state} do
      :ok = :gen_tcp.close(state.cmd_socket)
      state = %{state | tcp_load: {1.0, 0.0, 0.0, 0.0}}

      log =
        ExUnit.CaptureLog.capture_log(fn ->
          assert {:error, %CommandFailed{operation: :fence_configuration, reason: :closed}} =
                   HardwareConfig.configure(state)
        end)

      assert log =~ "tcp_load config send failed"
    end
  end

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
end
