# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.SimulatorSupportTest do
  @moduledoc """
  Unit tests for the `BB.Ufactory.Simulator` / `BB.Ufactory.SimulatorCase`
  public API that do NOT require a running simulator: offline behavior,
  option handling, and helper semantics. The live-firmware coverage lives
  in `simulator_test.exs` (`:simulator` tag).
  """

  use ExUnit.Case, async: false

  alias BB.Ufactory.Model
  alias BB.Ufactory.Protocol
  alias BB.Ufactory.Simulator
  alias BB.Ufactory.SimulatorCase

  # Reserves a TCP port and closes it, so connections to it are refused.
  defp closed_port do
    {:ok, listen} = :gen_tcp.listen(0, [:binary])
    {:ok, port} = :inet.port(listen)
    :gen_tcp.close(listen)
    port
  end

  describe "with no firmware listening" do
    setup do
      %{opts: [host: "127.0.0.1", command_port: closed_port(), report_port: closed_port()]}
    end

    test "available?/1 returns false", %{opts: opts} do
      refute Simulator.available?(opts)
      refute Simulator.available?(Keyword.put(opts, :host, nil))
    end

    test "wait_until_ready/1 times out with an error tuple", %{opts: opts} do
      assert {:error, :timeout} = Simulator.wait_until_ready(opts ++ [timeout: 0])
    end

    test "connect_command/1 and connect_report/1 return error tuples", %{opts: opts} do
      assert {:error, :econnrefused} = Simulator.connect_command(opts)
      assert {:error, :econnrefused} = Simulator.connect_report(opts)
    end

    test "current_state/1 returns an error tuple", %{opts: opts} do
      assert {:error, :econnrefused} = Simulator.current_state(opts)
    end
  end

  describe "report helpers against a local stub server" do
    # A minimal in-test "firmware" proving the helpers work over real
    # sockets without Docker: serves canned report frames.
    defp report_frame(j1_angle) do
      angles =
        for a <- [j1_angle, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], into: <<>>, do: <<a::float-little-32>>

      pose = for p <- List.duplicate(0.0, 6), into: <<>>, do: <<p::float-little-32>>
      torques = for t <- List.duplicate(0.0, 7), into: <<>>, do: <<t::float-little-32>>
      payload = <<0::8, 0::16>> <> angles <> pose <> torques
      <<byte_size(payload) + 4::32>> <> payload
    end

    defp serve_frames(frames) do
      {:ok, listen} = :gen_tcp.listen(0, [:binary, active: false, reuseaddr: true])
      {:ok, port} = :inet.port(listen)

      spawn_link(fn ->
        {:ok, client} = :gen_tcp.accept(listen, 5_000)
        Enum.each(frames, &:gen_tcp.send(client, &1))
        # Hold the socket open briefly so the reader drains everything.
        Process.sleep(500)
        :gen_tcp.close(client)
        :gen_tcp.close(listen)
      end)

      port
    end

    test "read_report/3 parses a frame and threads the remainder" do
      port = serve_frames([report_frame(0.1) <> report_frame(0.2)])
      {:ok, socket} = Simulator.connect_report(host: "127.0.0.1", report_port: port)

      assert {:ok, first, rest} = Simulator.read_report(socket)
      assert_in_delta hd(first.angles), 0.1, 1.0e-5

      assert {:ok, second, <<>>} = Simulator.read_report(socket, rest)
      assert_in_delta hd(second.angles), 0.2, 1.0e-5

      :gen_tcp.close(socket)
    end

    test "await_report/4 skips frames until the condition holds" do
      port = serve_frames([report_frame(0.0), report_frame(0.1), report_frame(0.5)])
      {:ok, socket} = Simulator.connect_report(host: "127.0.0.1", report_port: port)

      assert {:ok, frame, _rest} =
               Simulator.await_report(socket, <<>>, 2_000, fn r ->
                 hd(r.angles) > 0.4
               end)

      assert_in_delta hd(frame.angles), 0.5, 1.0e-5
      :gen_tcp.close(socket)
    end

    test "read_report/3 surfaces a desynchronized stream as an error" do
      port = serve_frames([<<0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0>>])
      {:ok, socket} = Simulator.connect_report(host: "127.0.0.1", report_port: port)

      assert {:error, {:bad_frame_length, 0xFFFFFFFF}} = Simulator.read_report(socket)
      :gen_tcp.close(socket)
    end
  end

  defp listen do
    {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false, ip: {127, 0, 0, 1}])
    {:ok, port} = :inet.port(listener)
    {listener, port}
  end

  defp command_pair do
    {listener, port} = listen()
    {:ok, client} = Simulator.connect_command(host: "127.0.0.1", command_port: port)
    {:ok, peer} = :gen_tcp.accept(listener, 1_000)
    {client, peer}
  end

  defp expect_frame(peer, frame) do
    assert {:ok, ^frame} = :gen_tcp.recv(peer, byte_size(frame), 1_000)
  end

  defp expect_setup(peer) do
    expect_frame(peer, Protocol.cmd_clean_error(0))
    expect_frame(peer, Protocol.cmd_clean_warn(1))
    expect_frame(peer, Protocol.cmd_enable(2, true))
    expect_frame(peer, Protocol.cmd_set_mode(3, 0))
  end

  defp reply(peer, <<id::16, _::32, register, _::binary>> = request, data) do
    expect_frame(peer, request)
    :ok = :gen_tcp.send(peer, Protocol.build_frame(id, register, <<0, data::binary>>))
  end

  describe "simulated command and report sockets" do
    test "requires a complete matched heartbeat and a report before declaring readiness" do
      {listener, port} = listen()

      opts = [
        host: "127.0.0.1",
        command_port: port,
        report_port: serve_frames([report_frame(0.1)])
      ]

      server =
        Task.async(fn ->
          {:ok, socket} = :gen_tcp.accept(listener, 1_000)
          expect_frame(socket, Protocol.heartbeat())
          :ok = :gen_tcp.send(socket, <<0, 0, 0, 2>>)
          Process.sleep(15)
          :ok = :gen_tcp.send(socket, <<0, 3, 0x0D, 0, 2>>)
          :gen_tcp.recv(socket, 0, 1_000)
        end)

      assert :ok = Simulator.wait_until_ready(opts ++ [timeout: 500])
      assert {:error, :closed} = Task.await(server)
    end

    test "a responsive command socket alone does not constitute readiness" do
      {listener, port} = listen()
      opts = [host: "127.0.0.1", command_port: port, report_port: closed_port()]

      server =
        Task.async(fn ->
          {:ok, socket} = :gen_tcp.accept(listener, 1_000)
          reply(socket, Protocol.heartbeat(), <<2>>)
        end)

      refute Simulator.available?(opts)
      assert :ok = Task.await(server)
    end

    test "a silent peer cannot extend the readiness deadline or keep the connection" do
      {listener, port} = listen()
      opts = [host: "127.0.0.1", command_port: port, report_port: closed_port()]
      probe = Task.async(fn -> Simulator.wait_until_ready(opts ++ [timeout: 100]) end)
      {:ok, peer} = :gen_tcp.accept(listener, 1_000)
      expect_frame(peer, Protocol.heartbeat())
      assert {:error, :closed} = :gen_tcp.recv(peer, 0, 600)
      assert {:error, :timeout} = Task.await(probe)
    end

    test "command ignores late responses with a different transaction or register" do
      {client, peer} = command_pair()
      frame = Protocol.cmd_get_error(3)
      result = Task.async(fn -> Simulator.command(client, frame, 1_000) end)
      expect_frame(peer, frame)

      :ok =
        :gen_tcp.send(peer, [
          Protocol.build_frame(2, 0x0F, <<0, 31, 0>>),
          Protocol.build_frame(3, 0x0D, <<0, 2>>),
          Protocol.build_frame(3, 0x0F, <<0, 0, 0>>)
        ])

      assert {:ok, {0x0F, 0, <<0, 0>>}, <<>>} = Task.await(result)
    end

    test "a command with no deadline still waits for the matching transaction" do
      {client, peer} = command_pair()
      frame = Protocol.cmd_get_error(3)
      result = Task.async(fn -> Simulator.command(client, frame, :infinity) end)
      expect_frame(peer, frame)
      :ok = :gen_tcp.send(peer, Protocol.build_frame(2, 0x0F, <<0, 31, 0>>))
      :ok = :gen_tcp.send(peer, Protocol.build_frame(3, 0x0F, <<0, 0, 0>>))
      assert {:ok, {0x0F, 0, <<0, 0>>}, <<>>} = Task.await(result, 1_000)
    end

    test "incomplete command replies time out and a closed socket refuses commands" do
      {client, peer} = command_pair()
      :ok = :gen_tcp.send(peer, Protocol.build_frame(0, 0x0F, <<0, 0, 0>>))
      assert {:error, :timeout} = Simulator.command(client, Protocol.heartbeat(), 50)
      expect_frame(peer, Protocol.heartbeat())
      :gen_tcp.close(client)
      assert {:error, :closed} = Simulator.command(client, Protocol.heartbeat())
      assert {:error, :closed} = Simulator.prepare_arm(client)
    end

    test "prepare_arm leaves the existing collision setting untouched by default" do
      {client, peer} = command_pair()
      setup = Task.async(fn -> Simulator.prepare_arm(client) end)
      expect_setup(peer)
      expect_frame(peer, Protocol.cmd_set_state(5, 0))
      assert :ok = Task.await(setup)
      assert {:error, :timeout} = :gen_tcp.recv(peer, 0, 0)
    end

    test "prepare_arm sends the complete sequence with the requested collision setting" do
      {client, peer} = command_pair()
      setup = Task.async(fn -> Simulator.prepare_arm(client, self_collision_check: true) end)
      expect_setup(peer)
      expect_frame(peer, Protocol.cmd_set_self_collision_check(4, true))
      expect_frame(peer, Protocol.cmd_set_state(5, 0))
      assert :ok = Task.await(setup)
    end

    test "reachability compares a position with its inverse and forward kinematics round trip" do
      {client, peer} = command_pair()
      pose = {300.0, 0.0, 150.0, 0.0, 0.0, 0.0}
      angles = List.duplicate(0.0, 7)

      for {x, expected} <- [{303.0, true}, {315.0, false}] do
        probe = Task.async(fn -> Simulator.reachable?(client, pose, tolerance_mm: 5.0) end)
        reply(peer, Protocol.cmd_get_ik(0, pose), <<0::224>>)

        reply(
          peer,
          Protocol.cmd_get_fk(1, angles),
          <<x::float-little-32, 0::32, 150.0::float-little-32, 0::96>>
        )

        assert {:ok, ^expected} = Task.await(probe)
      end
    end

    test "the default reachability tolerance accepts exactly 25 mm of translation error" do
      {client, peer} = command_pair()
      pose = {300.0, 0.0, 150.0, 0.0, 0.0, 0.0}
      probe = Task.async(fn -> Simulator.reachable?(client, pose) end)
      reply(peer, Protocol.cmd_get_ik(0, pose), <<0::224>>)

      reply(
        peer,
        Protocol.cmd_get_fk(1, List.duplicate(0.0, 7)),
        <<315.0::float-little-32, 20.0::float-little-32, 150.0::float-little-32, 0::96>>
      )

      assert {:ok, true} = Task.await(probe)
    end

    test "snapshot and stream waits preserve errors and respect a short timeout" do
      opts = [host: "127.0.0.1", report_port: serve_frames([report_frame(0.25)])]
      assert {:ok, %{angles: [0.25 | _]}} = Simulator.current_state(opts)
      port = serve_frames([<<0, 0>>])
      {:ok, client} = Simulator.connect_report(host: "127.0.0.1", report_port: port)
      assert {:error, :timeout} = Simulator.await_report(client, <<>>, 25, fn _ -> true end)
      :gen_tcp.close(client)
    end
  end

  describe "SimulatorCase model helpers" do
    test "sim_model/0 defaults to :xarm6 and sim_joints/0 follows the model" do
      # SIM_MODEL is unset in the default unit-test run.
      case System.get_env("SIM_MODEL") do
        nil ->
          assert SimulatorCase.sim_model() == :xarm6
          assert SimulatorCase.sim_joints() == 6

        model ->
          assert SimulatorCase.sim_model() == String.to_existing_atom(model)

          assert SimulatorCase.sim_joints() ==
                   Model.joint_count(SimulatorCase.sim_model())
      end
    end
  end
end
