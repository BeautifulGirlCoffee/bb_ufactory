# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Contracts.FeedbackTest do
  use BB.Ufactory.ControllerCase, async: false

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Ufactory.Controller
  alias BB.Ufactory.FeedbackHealth
  alias BB.Ufactory.Protocol

  @moduletag obligation: "feedback"

  @tag scenario: "retired"
  test "late messages cannot populate or disconnect a replacement stream" do
    {client, old} = tcp_pair()
    {current, _} = tcp_pair()
    state = make_state(client, %{report_socket: current})
    times = {System.monotonic_time(:nanosecond), System.system_time(:nanosecond)}

    for event <- [
          {:report_bytes, old, build_135_byte_frame([]), times},
          {:tcp_closed, old},
          {:tcp_error, old, :econnreset}
        ] do
      assert {:noreply, ^state} = Controller.handle_info(event, state)
    end

    assert %FeedbackHealth{report: :waiting, wrench: :waiting} = FeedbackHealth.snapshot(state)
    refute :ets.member(state.ets, :feedback_until)
  end

  @tag scenario: "wrench"
  test "recent joint samples cannot make stale force readings look fresh" do
    stub(BB, :publish, fn TestRobot, _, _ -> :ok end)
    {client, report} = tcp_pair()
    state = make_state(client, %{report_socket: report, report_stale_ms: 1_000})
    times = {System.monotonic_time(:nanosecond) - 2_000_000_000, System.system_time(:nanosecond)}

    assert {:noreply, old} =
             Controller.handle_info(
               {:report_bytes, report, build_135_byte_frame([]), times},
               state
             )

    assert {:noreply, next} = deliver_report(build_87_byte_frame(), old)
    health = FeedbackHealth.snapshot(next)
    assert health.report == :fresh
    assert health.wrench == :stale
    assert health.wrench_age_ms >= 2_000
  end

  @tag scenario: "hold"
  test "one enabled motor on the seventh axis prevents confirmation of a silent hold" do
    # A short report has no enable bits. The next report has only J7 enabled.
    <<87::32, body::binary>> = build_87_byte_frame()
    reports = [build_87_byte_frame(), <<133::32, body::binary, 0, 0x40, 0::352>>]
    {cmd, port} = listen()
    {normal, report_port} = listen()

    peer =
      Task.async(fn ->
        {:ok, command} = :gen_tcp.accept(cmd, 1_000)
        disable = Protocol.cmd_enable(0, false)
        assert {:ok, ^disable} = :gen_tcp.recv(command, byte_size(disable), 1_000)
        :ok = :gen_tcp.close(command)

        {:ok, socket} = :gen_tcp.accept(normal, 1_000)
        :ok = :gen_tcp.send(socket, reports)
        :gen_tcp.close(socket)
      end)

    assert {:error,
            %CommandFailed{operation: :disarm, reason: {:hold_unconfirmed, :closed, :closed}}} =
             Controller.disarm(
               host: "127.0.0.1",
               model: :xarm7,
               port: port,
               normal_report_port: report_port,
               disarm_action: :hold
             )

    assert :ok = Task.await(peer)
  end

  defp listen do
    {:ok, socket} = :gen_tcp.listen(0, [:binary, active: false, ip: {127, 0, 0, 1}])
    {:ok, port} = :inet.port(socket)
    {socket, port}
  end
end
