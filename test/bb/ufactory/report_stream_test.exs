# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ReportStreamTest do
  use ExUnit.Case, async: true

  alias BB.Ufactory.ReportStream

  setup do
    {:ok, listener} = :gen_tcp.listen(0, [:binary, active: false, ip: {127, 0, 0, 1}])
    {:ok, port} = :inet.port(listener)
    %{listener: listener, port: port}
  end

  test "the reader releases its socket when the controller exits normally", ctx do
    controller =
      Task.async(fn ->
        {:ok, socket} = ReportStream.connect(~c"127.0.0.1", ctx.port, 1_000)
        assert_receive {:report_bytes, ^socket, <<7>>, {mono, wall}}, 1_000
        assert is_integer(mono) and is_integer(wall)
        :ok
      end)

    {:ok, peer} = :gen_tcp.accept(ctx.listener, 1_000)
    :ok = :gen_tcp.send(peer, <<7>>)
    assert :ok = Task.await(controller)
    assert {:error, :closed} = :gen_tcp.recv(peer, 0, 1_000)
  end

  test "a socket error reaches the controller once and terminates the reader", ctx do
    {:ok, socket} = ReportStream.connect(~c"127.0.0.1", ctx.port, 1_000)
    {:ok, peer} = :gen_tcp.accept(ctx.listener, 1_000)
    :ok = :gen_tcp.send(peer, <<1>>)
    assert_receive {:report_bytes, ^socket, <<1>>, _}, 1_000

    # Inject the active socket notification after ownership transfer.
    # A real TCP reset can also surface as :tcp_closed depending on the OS.
    %{owner: reader} = :inet.info(socket)
    refute reader == self()
    ref = Process.monitor(reader)
    send(reader, {:tcp_error, socket, :econnreset})
    assert_receive {:tcp_error, ^socket, :econnreset}, 1_000
    assert_receive {:DOWN, ^ref, :process, ^reader, :normal}, 1_000
    assert {:error, :closed} = :gen_tcp.recv(peer, 0, 1_000)
    refute_received {:tcp_closed, ^socket}
    refute_received {:tcp_error, ^socket, _}
  end
end
