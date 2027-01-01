# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Loopback do
  @moduledoc false
  import ExUnit.Assertions
  import ExUnit.Callbacks, only: [start_supervised!: 1]

  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.Ufactory.Protocol

  @spec start_robot(module(), keyword(), Macro.t()) :: map()
  def start_robot(robot, opts \\ [], extra \\ nil) do
    {listener, port} = listen()
    {reports, report_port} = listen()

    controller = Keyword.merge(
      [port: port, report_port: report_port, heartbeat_interval_ms: 60_000, report_stale_ms: 5_000],
      Keyword.get(opts, :controller, [])
    )
    opts = Keyword.merge(opts, host: "127.0.0.1", controller: controller)

    Code.eval_quoted(
      quote do
        defmodule unquote(robot) do
          use BB.Ufactory.Robots.XArm6, unquote(opts)
          unquote(extra)
        end
      end
    )

    start_supervised!({robot, []})
    {:ok, cmd} = :gen_tcp.accept(listener, 1_000)
    {:ok, report} = :gen_tcp.accept(reports, 1_000)
    {:ok, _} = BB.subscribe(robot, [:sensor, :xarm])
    %{listener: listener, reports: reports, report: report, cmd: cmd, robot: robot}
  end

  @spec poll(map(), integer(), integer()) :: :ok
  def poll(peer, code, warning \\ 0) do
    send(BB.Process.whereis(peer.robot, :xarm), :heartbeat)
    {:ok, <<_::16, 2::16, 1::16, 0x0D>>} = :gen_tcp.recv(peer.cmd, 7, 1_000)
    {:ok, <<id::16, 2::16, 1::16, 0x0F>>} = :gen_tcp.recv(peer.cmd, 7, 1_000)
    :gen_tcp.send(peer.cmd, Protocol.build_frame(id, 0x0F, <<0, code, warning>>))
  end

  defp listen do
    {:ok, socket} = :gen_tcp.listen(0, [:binary, active: false, ip: {127, 0, 0, 1}])
    {:ok, port} = :inet.port(socket)
    {socket, port}
  end

  @spec arm(module(), port()) :: term()
  def arm(robot, cmd) do
    assert :ok = BB.Safety.arm(robot)
    assert {0x0C, <<0>>} = await_frame(cmd, [{0x0C, <<0>>}])
  end

  @spec publish_report(module(), port()) :: term()
  def publish_report(robot, socket) do
    assert :ok = :gen_tcp.send(socket, <<87::32, 0::664>>)
    assert_receive {:bb, [:sensor, :xarm], %Message{robot: ^robot, payload: %JointState{}}}, 1_000
  end

  @spec disarm_with_ack(module(), port()) :: term()
  def disarm_with_ack(robot, listener) do
    task = Task.async(fn -> acknowledge_stop(listener) end)
    result = BB.Safety.disarm(robot)
    :ok = Task.await(task)
    result
  end

  @spec acknowledge_stop(port()) :: :ok
  def acknowledge_stop(listener) do
    {:ok, socket} = :gen_tcp.accept(listener, 2_000)
    assert {0x0C, <<4>>} = await_frame(socket, [0x0C])
    :ok = :gen_tcp.send(socket, <<0::16, 2::16, 2::16, 0x0C, 0>>)
    :gen_tcp.close(socket)
  end

  @spec await_frame(port(), list(), non_neg_integer()) :: :timeout | tuple()
  def await_frame(socket, registers, timeout \\ 1_000) do
    read_matching_frame(socket, registers, System.monotonic_time(:millisecond) + timeout)
  end

  defp read_matching_frame(socket, registers, deadline) do
    remaining = max(deadline - System.monotonic_time(:millisecond), 0)

    with {:ok, <<_transaction::16, 2::16, length::16>>} <- :gen_tcp.recv(socket, 6, remaining),
         {:ok, <<register, payload::binary>>} <- :gen_tcp.recv(socket, length, remaining) do
      if register in registers or {register, payload} in registers,
        do: {register, payload},
        else: read_matching_frame(socket, registers, deadline)
    else
      {:error, :timeout} -> :timeout
    end
  end

  @spec eventually((-> term()), non_neg_integer()) :: term()
  def eventually(predicate, attempts \\ 100)
  def eventually(_predicate, 0), do: false

  def eventually(predicate, attempts) do
    if predicate.() do
      true
    else
      Process.sleep(5)
      eventually(predicate, attempts - 1)
    end
  end
end
