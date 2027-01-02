# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Loopback do
  @moduledoc false
  import ExUnit.Assertions
  import ExUnit.Callbacks, only: [start_supervised!: 1, stop_supervised: 1]

  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.Ufactory.Protocol

  @doc "Starts a real BB robot connected to a test-owned pair of loopback sockets."
  @spec start_robot(module(), keyword(), Macro.t()) :: map()
  def start_robot(robot, opts \\ [], extra \\ nil) do
    {listener, port} = listen()
    {reports, report_port} = listen()

    controller =
      Keyword.merge(
        [
          port: port,
          report_port: report_port,
          heartbeat_interval_ms: 60_000,
          report_stale_ms: 5_000
        ],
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

    # The ports are embedded in this test's module. Release it after the
    # supervised robot stops so an ExUnit repeat can define it on new ports.
    ExUnit.Callbacks.on_exit(fn ->
      :code.delete(robot)
      :code.soft_purge(robot)
    end)

    start_supervised!({robot, []})
    {:ok, cmd} = :gen_tcp.accept(listener, 1_000)
    {:ok, report} = :gen_tcp.accept(reports, 1_000)
    {:ok, _} = BB.subscribe(robot, [:sensor, :xarm])
    %{listener: listener, reports: reports, report: report, cmd: cmd, robot: robot}
  end

  @doc "Responds to a heartbeat and fault poll with the given error and warning."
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

  @doc "Arms BB and waits for the controller to send its full setup sequence."
  @spec arm(module(), port()) :: term()
  def arm(robot, cmd) do
    assert :ok = BB.Safety.arm(robot)
    assert {0x0C, <<0>>} = await_frame(cmd, [{0x0C, <<0>>}])
    # The controller can still be writing accessory setup after SET_STATE.
    assert {:ok, epoch} = BB.Safety.epoch(robot)
    assert :sys.get_state(BB.Process.whereis(robot, :xarm)).user_state.arm_epoch == epoch
  end

  @doc "Sends a complete short report and waits for the resulting joint message."
  @spec publish_report(module(), port()) :: term()
  def publish_report(robot, socket) do
    assert :ok = :gen_tcp.send(socket, <<87::32, 0::664>>)
    assert_receive {:bb, [:sensor, :xarm], %Message{robot: ^robot, payload: %JointState{}}}, 1_000
  end

  @doc "Runs BB disarm and confirms the stop on the independent connection."
  @spec disarm_with_ack(module(), port()) :: term()
  def disarm_with_ack(robot, listener) do
    task = Task.async(fn -> acknowledge_stop(listener) end)
    result = BB.Safety.disarm(robot)
    :ok = Task.await(task)
    result
  end

  # Shut BB down before the test process drops its sockets. BB repeats
  # disarm at shutdown even if the robot has been disarmed explicitly.
  @doc "Stops the supervised robot with a responding hardware peer."
  @spec shutdown_robot(map(), atom()) :: :ok
  def shutdown_robot(peer, action \\ :stop) do
    Process.flag(:trap_exit, true)
    ack = Task.async(fn -> acknowledge_disarm(peer.listener, action) end)
    assert :ok = stop_supervised(peer.robot)
    assert :ok = Task.await(ack)
  end

  defp acknowledge_disarm(listener, :stop), do: acknowledge_stop(listener)

  defp acknowledge_disarm(listener, :hold) do
    {:ok, socket} = :gen_tcp.accept(listener, 2_000)
    frame = Protocol.cmd_enable(0, false)
    assert {:ok, ^frame} = :gen_tcp.recv(socket, byte_size(frame), 1_000)
    :ok = :gen_tcp.send(socket, Protocol.build_frame(0, 0x0B, <<0>>))
    :gen_tcp.close(socket)
  end

  @doc "Confirms both RS485 disable writes as the robot shuts down."
  @spec shutdown_with_accessories(map(), port()) :: true
  def shutdown_with_accessories(peer, cmd) do
    task = Task.async(fn -> acknowledge_disables(cmd, :ok) end)
    shutdown_robot(peer)
    Task.await(task)
  end

  @doc "Removes the protocol header and register from a test frame."
  @spec wire_payload(binary()) :: binary()
  def wire_payload(<<_::56, payload::binary>>), do: payload

  @doc "Checks both accessory disable writes and optionally rejects the track disable."
  @spec acknowledge_disables(port(), :ok | :reject_track) :: true
  def acknowledge_disables(socket, mode) do
    expected = [Protocol.cmd_gripper_enable(0, false), Protocol.cmd_linear_track_enable(0, false)]

    writes =
      for _ <- 1..2 do
        {id, 0x7C, payload} = read_register(socket, 0x7C)
        <<host, _::binary>> = payload

        echo =
          if mode == :reject_track and host == 11,
            do: <<11, 1, 0x90, 2>>,
            else: binary_part(payload, 0, 7)

        :ok = :gen_tcp.send(socket, Protocol.build_frame(id, 0x7C, <<0, echo::binary>>))
        payload
      end

    assert Enum.sort(writes) == Enum.sort(Enum.map(expected, &wire_payload/1))
  end

  defp read_register(socket, register) do
    {:ok, <<id::16, 2::16, length::16>>} = :gen_tcp.recv(socket, 6, 1000)
    {:ok, <<actual, payload::binary>>} = :gen_tcp.recv(socket, length, 1000)
    if actual == register, do: {id, actual, payload}, else: read_register(socket, register)
  end

  @doc "Accepts the independent safety connection and acknowledges its stop frame."
  @spec acknowledge_stop(port()) :: :ok
  def acknowledge_stop(listener) do
    {:ok, socket} = :gen_tcp.accept(listener, 2_000)
    assert {0x0C, <<4>>} = await_frame(socket, [0x0C])
    :ok = :gen_tcp.send(socket, <<0::16, 2::16, 2::16, 0x0C, 0>>)
    :gen_tcp.close(socket)
  end

  @doc "Reads to the first matching register or payload under one timeout."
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

  @doc "Retries a predicate at short intervals up to the specified attempt count."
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
