# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Disarm do
  @moduledoc false

  import Bitwise

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.Protocol.Ufactory.CommandRejected
  alias BB.Ufactory.CommandSocket
  alias BB.Ufactory.Model
  alias BB.Ufactory.Protocol
  alias BB.Ufactory.Registers
  alias BB.Ufactory.Report

  @connect_timeout_ms 2_000
  @disarm_response_timeout_ms 500
  @normal_report_port 30_001

  @doc "Confirms stop or motor disable without depending on a live controller process."
  @spec run(keyword()) :: :ok | {:error, term()}
  def run(opts) do
    host = Keyword.fetch!(opts, :host)
    port = Keyword.get(opts, :port, 502)
    action = Keyword.get(opts, :disarm_action, :stop)

    case :gen_tcp.connect(
           String.to_charlist(host),
           port,
           [:binary, active: false],
           @connect_timeout_ms
         ) do
      {:ok, socket} ->
        result =
          try do
            send_disarm(socket, action)
          after
            :gen_tcp.close(socket)
          end

        finish_disarm(result, action, host, opts)

      {:error, reason} ->
        CommandFailed.reply(:disarm, {:connect, reason})
    end
  end

  defp finish_disarm({:error, %CommandFailed{reason: reason}}, :hold, host, opts) do
    case verify_motors_disabled(host, opts) do
      :ok -> :ok
      {:error, readback} -> CommandFailed.reply(:disarm, {:hold_unconfirmed, reason, readback})
    end
  end

  defp finish_disarm(result, _action, _host, _opts), do: result

  # Some firmware does not acknowledge MOTION_EN. Read the motor-enable bits
  # from a fresh normal-report connection, independent of the controller.
  defp verify_motors_disabled(host, opts) do
    port = Keyword.get(opts, :normal_report_port, @normal_report_port)
    joints = Model.joint_count(Keyword.get(opts, :model, :xarm6))
    deadline = System.monotonic_time(:millisecond) + @disarm_response_timeout_ms

    case :gen_tcp.connect(
           String.to_charlist(host),
           port,
           [:binary, active: false],
           @disarm_response_timeout_ms
         ) do
      {:ok, socket} ->
        try do
          await_motors_disabled(socket, joints, <<>>, deadline)
        after
          :gen_tcp.close(socket)
        end

      {:error, reason} ->
        {:error, {:report_connect, reason}}
    end
  end

  defp await_motors_disabled(socket, joints, buffer, deadline) do
    case Report.parse_report(buffer, :normal) do
      {:ok, %{mtable: enabled}, rest} ->
        if Enum.all?(Enum.take(enabled, joints), &(&1 == 0)) do
          :ok
        else
          await_motors_disabled(socket, joints, rest, deadline)
        end

      {:ok, _report, rest} ->
        await_motors_disabled(socket, joints, rest, deadline)

      {:more} ->
        with {:ok, data} <- CommandSocket.receive_before(socket, deadline) do
          await_motors_disabled(socket, joints, buffer <> data, deadline)
        end

      {:error, reason} ->
        {:error, reason}
    end
  end

  @doc "Builds the same command for the live connection and the independent safety callback."
  @spec frame(:stop | :hold) :: binary()
  def frame(:stop), do: Protocol.cmd_stop(0)
  def frame(:hold), do: Protocol.cmd_enable(0, false)

  defp send_disarm(socket, action) do
    frame = frame(action)

    with :ok <- :gen_tcp.send(socket, frame),
         :ok <- confirm_disarm(socket, frame, action) do
      :ok
    else
      {:error, reason} -> CommandFailed.reply(:disarm, reason)
    end
  end

  defp confirm_disarm(socket, <<transaction::16, _::32, register, _::binary>>, action) do
    deadline = System.monotonic_time(:millisecond) + @disarm_response_timeout_ms

    case {action, CommandSocket.receive_response(socket, transaction, register, <<>>, deadline)} do
      {_, {:ok, status, _}} when (status &&& 0x48) == 0 ->
        :ok

      {:stop, response} ->
        confirm_stopped(socket, response)

      {:hold, {:ok, status, _}} ->
        {:error, CommandRejected.exception(register: register, status_byte: status)}

      {:hold, {:error, reason}} ->
        {:error, reason}
    end
  end

  # A stopped controller can still report an existing arm error. In that case,
  # and when no stop acknowledgement arrived, verify the stopped state itself.
  defp confirm_stopped(socket, stop_response) do
    deadline = System.monotonic_time(:millisecond) + @disarm_response_timeout_ms

    register = Registers.get_state()

    with :ok <- :gen_tcp.send(socket, Protocol.build_frame(1, register, <<>>)),
         {:ok, status, <<4>>} when (status &&& 0x08) == 0 <-
           CommandSocket.receive_response(socket, 1, register, <<>>, deadline) do
      :ok
    else
      readback -> {:error, {:stop_unconfirmed, stop_response, readback}}
    end
  end
end
