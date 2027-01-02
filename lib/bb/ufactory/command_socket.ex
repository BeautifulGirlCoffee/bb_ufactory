# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.CommandSocket do
  @moduledoc false

  alias BB.Ufactory.Protocol

  @doc "Advances the unsigned 16-bit transaction number, wrapping after 65535."
  @spec next_txn(non_neg_integer()) :: non_neg_integer()
  def next_txn(txn_id), do: rem(txn_id + 1, 65_536)

  # An actuator may outlive its controller. Return a driver refusal on
  # process loss instead of crashing the actuator or retrying motion.
  @doc "Returns a driver error if the controller disappears during a call."
  @spec call(module(), atom(), term()) :: term()
  def call(robot, controller, request) do
    safe_call(fn -> BB.Process.call(robot, controller, request) end)
  end

  # BB allows five seconds by default for each disarm callback. Leave
  # time to establish a fresh connection and verify an RS485 echo even
  # if the controller is alive but no longer processing its mailbox.
  @disarm_call_timeout 1_000

  @doc "Bounds a controller disable request and stamps its mailbox expiry."
  @spec disarm_call(module(), atom(), term()) :: term()
  def disarm_call(robot, controller, request) do
    deadline = System.monotonic_time(:millisecond) + @disarm_call_timeout
    message = {:disarm_request, deadline, request}
    safe_call(fn -> BB.Process.call(robot, controller, message, @disarm_call_timeout) end)
  end

  defp safe_call(fun) do
    fun.()
  rescue
    error in [ArgumentError, RuntimeError] -> {:error, {:controller_unavailable, error}}
  catch
    :exit, reason -> {:error, {:controller_unavailable, reason}}
  end

  # Independent disarm path for an accessory whose controller is down.
  @doc "Sends one accessory disable on a fresh connection and reads its matching reply."
  @spec exchange({String.t(), :inet.port_number()}, binary()) :: term()
  def exchange({host, port}, <<id::16, _::32, register, _::binary>> = frame) do
    opts = [:binary, active: false, send_timeout: 500, send_timeout_close: true]

    with {:ok, socket} <- :gen_tcp.connect(String.to_charlist(host), port, opts, 1_000) do
      try do
        deadline = System.monotonic_time(:millisecond) + 500

        with :ok <- :gen_tcp.send(socket, frame),
             {:ok, status, params} <- receive_response(socket, id, register, <<>>, deadline) do
          {:ok, {register, status, params}, <<>>}
        end
      after
        :gen_tcp.close(socket)
      end
    end
  end

  @doc "Reads a matching transaction and register before an absolute monotonic deadline."
  @spec receive_response(port(), integer(), integer(), binary(), integer()) ::
          {:ok, integer(), binary()} | {:error, term()}
  def receive_response(socket, transaction, register, buffer, deadline) do
    with {:ok, {_, status, params}, _rest} <-
           receive_frame(socket, transaction, register, buffer, deadline),
         do: {:ok, status, params}
  end

  @doc "Reads a matching response and retains any trailing bytes for a passive socket."
  @spec receive_frame(port(), integer(), integer(), binary(), integer() | :infinity) ::
          {:ok, {byte(), byte(), binary()}, binary()} | {:error, term()}
  def receive_frame(socket, transaction, register, buffer, deadline) do
    case Protocol.parse_response(buffer) do
      {:ok, {^register, _, _}, _rest} = response
      when binary_part(buffer, 0, 2) == <<transaction::16>> ->
        response

      {:ok, _, rest} ->
        receive_frame(socket, transaction, register, rest, deadline)

      {:more} ->
        with {:ok, data} <- receive_before(socket, deadline) do
          receive_frame(socket, transaction, register, buffer <> data, deadline)
        end

      {:error, reason} ->
        {:error, reason}
    end
  end

  @doc "Receives bytes using the remaining time in a millisecond deadline."
  @spec receive_before(port(), integer() | :infinity) :: {:ok, binary()} | {:error, term()}
  def receive_before(socket, :infinity), do: :gen_tcp.recv(socket, 0, :infinity)

  def receive_before(socket, deadline) do
    remaining = deadline - System.monotonic_time(:millisecond)

    if remaining <= 0 do
      {:error, :timeout}
    else
      :gen_tcp.recv(socket, 0, remaining)
    end
  end
end
