# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.CommandSocket do
  @moduledoc false

  alias BB.Ufactory.Protocol

  # An actuator may outlive its controller. Return a driver refusal on
  # process loss instead of crashing the actuator or retrying motion.
  @spec call(module(), atom(), term()) :: term()
  def call(robot, controller, request) do
    BB.Process.call(robot, controller, request)
  rescue
    error in [ArgumentError, RuntimeError] -> {:error, {:controller_unavailable, error}}
  catch
    :exit, reason -> {:error, {:controller_unavailable, reason}}
  end

  # Independent disarm path for an accessory whose controller is down.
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

  @spec receive_response(port(), integer(), integer(), binary(), integer()) ::
          {:ok, integer(), binary()} | {:error, term()}
  def receive_response(socket, transaction, register, buffer, deadline) do
    case Protocol.parse_response(buffer) do
      {:ok, {^register, status, params}, _rest}
      when binary_part(buffer, 0, 2) == <<transaction::16>> ->
        {:ok, status, params}

      {:ok, _, rest} ->
        receive_response(socket, transaction, register, rest, deadline)

      {:more} ->
        with {:ok, data} <- receive_before(socket, deadline) do
          receive_response(socket, transaction, register, buffer <> data, deadline)
        end

      {:error, reason} ->
        {:error, reason}
    end
  end

  @spec receive_before(port(), integer()) :: {:ok, binary()} | {:error, term()}
  def receive_before(socket, deadline) do
    remaining = deadline - System.monotonic_time(:millisecond)

    if remaining <= 0 do
      {:error, :timeout}
    else
      :gen_tcp.recv(socket, 0, remaining)
    end
  end
end
