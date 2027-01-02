# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.HardwareConfig do
  @moduledoc false

  import Bitwise

  require Logger

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.Protocol.Ufactory.CommandRejected
  alias BB.Ufactory.CommandSocket
  alias BB.Ufactory.Options
  alias BB.Ufactory.Protocol
  alias BB.Ufactory.Registers

  @response_timeout_ms 500

  @doc """
  Validates all persistent settings before the first write on the passive socket.
  The workspace fence requires acknowledgement and matching limit readback.
  Other settings log transport failures and advance the transaction sequence.
  """
  @spec configure(map()) :: {:ok, map()} | {:error, term()}
  def configure(state) do
    case Options.hardware(state) do
      :ok -> apply_hardware_config(state)
      {:error, :tcp_boundary} -> CommandFailed.reply(:tcp_boundary, :invalid_limits)
      {:error, key} -> CommandFailed.reply(key, :invalid_configuration)
    end
  end

  defp apply_hardware_config(state) do
    state =
      state
      |> maybe_send_tcp_offset()
      |> maybe_send_tcp_load()
      |> maybe_send_reduced_tcp_speed()
      |> maybe_send_reduced_joint_speed()
      |> maybe_send_reduced_joint_ranges()

    with {:ok, state} <- configure_fence(state) do
      {:ok, maybe_send_reduced_mode(state)}
    end
  end

  defp maybe_send_tcp_offset(%{tcp_offset: {x, y, z, roll, pitch, yaw}} = state) do
    frame = Protocol.cmd_set_tcp_offset(state.txn_id, x, y, z, roll, pitch, yaw)
    send_config(state, :tcp_offset, frame)
  end

  defp maybe_send_tcp_offset(state), do: state

  defp maybe_send_tcp_load(%{tcp_load: {mass, cx, cy, cz}} = state) do
    frame = Protocol.cmd_set_tcp_load(state.txn_id, mass, cx, cy, cz)
    send_config(state, :tcp_load, frame)
  end

  defp maybe_send_tcp_load(state), do: state

  defp maybe_send_reduced_tcp_speed(%{reduced_tcp_speed: speed} = state) when not is_nil(speed) do
    frame = Protocol.cmd_set_reduced_tcp_speed(state.txn_id, speed * 1.0)
    send_config(state, :reduced_tcp_speed, frame)
  end

  defp maybe_send_reduced_tcp_speed(state), do: state

  defp maybe_send_reduced_joint_speed(%{reduced_joint_speed: speed} = state)
       when not is_nil(speed) do
    frame = Protocol.cmd_set_reduced_joint_speed(state.txn_id, speed * 1.0)
    send_config(state, :reduced_joint_speed, frame)
  end

  defp maybe_send_reduced_joint_speed(state), do: state

  defp maybe_send_reduced_joint_ranges(%{reduced_joint_ranges: ranges} = state)
       when is_list(ranges) and length(ranges) == 7 do
    frame = Protocol.cmd_set_reduced_joint_ranges(state.txn_id, ranges)
    send_config(state, :reduced_joint_ranges, frame)
  end

  defp maybe_send_reduced_joint_ranges(state), do: state

  defp configure_fence(%{tcp_boundary: nil, fence_on: false} = state), do: {:ok, state}

  defp configure_fence(%{tcp_boundary: {xmin, xmax, ymin, ymax, zmin, zmax}} = state) do
    limits = [xmax, xmin, ymax, ymin, zmax, zmin]
    frame = Protocol.cmd_set_tcp_boundary(state.txn_id, xmin, xmax, ymin, ymax, zmin, zmax)
    expected = for limit <- limits, into: <<>>, do: <<limit::signed-16>>

    with {:ok, _, state} <- config_exchange(frame, state),
         {:ok, response, state} <-
           config_exchange(
             Protocol.build_frame(state.txn_id, Registers.get_reduced_state(), <<>>),
             state
           ),
         <<_mode, ^expected::binary-size(12), _::binary>> <- response do
      enable_fence(state)
    else
      {:error, reason} -> {:error, reason}
      _ -> CommandFailed.reply(:tcp_boundary, :readback_mismatch)
    end
  end

  defp enable_fence(%{fence_on: false} = state), do: {:ok, state}

  defp enable_fence(state) do
    with {:ok, _, state} <- config_exchange(Protocol.cmd_set_fence_on(state.txn_id, true), state),
         do: {:ok, state}
  end

  # During init the command socket is still passive, so verification completes
  # before any runtime caller can submit a command.
  defp config_exchange(<<id::16, _::32, register, _::binary>> = frame, state) do
    deadline = System.monotonic_time(:millisecond) + @response_timeout_ms

    with :ok <- :gen_tcp.send(state.cmd_socket, frame),
         {:ok, status, params} <-
           CommandSocket.receive_response(state.cmd_socket, id, register, <<>>, deadline) do
      if (status &&& 0x48) == 0 do
        {:ok, params, %{state | txn_id: CommandSocket.next_txn(id)}}
      else
        {:error, CommandRejected.exception(register: register, status_byte: status)}
      end
    else
      {:error, reason} -> CommandFailed.reply(:fence_configuration, reason)
    end
  end

  defp maybe_send_reduced_mode(%{reduced_mode: true} = state) do
    frame = Protocol.cmd_set_reduced_mode(state.txn_id, true)
    send_config(state, :reduced_mode, frame)
  end

  defp maybe_send_reduced_mode(state), do: state

  defp send_config(state, key, frame) do
    case :gen_tcp.send(state.cmd_socket, frame) do
      :ok ->
        :ok

      {:error, reason} ->
        Logger.warning(
          "[BB.Ufactory.Controller] #{key} config send failed for #{state.controller_name}: #{inspect(reason)}"
        )
    end

    %{state | txn_id: CommandSocket.next_txn(state.txn_id)}
  end
end
