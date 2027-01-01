# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ArmSession do
  @moduledoc false

  require Logger

  alias BB.Error.Protocol.Ufactory.ConnectionError
  alias BB.Safety

  # One stable name per robot and controller declared in the DSL.
  @doc "Returns the stable ETS name shared by this robot's controller and joint actuators."
  @spec table_name(module(), atom()) :: atom()
  # sobelow_skip ["DOS.ModuleConcat"]
  def table_name(robot, controller), do: Module.concat([robot, "Controller", controller])

  @doc "Looks up the endpoint while the controller's table is available."
  @spec endpoint(atom()) :: {String.t(), :inet.port_number()} | nil
  def endpoint(table) do
    :ets.lookup_element(table, :endpoint, 2, nil)
  rescue
    ArgumentError -> nil
  end

  # BB's safety registrations outlive the driver. A new controller cannot
  # adopt an existing arm epoch, even if it can open both sockets again.
  # Do this before connecting so an unreachable arm is fenced too.
  @doc "Blocks adoption of a previous arm session and requests an epoch-checked safety stop."
  @spec fence_restart(map(), String.t(), :inet.port_number()) :: pos_integer() | nil
  def fence_restart(bb, host, port) do
    case Safety.epoch(bb.robot) do
      {:ok, epoch} ->
        error = ConnectionError.exception(host: host, port: port, reason: :controller_restarted)
        Safety.report_error(bb.robot, bb.path, error)
        latch(bb.robot, epoch)
        epoch

      :error ->
        nil
    end
  end

  @doc "Opens the local motion gate after the controller sends all arm setup frames."
  @spec ready(map(), pos_integer()) :: map()
  def ready(state, epoch) do
    :ets.insert(state.ets, {:arm_epoch, epoch})
    %{state | arm_epoch: epoch, last_error_code: 0, feedback_stale_since: nil}
  end

  @doc "Closes the local gate and invalidates any pending activation."
  @spec close(map()) :: map()
  def close(state) do
    :ets.insert(state.ets, {:arm_epoch, nil})

    %{
      state
      | arm_epoch: nil,
        pending_arm: nil,
        error_report_grace_until: nil,
        feedback_stale_since: nil
    }
  end

  # Revoke local motion first. Never wait in the controller for Safety,
  # which may already be waiting for an accessory callback on this socket.
  @doc "Revokes motion locally and requests a BB safety transition for the current epoch."
  @spec fault(map()) :: map()
  def fault(%{arm_epoch: nil} = state), do: state

  def fault(%{arm_epoch: epoch} = state) do
    state = close(state)
    latch(state.bb.robot, epoch)
    %{state | blocked_epoch: epoch}
  end

  defp latch(robot, epoch) do
    Logger.error("UFactory hardware session lost for #{inspect(robot)} (epoch #{epoch})")

    {:ok, _} =
      Task.start(fn ->
        # Safety atomically compares the epoch, changes state to :error
        # and runs the independent disarm callbacks. A later arm is immune.
        case Safety.Controller.transition_to_error(robot, epoch) do
          :ok -> :ok
          {:error, :arming_ended} -> :ok
          {:error, :not_registered} -> Logger.error("Safety unavailable for #{inspect(robot)}")
        end
      end)
  end

  @doc "Waits for recent feedback in the same armed session with a bounded local deadline."
  @spec await_ready(module(), atom(), non_neg_integer()) ::
          :ok | {:error, :not_armed | :arming_ended | :timeout}
  def await_ready(robot, controller, timeout) do
    case Safety.epoch(robot) do
      {:ok, epoch} ->
        deadline = System.monotonic_time(:millisecond) + timeout
        wait_for_feedback(robot, table_name(robot, controller), epoch, deadline)

      :error ->
        {:error, :not_armed}
    end
  end

  # Read locally so an unresponsive controller cannot extend the deadline.
  defp wait_for_feedback(robot, name, epoch, deadline) do
    now = System.monotonic_time(:millisecond)

    cond do
      Safety.epoch(robot) != {:ok, epoch} ->
        {:error, :arming_ended}

      ready?(name, epoch, now) ->
        :ok

      now >= deadline ->
        {:error, :timeout}

      true ->
        Process.sleep(min(10, deadline - now))
        wait_for_feedback(robot, name, epoch, deadline)
    end
  end

  defp ready?(name, epoch, now) do
    with {:ok, tid} <- table(name, epoch),
         expiry when is_integer(expiry) <- :ets.lookup_element(tid, :feedback_until, 2, nil) do
      now <= expiry
    else
      _ -> false
    end
  rescue
    ArgumentError -> false
  end

  # Pin this particular table for the whole command. A concurrent controller
  # restart must never redirect an old command into the replacement's table.
  @doc "Pins a live ETS table for the requested epoch, or returns `:error`."
  @spec table(:ets.table(), integer() | nil) :: {:ok, :ets.tid()} | :error
  def table(ets, epoch) when is_integer(epoch) do
    tid = if is_atom(ets), do: :ets.whereis(ets), else: ets

    case :ets.lookup(tid, :arm_epoch) do
      [{:arm_epoch, ^epoch}] -> {:ok, tid}
      _ -> :error
    end
  rescue
    ArgumentError -> :error
  end

  def table(_ets, _epoch), do: :error
end
