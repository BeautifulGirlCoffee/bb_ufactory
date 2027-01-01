# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Options do
  @moduledoc false

  # A finite BEAM float or integer can still overflow a binary32 register.
  # Reject rates that would round down to zero on the wire as well.
  @spec fp32?(term()) :: boolean()
  def fp32?(n), do: is_number(n) and abs(n) <= 3.4028234663852886e38

  @spec rate?(term()) :: boolean()
  def rate?(n), do: fp32?(n) and n >= 1.401298464324817e-45

  # BB validates the fully resolved options before calling handle_options.
  # Refuse changes before touching hardware, timers or registrations so BB
  # can safely restore the previous parameter and keep this process running.
  @spec change(keyword(), map(), [atom()]) :: {:ok, map()} | {:error, term()}
  def change(opts, state, mutable) do
    next = Map.new(opts)
    changed = Enum.filter(Map.keys(next), &(Map.fetch(state.options, &1) != Map.fetch(next, &1)))

    case changed -- mutable do
      [] -> accept(next, state, changed)
      fixed -> {:error, {:restart_required, Enum.sort(fixed)}}
    end
  end

  defp accept(_next, state, []), do: {:ok, state}

  defp accept(next, state, changed) do
    if BB.Safety.state(state.bb.robot) == :disarmed do
      {:ok, Map.merge(%{state | options: next}, Map.take(next, changed))}
    else
      {:error, :disarm_required}
    end
  end
end
