# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Options do
  @moduledoc false

  # A finite BEAM float or integer can still overflow a binary32 register.
  # Reject rates that would round down to zero on the wire as well.
  @doc "Checks whether a number fits the finite range of an xArm float register."
  @spec fp32?(term()) :: boolean()
  def fp32?(n), do: is_number(n) and abs(n) <= 3.402_823_466_385_288_6e38

  @doc "Checks that a positive rate spans at least one binary32 subnormal step."
  @spec rate?(term()) :: boolean()
  def rate?(n), do: fp32?(n) and n >= 1.401_298_464_324_817e-45

  # Spark renders an `:in` range as an enumeration in DSL docs. A timer
  # can span billions of milliseconds, so validate the upper bound directly.
  @doc "Validates a positive Spark option without enumerating its whole range."
  @spec bounded_integer(term(), pos_integer()) :: {:ok, pos_integer()} | {:error, String.t()}
  def bounded_integer(value, upper) when is_integer(value) and value >= 1 and value <= upper,
    do: {:ok, value}

  def bounded_integer(_, upper), do: {:error, "expected an integer from 1 through #{upper}"}

  # Check the complete configuration before any persistent register writes.
  @doc "Returns the first invalid hardware configuration field before startup writes."
  @spec hardware(map()) :: :ok | {:error, atom()}
  def hardware(state) do
    keys = [
      :tcp_offset,
      :tcp_load,
      :reduced_joint_ranges,
      :reduced_tcp_speed,
      :reduced_joint_speed,
      :tcp_boundary
    ]

    case Enum.find(keys, fn key -> not valid?(key, Map.fetch!(state, key)) end) do
      nil when state.fence_on and is_nil(state.tcp_boundary) -> {:error, :tcp_boundary}
      nil -> :ok
      key -> {:error, key}
    end
  end

  defp valid?(_, nil), do: true
  defp valid?(:tcp_offset, tuple) when tuple_size(tuple) == 6, do: floats?(tuple)
  defp valid?(:tcp_load, {mass, _, _, _} = tuple), do: floats?(tuple) and mass >= 0
  defp valid?(key, value) when key in [:reduced_tcp_speed, :reduced_joint_speed], do: rate?(value)

  defp valid?(:reduced_joint_ranges, ranges) when length(ranges) == 7 do
    Enum.all?(ranges, fn
      {lo, hi} -> fp32?(lo) and fp32?(hi) and lo <= hi
      _ -> false
    end)
  end

  defp valid?(:tcp_boundary, {x1, x2, y1, y2, z1, z2} = limits) do
    x1 <= x2 and y1 <= y2 and z1 <= z2 and
      Enum.all?(Tuple.to_list(limits), &(is_integer(&1) and &1 in -32_768..32_767))
  end

  defp valid?(_, _), do: false
  defp floats?(tuple), do: Enum.all?(Tuple.to_list(tuple), &fp32?/1)

  # BB validates the fully resolved options before calling handle_options.
  # Refuse changes before touching hardware, timers or registrations so BB
  # can safely restore the previous parameter and keep this process running.
  @doc "Accepts only disarmed updates to the named runtime options."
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
