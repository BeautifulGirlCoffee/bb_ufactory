# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.FeedbackHealth do
  @moduledoc """
  Snapshot of the controller's report stream and optional F/T data.

  `:disconnected` means the report connection is down. After a connection
  opens, both streams are `:waiting` until a complete report arrives. A
  stream is `:fresh` within `report_stale_ms` of its last sample and `:stale`
  afterwards. A wrench is `:unavailable` if reports have arrived but none
  has included F/T data on this connection. A missing wrench is never
  interpreted as zero force.

  Ages use the host's monotonic receipt time and are `nil` before the first
  sample. This is a diagnostic snapshot. Use BB estimator `lost_after` for
  independent monitoring and the controller watchdog for report loss.
  """

  defstruct [:report, :wrench, :report_age_ms, :wrench_age_ms, :report_stale_ms]

  @type status :: :disconnected | :waiting | :fresh | :stale
  @type t :: %__MODULE__{
          report: status(),
          wrench: status() | :unavailable,
          report_age_ms: non_neg_integer() | nil,
          wrench_age_ms: non_neg_integer() | nil,
          report_stale_ms: pos_integer()
        }

  @doc false
  @spec snapshot(map()) :: t()
  def snapshot(state) do
    now = System.monotonic_time(:millisecond)
    report_age = age(now, state.last_report_at)
    wrench_age = age(now, state.last_wrench_at)

    %__MODULE__{
      report: status(state, report_age),
      wrench: status(state, wrench_age),
      report_age_ms: report_age,
      wrench_age_ms: wrench_age,
      report_stale_ms: state.report_stale_ms
    }
  end

  defp age(_, nil), do: nil
  defp age(now, time), do: max(0, now - time)

  defp status(%{report_socket: nil}, _), do: :disconnected
  defp status(%{last_report_at: nil}, _), do: :waiting
  defp status(_, nil), do: :unavailable
  defp status(%{report_stale_ms: limit}, age) when age > limit, do: :stale
  defp status(_, _), do: :fresh
end
