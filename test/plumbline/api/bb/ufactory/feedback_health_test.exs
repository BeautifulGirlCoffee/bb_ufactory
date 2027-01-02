# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.FeedbackHealthTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.FeedbackHealth do
    @struct [
      report: :optional,
      report_age_ms: :optional,
      report_stale_ms: :optional,
      wrench: :optional,
      wrench_age_ms: :optional
    ]
    @type status() :: :disconnected | :waiting | :fresh | :stale
    @type t() :: %BB.Ufactory.FeedbackHealth{
            report: status(),
            report_age_ms: non_neg_integer() | nil,
            report_stale_ms: pos_integer(),
            wrench: status() | :unavailable,
            wrench_age_ms: non_neg_integer() | nil
          }
  end
end
