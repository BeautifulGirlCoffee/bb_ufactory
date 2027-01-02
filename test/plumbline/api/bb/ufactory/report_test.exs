# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.ReportTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Report do
    @function parse_report: 1
    @spec parse_report(binary(), :realtime | :normal) ::
            {:ok, map(), binary()} | {:more} | {:error, {:bad_frame_length, non_neg_integer()}}
  end
end
