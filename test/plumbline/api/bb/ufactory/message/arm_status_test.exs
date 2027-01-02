# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.Message.ArmStatusTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Message.ArmStatus do
    @struct [error_code: :optional, mode: :optional, state: :optional, warn_code: :optional]
    @type t() :: %BB.Ufactory.Message.ArmStatus{
            error_code: non_neg_integer(),
            mode: non_neg_integer(),
            state: non_neg_integer(),
            warn_code: non_neg_integer()
          }
    @spec new(atom(), keyword()) :: {:ok, BB.Message.t()} | {:error, term()}
    @spec new!(atom(), keyword()) :: BB.Message.t()
  end
end
