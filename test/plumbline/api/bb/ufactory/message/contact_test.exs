# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.Message.ContactTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Message.Contact do
    @struct [active?: :optional, force_n: :optional, torque_nm: :optional]
    @type t() :: %BB.Ufactory.Message.Contact{
            active?: boolean(),
            force_n: float(),
            torque_nm: float()
          }
    @spec new(atom(), keyword()) :: {:ok, BB.Message.t()} | {:error, term()}
    @spec new!(atom(), keyword()) :: BB.Message.t()
  end
end
