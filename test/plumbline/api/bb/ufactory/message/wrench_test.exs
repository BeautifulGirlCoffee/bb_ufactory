# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.Message.WrenchTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Message.Wrench do
    @struct [
      fx: :optional,
      fy: :optional,
      fz: :optional,
      tx: :optional,
      ty: :optional,
      tz: :optional
    ]
    @type t() :: %BB.Ufactory.Message.Wrench{
            fx: float(),
            fy: float(),
            fz: float(),
            tx: float(),
            ty: float(),
            tz: float()
          }
    @spec new(atom(), keyword()) :: {:ok, BB.Message.t()} | {:error, term()}
    @spec new!(atom(), keyword()) :: BB.Message.t()
  end
end
