# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.Message.Command.CartesianMoveTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Message.Command.CartesianMove do
    @struct [
      acceleration: :optional,
      command_id: :optional,
      pitch: :optional,
      roll: :optional,
      speed: :optional,
      x: :optional,
      y: :optional,
      yaw: :optional,
      z: :optional
    ]
    @type t() :: %BB.Ufactory.Message.Command.CartesianMove{
            acceleration: number() | nil,
            command_id: reference() | nil,
            pitch: number(),
            roll: number(),
            speed: number() | nil,
            x: number(),
            y: number(),
            yaw: number(),
            z: number()
          }
    @spec new(atom(), keyword()) :: {:ok, BB.Message.t()} | {:error, term()}
    @spec new!(atom(), keyword()) :: BB.Message.t()
  end
end
