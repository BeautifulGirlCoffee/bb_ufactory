# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.Message.CartesianPoseTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Message.CartesianPose do
    @struct [
      pitch: :optional,
      roll: :optional,
      x: :optional,
      y: :optional,
      yaw: :optional,
      z: :optional
    ]
    @type t() :: %BB.Ufactory.Message.CartesianPose{
            pitch: float(),
            roll: float(),
            x: float(),
            y: float(),
            yaw: float(),
            z: float()
          }
    @spec new(atom(), keyword()) :: {:ok, BB.Message.t()} | {:error, term()}
    @spec new!(atom(), keyword()) :: BB.Message.t()
  end
end
