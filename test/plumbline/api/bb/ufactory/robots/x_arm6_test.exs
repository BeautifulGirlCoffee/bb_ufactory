# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.Robots.XArm6Test do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Robots.XArm6 do
    @function child_spec: 0
    @spec child_spec(Keyword.t()) :: Supervisor.child_spec()
    @spec robot() :: BB.Robot.t()
    @function start_link: 0
    @spec start_link(Keyword.t()) :: Supervisor.on_start()
    @function urdf: 0
    @spec urdf(module()) :: {:ok, String.t()}
  end
end
