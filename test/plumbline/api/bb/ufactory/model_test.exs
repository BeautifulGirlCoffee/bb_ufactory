# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.ModelTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Model do
    @spec get(atom()) :: %{
            joints: pos_integer(),
            max_speed_rads: float(),
            limits: [{float(), float()}]
          }
    @spec joint_count(atom()) :: pos_integer()
    @spec joint_limits(atom()) :: [{float(), float()}]
    @spec max_speed_rads(atom()) :: float()
    @spec supported_models() :: [atom()]
  end
end
