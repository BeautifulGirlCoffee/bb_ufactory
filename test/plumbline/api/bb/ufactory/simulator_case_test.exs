# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.SimulatorCaseTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.SimulatorCase do
    @spec sim_joints() :: pos_integer()
    @spec sim_model() :: atom()
  end
end
