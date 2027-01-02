# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.UfactoryTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory do
    @function await_ready: 1
    @function await_ready: 2
    @spec await_ready(module(), atom(), non_neg_integer()) ::
            :ok | {:error, :not_armed | :arming_ended | :timeout}
    @function feedback_health: 1
    @spec feedback_health(module(), atom()) ::
            {:ok, BB.Ufactory.FeedbackHealth.t()} | {:error, term()}
    @function move_cartesian: 3
    @spec move_cartesian(module(), atom(), keyword(), keyword()) ::
            {:ok, :accepted | reference()} | {:error, term()}
    @spec to_geometry(BB.Message.t()) :: BB.Message.t()
  end
end
