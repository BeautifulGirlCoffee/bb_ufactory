# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Message.Contact do
  @moduledoc """
  Force and torque magnitudes with a threshold-based contact estimate.

  `active?` is true when either configured limit has been reached and stays
  true until all monitored magnitudes fall below their release levels.
  Missing input produces no reading. This is distinct from an arm fault.
  """

  defstruct [:force_n, :torque_nm, :active?]

  use BB.Message,
    schema: [
      force_n: [type: :float, required: true, doc: "Force magnitude in N"],
      torque_nm: [type: :float, required: true, doc: "Torque magnitude in N·m"],
      active?: [type: :boolean, required: true, doc: "Current contact estimate"]
    ]

  @type t :: %__MODULE__{force_n: float(), torque_nm: float(), active?: boolean()}
end
