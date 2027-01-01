# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Message.Command.CartesianMove do
  @moduledoc """
  Command payload for a Cartesian linear move (`MOVE_LINE`, register 0x15).

  BB's built-in `BB.Message.Actuator.Command.Position` holds a single scalar,
  which cannot express a 6-DOF end-effector pose. This payload carries the
  full pose and is declared by `BB.Ufactory.Actuator.Cartesian` via
  `c:BB.Actuator.command_payloads/1`, so it travels through the same gated
  command pipeline as any built-in command. The command must carry the active
  arm epoch, and refusals reach a synchronous caller.

  ## Fields

  - `x`, `y`, `z` — target TCP position in **millimetres** (arm base frame)
  - `roll`, `pitch`, `yaw` — target orientation in **radians** (RPY)
  - `speed` — optional TCP linear speed in mm/s; the actuator's configured
    default applies when `nil`
  - `acceleration` — optional TCP linear acceleration in mm/s²; the actuator's
    configured default applies when `nil`
  - `command_id` — optional correlation reference for feedback tracking

  ## Examples

      alias BB.Message
      alias BB.Ufactory.Message.Command.CartesianMove

      {:ok, msg} = Message.new(CartesianMove, :tcp,
        x: 300.0, y: 0.0, z: 400.0,
        roll: 3.14159, pitch: 0.0, yaw: 0.0
      )

      {:ok, epoch} = BB.Safety.epoch(MyRobot)
      BB.call(MyRobot, :tcp, {:command, %{msg | arm_epoch: epoch}})
  """

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Ufactory.Options

  defstruct [:x, :y, :z, :roll, :pitch, :yaw, :speed, :acceleration, :command_id]

  # `number` rather than `float`: `x: 300` is as natural as `x: 300.0`, and
  # the wire encoders accept both. The actuator normalizes to floats.
  use BB.Message,
    schema: [
      x: [type: {:or, [:float, :integer]}, required: true, doc: "Target X position in mm"],
      y: [type: {:or, [:float, :integer]}, required: true, doc: "Target Y position in mm"],
      z: [type: {:or, [:float, :integer]}, required: true, doc: "Target Z position in mm"],
      roll: [type: {:or, [:float, :integer]}, required: true, doc: "Target roll in radians"],
      pitch: [type: {:or, [:float, :integer]}, required: true, doc: "Target pitch in radians"],
      yaw: [type: {:or, [:float, :integer]}, required: true, doc: "Target yaw in radians"],
      speed: [
        type: {:or, [nil, :float, :integer]},
        required: false,
        doc: "TCP linear speed in mm/s (actuator default when nil)"
      ],
      acceleration: [
        type: {:or, [nil, :float, :integer]},
        required: false,
        doc: "TCP linear acceleration in mm/s² (actuator default when nil)"
      ],
      command_id: [
        type: {:or, [nil, :reference]},
        required: false,
        doc: "Correlation ID for feedback"
      ]
    ]

  @type t :: %__MODULE__{
          x: number(),
          y: number(),
          z: number(),
          roll: number(),
          pitch: number(),
          yaw: number(),
          speed: number() | nil,
          acceleration: number() | nil,
          command_id: reference() | nil
        }

  @impl BB.Message
  def validate(move) do
    case Enum.find(
           [:x, :y, :z, :roll, :pitch, :yaw, :speed, :acceleration],
           fn key -> not valid?(key, Map.fetch!(move, key)) end
         ) do
      nil -> :ok
      key -> CommandFailed.reply(:cartesian_move, {:invalid_field, key})
    end
  end

  defp valid?(key, n) when key in [:speed, :acceleration], do: is_nil(n) or Options.rate?(n)
  defp valid?(_, n), do: Options.fp32?(n)
end
