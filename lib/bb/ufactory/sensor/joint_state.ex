# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Sensor.JointState do
  @moduledoc """
  Declares the controller's existing joint-state stream for nested BB estimators.

  Each estimator subscribes directly to `[:sensor, controller]` and receives
  the original `BB.Message.Sensor.JointState` envelope. This avoids publishing
  a duplicate joint update that could overwrite a newer configuration in
  `BB.Robot.Runtime`. Ordinary PubSub consumers should use that same controller
  topic. Estimator outputs use the declared sensor path as usual.
  """

  use BB.Sensor,
    options_schema: [
      controller: [type: :atom, required: true, doc: "Controller publishing joint reports"]
    ]

  @behaviour BB.Estimator.Source

  alias BB.Message
  alias BB.Message.Sensor.JointState

  @impl BB.Sensor
  def init(opts), do: {:ok, [:sensor, Keyword.fetch!(opts, :controller)]}

  @impl BB.Sensor
  def handle_options(_opts, _state), do: {:error, :restart_required}

  @impl BB.Sensor
  def handle_call(:joint_source, _from, source), do: {:reply, source, source}

  @impl BB.Sensor
  def estimator_source, do: __MODULE__

  @impl BB.Estimator.Source
  def subscribe(robot, path, _args) do
    source = BB.Process.call(robot, List.last(path), :joint_source)

    with {:ok, _} <- BB.PubSub.subscribe(robot, source, message_types: [JointState]) do
      {:ok, source}
    end
  end

  @impl BB.Estimator.Source
  def input_event(source, {:bb, source, %Message{payload: %JointState{}} = msg}),
    do: {:input, msg}

  def input_event(_, _), do: nil

  @impl BB.Estimator.Source
  def request(_source), do: :ok
end
