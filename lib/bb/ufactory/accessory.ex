# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Accessory do
  @moduledoc false

  import Bitwise
  alias BB.Actuator.MotorProfile
  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Ufactory.ArmSession
  alias BB.Ufactory.CommandSocket

  # BB has already applied any transmission. In SI mode project the
  # motor profile onto whole hardware steps, rounding both limits inward
  # and never exceeding the configured accessory speed. In native units
  # there is no calibration against which to interpret metre limits.
  @doc "Converts calibrated position and speed limits to representable accessory settings."
  @spec limit_motion(map(), float() | nil, pos_integer(), pos_integer()) ::
          {:ok, map()} | {:error, :unrepresentable_motor_limits}
  def limit_motion(state, nil, _stroke, _steps), do: {:ok, state}

  def limit_motion(state, scale, stroke, steps) do
    profile = state.options[:motor_profile] || %MotorProfile{}
    lower = max(0.0, profile.motor_lower || 0.0)
    upper = min(stroke * scale, profile.motor_upper || stroke * scale)
    speed = state.speed
    rate = min(speed * scale, profile.motor_velocity_limit || speed * scale)

    with true <- lower <= upper and rate >= scale,
         low = ceil(lower / scale * steps),
         high = floor(upper / scale * steps),
         true <- low <= high do
      speed = if rate >= speed * scale, do: speed, else: floor(rate / scale)
      {:ok, Map.merge(state, %{limits: {low / steps, high / steps}, speed: speed})}
    else
      false -> {:error, :unrepresentable_motor_limits}
    end
  end

  # These entries belong to the accessory process, which survives a controller
  # restart. A new controller restores them before it handles an arm transition.
  @doc "Records arm frames under the accessory process and notifies its controller."
  @spec register(module(), atom(), atom(), [binary()]) :: :ok | {:error, term()}
  def register(robot, controller, label, frames) do
    registry = BB.Process.registry_name(robot)
    key = {__MODULE__, controller, label}

    with {:ok, _} <- Registry.register(registry, key, frames) do
      BB.Process.call(robot, controller, {:register_arm_frames, label, frames})
    end
  catch
    :exit, reason -> {:error, reason}
  end

  @doc "Updates the calling accessory's setup frames for its next arm sequence."
  @spec replace(module(), atom(), atom(), [binary()]) :: :ok | {:error, atom()}
  def replace(robot, controller, label, frames) do
    key = {__MODULE__, controller, label}

    case Registry.update_value(BB.Process.registry_name(robot), key, fn _ -> frames end) do
      {^frames, _old} -> :ok
      :error -> {:error, :accessory_not_registered}
    end
  end

  @doc "Returns the live accessories’ arm frames when a controller starts."
  @spec registrations(module(), atom()) :: [{atom(), [binary()]}]
  def registrations(robot, controller) do
    Registry.select(BB.Process.registry_name(robot), [
      {{{__MODULE__, controller, :"$1"}, :_, :"$2"}, [], [{{:"$1", :"$2"}}]}
    ])
  end

  # Snapshot the endpoint in Safety's independent callback, so neither
  # the controller nor its ETS table has to survive until disarm.
  @doc "Registers a disable callback with a snapshot of the controller endpoint."
  @spec register_disarm(module(), keyword()) :: :ok
  def register_disarm(module, opts) do
    bb = Keyword.fetch!(opts, :bb)
    table = ArmSession.table_name(bb.robot, Keyword.fetch!(opts, :controller))
    endpoint = ArmSession.endpoint(table)

    BB.Safety.register(module,
      robot: bb.robot,
      path: bb.path,
      opts: Keyword.put(opts, :endpoint, endpoint)
    )
  end

  @doc "Disables an RS485 accessory and verifies the device’s write acknowledgement."
  @spec disable(keyword(), binary()) :: :ok | {:error, term()}
  def disable(opts, frame) do
    bb = Keyword.fetch!(opts, :bb)
    controller = Keyword.fetch!(opts, :controller)
    <<_header::binary-7, expected_echo::binary-7, _::binary>> = frame

    result = CommandSocket.disarm_call(bb.robot, controller, {:send_and_recv, frame})

    case retry_disable(result, opts[:endpoint], frame) do
      {:ok, {0x7C, status, ^expected_echo}, _} when (status &&& 0x48) == 0 -> :ok
      {:error, reason} -> CommandFailed.reply(:accessory_disarm, reason)
      response -> CommandFailed.reply(:accessory_disarm, {:unconfirmed, response})
    end
  end

  # The disable write is idempotent. Never retry an explicit device refusal.
  defp retry_disable({:error, _}, {_, _} = endpoint, frame),
    do: CommandSocket.exchange(endpoint, frame)

  defp retry_disable(response, _, _), do: response
end
