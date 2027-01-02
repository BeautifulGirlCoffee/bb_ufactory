# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ControllerCase do
  @moduledoc false
  use ExUnit.CaseTemplate

  import Bitwise

  alias BB.Ufactory.Controller

  using do
    quote do
      use Mimic
      import BB.Ufactory.ControllerCase

      setup :verify_on_exit!
    end
  end

  setup do
    start_supervised!({Registry, keys: :unique, name: TestRobot.Registry})
    :ok
  end

  @doc "Connects a controller socket to a passive loopback peer."
  @spec tcp_pair(boolean()) :: {port(), port()}
  def tcp_pair(active \\ false) do
    {:ok, listen} =
      :gen_tcp.listen(0, [:binary, active: false, packet: :raw, reuseaddr: true])

    {:ok, port} = :inet.port(listen)
    {:ok, client} = :gen_tcp.connect(~c"127.0.0.1", port, [:binary, active: active, packet: :raw])
    {:ok, server} = :gen_tcp.accept(listen, 1_000)
    :gen_tcp.close(listen)
    {client, server}
  end

  @doc "Delivers timestamped bytes from the current report socket."
  @spec deliver_report(binary(), map()) :: tuple()
  def deliver_report(bytes, state) do
    times = {System.monotonic_time(:nanosecond), System.system_time(:nanosecond)}
    Controller.handle_info({:report_bytes, state.report_socket, bytes, times}, state)
  end

  @doc "Runs a heartbeat and processes replies or matching timeouts."
  @spec heartbeat_exchange(map()) :: tuple()
  def heartbeat_exchange(state) do
    case Controller.handle_info(:heartbeat, state) do
      {:noreply, state} -> {:noreply, pump_responses(state)}
      stopped -> stopped
    end
  end

  @doc "Pumps command replies until the controller has no outstanding requests."
  @spec pump_responses(map()) :: map()
  def pump_responses(%{pending: pending} = state) when map_size(pending) == 0, do: state

  def pump_responses(state) do
    :ok = :inet.setopts(state.cmd_socket, active: true)

    receive do
      {:tcp, _, _} = msg ->
        {:noreply, state} = Controller.handle_info(msg, state)
        pump_responses(state)

      {:timeout, _, {:command_timeout, _}} = msg ->
        {:noreply, state} = Controller.handle_info(msg, state)
        pump_responses(state)
    after
      2000 -> flunk("missing command reply or timeout")
    end
  end

  @doc "Collects TCP fragments up to the requested minimum byte count."
  @spec recv_at_least(port(), pos_integer(), timeout()) :: {:ok, binary()} | {:error, term()}
  def recv_at_least(socket, min_bytes, timeout_ms \\ 500) do
    recv_at_least(socket, min_bytes, timeout_ms, <<>>)
  end

  defp recv_at_least(_socket, min_bytes, _timeout_ms, acc)
       when byte_size(acc) >= min_bytes do
    {:ok, acc}
  end

  defp recv_at_least(socket, min_bytes, timeout_ms, acc) do
    with {:ok, data} <- :gen_tcp.recv(socket, 0, timeout_ms) do
      recv_at_least(socket, min_bytes, timeout_ms, acc <> data)
    end
  end

  # ── Report frame helpers ─────────────────────────────────────────────────────

  defp fp32s(floats), do: for(f <- floats, into: <<>>, do: <<f::float-little-32>>)

  @zero_joints List.duplicate(0.0, 7)
  @zero_axes List.duplicate(0.0, 6)

  @doc "Encodes a short real-time feedback report."
  @spec build_87_byte_frame(keyword()) :: binary()
  def build_87_byte_frame(opts \\ []) do
    state = Keyword.get(opts, :state, 0)
    mode = Keyword.get(opts, :mode, 0)
    cmd_count = Keyword.get(opts, :cmd_count, 0)
    angles = Keyword.get(opts, :angles, @zero_joints)
    pose = Keyword.get(opts, :pose, @zero_axes)
    torques = Keyword.get(opts, :torques, @zero_joints)

    state_mode = mode <<< 4 ||| (state &&& 0x0F)
    payload = <<state_mode::8, cmd_count::16>> <> fp32s(angles) <> fp32s(pose) <> fp32s(torques)
    frame_length = byte_size(payload) + 4
    <<frame_length::32>> <> payload
  end

  @doc "Extends a short feedback report with filtered and raw F/T samples."
  @spec build_135_byte_frame(keyword()) :: binary()
  def build_135_byte_frame(opts) do
    <<87::32, payload::binary>> = build_87_byte_frame(opts)
    filtered = Keyword.get(opts, :ft_filtered, @zero_axes)
    raw = Keyword.get(opts, :ft_raw, @zero_axes)
    <<135::32>> <> payload <> fp32s(filtered) <> fp32s(raw)
  end

  # ── Shared state builder ─────────────────────────────────────────────────────

  @doc "Builds fresh controller state backed by an isolated ETS table."
  @spec make_state(port() | nil, map()) :: map()
  def make_state(cmd_socket, extra \\ %{}) do
    ets = TestRobot.make_ets()

    base = %{
      bb: %{robot: TestRobot, path: [:xarm]},
      host: "127.0.0.1",
      port: 502,
      report_port: 30_003,
      model_config: %{joints: 6, max_speed_rads: :math.pi(), limits: []},
      controller_name: :xarm,
      loop: BB.Loop.new(%{robot: TestRobot, path: [:xarm]}, clock: {:rate, 100}),
      heartbeat_ref: nil,
      heartbeat_interval_ms: 1_000,
      disarm_action: :stop,
      cmd_socket: cmd_socket,
      report_socket: nil,
      buffer: <<>>,
      command_buffer: <<>>,
      pending: %{},
      polled_codes: {0, 0},
      ets: ets,
      txn_id: 0,
      last_error_code: 0,
      last_arm_status: nil,
      reconnect_attempts: 0,
      report_reconnect_pending: false,
      move_skip_logged: false,
      last_report_at: nil,
      last_wrench_at: nil,
      last_sample_ns: nil,
      feedback_stale_since: nil,
      feedback_stale_logged: false,
      report_stale_ms: 250,
      feedback_loss_fatal_ms: 3_000,
      arm_frames: [],
      arm_epoch: nil,
      pending_arm: nil,
      blocked_epoch: nil,
      hardware_fault_action: :latch,
      tcp_offset: nil,
      tcp_load: nil,
      reduced_mode: false,
      reduced_tcp_speed: nil,
      reduced_joint_speed: nil,
      reduced_joint_ranges: nil,
      tcp_boundary: nil,
      fence_on: false,
      auto_clear_errors: true,
      error_report_grace_ms: 3_000,
      error_report_grace_until: nil,
      ignore_error_codes: []
    }

    Map.merge(base, extra)
  end

  @doc "Delivers an arm transition and its queued activation for the expected epoch."
  @spec deliver_arm(tuple(), map(), non_neg_integer()) :: tuple()
  def deliver_arm(event, state, epoch) do
    assert {:noreply, %{pending_arm: token} = waiting} = Controller.handle_info(event, state)
    assert_receive {:activate_arm, ^token, ^epoch} = activate
    Controller.handle_info(activate, waiting)
  end
end
