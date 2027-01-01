# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Controller do
  @moduledoc """
  Controller for UFactory xArm robotic arms.

  Manages two TCP connections to the arm:

  - **Port 502** — command socket: sends register frames, receives responses,
    sends the 1-second heartbeat to keep the connection alive.
  - **Port 30003** — real-time report socket: receives arm-pushed state frames
    at ~100 Hz. A socket reader timestamps incoming data and forwards it
    to the controller for parsing and publication.

  ## ETS Table

  An ETS table (`:public`, `:set`) is created on `init/1` and shared with
  actuators. Per-joint rows are keyed by joint index (1-based integer):

      {joint_index, current_position :: float | nil, current_torque :: float | nil,
       set_position :: float | nil, set_velocity :: float | nil, arm_epoch :: integer | nil}

  The arm-level row is keyed by `:arm`:

      {:arm, state :: non_neg_integer, mode :: non_neg_integer, tcp_pose :: {x, y, z, roll, pitch, yaw} | nil}

  Actuators write `set_position` into the ETS table. The 100 Hz control loop
  reads all pending positions and batches them into a single `cmd_move_joints`
  frame per tick. The controller only sends targets from its current arm epoch.
  Accepting a Cartesian move clears previously latched joint targets. A new
  joint command resumes joint streaming.

  ## Safety

  On arm transition → `:armed`, the controller runs the full xArm init
  sequence with optional `cmd_clean_error` → `cmd_enable(true)` → `cmd_set_mode(0)` →
  `cmd_set_state(0)`. When BB Safety begins disarming it sends
  `cmd_enable(false)` (motor disable for `:hold`) or `cmd_stop` depending on `disarm_action`.

  Ordinary command activity and pre-disarm work do not end an arm session.
  Loss of an armed controller, prolonged loss of feedback while armed and,
  by default, unsuppressed hardware faults fence motion and latch BB in
  `:error`. Inspect the hardware before acknowledging any latch.

  The `disarm/1` safety callback opens a **fresh** TCP connection so it can
  request the configured action even if the GenServer process has crashed.
  It returns an error to BB if the operation cannot be confirmed.

  Killing the BB safety process can bypass its callbacks. A still-armed
  driver makes a final unconfirmed attempt on its own socket when the
  supervisor shuts it down. Verify the hardware after such a failure.
  """

  use BB.Controller,
    options_schema: [
      host: [
        type: :string,
        required: true,
        doc: "IP address or hostname of the xArm controller"
      ],
      port: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [65_535]},
        default: 502,
        doc: "Command socket port (default: 502)"
      ],
      report_port: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [65_535]},
        default: 30_003,
        doc: "Real-time report socket port (default: 30003)"
      ],
      normal_report_port: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [65_535]},
        default: 30_001,
        doc:
          "Normal report port used to confirm motor disable if the command has no acknowledgement"
      ],
      model: [
        type: {:in, [:xarm5, :xarm6, :xarm7, :lite6, :xarm850]},
        default: :xarm6,
        doc: "xArm model variant"
      ],
      loop_hz: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [1000]},
        default: 100,
        doc: "Control loop frequency in Hz (default: 100)"
      ],
      heartbeat_interval_ms: [
        type: {:custom, BB.Ufactory.Options, :bounded_integer, [4_294_967_295]},
        default: 1000,
        doc: "Heartbeat interval in milliseconds (default: 1000)"
      ],
      disarm_action: [
        type: {:in, [:stop, :hold]},
        default: :stop,
        doc: "Use :stop to clear motion or :hold to disable the joint motors on disarm."
      ],
      tcp_offset: [
        type: :any,
        default: nil,
        doc:
          "Tool center point offset from flange as `{x_mm, y_mm, z_mm, roll_rad, pitch_rad, yaw_rad}`. " <>
            "Sent to the arm on init (register 0x23, 6× fp32 LE). `nil` skips the command."
      ],
      tcp_load: [
        type: :any,
        default: nil,
        doc:
          "Tool payload as `{mass_kg, com_x_mm, com_y_mm, com_z_mm}`. " <>
            "Sent to the arm on init (register 0x24, 4× fp32 LE). `nil` skips the command."
      ],
      reduced_mode: [
        type: :boolean,
        default: false,
        doc:
          "Enable the arm's firmware reduced mode, which enforces lower speed limits " <>
            "and an optional workspace fence. Configure limits with the `reduced_tcp_speed`, " <>
            "`reduced_joint_speed`, `reduced_joint_ranges`, and `tcp_boundary` options."
      ],
      reduced_tcp_speed: [
        type: :any,
        default: nil,
        doc:
          "Maximum TCP linear speed in mm/s enforced in reduced mode (register 0x2F, 1× fp32 LE). " <>
            "`nil` skips the command."
      ],
      reduced_joint_speed: [
        type: :any,
        default: nil,
        doc:
          "Maximum joint speed in rad/s enforced in reduced mode (register 0x30, 1× fp32 LE). " <>
            "`nil` skips the command."
      ],
      reduced_joint_ranges: [
        type: :any,
        default: nil,
        doc:
          "Per-joint angle limits enforced in reduced mode. Must be a list of exactly 7 " <>
            "`{lower_rad, upper_rad}` tuples (J1..J7). Register 0x3A, 14× fp32 LE. `nil` skips."
      ],
      tcp_boundary: [
        type: :any,
        default: nil,
        doc:
          "Cartesian workspace fence as `{x_min, x_max, y_min, y_max, z_min, z_max}` in mm. " <>
            "Activate with `fence_on: true`. Register 0x34, 6× int32 LE. `nil` skips."
      ],
      fence_on: [
        type: :boolean,
        default: false,
        doc:
          "Enable the Cartesian workspace fence defined by `tcp_boundary`. " <>
            "Requires verified tcp_boundary limits (register 0x3B)."
      ],
      report_stale_ms: [
        type: :pos_integer,
        default: 250,
        doc:
          "Maximum age of the last report frame before the 100 Hz loop stops " <>
            "dispatching joint moves. Reports are pushed at ~100 Hz, so stale " <>
            "feedback means the loop would command the arm blind — joints " <>
            "without an explicit target get re-driven to their last-known angle."
      ],
      feedback_loss_fatal_ms: [
        type: :pos_integer,
        default: 3_000,
        doc:
          "While armed, continuous stale feedback for this long latches BB in :error " <>
            "and restarts the controller, including during Cartesian motion."
      ],
      auto_clear_errors: [
        type: :boolean,
        default: true,
        doc:
          "Automatically clear stale error codes during the arm sequence on each " <>
            "`:armed` transition. When true, `cmd_clean_error` is sent before " <>
            "enabling motors. Set to false to require manual error clearing."
      ],
      hardware_fault_action: [
        type: {:in, [:latch, :report]},
        default: :latch,
        doc:
          "On a new, unsuppressed GET_ERROR fault, report it and latch the active " <>
            "arm session in BB Safety's :error state. :report only emits the notification. " <>
            "Transport failure and prolonged feedback loss always latch an active session."
      ],
      error_report_grace_ms: [
        type: :non_neg_integer,
        default: 0,
        doc:
          "After auto-clear, suppress fault notification and latching for this many " <>
            "milliseconds. The next poll rechecks persistent faults. Zero disables suppression."
      ],
      ignore_error_codes: [
        type: {:list, :non_neg_integer},
        default: [],
        doc: "Codes visible in ArmStatus but excluded from fault notification and latching."
      ]
    ]

  import Bitwise

  require Logger

  alias BB.Error.Protocol.Ufactory.CommandFailed
  alias BB.Error.Protocol.Ufactory.CommandRejected
  alias BB.Error.Protocol.Ufactory.ConnectionError
  alias BB.Error.Protocol.Ufactory.HardwareFault
  alias BB.Loop
  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.StateMachine.Transition
  alias BB.Ufactory.Accessory
  alias BB.Ufactory.ArmSession
  alias BB.Ufactory.CommandSocket
  alias BB.Ufactory.FeedbackHealth
  alias BB.Ufactory.Message.ArmStatus
  alias BB.Ufactory.Message.CartesianPose
  alias BB.Ufactory.Message.Wrench
  alias BB.Ufactory.Model
  alias BB.Ufactory.Options
  alias BB.Ufactory.Protocol
  alias BB.Ufactory.Registers
  alias BB.Ufactory.Report
  alias BB.Ufactory.ReportStream

  # Statically-defined joint name atoms so atom creation is never dynamic.
  # All xArm models have at most 7 joints.
  @all_joint_names [:j1, :j2, :j3, :j4, :j5, :j6, :j7]

  # TCP connect timeout for both init/1 and report-socket reconnects.
  @connect_timeout_ms 2_000

  # ── Safety callback ─────────────────────────────────────────────────────────

  @disarm_response_timeout_ms 500
  @normal_report_port 30_001
  @response_timeout_ms 500
  @move_cart Registers.move_cart()

  @doc """
  Sends the configured disarm operation over a fresh connection and checks the
  firmware response. A transport failure or unconfirmed result is returned to
  BB Safety even when the controller process is unavailable.
  """
  @impl BB.Controller
  def disarm(opts) do
    host = Keyword.fetch!(opts, :host)
    port = Keyword.get(opts, :port, 502)
    action = Keyword.get(opts, :disarm_action, :stop)

    case :gen_tcp.connect(
           String.to_charlist(host),
           port,
           [:binary, active: false],
           @connect_timeout_ms
         ) do
      {:ok, socket} ->
        result =
          try do
            send_disarm(socket, action)
          after
            :gen_tcp.close(socket)
          end

        finish_disarm(result, action, host, opts)

      {:error, reason} ->
        CommandFailed.reply(:disarm, {:connect, reason})
    end
  end

  defp finish_disarm({:error, %CommandFailed{reason: reason}}, :hold, host, opts) do
    case verify_motors_disabled(host, opts) do
      :ok -> :ok
      {:error, readback} -> CommandFailed.reply(:disarm, {:hold_unconfirmed, reason, readback})
    end
  end

  defp finish_disarm(result, _action, _host, _opts), do: result

  # Some firmware does not acknowledge MOTION_EN. Read the motor-enable bits
  # from a fresh normal-report connection, independent of the controller.
  defp verify_motors_disabled(host, opts) do
    port = Keyword.get(opts, :normal_report_port, @normal_report_port)
    joints = Model.joint_count(Keyword.get(opts, :model, :xarm6))
    deadline = System.monotonic_time(:millisecond) + @disarm_response_timeout_ms

    case :gen_tcp.connect(
           String.to_charlist(host),
           port,
           [:binary, active: false],
           @disarm_response_timeout_ms
         ) do
      {:ok, socket} ->
        try do
          await_motors_disabled(socket, joints, <<>>, deadline)
        after
          :gen_tcp.close(socket)
        end

      {:error, reason} ->
        {:error, {:report_connect, reason}}
    end
  end

  defp await_motors_disabled(socket, joints, buffer, deadline) do
    case Report.parse_report(buffer, :normal) do
      {:ok, %{mtable: enabled}, rest} ->
        if Enum.all?(Enum.take(enabled, joints), &(&1 == 0)) do
          :ok
        else
          await_motors_disabled(socket, joints, rest, deadline)
        end

      {:ok, _report, rest} ->
        await_motors_disabled(socket, joints, rest, deadline)

      {:more} ->
        with {:ok, data} <- CommandSocket.receive_before(socket, deadline) do
          await_motors_disabled(socket, joints, buffer <> data, deadline)
        end

      {:error, reason} ->
        {:error, reason}
    end
  end

  defp disarm_frame(:stop), do: Protocol.cmd_stop(0)
  defp disarm_frame(:hold), do: Protocol.cmd_enable(0, false)

  defp send_disarm(socket, action) do
    frame = disarm_frame(action)

    with :ok <- :gen_tcp.send(socket, frame),
         :ok <- confirm_disarm(socket, frame, action) do
      :ok
    else
      {:error, reason} -> CommandFailed.reply(:disarm, reason)
    end
  end

  defp confirm_disarm(socket, <<transaction::16, _::32, register, _::binary>>, action) do
    deadline = System.monotonic_time(:millisecond) + @disarm_response_timeout_ms

    case {action, CommandSocket.receive_response(socket, transaction, register, <<>>, deadline)} do
      {_, {:ok, status, _}} when (status &&& 0x48) == 0 ->
        :ok

      {:stop, response} ->
        confirm_stopped(socket, response)

      {:hold, {:ok, status, _}} ->
        {:error, CommandRejected.exception(register: register, status_byte: status)}

      {:hold, {:error, reason}} ->
        {:error, reason}
    end
  end

  # A stopped controller can still report an existing arm error. In that case,
  # and when no stop acknowledgement arrived, verify the stopped state itself.
  defp confirm_stopped(socket, stop_response) do
    deadline = System.monotonic_time(:millisecond) + @disarm_response_timeout_ms

    register = Registers.get_state()

    with :ok <- :gen_tcp.send(socket, Protocol.build_frame(1, register, <<>>)),
         {:ok, status, <<4>>} when (status &&& 0x08) == 0 <-
           CommandSocket.receive_response(socket, 1, register, <<>>, deadline) do
      :ok
    else
      readback -> {:error, {:stop_unconfirmed, stop_response, readback}}
    end
  end

  # ── init/1 ──────────────────────────────────────────────────────────────────

  @impl BB.Controller
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    host = Keyword.fetch!(opts, :host)
    port = Keyword.get(opts, :port, 502)
    report_port = Keyword.get(opts, :report_port, 30_003)
    model = Keyword.get(opts, :model, :xarm6)
    loop_hz = Keyword.get(opts, :loop_hz, 100)
    heartbeat_interval_ms = Keyword.get(opts, :heartbeat_interval_ms, 1_000)
    disarm_action = Keyword.get(opts, :disarm_action, :stop)

    model_config = Model.get(model)
    controller_name = List.last(bb.path)

    # Subscribe before reconnecting. An arm transition can arrive while a
    # replacement controller is opening its sockets and verifying configuration.
    BB.subscribe(bb.robot, [:state_machine])
    blocked_epoch = ArmSession.fence_restart(bb, host, port)

    charlist_host = String.to_charlist(host)
    tcp_opts = [:binary, active: false, packet: :raw, send_timeout: 500, send_timeout_close: true]

    # Bounded connect timeouts: the default (:infinity) would let a
    # black-holed host stall the whole robot supervision tree for the OS
    # connect timeout (~75 s+).
    with {:ok, cmd_socket} <- :gen_tcp.connect(charlist_host, port, tcp_opts, @connect_timeout_ms),
         {:ok, report_socket} <-
           ReportStream.connect(charlist_host, report_port, @connect_timeout_ms) do
      ets = create_ets(bb.robot, controller_name, model_config.joints)
      :ets.insert(ets, {:endpoint, {host, port}})

      register_safety(bb, opts)

      # BB.Loop schedules against absolute monotonic deadlines, so the
      # control loop holds its configured rate rather than drifting by each
      # tick's processing time, and overruns surface as [:bb, :loop, :tick]
      # :skipped telemetry instead of a silent backlog of stale ticks.
      loop = start_loop(bb, loop_hz)

      state = %{
        bb: bb,
        options: Map.new(opts),
        host: host,
        port: port,
        report_port: report_port,
        model_config: model_config,
        controller_name: controller_name,
        loop: loop,
        loop_hz: loop_hz,
        heartbeat_ref: schedule_heartbeat(heartbeat_interval_ms),
        heartbeat_interval_ms: heartbeat_interval_ms,
        disarm_action: disarm_action,
        cmd_socket: cmd_socket,
        report_socket: report_socket,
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
        report_stale_ms: Keyword.get(opts, :report_stale_ms, 250),
        feedback_loss_fatal_ms: Keyword.get(opts, :feedback_loss_fatal_ms, 3_000),
        arm_frames: Accessory.registrations(bb.robot, controller_name),
        arm_epoch: nil,
        pending_arm: nil,
        blocked_epoch: blocked_epoch,
        hardware_fault_action: Keyword.get(opts, :hardware_fault_action, :latch),
        auto_clear_errors: Keyword.get(opts, :auto_clear_errors, true),
        error_report_grace_ms: Keyword.get(opts, :error_report_grace_ms, 0),
        error_report_grace_until: nil,
        ignore_error_codes: Keyword.get(opts, :ignore_error_codes, []),
        # Hardware config opts — read once during apply_hardware_config/1
        tcp_offset: Keyword.get(opts, :tcp_offset),
        tcp_load: Keyword.get(opts, :tcp_load),
        reduced_mode: Keyword.get(opts, :reduced_mode, false),
        reduced_tcp_speed: Keyword.get(opts, :reduced_tcp_speed),
        reduced_joint_speed: Keyword.get(opts, :reduced_joint_speed),
        reduced_joint_ranges: Keyword.get(opts, :reduced_joint_ranges),
        tcp_boundary: Keyword.get(opts, :tcp_boundary),
        fence_on: Keyword.get(opts, :fence_on, false)
      }

      with :ok <- validate_hardware_config(state),
           {:ok, state} <- apply_hardware_config(state),
           :ok <- :inet.setopts(cmd_socket, active: true) do
        # A lost BB safety controller cannot run its own callbacks. Let
        # supervisor shutdown reach terminate/2 on the surviving driver.
        Process.flag(:trap_exit, true)
        {:ok, state}
      else
        {:error, reason} ->
          terminate(reason, state)
          {:stop, reason}
      end
    else
      {:error, reason} ->
        error = ConnectionError.exception(host: host, port: port, reason: reason)
        Logger.error("[BB.Ufactory.Controller] #{Exception.message(error)}")
        {:stop, error}
    end
  end

  @mutable_options [
    :loop_hz,
    :heartbeat_interval_ms,
    :report_stale_ms,
    :feedback_loss_fatal_ms,
    :auto_clear_errors,
    :error_report_grace_ms,
    :ignore_error_codes,
    :hardware_fault_action,
    :disarm_action
  ]

  @impl BB.Controller
  def handle_options(opts, state) do
    with {:ok, next} <- Options.change(opts, state, @mutable_options) do
      if next.disarm_action != state.disarm_action, do: register_safety(state.bb, opts)

      next =
        if next.loop_hz != state.loop_hz do
          Loop.cancel(state.loop)
          %{next | loop: start_loop(state.bb, next.loop_hz)}
        else
          next
        end

      if next.report_stale_ms != state.report_stale_ms and is_integer(state.last_report_at) and
           not is_nil(state.report_socket) do
        :ets.insert(state.ets, {:feedback_until, state.last_report_at + next.report_stale_ms})
      end

      {:ok, update_heartbeat(next, state)}
    end
  end

  defp register_safety(bb, opts) do
    BB.Safety.register(__MODULE__,
      robot: bb.robot,
      path: bb.path,
      opts: Keyword.take(opts, [:host, :port, :model, :disarm_action, :normal_report_port])
    )
  end

  defp start_loop(bb, hz),
    do: bb |> Loop.new(clock: {:rate, hz}, label: :joint_control) |> Loop.arm()

  defp schedule_heartbeat(ms), do: :erlang.start_timer(ms, self(), :heartbeat)

  defp update_heartbeat(next, state) do
    # An outstanding GET_ERROR schedules the next heartbeat when it finishes.
    if state.heartbeat_ref && next.heartbeat_interval_ms != state.heartbeat_interval_ms do
      :erlang.cancel_timer(state.heartbeat_ref)
      %{next | heartbeat_ref: schedule_heartbeat(next.heartbeat_interval_ms)}
    else
      next
    end
  end

  # ── Control loop ─────────────────────────────────────────────────────────────

  @impl BB.Controller
  def handle_info(:tick, state) do
    # tick/1 re-arms the timer against the next absolute deadline before the
    # work runs, so a slow tick delays nothing and whole missed periods are
    # skipped rather than delivered back-to-back.
    {_dt, _skipped, loop} = Loop.tick(state.loop)
    state = %{state | loop: loop}

    case maybe_send_joint_move(state) do
      {:ok, state} ->
        {:noreply, state}

      {:fatal, reason, state} ->
        cmd_socket_fatal(reason, state)

      {:feedback_loss, state} ->
        feedback_loss_fatal(state)
    end
  end

  # ── Report socket ─────────────────────────────────────────────────────────────

  def handle_info({:report_bytes, socket, data, times}, %{report_socket: socket} = state) do
    {:noreply, drain_buffer(state.buffer <> data, state, times)}
  end

  def handle_info({:report_bytes, _, _, _}, state), do: {:noreply, state}

  def handle_info({:tcp, socket, data}, %{cmd_socket: socket} = state) do
    consume_responses(state.command_buffer <> data, state)
  end

  def handle_info({:tcp, _, _}, state), do: {:noreply, state}

  def handle_info({:tcp_closed, socket}, %{cmd_socket: socket} = state),
    do: cmd_socket_fatal(:closed, state)

  def handle_info({:tcp_error, socket, reason}, %{cmd_socket: socket} = state),
    do: cmd_socket_fatal(reason, state)

  def handle_info({:timeout, timer, {:command_timeout, id}}, state) do
    case state.pending do
      %{^id => %{timer: ^timer, receiver: receiver}} ->
        {:noreply,
         finish_request(receiver, {:error, :timeout}, %{
           state
           | pending: Map.delete(state.pending, id)
         })}

      _ ->
        {:noreply, state}
    end
  end

  def handle_info({:tcp_closed, socket}, %{report_socket: socket} = state) do
    Logger.warning("[BB.Ufactory.Controller] Report socket closed for #{state.controller_name}")
    {:noreply, schedule_report_reconnect(%{state | report_socket: nil})}
  end

  def handle_info({:tcp_closed, _stale_socket}, state), do: {:noreply, state}

  def handle_info({:tcp_error, socket, reason}, %{report_socket: socket} = state) do
    Logger.error(
      "[BB.Ufactory.Controller] Report socket error for #{state.controller_name}: #{inspect(reason)}"
    )

    {:noreply, schedule_report_reconnect(%{state | report_socket: nil})}
  end

  def handle_info({:tcp_error, _stale_socket, _reason}, state), do: {:noreply, state}

  def handle_info(:reconnect_report, %{report_socket: nil} = state) do
    host = String.to_charlist(state.host)

    case ReportStream.connect(host, state.report_port, @connect_timeout_ms) do
      {:ok, socket} ->
        Logger.info(
          "[BB.Ufactory.Controller] Report socket reconnected for #{state.controller_name}"
        )

        {:noreply,
         %{
           state
           | report_socket: socket,
             buffer: <<>>,
             last_report_at: nil,
             last_wrench_at: nil,
             reconnect_attempts: 0,
             report_reconnect_pending: false
         }}

      {:error, reason} ->
        attempts = state.reconnect_attempts + 1
        # Cap the exponent as well as the product: :math.pow(2, n) raises
        # ArithmeticError for very large n (~1024 attempts).
        delay = min(30_000, 1_000 * trunc(:math.pow(2, min(attempts, 15))))

        Logger.warning(
          "[BB.Ufactory.Controller] Report reconnect failed for #{state.controller_name}: #{inspect(reason)}, retrying in #{delay}ms"
        )

        Process.send_after(self(), :reconnect_report, delay)
        {:noreply, %{state | reconnect_attempts: attempts}}
    end
  end

  def handle_info(:reconnect_report, state) do
    {:noreply, %{state | report_reconnect_pending: false}}
  end

  # ── Heartbeat ─────────────────────────────────────────────────────────────────

  def handle_info({:timeout, timer, :heartbeat}, %{heartbeat_ref: timer} = state),
    do: handle_info(:heartbeat, %{state | heartbeat_ref: nil})

  def handle_info({:timeout, _, :heartbeat}, state), do: {:noreply, state}

  def handle_info(:heartbeat, state) do
    if state.heartbeat_ref, do: :erlang.cancel_timer(state.heartbeat_ref)
    state = %{state | heartbeat_ref: nil}

    with {:ok, state} <- send_command(Protocol.heartbeat(), state),
         {:ok, state} <-
           request(
             Protocol.cmd_get_error(0),
             {:poll, state.arm_epoch},
             @response_timeout_ms,
             state
           ) do
      {:noreply, state}
    else
      {:fatal, reason, state} -> cmd_socket_fatal(reason, state)
    end
  end

  # ── State machine subscription ─────────────────────────────────────────────────

  def handle_info(
        {:bb, [:state_machine], %Message{payload: %Transition{from: :disarmed, to: :armed}}},
        state
      ) do
    case BB.Safety.epoch(state.bb.robot) do
      {:ok, epoch} when epoch == state.arm_epoch or epoch == state.blocked_epoch ->
        {:noreply, state}

      {:ok, epoch} ->
        # A transition carries no epoch. If two arm events are already
        # queued, the first can observe the second's epoch. Defer setup
        # past queued disarms, which invalidate this token. Recheck the
        # epoch before every hardware write in arm_init_sequence/2.
        token = make_ref()
        send(self(), {:activate_arm, token, epoch})
        {:noreply, %{state | pending_arm: token}}

      :error ->
        {:noreply, ArmSession.close(state)}
    end
  end

  def handle_info({:activate_arm, token, epoch}, %{pending_arm: token} = state)
      when is_reference(token) do
    case arm_init_sequence(%{state | pending_arm: nil}, epoch) do
      {:ok, state} -> {:noreply, ArmSession.ready(state, epoch)}
      {:inactive, state} -> {:noreply, ArmSession.close(state)}
      {:fatal, reason, state} -> cmd_socket_fatal(reason, %{state | arm_epoch: epoch})
    end
  end

  def handle_info({:activate_arm, _, _}, state), do: {:noreply, state}

  # Safety and Robot.Runtime share this topic. Only the safety edges
  # revoke an arm epoch. In particular a custom pre-disarm command may
  # still need to move the arm before starting the hardware disarm.
  def handle_info(
        {:bb, [:state_machine], %Message{payload: %Transition{from: from, to: to}}},
        state
      )
      when from in [:armed, :disarming] and to in [:disarming, :disarmed, :error] do
    case send_command(disarm_frame(state.disarm_action), ArmSession.close(state)) do
      {:ok, state} -> {:noreply, state}
      {:fatal, reason, state} -> cmd_socket_fatal(reason, state)
    end
  end

  def handle_info({:bb, [:state_machine], %Message{payload: %Transition{}}}, state),
    do: {:noreply, state}

  # Keep the linked report reader's original failure semantics even
  # though we now trap exits for supervisor shutdown.
  def handle_info({:EXIT, _pid, :normal}, state), do: {:noreply, state}

  def handle_info({:EXIT, _pid, reason}, state),
    do: {:stop, {:linked_process_exit, reason}, ArmSession.fault(state)}

  # Catch-all: `use BB.Controller` only injects a default handle_info when the
  # module defines none, so without this clause any unexpected message shape
  # would crash an armed controller with a FunctionClauseError.
  def handle_info(msg, state) do
    Logger.debug(
      "[BB.Ufactory.Controller] Ignoring unexpected message for #{state.controller_name}: #{inspect(msg)}"
    )

    {:noreply, state}
  end

  # ── handle_call: send_command for actuators/sensors ─────────────────────────
  #
  # Command socket failure is fatal. Pending callers receive an error before
  # the controller stops and hands recovery to supervision and BB safety.

  @impl BB.Controller
  def handle_call({:send_motion, epoch, frame}, _from, state) do
    cond do
      not current_arm_epoch?(state, epoch) ->
        {:reply, CommandFailed.reply(:motion, :inactive_arm_epoch), state}

      match?(<<_::48, @move_cart, _::binary>>, frame) and feedback_stale?(state) ->
        {:reply, CommandFailed.reply(:cartesian_move, :stale_feedback), state}

      true ->
        case send_command(frame, state) do
          {:ok, state} ->
            retire_joint_targets(frame, state)
            {:reply, :ok, state}

          {:fatal, reason, state} ->
            {:stop, fatal_stop_reason(reason, state), {:error, reason}, state}
        end
    end
  end

  # GenServer.call timeout does not cancel a message in the mailbox. A
  # stalled controller may resume after an independent disable or re-arm.
  def handle_call({:disarm_request, deadline, request}, from, state) do
    if System.monotonic_time(:millisecond) < deadline and
         BB.Safety.epoch(state.bb.robot) == :error do
      handle_call(request, from, state)
    else
      {:reply, {:error, :expired_disarm_request}, state}
    end
  end

  def handle_call({:send_command, frame}, _from, state), do: reply_to_send(frame, state)

  def handle_call({:send_and_recv, frame}, from, state) do
    handle_call({:send_and_recv, frame, @response_timeout_ms}, from, state)
  end

  # Reserve space for the periodic poll and a free sequence number.
  def handle_call({:send_and_recv, _, _}, _from, state) when map_size(state.pending) >= 65_534,
    do: {:reply, {:error, :busy}, state}

  def handle_call({:send_and_recv, frame, timeout}, from, state) do
    case request(frame, from, timeout, state) do
      {:ok, state} ->
        {:noreply, state}

      {:fatal, reason, state} ->
        {:stop, fatal_stop_reason(reason, state), {:error, reason}, state}
    end
  end

  # ── handle_call: arm-frame registration ──────────────────────────────────────
  #
  # Accessories (gripper, linear track, F/T sensor) register the frames that
  # must be sent every time the robot arms. The controller sends them at the
  # END of its own arm sequence, guaranteeing the arm is in mode 0 / state 0
  # before any RS485 accessory command — ordering that a separate
  # [:state_machine] subscription in each accessory cannot provide, because
  # pubsub dispatch order across subscribers is unspecified.
  #
  # If the robot is already armed at registration time (e.g. an accessory
  # restarted on its own), the frames are sent immediately.

  def handle_call({:register_arm_frames, label, frames}, _from, state)
      when is_atom(label) and is_list(frames) do
    arm_frames = List.keystore(state.arm_frames, label, 0, {label, frames})
    state = %{state | arm_frames: arm_frames}

    if current_arm_epoch?(state, state.arm_epoch) do
      case send_arm_frames(frames, state, state.arm_epoch) do
        {result, state} when result in [:ok, :inactive] ->
          {:reply, :ok, state}

        # The frames did NOT reach the arm — the accessory must not believe
        # otherwise. The controller still stops (dead command socket).
        {:fatal, reason, state} ->
          {:stop, fatal_stop_reason(reason, state), {:error, reason}, state}
      end
    else
      {:reply, :ok, state}
    end
  end

  # ── handle_call: ETS table reference for actuators ──────────────────────────

  def handle_call(:feedback_health, _from, state) do
    {:reply, {:ok, FeedbackHealth.snapshot(state)}, state}
  end

  def handle_call(:get_ets, _from, state) do
    {:reply, state.ets, state}
  end

  # ── handle_call: model config for actuators ──────────────────────────────────

  def handle_call(:get_model_config, _from, state) do
    {:reply, state.model_config, state}
  end

  defp reply_to_send(frame, state) do
    case send_command(frame, state) do
      {:ok, state} ->
        {:reply, :ok, state}

      {:fatal, reason, state} ->
        {:stop, fatal_stop_reason(reason, state), {:error, reason}, state}
    end
  end

  # The tick and Cartesian send run in this process. Clear just the target
  # columns before acknowledging the switch; report values remain intact.
  defp retire_joint_targets(<<_::48, @move_cart, _::binary>>, state) do
    for i <- 1..state.model_config.joints do
      :ets.update_element(state.ets, i, [{4, nil}, {5, nil}, {6, nil}])
    end
  end

  defp retire_joint_targets(_frame, _state), do: :ok

  defp current_arm_epoch?(state, epoch) do
    is_integer(epoch) and state.arm_epoch == epoch and
      BB.Safety.epoch(state.bb.robot) == {:ok, epoch}
  end

  # ── terminate ─────────────────────────────────────────────────────────────────

  @impl BB.Controller
  def terminate(reason, state) do
    if reason == :shutdown and is_integer(state.arm_epoch), do: stop_before_close(state)
    if state[:loop], do: Loop.cancel(state.loop)
    if state[:heartbeat_ref], do: :erlang.cancel_timer(state.heartbeat_ref)
    if state.cmd_socket, do: :gen_tcp.close(state.cmd_socket)
    if state.report_socket, do: :gen_tcp.close(state.report_socket)
    :ok
  end

  # ── Private helpers ───────────────────────────────────────────────────────────

  # A :kill of BB.Safety.Controller skips every registered disarm. BB
  # then shuts down the hardware and starts a disarmed replacement. If
  # the previous driver is still locally armed, make a final best-effort
  # write on its live socket. This cannot certify that the hardware stopped.
  defp stop_before_close(state) do
    Logger.critical(
      "Shutting down #{inspect(state.bb.robot)} with an active xArm session. " <>
        "Attempting an unconfirmed stop. Verify the arm and accessories."
    )

    frames = [
      disarm_frame(state.disarm_action),
      if(state.arm_frames[:gripper], do: Protocol.cmd_gripper_enable(0, false)),
      if(state.arm_frames[:linear_track], do: Protocol.cmd_linear_track_enable(0, false)),
      if(state.arm_frames[:force_torque], do: Protocol.cmd_ft_sensor_enable(0, false))
    ]

    frames
    |> Enum.reject(&is_nil/1)
    |> Enum.reduce_while(state, fn frame, acc ->
      case send_command(frame, acc) do
        {:ok, next} -> {:cont, next}
        {:fatal, _, _} -> {:halt, acc}
      end
    end)
  end

  # ── Hardware configuration ────────────────────────────────────────────────────
  #
  # Sends persistent arm configuration commands immediately after TCP connections
  # are established. Each helper is a no-op when the corresponding opt is nil/false.
  # Validate every option before the first write. The fence also requires
  # acknowledgement and readback. The remaining writes log transport errors.

  defp validate_hardware_config(state) do
    case Options.hardware(state) do
      :ok -> :ok
      {:error, :tcp_boundary} -> CommandFailed.reply(:tcp_boundary, :invalid_limits)
      {:error, key} -> CommandFailed.reply(key, :invalid_configuration)
    end
  end

  defp apply_hardware_config(state) do
    state =
      state
      |> maybe_send_tcp_offset()
      |> maybe_send_tcp_load()
      |> maybe_send_reduced_tcp_speed()
      |> maybe_send_reduced_joint_speed()
      |> maybe_send_reduced_joint_ranges()

    with {:ok, state} <- configure_fence(state) do
      {:ok, maybe_send_reduced_mode(state)}
    end
  end

  defp maybe_send_tcp_offset(%{tcp_offset: {x, y, z, roll, pitch, yaw}} = state) do
    frame = Protocol.cmd_set_tcp_offset(state.txn_id, x, y, z, roll, pitch, yaw)
    log_config_send("tcp_offset", :gen_tcp.send(state.cmd_socket, frame), state)
    %{state | txn_id: next_txn(state.txn_id)}
  end

  defp maybe_send_tcp_offset(state), do: state

  defp maybe_send_tcp_load(%{tcp_load: {mass, cx, cy, cz}} = state) do
    frame = Protocol.cmd_set_tcp_load(state.txn_id, mass, cx, cy, cz)
    log_config_send("tcp_load", :gen_tcp.send(state.cmd_socket, frame), state)
    %{state | txn_id: next_txn(state.txn_id)}
  end

  defp maybe_send_tcp_load(state), do: state

  defp maybe_send_reduced_tcp_speed(%{reduced_tcp_speed: speed} = state) when not is_nil(speed) do
    frame = Protocol.cmd_set_reduced_tcp_speed(state.txn_id, speed * 1.0)
    log_config_send("reduced_tcp_speed", :gen_tcp.send(state.cmd_socket, frame), state)
    %{state | txn_id: next_txn(state.txn_id)}
  end

  defp maybe_send_reduced_tcp_speed(state), do: state

  defp maybe_send_reduced_joint_speed(%{reduced_joint_speed: speed} = state)
       when not is_nil(speed) do
    frame = Protocol.cmd_set_reduced_joint_speed(state.txn_id, speed * 1.0)
    log_config_send("reduced_joint_speed", :gen_tcp.send(state.cmd_socket, frame), state)
    %{state | txn_id: next_txn(state.txn_id)}
  end

  defp maybe_send_reduced_joint_speed(state), do: state

  defp maybe_send_reduced_joint_ranges(%{reduced_joint_ranges: ranges} = state)
       when is_list(ranges) and length(ranges) == 7 do
    frame = Protocol.cmd_set_reduced_joint_ranges(state.txn_id, ranges)
    log_config_send("reduced_joint_ranges", :gen_tcp.send(state.cmd_socket, frame), state)
    %{state | txn_id: next_txn(state.txn_id)}
  end

  defp maybe_send_reduced_joint_ranges(state), do: state

  defp configure_fence(%{tcp_boundary: nil, fence_on: false} = state), do: {:ok, state}

  defp configure_fence(%{tcp_boundary: {xmin, xmax, ymin, ymax, zmin, zmax}} = state) do
    limits = [xmax, xmin, ymax, ymin, zmax, zmin]
    frame = Protocol.cmd_set_tcp_boundary(state.txn_id, xmin, xmax, ymin, ymax, zmin, zmax)
    expected = for limit <- limits, into: <<>>, do: <<limit::signed-16>>

    with {:ok, _, state} <- config_exchange(frame, state),
         {:ok, response, state} <-
           config_exchange(
             Protocol.build_frame(state.txn_id, Registers.get_reduced_state(), <<>>),
             state
           ),
         <<_mode, ^expected::binary-size(12), _::binary>> <- response do
      enable_fence(state)
    else
      {:error, reason} -> {:error, reason}
      _ -> CommandFailed.reply(:tcp_boundary, :readback_mismatch)
    end
  end

  defp enable_fence(%{fence_on: false} = state), do: {:ok, state}

  defp enable_fence(state) do
    with {:ok, _, state} <- config_exchange(Protocol.cmd_set_fence_on(state.txn_id, true), state),
         do: {:ok, state}
  end

  # During init the command socket is still passive, so verification completes
  # before any runtime caller can submit a command.
  defp config_exchange(<<id::16, _::32, register, _::binary>> = frame, state) do
    deadline = System.monotonic_time(:millisecond) + @response_timeout_ms

    with :ok <- :gen_tcp.send(state.cmd_socket, frame),
         {:ok, status, params} <-
           CommandSocket.receive_response(state.cmd_socket, id, register, <<>>, deadline) do
      if (status &&& 0x48) == 0 do
        {:ok, params, %{state | txn_id: next_txn(id)}}
      else
        {:error, CommandRejected.exception(register: register, status_byte: status)}
      end
    else
      {:error, reason} -> CommandFailed.reply(:fence_configuration, reason)
    end
  end

  defp maybe_send_reduced_mode(%{reduced_mode: true} = state) do
    frame = Protocol.cmd_set_reduced_mode(state.txn_id, true)
    log_config_send("reduced_mode", :gen_tcp.send(state.cmd_socket, frame), state)
    %{state | txn_id: next_txn(state.txn_id)}
  end

  defp maybe_send_reduced_mode(state), do: state

  defp log_config_send(_key, :ok, _state), do: :ok

  defp log_config_send(key, {:error, reason}, state) do
    Logger.warning(
      "[BB.Ufactory.Controller] #{key} config send failed for #{state.controller_name}: #{inspect(reason)}"
    )
  end

  defp create_ets(robot, controller_name, joint_count) do
    table_name = ArmSession.table_name(robot, controller_name)

    # Always hand out the NAME, not a tid: actuators cache this handle, and
    # name-based access survives a controller crash-restart (the restarted
    # controller re-registers the name), while a stale tid would make every
    # actuator ETS call raise. :ets.new/2 with :named_table returns the name.
    ets =
      case :ets.whereis(table_name) do
        :undefined -> :ets.new(table_name, [:public, :set, :named_table])
        _existing -> table_name
      end

    # Pre-populate per-joint rows
    for i <- 1..joint_count do
      :ets.insert(ets, {i, nil, nil, nil, nil, nil})
    end

    # Arm-level row
    :ets.insert(ets, {:arm, 0, 0, nil})
    :ets.insert(ets, {:arm_epoch, nil})

    ets
  end

  defp maybe_send_joint_move(state) do
    joint_count = state.model_config.joints
    epoch = state.arm_epoch

    rows =
      for i <- 1..joint_count,
          {^i, position, _torque, target, speed, target_epoch} <- :ets.lookup(state.ets, i) do
        if target_epoch == epoch, do: {position, target, speed}, else: {position, nil, nil}
      end

    pending? = Enum.any?(rows, fn {_position, target, _speed} -> target != nil end)

    cond do
      not current_arm_epoch?(state, epoch) ->
        {:ok, %{state | feedback_stale_since: nil}}

      feedback_stale?(state) ->
        handle_stale_feedback(state)

      not pending? or length(rows) != joint_count ->
        {:ok, %{state | feedback_stale_since: nil, feedback_stale_logged: false}}

      true ->
        state = %{state | feedback_stale_since: nil, feedback_stale_logged: false}
        dispatch_joint_move(rows, state)
    end
  end

  defp dispatch_joint_move(rows, state) do
    positions =
      Enum.map(rows, fn {position, target, _speed} -> target || position end)

    # Never substitute a default for an unknown joint position: commanding
    # 0.0 for joints whose current angle has not yet been reported would
    # sweep the whole arm toward the zero pose. Skip the tick until a report
    # frame has populated every joint.
    if Enum.any?(positions, &is_nil/1) do
      {:ok, log_move_skip_once(state)}
    else
      {speed, accel} = batch_rates(rows, state)

      frame = Protocol.cmd_move_joints(state.txn_id, positions, speed, accel)

      if current_arm_epoch?(state, state.arm_epoch) do
        send_command(frame, %{state | move_skip_logged: false})
      else
        {:ok, state}
      end
    end
  end

  # The wire carries a single speed and acceleration for every moved
  # joint. Intersect all active topology caps, including a one-sided cap
  # below the firmware speed hint floor.
  defp batch_rates(rows, state) do
    max_speed = state.model_config.max_speed_rads

    limits =
      for {{_, target, hint}, i} <- Enum.with_index(rows, 1), target != nil do
        {speed, accel} = :ets.lookup_element(state.ets, {:rate_limits, i}, 2, {max_speed, nil})
        {min(speed, max(hint || max_speed, 0.01)), accel}
      end

    speed = Enum.reduce(limits, max_speed, fn {speed, _}, cap -> min(speed, cap) end)
    accel = Enum.reduce(limits, speed * 10.0, fn {_, accel}, cap -> min(accel || cap, cap) end)
    {speed, accel}
  end

  # Reports are pushed at ~100 Hz, so feedback is stale when the report socket
  # is down or no frame has arrived within report_stale_ms. Streaming moves
  # against frozen positions would command the arm blind: joints without an
  # explicit target are re-driven to their last-known (possibly wrong) angle.
  defp feedback_stale?(state) do
    state.report_socket == nil or state.last_report_at == nil or
      System.monotonic_time(:millisecond) - state.last_report_at > state.report_stale_ms
  end

  defp handle_stale_feedback(state) do
    now = System.monotonic_time(:millisecond)
    since = state.feedback_stale_since || now
    state = %{state | feedback_stale_since: since}

    if now - since >= state.feedback_loss_fatal_ms do
      {:feedback_loss, state}
    else
      {:ok, log_feedback_stale_once(state)}
    end
  end

  defp log_feedback_stale_once(%{feedback_stale_logged: true} = state), do: state

  defp log_feedback_stale_once(state) do
    Logger.warning(
      "[BB.Ufactory.Controller] Skipping joint moves for #{state.controller_name}: " <>
        "report feedback stale (socket down or no frame within #{state.report_stale_ms} ms)"
    )

    %{state | feedback_stale_logged: true}
  end

  # A dead report link must not leave the robot armed and blind indefinitely:
  # after feedback_loss_fatal_ms of continuous staleness while armed,
  # latch the session before handing reconnection to supervision.
  defp feedback_loss_fatal(state) do
    error =
      ConnectionError.exception(
        host: state.host,
        port: state.report_port,
        reason: :report_feedback_loss
      )

    Logger.error(
      "[BB.Ufactory.Controller] No report feedback for #{state.feedback_loss_fatal_ms} ms " <>
        "while armed for #{state.controller_name} — stopping controller"
    )

    BB.Safety.report_error(state.bb.robot, state.bb.path, error)
    {:stop, error, ArmSession.fault(state)}
  end

  defp log_move_skip_once(%{move_skip_logged: true} = state), do: state

  defp log_move_skip_once(state) do
    Logger.warning(
      "[BB.Ufactory.Controller] Skipping joint move for #{state.controller_name}: " <>
        "current position unknown for one or more joints (no report frame yet)"
    )

    %{state | move_skip_logged: true}
  end

  defp drain_buffer(buffer, state, times) do
    case Report.parse_report(buffer) do
      {:ok, report, rest} ->
        state = update_from_report(report, state, times)
        drain_buffer(rest, %{state | buffer: rest}, times)

      {:more} ->
        %{state | buffer: buffer}

      {:error, reason} ->
        # The stream is desynchronized (corrupt length prefix); frame
        # boundaries cannot be recovered mid-stream. Drop the connection and
        # resync via reconnect.
        Logger.error(
          "[BB.Ufactory.Controller] Malformed report frame for #{state.controller_name}: " <>
            "#{inspect(reason)} — resetting report socket"
        )

        if state.report_socket, do: :gen_tcp.close(state.report_socket)
        schedule_report_reconnect(%{state | report_socket: nil, buffer: <<>>})
    end
  end

  # Schedules exactly one reconnect chain. :tcp_error followed by :tcp_closed
  # (a legal inet delivery sequence) or a parse error racing a close must not
  # start parallel timer chains, so scheduling is guarded by a pending flag
  # that only the :reconnect_report handler clears.
  defp schedule_report_reconnect(state) do
    :ets.insert(state.ets, {:feedback_until, nil})

    if state.report_reconnect_pending do
      state
    else
      Process.send_after(self(), :reconnect_report, 1_000)
      %{state | report_reconnect_pending: true, reconnect_attempts: 0}
    end
  end

  defp update_from_report(report, state, {received_ns, wall_time}) do
    # BB history keys each joint by monotonic nanoseconds. Break ties in
    # wire order, but keep wall time and the freshness gate tied to the
    # reader's actual receive time. These are not device sampling times.
    sample_ns = max(received_ns, (state.last_sample_ns || received_ns - 1) + 1)
    timestamps = {sample_ns, wall_time}
    last_report_at = System.convert_time_unit(received_ns, :nanosecond, :millisecond)
    state = %{state | last_report_at: last_report_at, last_sample_ns: sample_ns}
    joint_count = state.model_config.joints
    angles = Enum.take(report.angles, joint_count)
    torques = Enum.take(report.torques, joint_count)

    # Update ONLY the current_position/current_torque columns. The Joint
    # actuator writes the set_position column from its own process; a
    # read-whole-row-then-insert here could interleave with that write and
    # resurrect a stale target — silently dropping a fresh command, or
    # undoing a Stop/Hold brake latch. :ets.update_element/3 is atomic and
    # leaves the actuator's column untouched.
    angles
    |> Enum.zip(torques)
    |> Enum.with_index(1)
    |> Enum.each(fn {{angle, torque}, idx} ->
      :ets.update_element(state.ets, idx, [{2, angle}, {3, torque}]) ||
        :ets.insert(state.ets, {idx, angle, torque, nil, nil, nil})
    end)

    :ets.insert(state.ets, {:feedback_until, last_report_at + state.report_stale_ms})

    # Update arm-level row
    [x, y, z, roll, pitch, yaw] = report.pose
    :ets.insert(state.ets, {:arm, report.state, report.mode, {x, y, z, roll, pitch, yaw}})

    joint_names = Enum.take(@all_joint_names, joint_count)

    publish_report_message(
      state,
      timestamps,
      [],
      JointState,
      names: joint_names,
      positions: angles,
      efforts: torques
    )

    publish_report_message(
      state,
      timestamps,
      [:tcp_pose],
      CartesianPose,
      x: x,
      y: y,
      z: z,
      roll: roll,
      pitch: pitch,
      yaw: yaw
    )

    state = maybe_publish_wrench(report, state, timestamps)

    state = maybe_report_error(report, state)
    maybe_publish_arm_status(report, state, timestamps)
  end

  defp publish_report_message(state, {monotonic_time, wall_time}, suffix, payload, fields) do
    case Message.new(payload, state.controller_name, fields,
           monotonic_time: monotonic_time,
           wall_time: wall_time
         ) do
      {:ok, message} ->
        BB.publish(state.bb.robot, [:sensor, state.controller_name | suffix], message)

      {:error, reason} ->
        Logger.warning(
          "[BB.Ufactory.Controller] Failed to build #{inspect(payload)} message: #{inspect(reason)}"
        )
    end
  end

  defp maybe_publish_wrench(%{ft_filtered: [fx, fy, fz, tx, ty, tz]}, state, timestamps) do
    publish_report_message(
      state,
      timestamps,
      [:wrench],
      Wrench,
      fx: fx,
      fy: fy,
      fz: fz,
      tx: tx,
      ty: ty,
      tz: tz
    )

    Map.put(state, :last_wrench_at, state.last_report_at)
  end

  defp maybe_publish_wrench(_report, state, _timestamps), do: state

  # Publishes ArmStatus when state, mode, error_code, or warn_code changes.
  # The real-time report supplies state and mode; GET_ERROR supplies both codes.
  defp maybe_publish_arm_status(report, state, timestamps) do
    {error_code, warn_code} = state.polled_codes
    current = {report.state, report.mode, error_code, warn_code}

    if current != state.last_arm_status do
      publish_report_message(
        state,
        timestamps,
        [:arm_status],
        ArmStatus,
        state: report.state,
        mode: report.mode,
        error_code: error_code,
        warn_code: warn_code
      )

      %{state | last_arm_status: current}
    else
      state
    end
  end

  defp finish_request({:poll, epoch}, result, state) do
    state = %{state | heartbeat_ref: schedule_heartbeat(state.heartbeat_interval_ms)}
    # A reply from before the last arm/clear cannot fault the new session.
    if epoch == state.arm_epoch, do: update_polled_status(result, state), else: state
  end

  defp finish_request(from, result, state) do
    GenServer.reply(from, result)
    state
  end

  defp update_polled_status({:ok, {_reg, status, <<error, warn>>}, _}, state)
       when (status &&& 0x08) == 0 do
    state = %{state | polled_codes: {error, warn}}
    state = maybe_report_error(%{error_code: error}, state)

    case state.last_arm_status do
      {arm, mode, _, _} ->
        times = {System.monotonic_time(:nanosecond), System.system_time(:nanosecond)}
        maybe_publish_arm_status(%{state: arm, mode: mode}, state, times)

      nil ->
        state
    end
  end

  defp update_polled_status(_, state), do: state

  defp maybe_report_error(%{error_code: error_code} = _report, state)
       when is_integer(error_code) and error_code != 0 and
              error_code != state.last_error_code do
    cond do
      error_code in state.ignore_error_codes ->
        Logger.debug(
          "[BB.Ufactory.Controller] Ignoring error code #{error_code} (#{HardwareFault.describe(error_code)}) for #{state.controller_name}"
        )

        %{state | last_error_code: error_code}

      state.error_report_grace_until != nil and
          System.monotonic_time(:millisecond) < state.error_report_grace_until ->
        Logger.debug(
          "[BB.Ufactory.Controller] Suppressing error code #{error_code} during post-arm grace period for #{state.controller_name}"
        )

        # Deliberately do NOT record the code in last_error_code: the guard on
        # this function skips codes equal to last_error_code, so recording a
        # suppressed code would permanently silence a fault that persists past
        # the grace window. Leaving it unrecorded means the first poll after
        # grace expiry sees a "new" code and reports it.
        state

      true ->
        error =
          HardwareFault.exception(
            error_code: error_code,
            description: HardwareFault.describe(error_code)
          )

        BB.Safety.report_error(state.bb.robot, state.bb.path, error)
        state = %{state | last_error_code: error_code}
        if state.hardware_fault_action == :latch, do: ArmSession.fault(state), else: state
    end
  end

  defp maybe_report_error(%{error_code: 0}, state) do
    %{state | last_error_code: 0}
  end

  defp maybe_report_error(_report, state), do: state

  # Full xArm init sequence: clear stale errors, enable motors, set position
  # control mode, set state to ready. Without this sequence (especially
  # set_mode(0) and set_state(0)), the arm may remain in a stopped state
  # after recovering from faults. Registered accessory arm frames (gripper /
  # linear track enable, F/T sensor enable) are sent last, once the arm is in
  # mode 0 / state 0.
  defp arm_init_sequence(state, epoch) do
    with {:ok, state} <- maybe_clean_error(state, epoch),
         {:ok, state} <- send_arm_frame(Protocol.cmd_enable(state.txn_id, true), state, epoch),
         {:ok, state} <- send_arm_frame(Protocol.cmd_set_mode(state.txn_id, 0), state, epoch),
         {:ok, state} <- send_arm_frame(Protocol.cmd_set_state(state.txn_id, 0), state, epoch) do
      # Re-read the live registry on every arm to include disarmed speed
      # changes even when the controller itself did not restart.
      state.arm_frames
      |> Keyword.merge(Accessory.registrations(state.bb.robot, state.controller_name))
      |> Enum.flat_map(fn {_label, frames} -> frames end)
      |> send_arm_frames(state, epoch)
    end
  end

  defp maybe_clean_error(%{auto_clear_errors: false} = state, _epoch), do: {:ok, state}

  defp maybe_clean_error(state, epoch) do
    grace_until = System.monotonic_time(:millisecond) + state.error_report_grace_ms

    case send_arm_frame(Protocol.cmd_clean_error(state.txn_id), state, epoch) do
      {:ok, state} -> {:ok, %{state | error_report_grace_until: grace_until}}
      fatal -> fatal
    end
  end

  # The controller owns the transaction sequence, including prebuilt
  # accessory frames. Never reuse an outstanding request's transaction.
  defp send_command(<<_::16, body::binary>>, state) do
    id = state.txn_id

    case :gen_tcp.send(state.cmd_socket, <<id::16, body::binary>>) do
      :ok -> {:ok, %{state | txn_id: available_txn(next_txn(id), state.pending)}}
      {:error, reason} -> {:fatal, reason, state}
    end
  end

  defp request(<<_::48, register, _::binary>> = frame, receiver, timeout, state) do
    id = state.txn_id

    with {:ok, state} <- send_command(frame, state) do
      timer = :erlang.start_timer(timeout, self(), {:command_timeout, id})

      entry = %{
        register: register,
        receiver: receiver,
        timer: timer,
        deadline: System.monotonic_time(:millisecond) + timeout
      }

      {:ok, %{state | pending: Map.put(state.pending, id, entry)}}
    end
  end

  defp available_txn(id, pending) when is_map_key(pending, id),
    do: available_txn(next_txn(id), pending)

  defp available_txn(id, _pending), do: id

  defp consume_responses(buffer, state) do
    case Protocol.parse_response(buffer) do
      {:ok, response, rest} ->
        <<id::16, _::binary>> = buffer
        state = complete_transaction(id, response, state)
        consume_responses(rest, state)

      {:more} ->
        {:noreply, %{state | command_buffer: buffer}}

      {:error, reason} ->
        cmd_socket_fatal(reason, state)
    end
  end

  defp complete_transaction(id, {register, _, _} = response, state) do
    case state.pending do
      %{^id => %{register: ^register} = entry} ->
        :erlang.cancel_timer(entry.timer)

        result =
          if System.monotonic_time(:millisecond) < entry.deadline,
            do: {:ok, response, <<>>},
            else: {:error, :timeout}

        finish_request(entry.receiver, result, %{state | pending: Map.delete(state.pending, id)})

      _ ->
        state
    end
  end

  defp send_arm_frames(frames, state, epoch) do
    Enum.reduce_while(frames, {:ok, state}, fn frame, {:ok, state} ->
      case send_arm_frame(frame, state, epoch) do
        {:ok, state} -> {:cont, {:ok, state}}
        failure -> {:halt, failure}
      end
    end)
  end

  defp send_arm_frame(frame, state, epoch) do
    if BB.Safety.epoch(state.bb.robot) == {:ok, epoch} do
      send_command(frame, state)
    else
      {:inactive, state}
    end
  end

  # Report the failure, explicitly fence the hardware session, and
  # returns the exception to use as the GenServer stop reason.
  defp fatal_stop_reason(reason, state) do
    for {_id, %{receiver: from}} <- state.pending, not match?({:poll, _}, from) do
      GenServer.reply(from, {:error, reason})
    end

    error = ConnectionError.exception(host: state.host, port: state.port, reason: reason)

    Logger.error(
      "[BB.Ufactory.Controller] Command socket failed for #{state.controller_name}: " <>
        "#{inspect(reason)} — stopping controller"
    )

    BB.Safety.report_error(state.bb.robot, state.bb.path, error)
    ArmSession.fault(state)
    error
  end

  defp cmd_socket_fatal(reason, state) do
    {:stop, fatal_stop_reason(reason, state), state}
  end

  defp next_txn(txn_id), do: rem(txn_id + 1, 65_536)
end
