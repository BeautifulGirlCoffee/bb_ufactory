# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.SimulatorTest do
  @moduledoc """
  Integration tests against the UFACTORY firmware simulator running in Docker.

  Unlike `sim_test.exs` (which mocks the controller with bb's kinematic
  simulation), these tests exercise the REAL `BB.Ufactory.Controller` and the
  real wire protocol against UFACTORY's own firmware — the closest thing to
  hardware testing without an arm.

  Built on the public `BB.Ufactory.SimulatorCase` / `BB.Ufactory.Simulator`
  API (this suite doubles as its reference consumer). Start the simulator,
  then include the tag:

      mix bb_ufactory.sim start
      mix test --include simulator
      mix bb_ufactory.sim stop

  ## Model coverage

  The suite is parameterized over every supported arm model via `SIM_MODEL`
  (default `xarm6`) — start the matching firmware and pass the same value:

      mix bb_ufactory.sim start lite6
      SIM_MODEL=lite6 mix test --include simulator

  Kinematics assertions use the firmware's own report stream as ground truth
  so they hold for any model. CI runs the suite against all five models in a
  matrix.

  Simulator quirks (MOTION_EN, status flag bits, IS_TCP_LIMIT semantics,
  self-collision masking joint limits) are documented on
  `BB.Ufactory.Simulator`.
  """

  use BB.Ufactory.SimulatorCase

  alias BB.Ufactory.Message.CartesianPose
  alias BB.Ufactory.Message.Command.CartesianMove
  alias BB.Ufactory.Model

  @model String.to_existing_atom(System.get_env("SIM_MODEL", "xarm6"))
  @joints Model.joint_count(@model)

  # Per-model joint-limit boundary probe: {joint_index, inside_rad, beyond_rad}.
  # Each targets a joint whose limit in BB.Ufactory.Model was corrected in the
  # 2026-07-18 review, so this test firmware-validates the corrected table:
  # the inside value must complete without error, the beyond value must trip
  # firmware error 23 (Joints Angle Exceed Limit) at the model's true limit.
  # (Self-collision checking is disabled during the probe — the firmware's
  # collision model otherwise fires first on folded poses and masks the
  # limit behavior.)
  @limit_probe %{
    # J3 upper limit 0.191986
    xarm5: {3, 0.15, 0.6},
    xarm6: {3, 0.15, 0.6},
    # J4 lower limit -0.191986 — the axis whose range was shipped inverted
    xarm7: {4, -0.15, -0.6},
    # J5 ±2.1642 — was wrongly ±π
    lite6: {5, 2.1, 2.5},
    # J5 ±2.1642 — was wrongly {-1.693, +π}
    xarm850: {5, 2.1, 2.5}
  }

  test "firmware reads back the requested workspace limits in millimetres" do
    {:ok, cmd} = connect_command()
    get_limits = Protocol.build_frame(0, 0x35, <<>>)

    try do
      assert {:ok,
              {0x35, _,
               <<_mode, xmax::signed-16, xmin::signed-16, ymax::signed-16, ymin::signed-16,
                 zmax::signed-16, zmin::signed-16, _::binary>>}, _} =
               command(cmd, get_limits)

      try do
        frame = Protocol.cmd_set_tcp_boundary(1, -601, 602, -603, 604, -205, 806)
        assert {:ok, {0x34, _, _}, _} = command(cmd, frame)

        assert {:ok,
                {0x35, _,
                 <<_mode, 602::signed-16, -601::signed-16, 604::signed-16, -603::signed-16,
                   806::signed-16, -205::signed-16, _::binary>>}, _} =
                 command(cmd, get_limits)
      after
        original = Protocol.cmd_set_tcp_boundary(2, xmin, xmax, ymin, ymax, zmin, zmax)
        assert {:ok, {0x34, _, _}, _} = command(cmd, original)
      end
    after
      :gen_tcp.close(cmd)
    end
  end

  # ── Connection & heartbeat ──────────────────────────────────────────────────

  describe "command socket" do
    test "heartbeat gets a GET_STATE response and the connection stays usable" do
      {:ok, socket} = connect_command()

      assert {:ok, {0x0D, _status, <<_state::8>>}, _rest} =
               command(socket, Protocol.heartbeat())

      assert {:ok, {0x0F, _status, <<_err::8, _warn::8>>}, _rest} =
               command(socket, Protocol.cmd_get_error(1))

      :gen_tcp.close(socket)
    end

    test "connection survives 12 seconds of idle with 1 Hz heartbeats" do
      # Validates the heartbeat frame as a keep-alive: the firmware drops
      # idle command connections after ~10 s, so surviving 12 s of
      # heartbeat-only traffic proves the frame is accepted.
      {:ok, socket} = connect_command()

      for _ <- 1..12 do
        send_frame(socket, Protocol.heartbeat())
        Process.sleep(1_000)
      end

      assert {:ok, {0x0F, _status, _params}, _rest} =
               command(socket, Protocol.cmd_get_error(99))

      :gen_tcp.close(socket)
    end
  end

  describe "report socket" do
    test "streams parseable real-time frames with sane joint data" do
      {:ok, socket} = connect_report()

      # Parse several consecutive frames to prove framing stays in sync.
      {:ok, first, rest} = read_report(socket)

      reports =
        Enum.reduce(1..4, {[first], rest}, fn _, {acc, buf} ->
          {:ok, r, rest} = read_report(socket, buf)
          {[r | acc], rest}
        end)
        |> elem(0)

      for r <- reports do
        assert length(r.angles) == 7
        assert length(r.pose) == 6
        Enum.each(r.angles, fn a -> assert abs(a) <= 2 * :math.pi() + 0.1 end)
      end

      :gen_tcp.close(socket)
    end
  end

  # ── Kinematics / workspace API against real firmware ───────────────────────

  describe "firmware kinematics" do
    setup do
      {:ok, socket} = connect_command()
      prepare_arm(socket)
      on_exit(fn -> :gen_tcp.close(socket) end)
      %{socket: socket}
    end

    if @model == :xarm6 do
      alias BB.Robot.Kinematics
      alias BB.Ufactory.Robots.XArm6

      test "BB and the firmware agree on flange position and orientation", %{socket: socket} do
        robot = XArm6.robot()

        for angles <- [
              [0.17, -0.35, -0.75, 0.41, 0.5, -0.18],
              [-0.8, 0.45, -1.9, -0.4, 1.18, 1.4],
              [1.5, -0.5, -0.31, 1.25, -0.35, -2.7]
            ] do
          assert {:ok, {0x2C, _status, params}, _rest} =
                   command(socket, Protocol.cmd_get_fk(0, angles))

          assert {:ok, {x, y, z, roll, pitch, yaw}} = Protocol.parse_fk_response(params)

          pose = CartesianPose.new!(:xarm, x: x, y: y, z: z, roll: roll, pitch: pitch, yaw: yaw)
          firmware = BB.Ufactory.to_geometry(pose).payload.transform
          positions = Map.new(Enum.zip([:j1, :j2, :j3, :j4, :j5, :j6], angles))
          model = Kinematics.forward_kinematics(robot, positions, :link6)

          for index <- 0..11 do
            assert_in_delta elem(model.m, index), elem(firmware.m, index), 0.001
          end
        end
      end

      test "FK of the zero pose matches the xArm6 kinematic model", %{socket: socket} do
        assert {:ok, {0x2C, _status, params}, _rest} =
                 command(socket, Protocol.cmd_get_fk(0, List.duplicate(0.0, 6)))

        assert {:ok, {x, y, z, roll, _pitch, _yaw}} = Protocol.parse_fk_response(params)

        # xArm6 all-zeros TCP pose: x = 207 mm, z = 112 mm, tool pointing down.
        assert_in_delta x, 207.0, 1.0
        assert_in_delta y, 0.0, 1.0
        assert_in_delta z, 112.0, 1.0
        assert_in_delta abs(roll), :math.pi(), 0.01
      end
    end

    test "FK of the reported joint angles matches the reported TCP pose",
         %{socket: socket} do
      # Model-independent FK check: the firmware's own report stream is the
      # ground truth — FK of the current joint angles must land on the
      # current TCP pose for every model.
      {:ok, report} = current_state()
      angles = Enum.take(report.angles, @joints)
      [px, py, pz | _] = report.pose

      assert {:ok, {0x2C, _status, params}, _rest} =
               command(socket, Protocol.cmd_get_fk(0, angles))

      assert {:ok, {x, y, z, _r, _p, _yw}} = Protocol.parse_fk_response(params)
      assert_in_delta x, px, 2.0
      assert_in_delta y, py, 2.0
      assert_in_delta z, pz, 2.0
    end

    test "IK round-trips through FK for a reachable pose", %{socket: socket} do
      # The arm's current pose is reachable by definition on every model.
      {:ok, report} = current_state()
      [px, py, pz, roll, pitch, yaw] = report.pose
      pose = {px, py, pz, roll, pitch, yaw}

      assert {:ok, {0x2B, _status, ik_params}, _rest} =
               command(socket, Protocol.cmd_get_ik(0, pose))

      assert {:ok, angles} = Protocol.parse_ik_response(ik_params)

      assert {:ok, {0x2C, _status, fk_params}, _rest} =
               command(socket, Protocol.cmd_get_fk(1, angles))

      assert {:ok, {x, y, z, _r, _p, _yw}} = Protocol.parse_fk_response(fk_params)

      assert_in_delta x, px, 5.0
      assert_in_delta y, py, 5.0
      assert_in_delta z, pz, 5.0
    end

    test "reachable?/3 distinguishes reachable from unreachable poses",
         %{socket: socket} do
      # The public reachability probe (FK ∘ IK round-trip): the arm's
      # current pose must count as reachable; a pose 2 m out is beyond every
      # supported model's reach (Lite6 440 mm … UF850 850 mm).
      {:ok, report} = current_state()
      [px, py, pz, roll, pitch, yaw] = report.pose

      assert {:ok, true} = reachable?(socket, {px, py, pz, roll, pitch, yaw})
      assert {:ok, false} = reachable?(socket, {2000.0, 0.0, 300.0, :math.pi(), 0.0, 0.0})
    end

    test "limit checks respond with parseable results", %{socket: socket} do
      # The simulator's limit checks validate against the *configured*
      # boundary (none by default), so only protocol-level correctness is
      # asserted here; boundary semantics are a physical-hardware test.
      assert {:ok, {0x2E, _status, params}, _rest} =
               command(
                 socket,
                 Protocol.cmd_tcp_limit_check(0, {300.0, 0.0, 300.0, :math.pi(), 0.0, 0.0})
               )

      assert {:ok, verdict} = Protocol.parse_limit_check(params)
      assert verdict in [:within_limits, :beyond_limits]

      assert {:ok, {0x2D, _status, jparams}, _rest} =
               command(
                 socket,
                 Protocol.cmd_joint_limit_check(1, List.duplicate(0.0, @joints))
               )

      assert {:ok, jverdict} = Protocol.parse_limit_check(jparams)
      assert jverdict in [:within_limits, :beyond_limits]
    end
  end

  # ── Motion over the real protocol ───────────────────────────────────────────

  describe "joint motion" do
    test "moves J1 and observes it in the report stream" do
      {:ok, cmd} = connect_command()
      {:ok, report} = connect_report()
      prepare_arm(cmd)

      {:ok, initial, rest} = read_report(report)
      initial_angles = Enum.take(initial.angles, @joints)
      target_j1 = hd(initial_angles) + 0.3
      target_angles = List.replace_at(initial_angles, 0, target_j1)

      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(10, target_angles, 0.8, 8.0))

      assert {:ok, _frame, rest} =
               await_report(report, rest, 20_000, fn r ->
                 abs(hd(r.angles) - target_j1) < 0.02
               end)

      # Return to the initial pose for test isolation.
      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(11, initial_angles, 0.8, 8.0))

      assert {:ok, _frame, _rest} =
               await_report(report, rest, 20_000, fn r ->
                 abs(hd(r.angles) - hd(initial_angles)) < 0.02
               end)

      :gen_tcp.close(cmd)
      :gen_tcp.close(report)
    end
  end

  # ── Firmware joint-limit enforcement ────────────────────────────────────────

  describe "firmware joint-limit enforcement" do
    test "the corrected model limits match the firmware's enforcement boundary" do
      {joint_idx, inside, beyond} = @limit_probe[@model]
      {lower, upper} = Enum.at(Model.joint_limits(@model), joint_idx - 1)
      bound = if beyond > 0, do: upper, else: lower

      {:ok, cmd} = connect_command()
      {:ok, report} = connect_report()

      # Best-effort restore no matter how the test exits: clear any latched
      # fault and re-enable the firmware's self-collision model.
      on_exit(fn ->
        try do
          {:ok, sock} = connect_command()
          prepare_arm(sock, self_collision_check: true)
          :gen_tcp.close(sock)
        catch
          _, _ -> :ok
        end
      end)

      prepare_arm(cmd, self_collision_check: false)

      zero = List.duplicate(0.0, @joints)
      {:ok, _first, rest} = read_report(report)

      # Phase 1: just inside our table's limit — the firmware must accept it
      # and complete the move with no error (proves our table is not wider
      # than the firmware's).
      inside_target = List.replace_at(zero, joint_idx - 1, inside)
      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(10, inside_target, 1.5, 15.0))

      assert {:ok, _frame, _rest} =
               await_report(report, rest, 30_000, fn r ->
                 abs(Enum.at(r.angles, joint_idx - 1) - inside) < 0.02
               end)

      assert get_error(cmd) == 0

      # Phase 2: beyond our table's limit — the firmware must refuse and
      # raise error 23, Joints Angle Exceed Limit (proves our table is not
      # narrower than the firmware's by any useful margin).
      beyond_target = List.replace_at(zero, joint_idx - 1, beyond)
      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(11, beyond_target, 1.5, 15.0))

      assert await_error(cmd, 23, 20_000),
             "firmware did not raise error 23 for J#{joint_idx} = #{beyond} " <>
               "(model #{@model}, table limit #{bound})"

      # The fault has latched, so motion has stopped — read the halt angle
      # from a fresh report connection (the old socket's buffer holds stale
      # mid-motion frames). The firmware halts AT its own limit, which must
      # agree with our table: close to our bound, never meaningfully past it.
      {:ok, halted_report} = current_state()
      halted = Enum.at(halted_report.angles, joint_idx - 1)
      assert_in_delta halted, bound, 0.15
      assert abs(halted) <= abs(bound) + 0.02

      # Cleanup: clear the fault and return to zero so later tests start sane.
      prepare_arm(cmd)
      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(12, zero, 1.5, 15.0))
      Process.sleep(3_000)

      :gen_tcp.close(cmd)
      :gen_tcp.close(report)
    end
  end

  # ── Firmware stop semantics ─────────────────────────────────────────────────
  #
  # cmd_stop's SET_STATE value was shipped inverted (state 0 = motion-ready,
  # not stop) and every unit test passed, because unit tests can only assert
  # frame bytes — a byte-correct frame with the wrong register VALUE is
  # indistinguishable without firmware. This tier is the only place the
  # semantics are actually exercised.

  describe "firmware stop semantics" do
    test "cmd_stop halts an in-flight move short of its target and clears the queue" do
      {:ok, cmd} = connect_command()
      {:ok, report} = connect_report()
      prepare_arm(cmd)

      {:ok, initial, rest} = read_report(report)
      initial_angles = Enum.take(initial.angles, @joints)
      start_j1 = hd(initial_angles)
      # A long, slow move so there is ample time to stop it mid-flight.
      target_j1 = start_j1 + 1.2
      target_angles = List.replace_at(initial_angles, 0, target_j1)

      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(10, target_angles, 0.3, 3.0))

      # Wait until the joint has visibly started moving...
      assert {:ok, _frame, _rest} =
               await_report(report, rest, 15_000, fn r ->
                 abs(hd(r.angles) - start_j1) > 0.1
               end)

      # ...then stop. SET_STATE 4 must terminate the motion and clear the
      # queued command — the inverted frame (SET_STATE 0) would let the move
      # run to completion.
      send_frame(cmd, Protocol.cmd_stop(11))

      assert {:ok, halted} = await_halt(1, 15_000)
      halted_j1 = hd(halted.angles)

      assert abs(halted_j1 - target_j1) > 0.3,
             "J1 reached its target (#{target_j1}) despite cmd_stop — " <>
               "SET_STATE semantics are wrong"

      # Stopped means STOPPED: the cleared queue must not resume the move.
      Process.sleep(1_500)
      {:ok, later} = current_state()
      assert_in_delta hd(later.angles), halted_j1, 0.05

      # SET_STATE 0 (motion) re-enables the arm; return to the initial pose.
      prepare_arm(cmd)
      {:ok, _first, rest2} = read_report(report)
      :ok = :gen_tcp.send(cmd, Protocol.cmd_move_joints(12, initial_angles, 0.8, 8.0))

      assert {:ok, _frame, _rest} =
               await_report(report, rest2, 20_000, fn r ->
                 abs(hd(r.angles) - start_j1) < 0.02
               end)

      :gen_tcp.close(cmd)
      :gen_tcp.close(report)
    end
  end

  # Waits until a joint's reported angle is stable across two samples taken
  # 400 ms apart (fresh report connections, so no stale buffered frames).
  defp await_halt(_joint_idx, deadline_ms) when deadline_ms <= 0, do: :timeout

  defp await_halt(joint_idx, deadline_ms) do
    {:ok, a} = current_state()
    Process.sleep(400)
    {:ok, b} = current_state()

    if abs(Enum.at(a.angles, joint_idx - 1) - Enum.at(b.angles, joint_idx - 1)) < 0.005 do
      {:ok, b}
    else
      await_halt(joint_idx, deadline_ms - 400)
    end
  end

  # Polls GET_ERROR once via command/2 (which drains stale responses).
  # Retries on a non-0x0F response (an in-flight reply to an earlier
  # fire-and-forget frame).
  defp get_error(cmd, attempts \\ 5) do
    case command(cmd, Protocol.cmd_get_error(0)) do
      {:ok, {0x0F, _status, <<err::8, _warn::8>>}, _rest} ->
        err

      _other when attempts > 0 ->
        Process.sleep(200)
        get_error(cmd, attempts - 1)
    end
  end

  defp await_error(cmd, code, budget_ms) do
    deadline = System.monotonic_time(:millisecond) + budget_ms
    do_await_error(cmd, code, deadline)
  end

  defp do_await_error(cmd, code, deadline) do
    cond do
      get_error(cmd) == code ->
        true

      System.monotonic_time(:millisecond) > deadline ->
        false

      true ->
        Process.sleep(500)
        do_await_error(cmd, code, deadline)
    end
  end

  # ── Full stack: real BB.Ufactory.Controller against the simulator ──────────

  defmodule Robot do
    @moduledoc false
    use BB
    import BB.Unit

    controllers do
      controller(
        :xarm,
        {BB.Ufactory.Controller,
         host: System.get_env("SIM_HOST", "127.0.0.1"),
         model: String.to_existing_atom(System.get_env("SIM_MODEL", "xarm6")),
         loop_hz: 50}
      )
    end

    topology do
      link :base do
        joint :j1 do
          type(:revolute)

          limit do
            lower(~u(-360 degree))
            upper(~u(360 degree))
            effort(~u(50 newton_meter))
            velocity(~u(180 degree_per_second))
          end

          actuator(:j1_motor, {BB.Ufactory.Actuator.Joint, joint: 1, controller: :xarm})

          link :link1 do
            joint :cartesian_mount do
              type(:fixed)
              actuator(:cartesian, {BB.Ufactory.Actuator.Cartesian, controller: :xarm})

              link :cartesian_body do
              end
            end
          end
        end
      end
    end
  end

  describe "full controller stack against the simulator" do
    setup do
      {:ok, _pid} = Robot.start_link()

      on_exit(fn ->
        try do
          BB.Safety.disarm(Robot)
        catch
          :exit, _ -> :ok
        end

        if Process.whereis(Robot) do
          try do
            Supervisor.stop(Robot, :normal, 5_000)
          catch
            :exit, _ -> :ok
          end
        end
      end)

      :ok
    end

    test "controller connects, publishes JointState from the live report stream" do
      BB.subscribe(Robot, [:sensor, :xarm])

      assert_receive {:bb, [:sensor, :xarm],
                      %BB.Message{payload: %BB.Message.Sensor.JointState{} = js}},
                     5_000

      assert length(js.positions) == @joints
    end

    test "arms, moves J1 through the actuator, and observes convergence" do
      BB.subscribe(Robot, [:sensor, :xarm])

      assert :ok = BB.Safety.arm(Robot)
      assert :ok = BB.Ufactory.await_ready(Robot)
      # Let the arm sequence (clean/enable/mode/state) land in the firmware.
      Process.sleep(1_000)

      # Current J1 from the live stream, then command a relative move.
      assert_receive {:bb, _, %BB.Message{payload: %BB.Message.Sensor.JointState{} = js0}},
                     5_000

      target = hd(js0.positions) + 0.2
      assert :ok = BB.Actuator.set_position(Robot, :j1_motor, target)

      assert await_joint(1, target, 30_000), "J1 did not converge to #{target}"

      assert :ok = BB.Safety.disarm(Robot)
    end

    test "Cartesian commands must carry the current arm epoch" do
      BB.subscribe(Robot, [:sensor, :xarm, :tcp_pose])
      assert :ok = BB.Safety.arm(Robot)
      assert :ok = BB.Ufactory.await_ready(Robot)

      assert_receive {:bb, [:sensor, :xarm, :tcp_pose],
                      %BB.Message{payload: %CartesianPose{} = pose}},
                     5_000

      message =
        BB.Message.new!(CartesianMove, :cartesian,
          x: pose.x,
          y: pose.y,
          z: pose.z,
          roll: pose.roll,
          pitch: pose.pitch,
          yaw: pose.yaw
        )

      assert {:error, %BB.Error.State.StaleEpoch{}} =
               BB.call(Robot, :cartesian, {:command, message})

      assert {:ok, epoch} = BB.Safety.epoch(Robot)

      assert {:ok, :accepted} =
               BB.call(Robot, :cartesian, {:command, %{message | arm_epoch: epoch}})
    end

    test "Stop through the actuator brakes J1 short of its target and holds" do
      BB.subscribe(Robot, [:sensor, :xarm])

      assert :ok = BB.Safety.arm(Robot)
      assert :ok = BB.Ufactory.await_ready(Robot)
      Process.sleep(1_000)

      assert_receive {:bb, _, %BB.Message{payload: %BB.Message.Sensor.JointState{} = js0}},
                     5_000

      start = hd(js0.positions)
      target = start + 1.0

      # A slow move (velocity hint) so there is time to stop it mid-flight.
      assert :ok = BB.Actuator.set_position(Robot, :j1_motor, target, velocity: 0.25)
      assert await_moved(1, start, 0.1, 20_000), "J1 never started moving"

      # Stop latches the current reported position as the loop target.
      assert :ok = BB.Actuator.stop(Robot, :j1_motor, delivery: :pubsub)

      # Give the unbraked move more than enough time to have finished
      # (1.0 rad at 0.25 rad/s ≈ 4 s), then sample ~1 s of the stream.
      # A failed Stop parks J1 AT the target; a working brake leaves it far
      # short. Exact stillness is deliberately not asserted: the loop keeps
      # streaming the latched target and the firmware dithers around it, so
      # distance-from-target over time is the discriminating property.
      Process.sleep(6_000)
      early = average_position(1, 1_000)
      assert is_number(early), "no JointState frames after Stop"
      assert abs(early - target) > 0.3, "J1 reached its target despite Stop"

      # And it must STAY braked — the cleared move must not resume.
      Process.sleep(2_000)
      late = average_position(1, 1_000)
      assert is_number(late), "JointState stream died after Stop"
      assert abs(late - target) > 0.3, "J1 resumed motion toward its target after Stop"
      assert_in_delta late, early, 0.15

      assert :ok = BB.Safety.disarm(Robot)
    end

    defp await_moved(_index, _from, _delta, deadline_ms) when deadline_ms <= 0, do: false

    defp await_moved(index, from, delta, deadline_ms) do
      receive do
        {:bb, _, %BB.Message{payload: %BB.Message.Sensor.JointState{positions: positions}}} ->
          if abs(Enum.at(positions, index - 1) - from) > delta do
            true
          else
            await_moved(index, from, delta, deadline_ms - 10)
          end
      after
        1_000 -> await_moved(index, from, delta, deadline_ms - 1_000)
      end
    end

    # Latest JointState position currently in the mailbox (nil when none).
    defp drain_latest_position(index, latest \\ nil) do
      receive do
        {:bb, _, %BB.Message{payload: %BB.Message.Sensor.JointState{positions: positions}}} ->
          drain_latest_position(index, Enum.at(positions, index - 1))
      after
        0 -> latest
      end
    end

    # Mean J1 position over roughly `window_ms` of FRESH JointState frames
    # (the queued backlog is flushed first, so sleeps between calls don't
    # bleed stale samples into the window).
    defp average_position(index, window_ms) do
      drain_latest_position(index)
      deadline = System.monotonic_time(:millisecond) + window_ms

      case collect_positions(index, deadline, []) do
        [] -> nil
        samples -> Enum.sum(samples) / length(samples)
      end
    end

    defp collect_positions(index, deadline, acc) do
      remaining = deadline - System.monotonic_time(:millisecond)

      if remaining <= 0 do
        acc
      else
        receive do
          {:bb, _, %BB.Message{payload: %BB.Message.Sensor.JointState{positions: positions}}} ->
            collect_positions(index, deadline, [Enum.at(positions, index - 1) | acc])
        after
          remaining -> acc
        end
      end
    end

    defp await_joint(_index, _target, deadline_ms) when deadline_ms <= 0, do: false

    defp await_joint(index, target, deadline_ms) do
      receive do
        {:bb, _, %BB.Message{payload: %BB.Message.Sensor.JointState{positions: positions}}} ->
          if abs(Enum.at(positions, index - 1) - target) < 0.02 do
            true
          else
            await_joint(index, target, deadline_ms - 10)
          end
      after
        1_000 -> await_joint(index, target, deadline_ms - 1_000)
      end
    end
  end
end
