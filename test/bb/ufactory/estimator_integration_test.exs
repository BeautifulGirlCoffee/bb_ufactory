# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.EstimatorIntegrationTest do
  use ExUnit.Case, async: false

  import BB.Ufactory.Loopback

  alias BB.Message
  alias BB.Message.Geometry
  alias BB.Message.Sensor.JointState
  alias BB.Parameter
  alias BB.Safety
  alias BB.Ufactory
  alias BB.Ufactory.Message.{CartesianPose, Contact, Wrench}

  @moduletag capture_log: true

  defp observe(robot) do
    events = [[:bb, :loop, :tick], [:bb, :estimator, :transition], [:bb, :estimator, :dropped]]
    id = make_ref()
    :ok = :telemetry.attach_many(id, events, &__MODULE__.forward/4, {self(), robot})
    on_exit(fn -> :telemetry.detach(id) end)
  end

  def forward(event, measurements, %{robot: robot} = metadata, {pid, robot}) do
    send(pid, {List.last(event), measurements, metadata})
  end

  def forward(_, _, _, _), do: :ok

  defp report(angle, x, force) do
    <<135::32, 0::24, angle::float-little-32, 0::192, x::float-little-32, 0::384,
      force::float-little-32, 0::352>>
  end

  test "real estimator sources share report times, emit standard messages and report health" do
    extra =
      quote do
        sensors do
          sensor :joints, {BB.Ufactory.Sensor.JointState, controller: :xarm} do
            estimator :joint_velocity, BB.Ufactory.Estimator.Velocity
          end

          sensor :tool_pose, {BB.Ufactory.Sensor.CartesianPose, controller: :xarm} do
            estimator :velocity, BB.Ufactory.Estimator.Velocity do
              max_input_age ~u(100 millisecond)
              lost_after ~u(300 millisecond)
            end
          end

          sensor :tool_wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm} do
            estimator :filtered, {BB.Ufactory.Estimator.FilteredWrench, max_rate: ~u(1 hertz)}
            estimator :contact, {BB.Ufactory.Estimator.Contact, force_threshold_n: 5.0}
          end
        end
      end

    %{robot: robot} =
      peer = start_robot(__MODULE__.Sensors, [controller: [report_stale_ms: 200]], extra)

    observe(robot)
    assert {0xC9, <<1>>} = await_frame(peer.cmd, [0xC9])
    for topic <- [:joints, :tool_pose, :tool_wrench], do: BB.subscribe(robot, [:sensor, topic])
    assert {:ok, %{report: :waiting, wrench: :waiting}} = Ufactory.feedback_health(robot)
    assert_receive {:tick, %{dt: _, skipped: _}, %{label: :joint_control, path: [:xarm]}}, 1_000

    assert :ok = :gen_tcp.send(peer.report, report(0.0, 100.0, -3.0))

    assert_receive {:bb, [:sensor, :tool_wrench, :filtered],
                    %Message{payload: %Geometry.Wrench{force: %{x: -3.0}}}},
                   1_000

    assert_receive {:bb, [:sensor, :tool_wrench, :contact],
                    %Message{payload: %Contact{active?: false}}},
                   1_000

    assert_receive {:bb, [:sensor, :xarm], %Message{monotonic_time: t0}}, 1_000
    Process.sleep(10)
    assert :ok = :gen_tcp.send(peer.report, report(0.125, 125.0, 6.0))
    assert_receive {:bb, [:sensor, :xarm], %Message{monotonic_time: t1}}, 1_000

    assert_receive {:bb, [:sensor, :joints, :joint_velocity],
                    %Message{
                      monotonic_time: ^t1,
                      payload: %JointState{velocities: [velocity | _], positions: []}
                    }},
                   1_000

    assert_receive {:bb, [:sensor, :tool_pose, :velocity],
                    %Message{monotonic_time: ^t1, payload: %Geometry.Twist{linear: %{x: speed}}}},
                   1_000

    assert_in_delta velocity, 0.125e9 / (t1 - t0), 1.0e-7
    assert_in_delta speed, 0.025e9 / (t1 - t0), 1.0e-7

    assert_receive {:bb, [:sensor, :tool_wrench, :contact],
                    %Message{monotonic_time: ^t1, payload: %Contact{force_n: 6.0, active?: true}}},
                   1_000

    assert_receive {:dropped, _, %{estimator: :filtered, reason: :rate_limited}}, 1_000

    assert {:ok, %{report: :fresh, wrench: :fresh, report_age_ms: age, wrench_age_ms: age}} =
             Ufactory.feedback_health(robot)

    stale = CartesianPose.new!(:xarm, x: 2.0, y: 1.0, z: 0.0, roll: 0.0, pitch: 0.0, yaw: 0.0)
    BB.publish(robot, [:sensor, :tool_pose], %{stale | monotonic_time: t0 - 1_000_000_000})

    assert_receive {:transition, _, %{estimator: :velocity, to: :degraded, reason: :stale_input}},
                   1_000

    assert_receive {:transition, _, %{estimator: :velocity, to: :lost}}, 1_000
    assert {:ok, %{report: :stale, wrench: :stale}} = Ufactory.feedback_health(robot)
    publish_report(robot, peer.report)
    assert_receive {:transition, _, %{estimator: :velocity, from: :lost, to: :degraded}}, 1_000
    publish_report(robot, peer.report)
    assert_receive {:transition, _, %{estimator: :velocity, to: :healthy}}, 1_000
    assert {:ok, %{report: :fresh, wrench: :stale}} = Ufactory.feedback_health(robot)
    shutdown_robot(peer)
  end

  test "report health distinguishes missing F/T, zero load, disconnect and reconnect" do
    %{robot: robot} = peer = start_robot(__MODULE__.Reconnect)
    publish_report(robot, peer.report)

    assert {:ok, %{report: :fresh, wrench: :unavailable, wrench_age_ms: nil}} =
             Ufactory.feedback_health(robot)

    :ok = :gen_tcp.send(peer.report, report(0.0, 0.0, 0.0))
    assert_receive {:bb, [:sensor, :xarm], _}, 1_000
    assert_receive {:bb, [:sensor, :xarm, :wrench], %Message{payload: %Wrench{}}}, 1_000
    assert {:ok, %{wrench: :fresh}} = Ufactory.feedback_health(robot)
    :gen_tcp.close(peer.report)

    assert eventually(fn ->
             match?(
               {:ok, %{report: :disconnected, wrench: :disconnected}},
               Ufactory.feedback_health(robot)
             )
           end)

    {:ok, report} = :gen_tcp.accept(peer.reports, 2_000)
    assert {:ok, %{report: :waiting, wrench: :waiting}} = Ufactory.feedback_health(robot)
    publish_report(robot, report)
    assert {:ok, %{report: :fresh, wrench: :unavailable}} = Ufactory.feedback_health(robot)
    assert {:error, _} = Ufactory.feedback_health(robot, :absent)
    shutdown_robot(peer)
  end

  test "typed contact threshold ignores other payloads and triggers the registered BB disarm" do
    extra =
      quote do
        parameters do
          param :contact_n, type: :float, default: 5.0
        end

        sensors do
          sensor :tool_wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm} do
            estimator :contact,
                      {BB.Ufactory.Estimator.Contact, force_threshold_n: param([:contact_n])}
          end
        end

        controllers do
          controller :force_limit,
                     {BB.Controller.Threshold,
                      topic: [:sensor, :tool_wrench, :contact],
                      message_types: [BB.Ufactory.Message.Contact],
                      field: :force_n,
                      max: 10.0,
                      action: command(:disarm)}
        end

        commands do
          command :disarm do
            handler BB.Command.Disarm
            allowed_states [:idle]
          end
        end
      end

    %{robot: robot} = peer = start_robot(__MODULE__.ForceLimit, [], extra)
    BB.subscribe(robot, [:sensor, :tool_wrench, :contact])
    BB.subscribe(robot, [:param_rejected])
    assert :ok = Parameter.set(robot, [:contact_n], -1.0)
    assert_receive {:bb, [:param_rejected, :contact_n], _}, 1_000
    assert :ok = Parameter.set(robot, [:contact_n], 7.0)

    assert eventually(fn ->
             :sys.get_state(BB.Process.whereis(robot, :contact)).user_state.force == 7.0
           end)

    :ok = :gen_tcp.send(peer.report, report(0.0, 10.0, 6.0))

    assert_receive {:bb, [:sensor, :tool_wrench, :contact], %{payload: %Contact{active?: false}}},
                   1_000

    arm(robot, peer.cmd)
    assert :ok = Parameter.set(robot, [:contact_n], 30.0)
    assert_receive {:bb, [:param_rejected, :contact_n], _}, 1_000
    assert eventually(fn -> Parameter.get(robot, [:contact_n]) == {:ok, 7.0} end)

    other = Wrench.new!(:xarm, fx: 99.0, fy: 0.0, fz: 0.0, tx: 0.0, ty: 0.0, tz: 0.0)
    BB.publish(robot, [:sensor, :tool_wrench, :contact], other)
    :ok = :gen_tcp.send(peer.report, report(0.0, 10.0, 8.0))

    assert_receive {:bb, [:sensor, :tool_wrench, :contact], %{payload: %Contact{active?: true}}},
                   1_000

    assert Safety.state(robot) == :armed
    :ok = :gen_tcp.send(peer.report, report(0.0, 10.0, -11.0))
    assert :ok = acknowledge_stop(peer.listener)
    assert eventually(fn -> Safety.state(robot) == :disarmed end)
    assert {0xC9, <<0>>} = await_frame(peer.cmd, [{0xC9, <<0>>}])
    shutdown_robot(peer)
  end

  test "an optional F/T stream can disarm on loss while joint reports remain available" do
    extra =
      quote do
        sensors do
          sensor :tool_wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm} do
            estimator :contact, {BB.Ufactory.Estimator.Contact, torque_threshold_nm: 2.0} do
              lost_after ~u(300 millisecond)
              on_lost :disarm
            end
          end
        end

        commands do
          command :disarm do
            handler BB.Command.Disarm
            allowed_states [:idle]
          end
        end
      end

    %{robot: robot} = peer = start_robot(__MODULE__.WrenchLoss, [], extra)
    observe(robot)
    BB.subscribe(robot, [:sensor, :tool_wrench, :contact])
    arm(robot, peer.cmd)
    :ok = :gen_tcp.send(peer.report, report(0.0, 0.0, 0.0))
    assert_receive {:bb, [:sensor, :xarm], _}, 1_000

    assert_receive {:bb, [:sensor, :tool_wrench, :contact], %{payload: %Contact{active?: false}}},
                   1_000

    publish_report(robot, peer.report)
    assert_receive {:transition, _, %{estimator: :contact, to: :lost}}, 1_000
    assert :ok = acknowledge_stop(peer.listener)
    assert eventually(fn -> Safety.state(robot) == :disarmed end)
    assert {:ok, %{report: :fresh}} = Ufactory.feedback_health(robot)
    shutdown_robot(peer)
  end

  test "application-owned policy can react to selected typed hardware faults" do
    extra =
      quote do
        controllers do
          controller :contact_watch,
                     {BB.Controller.PatternMatch,
                      topic: [:safety, :error],
                      message_types: [BB.Safety.HardwareError],
                      match: fn msg ->
                        match?(
                          %BB.Safety.HardwareError{
                            path: [:xarm],
                            error: %BB.Error.Protocol.Ufactory.HardwareFault{error_code: 31}
                          },
                          msg.payload
                        )
                      end,
                      action: command(:disarm)}
        end

        commands do
          command :disarm do
            handler BB.Command.Disarm
            allowed_states [:idle]
          end
        end
      end

    %{robot: robot} =
      peer =
      start_robot(
        __MODULE__.SelectedFaults,
        [controller: [hardware_fault_action: :report]],
        extra
      )

    BB.subscribe(robot, [:safety, :error])
    arm(robot, peer.cmd)
    poll(peer, 11)
    assert_receive {:bb, [:safety, :error], %{payload: %{error: %{error_code: 11}}}}, 1_000
    assert Safety.state(robot) == :armed
    poll(peer, 31)
    assert :ok = acknowledge_stop(peer.listener)
    assert eventually(fn -> Safety.state(robot) == :disarmed end)
    shutdown_robot(peer)
  end
end
