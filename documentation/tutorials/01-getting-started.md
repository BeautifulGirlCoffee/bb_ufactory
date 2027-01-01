<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# Getting Started with BB.Ufactory

This tutorial walks you through connecting a UFactory xArm6 to the
[BB robotics framework](https://hex.pm/packages/bb) using `bb_ufactory`.

## Prerequisites

- Elixir 1.20+ and Mix
- A UFactory xArm arm reachable on your network (or just a machine to run simulation)
- The arm's IP address (check UFactory's xArm Studio or your router's DHCP table)

## Installation

Add `bb_ufactory` to your `mix.exs` dependencies:

```elixir
def deps do
  [
    {:bb_ufactory, "~> 0.2"}
  ]
end
```

Mix fetches the Beam Bots version required by your `bb_ufactory` release.
The examples here use the BB 0.39 driver in this checkout. Use a path
dependency on the checkout until a published release includes it.

```bash
mix deps.get
```

## Network Check (Hardware Only)

Before writing any code, confirm the arm is reachable. The command socket
lives on port 502:

```bash
# Confirm port 502 is open (replace with your arm's IP)
nc -zv 192.168.1.111 502
```

If the connection is refused, check:
1. The arm is powered on and the LED is blue (ready).
2. Your machine and the arm are on the same subnet.
3. No firewall is blocking port 502.

The report socket on port 30003 does not require an explicit check — the arm
starts pushing data automatically once the command socket handshake succeeds.

## Defining a Robot

### The Fast Path — `use BB.Ufactory.Robots.XArm6`

`BB.Ufactory.Robots.XArm6` is a pre-built robot module with all six joints
wired up. Supply the arm's IP address and you are done:

```elixir
defmodule MyRobot do
  use BB.Ufactory.Robots.XArm6, host: "192.168.1.111"
end
```

Options: `:host`, `:loop_hz` (default 100), `:simulation` (default `:mock`),
plus `:gripper` and `:linear_track` for accessories (see the
[accessories tutorial](02-accessories.md)).

### From Scratch — `use BB`

If you need to customise joint names, add accessories, or compose the xArm
into a larger robot, define it directly with `use BB`:

```elixir
defmodule MyRobot do
  use BB
  import BB.Unit

  controllers do
    controller :xarm, {BB.Ufactory.Controller,
      host: "192.168.1.111",
      model: :xarm6,
      loop_hz: 100
    }, simulation: :mock
  end

  topology do
    link :base do
      joint :j1 do
        type :revolute
        axis do
        end
        origin do
          z ~u(267 millimeter)
        end
        limit do
          lower ~u(-360 degree)
          upper ~u(360 degree)
          effort ~u(50 newton_meter)
          velocity ~u(180 degree_per_second)
        end
        actuator :j1_motor, {BB.Ufactory.Actuator.Joint, joint: 1, controller: :xarm}

        link :link1 do
          joint :j2 do
            type :revolute
            axis do
            end
            origin do
              roll ~u(-90 degree)
            end
            limit do
              lower ~u(-118 degree)
              upper ~u(120 degree)
              effort ~u(50 newton_meter)
              velocity ~u(180 degree_per_second)
            end
            actuator :j2_motor, {BB.Ufactory.Actuator.Joint, joint: 2, controller: :xarm}

            link :link2 do
              joint :j3 do
                type :revolute
                axis do
                end
                origin do
                  x ~u(53.5 millimeter)
                  y ~u(-284.5 millimeter)
                end
                limit do
                  lower ~u(-225 degree)
                  upper ~u(11 degree)
                  effort ~u(32 newton_meter)
                  velocity ~u(180 degree_per_second)
                end
                actuator :j3_motor, {BB.Ufactory.Actuator.Joint, joint: 3, controller: :xarm}

                link :link3 do
                  joint :j4 do
                    type :revolute
                    axis do
                    end
                    origin do
                      x ~u(77.5 millimeter)
                      z ~u(342.5 millimeter)
                      roll ~u(-90 degree)
                    end
                    limit do
                      lower ~u(-360 degree)
                      upper ~u(360 degree)
                      effort ~u(32 newton_meter)
                      velocity ~u(180 degree_per_second)
                    end
                    actuator :j4_motor, {BB.Ufactory.Actuator.Joint, joint: 4, controller: :xarm}

                    link :link4 do
                      joint :j5 do
                        type :revolute
                        axis do
                        end
                        origin do
                          roll ~u(90 degree)
                        end
                        limit do
                          lower ~u(-97 degree)
                          upper ~u(180 degree)
                          effort ~u(32 newton_meter)
                          velocity ~u(180 degree_per_second)
                        end
                        actuator :j5_motor, {BB.Ufactory.Actuator.Joint, joint: 5, controller: :xarm}

                        link :link5 do
                          joint :j6 do
                            type :revolute
                            axis do
                            end
                            origin do
                              x ~u(76 millimeter)
                              z ~u(97 millimeter)
                              roll ~u(-90 degree)
                            end
                            limit do
                              lower ~u(-360 degree)
                              upper ~u(360 degree)
                              effort ~u(20 newton_meter)
                              velocity ~u(180 degree_per_second)
                            end
                            actuator :j6_motor, {BB.Ufactory.Actuator.Joint, joint: 6, controller: :xarm}

                            link :link6 do
                            end
                          end
                        end
                      end
                    end
                  end
                end
              end
            end
          end
        end
      end
    end
  end
end
```

The local offsets above account for BB 0.39's transform order. See
[xArm6 geometry](05-xarm6-geometry.md) before exporting the robot or
comparing a tool pose with the flange.

## Running in Simulation

Before connecting real hardware, verify the robot definition is correct by
starting in kinematic simulation mode. No arm required:

```elixir
{:ok, _pid} = MyRobot.start_link(simulation: :kinematic)
```

The controller, all actuators, and any sensors will start. Commands are accepted
and `BeginMotion` messages are published, but no TCP connections are opened.

## Arming and Moving a Joint

```elixir
# In the kinematic simulation started above
:ok = BB.Safety.arm(MyRobot)
:ok = BB.Actuator.set_position(MyRobot, :j1_motor, :math.pi() / 4)

# Observe feedback and disarm when finished
:ok = BB.Safety.disarm(MyRobot)
```

On hardware or a firmware simulator, call `BB.Ufactory.await_ready(MyRobot)`
after arming and before issuing motion. BB starts the arm session before
the controller has finished sending setup frames. Check the result and
request disarm if setup fails. Review [Feedback and safety](04-feedback-and-safety.md)
for the new fault defaults and operator recovery.

If BB reports `{:error, {:disarm_failed, failures}}`, the driver could not
confirm disarm. Use the reported failure to diagnose the command connection
or firmware state. After verifying the hardware is safe and restoring
connectivity, an operator can call `BB.Safety.force_disarm/1` to acknowledge
the fault. BB restarts a stopped topology and returns it to
`:disarmed` when reconnect succeeds.

## Subscribing to Joint State

The controller publishes a `BB.Message.Sensor.JointState` with all joint
positions on every report frame (~100 Hz on port 30003). Subscribe from any process:

```elixir
BB.subscribe(MyRobot, [:sensor, :xarm])

receive do
  {:bb, [:sensor, :xarm], %BB.Message{payload: %BB.Message.Sensor.JointState{} = js}} ->
    IO.inspect(hd(js.positions), label: "J1 position (rad)")
end
```

The Cartesian TCP pose is published to `[:sensor, :xarm, :tcp_pose]` as a
`BB.Ufactory.Message.CartesianPose` message.

## Next Steps

- Add accessories (gripper, F/T sensor, linear track): see [Accessories](02-accessories.md)
- Command the arm in Cartesian space: see [Cartesian Motion](03-cartesian-motion.md)
