# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Robots.XArm6.Definition do
  @moduledoc false

  # {joint, actuator, child, {x, y, z in mm, roll in degrees}, {lower,
  # upper in degrees, effort in N·m}}. Displacements are in the parent
  # frame as in UFACTORY's nominal URDF. Each axis is local +Z.
  @joints [
    {:j1, :j1_motor, :link1, {0, 0, 267, 0}, {-360, 360, 50}},
    {:j2, :j2_motor, :link2, {0, 0, 0, -90}, {-118, 120, 50}},
    {:j3, :j3_motor, :link3, {53.5, -284.5, 0, 0}, {-225, 11, 32}},
    {:j4, :j4_motor, :link4, {77.5, 342.5, 0, -90}, {-360, 360, 32}},
    {:j5, :j5_motor, :link5, {0, 0, 0, 90}, {-97, 180, 32}},
    {:j6, :j6_motor, :link6, {76, 97, 0, -90}, {-360, 360, 20}}
  ]

  # Single source of the xArm6 robot DSL, shared by the concrete
  # BB.Ufactory.Robots.XArm6 module and by `use BB.Ufactory.Robots.XArm6`.
  # Every option must be resolvable at compile time.
  defmacro define(opts \\ []) do
    opts =
      Keyword.validate!(opts,
        host: "192.168.1.111",
        loop_hz: 100,
        simulation: :mock,
        controller: [],
        collision_geometry: :none,
        cartesian: true,
        gripper: false,
        linear_track: false
      )

    geometry = Keyword.fetch!(opts, :collision_geometry)

    unless geometry in [:none, :boxes],
      do: raise(ArgumentError, "expected collision_geometry: :none or :boxes")

    controller_opts =
      Keyword.merge(
        [host: opts[:host], model: :xarm6, loop_hz: opts[:loop_hz]],
        opts[:controller]
      )

    cartesian_mount =
      mount_ast(
        :cartesian_mount,
        :cartesian_body,
        :cartesian,
        BB.Ufactory.Actuator.Cartesian,
        opts[:cartesian]
      )

    gripper_mount =
      mount_ast(
        :gripper_mount,
        :gripper_body,
        :gripper,
        BB.Ufactory.Actuator.Gripper,
        opts[:gripper]
      )

    track_mount =
      mount_ast(
        :track_mount,
        :track_body,
        :track,
        BB.Ufactory.Actuator.LinearTrack,
        opts[:linear_track]
      )

    quote do
      use BB
      import BB.Unit

      controllers do
        controller(
          :xarm,
          {BB.Ufactory.Controller, unquote(controller_opts)},
          simulation: unquote(opts[:simulation])
        )
      end

      topology do
        link :base do
          unquote_splicing(boxes(geometry, :base))
          unquote_splicing(chain(geometry, cartesian_mount ++ gripper_mount))
          unquote_splicing(track_mount)
        end
      end
    end
  end

  defp chain(geometry, mounts) do
    @joints
    |> Enum.with_index(1)
    |> Enum.reverse()
    |> Enum.reduce(mounts, fn {spec, index}, children ->
      [joint_ast(spec, index, geometry, children)]
    end)
  end

  defp joint_ast({name, motor, link, origin, {lo, hi, effort}}, index, geometry, children) do
    {x, y, z, roll} = local_origin(origin)

    quote do
      joint unquote(name) do
        type(:revolute)

        axis do
        end

        origin do
          x(unquote(mm(x)))
          y(unquote(mm(y)))
          z(unquote(mm(z)))
          roll(unquote(unit(roll, :degree)))
        end

        limit do
          lower(unquote(unit(lo, :degree)))
          upper(unquote(unit(hi, :degree)))
          effort(unquote(unit(effort, :newton_meter)))
          velocity(~u(180 degree_per_second))
        end

        actuator(
          unquote(motor),
          {BB.Ufactory.Actuator.Joint, joint: unquote(index), controller: :xarm}
        )

        link unquote(link) do
          unquote_splicing(boxes(geometry, link))
          unquote_splicing(children)
        end
      end
    end
  end

  # BB 0.39 composes R * T. Undo the roll on the displacement first.
  defp local_origin({x, y, z, -90}), do: {x, -z, y, -90}
  defp local_origin({x, y, z, 90}), do: {x, z, -y, 90}
  defp local_origin({_, _, _, 0} = origin), do: origin

  # Outward-rounded millimetre bounds of the nominal xArm6 meshes, in
  # each link frame. Split the upper arm at y = -195 mm to avoid a spurious
  # collision with the forearm at zero. See the geometry guide for provenance.
  @boxes %{
    base: [{{-93, -64, -1}, {63, 64, 155}}],
    link1: [{{-49, -57, -113}, {49, 76, 49}}],
    link2: [{{-48, -195, -43}, {48, 48, 120}}, {{-42, -328, -70}, {96, -195, 68}}],
    link3: [{{-43, -43, -43}, {121, 170, 107}}],
    link4: [{{-43, -43, -174}, {43, 87, 38}}],
    link5: [{{-38, -38, -38}, {114, 69, 58}}],
    link6: [{{-38, -53, -29}, {38, 38, 0}}]
  }

  defp boxes(:none, _link), do: []

  defp boxes(:boxes, link) do
    for {{x0, y0, z0}, {x1, y1, z1}} <- Map.fetch!(@boxes, link) do
      quote do
        collision do
          origin do
            x(unquote(mm((x0 + x1) / 2)))
            y(unquote(mm((y0 + y1) / 2)))
            z(unquote(mm((z0 + z1) / 2)))
          end

          box do
            x(unquote(mm(x1 - x0)))
            y(unquote(mm(y1 - y0)))
            z(unquote(mm(z1 - z0)))
          end
        end
      end
    end
  end

  defp mm(value), do: unit(value, :millimeter)
  defp unit(value, unit), do: Macro.escape(BB.Unit.sigil_u("#{value} #{unit}", []))

  # Accessory actuators hang off fixed mount joints: bb's DSL only allows
  # actuators under joints, and a fixed joint carries no limits, so the
  # mount neither warns about missing position feedback nor implies the
  # accessory's pose is tracked in the kinematic tree (gripper and track
  # positions are commanded, not streamed back).
  defp mount_ast(_joint, _link, _name, _module, disabled) when disabled in [false, nil], do: []

  defp mount_ast(joint, link, name, module, true), do: mount_ast(joint, link, name, module, [])

  defp mount_ast(joint, link, name, module, extra) when is_list(extra) do
    opts = Keyword.merge([controller: :xarm], extra)

    [
      quote do
        joint unquote(joint) do
          type(:fixed)

          actuator(unquote(name), {unquote(module), unquote(opts)})

          link unquote(link) do
          end
        end
      end
    ]
  end
end

defmodule BB.Ufactory.Robots.XArm6 do
  @moduledoc """
  BB robot definition for the UFactory xArm6.

  6-DOF serial manipulator with revolute joints J1–J6. All joints rotate about
  their local Z axis. See the [geometry guide](documentation/tutorials/05-xarm6-geometry.md)
  for nominal link dimensions, collision bounds and export conventions.

  ## Joint Limits

  | Joint | Lower (rad) | Upper (rad) | Effort (N·m) | Max Velocity (rad/s) |
  |-------|------------|-------------|--------------|---------------------|
  | J1    | -2π        | +2π         | 50           | π                   |
  | J2    | -2.059     | +2.094      | 50           | π                   |
  | J3    | -3.927     | +0.192      | 32           | π                   |
  | J4    | -2π        | +2π         | 32           | π                   |
  | J5    | -1.693     | +π          | 32           | π                   |
  | J6    | -2π        | +2π         | 20           | π                   |

  ## Usage

  Build your own robot module from this definition, overriding what you need:

      defmodule MyRobot do
        use BB.Ufactory.Robots.XArm6, host: "192.168.1.111"
      end

  ### Options

  * `:host` — the arm's IP address (default `"192.168.1.111"`)
  * `:loop_hz` — motion-loop rate for the `:xarm` controller (default `100`)
  * `:simulation` — the controller's simulation strategy (default `:mock`)
  * `:controller` — extra `BB.Ufactory.Controller` options merged into the
    child spec, e.g. `[tcp_offset: {0.0, 0.0, 172.0, 0.0, 0.0, 0.0},
    reduced_mode: true]`
  * `:collision_geometry` — `:boxes` adds nominal link bounds for
    `BB.Collision`. Defaults to `:none`. These approximate the bare arm and
    exclude accessories, tools, cables and calibration offsets.
  * `:cartesian` — a `:cartesian` actuator (`BB.Ufactory.Actuator.Cartesian`)
    on a fixed mount at `:link6`, for `CartesianMove` commands. **Enabled by
    default** (it needs no extra hardware); pass `false` to omit, or a
    keyword list of actuator options (e.g. `[speed: 150.0]`)
  * `:gripper` — `true` (or a keyword list of `BB.Ufactory.Actuator.Gripper`
    options, e.g. `[speed: 1500]`) adds a `:gripper` actuator on a fixed
    mount joint at `:link6` (the TCP)
  * `:linear_track` — `true` (or `BB.Ufactory.Actuator.LinearTrack` options,
    e.g. `[speed: 200]`) adds a `:track` actuator on a fixed mount joint at
    the base link

  Sensors compose without options — declare your own `sensors do ... end`
  block alongside the `use`:

      defmodule MyRobot do
        use BB.Ufactory.Robots.XArm6, host: "192.168.1.111", gripper: true

        sensors do
          sensor :wrench, {BB.Ufactory.Sensor.ForceTorque, controller: :xarm}
        end
      end

  For a topology this definition cannot express (renamed joints, the arm
  mounted on a larger robot), copy the DSL from this module's source into
  your own `use BB` robot.

  This module is itself a complete robot (host `192.168.1.111`) and can be
  started directly, which the library's own simulator tests do.
  """

  alias BB.Urdf.Exporter

  @doc """
  Export this xArm6 template or a robot built with it to URDF.

  BB 0.39 applies rotations to joint-origin translations during forward
  kinematics, but its exporter copies the untranslated coordinates. Restore
  the parent-frame displacements at J4 and J6 for URDF consumers.
  """
  @spec urdf(module()) :: {:ok, String.t()}
  def urdf(module \\ __MODULE__) do
    robot = module.robot()

    joints =
      Enum.reduce([:j4, :j6], robot.joints, fn name, joints ->
        update_in(joints, [name, Access.key!(:origin), Access.key!(:position)], fn {x, _, z} ->
          {x, z, 0.0}
        end)
      end)

    Exporter.export_robot(%{robot | joints: joints})
  end

  # credo:disable-for-lines:12 Credo.Check.Design.AliasUsage
  # (An alias inside the __using__ quote would leak into the caller's scope.)
  require BB.Ufactory.Robots.XArm6.Definition

  BB.Ufactory.Robots.XArm6.Definition.define()

  defmacro __using__(opts) do
    quote do
      require BB.Ufactory.Robots.XArm6.Definition
      BB.Ufactory.Robots.XArm6.Definition.define(unquote(opts))
    end
  end
end
