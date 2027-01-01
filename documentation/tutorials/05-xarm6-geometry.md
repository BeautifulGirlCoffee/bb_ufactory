<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# xArm6 kinematics and collision checks

`BB.Ufactory.Robots.XArm6` includes nominal joint origins, local Z axes
and limits. Forward kinematics returns the flange pose at `:link6` in
metres. A nonzero firmware tool offset changes the reported TCP. Account
for that offset before comparing the report with flange kinematics.

```elixir
defmodule PlanningArm do
  use BB.Ufactory.Robots.XArm6, collision_geometry: :boxes
end
```

No controller connection is needed for the following calculations.

```elixir
robot = PlanningArm.robot()
positions = %{j1: 0.0, j2: 0.0, j3: 0.0, j4: 0.0, j5: 0.0, j6: 0.0}
pose = BB.Robot.Kinematics.forward_kinematics(robot, positions, :link6)
BB.Math.Transform.get_translation(pose)

obstacle = BB.Collision.obstacle(:sphere, BB.Math.Vec3.new(0.207, 0.0, 0.12), 0.005)
BB.Collision.collides_with?(robot, positions, [obstacle])
BB.Collision.detect_self_collisions(robot, positions)

{:ok, xml} = BB.Ufactory.Robots.XArm6.urdf(PlanningArm)
```

At zero the flange points down near `{0.207, 0.0, 0.112}` m. The sphere
in the example intersects the modeled wrist. Changing J1 by π/2 moves
the wrist away from it. The simulator tests compare both the translation
and rotation matrices at three nonzero configurations against firmware FK.

Use `BB.Ufactory.Robots.XArm6.urdf/1` for this template. BB 0.39 applies a
joint's rotation to its origin translation. The template compensates at
J4 and J6 for forward kinematics, and the helper restores the corresponding
parent-frame displacements in the XML. A direct export of BB's internal
origins would put the two offsets on the wrong axis.

## What the boxes cover

The default `collision_geometry: :none` leaves collision checks without
link shapes. `:boxes` adds eight boxes for the bare base and six links.
Each uses its full side lengths as required by BB 0.39. Collision queries
evaluate the supplied configuration. They do not check the swept path
between poses or intercept commands to the controller.

The model follows UFACTORY's
[nominal xArm6 kinematics](https://github.com/xArm-Developer/xarm_ros2/blob/6fb707b58fb6abec51a2c8cd3f045d817cf13056/xarm_description/config/kinematics/default/xarm6_default_kinematics.yaml)
and [xArm6 description](https://github.com/xArm-Developer/xarm_ros2/blob/6fb707b58fb6abec51a2c8cd3f045d817cf13056/xarm_description/urdf/xarm6/xarm6.urdf.xacro).
Bounds come from the [nominal visual STLs](https://github.com/xArm-Developer/xarm_ros2/tree/6fb707b58fb6abec51a2c8cd3f045d817cf13056/xarm_description/meshes/xarm6/visual)
and the [end-tool collision mesh](https://github.com/xArm-Developer/xarm_ros2/blob/6fb707b58fb6abec51a2c8cd3f045d817cf13056/xarm_description/meshes/end_tool/collision/end_tool.stl)
for the flange. The driver stores only the minimum and maximum coordinates
rounded outward to whole millimetres. Link 2 is split at local Y = −195 mm
to avoid filling the empty space between the upper arm and forearm.

These are coarse planning aids. They can overestimate contact and exclude
tooling, grippers, cabling, track motion, hardware variants and unit-specific
calibration. Validate the model against the installed system. Hardware
collision detection, workspace fencing and operator safeguards remain
separate.
