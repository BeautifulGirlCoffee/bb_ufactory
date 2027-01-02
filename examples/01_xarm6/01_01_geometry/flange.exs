# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

alias BB.Math.Transform
alias BB.Robot.Kinematics
alias BB.Ufactory.Robots.XArm6

robot = XArm6.robot()

for angle <- [0.0, :math.pi() / 2] do
  pose = Kinematics.forward_kinematics(robot, %{j1: angle}, :link6)
  flange = Transform.get_translation(pose)
  IO.inspect({flange.x, flange.y, flange.z}, label: "Flange (m) at J1 = #{angle} rad")
end
