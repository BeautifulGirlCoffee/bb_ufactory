<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# UFactory driver components

Use the guide for the part of the system you are changing. The host application owns deployment, physical interlocks, recovery approval and motion policy.

| Component | Responsibility |
| --- | --- |
| [`BB.Ufactory`](documentation/tutorials/01-getting-started.md) | Public readiness, Cartesian motion, feedback health and geometry helpers. |
| [`BB.Ufactory.Controller`](documentation/tutorials/04-feedback-and-safety.md) | Command and report sockets, current arm session, report timestamps and fault response. |
| [`BB.Ufactory.Actuator.Joint`](documentation/tutorials/04-feedback-and-safety.md) | Per-joint targets, feedback freshness and stop or hold requests. |
| [`BB.Ufactory.Actuator.Cartesian`](documentation/tutorials/03-cartesian-motion.md) | Cartesian payload validation, delivery and command correlation. |
| [`BB.Ufactory.Actuator.Gripper`](documentation/tutorials/02-accessories.md) | Gripper configuration, motion and disable confirmation. |
| [`BB.Ufactory.Actuator.LinearTrack`](documentation/tutorials/02-accessories.md) | Linear rail commands, position readback and disable confirmation. |
| [`BB.Ufactory.Sensor.ForceTorque`](documentation/tutorials/04-feedback-and-safety.md) | Force/torque stream availability and wrench forwarding. |
| [`BB.Ufactory.Estimator.Contact`](documentation/tutorials/04-feedback-and-safety.md) | Hysteresis and force or torque thresholds for contact estimates. |
| [`BB.Ufactory.Robots.XArm6`](documentation/tutorials/05-xarm6-geometry.md) | Robot definition, nominal kinematics, optional collision boxes and URDF export. |
| [`BB.Ufactory.Simulator`](documentation/tutorials/simulator_testing.md) | Protocol readiness and test helpers for the firmware simulator. |
