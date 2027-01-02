<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# Working with BB.Ufactory

## Choose a test environment

Start with a BB kinematic simulation for application logic. Use the firmware
simulator for protocol behavior. Keep physical hardware tests opt-in and
separate from routine builds. Importing a module or generating URDF should
never require a connection to an arm.

## Send motion through BB

Use `BB.Actuator`, `BB.Motion` or `BB.Ufactory.move_cartesian/4` to preserve
the safety checks for the active arm session. After arming a hardware driver,
call `BB.Ufactory.await_ready/3`. Readiness confirms local setup and fresh
reports. Confirm the resulting motion from feedback. Treat a timeout,
disarm or controller restart as a reason to discard pending commands.

Joint angles and roll, pitch and yaw use radians. Cartesian commands use
millimetres, mm/s and mm/s² by default. Select `position_unit: :meter` for
metres, m/s and m/s². Use `BB.Ufactory.to_geometry/1` to convert report
messages for BB geometry consumers while preserving sample times.

## Handle loss of feedback and faults

Check `BB.Ufactory.feedback_health/2` before relying on a sample. A missing
wrench is distinct from a zero force reading. Process direct command refusals
using the command ID. A command accepted for dispatch can still fail.

The default fault policy latches the active session in `:error`. Verify the
equipment and resolve the cause before recovery. Never automate error
acknowledgement or re-arming in a retry loop. Keep independent hardware
safeguards in place. The optional collision boxes describe the nominal bare
arm and cannot establish clearance for tooling or a swept path.
