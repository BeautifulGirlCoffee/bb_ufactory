<!--
SPDX-FileCopyrightText: 2026 Holden Oullette

SPDX-License-Identifier: Apache-2.0
-->

# Inspect the flange position

Run `mix run --no-start examples/01_xarm6/01_01_geometry/flange.exs`.

The example rotates the first joint by a quarter turn in the nominal model.
The flange moves from the positive X axis to the positive Y axis at the same
height. The output uses metres. Nothing connects to the arm.

Verify the positions with `mix test test/examples/01_xarm6/01_01_geometry`.
See the [geometry guide](../../../documentation/tutorials/05-xarm6-geometry.md)
for collision checks and limits of the model.
