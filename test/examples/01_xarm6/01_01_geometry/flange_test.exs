# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Examples.FlangeTest do
  use ExUnit.Case, async: true

  import ExUnit.CaptureIO

  @tag :example
  test "the offline example reports a quarter turn at constant height in metres" do
    capture_io(fn ->
      {[{x0, y0, z0}, {x1, y1, z1}], _bindings} =
        Code.eval_file("examples/01_xarm6/01_01_geometry/flange.exs")

      assert_in_delta x0, 0.207, 1.0e-8
      assert_in_delta y0, 0.0, 1.0e-8
      assert_in_delta z0, 0.112, 1.0e-8
      assert_in_delta x1, 0.0, 1.0e-8
      assert_in_delta y1, x0, 1.0e-8
      assert_in_delta z1, z0, 1.0e-8
    end)
  end
end
