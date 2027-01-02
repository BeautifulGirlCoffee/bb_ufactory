# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.RegistersTest do
  use ExUnit.Case, async: true

  alias BB.Ufactory.Registers

  test "primary operations retain their UxbusReg wire addresses" do
    assert Registers.get_version() == 0x01
    assert Registers.get_robot_sn() == 0x02
    assert Registers.reload_dynamics() == 0x04
    assert Registers.motion_en() == 0x0B
    assert Registers.set_state() == 0x0C
    assert Registers.get_state() == 0x0D
    assert Registers.get_cmdnum() == 0x0E
    assert Registers.get_error() == 0x0F
    assert Registers.clean_err() == 0x10
    assert Registers.clean_war() == 0x11
    assert Registers.set_mode() == 0x13
    assert Registers.move_cart() == 0x15
    assert Registers.move_lineb() == 0x16
    assert Registers.move_joints() == 0x17
    assert Registers.move_jointb() == 0x18
    assert Registers.move_home() == 0x19
    assert Registers.get_tcp_pose() == 0x29
    assert Registers.get_joints() == 0x2A
    assert Registers.move_line_aa() == 0x5C
    assert Registers.rs485_rtu() == 0x7C
    assert Registers.ft_get_data() == 0xC8
    assert Registers.ft_enable() == 0xC9
  end

  test "every register selects a distinct byte on the command socket" do
    addresses =
      for {name, 0} <- Registers.__info__(:functions) do
        address = apply(Registers, name, [])
        assert address in 0..255, "#{name} does not fit in the register field"
        address
      end

    assert addresses -- Enum.uniq(addresses) == []
  end
end
