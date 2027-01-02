# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Registers do
  @moduledoc """
  Register address constants for the UFactory xArm Modbus-TCP protocol.

  All values are sourced from `UxbusReg` in the xArm Python SDK
  (`xarm/core/config/x_config.py`) and the xArm Developer Manual V1.10.0.

  Use these constants in `BB.Ufactory.Protocol` command builders rather than
  hard-coding raw integers.

  The secondary addresses below identify the SDK operation for protocol
  implementers. Availability depends on firmware. An address alone does
  not imply driver support for the corresponding command.
  """

  # Common commands

  @doc "MOTION_EN — enable/disable joint motion; axis_id `0x08` = all joints"
  @spec motion_en() :: non_neg_integer()
  def motion_en, do: 0x0B

  @doc "SET_STATE — arm state; 0 = motion (\"sport\"), 3 = pause, 4 = stop/clear queued commands"
  @spec set_state() :: non_neg_integer()
  def set_state, do: 0x0C

  @doc "GET_STATE — read current arm state"
  @spec get_state() :: non_neg_integer()
  def get_state, do: 0x0D

  @doc "GET_CMDNUM — queued command count"
  @spec get_cmdnum() :: non_neg_integer()
  def get_cmdnum, do: 0x0E

  @doc "GET_ERROR — read error and warning codes"
  @spec get_error() :: non_neg_integer()
  def get_error, do: 0x0F

  @doc "CLEAN_ERR — clear the current error code"
  @spec clean_err() :: non_neg_integer()
  def clean_err, do: 0x10

  @doc "CLEAN_WAR — clear the current warning code"
  @spec clean_war() :: non_neg_integer()
  def clean_war, do: 0x11

  @doc "MOVE_LINE — Cartesian linear motion (register 0x15, decimal 21). NOT arc blending."
  @spec move_cart() :: non_neg_integer()
  def move_cart, do: 0x15

  @doc "MOVE_JOINT — joint-space P2P motion"
  @spec move_joints() :: non_neg_integer()
  def move_joints, do: 0x17

  @doc """
  MOVE_LINE_AA — Cartesian linear motion with axis-angle orientation
  (register 0x5C, decimal 92). NOT arc blending — for blended moves use
  `move_lineb/0` (0x16) or `move_jointb/0` (0x18).
  """
  @spec move_line_aa() :: non_neg_integer()
  def move_line_aa, do: 0x5C

  @doc "GET_TCP_POSE — read current Cartesian end-effector pose"
  @spec get_tcp_pose() :: non_neg_integer()
  def get_tcp_pose, do: 0x29

  @doc "GET_JOINTS — read current joint angles in radians"
  @spec get_joints() :: non_neg_integer()
  def get_joints, do: 0x2A

  @doc "RS485_RTU proxy — gripper, linear track, and other accessories"
  @spec rs485_rtu() :: non_neg_integer()
  def rs485_rtu, do: 0x7C

  @doc "FTSENSOR_GET_DATA — read 6× fp32 LE [Fx, Fy, Fz, Tx, Ty, Tz]"
  @spec ft_get_data() :: non_neg_integer()
  def ft_get_data, do: 0xC8

  @doc "FTSENSOR_ENABLE — 1× u8 (0 or 1)"
  @spec ft_enable() :: non_neg_integer()
  def ft_enable, do: 0xC9

  @doc "RELOAD_DYNAMICS — reload dynamics model"
  @spec reload_dynamics() :: non_neg_integer()
  def reload_dynamics, do: 0x04

  @doc "MOVE_HOME — move to home position"
  @spec move_home() :: non_neg_integer()
  def move_home, do: 0x19

  @doc "SET_MODE — arm mode; 0 = position mode, 1 = servo mode"
  @spec set_mode() :: non_neg_integer()
  def set_mode, do: 0x13

  @doc "GET_VERSION — firmware version string"
  @spec get_version() :: non_neg_integer()
  def get_version, do: 0x01

  @doc "GET_ROBOT_SN — robot serial number"
  @spec get_robot_sn() :: non_neg_integer()
  def get_robot_sn, do: 0x02

  # Verification and control

  @doc "SDK address for `CHECK_VERIFY` (`0x03`)."
  @spec check_verify() :: non_neg_integer()
  def check_verify, do: 0x03

  @doc "SDK address for `SYSTEM_CONTROL` (`0x0A`)."
  @spec system_control() :: non_neg_integer()
  def system_control, do: 0x0A

  @doc "SDK address for `SET_BRAKE` (`0x12`)."
  @spec set_brake() :: non_neg_integer()
  def set_brake, do: 0x12

  # Motion and configuration

  @doc "SDK address for `MOVE_LINEB` (`0x16`)."
  @spec move_lineb() :: non_neg_integer()
  def move_lineb, do: 0x16

  @doc "SDK address for `MOVE_JOINTB` (`0x18`)."
  @spec move_jointb() :: non_neg_integer()
  def move_jointb, do: 0x18

  @doc "SDK address for `SLEEP_INSTT` (`0x1A`)."
  @spec sleep_instt() :: non_neg_integer()
  def sleep_instt, do: 0x1A

  @doc "SDK address for `MOVE_CIRCLE` (`0x1B`)."
  @spec move_circle() :: non_neg_integer()
  def move_circle, do: 0x1B

  @doc "SDK address for `MOVE_LINE_TOOL` (`0x1C`)."
  @spec move_line_tool() :: non_neg_integer()
  def move_line_tool, do: 0x1C

  @doc "SDK address for `MOVE_SERVOJ` (`0x1D`)."
  @spec move_servoj() :: non_neg_integer()
  def move_servoj, do: 0x1D

  @doc "SDK address for `MOVE_SERVO_CART` (`0x1E`)."
  @spec move_servo_cart() :: non_neg_integer()
  def move_servo_cart, do: 0x1E

  @doc "SDK address for `SET_TCP_JERK` (`0x1F`)."
  @spec set_tcp_jerk() :: non_neg_integer()
  def set_tcp_jerk, do: 0x1F

  @doc "SDK address for `SET_TCP_MAXACC` (`0x20`)."
  @spec set_tcp_maxacc() :: non_neg_integer()
  def set_tcp_maxacc, do: 0x20

  @doc "SDK address for `SET_JOINT_JERK` (`0x21`)."
  @spec set_joint_jerk() :: non_neg_integer()
  def set_joint_jerk, do: 0x21

  @doc "SDK address for `SET_JOINT_MAXACC` (`0x22`)."
  @spec set_joint_maxacc() :: non_neg_integer()
  def set_joint_maxacc, do: 0x22

  @doc "SDK address for `SET_TCP_OFFSET` (`0x23`)."
  @spec set_tcp_offset() :: non_neg_integer()
  def set_tcp_offset, do: 0x23

  @doc "SDK address for `SET_LOAD_PARAM` (`0x24`)."
  @spec set_load_param() :: non_neg_integer()
  def set_load_param, do: 0x24

  @doc "SDK address for `SET_COLLIS_SENS` (`0x25`)."
  @spec set_collis_sens() :: non_neg_integer()
  def set_collis_sens, do: 0x25

  @doc "SDK address for `SET_TEACH_SENS` (`0x26`)."
  @spec set_teach_sens() :: non_neg_integer()
  def set_teach_sens, do: 0x26

  @doc "SDK address for `CLEAN_CONF` (`0x27`)."
  @spec clean_conf() :: non_neg_integer()
  def clean_conf, do: 0x27

  @doc "SDK address for `SAVE_CONF` (`0x28`)."
  @spec save_conf() :: non_neg_integer()
  def save_conf, do: 0x28

  # Kinematics and safety

  @doc "SDK address for `GET_IK` (`0x2B`)."
  @spec get_ik() :: non_neg_integer()
  def get_ik, do: 0x2B

  @doc "SDK address for `GET_FK` (`0x2C`)."
  @spec get_fk() :: non_neg_integer()
  def get_fk, do: 0x2C

  @doc "SDK address for `IS_JOINT_LIMIT` (`0x2D`)."
  @spec joint_limit_check() :: non_neg_integer()
  def joint_limit_check, do: 0x2D

  @doc "SDK address for `IS_TCP_LIMIT` (`0x2E`)."
  @spec tcp_limit_check() :: non_neg_integer()
  def tcp_limit_check, do: 0x2E

  @doc "SDK address for `SET_REDUCED_TRSV` (`0x2F`)."
  @spec set_reduced_trsv() :: non_neg_integer()
  def set_reduced_trsv, do: 0x2F

  @doc "SDK address for `SET_REDUCED_P2PV` (`0x30`)."
  @spec set_reduced_p2pv() :: non_neg_integer()
  def set_reduced_p2pv, do: 0x30

  @doc "SDK address for `GET_REDUCED_MODE` (`0x31`)."
  @spec get_reduced_mode() :: non_neg_integer()
  def get_reduced_mode, do: 0x31

  @doc "SDK address for `SET_REDUCED_MODE` (`0x32`)."
  @spec set_reduced_mode() :: non_neg_integer()
  def set_reduced_mode, do: 0x32

  @doc "SDK address for `SET_GRAVITY_DIR` (`0x33`)."
  @spec set_gravity_dir() :: non_neg_integer()
  def set_gravity_dir, do: 0x33

  @doc "SDK address for `SET_LIMIT_XYZ` (`0x34`)."
  @spec set_limit_xyz() :: non_neg_integer()
  def set_limit_xyz, do: 0x34

  @doc "SDK address for `GET_REDUCED_STATE` (`0x35`)."
  @spec get_reduced_state() :: non_neg_integer()
  def get_reduced_state, do: 0x35

  @doc "SDK address for `GET_JOINT_TAU` (`0x37`)."
  @spec get_joint_tau() :: non_neg_integer()
  def get_joint_tau, do: 0x37

  @doc "SDK address for `SET_SAFE_LEVEL` (`0x38`)."
  @spec set_safe_level() :: non_neg_integer()
  def set_safe_level, do: 0x38

  @doc "SDK address for `GET_SAFE_LEVEL` (`0x39`)."
  @spec get_safe_level() :: non_neg_integer()
  def get_safe_level, do: 0x39

  @doc "SDK address for `SET_REDUCED_JRANGE` (`0x3A`)."
  @spec set_reduced_jrange() :: non_neg_integer()
  def set_reduced_jrange, do: 0x3A

  @doc "SDK address for `SET_FENSE_ON` (`0x3B`)."
  @spec set_fense_on() :: non_neg_integer()
  def set_fense_on, do: 0x3B

  @doc "SDK address for `SET_COLLIS_REB` (`0x3C`)."
  @spec set_collis_reb() :: non_neg_integer()
  def set_collis_reb, do: 0x3C

  # Trajectories and system settings

  @doc "SDK address for `SET_TRAJ_RECORD` (`0x3D`)."
  @spec set_traj_record() :: non_neg_integer()
  def set_traj_record, do: 0x3D

  @doc "SDK address for `SAVE_TRAJ` (`0x3E`)."
  @spec save_traj() :: non_neg_integer()
  def save_traj, do: 0x3E

  @doc "SDK address for `LOAD_TRAJ` (`0x3F`)."
  @spec load_traj() :: non_neg_integer()
  def load_traj, do: 0x3F

  @doc "SDK address for `PLAY_TRAJ` (`0x40`)."
  @spec play_traj() :: non_neg_integer()
  def play_traj, do: 0x40

  @doc "SDK address for `GET_TRAJ_RW_STATUS` (`0x41`)."
  @spec get_traj_rw_status() :: non_neg_integer()
  def get_traj_rw_status, do: 0x41

  @doc "SDK address for `SET_ALLOW_APPROX_MOTION` (`0x42`)."
  @spec set_allow_approx_motion() :: non_neg_integer()
  def set_allow_approx_motion, do: 0x42

  @doc "SDK address for `GET_DH` (`0x43`)."
  @spec get_dh() :: non_neg_integer()
  def get_dh, do: 0x43

  @doc "SDK address for `SET_DH` (`0x44`)."
  @spec set_dh() :: non_neg_integer()
  def set_dh, do: 0x44

  @doc "SDK address for `GET_MOVEMENT` (`0x45`)."
  @spec get_movement() :: non_neg_integer()
  def get_movement, do: 0x45

  @doc "SDK address for `REPORT_TAU_OR_I` (`0x46`)."
  @spec report_tau_or_i() :: non_neg_integer()
  def report_tau_or_i, do: 0x46

  @doc "SDK address for `SET_TIMER` (`0x47`)."
  @spec set_timer() :: non_neg_integer()
  def set_timer, do: 0x47

  @doc "SDK address for `CANCEL_TIMER` (`0x48`)."
  @spec cancel_timer() :: non_neg_integer()
  def cancel_timer, do: 0x48

  @doc "SDK address for `SET_WORLD_OFFSET` (`0x49`)."
  @spec set_world_offset() :: non_neg_integer()
  def set_world_offset, do: 0x49

  @doc "SDK address for `CNTER_RESET` (`0x4A`)."
  @spec cnter_reset() :: non_neg_integer()
  def cnter_reset, do: 0x4A

  @doc "SDK address for `CNTER_PLUS` (`0x4B`)."
  @spec cnter_plus() :: non_neg_integer()
  def cnter_plus, do: 0x4B

  @doc "SDK address for `CAL_POSE_OFFSET` (`0x4C`)."
  @spec cal_pose_offset() :: non_neg_integer()
  def cal_pose_offset, do: 0x4C

  @doc "SDK address for `SET_SELF_COLLIS_CHECK` (`0x4D`)."
  @spec set_self_collis_check() :: non_neg_integer()
  def set_self_collis_check, do: 0x4D

  @doc "SDK address for `SET_COLLIS_TOOL` (`0x4E`)."
  @spec set_collis_tool() :: non_neg_integer()
  def set_collis_tool, do: 0x4E

  @doc "SDK address for `SET_SIMULATION_ROBOT` (`0x4F`)."
  @spec set_simulation_robot() :: non_neg_integer()
  def set_simulation_robot, do: 0x4F

  # Velocity and relative motion

  @doc "SDK address for `SET_CARTV_CONTINUE` (`0x50`)."
  @spec set_cartv_continue() :: non_neg_integer()
  def set_cartv_continue, do: 0x50

  @doc "SDK address for `VC_SET_JOINTV` (`0x51`)."
  @spec vc_set_jointv() :: non_neg_integer()
  def vc_set_jointv, do: 0x51

  @doc "SDK address for `VC_SET_CARTV` (`0x52`)."
  @spec vc_set_cartv() :: non_neg_integer()
  def vc_set_cartv, do: 0x52

  @doc "SDK address for `MOVE_RELATIVE` (`0x53`)."
  @spec move_relative() :: non_neg_integer()
  def move_relative, do: 0x53

  @doc "SDK address for `GET_TCP_POSE_AA` (`0x5B`)."
  @spec get_tcp_pose_aa() :: non_neg_integer()
  def get_tcp_pose_aa, do: 0x5B

  @doc "SDK address for `MOVE_SERVO_CART_AA` (`0x5D`)."
  @spec move_servo_cart_aa() :: non_neg_integer()
  def move_servo_cart_aa, do: 0x5D

  # Servo registers

  @doc "SDK address for `SERVO_W16B` (`0x65`)."
  @spec servo_w16b() :: non_neg_integer()
  def servo_w16b, do: 0x65

  @doc "SDK address for `SERVO_R16B` (`0x66`)."
  @spec servo_r16b() :: non_neg_integer()
  def servo_r16b, do: 0x66

  @doc "SDK address for `SERVO_W32B` (`0x67`)."
  @spec servo_w32b() :: non_neg_integer()
  def servo_w32b, do: 0x67

  @doc "SDK address for `SERVO_R32B` (`0x68`)."
  @spec servo_r32b() :: non_neg_integer()
  def servo_r32b, do: 0x68

  @doc "SDK address for `SERVO_ZERO` (`0x69`)."
  @spec servo_zero() :: non_neg_integer()
  def servo_zero, do: 0x69

  @doc "SDK address for `SERVO_DBMSG` (`0x6A`)."
  @spec servo_dbmsg() :: non_neg_integer()
  def servo_dbmsg, do: 0x6A

  @doc "SDK address for `SERVO_ERROR` (`0x6B`)."
  @spec servo_error() :: non_neg_integer()
  def servo_error, do: 0x6B

  # Calibration

  @doc "SDK address for `CALI_TCP_POSE` (`0x6F`)."
  @spec cali_tcp_pose() :: non_neg_integer()
  def cali_tcp_pose, do: 0x6F

  @doc "SDK address for `CALI_TCP_ORIENT` (`0x70`)."
  @spec cali_tcp_orient() :: non_neg_integer()
  def cali_tcp_orient, do: 0x70

  @doc "SDK address for `CALI_WRLD_ORIENT` (`0x71`)."
  @spec cali_wrld_orient() :: non_neg_integer()
  def cali_wrld_orient, do: 0x71

  @doc "SDK address for `CALI_WRLD_POSE` (`0x72`)."
  @spec cali_wrld_pose() :: non_neg_integer()
  def cali_wrld_pose, do: 0x72

  @doc "SDK address for `IDEN_FRIC` (`0x73`)."
  @spec iden_fric() :: non_neg_integer()
  def iden_fric, do: 0x73

  # Tool and controller I/O

  @doc "SDK address for `TGPIO_MB_TIOUT` (`0x7B`)."
  @spec tgpio_mb_tiout() :: non_neg_integer()
  def tgpio_mb_tiout, do: 0x7B

  @doc "SDK address for `TGPIO_ERR` (`0x7D`)."
  @spec tgpio_err() :: non_neg_integer()
  def tgpio_err, do: 0x7D

  @doc "SDK address for `TGPIO_W16B` (`0x7F`)."
  @spec tgpio_w16b() :: non_neg_integer()
  def tgpio_w16b, do: 0x7F

  @doc "SDK address for `TGPIO_R16B` (`0x80`)."
  @spec tgpio_r16b() :: non_neg_integer()
  def tgpio_r16b, do: 0x80

  @doc "SDK address for `TGPIO_W32B` (`0x81`)."
  @spec tgpio_w32b() :: non_neg_integer()
  def tgpio_w32b, do: 0x81

  @doc "SDK address for `TGPIO_R32B` (`0x82`)."
  @spec tgpio_r32b() :: non_neg_integer()
  def tgpio_r32b, do: 0x82

  @doc "SDK address for `CGPIO_GET_DIGIT` (`0x83`)."
  @spec cgpio_get_digit() :: non_neg_integer()
  def cgpio_get_digit, do: 0x83

  @doc "SDK address for `CGPIO_GET_ANALOG1` (`0x84`)."
  @spec cgpio_get_analog1() :: non_neg_integer()
  def cgpio_get_analog1, do: 0x84

  @doc "SDK address for `CGPIO_GET_ANALOG2` (`0x85`)."
  @spec cgpio_get_analog2() :: non_neg_integer()
  def cgpio_get_analog2, do: 0x85

  @doc "SDK address for `CGPIO_SET_DIGIT` (`0x86`)."
  @spec cgpio_set_digit() :: non_neg_integer()
  def cgpio_set_digit, do: 0x86

  @doc "SDK address for `CGPIO_SET_ANALOG1` (`0x87`)."
  @spec cgpio_set_analog1() :: non_neg_integer()
  def cgpio_set_analog1, do: 0x87

  @doc "SDK address for `CGPIO_SET_ANALOG2` (`0x88`)."
  @spec cgpio_set_analog2() :: non_neg_integer()
  def cgpio_set_analog2, do: 0x88

  @doc "SDK address for `CGPIO_SET_IN_FUN` (`0x89`)."
  @spec cgpio_set_in_fun() :: non_neg_integer()
  def cgpio_set_in_fun, do: 0x89

  @doc "SDK address for `CGPIO_SET_OUT_FUN` (`0x8A`)."
  @spec cgpio_set_out_fun() :: non_neg_integer()
  def cgpio_set_out_fun, do: 0x8A

  @doc "SDK address for `CGPIO_GET_STATE` (`0x8B`)."
  @spec cgpio_get_state() :: non_neg_integer()
  def cgpio_get_state, do: 0x8B

  @doc "SDK address for `GET_PWR_VERSION` (`0x8C`)."
  @spec get_pwr_version() :: non_neg_integer()
  def get_pwr_version, do: 0x8C

  @doc "SDK address for `GET_HD_TYPES` (`0x8D`)."
  @spec get_hd_types() :: non_neg_integer()
  def get_hd_types, do: 0x8D

  @doc "SDK address for `DELAYED_CGPIO_SET` (`0x8E`)."
  @spec delayed_cgpio_set() :: non_neg_integer()
  def delayed_cgpio_set, do: 0x8E

  @doc "SDK address for `DELAYED_TGPIO_SET` (`0x8F`)."
  @spec delayed_tgpio_set() :: non_neg_integer()
  def delayed_tgpio_set, do: 0x8F

  @doc "SDK address for `POSITION_CGPIO_SET` (`0x90`)."
  @spec position_cgpio_set() :: non_neg_integer()
  def position_cgpio_set, do: 0x90

  @doc "SDK address for `POSITION_TGPIO_SET` (`0x91`)."
  @spec position_tgpio_set() :: non_neg_integer()
  def position_tgpio_set, do: 0x91

  @doc "SDK address for `SET_IO_STOP_RESET` (`0x92`)."
  @spec set_io_stop_reset() :: non_neg_integer()
  def set_io_stop_reset, do: 0x92

  @doc "SDK address for `POSITION_CGPIO_SET_ANALOG` (`0x93`)."
  @spec position_cgpio_set_analog() :: non_neg_integer()
  def position_cgpio_set_analog, do: 0x93

  # Force sensing and control

  @doc "SDK address for `FTSENSOR_GET_DATA_OLD` for firmware before 1.8.3 (`0x96`)."
  @spec ft_get_data_old() :: non_neg_integer()
  def ft_get_data_old, do: 0x96

  @doc "SDK address for `FTSENSOR_SET_MODE` (`0xCA`)."
  @spec ft_set_mode() :: non_neg_integer()
  def ft_set_mode, do: 0xCA

  @doc "SDK address for `FTSENSOR_GET_MODE` (`0xCB`)."
  @spec ft_get_mode() :: non_neg_integer()
  def ft_get_mode, do: 0xCB

  @doc "SDK address for `IDEN_LOAD` (`0xCC`)."
  @spec iden_load() :: non_neg_integer()
  def iden_load, do: 0xCC

  @doc "SDK address for `FTSENSOR_SET_LOAD_OFFSET` (`0xCD`)."
  @spec ft_set_load_offset() :: non_neg_integer()
  def ft_set_load_offset, do: 0xCD

  @doc "SDK address for `FTSENSOR_SET_ZERO` (`0xCE`)."
  @spec ft_set_zero() :: non_neg_integer()
  def ft_set_zero, do: 0xCE

  @doc "SDK address for `ADMITTANCE_CONFIG` (`0xCF`)."
  @spec admittance_config() :: non_neg_integer()
  def admittance_config, do: 0xCF

  @doc "SDK address for `FORCE_CTRL_PID` (`0xD0`)."
  @spec force_ctrl_pid() :: non_neg_integer()
  def force_ctrl_pid, do: 0xD0

  @doc "SDK address for `FORCE_CTRL_CONFIG` (`0xD1`)."
  @spec force_ctrl_config() :: non_neg_integer()
  def force_ctrl_config, do: 0xD1

  @doc "SDK address for `ADMITTANCE_CTRL_MKB` (`0xD2`)."
  @spec admittance_ctrl_mkb() :: non_neg_integer()
  def admittance_ctrl_mkb, do: 0xD2

  @doc "SDK address for `ADMITTANCE_CTRL_CONFIG` (`0xD3`)."
  @spec admittance_ctrl_config() :: non_neg_integer()
  def admittance_ctrl_config, do: 0xD3

  @doc "SDK address for `FTSENSOR_GET_CONFIG` (`0xD4`)."
  @spec ft_get_config() :: non_neg_integer()
  def ft_get_config, do: 0xD4

  # Controller information and feedback

  @doc "SDK address for `GET_TRAJ_SPEEDING` (`0xE6`)."
  @spec get_traj_speeding() :: non_neg_integer()
  def get_traj_speeding, do: 0xE6

  @doc "SDK address for `GET_MAX_JOINT_VELOCITY` (`0xE7`)."
  @spec get_max_joint_velocity() :: non_neg_integer()
  def get_max_joint_velocity, do: 0xE7

  @doc "SDK address for `SET_COMMON_PARAM` (`0xE8`)."
  @spec set_common_param() :: non_neg_integer()
  def set_common_param, do: 0xE8

  @doc "SDK address for `GET_COMMON_PARAM` (`0xE9`)."
  @spec get_common_param() :: non_neg_integer()
  def get_common_param, do: 0xE9

  @doc "SDK address for `GET_COMMON_INFO` (`0xEA`)."
  @spec get_common_info() :: non_neg_integer()
  def get_common_info, do: 0xEA

  @doc "SDK address for `TGPIO_COM_TIOUT` (`0xF0`)."
  @spec tgpio_com_tiout() :: non_neg_integer()
  def tgpio_com_tiout, do: 0xF0

  @doc "SDK address for `RS485_AGENT` (`0xF1`)."
  @spec rs485_agent() :: non_neg_integer()
  def rs485_agent, do: 0xF1

  @doc "SDK address for `FEEDBACK_CHECK` (`0xFD`)."
  @spec feedback_check() :: non_neg_integer()
  def feedback_check, do: 0xFD

  @doc "SDK address for `SET_FEEDBACK_TYPE` (`0xFE`)."
  @spec set_feedback_type() :: non_neg_integer()
  def set_feedback_type, do: 0xFE
end
