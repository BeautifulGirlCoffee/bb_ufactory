# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.ProtocolTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Protocol do
    @spec build_frame(non_neg_integer(), byte(), binary()) :: binary()
    @spec cmd_clean_error(non_neg_integer()) :: binary()
    @spec cmd_clean_warn(non_neg_integer()) :: binary()
    @spec cmd_enable(non_neg_integer(), boolean()) :: binary()
    @spec cmd_ft_sensor_enable(non_neg_integer(), boolean()) :: binary()
    @spec cmd_get_cartesian_pose(non_neg_integer()) :: binary()
    @spec cmd_get_error(non_neg_integer()) :: binary()
    @spec cmd_get_fk(non_neg_integer(), [number()]) :: binary()
    @spec cmd_get_ft_data(non_neg_integer()) :: binary()
    @spec cmd_get_ik(
            non_neg_integer(),
            {number(), number(), number(), number(), number(), number()}
          ) ::
            binary()
    @spec cmd_get_joint_angles(non_neg_integer()) :: binary()
    @spec cmd_gripper_enable(non_neg_integer(), boolean()) :: binary()
    @spec cmd_gripper_position(non_neg_integer(), non_neg_integer()) :: binary()
    @spec cmd_gripper_speed(non_neg_integer(), non_neg_integer()) :: binary()
    @spec cmd_joint_limit_check(non_neg_integer(), [number()]) :: binary()
    @spec cmd_linear_track_enable(non_neg_integer(), boolean()) :: binary()
    @spec cmd_linear_track_move(non_neg_integer(), float(), non_neg_integer()) ::
            {binary(), binary()}
    @spec cmd_linear_track_read_position(non_neg_integer()) :: binary()
    @spec cmd_move_cartesian(
            non_neg_integer(),
            {float(), float(), float(), float(), float(), float()},
            float(),
            float()
          ) :: binary()
    @spec cmd_move_joints(non_neg_integer(), [float()], float(), float()) :: binary()
    @spec cmd_set_collision_rebound(non_neg_integer(), boolean()) :: binary()
    @spec cmd_set_collision_sensitivity(non_neg_integer(), 0..5) :: binary()
    @spec cmd_set_fence_on(non_neg_integer(), boolean()) :: binary()
    @spec cmd_set_mode(non_neg_integer(), 0..7) :: binary()
    @spec cmd_set_reduced_joint_ranges(non_neg_integer(), [{float(), float()}]) :: binary()
    @spec cmd_set_reduced_joint_speed(non_neg_integer(), float()) :: binary()
    @spec cmd_set_reduced_mode(non_neg_integer(), boolean()) :: binary()
    @spec cmd_set_reduced_tcp_speed(non_neg_integer(), float()) :: binary()
    @spec cmd_set_self_collision_check(non_neg_integer(), boolean()) :: binary()
    @spec cmd_set_state(non_neg_integer(), 0..4) :: binary()
    @spec cmd_set_tcp_boundary(
            non_neg_integer(),
            integer(),
            integer(),
            integer(),
            integer(),
            integer(),
            integer()
          ) :: binary()
    @spec cmd_set_tcp_load(non_neg_integer(), float(), float(), float(), float()) :: binary()
    @spec cmd_set_tcp_offset(
            non_neg_integer(),
            float(),
            float(),
            float(),
            float(),
            float(),
            float()
          ) ::
            binary()
    @spec cmd_stop(non_neg_integer()) :: binary()
    @spec cmd_tcp_limit_check(
            non_neg_integer(),
            {number(), number(), number(), number(), number(), number()}
          ) :: binary()
    @spec decode_fp32(<<_::32>>) :: float()
    @spec decode_fp32s(binary(), non_neg_integer()) :: [float()]
    @spec encode_fp32(float()) :: <<_::32>>
    @spec encode_fp32s([float()]) :: binary()
    @spec heartbeat() :: binary()
    @spec parse_fk_response(binary()) ::
            {:ok, {float(), float(), float(), float(), float(), float()}}
            | {:error, :invalid_response}
    @spec parse_ik_response(binary()) :: {:ok, [float()]} | {:error, :invalid_response}
    @spec parse_limit_check(binary()) ::
            {:ok, :within_limits | :beyond_limits} | {:error, :invalid_response}
    @spec parse_linear_track_position(binary()) :: {:ok, float()} | {:error, :invalid_response}
    @spec parse_response(binary()) ::
            {:ok, {byte(), byte(), binary()}, binary()} | {:more} | {:error, term()}
  end
end
