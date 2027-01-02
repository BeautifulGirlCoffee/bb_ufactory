# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.SimulatorTest do
  use Plumbline.APICase, async: true

  public_api BB.Ufactory.Simulator do
    @type opts() :: [
            host: String.t(),
            command_port: pos_integer(),
            report_port: pos_integer(),
            timeout: pos_integer()
          ]
    @type report() :: map()
    @function available?: 0
    @spec available?(opts()) :: boolean()
    @spec await_report(:gen_tcp.socket(), binary(), pos_integer(), (report() ->
                                                                      as_boolean(term()))) ::
            {:ok, report(), binary()} | {:error, term()}
    @function command: 2
    @spec command(:gen_tcp.socket(), binary(), timeout()) ::
            {:ok, {byte(), byte(), binary()}, binary()} | {:error, term()}
    @function connect_command: 0
    @spec connect_command(opts()) :: {:ok, :gen_tcp.socket()} | {:error, term()}
    @function connect_report: 0
    @spec connect_report(opts()) :: {:ok, :gen_tcp.socket()} | {:error, term()}
    @function current_state: 0
    @spec current_state(opts()) :: {:ok, report()} | {:error, term()}
    @spec drain(:gen_tcp.socket()) :: :ok
    @function prepare_arm: 1
    @spec prepare_arm(:gen_tcp.socket(), keyword()) :: :ok | {:error, term()}
    @function reachable?: 2
    @spec reachable?(
            :gen_tcp.socket(),
            {number(), number(), number(), number(), number(), number()},
            keyword()
          ) :: {:ok, boolean()} | {:error, term()}
    @function read_report: 1
    @function read_report: 2
    @spec read_report(:gen_tcp.socket(), binary(), timeout()) ::
            {:ok, report(), binary()} | {:error, term()}
    @spec send_frame(:gen_tcp.socket(), binary()) :: :ok | {:error, term()}
    @function wait_until_ready: 0
    @spec wait_until_ready(opts()) :: :ok | {:error, :timeout}
  end
end
