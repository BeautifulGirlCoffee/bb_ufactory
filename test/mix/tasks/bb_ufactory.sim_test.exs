# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.BbUfactory.SimTest do
  use ExUnit.Case, async: false

  import ExUnit.CaptureIO

  alias BB.Ufactory.Simulator.CLI
  alias Mix.Tasks.BbUfactory.Sim

  defmodule Ready do
    def wait_until_ready(timeout: 90_000), do: :ok
    def available?, do: true
  end

  defmodule Booting do
    def wait_until_ready(timeout: 90_000), do: {:error, :timeout}
    def available?, do: false
  end

  # Record the actual argument lists with no shell, Docker daemon, module
  # replacement or global environment changes.
  defp docker(replies \\ %{}) do
    fn [command | _] = args ->
      send(self(), {:docker, args})
      Map.get(replies, command, {"", 0})
    end
  end

  defp calls do
    receive do
      {:docker, args} -> [args | calls()]
    after
      0 -> []
    end
  end

  test "rejects unknown operations and models before removing any container" do
    assert_raise Mix.Error, ~r/Usage:/, fn -> CLI.run(["restart"], docker(), Ready) end

    assert_raise Mix.Error, ~r/Unknown model/, fn ->
      CLI.run(["start", "unknown"], docker(), Ready)
    end

    assert_raise OptionParser.ParseError, fn -> Sim.run(["--unknown"]) end
    assert calls() == []
  end

  test "starts the default xarm6 even if there is no previous container" do
    runner = docker(%{"rm" => {"not found", 1}})
    output = capture_io(fn -> CLI.run(["start"], runner, Ready) end)

    assert [
             ["rm", "-f", "bb_ufactory_sim"],
             ["run", "-dit", "--platform", "linux/amd64", "--name", "bb_ufactory_sim" | flags],
             ["exec", "-d", "bb_ufactory_sim", "/xarm_scripts/xarm_start.sh", "6", "6"]
           ] = calls()

    expected_ports =
      for port <- ~w(18333 502 503 504 30000 30001 30002 30003),
          arg <- ["-p", "#{port}:#{port}"],
          do: arg

    assert flags == expected_ports ++ ["danielwang123321/uf-ubuntu-docker"]

    assert output =~ "Simulator ready (xarm6)"
  end

  for {model, args} <- [
        {"xarm5", ~w(5 5)},
        {"xarm7", ~w(7 7)},
        {"lite6", ~w(6 9)},
        {"xarm850", ~w(6 12)}
      ] do
    test "selects #{model} firmware with a custom name and image" do
      model = unquote(model)
      args = unquote(args)

      output =
        capture_io(fn ->
          CLI.run(["start", model, "--name", "my-arm", "--image", "local:sim"], docker(), Ready)
        end)

      assert [
               ["rm", "-f", "my-arm"],
               ["run", "-dit", "--platform", "linux/amd64", "--name", "my-arm" | flags],
               ["exec", "-d", "my-arm", "/xarm_scripts/xarm_start.sh" | ^args]
             ] = calls()

      assert List.last(flags) == "local:sim"
      assert output =~ "SIM_MODEL=#{model} mix test --include simulator"
    end
  end

  test "reports firmware readiness failure after successful container startup" do
    capture_io(fn ->
      assert_raise Mix.Error, ~r/Firmware did not become ready within 90s/, fn ->
        CLI.run(["start"], docker(), Booting)
      end
    end)
  end

  test "preserves Docker diagnostics and never starts firmware after run fails" do
    runner = docker(%{"run" => {"image unavailable", 125}})

    assert_raise Mix.Error, ~r/docker run .*exit 125.*image unavailable/s, fn ->
      CLI.run(["start"], runner, Ready)
    end

    assert [["rm", "-f", "bb_ufactory_sim"], ["run" | _]] = calls()
  end

  test "only a missing Docker executable triggers the installation hint" do
    assert_raise Mix.Error, ~r/docker CLI was not found/, fn ->
      CLI.run(["status"], fn _ -> :erlang.error(:enoent) end, Ready)
    end

    error =
      assert_raise ErlangError, fn ->
        CLI.run(["status"], fn _ -> :erlang.error(:eacces) end, Ready)
      end

    assert error.original == :eacces
  end

  test "distinguishes a missing container from a booting or ready controller" do
    assert capture_io(fn -> CLI.run(["status"], docker(), Ready) end) =~ "Container: not running"
    assert calls() == [["ps", "-q", "-f", "name=^bb_ufactory_sim$"]]

    runner = docker(%{"ps" => {"container-id\n", 0}})
    assert capture_io(fn -> CLI.run(["status"], runner, Booting) end) =~ "Firmware: NOT ready"
    assert capture_io(fn -> CLI.run(["status"], runner, Ready) end) =~ "Firmware: ready"
  end

  test "requests recent logs and handles repeated stops" do
    runner = docker(%{"logs" => {"boot complete\n", 0}})

    assert capture_io(fn -> CLI.run(["logs", "--name", "my-arm"], runner, Ready) end) ==
             "boot complete\n"

    assert calls() == [["logs", "--tail", "200", "my-arm"]]

    assert capture_io(fn -> CLI.run(["stop", "--name", "my-arm"], runner, Ready) end) =~
             "my-arm removed"

    assert calls() == [["rm", "-f", "my-arm"]]

    missing = docker(%{"rm" => {"not found", 1}})

    assert capture_io(fn -> CLI.run(["stop", "--name", "my-arm"], missing, Ready) end) =~
             "my-arm was not running"

    assert calls() == [["rm", "-f", "my-arm"]]
  end
end
