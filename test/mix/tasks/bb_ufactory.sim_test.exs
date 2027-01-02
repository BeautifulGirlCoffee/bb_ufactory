# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.BbUfactory.SimTest do
  use ExUnit.Case, async: false
  use Mimic

  import ExUnit.CaptureIO

  alias BB.Ufactory.Simulator
  alias Mix.Tasks.BbUfactory.Sim

  @moduletag :tmp_dir

  # Under coverage Mimic copies eagerly. Wait for this synchronous suite
  # so the async API tests inspect the unmodified simulator module.
  setup_all do
    Mimic.copy(Simulator)
  end

  setup :verify_on_exit!

  setup %{tmp_dir: dir} do
    # The test executable is the only command on PATH. Even a failing test
    # cannot invoke the host Docker daemon or remove a developer's simulator.
    docker = Path.join(dir, "docker")
    path = System.fetch_env!("PATH")
    on_exit(fn -> System.put_env("PATH", path) end)
    System.put_env("PATH", dir)
    stub_docker(docker, "exit 0")
    %{docker: docker}
  end

  defp stub_docker(path, response) do
    File.write!(path, """
    #!/bin/sh
    printf '%s\\n' "$*" >> "$0.calls"
    #{response}
    """)

    File.chmod!(path, 0o700)
  end

  defp docker_calls(docker) do
    (docker <> ".calls") |> File.read!() |> String.split("\n", trim: true)
  end

  test "rejects unknown operations and models before removing any container", %{docker: docker} do
    assert_raise Mix.Error, ~r/Usage:/, fn -> Sim.run(["restart"]) end
    assert_raise Mix.Error, ~r/Unknown model/, fn -> Sim.run(["start", "unknown"]) end
    assert_raise OptionParser.ParseError, fn -> Sim.run(["start", "--unknown"]) end
    refute File.exists?(docker <> ".calls")
  end

  test "starts the default xarm6 only after clearing the previous container", %{docker: docker} do
    stub_docker(docker, ~s(if [ "$1" = "rm" ]; then exit 1; fi))
    expect(Simulator, :wait_until_ready, fn [timeout: 90_000] -> :ok end)
    output = capture_io(fn -> Sim.run(["start"]) end)

    assert [
             "rm -f bb_ufactory_sim",
             run,
             "exec -d bb_ufactory_sim /xarm_scripts/xarm_start.sh 6 6"
           ] =
             docker_calls(docker)

    assert run =~ "run -dit --platform linux/amd64 --name bb_ufactory_sim "
    assert run =~ "-p 502:502"
    assert run =~ "-p 30003:30003"
    assert String.ends_with?(run, "danielwang123321/uf-ubuntu-docker")
    assert output =~ "Simulator ready (xarm6)"
  end

  for {model, args} <- [{"xarm5", "5 5"}, {"xarm7", "7 7"}, {"lite6", "6 9"}, {"xarm850", "6 12"}] do
    test "selects #{model} firmware with a custom name and image", %{docker: docker} do
      expect(Simulator, :wait_until_ready, fn [timeout: 90_000] -> :ok end)
      model = unquote(model)

      output =
        capture_io(fn ->
          Sim.run(["start", model, "--name", "my-arm", "--image", "local:sim"])
        end)

      assert ["rm -f my-arm", run, exec] = docker_calls(docker)
      assert run =~ "--name my-arm "
      assert String.ends_with?(run, "local:sim")
      assert exec == "exec -d my-arm /xarm_scripts/xarm_start.sh " <> unquote(args)
      assert output =~ "SIM_MODEL=#{model} mix test --include simulator"
    end
  end

  test "reports firmware readiness failure after successful container startup" do
    expect(Simulator, :wait_until_ready, fn [timeout: 90_000] -> {:error, :timeout} end)

    capture_io(fn ->
      assert_raise Mix.Error, ~r/Firmware did not become ready within 90s/, fn ->
        Sim.run(["start"])
      end
    end)
  end

  test "preserves Docker diagnostics and never starts firmware after run fails", %{docker: docker} do
    stub_docker(docker, ~S(if [ "$1" = "run" ]; then echo 'image unavailable' >&2; exit 125; fi))

    assert_raise Mix.Error, ~r/docker run .*exit 125.*image unavailable/s, fn ->
      Sim.run(["start"])
    end

    assert ["rm -f bb_ufactory_sim", "run " <> _] = docker_calls(docker)
    File.rm!(docker)
    assert_raise Mix.Error, ~r/docker CLI was not found/, fn -> Sim.run(["status"]) end
  end

  test "distinguishes a missing container from a booting or ready controller", %{docker: docker} do
    assert capture_io(fn -> Sim.run(["status"]) end) =~ "Container: not running"
    stub_docker(docker, "echo container-id")
    expect(Simulator, :available?, fn -> false end)
    expect(Simulator, :available?, fn -> true end)
    assert capture_io(fn -> Sim.run(["status"]) end) =~ "Firmware: NOT ready"
    assert capture_io(fn -> Sim.run(["status"]) end) =~ "Firmware: ready"
  end

  test "requests recent logs and handles repeated stops", %{docker: docker} do
    stub_docker(docker, "echo 'boot complete'")
    assert capture_io(fn -> Sim.run(["logs", "--name", "my-arm"]) end) == "boot complete\n"
    assert capture_io(fn -> Sim.run(["stop", "--name", "my-arm"]) end) =~ "my-arm removed"
    stub_docker(docker, "exit 1")
    assert capture_io(fn -> Sim.run(["stop", "--name", "my-arm"]) end) =~ "my-arm was not running"
    assert docker_calls(docker) == ["logs --tail 200 my-arm", "rm -f my-arm", "rm -f my-arm"]
  end
end
