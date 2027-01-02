# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.Simulator.CLI do
  @moduledoc false

  @default_image "danielwang123321/uf-ubuntu-docker"
  @default_name "bb_ufactory_sim"

  # Model → "<axes> <device_type>" arguments for /xarm_scripts/xarm_start.sh
  @models %{
    "xarm5" => ["5", "5"],
    "xarm6" => ["6", "6"],
    "xarm7" => ["7", "7"],
    "lite6" => ["6", "9"],
    "xarm850" => ["6", "12"]
  }

  @ports ~w(18333 502 503 504 30000 30001 30002 30003)

  @doc "Runs a simulator command using the given Docker runner and readiness probe."
  @spec run([String.t()], ([String.t()] -> {String.t(), non_neg_integer()}), module()) :: :ok
  def run(argv, run_docker, firmware) do
    {opts, args} = OptionParser.parse!(argv, strict: [image: :string, name: :string])
    image = opts[:image] || @default_image
    name = opts[:name] || @default_name

    case args do
      ["start"] -> start(run_docker, firmware, image, name, "xarm6")
      ["start", model] -> start(run_docker, firmware, image, name, model)
      ["stop"] -> stop(run_docker, name)
      ["status"] -> status(run_docker, firmware, name)
      ["logs"] -> logs(run_docker, name)
      _ -> Mix.raise("Usage: mix bb_ufactory.sim start [MODEL] | stop | status | logs")
    end
  end

  defp start(run_docker, firmware, image, name, model) do
    firmware_args =
      Map.get(@models, model) ||
        Mix.raise(
          "Unknown model #{inspect(model)} — expected one of: " <>
            Enum.map_join(@models, ", ", fn {model_name, _args} -> model_name end)
        )

    # Always recreate so a previously started firmware (possibly a different
    # model) is fully torn down.
    docker(run_docker, ["rm", "-f", name], ok_to_fail: true)

    port_flags = Enum.flat_map(@ports, fn p -> ["-p", "#{p}:#{p}"] end)

    # -it: the image's entrypoint is a bare shell that exits without a TTY.
    # --platform: the image is amd64-only; ARM hosts run it under emulation.
    {_, 0} =
      docker(
        run_docker,
        ["run", "-dit", "--platform", "linux/amd64", "--name", name] ++
          port_flags ++ [image]
      )

    Mix.shell().info("Container #{name} started.")

    Mix.shell().info(
      "Starting #{model} firmware (xarm_start.sh #{Enum.join(firmware_args, " ")})..."
    )

    {_, 0} =
      docker(run_docker, ["exec", "-d", name, "/xarm_scripts/xarm_start.sh" | firmware_args])

    Mix.shell().info("Waiting for firmware readiness (protocol-level probe)...")

    case firmware.wait_until_ready(timeout: 90_000) do
      :ok ->
        Mix.shell().info("Simulator ready (#{model}). Studio UI: http://127.0.0.1:18333")
        Mix.shell().info("Run tests with: SIM_MODEL=#{model} mix test --include simulator")

      {:error, :timeout} ->
        Mix.raise("Firmware did not become ready within 90s — check: mix bb_ufactory.sim logs")
    end
  end

  defp stop(run_docker, name) do
    case docker(run_docker, ["rm", "-f", name], ok_to_fail: true) do
      {_, 0} -> Mix.shell().info("Container #{name} removed.")
      _ -> Mix.shell().info("Container #{name} was not running.")
    end
  end

  defp status(run_docker, firmware, name) do
    case docker(run_docker, ["ps", "-q", "-f", "name=^#{name}$"], ok_to_fail: true) do
      {out, 0} when out != "" ->
        Mix.shell().info("Container: running")

        if firmware.available?() do
          Mix.shell().info("Firmware: ready (command + report sockets answering)")
        else
          Mix.shell().info("Firmware: NOT ready (still booting, or not started)")
        end

      _ ->
        Mix.shell().info("Container: not running")
    end
  end

  defp logs(run_docker, name) do
    {out, _} = docker(run_docker, ["logs", "--tail", "200", name], ok_to_fail: true)
    Mix.shell().info(out)
  end

  defp docker(run_docker, args, opts \\ []) do
    {out, exit_code} = run_docker.(args)

    if exit_code != 0 and not Keyword.get(opts, :ok_to_fail, false) do
      Mix.raise("docker #{Enum.join(args, " ")} failed (exit #{exit_code}):\n#{out}")
    end

    {String.trim(out), exit_code}
  rescue
    e in ErlangError ->
      if e.original == :enoent do
        Mix.raise("The docker CLI was not found on PATH — install Docker to use the simulator.")
      else
        reraise e, __STACKTRACE__
      end
  end
end
