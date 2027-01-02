# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Ufactory.ReportPerformanceTest do
  use ExUnit.Case, async: false

  import BB.Ufactory.Loopback

  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.Ufactory.Report

  @moduletag capture_log: true

  # A representable J1 increment makes a duplicated or reordered sample
  # visible even at the highest sequence number.
  defp frame(seq) do
    angle = seq / 1_024

    <<135::32, 0, seq::16, angle::float-little-32, 0::608, 1.0::float-little-32, 0::352>>
  end

  @tag :load
  test "a burst of five seconds of 100 Hz reports preserves each sample in order" do
    peer = start_robot(__MODULE__.Burst)
    frames = for seq <- 1..500, into: <<>>, do: frame(seq)

    # Split inside both a length prefix and a payload.
    <<first::binary-size(2), middle::binary-size(10_000), last::binary>> = frames
    for chunk <- [first, middle, last], do: assert(:ok = :gen_tcp.send(peer.report, chunk))

    Enum.reduce(1..500, nil, fn seq, previous ->
      assert_receive {:bb, [:sensor, :xarm],
                      %Message{payload: %JointState{positions: [angle | _]}, monotonic_time: time}},
                     2_000

      assert angle == seq / 1_024
      if previous, do: assert(time > previous)
      time
    end)

    assert {:ok, %{report: :fresh, wrench: :fresh}} = BB.Ufactory.feedback_health(peer.robot)
    shutdown_robot(peer)
  end

  @tag :bench
  test "decoding a full report uses less than a tenth of the 100 Hz period on average" do
    count = 2_000
    stream = for seq <- 1..count, into: <<>>, do: frame(seq)

    {elapsed_us, result} = :timer.tc(fn -> decode(stream, 0, 0.0) end)
    assert result == {count, count * 1.0}
    assert elapsed_us < count * 1_000, "took #{elapsed_us} µs for #{count} reports"
  end

  defp decode(<<>>, count, force), do: {count, force}

  defp decode(stream, count, force) do
    {:ok, %{cmd_count: seq, ft_filtered: [fx | _]}, rest} = Report.parse_report(stream)
    assert seq == count + 1
    decode(rest, seq, force + fx)
  end
end
