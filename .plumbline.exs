# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

# Plumbline's cumulative checks include strict Credo, zero xref cycles,
# the standard 100% Doctor policy and Dialyzer with unused filters reported.
# Direct dependencies also activate Reach and ExDNA (zero duplicate blocks).
# The lock protects the checks, the measured floor and the reviewed contracts.
[
  coverage: [threshold: 98],
  package_rules: true,
  inventory: [enabled: true, load: true, bench: true],
  api: [
    enabled: true,
    required: ~w(
      BB.Ufactory
      BB.Ufactory.FeedbackHealth
      BB.Ufactory.Message.ArmStatus
      BB.Ufactory.Message.CartesianPose
      BB.Ufactory.Message.Command.CartesianMove
      BB.Ufactory.Message.Contact
      BB.Ufactory.Message.Wrench
      BB.Ufactory.Robots.XArm6
      BB.Ufactory.Model
      BB.Ufactory.Protocol
      BB.Ufactory.Report
      BB.Ufactory.Simulator
      BB.Ufactory.SimulatorCase
      BB.Error.Protocol.Ufactory.CommandFailed
      BB.Error.Protocol.Ufactory.CommandRejected
      BB.Error.Protocol.Ufactory.ConnectionError
      BB.Error.Protocol.Ufactory.HardwareFault
    )
  ],
  components: [
    enabled: true,
    required:
      ~w(BB.Ufactory BB.Ufactory.Controller BB.Ufactory.Robots.XArm6 BB.Ufactory.Simulator)
  ],
  obligations: [
    enabled: true,
    required: ~w(arm_session feedback motion)
  ],
  # Keep the loopback integration suites in the gate even if someone
  # accidentally skips a test or removes a file.
  plugins: [
    {Plumbline.Plugins.TestSuite,
     minimum: %{
       "test/bb/ufactory/arm_session_test.exs" => 6,
       "test/bb/ufactory/estimator_integration_test.exs" => 5,
       "test/bb/ufactory/feedback_test.exs" => 7,
       "test/bb/ufactory/options_test.exs" => 4,
       "test/bb/ufactory/safety_test.exs" => 12
     }}
  ],
  examples: true,
  usage_rules: true,
  performance: true
]
