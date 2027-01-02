# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

[
  retry: false,
  tools: [
    # Plumbline runs these checks with strict settings and a fixed coverage
    # seed. Keep ex_check's forced compile and the randomized ExCoveralls run.
    {:unused_deps, false},
    {:formatter, false},
    {:credo, false},
    {:doctor, false},
    {:dialyzer, false},
    {:ex_unit, false},
    # Both coverage tools use the same output and ExUnit temp directories.
    {:plumbline, "mix plumbline.ci", deps: [:excoveralls]},
    {:ex_doc, "mix docs --warnings-as-errors"},
    # Fail on test-file warnings too. Plumbline measures native Mix coverage.
    {:excoveralls, "mix coveralls --warnings-as-errors"},
    {:sobelow, "mix sobelow --exit --skip"},
    # Architecture policy (.reach.exs) + strict cross-function smell checks.
    {:reach, "mix reach.check --arch --smells --strict"},
    {:reuse,
     command: ["docker", "run", "--rm", "-v", "#{File.cwd!()}:/data", "fsfe/reuse:6.3.0", "lint"]}
  ]
]
