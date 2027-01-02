# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

[
  %Plumbline.Standard.Requirement{
    id: "arm_session",
    boundary: "BB.Ufactory.Controller",
    must_not: "send an enable or a deferred accessory disable outside its authorized session",
    reason: "A delayed controller can resume after a disarm or restart.",
    cases: %{
      "revoked" => "Drop a queued activation after the safety epoch changes.",
      "blocked" => "Do not reactivate a session fenced by a controller restart.",
      "late_disable" => "Reject a queued disable when the arm has already re-armed."
    }
  },
  %Plumbline.Standard.Requirement{
    id: "feedback",
    boundary: "BB.Ufactory.Controller",
    must: "use current, complete feedback from the appropriate socket",
    cases: %{
      "retired" => "Discard report data and close notifications from a retired socket.",
      "wrench" => "Short reports refresh joint feedback without refreshing stale force data.",
      "hold" => "Only confirm a silent motor disable after all model joints report disabled."
    }
  },
  %Plumbline.Standard.Requirement{
    id: "motion",
    boundary: "BB.Ufactory.move_cartesian/4",
    must: "preserve command intent and report uncertain delivery without retrying",
    cases: %{
      "units" =>
        "Convert SI translation, speed and acceleration once and preserve angles and ID.",
      "overflow" => "Reject coordinates that overflow the wire format after unit conversion.",
      "timeout" => "Return CommandPending after exactly one synchronous delivery attempt."
    }
  }
]
