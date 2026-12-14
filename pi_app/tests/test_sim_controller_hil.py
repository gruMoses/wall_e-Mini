"""End-to-end Controller.process() HIL scenarios.

Each test runs one scenario from tools/sim_controller_hil.py. The suite
command is the same scenarios; these tests do not shell out to it.
"""

from __future__ import annotations

import pytest

from tools.sim_controller_hil import default_scenarios, run_scenario


def test_suite_covers_the_production_loop():
    names = default_scenarios()
    assert len(names) >= 10
    for required in (
        "wifi_lossy_pixel",
        "charger_plug_pauses_route",
        "rc_link_stale_aborts_route",
        "pack_low_voltage_cutoff",
        "person_stop_hold_route",
        "route_yard_gate_pasture",
        "phone_estop_aborts_route",
        "gate_stick_nudge_slew",
        "closed_pipe_rgb_veto",
        "open_pipe_commit",
        "garage_to_barn_eight_legs",
        "charger_lead_unconfirmed_refuses_exit",
        "bridge_stop_hole_cuts_motors",
    ):
        assert required in names


@pytest.mark.parametrize("name", default_scenarios())
def test_hil_scenario(name):
    result = run_scenario(name)
    assert result.passed, result.detail
