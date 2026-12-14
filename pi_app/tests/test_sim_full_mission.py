"""Closed-loop garage-to-barn mission (tools/sim_full_mission.py).

One suite run. The scorecard is the same table ``--suite`` prints.
"""

from __future__ import annotations

from tools.sim_full_mission import format_scorecard, run_suite


def test_full_mission_suite():
    results = run_suite()
    by_name = {r.name: r for r in results}
    assert len(results) >= 14
    failed = [f"{r.name}: {r.note}" for r in results if not r.passed]
    assert not failed, "\n".join(failed)

    nominal = by_name["full_nominal_garage_to_barn"]
    assert nominal.legs_completed == 8
    assert nominal.manual_hops == 0
    assert "0 MANUAL hops" in nominal.note

    closed = by_name["closed_red_gate_then_16ft_clear"]
    assert closed.legs_completed == 8
    assert "rollout" in closed.note

    for name in (
        "charger_lead_blocks_exit",
        "garage_door_too_narrow",
        "rtk_dropout_yard_needs_resume",
        "person_stop_hold_needs_resume",
        "missing_plank_stops_before_wheels",
        "bridge_edge_drift_stops",
        "overhead_branch_aborts",
        "disarm_mid_mission_refuses_resume",
    ):
        assert by_name[name].passed, by_name[name].note
        assert by_name[name].manual_hops == 0

    animal = by_name["moving_animal_crossing"]
    assert animal.manual_hops == 0
    assert "1.2" in animal.note
    assert "PersonStopHold" in animal.note
    assert "clear" in animal.note

    slip = by_name["wet_clay_wheel_slip"]
    assert slip.legs_completed == 8
    assert slip.manual_hops == 0
    assert "posts clear" in slip.note
    assert "IMU corrections" in slip.note

    pasture = by_name["rtk_dropout_mid_pasture"]
    assert "RTK_FIXED" in pasture.note
    assert "FLOAT" in pasture.note
    assert "NO_FIX" in pasture.note
    assert "fail-closed" in pasture.note
    assert pasture.manual_hops == 0

    sag = by_name["battery_sag_mid_mission"]
    assert "44.0" in sag.note
    assert "halted immediately" in sag.note
    assert sag.manual_hops == 0

    text = format_scorecard(results)
    assert text.count("PASS") >= 10
    assert f"{len(results)}/{len(results)} passed" in text
