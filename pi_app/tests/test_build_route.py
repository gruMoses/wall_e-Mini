"""Tests for tools/build_route.py (Replay Route Phase 1 teach-drive compiler)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from pi_app.control.route_schema import (
    BRIDGE_CROSS,
    DRIVE_RTK,
    ENTER_INDOOR,
    EXIT_INDOOR,
    GATE_PASS,
    parse_route_v2,
)
from pi_app.control.waypoint_nav import load_waypoints
from tools import build_route as br

LAT0 = 30.200000
LON0 = -95.400000


def _offset_latlon(east_m: float, north_m: float) -> tuple[float, float]:
    dlat = math.degrees(north_m / br.EARTH_RADIUS_M)
    dlon = math.degrees(east_m / (br.EARTH_RADIUS_M * math.cos(math.radians(LAT0))))
    return LAT0 + dlat, LON0 + dlon


def test_douglas_peucker_straight_line_and_right_angle_corner():
    # 10 m straight line with 50 points collapses to exactly 2 endpoints.
    straight = [_offset_latlon(i * 0.2, 0.0) for i in range(51)]
    simp_straight = br.simplify_track_m(straight, epsilon_m=0.15)
    assert len(simp_straight) == 2
    assert simp_straight[0] == straight[0] and simp_straight[-1] == straight[-1]

    # L-shaped 90-degree corner: (0,0) -> (5,0) -> (5,5) collapses to 3 points preserving the corner.
    leg1 = [_offset_latlon(i * 0.25, 0.0) for i in range(21)]
    leg2 = [_offset_latlon(5.0, i * 0.25) for i in range(1, 21)]
    corner = leg1 + leg2
    simp_corner = br.simplify_track_m(corner, epsilon_m=0.15)
    assert len(simp_corner) == 3
    corner_pt = _offset_latlon(5.0, 0.0)
    assert br.haversine_m(simp_corner[1][0], simp_corner[1][1], corner_pt[0], corner_pt[1]) < 0.05


def test_full_garage_to_barn_teach_log_compiles_valid_route_v2(tmp_path):
    lines = []
    t = 0.0

    def add_pt(e, n, fix=4, hdg=90.0):
        nonlocal t
        lat, lon = _offset_latlon(e, n)
        lines.append(json.dumps({"ts": round(t, 2), "lat": lat, "lon": lon, "fix": fix, "heading_deg": hdg}))
        t += 1.0

    def add_mk(marker, **kw):
        lines.append(json.dumps({"ts": round(t - 0.5, 2), "marker": marker, **kw}))

    # Garage exit (START -> DOOR_CLEAR)
    add_pt(0.0, 0.0, fix=1, hdg=90.0)
    add_mk("START", label="garage")
    add_pt(2.0, 0.0, fix=1, hdg=90.0)
    add_mk("DOOR_CLEAR", label="garage_door")

    # Yard drive to red gate (RTK Fixed)
    for e in (3.0, 5.0, 7.0, 9.0):
        add_pt(e, 0.0, fix=4, hdg=88.5)
    add_mk("GATE_STAGE", gate_kind="farm", start_mode="watch", label="red_gate")
    add_pt(11.0, 0.0, fix=4, hdg=88.5)
    add_pt(13.0, 0.0, fix=4, hdg=88.5)
    add_mk("GATE_CLEAR", label="red_gate")

    # Drive to bridge
    for e in (15.0, 17.0, 19.0):
        add_pt(e, 0.0, fix=4, hdg=90.0)
    add_mk("BRIDGE_START", label="creek_bridge")
    for e in (20.0, 22.0, 24.0):
        add_pt(e, 0.0, fix=4, hdg=90.0)
    add_mk("BRIDGE_END", label="creek_bridge")

    # Drive to wire gate (defaults to start_mode="operator")
    for e in (26.0, 28.0, 30.0):
        add_pt(e, 0.0, fix=4, hdg=180.0)
    add_mk("GATE_STAGE", gate_kind="wire", label="wire_gate")
    add_pt(30.0, -3.0, fix=4, hdg=180.0)
    add_mk("GATE_CLEAR", label="wire_gate")

    # Drive to barn stage -> ENTER_INDOOR
    for n in (-5.0, -7.0, -9.0):
        add_pt(30.0, n, fix=4, hdg=180.0)
    add_mk("BARN_STAGE", label="barn")
    add_pt(30.0, -12.0, fix=1, hdg=180.0)
    add_mk("STOP", label="barn_park")

    teach_file = tmp_path / "garage_to_barn.jsonl"
    teach_file.write_text("\n".join(lines) + "\n", encoding="utf-8")
    out_file = tmp_path / "garage_to_barn.route.json"

    rc = br.main([str(teach_file), "-o", str(out_file), "--name", "garage_to_barn", "--summary"])
    assert rc == 0
    assert out_file.is_file()

    raw = json.loads(out_file.read_text(encoding="utf-8"))
    assert isinstance(raw, dict)
    route = parse_route_v2(raw)
    types = [s.type for s in route.segments]
    assert types == [
        EXIT_INDOOR,
        DRIVE_RTK,
        GATE_PASS,
        DRIVE_RTK,
        BRIDGE_CROSS,
        DRIVE_RTK,
        GATE_PASS,
        DRIVE_RTK,
        ENTER_INDOOR,
    ]
    # Preceding DRIVE_RTK inherits the gate's stage_heading_deg.
    assert route.segments[1].arrive_heading_deg == pytest.approx(88.5)
    assert route.segments[2].gate_kind == "farm" and route.segments[2].start_mode == "watch"
    assert route.segments[2].clear_lat is not None
    assert route.segments[5].arrive_heading_deg == pytest.approx(180.0)
    assert route.segments[6].gate_kind == "wire" and route.segments[6].start_mode == "operator"

    # Legacy waypoint loader MUST fail closed on route_v2 JSON object.
    with pytest.raises((TypeError, KeyError, ValueError)):
        load_waypoints(out_file)


def test_non_rtk_fixed_stretch_rejected_unless_allow_float(tmp_path):
    lines = []
    for i in range(10):
        lat, lon = _offset_latlon(i * 1.0, 0.0)
        fix = 5 if 3 <= i <= 6 else 4  # 4-sample RTK Float stretch
        lines.append(json.dumps({"ts": float(i), "lat": lat, "lon": lon, "fix": fix, "heading_deg": 90.0}))
    teach = tmp_path / "float_drive.jsonl"
    teach.write_text("\n".join(lines) + "\n", encoding="utf-8")
    out = tmp_path / "out.json"

    assert br.main([str(teach), "-o", str(out)]) == 1
    assert not out.exists()

    assert br.main([str(teach), "-o", str(out), "--allow-float"]) == 0
    assert out.is_file()
    route = parse_route_v2(json.loads(out.read_text(encoding="utf-8")))
    assert len(route.segments) == 1 and route.segments[0].type == DRIVE_RTK


def test_nested_arm_log_format_with_sidecar_markers(tmp_path):
    arm_lines = []
    for i in range(12):
        lat, lon = _offset_latlon(i * 1.0, 0.0)
        arm_lines.append(json.dumps({
            "timestamp": 100.0 + i,
            "gps": {"lat": lat, "lon": lon, "fix_quality": 4},
            "imu": {"heading_deg": 45.0},
            "vesc": {"actual_speed_mps": 0.5},
        }))
    marker_lines = [
        json.dumps({"ts": 106.0, "marker": "GATE_STAGE", "gate_kind": "man", "start_mode": "watch", "label": "man_gate"}),
        json.dumps({"ts": 109.0, "marker": "GATE_CLEAR", "label": "man_gate"}),
    ]
    arm_file = tmp_path / "arm_20261213.log"
    mk_file = tmp_path / "markers.jsonl"
    out_file = tmp_path / "route.json"
    arm_file.write_text("\n".join(arm_lines) + "\n", encoding="utf-8")
    mk_file.write_text("\n".join(marker_lines) + "\n", encoding="utf-8")

    assert br.main([str(arm_file), "--markers", str(mk_file), "-o", str(out_file)]) == 0
    route = parse_route_v2(json.loads(out_file.read_text(encoding="utf-8")))
    assert [s.type for s in route.segments] == [DRIVE_RTK, GATE_PASS, DRIVE_RTK]
    assert route.segments[0].arrive_heading_deg == pytest.approx(45.0)
    assert route.segments[1].gate_kind == "man"
