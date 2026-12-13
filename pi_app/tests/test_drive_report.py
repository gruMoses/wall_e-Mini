"""Post-drive report: streaming analyzer, findings, path safety, cache, web
routes and CLI (pi_app/diagnostics/drive_report.py, pi_app/web/drive_reports_ui.py,
tools/drive_report.py)."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

from pi_app.diagnostics import drive_report as dr
from pi_app.web import drive_reports_ui as ui

REPO = Path(__file__).resolve().parents[2]
LAT0, LON0 = 30.29084233, -95.29432833


# ---------------------------------------------------------------------------
# Synthetic log builder (keys as the real 2026-12-12 logs write them)
# ---------------------------------------------------------------------------

def _tick(ts, *, armed=True, events=None, fix=4, lat=LAT0, lon=LON0, utc=None, speed=0.0,
          sog=0.0, diff_age=1.0, ha=None, obstacle=None, detections=None, vision_stale=False,
          pack_low=False, emergency=False, bms=None, gate_pass=None, mode="MANUAL"):
    d = {
        "ts": ts, "ts_iso": f"2026-12-12 15:00:{ts % 60:06.3f}", "src": "RC", "mode": mode,
        "vision_stale": vision_stale, "vesc_pack_low_latched": pack_low,
        "events": events or [],
        "safety": {"armed": armed, "emergency": emergency},
        "gps": {"fix": fix, "lat": lat, "lon": lon, "utc": utc or f"T{ts:.1f}", "sats": 30,
                "hdop": 0.5, "diff_age_s": diff_age, "sog_mps": sog,
                "gsv": {"age_s": 1.0, "in_view": 29, "bands": {"GPS L1": [10, 40.0, 45], "GPS L5": [4, 42.0, 46]}}},
        "heading_align": ha or {"locked": False, "lock_source": None, "offset_deg": 0.0,
                                "relock_count": 0.0, "cog_verify_error_deg": None},
        "vesc": {"speed_mps": speed, "l_bus_v": 54.0, "r_bus_v": 55.0, "l_temp_c": 35.0,
                 "r_temp_c": 34.0, "l_motor_a": 2.0, "r_motor_a": 3.0, "left_rpm": 1000,
                 "right_rpm": -1200, "gate_trips": 0, "rpm_plausible": True},
        "bms": bms or {"connected": True, "age_s": 0.5, "voltage_v": 54.0, "soc_pct": 98.0,
                       "cell_delta_mv": 10, "temp_max_c": 24},
        "obstacle": obstacle or {"distance_m": 2.0, "throttle_scale": 1.0,
                                 "person_stop_hold": {"active": False}},
        "detections": detections or [],
        "animals": [],
    }
    if gate_pass is not None:
        d["gate_pass"] = gate_pass
    return d


def _write(path: Path, records, trailing: str = "") -> Path:
    with open(path, "w") as fh:
        fh.write(json.dumps({"type": "session_header", "schema": 1, "ts": 0.0, "git_sha": "abc1234",
                             "git_dirty": False}) + "\n")
        for r in records:
            fh.write((r if isinstance(r, str) else json.dumps(r)) + "\n")
        fh.write(trailing)
    return path


# ---------------------------------------------------------------------------
# Parser
# ---------------------------------------------------------------------------

def test_streaming_parser_all_sections(tmp_path):
    recs = []
    t = 100.0
    # 20 armed ticks moving at 1 m/s (2 m), an RC_STALE, an emergency, a close person
    for i in range(20):
        recs.append(_tick(t, speed=1.0, sog=1.0, lat=LAT0 + i * 1e-6,
                          events=["ARMED"] if i == 0 else None))
        t += 0.1
    recs.append(_tick(t, events=["RC_STALE"], vision_stale=True)); t += 0.1
    recs.append(_tick(t, emergency=True, events=["EMERGENCY_TRIGGERED"],
                      detections=[{"z_m": 0.6, "conf": 0.8}],
                      obstacle={"distance_m": 0.6, "throttle_scale": 0.0,
                                "person_stop_hold": {"active": True}})); t += 0.1
    recs.append(_tick(t, pack_low=True, bms={"connected": True, "age_s": 0.4, "voltage_v": 50.0,
                                             "soc_pct": 40.0, "cell_delta_mv": 72, "temp_max_c": 31}))
    t += 0.1
    recs.append({"type": "slow", "oak_camera_health": {"reconnect_count": 1, "imu_stall_restarts": 0,
                                                       "depth_stall_restarts": 0, "chip_temp_c": 70.0}})
    recs.append({"type": "slow", "oak_camera_health": {"reconnect_count": 3, "imu_stall_restarts": 1,
                                                       "depth_stall_restarts": 0, "chip_temp_c": 77.5}})
    recs.append({"type": "event", "event": "rc_no_signal", "channel": 3, "ts": t})
    recs.append({"type": "event", "event": "torque_guard_shadow", "kind": "stall", "ts": t})
    recs.append({"type": "event", "event": "gate_pass", "from": "IDLE", "to": "WATCHING_CLOSED",
                 "exit_reason": None, "analysis": None, "ts": t})
    recs.append({"type": "event", "event": "gate_pass", "from": "CONFIRM_OPEN", "to": "ALIGNING",
                 "exit_reason": None, "analysis": {"clear_width_m": 1.6}, "ts": t})
    recs.append({"type": "event", "event": "gate_pass", "from": "COMMITTING", "to": "ABORTED",
                 "exit_reason": "person", "analysis": {"clear_width_m": 1.3}, "ts": t})
    recs.append(_tick(t, gate_pass={"state": "ALIGNING", "clear_width_m": 1.45, "exit_reason": None}))
    p = _write(tmp_path / "arm_20261212_150000.log", recs, trailing='{"ts": 1, "truncated')

    r = dr.analyze_drive_log(p)
    json.dumps(r)   # serializable
    m = r["meta"]
    assert m["log_type"] == "arm" and m["git_sha"] == "abc1234"
    assert m["total_ticks"] == 24 and m["parse_errors"] == 1
    assert m["modes_pct"] == {"MANUAL": 100.0}
    assert m["est_distance_m"] == pytest.approx(1.9, abs=0.05)   # 19 intervals x 0.1 s x 1 m/s
    sp = r["safety_perception"]
    assert sp["emergency_ticks"] == 1 and sp["rc_stale_ticks"] == 1 and sp["rc_no_signal_events"] == 1
    assert sp["person_stop_ticks"] == 1 and sp["person_stop_hold_events"] == 1
    assert sp["obstacle_stop_ticks"] == 1 and sp["min_obstacle_distance_m"] == 0.6
    assert sp["vision_stale_ticks"] == 1
    assert sp["oak_reconnects"] == 2 and sp["imu_stall_restarts"] == 1 and sp["max_oak_temp_c"] == 77.5
    pw = r["power_drivetrain"]
    assert pw["pack_low_latched_ticks"] == 1 and pw["max_abs_erpm"] == 1200
    assert pw["bms"]["voltage_min"] == 50.0 and pw["bms"]["cell_delta_max_mv"] == 72
    assert pw["bms"]["soc_min_pct"] == 40.0
    assert pw["torque_guard"]["events"] == 1 and pw["torque_guard"]["types"] == {"stall": 1}
    assert pw["torque_guard"]["ticks"] == 0 and pw["torque_guard"]["peak_a"] is None
    gp = r["gate_pass"]
    assert gp["seen"] and gp["watches"] == 1 and gp["attempts"] == 1 and gp["aborts"] == 1
    assert gp["exit_reasons"] == {"person": 1}
    assert gp["clear_width_m"] == {"min": 1.3, "max": 1.6}
    assert r["rtk_gps"]["gsv_bands"]["GPS L1"]["cn0_mean"] == 40.0
    sev = [f["severity"] for f in r["findings"]]
    assert sev == sorted(sev, key=["ALERT", "WARN", "OK"].index)
    areas = {(f["severity"], f["area"]) for f in r["findings"]}
    assert ("ALERT", "safety") in areas and ("ALERT", "power") in areas
    assert ("WARN", "drivetrain") in areas and ("WARN", "vision") in areas and ("WARN", "power") in areas
    md = dr.render_markdown(r)
    assert "arm_20261212_150000.log" in md and "ALERT" in md and "Gate pass" in md


def test_empty_and_garbage_files(tmp_path):
    p = tmp_path / "run_20261212_000000.log"
    p.write_text("")
    r = dr.analyze_drive_log(p)
    assert r["meta"]["total_ticks"] == 0 and r["meta"]["duration_s"] == 0.0
    dr.render_markdown(r)
    p.write_text("not json\n[1, 2]\n{\"ts\": \n")
    r = dr.analyze_drive_log(p)
    assert r["meta"]["parse_errors"] == 3 and r["meta"]["total_ticks"] == 0


def test_older_log_without_blocks(tmp_path):
    p = _write(tmp_path / "run_20261001_101010.log",
               [{"ts": 1.0, "ts_iso": "x", "mode": "MANUAL"}, {"ts": 1.1, "ts_iso": "y", "mode": "IDLE"}])
    r = dr.analyze_drive_log(p)
    assert r["meta"]["total_ticks"] == 2
    assert r["power_drivetrain"]["torque_guard"]["events"] == 0
    assert r["gate_pass"]["seen"] is False


def test_diff_age_spikes(tmp_path):
    ages = [1, 2, 6, 7, 8, 1, 1, 9, 2]
    recs = [_tick(100 + i * 0.1, diff_age=a) for i, a in enumerate(ages)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000001.log", recs))
    g = r["rtk_gps"]
    assert g["diff_spike_count"] == 2
    assert g["diff_spike_s"] == pytest.approx(0.4, abs=0.01)
    assert g["diff_age_s"]["max"] == 9
    assert any(f["severity"] == "WARN" and "LoRa" in f["message"] for f in r["findings"])


def test_fixed_pct_warn_only_when_armed(tmp_path):
    recs = [_tick(100 + i * 0.1, fix=5 if i % 2 else 4) for i in range(10)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000002.log", recs))
    assert r["rtk_gps"]["fixed_pct_armed"] == 50.0
    assert any("RTK Fixed only" in f["message"] for f in r["findings"])
    recs = [_tick(100 + i * 0.1, fix=5, armed=False) for i in range(10)]
    r = dr.analyze_drive_log(_write(tmp_path / "run_20261212_000002.log", recs))
    assert not any("RTK Fixed only" in f["message"] for f in r["findings"])


def test_diff_age_gap_ends_spike(tmp_path):
    # Two spikes split by a tick with no diff_age reading are two spikes.
    ages = [1, 6, 7, None, 8, 9, 1]
    recs = [_tick(100 + i * 0.1, diff_age=a) for i, a in enumerate(ages)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000011.log", recs))
    assert r["rtk_gps"]["diff_spike_count"] == 2


def _tg(n_events, stall=0, bump=0, drag=0, *, peak=0.0, load=None, events=None):
    """The exact dict TorqueGuard.get_tick_telem() writes (Project 2)."""
    d = {"log_only": True, "last": "STALL_SNAG" if stall else None, "last_wheel": "left" if stall else None,
         "counts": {"STALL_SNAG": stall, "IMPACT_BUMP": bump, "ASYMMETRIC_DRAG": drag},
         "n_events": n_events, "mean_a": 4.2, "peak_a": peak, "load_index": load, "pitch_deg": 1.5}
    if events is not None:
        d["events"] = events
    return d


def test_torque_guard_tick_counters(tmp_path):
    seq = [
        _tg(0, load=0.10, peak=5.0),
        _tg(0, load=0.12, peak=5.0),
        _tg(1, stall=1, load=0.30, peak=18.5),     # +1 stall
        _tg(1, stall=1, load=0.30, peak=18.5),     # repeated: no new event
        _tg(2, stall=1, bump=1, peak=22.0),        # +1 bump
        _tg(0, load=0.05, peak=0.0),               # service restart: counters back to 0
        _tg(1, drag=1, load=0.08, peak=9.0, events=3),   # +1 drag; an int "events" is ignored
    ]
    recs = []
    for i, tg in enumerate(seq):
        t = _tick(100 + i * 0.1)
        t["torque_guard"] = tg
        recs.append(t)
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000012.log", recs))
    tg = r["power_drivetrain"]["torque_guard"]
    assert tg["events"] == 3
    assert tg["types"] == {"STALL_SNAG": 1, "IMPACT_BUMP": 1, "ASYMMETRIC_DRAG": 1}
    assert tg["ticks"] == 7 and tg["log_only"] is True
    assert tg["peak_a"] == 22.0 and tg["load_index_max"] == 0.3 and tg["load_index_last"] == 0.08
    assert any(f["area"] == "drivetrain" and "Torque guard" in f["message"] for f in r["findings"])
    assert "STALL_SNAG×1" in dr.render_markdown(r)


def test_torque_guard_event_records_not_double_counted(tmp_path):
    # The same stall as an event record and on the tick counters counts once.
    t0, t1 = _tick(100.0), _tick(100.1)
    t0["torque_guard"] = _tg(0)
    t1["torque_guard"] = _tg(1, stall=1, events=[{"type": "STALL_SNAG", "wheel": "left"}])
    recs = [t0, {"type": "event", "event": "torque_guard_shadow", "kind": "STALL_SNAG", "ts": 100.1}, t1]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000013.log", recs))
    assert r["power_drivetrain"]["torque_guard"]["events"] == 1
    assert r["power_drivetrain"]["torque_guard"]["types"] == {"STALL_SNAG": 1}


def test_torque_guard_quiet_is_clean(tmp_path):
    recs = []
    for i in range(5):
        t = _tick(100 + i * 0.1)
        t["torque_guard"] = _tg(0, load=0.1, peak=4.0)
        recs.append(t)
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000014.log", recs))
    assert r["power_drivetrain"]["torque_guard"]["events"] == 0
    assert any(f["severity"] == "OK" and f["area"] == "power" for f in r["findings"])


def test_zero_readings_kept(tmp_path):
    t = _tick(100.0)
    t["vesc"].update({"l_bus_v": 0.0, "l_temp_c": 0.0, "r_temp_c": 0.0})
    t["bms"]["voltage_v"] = 0.0
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000015.log", [t]))
    pw = r["power_drivetrain"]
    assert pw["bus_v"]["left_min"] == 0.0
    assert pw["fet_temp_max_c"] == {"left": 0.0, "right": 0.0}
    assert pw["bms"]["voltage_min"] == 0.0


def test_overlong_line_and_key_cap(tmp_path):
    big = '{"ts": 1, "junk": "' + "x" * (dr.MAX_LINE_BYTES + 10) + '"}'
    recs = [big] + [_tick(100 + i * 0.1, mode=f"M{i}", events=[f"E{i}"]) for i in range(100)]
    r = dr.analyze_drive_log(_write(tmp_path / "run_20261212_000016.log", recs))
    m = r["meta"]
    assert m["parse_errors"] == 1 and m["total_ticks"] == 100
    assert len(m["modes_pct"]) == dr.MAX_KEYS + 1 and dr.OVERFLOW_KEY in m["modes_pct"]
    assert len(m["events"]) == dr.MAX_KEYS + 1 and m["events"][dr.OVERFLOW_KEY] == 100 - dr.MAX_KEYS


def test_stride_keeps_event_ticks(tmp_path):
    recs = [_tick(100 + i * 0.1) for i in range(100)]
    recs[57] = _tick(105.7, events=["RC_STALE"])
    r = dr.analyze_drive_log(_write(tmp_path / "run_20261212_000003.log", recs), stride=10)
    assert r["meta"]["stride"] == 10
    assert r["meta"]["total_ticks"] < 20
    assert r["safety_perception"]["rc_stale_ticks"] == 1


# ---------------------------------------------------------------------------
# Stationary RTK CEP
# ---------------------------------------------------------------------------

def _offset(lat0, lon0, east_m, north_m):
    dlat = math.degrees(north_m / dr._EARTH_R_M)
    dlon = math.degrees(east_m / (dr._EARTH_R_M * math.cos(math.radians(lat0))))
    return lat0 + dlat, lon0 + dlon


def test_stationary_errors_math():
    # The centre five times, then 1..4 cm east: nine points, the median is the centre.
    pts = [_offset(LAT0, LON0, 0.0, 0.0)] * 5 + [_offset(LAT0, LON0, c / 100.0, 0.0) for c in (1, 2, 3, 4)]
    errs = sorted(dr.stationary_errors_cm(pts))
    assert errs[:5] == pytest.approx([0] * 5, abs=1e-6)
    assert errs[5:] == pytest.approx([1, 2, 3, 4], abs=0.01)


def test_stationary_cep_in_report(tmp_path):
    # Ring of radius 2 cm, 8 points, plus 2 centre points; then a move that ends the segment.
    pts = [(0.0, 0.0), (0.0, 0.0)] + [(0.02 * math.cos(k * math.pi / 4), 0.02 * math.sin(k * math.pi / 4))
                                      for k in range(8)]
    recs = []
    t = 100.0
    for e, n in pts:
        lat, lon = _offset(LAT0, LON0, e, n)
        recs.append(_tick(t, lat=lat, lon=lon, speed=0.0)); t += 1.0
    lat, lon = _offset(LAT0, LON0, 5.0, 0.0)
    recs.append(_tick(t, lat=lat, lon=lon, speed=1.0, sog=1.0))
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000004.log", recs))
    sf = r["rtk_gps"]["stationary_fixed"]
    assert sf["samples"] == 10 and sf["segments"] == 1
    # The median point is the centre (to < 1 mm); 8 of 10 errors are 2 cm.
    assert sf["max_cm"] == pytest.approx(2.0, abs=0.1)
    assert sf["cep95_cm"] == pytest.approx(2.0, abs=0.1)
    assert sf["cep50_cm"] == pytest.approx(2.0, abs=0.1)


def test_driving_with_zero_sog_not_stationary(tmp_path):
    # Wheels at 1 m/s while the receiver reports SOG 0.0: moving, not CEP.
    recs = [_tick(100 + i, speed=1.0, sog=0.0, lat=LAT0 + i * 1e-5) for i in range(10)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000017.log", recs))
    assert r["rtk_gps"]["stationary_fixed"]["samples"] == 0
    assert r["meta"]["gps_fixed_path_m"] > 5.0
    # Only one speed known: it decides alone.
    recs = [_tick(100 + i, speed=None, sog=0.0) for i in range(6)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000018.log", recs))
    assert r["rtk_gps"]["stationary_fixed"]["samples"] == 6


def test_float_samples_not_in_cep(tmp_path):
    recs = [_tick(100 + i, fix=5, lat=LAT0 + i * 1e-5) for i in range(10)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000005.log", recs))
    assert r["rtk_gps"]["stationary_fixed"]["samples"] == 0


# ---------------------------------------------------------------------------
# Heading alignment alerts
# ---------------------------------------------------------------------------

def _ha(locked, src, off, verify=None, relock=0.0):
    return {"locked": locked, "lock_source": src, "offset_deg": off, "relock_count": relock,
            "cog_verify_error_deg": verify}


def test_displacement_lock_alert(tmp_path):
    recs = [_tick(100.0, ha=_ha(False, None, 0.0))] + [
        _tick(100.1 + i * 0.1, ha=_ha(True, "displacement", -102.3)) for i in range(5)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_153905.log", recs))
    h = r["heading_align"]
    assert h["displacement_lock_used"] and h["ever_locked"]
    assert h["offset_deg"]["last"] == -102.3
    assert r["findings"][0]["severity"] == "ALERT" and r["findings"][0]["area"] == "heading"
    assert "displacement" in r["findings"][0]["message"]


def test_cog_verify_error_alert(tmp_path):
    recs = [_tick(100 + i * 0.1, ha=_ha(True, "cog-relock", -159.5, verify=0.2, relock=1.0)) for i in range(5)]
    recs.append(_tick(101.0, ha=_ha(True, "cog-relock", -159.5, verify=-57.3, relock=1.0)))
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_154435.log", recs))
    h = r["heading_align"]
    assert not h["displacement_lock_used"] and h["large_verify_error"]
    assert h["cog_verify_error_deg"]["max"] == 57.3 and h["relock_count"] == 1
    assert any(f["severity"] == "ALERT" and "57.3" in f["message"] for f in r["findings"])


def test_clean_cog_lock_is_ok(tmp_path):
    recs = [_tick(100 + i * 0.1, ha=_ha(True, "cog", 12.0, verify=3.0)) for i in range(5)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000006.log", recs))
    assert not any(f["severity"] == "ALERT" for f in r["findings"])
    assert any(f["severity"] == "OK" and f["area"] == "heading" for f in r["findings"])


def test_unlocked_verify_error_ignored(tmp_path):
    recs = [_tick(100 + i * 0.1, ha=_ha(False, None, 0.0, verify=57.3)) for i in range(5)]
    r = dr.analyze_drive_log(_write(tmp_path / "arm_20261212_000007.log", recs))
    assert not r["heading_align"]["large_verify_error"]


# ---------------------------------------------------------------------------
# Listing and path safety
# ---------------------------------------------------------------------------

@pytest.fixture
def logs_dir(tmp_path):
    d = tmp_path / "logs"
    d.mkdir()
    _write(d / "arm_20261212_153905.log", [_tick(100.0, ha=_ha(True, "displacement", -102.3))])
    _write(d / "run_20261212_182017.log", [_tick(200.0, armed=False)])
    (d / "run_20261212_120000.log.bak").write_text("x")
    (d / "gsv_20261212.jsonl").write_text("{}\n")
    outside = tmp_path / "secret_dir"
    outside.mkdir()
    _write(outside / "arm_20261212_000000.log", [_tick(1.0)])
    os.symlink(outside / "arm_20261212_000000.log", d / "arm_20261212_000000.log")
    return d


def test_list_drive_logs(logs_dir):
    logs = dr.list_drive_logs(logs_dir)
    assert [e["name"] for e in logs] == ["run_20261212_182017.log", "arm_20261212_153905.log"]
    assert logs[0]["log_type"] == "run" and logs[0]["size_bytes"] > 0
    assert len(dr.list_drive_logs(logs_dir, limit=1)) == 1
    assert dr.list_drive_logs(logs_dir / "missing") == []


@pytest.mark.parametrize("name,status", [
    ("../arm_20261212_153905.log", 400),
    ("foo/bar.log", 400),
    ("..", 400),
    ("run_20261212_120000.log.bak", 400),
    ("arm_2026121_153905.log", 400),
    ("arm_20261212_153905.log\x00", 400),
    ("gsv_20261212.jsonl", 400),
    ("arm_20261212_000000.log", 404),     # symlink escaping logs_dir
    ("arm_20261212_999999.log", 404),     # missing
])
def test_resolve_rejects(logs_dir, name, status):
    assert ui.resolve_log_path(logs_dir, name) == (None, status)


def test_resolve_accepts(logs_dir):
    real, status = ui.resolve_log_path(logs_dir, "arm_20261212_153905.log")
    assert status == 200 and real == os.path.realpath(logs_dir / "arm_20261212_153905.log")


# ---------------------------------------------------------------------------
# LRU cache
# ---------------------------------------------------------------------------

def test_cache_hit_and_invalidation(logs_dir):
    calls = []

    def analyze(p):
        calls.append(p)
        return dr.analyze_drive_log(p)

    cache = ui.ReportCache(analyze, maxsize=8)
    real = os.path.realpath(logs_dir / "arm_20261212_153905.log")
    r1 = cache.get(real)
    r1["meta"]["total_ticks"] = -1      # a caller mutating its copy must not touch the cache
    r2 = cache.get(real)
    assert r1 is not r2 and r2["meta"]["total_ticks"] == 1
    assert len(calls) == 1 and cache.hits == 1
    with open(real, "a") as fh:    # the live log grows
        fh.write(json.dumps(_tick(101.0)) + "\n")
    r3 = cache.get(real)
    assert len(calls) == 2 and r3["meta"]["total_ticks"] == 2 and len(cache) == 1
    st = os.stat(real)
    os.utime(real, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))   # same size, new mtime
    cache.get(real)
    assert len(calls) == 3 and len(cache) == 1


def test_cache_bounded(tmp_path):
    cache = ui.ReportCache(lambda p: {"p": p}, maxsize=8)
    for i in range(12):
        f = tmp_path / f"run_20261212_00000{i:02d}.log"
        f.write_text("")
        cache.get(str(f))
    assert len(cache) == 8


# ---------------------------------------------------------------------------
# Flask routes
# ---------------------------------------------------------------------------

@pytest.fixture
def client(logs_dir):
    flask = pytest.importorskip("flask")
    app = flask.Flask(__name__)
    cache = ui.register_drive_report_routes(app, logs_dir=logs_dir)
    c = app.test_client()
    c.cache = cache
    return c


def test_reports_page(client):
    r = client.get("/reports", environ_base={"REMOTE_ADDR": "192.168.84.10"})
    assert r.status_code == 200 and b"Drive reports" in r.data


def test_api_reports_list(client):
    r = client.get("/api/reports", environ_base={"REMOTE_ADDR": "127.0.0.1"})
    assert r.status_code == 200
    names = [e["name"] for e in r.get_json()["logs"]]
    assert names == ["run_20261212_182017.log", "arm_20261212_153905.log"]


def test_api_report_and_cache(client):
    r = client.get("/api/reports/arm_20261212_153905.log", environ_base={"REMOTE_ADDR": "100.64.1.2"})
    assert r.status_code == 200
    body = r.get_json()
    assert body["heading_align"]["displacement_lock_used"] is True
    client.get("/api/reports/arm_20261212_153905.log", environ_base={"REMOTE_ADDR": "100.64.1.2"})
    assert client.cache.hits == 1 and client.cache.misses == 1


@pytest.mark.parametrize("path,status", [
    ("/api/reports/run_20261212_120000.log.bak", 400),
    ("/api/reports/..%2Farm_20261212_153905.log", 400),
    ("/api/reports/arm_20261212_000000.log", 404),
    ("/api/reports/arm_20261212_999999.log", 404),
])
def test_api_report_rejects(client, path, status):
    r = client.get(path, environ_base={"REMOTE_ADDR": "127.0.0.1"})
    assert r.status_code in (status, 404)   # Flask itself may 404 an encoded slash
    assert r.status_code != 200


def test_routes_are_get_only_and_local_only(client):
    assert client.post("/api/reports").status_code == 405
    assert client.post("/api/reports/arm_20261212_153905.log").status_code == 405
    r = client.get("/api/reports", environ_base={"REMOTE_ADDR": "8.8.8.8"})
    assert r.status_code == 403


def test_oak_viewer_registers_reports():
    pytest.importorskip("flask")
    from config import OakWebViewerConfig
    from pi_app.web.oak_viewer import create_app
    app = create_app(None, OakWebViewerConfig())
    rules = {r.rule for r in app.url_map.iter_rules()}
    assert {"/reports", "/api/reports", "/api/reports/<log_name>"} <= rules
    page = app.test_client().get("/", environ_base={"REMOTE_ADDR": "127.0.0.1"})
    assert b'href="/reports"' in page.data


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def test_cli_smoke(logs_dir, tmp_path):
    out = tmp_path / "rep.md"
    res = subprocess.run([sys.executable, str(REPO / "tools" / "drive_report.py"),
                          "--latest", "2", "--logs-dir", str(logs_dir), "--out", str(out)],
                         capture_output=True, text=True, cwd=REPO)
    assert res.returncode == 0, res.stderr
    text = out.read_text()
    assert "arm_20261212_153905.log" in text and "run_20261212_182017.log" in text and "ALERT" in text
    res = subprocess.run([sys.executable, str(REPO / "tools" / "drive_report.py"),
                          str(logs_dir / "arm_20261212_153905.log"), "--format", "json"],
                         capture_output=True, text=True, cwd=REPO)
    assert res.returncode == 0
    assert json.loads(res.stdout)["heading_align"]["displacement_lock_used"] is True
    res = subprocess.run([sys.executable, str(REPO / "tools" / "drive_report.py"),
                          "--logs-dir", str(tmp_path / "none"), "--latest"],
                         capture_output=True, text=True, cwd=REPO)
    assert res.returncode == 2
