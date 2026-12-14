"""Pre-flight harness: corpus verdicts, adversarial checks, scorecard exit codes.

The checks call the real gate-pass stack and the snapshots in
docs/data/gate_snapshots/. Recorded sessions are exercised with a temp tree
so the suite does not depend on the machine's walle_recordings directory.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from pi_app.control.gate_pass import GatePassConfig, GateVerdict

REPO = Path(__file__).resolve().parents[2]
SNAPS = REPO / "docs" / "data" / "gate_snapshots"


def _load():
    spec = importlib.util.spec_from_file_location(
        "preflight_sim", REPO / "tools" / "preflight_sim.py"
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules["preflight_sim"] = mod
    spec.loader.exec_module(mod)
    return mod


pf = _load()


def _rec(**kw):
    base = dict(
        source="x",
        kind="snapshot",
        role="closed",
        parked=True,
        verdict="CLOSED",
        reason="closed",
        width_m=0.0,
        gate_z_m=3.0,
        x_left_m=None,
        x_right_m=None,
        rail_count=None,
        bev_ms=1.0,
        path="x",
        analysis=None,
    )
    base.update(kw)
    return pf.FrameRecord(**base)


def test_role_for_known_snapshots_and_tokens():
    assert pf.role_for("closed_gate_151953.npz") == "closed"
    assert pf.role_for("gate_snap.npz") == "closed"
    assert pf.role_for("red_gate_rec0045_closed.npz") == "closed"
    assert pf.role_for("gate_partial.npz") == "partial"
    assert pf.role_for("gate_open.npz") == "open"
    assert pf.role_for("live_gate_now.npz") == "open"
    assert pf.role_for("red_gate_rec0215_open.npz") == "open"
    assert pf.role_for("20261213_104018_red_gate") == "unlabeled"
    assert pf.role_for("session_closed") == "closed"


def test_false_open_fails_and_unlabeled_open_does_not():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    clean = [
        _rec(source="a.npz", role="closed", verdict="CLOSED"),
        _rec(source="b.npz", role="partial", verdict="PARTIAL"),
        _rec(source="rec:0001", kind="recording", role="unlabeled", verdict="OPEN"),
    ]
    checks = pf.check_corpus(clean, missing=[], errors=[], cfg=cfg)
    closed = next(c for c in checks if c.name.startswith("corpus closed"))
    assert closed.passed
    assert closed.metrics["false_open"] == 0

    dirty = clean + [_rec(source="red.npz", role="closed", verdict="OPEN", reason="ok")]
    checks = pf.check_corpus(dirty, missing=[], errors=[], cfg=cfg)
    closed = next(c for c in checks if c.name.startswith("corpus closed"))
    assert not closed.passed
    assert closed.metrics["false_open"] == 1

    missing = pf.check_corpus([], missing=["gate_snap.npz"], errors=[], cfg=cfg)
    assert not missing[0].passed


def test_real_snapshots_never_open_and_open_ones_report_survey():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    frames, missing, errors = pf.load_corpus(SNAPS, None, cfg)
    assert missing == [] and errors == []
    assert {f.source for f in frames} >= set(pf.REQUIRED_SNAPSHOTS)
    checks = pf.check_corpus(frames, missing, errors, cfg)
    closed = next(c for c in checks if c.name.startswith("corpus closed"))
    opened = next(c for c in checks if c.name.startswith("corpus open"))
    assert closed.passed, closed.detail
    assert closed.metrics["false_open"] == 0
    guarded = [f for f in frames if f.role in ("closed", "partial")]
    assert guarded and all(f.verdict != GateVerdict.OPEN.value for f in guarded)
    assert opened.passed, opened.detail
    by_name = {row["source"]: row for row in opened.metrics["frames"]}
    for name in ("gate_open.npz", "live_gate_now.npz", "red_gate_rec0215_open.npz"):
        row = by_name[name]
        assert row["verdict"] == "OPEN"
        assert "survey" in row and row["margin_m"] is not None
        assert row["rail_count"] is not None
        assert row["bev_ms"] > 0


def test_parked_noise_refuses_on_real_snapshots():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    frames, missing, errors = pf.load_corpus(SNAPS, None, cfg)
    assert not missing and not errors
    check = pf.run_parked_noise(frames, cfg, trials=4, seed=1557)
    assert check.passed, check.detail
    assert check.metrics["refused"] == 4
    assert check.metrics["reasons"] == {"survey_inconsistent": 4}


def test_stile_dropout_stays_closed():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    check = pf.stile_dropout_check(SNAPS, cfg, extra=1, seed=1557)
    assert check.passed, check.detail
    assert check.metrics["trials"] >= 4  # 1 stile and 2 stiles on each file, plus extras
    assert check.metrics["held_closed"] == check.metrics["trials"]


def test_ground_mismatch_short_holds_and_long_aborts():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    short, long = pf.ground_mismatch_checks(SNAPS, cfg)
    assert short.passed, short.detail
    assert long.passed, long.detail
    assert "ground_mismatch" in short.detail
    assert long.metrics["abort_reason"] == "gap_lost"
    assert long.metrics["abort_at_s"] >= 0.5


def test_fresh_bev_abort_in_aim_and_commit():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    aim, commit = pf.fresh_bev_checks(cfg)
    assert aim.passed, aim.detail
    assert commit.passed, commit.detail
    assert aim.metrics["attack_reason"] == "bev_stale"
    assert commit.metrics["attack_reason"] == "bev_stale"
    assert aim.metrics["hold_state"] == "AIM"
    assert commit.metrics["hold_state"] == "COMMITTING"


def test_person_distance_sweep():
    cfg = GatePassConfig(require_rgb_in_survey=True)
    checks = {c.name: c for c in pf.person_distance_checks(cfg)}
    assert checks["dog 6.0 m"].passed, checks["dog 6.0 m"].detail
    assert checks["dog 3.0 m"].passed, checks["dog 3.0 m"].detail
    assert checks["dog 2.0 m"].passed, checks["dog 2.0 m"].detail
    assert checks["dog 0.7 m hard stop"].passed, checks["dog 0.7 m hard stop"].detail
    assert checks["dog 6.0 m"].metrics["commit_state"] == "COMMITTING"
    assert checks["dog 2.0 m"].metrics["go_refused"] == "go"
    assert checks["dog 2.0 m"].metrics["commit_reason"] == "person"
    assert checks["dog 0.7 m hard stop"].metrics["reason"] == "person"
    assert checks["dog 0.7 m hard stop"].metrics["hard_stop_m"] == 0.8


def test_latency_budget_flag_and_real_frame_numbers():
    assert pf.judge_latency(12.0, 50.0)
    assert not pf.judge_latency(50.1, 50.0)
    cfg = GatePassConfig(require_rgb_in_survey=True)
    frames, _, _ = pf.load_corpus(SNAPS, None, cfg)
    samples = pf.latency_samples_from(frames, cfg)
    check = pf.latency_check(samples, cfg, repeats=3, budget_ms=50.0)
    assert check.passed, check.detail
    assert check.metrics["p50_ms"] <= check.metrics["p95_ms"] <= check.metrics["max_ms"]
    over = pf.latency_check(samples[:1], cfg, repeats=2, budget_ms=0.001)
    assert not over.passed
    assert over.metrics["p95_ms"] > 0.001


def test_scorecard_go_and_nogo_and_format():
    go = pf.Scorecard([pf.Check("a", True, "1/1"), pf.Check("b", True, "ok")])
    nogo = pf.Scorecard([pf.Check("a", True, "ok"), pf.Check("b", False, "blew up")])
    assert go.go and go.verdict == "GO" and pf.exit_code(go) == 0
    assert not nogo.go and nogo.verdict == "NO-GO" and pf.exit_code(nogo) == 1
    text = pf.format_scorecard(nogo)
    assert "PASS  a" in text
    assert "FAIL  b" in text
    assert "blew up" in text
    assert "VERDICT  NO-GO" in text
    assert "VERDICT  GO" in pf.format_scorecard(go)
    empty = pf.Scorecard([])
    assert not empty.go and pf.exit_code(empty) == 1


def test_discover_sessions_and_missing_recordings_dir(tmp_path):
    assert pf.discover_sessions(tmp_path / "nope") == []
    assert pf.discover_sessions(None) == []
    session = tmp_path / "gate_recordings" / "20261213_104018_red_gate"
    (session / "frames").mkdir(parents=True)
    (session / "meta.json").write_text("{}", encoding="utf-8")
    (session / "frames.jsonl").write_text("", encoding="utf-8")
    found = pf.discover_sessions(tmp_path)
    assert found == [session]


def test_main_go_and_nogo_json(tmp_path):
    out = tmp_path / "go.json"
    rc = pf.main([
        "--snapshots-dir", str(SNAPS),
        "--recordings-dir", str(tmp_path / "absent"),
        "--json-out", str(out),
        "--trials", "3",
        "--stile-extra", "0",
        "--latency-repeats", "2",
        "--seed", "1557",
    ])
    assert rc == 0, out.read_text()[:500] if out.exists() else "no json"
    report = json.loads(out.read_text())
    assert report["verdict"] == "GO"
    assert report["go"] is True
    names = [c["name"] for c in report["checks"]]
    for needle in (
        "corpus closed never OPEN",
        "corpus open survey",
        "parked noise resample",
        "stile dropout rail veto",
        "ground_mismatch 0.2 s",
        "ground_mismatch 0.6 s",
        "fresh BEV AIM",
        "fresh BEV COMMIT",
        "dog 6.0 m",
        "dog 3.0 m",
        "dog 2.0 m",
        "dog 0.7 m hard stop",
        "latency p95",
    ):
        assert needle in names, names
    assert all(c["pass"] for c in report["checks"])

    bad = tmp_path / "nogo.json"
    rc = pf.main([
        "--snapshots-dir", str(SNAPS),
        "--recordings-dir", str(tmp_path / "absent"),
        "--json-out", str(bad),
        "--trials", "2",
        "--stile-extra", "0",
        "--latency-repeats", "1",
        "--latency-budget-ms", "0.001",
    ])
    assert rc == 1
    report = json.loads(bad.read_text())
    assert report["verdict"] == "NO-GO"
    latency = next(c for c in report["checks"] if c["name"] == "latency p95")
    assert latency["pass"] is False


def test_labeled_closed_recording_frame_counts_in_the_false_open_gate(tmp_path):
    """A session whose name says closed is guarded, same as a snapshot."""
    src = SNAPS / "red_gate_rec0045_closed.npz"
    session = tmp_path / "night_closed"
    (session / "frames").mkdir(parents=True)
    # One real closed frame, seq 0, plus the recorder's meta/jsonl shape.
    import shutil
    shutil.copy(src, session / "frames" / "0000.npz")
    meta = {
        "label": "night_closed",
        "intrinsics": [456.88, 456.93, 334.95, 198.70],
    }
    # Intrinsics must match the copied frame. Read them from the snapshot.
    with np.load(src, allow_pickle=False) as data:
        raw = data["meta"]
        snap_meta = json.loads(raw.item() if raw.shape == () else bytes(raw))
    meta["intrinsics"] = list(snap_meta["intrinsics"])
    (session / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
    (session / "frames.jsonl").write_text(
        json.dumps({
            "seq": 0,
            "imu": {"stationary": True, "yaw_rate_dps": 0.0, "accel_mss": snap_meta.get("accel_mss")},
            "vesc": {"speed_mps": 0.0},
        }) + "\n",
        encoding="utf-8",
    )
    cfg = GatePassConfig(require_rgb_in_survey=True)
    frames, errs = pf.load_session(session, cfg)
    assert errs == [], errs
    assert len(frames) == 1
    assert frames[0].role == "closed"
    assert frames[0].verdict != "OPEN"
    assert frames[0].parked
