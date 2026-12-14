"""Fast tests for the real-recording corpus report. Synthetic sessions only."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from pi_app.control.bridge_support import OAK_D_LITE_DEPTH_SHAPE, OAK_D_LITE_INTRINSICS  # noqa: E402
from pi_app.control.gate_pass import (  # noqa: E402
    GatePassConfig,
    GateVerdict,
    SurveyFrame,
    survey_side_margin_m,
)
from tools.analyze_real_recordings import (  # noqa: E402
    analyze_corpus,
    discover_sessions,
    judge_survey,
    main,
    odom_step,
    render_report,
    session_label,
    veto_flags,
)
from tools.analyze_real_recordings import FrameRow  # noqa: E402

INTRINSICS = [float(v) for v in OAK_D_LITE_INTRINSICS]
DEPTH_SHAPE = list(OAK_D_LITE_DEPTH_SHAPE)


def _write_session(root: Path, name: str, label: str | None, n: int = 2, *, skip_last_npz: bool = False) -> Path:
    session = root / name
    frames = session / "frames"
    frames.mkdir(parents=True)
    meta = {"intrinsics": INTRINSICS, "depth_shape": DEPTH_SHAPE}
    if label is not None:
        meta["label"] = label
    (session / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
    lines = []
    depth = np.zeros(tuple(DEPTH_SHAPE), dtype=np.uint16)
    for seq in range(n):
        lines.append(json.dumps({
            "seq": seq,
            "t_rel_s": seq * 0.1,
            "ts": 1000.0 + seq * 0.1,
            "imu": {
                "stationary": True,
                "yaw_rate_dps": 0.0,
                "heading_deg": 90.0,
                "accel_mss": [0.0, -9.81, 0.0],
            },
            "vesc": {"speed_mps": 0.0, "left_mps": 0.0, "right_mps": 0.0},
        }))
        if skip_last_npz and seq == n - 1:
            continue
        np.savez_compressed(frames / f"{seq:04d}.npz", depth=depth)
    (session / "frames.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return session


def _row(t_rel: float, heading: float, speed: float) -> FrameRow:
    return FrameRow(
        seq=0,
        t_rel_s=t_rel,
        parked=False,
        speed_mps=speed,
        heading_deg=heading,
        accel=None,
        path=Path("unused.npz"),
    )


def _survey_frames(n: int, x_left: float, x_right: float, gate_z: float) -> list[SurveyFrame]:
    return [
        SurveyFrame(
            frame_ts=i * 0.1,
            status=GateVerdict.OPEN,
            reason="ok",
            x_left_m=x_left,
            x_right_m=x_right,
            gate_z_m=gate_z,
            rail_count=0,
        )
        for i in range(n)
    ]


def test_session_label_prefers_meta_then_dirname() -> None:
    assert session_label(Path("20261213_105833_bridge"), {"label": "red_gate"}) == "red_gate"
    assert session_label(Path("20261213_105833_bridge"), {}) == "bridge"
    assert session_label(Path("20261213_110041_man_gate"), {"label": "  "}) == "man_gate"


def test_discover_groups_every_session(tmp_path: Path) -> None:
    _write_session(tmp_path, "20261213_105833_bridge", "bridge")
    _write_session(tmp_path, "20261213_104018_red_gate", None)
    (tmp_path / "notes_only").mkdir()
    (tmp_path / "notes_only" / "meta.json").write_text("{}", encoding="utf-8")
    found = discover_sessions(tmp_path)
    assert [p.name for p in found] == ["20261213_104018_red_gate", "20261213_105833_bridge"]


def test_odom_step_left_turn_and_forward() -> None:
    prev = _row(0.0, 10.0, 0.0)
    nxt = _row(0.5, 0.0, 1.0)
    dx, dy, dyaw = odom_step(prev, nxt)
    assert dx == pytest.approx(0.5)
    assert dy == 0.0
    assert dyaw == pytest.approx(math.radians(10.0))
    right = _row(0.1, 1.0, 0.0)
    _dx, _dy, dyaw_right = odom_step(_row(0.0, 359.0, 0.0), right)
    assert dyaw_right < 0.0
    assert odom_step(prev, _row(5.0, 10.0, 1.0)) == (0.0, 0.0, 0.0)
    assert odom_step(None, nxt) == (0.0, 0.0, 0.0)


def test_veto_flags_match_open_lane_rules() -> None:
    cfg = GatePassConfig()
    assert veto_flags(2.0, 3, True, cfg) == (True, False)
    assert veto_flags(2.0, 0, True, cfg) == (False, True)
    assert veto_flags(0.4, 5, True, cfg) == (False, False)
    assert veto_flags(2.0, None, True, cfg) == (False, False)


def test_survey_pass_and_margin_too_small() -> None:
    cfg = GatePassConfig()
    wide = _survey_frames(12, -1.30, 1.30, 2.50)
    passed = judge_survey(wide, cfg, parked=True, n_source=12)
    assert passed["survey_code"] is None
    assert passed["margin_refused"] is False
    assert "PASS" in passed["headline"]
    margin, _drift = survey_side_margin_m(2.60, 2.50, cfg)
    assert passed["side_margin_m"] == pytest.approx(margin)

    narrow = _survey_frames(12, -0.70, 0.70, 2.50)
    refused = judge_survey(narrow, cfg, parked=True, n_source=12)
    assert refused["survey_code"] == "margin_too_small"
    assert refused["margin_refused"] is True
    expect, _drift = survey_side_margin_m(1.40, 2.50, cfg)
    assert refused["shortfall_cm"] == pytest.approx((cfg.survey_side_margin_m - expect) * 100.0)
    assert "margin_too_small" in refused["headline"]
    assert "cm" in refused["headline"]

    short = judge_survey(_survey_frames(2, -1.30, 1.30, 2.50), cfg, parked=True, n_source=2)
    assert short["survey_code"] == "survey_too_few_frames"
    assert "would PASS" in short["headline"]


def test_corpus_bridge_and_gate_and_markdown(tmp_path: Path) -> None:
    _write_session(tmp_path, "20261213_105833_bridge", "bridge", n=2)
    _write_session(tmp_path, "20261213_104018_red_gate", "red_gate", n=2, skip_last_npz=True)
    _write_session(tmp_path, "20261213_105446_electric_fence", "electric_fence", n=1)
    report = analyze_corpus(tmp_path)
    by_name = {s.name: s for s in report.sessions}
    bridge = by_name["20261213_105833_bridge"]
    assert bridge.kind == "bridge"
    assert bridge.verdicts["STOP_UNSUPPORTED"] == 2
    assert sum(bridge.verdicts.values()) == 2
    assert bridge.latency_ms and min(bridge.latency_ms) >= 0.0
    assert bridge.deck_widths_m == []

    red = by_name["20261213_104018_red_gate"]
    assert red.kind == "gate"
    assert red.statuses["UNKNOWN"] == 1
    assert len(red.errors) == 1
    assert red.clear_widths_m == [0.0]
    assert "no OPEN lane" in red.survey["headline"]

    fence = by_name["20261213_105446_electric_fence"]
    assert fence.kind == "gate"
    assert fence.statuses["UNKNOWN"] == 1

    text = render_report(report)
    assert "## bridge" in text
    assert "## red_gate" in text
    assert "## electric_fence" in text
    assert "STOP_UNSUPPORTED" in text
    assert "rails_across_gap" in text
    assert "Deck width" in text
    assert "clear_width_m" in text

    out = tmp_path / "nested" / "report.md"
    assert main(["--recordings-dir", str(tmp_path), "--markdown-out", str(out)]) == 0
    saved = out.read_text(encoding="utf-8")
    assert "20261213_105833_bridge" in saved
    assert "20261213_105446_electric_fence" in saved


def test_missing_recordings_dir(tmp_path: Path) -> None:
    assert main(["--recordings-dir", str(tmp_path / "missing")]) == 2
    assert discover_sessions(tmp_path / "missing") == []
