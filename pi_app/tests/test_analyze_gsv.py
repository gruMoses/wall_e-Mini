"""Tests for tools/analyze_gsv.py, the offline GSV signal/obstruction analyzer."""

from __future__ import annotations

import io
import json
import sys
from datetime import datetime, time as dtime
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from tools import analyze_gsv as ag  # noqa: E402


def rec(ts_iso, sats, *, fix=5, used=29, hdop=0.83, diff=1.0):
    """One record in the format of rtk_gsv.build_jsonl_record."""
    return {
        "ts": 0.0, "ts_iso": ts_iso, "utc": None, "fix": fix, "sats_used": used,
        "hdop": hdop, "diff_age_s": diff, "station_id": 3335, "bytes": 3000,
        "read_ms": 380.0, "span_ms": 900, "sentences": {"GSV": 20}, "bad": 0,
        "sig_ids": True, "gsv_talkers": {"GP": 4}, "sats": sats,
    }


def dual(system, sv, el, az, c1, c5):
    """Rows for one SV on both its L1-class and L5-class bands."""
    return [
        [system, sv, el, az, c1, ag.L1_CLASS[system], 1],
        [system, sv, el, az, c5, ag.L5_CLASS[system], 1],
    ]


def write_jsonl(path: Path, records, extra_lines=()):
    with open(path, "w") as fh:
        for r in records:
            fh.write(json.dumps(r, separators=(",", ":")) + "\n")
        for line in extra_lines:
            fh.write(line + "\n")
    return path


def epoch(ts_iso, sats, **kw):
    return ag.parse_record(rec(ts_iso, sats, **kw))


# ---------------------------------------------------------------- parsing


def test_parse_record_reads_rows_and_ts_iso():
    ep = epoch("2026-12-12 09:09:00", [["GPS", 4, 30, 10, 22, "L1", 1],
                                      ["GLO", 7, 50, 200, None, "L1", None]])
    assert ep.t == datetime(2026, 12, 12, 9, 9, 0)
    assert ep.fix == 5 and ep.sats_used == 29
    assert len(ep.sats) == 2
    assert ep.sats[1].cn0 is None and not ag.tracked(ep.sats[1])


def test_parse_record_skips_bad_rows_and_needs_a_time():
    ep = epoch("2026-12-12 09:09:00", [["GPS"], "junk", ["GPS", "x", 1, 2, 3, "L1"],
                                      ["GPS", 5, 40, 90, 41, "L1"]])
    assert [s.sv for s in ep.sats] == [5]
    assert ep.sats[0].used is None
    assert ag.parse_record({"sats": []}) is None


def test_load_epochs_sorts_across_files_and_counts_malformed(tmp_path):
    a = write_jsonl(tmp_path / "gsv_20261212.jsonl",
                    [rec("2026-12-12 10:00:00", [])], extra_lines=["{not json", "[1,2]", ""])
    b = write_jsonl(tmp_path / "gsv_20261211.jsonl", [rec("2026-12-11 19:00:18", [])])
    epochs, bad = ag.load_epochs([a, b])
    assert [e.t.day for e in epochs] == [11, 12]
    assert bad == 2


# ---------------------------------------------------------------- time filter


def test_parse_when_forms():
    assert ag.parse_when("09:30") == dtime(9, 30)
    assert ag.parse_when("09:30:15") == dtime(9, 30, 15)
    assert ag.parse_when("2026-12-12 09:30") == datetime(2026, 12, 12, 9, 30)
    assert ag.parse_when("2026-12-12T09:30:01") == datetime(2026, 12, 12, 9, 30, 1)
    with pytest.raises(ValueError):
        ag.parse_when("half past nine")


def test_filter_time_of_day_and_full_datetime():
    eps = [epoch(f"2026-12-{d} {h}:00:00", []) for d in (11, 12) for h in ("08", "10", "12")]
    tod = ag.filter_epochs(eps, dtime(9, 0), dtime(12, 0))
    assert [(e.t.day, e.t.hour) for e in tod] == [(11, 10), (12, 10)]
    full = ag.filter_epochs(eps, datetime(2026, 12, 11, 10), datetime(2026, 12, 12, 10))
    assert [(e.t.day, e.t.hour) for e in full] == [(11, 10), (11, 12), (12, 8)]  # end exclusive


# ---------------------------------------------------------------- helpers


@pytest.mark.parametrize("az,sector", [(0, "N"), (22, "N"), (23, "NE"), (90, "E"), (180, "S"),
                                       (290, "W"), (293, "NW"), (337, "NW"), (338, "N"), (359, "N"), (360, "N")])
def test_sector_of(az, sector):
    assert ag.SECTORS[ag.sector_of(az)] == sector


def test_sector_of_none():
    assert ag.sector_of(None) is None


@pytest.mark.parametrize("el,bucket", [(0, 0), (14, 0), (15, 1), (44, 2), (45, 3), (60, 4), (90, 4)])
def test_elevation_bucket(el, bucket):
    assert ag.elevation_bucket(el) == bucket


def test_elevation_bucket_out_of_range():
    assert ag.elevation_bucket(None) is None
    assert ag.elevation_bucket(-3) is None


def test_percentile_nearest_rank():
    assert ag.percentile([], 90) is None
    assert ag.percentile([5], 90) == 5
    assert ag.percentile(list(range(1, 11)), 90) == 9
    assert ag.percentile(list(range(1, 11)), 10) == 1


def test_fmt():
    assert ag._fmt(None) == "-"
    assert ag._fmt(12) == "12"
    assert ag._fmt(12.0) == "12"
    assert ag._fmt(12.5) == "12.5"
    assert ag._fmt(0.834, 2) == "0.83"


# ---------------------------------------------------------------- dual band


def test_dual_band_needs_both_bands_and_threshold():
    sats = (dual("GPS", 1, 70, 180, 43, 40)         # both >= 40
            + dual("GAL", 3, 30, 10, 36, 20)        # L5 weak
            + [["BDS", 36, 50, 270, 49, "B1I", 1]]  # L1 only
            + dual("BDS", 20, 10, 90, 45, 45)       # low, both strong
            + [["GLO", 7, 60, 0, 45, "L1", 1]])     # GLONASS has no L5 partner
    ep = epoch("2026-12-12 09:10:00", sats)
    assert sorted(ag.dual_band_cn0(ep)) == [(36, 20), (43, 40), (45, 45)]
    assert ag.dual_band_count(ep, 35) == 2
    assert ag.dual_band_count(ep, 25) == 2
    assert ag.dual_band_count(ep, 20) == 3
    assert ag.dual_band_count(ep, 35, min_el=15) == 1
    assert ag.dual_band_count(ep, 41) == 1


def test_dual_band_counts_over_epochs():
    eps = [epoch("2026-12-12 09:10:00", dual("GPS", 1, 70, 0, 41, 41) + dual("GAL", 2, 70, 0, 36, 36)),
           epoch("2026-12-12 09:10:10", dual("GPS", 1, 70, 0, 30, 30)),
           epoch("2026-12-12 09:10:20", [])]
    d = ag.dual_band_counts(eps)
    assert d[35] == {"median": 0, "min": 0, "max": 2, "p10": 0, "p90": 2}
    assert d[25]["median"] == 1
    assert d[40]["max"] == 1


# ---------------------------------------------------------------- reports


def test_fix_transitions():
    eps = [epoch(f"2026-12-12 09:00:{s:02d}", [], fix=f)
           for s, f in ((0, 5), (10, 5), (20, 4), (30, 4), (40, 5))]
    trans = ag.fix_transitions(eps)
    assert [(t.second, old, new) for t, old, new in trans] == [(0, None, 5), (20, 5, 4), (40, 4, 5)]
    assert ag.fix_transitions([]) == []


def test_timeline_bins_15_min():
    eps = [epoch("2026-12-12 09:09:00", dual("GPS", 1, 70, 0, 43, 40), fix=5),
           epoch("2026-12-12 09:14:59", dual("GPS", 1, 70, 0, 41, 38), fix=5),
           epoch("2026-12-12 09:15:00", dual("GPS", 1, 70, 0, 30, 30), fix=4),
           epoch("2026-12-12 09:16:00", dual("GPS", 1, 40, 0, 30, 30), fix=4)]
    rows = ag.timeline(eps)
    assert [r["start"].minute for r in rows] == [0, 15]
    r0, r1 = rows
    assert r0["epochs"] == 2 and r0["fix"] == 5 and r0["fixed_pct"] == 0
    assert r0["hi_l1_med"] == 42 and r0["hi_l5_med"] == 39
    assert r0["dual35_med"] == 1
    assert r1["fixed_pct"] == 100
    assert r1["hi_l1_med"] == 30          # the 40 deg epoch is not above 60 deg
    assert r1["dual35_med"] == 0
    assert r1["cn0_med"] == 30


def test_elevation_band_table():
    eps = [epoch("2026-12-12 09:00:00", [["GPS", 1, 10, 0, 20, "L1", 1],
                                         ["GPS", 2, 12, 0, 30, "L1", 1],
                                         ["GPS", 1, 10, 0, 18, "L5", 1],
                                         ["GPS", 3, 75, 0, 43, "L1", 1],
                                         ["GPS", 4, 75, 0, 0, "L1", 0],      # untracked
                                         ["GAL", 3, None, None, 30, "E1", 1]])]  # no elevation
    table = ag.elevation_band_table(eps)
    assert list(table) == ["GPS L1", "GPS L5"]   # L1 before L5, GAL has no elevation
    assert table["GPS L1"][0] == (25, 30, 2)
    assert table["GPS L1"][4] == (43, 43, 1)
    assert table["GPS L1"][2] == (None, None, 0)
    assert table["GPS L5"][0] == (18, 18, 1)


def test_azimuth_profile_shows_a_north_shadow():
    sats = []
    for i, az in enumerate(range(0, 360, 15)):
        north = az >= 290 or az <= 60
        sats.append(["GPS", i + 1, 30, az, 18 if north else 45, "L1", 1])
    sats.append(["GPS", 99, 70, 0, 50, "L1", 1])   # above the band: ignored
    sats.append(["GPS", 98, 10, 0, 50, "L1", 1])   # below the band: ignored
    prof = {name: (med, p90, n) for name, med, p90, n in ag.azimuth_profile([epoch("2026-12-12 09:00:00", sats)])}
    assert prof["N"] == (18, 18, 3)
    assert prof["NE"][0] == 18
    assert prof["S"] == (45, 45, 3)
    assert prof["NW"][0] == 18
    assert sum(n for _, _, n in prof.values()) == 24


def test_window_summary_and_empty():
    eps = [epoch("2026-12-12 09:00:00", dual("GPS", 1, 70, 0, 43, 40), fix=4, used=30, hdop=0.8),
           epoch("2026-12-12 09:00:10", dual("GPS", 1, 70, 0, 41, 38), fix=5, used=28, hdop=0.9)]
    s = ag.window_summary(eps)
    assert s["epochs"] == 2 and s["fixed_pct"] == 50
    assert s["sats_used_med"] == 29 and s["hdop_med"] == pytest.approx(0.85)
    assert s["l1_med"] == 42 and s["l5_med"] == 39
    assert s["dual_tracked_med"] == 1 and s["dual40_med"] == 0.5
    e = ag.window_summary([])
    assert e["epochs"] == 0 and e["fixed_pct"] is None and e["l1_med"] is None


def test_print_report_sections():
    eps = [epoch("2026-12-12 09:09:00", dual("GPS", 4, 30, 10, 22, 20) + dual("BDS", 36, 40, 270, 47, 42)),
           epoch("2026-12-12 09:30:00", dual("GPS", 4, 75, 10, 43, 40), fix=4)]
    out = io.StringIO()
    ag.print_report(eps, out=out)
    text = out.getvalue()
    for heading in ("Fix transitions", "15-minute timeline", "C/N0 by elevation and band",
                    "Azimuth profile", "Dual-band SVs per epoch"):
        assert heading in text
    assert "RTK float -> RTK fixed" in text
    assert "BDS B1I" in text and "47/47" in text


def test_print_report_empty():
    out = io.StringIO()
    ag.print_report([], out=out)
    assert "No GSV epochs" in out.getvalue()


# ---------------------------------------------------------------- CLI


def _sample_file(tmp_path):
    records = [rec("2026-12-11 13:40:00", dual("GPS", 1, 70, 0, 30, 25), fix=5),
               rec("2026-12-11 13:40:10", dual("GPS", 1, 70, 0, 31, 26), fix=5),
               rec("2026-12-11 16:30:00", dual("GPS", 1, 70, 0, 44, 41), fix=4),
               rec("2026-12-11 16:30:10", dual("GPS", 1, 70, 0, 45, 42), fix=4)]
    return write_jsonl(tmp_path / "gsv_20261211.jsonl", records, extra_lines=["garbage"])


def test_main_report(tmp_path, capsys):
    path = _sample_file(tmp_path)
    assert ag.main([str(path), "--start", "16:00"]) == 0
    out = capsys.readouterr().out
    assert "skipped 1 malformed" in out
    assert "GSV epochs: 2" in out
    assert "RTK fixed 100 %" in out


def test_main_compare(tmp_path, capsys):
    path = _sample_file(tmp_path)
    assert ag.main([str(path), "--compare", "13:00,14:00", "2026-12-11 16:00,2026-12-11 17:00"]) == 0
    out = capsys.readouterr().out
    assert "Compare" in out
    row = next(line for line in out.splitlines() if "RTK fixed %" in line)
    assert row.split()[-2:] == ["0", "100"]
    row = next(line for line in out.splitlines() if "dual >= 40" in line)
    assert row.split()[-2:] == ["0", "1"]


@pytest.mark.parametrize("argv", [
    ["--compare", "13:00,14:00"],          # one window
    ["--compare", "13:00"],                # no comma
    ["--start", "soon"],
])
def test_main_rejects_bad_arguments(tmp_path, argv):
    path = _sample_file(tmp_path)
    with pytest.raises(SystemExit) as exc:
        ag.main([str(path), *argv])
    assert exc.value.code == 2


def test_main_missing_file(tmp_path):
    with pytest.raises(SystemExit):
        ag.main([str(tmp_path / "nope.jsonl")])
