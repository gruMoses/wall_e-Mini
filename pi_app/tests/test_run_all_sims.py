"""Master pre-flight runner: plan, scorecard, and GO / NO-GO exit.

Subprocess launches are mocked. Nothing here drives the real suites.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from tools.run_all_sims import (
    CORE_SUITES,
    command_for,
    format_markdown,
    format_scorecard,
    key_metric,
    main,
    parse_args,
    run_plan,
    selected_names,
    to_json,
)


def _ok(text: str):
    def runner(argv, cwd):
        return 0, text, ""
    return runner


def test_parse_flags(tmp_path: Path):
    args = parse_args([
        "--quick",
        "--suite", "preflight",
        "--suite", "full_mission",
        "--recordings-dir", str(tmp_path),
        "--json-out", str(tmp_path / "out.json"),
        "--md-out", str(tmp_path / "out.md"),
    ])
    assert args.quick is True
    assert args.suite == ["preflight", "full_mission"]
    assert args.recordings_dir == tmp_path
    assert args.json_out == tmp_path / "out.json"
    assert args.md_out == tmp_path / "out.md"


def test_unknown_suite_exits_2():
    with pytest.raises(SystemExit) as caught:
        parse_args(["--suite", "not_a_suite"])
    assert caught.value.code == 2


def test_default_plan_is_the_five_core_suites(tmp_path: Path):
    repo = Path(__file__).resolve().parents[2]
    names = selected_names(
        parse_args(["--recordings-dir", str(tmp_path / "absent")]),
        repo,
    )
    assert names == list(CORE_SUITES)
    assert "recordings" not in names


def test_quick_preflight_shrinks_the_monte_carlo():
    seen: dict = {}

    def runner(argv, cwd):
        seen["argv"] = list(argv)
        return 0, "VERDICT  GO\n", ""

    code = main(["--quick", "--suite", "preflight"], runner=runner)
    assert code == 0
    argv = seen["argv"]
    assert argv[1].endswith("preflight_sim.py")
    assert "--suite" not in argv
    assert argv[argv.index("--trials") + 1] == "4"
    assert argv[argv.index("--latency-repeats") + 1] == "2"
    assert "--max-recording-frames" in argv


def test_suite_commands_match_the_stack():
    repo = Path("/tmp/walle-repo")
    args = parse_args([])

    def tail(name: str) -> tuple[str, str]:
        cmd = command_for(name, args, repo)
        return Path(cmd[-2]).name, cmd[-1]

    assert tail("closed_loop") == ("sim_closed_loop.py", "--suite")
    assert tail("full_mission") == ("sim_full_mission.py", "--suite")
    assert tail("controller_hil") == ("sim_controller_hil.py", "--suite")
    assert tail("generalize_detour") == ("sim_generalize_and_detour.py", "--suite")


def test_go_when_every_suite_passes(tmp_path: Path):
    calls: list[str] = []

    def runner(argv, cwd):
        calls.append(Path(argv[1]).name)
        if "preflight" in argv[1]:
            return 0, "VERDICT  GO\n", ""
        if "generalize" in argv[1]:
            return 0, "Detours 4/4  open gates 6/6  gaps 0\n", ""
        return 0, "11/11 passed\n", ""

    json_path = tmp_path / "score.json"
    md_path = tmp_path / "score.md"
    code = main(
        [
            "--recordings-dir",
            str(tmp_path / "absent"),
            "--json-out",
            str(json_path),
            "--md-out",
            str(md_path),
        ],
        runner=runner,
    )
    assert code == 0
    assert calls == [
        "preflight_sim.py",
        "sim_closed_loop.py",
        "sim_full_mission.py",
        "sim_controller_hil.py",
        "sim_generalize_and_detour.py",
    ]
    payload = json.loads(json_path.read_text())
    assert payload["go"] is True
    assert payload["verdict"] == "GO"
    assert [row["result"] for row in payload["suites"]] == ["PASS"] * 5
    assert payload["suites"][0]["metric"] == "VERDICT GO"
    md = md_path.read_text()
    assert "Verdict: **GO**" in md
    assert "| preflight | PASS |" in md


def test_nogo_when_any_suite_fails():
    def runner(argv, cwd):
        if "sim_full_mission" in argv[1]:
            return 1, "13/14 passed\n", "red gate missed the posts\n"
        if "preflight" in argv[1]:
            return 0, "VERDICT  GO\n", ""
        return 0, "4/4 passed\n", ""

    code = main(
        ["--suite", "preflight", "--suite", "full_mission", "--suite", "preflight"],
        runner=runner,
    )
    assert code == 1


def test_scorecard_table_and_exit_logic():
    args = parse_args(["--suite", "closed_loop", "--suite", "full_mission"])
    repo = Path(__file__).resolve().parents[2]

    def runner(argv, cwd):
        if "sim_full_mission" in argv[1]:
            return 1, "0/14 passed\n", ""
        return 0, "9/9 passed  collisions 0  false OPEN 0\n", ""

    rows = run_plan(args, repo, runner)
    assert [row.name for row in rows] == ["closed_loop", "full_mission"]
    assert rows[0].passed and rows[1].passed is False
    assert rows[0].metric.startswith("9/9 passed")
    assert rows[1].metric == "0/14 passed"
    text = format_scorecard(rows)
    assert "closed_loop" in text and "FAIL" in text and "PASS" in text
    assert text.endswith("VERDICT  NO-GO")
    assert to_json(rows)["go"] is False
    assert "NO-GO" in format_markdown(rows)


def test_metric_parser():
    assert key_metric("preflight", "noise\nVERDICT  GO\n", 0) == "VERDICT GO"
    assert key_metric("full_mission", "note\n14/14 passed\n", 0) == "14/14 passed"
    assert key_metric("generalize_detour", "Detours 3/3  open gates 6/6  gaps 0\n", 0).startswith(
        "Detours 3/3"
    )
    assert key_metric("closed_loop", "", 1) == "exit 1"


def test_recordings_suite_runs_only_when_present(tmp_path: Path):
    repo = tmp_path / "repo"
    (repo / "tools").mkdir(parents=True)
    recordings = tmp_path / "recs"
    recordings.mkdir()
    args = parse_args(["--recordings-dir", str(recordings)])
    assert selected_names(args, repo) == list(CORE_SUITES)

    script = repo / "tools" / "analyze_real_recordings.py"
    script.write_text("print('recordings ok')\n")
    assert selected_names(args, repo) == list(CORE_SUITES) + ["recordings"]

    missing = parse_args(["--recordings-dir", str(tmp_path / "nope")])
    assert "recordings" not in selected_names(missing, repo)

    seen: dict = {}

    def runner(argv, cwd):
        seen["argv"] = list(argv)
        return 0, "6/6 passed\n", ""

    rows = run_plan(parse_args([
        "--suite", "recordings",
        "--recordings-dir", str(recordings),
    ]), repo, runner)
    assert rows[0].passed
    assert rows[0].metric == "6/6 passed"
    assert seen["argv"][1] == str(script)
    assert seen["argv"][-1] == str(recordings)


def test_explicit_recordings_suite_fails_when_missing(tmp_path: Path):
    repo = tmp_path / "repo"
    repo.mkdir()
    args = parse_args(["--suite", "recordings", "--recordings-dir", str(tmp_path)])
    rows = run_plan(args, repo, _ok("should not run"))
    assert rows[0].passed is False
    assert "not present" in rows[0].metric
    assert main(
        ["--suite", "recordings", "--recordings-dir", str(tmp_path / "absent")],
        runner=_ok("nope"),
    ) == 1
