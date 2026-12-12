"""Tests for bin/auto_deploy.sh: the arm-state parser and the root-service
drift warning. The script is sourced with AUTO_DEPLOY_FUNCTIONS_ONLY=1, so
nothing is fetched, pulled or restarted."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest

_REPO = Path(__file__).resolve().parents[2]
_SCRIPT = _REPO / "bin" / "auto_deploy.sh"

_BASH = shutil.which("bash") or "bash"   # absolute, so a test may narrow PATH

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")


def _call(func: str, *args: str, env: dict | None = None) -> subprocess.CompletedProcess:
    full_env = {**os.environ, "AUTO_DEPLOY_FUNCTIONS_ONLY": "1", **(env or {})}
    return subprocess.run(
        [_BASH, "-c", f'. "$0"; {func} "$@"', str(_SCRIPT), *args],
        capture_output=True, text=True, env=full_env, timeout=30,
    )


def arm_state(line: str) -> str:
    res = _call("arm_state_from_sse_line", line)
    assert res.returncode == 0, res.stderr
    return res.stdout.strip()


def test_script_syntax():
    res = subprocess.run(["bash", "-n", str(_SCRIPT)], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


def test_sourcing_does_nothing_else(tmp_path):
    # With the switch set, sourcing defines the functions and returns at once:
    # no lock, no log, no git.
    res = subprocess.run(
        ["bash", "-c", '. "$0"; echo sourced; type arm_state_from_sse_line >/dev/null && echo ok', str(_SCRIPT)],
        capture_output=True, text=True, cwd=tmp_path,
        env={**os.environ, "AUTO_DEPLOY_FUNCTIONS_ONLY": "1"}, timeout=30,
    )
    assert res.stdout.split() == ["sourced", "ok"]


# ---------------------------------------------------------------- arm state


@pytest.mark.parametrize("armed,expected", [(True, "true"), (False, "false")])
def test_spaced_json_with_data_prefix(armed, expected):
    # The real SSE line: json.dumps default separators, "data: " prefix.
    line = "data: " + json.dumps({"mode": "MANUAL", "is_armed": armed, "num_persons": 0})
    assert arm_state(line) == expected


@pytest.mark.parametrize("armed,expected", [(True, "true"), (False, "false")])
def test_compact_json(armed, expected):
    line = "data:" + json.dumps({"mode": "MANUAL", "is_armed": armed}, separators=(",", ":"))
    assert arm_state(line) == expected


def test_no_prefix_and_odd_whitespace():
    assert arm_state('{"is_armed" :true}') == "true"
    assert arm_state('  data:   {\t"is_armed":\tfalse }  ') == "false"


def test_nested_key_with_the_same_name_does_not_fool_it():
    # The old glob matched the text anywhere; the parser reads the top level.
    line = 'data: {"is_armed": false, "detections": [{"label": "\\"is_armed\\": true"}]}'
    assert arm_state(line) == "false"


@pytest.mark.parametrize("line", [
    "",
    "data:",
    "data: {",
    "data: not json",
    'data: {"mode": "MANUAL"}',                 # missing key
    'data: {"is_armed": null}',
    'data: {"is_armed": "true"}',              # a string is not a bool
    'data: {"is_armed": 1}',
    'data: {"is_armed": 0}',
    'data: [true]',
    'data: "is_armed"',
    ": keep-alive comment",
    "event: telemetry",
])
def test_malformed_or_missing_is_unknown(line):
    assert arm_state(line) == "unknown"


def test_unknown_when_python_is_missing(tmp_path):
    # No python3 on PATH: the function must still print unknown, not fail open.
    bindir = tmp_path / "bin"
    bindir.mkdir()
    for tool in ("printf",):
        p = shutil.which(tool)
        if p:
            (bindir / tool).symlink_to(p)
    res = _call("arm_state_from_sse_line", 'data: {"is_armed": false}', env={"PATH": str(bindir)})
    assert res.stdout.strip() == "unknown"


# ---------------------------------------------------------------- drift


def _fake_install(tmp_path: Path, *, power_same: bool, units_same: bool):
    lib = tmp_path / "lib"
    units = tmp_path / "units"
    lib.mkdir()
    units.mkdir()
    src = (_REPO / "bin" / "walle_power.py").read_bytes()
    (lib / "walle_power.py").write_bytes(src if power_same else src + b"\n# old\n")
    for unit in ("walle-power.service", "i2c-bus-guard.service", "wifi-watchdog.service"):
        body = (_REPO / "bin" / unit).read_bytes()
        (units / unit).write_bytes(body if units_same else body + b"\n# old\n")
    return {"WALLE_POWER_LIB_DIR": str(lib), "SYSTEMD_UNIT_DIR": str(units)}


def drift(env, changed=""):
    res = _call("root_service_drift", str(_REPO), changed, env=env)
    assert res.returncode == 0, res.stderr
    return [l for l in res.stdout.splitlines() if l]


def test_no_drift_when_installed_copies_match(tmp_path):
    env = _fake_install(tmp_path, power_same=True, units_same=True)
    assert drift(env, "pi_app/control/controller.py\nconfig.py") == []


def test_walle_power_copy_out_of_date(tmp_path):
    env = _fake_install(tmp_path, power_same=False, units_same=True)
    lines = drift(env)
    assert len(lines) == 1
    assert lines[0].startswith("WARN root service walle-power out of date")
    assert "install_walle_power.sh" in lines[0]


def test_repo_run_services_warn_only_when_their_script_changed(tmp_path):
    env = _fake_install(tmp_path, power_same=True, units_same=True)
    lines = drift(env, "bin/i2c_bus_guard.py\nbin/wifi_watchdog.py\ndocs/x.md")
    assert any("i2c-bus-guard" in l and "install_i2c_bus_guard.sh" in l for l in lines)
    assert any("wifi-watchdog" in l and "install_wifi_watchdog.sh" in l for l in lines)
    assert len(lines) == 2
    # A path that only contains the name does not count.
    assert drift(env, "tools/bin/i2c_bus_guard.py.bak") == []


def test_unit_files_out_of_date(tmp_path):
    env = _fake_install(tmp_path, power_same=True, units_same=False)
    lines = drift(env)
    assert len(lines) == 3
    assert all(l.startswith("WARN installed unit") for l in lines)


def test_nothing_installed_is_silent(tmp_path):
    env = {"WALLE_POWER_LIB_DIR": str(tmp_path / "none"), "SYSTEMD_UNIT_DIR": str(tmp_path / "none")}
    assert drift(env, "bin/i2c_bus_guard.py\nbin/walle_power.py") == []
