"""Phone / SPP override freshness on the monotonic clock (2026-11-10).

``main.py`` used ``time.time() - last_update_epoch_s <= 0.6`` with no lower
limit: a backward wall-clock step (this Pi's clock steps at boot) gave a
negative age, and a negative age passed as fresh. The reader now compares the
writer's ``time.monotonic()`` stamp with its own, and a missing, non-finite or
negative age is stale.
"""

import json
import math

import pytest

from pi_app.app.phone_override import (
    OVERRIDE_FRESH_S,
    fresh_override_bytes,
    override_age_s,
)
from pi_app.web.teleop import FileCommandSink


def _payload(mono, epoch=1_000_000.0, left=200, right=210):
    return {"left_byte": left, "right_byte": right,
            "last_update_mono_s": mono, "last_update_epoch_s": epoch}


def test_window_is_unchanged():
    assert OVERRIDE_FRESH_S == 0.6


def test_fresh_command_is_used():
    # boot_id=None: the age rule alone. On Linux the module's own boot ID would
    # make this payload (no boot ID) stale; the boot tests below cover that.
    override, age = fresh_override_bytes(_payload(100.0), 100.3, boot_id=None)
    assert override == (200, 210)
    assert age == pytest.approx(0.3)


def test_age_at_the_limit_is_fresh_and_past_it_is_stale():
    assert fresh_override_bytes(_payload(100.0), 100.5, boot_id=None)[0] == (200, 210)
    assert fresh_override_bytes(_payload(100.0), 100.61, boot_id=None)[0] is None


def test_negative_age_is_stale():
    # Old code: a negative age passed (age <= 0.6). Now stale.
    override, age = fresh_override_bytes(_payload(100.0), 99.0, boot_id=None)
    assert override is None
    assert age == pytest.approx(-1.0)


def test_wall_clock_plays_no_part():
    # The epoch stamp says "just now" but the monotonic stamp is 5 s old.
    data = _payload(100.0, epoch=1_000_000.0)
    assert fresh_override_bytes(data, 105.0, boot_id=None)[0] is None


@pytest.mark.parametrize(
    "stamp", [float("nan"), float("inf"), float("-inf"), None, "100.0", True]
)
def test_bad_stamp_is_stale(stamp):
    data = _payload(100.0)
    data["last_update_mono_s"] = stamp
    override, age = fresh_override_bytes(data, 100.1, boot_id=None)
    assert override is None
    assert age is None or not math.isfinite(age) or age < 0


def test_epoch_only_payload_from_an_old_writer_is_stale():
    data = {"left_byte": 200, "right_byte": 210, "last_update_epoch_s": 100.0}
    assert override_age_s(data, 100.1) is None
    assert fresh_override_bytes(data, 100.1) == (None, None)


def test_non_dict_is_stale():
    assert fresh_override_bytes(["x"], 1.0) == (None, None)


def test_teleop_sink_writes_a_monotonic_stamp(tmp_path, monkeypatch):
    import pi_app.web.teleop as teleop

    monkeypatch.setattr(teleop.time, "monotonic", lambda: 42.0)
    path = tmp_path / "ov.json"
    FileCommandSink(str(path))(150, 160)
    data = json.loads(path.read_text())
    assert data["last_update_mono_s"] == 42.0
    assert fresh_override_bytes(data, 42.2)[0] == (150, 160)


# ── Boot ID: the monotonic clock starts again at each boot ─────────────────

def test_command_from_an_earlier_boot_is_stale_at_the_same_uptime():
    # The power went off during a phone drive; /tmp kept the file. In the
    # next boot the uptime passes the old stamp: the age looks fresh.
    data = {**_payload(5000.0), "boot_id": "boot-A"}
    override, age = fresh_override_bytes(data, 5000.2, boot_id="boot-B")
    assert override is None
    assert age == pytest.approx(0.2)


def test_command_with_no_boot_id_is_stale_when_the_reader_has_one():
    assert fresh_override_bytes(_payload(100.0), 100.1, boot_id="boot-B")[0] is None


def test_command_from_this_boot_is_fresh():
    data = {**_payload(100.0), "boot_id": "boot-B"}
    assert fresh_override_bytes(data, 100.1, boot_id="boot-B")[0] == (200, 210)


def test_without_a_reader_boot_id_only_the_age_decides():
    # Not Linux (the tests on a Mac): there is no boot ID to compare.
    assert fresh_override_bytes(_payload(100.0), 100.1, boot_id=None)[0] == (200, 210)


def test_read_boot_id(tmp_path):
    from pi_app.app.phone_override import read_boot_id

    f = tmp_path / "boot_id"
    f.write_text("0f3c2a9e-1111-2222-3333-444455556666\n")
    assert read_boot_id(str(f)) == "0f3c2a9e-1111-2222-3333-444455556666"
    assert read_boot_id(str(tmp_path / "missing")) is None
    (tmp_path / "empty").write_text("\n")
    assert read_boot_id(str(tmp_path / "empty")) is None


def test_writers_store_the_boot_id(tmp_path, monkeypatch):
    import pi_app.app.phone_override as po
    import pi_app.cli.spp_server as spp

    monkeypatch.setattr(po, "BOOT_ID", "boot-B")
    path = tmp_path / "ov.json"
    FileCommandSink(str(path))(150, 160)
    assert json.loads(path.read_text())["boot_id"] == "boot-B"

    monkeypatch.setenv(spp.SPP_CONTROL_ENV_VAR, "1")
    path2 = tmp_path / "ov2.json"
    assert spp.write_control_override(150, 160, path=str(path2)) is True
    data = json.loads(path2.read_text())
    assert data["boot_id"] == "boot-B"
    # The reader, in the same boot, accepts it.
    assert fresh_override_bytes(data, data["last_update_mono_s"] + 0.1)[0] == (150, 160)


# -- atomic command file (2026-12-17) ----------------------------------------
# The writers rewrote the file in place; the main loop could read it empty for
# one tick (the source flipped BT -> RC and the motor command dipped 7-8 bytes,
# 2026-12-17 16:43:21). Now every writer replaces the file in one step.

def test_atomic_write_json_replaces_and_leaves_no_temp_file(tmp_path):
    import json as _json
    from pi_app.app.phone_override import atomic_write_json
    p = tmp_path / "cmd.json"
    atomic_write_json(str(p), {"left_byte": 1})
    atomic_write_json(str(p), {"left_byte": 2})
    assert _json.loads(p.read_text()) == {"left_byte": 2}
    assert [x.name for x in tmp_path.iterdir()] == ["cmd.json"]


def test_reader_never_sees_a_partial_file_while_both_writers_write(tmp_path, monkeypatch):
    """Hammer: the teleop sink and the SPP writer against a reader shaped like main.py."""
    import json as _json
    import threading
    import pi_app.cli.spp_server as spp
    from pi_app.web.teleop import FileCommandSink

    p = tmp_path / "wall_e_bt_latest.json"
    sink = FileCommandSink(str(p))
    sink(126, 126)
    monkeypatch.setenv(spp.SPP_CONTROL_ENV_VAR, "1")
    stop = threading.Event()
    failures = []

    def teleop_writer():
        while not stop.is_set():
            sink(140, 140)

    def spp_writer():
        while not stop.is_set():
            spp.write_control_override(130, 130, path=str(p))

    def reader():
        for _ in range(3000):
            try:
                with p.open("r", encoding="utf-8") as fh:
                    d = _json.load(fh)
                assert d["left_byte"] in (126, 130, 140)
            except Exception as e:  # empty or half-written file
                failures.append(repr(e))

    ts = [threading.Thread(target=teleop_writer), threading.Thread(target=spp_writer)]
    for t in ts:
        t.start()
    try:
        reader()
    finally:
        stop.set()
        for t in ts:
            t.join()
    assert failures == []
