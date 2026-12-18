"""The Drive page's pure helpers (Bluetooth send queue, link indicator), run
under node. Skips when node is not installed.

They live between ``/* PURE:begin`` and ``/* PURE:end */`` in
``pi_app/web/teleop.py`` (_DRIVE_HTML) and use no DOM and no globals.
"""

from __future__ import annotations

import json
import shutil
import subprocess

import pytest

from pi_app.web.teleop import _DRIVE_HTML

NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="node is not installed")


def _pure_src() -> str:
    a = _DRIVE_HTML.index("/* PURE:begin")
    b = _DRIVE_HTML.index("/* PURE:end */")
    return _DRIVE_HTML[a:b]


def run_js(body: str):
    src = _pure_src() + "\nconst __r = (function(){" + body + "})();\n" \
        "process.stdout.write(JSON.stringify(__r));\n"
    out = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=20)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


def push_all(frames):
    """frames: list of message dicts; returns the queue's kinds and lines."""
    return run_js(
        "var q = [];"
        "var fs = %s;" % json.dumps(frames) +
        "fs.forEach(function(o){ q = btQueuePush(q, {kind: btKind(o), line: JSON.stringify(o)}); });"
        "return q.map(function(i){ var o = JSON.parse(i.line); return [i.kind, o.seq]; });")


def test_kinds():
    r = run_js("return [btKind({type:'drive',left:0,right:0}), btKind({type:'drive',left:0.2,right:0}),"
               " btKind({type:'hb'}), btKind({type:'estop'}), btKind({type:'disarm'})];")
    assert r == ["neutral", "drive", "hb", "estop", "disarm"]


def test_newer_drive_replaces_queued_drive_and_hb_replaces_hb():
    q = push_all([
        {"type": "drive", "left": 0.5, "right": 0.5, "seq": 1},
        {"type": "hb", "seq": 2},
        {"type": "drive", "left": 0.6, "right": 0.6, "seq": 3},
        {"type": "hb", "seq": 4},
        {"type": "drive", "left": 0.7, "right": 0.7, "seq": 5},
    ])
    assert q == [["hb", 4], ["drive", 5]]


def test_the_release_neutral_is_never_dropped_and_clears_older_forward():
    frames = [{"type": "drive", "left": 0.9, "right": 0.9, "seq": i} for i in range(1, 20)]
    frames.append({"type": "drive", "left": 0, "right": 0, "seq": 20})   # release
    q = push_all(frames)
    assert q == [["neutral", 20]]
    # A forward after the release queues behind it; the neutral stays.
    frames.append({"type": "drive", "left": 0.4, "right": 0.4, "seq": 21})
    assert push_all(frames) == [["neutral", 20], ["drive", 21]]


def test_estop_disarm_and_page_hide_neutral_always_get_through():
    frames = []
    seq = 0
    for _ in range(30):   # a long stall: the page keeps sending
        seq += 1; frames.append({"type": "hb", "seq": seq})
        seq += 1; frames.append({"type": "drive", "left": 0.8, "right": 0.8, "seq": seq})
    seq += 1; frames.append({"type": "estop", "seq": seq})
    seq += 1; frames.append({"type": "disarm", "seq": seq})
    seq += 1; frames.append({"type": "drive", "left": 0, "right": 0, "seq": seq})   # page hide
    for _ in range(30):
        seq += 1; frames.append({"type": "hb", "seq": seq})
        seq += 1; frames.append({"type": "estop", "seq": seq})   # the repeat
    kinds = [k for k, _ in push_all(frames)]
    assert "estop" in kinds and "disarm" in kinds and "neutral" in kinds
    assert "drive" not in kinds          # the forward frames were superseded
    assert len(kinds) <= 7               # at most one of each kind


def test_link_view_down_when_no_status_for_a_second():
    r = run_js(
        "return ["
        " linkView(5000, 4500, 0, 0),"      # Wi-Fi status 0.5 s ago
        " linkView(5000, 4500, 4800, 0),"   # both
        " linkView(5000, 0, 4800, 0),"      # Bluetooth only
        " linkView(5000, 3900, 3000, 0),"   # nothing for over 1 s: down, overlay
        " linkView(1500, 0, 0, 0)"          # page just loaded: down, no overlay yet
        "];")
    assert [v["name"] for v in r] == ["WIFI", "WIFI+BT", "BT", "LINK DOWN", "LINK DOWN"]
    assert [v["connected"] for v in r] == [True, True, True, False, False]
    assert r[3]["overlay"] is True and r[4]["overlay"] is False


def test_indicator_no_longer_trusts_an_open_socket():
    # The old fallback ("LINK UP" while a silent link stayed open) is gone.
    assert "'LINK UP'" not in _DRIVE_HTML.split("/* PURE:end */")[1]
    assert "connected = wsOpen ||" not in _DRIVE_HTML


def test_status_counter_take_rule():
    r = run_js(
        "return ["
        " scTake(5, null, 0, 1000),"        # first counter
        " scTake(6, 5, 900, 1000),"         # newer
        " scTake(4, 5, 900, 1000),"         # older (a slow link's late status)
        " scTake(0, 65535, 900, 1000),"     # wrap: newer
        " scTake(65535, 0, 900, 1000),"     # wrap: older
        " scTake(3, 40000, 100, 1500),"     # held one too old (robot restarted)
        " scTake(undefined, 5, 900, 1000)"  # status without a counter
        "];")
    assert r == [True, True, False, True, False, True, False]


def test_arm_ready_needs_a_recent_status():
    r = run_js("return [armReady(1000, 0), armReady(1000, 900), armReady(2000, 900)];")
    assert r == [False, True, False]
