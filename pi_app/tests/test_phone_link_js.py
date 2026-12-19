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


# -- fourth review: the BLE GATT scheduler (bleSchedule) -------------------------

def _sched(**kw):
    s = {"busy": False, "now": 1000, "lastRead": 0, "period": 200, "canRead": True,
         "canWrite": True, "kinds": [], "deferred": False, "lastOp": "write"}
    s.update(kw)
    return run_js("return bleSchedule(%s);" % json.dumps(s))


def test_ble_schedule_estop_goes_before_a_due_read_then_the_read():
    r = _sched(kinds=["hb", "drive", "estop"])
    assert r == {"op": "write", "idx": 2, "deferred": True}
    # The very next slot is the read, whatever is still queued.
    r = _sched(kinds=["hb", "drive", "disarm"], deferred=True)
    assert r == {"op": "read", "idx": -1, "deferred": False}
    # A due read goes before ordinary frames.
    assert _sched(kinds=["hb", "drive"])["op"] == "read"
    # Not due: urgent first, then queue order.
    assert _sched(now=100, lastRead=0, kinds=["hb", "neutral", "disarm", "estop"])["idx"] == 3
    assert _sched(now=100, lastRead=0, kinds=["hb", "drive"])["idx"] == 0
    # Never two operations at once; no write before authentication.
    assert _sched(busy=True, kinds=["estop"])["op"] == "none"
    assert _sched(canWrite=False, kinds=["estop"], now=100)["op"] == "none"
    # Never two reads in a row while frames wait (a read longer than the
    # period must not starve the heartbeat); then the read comes next.
    assert _sched(kinds=["hb"], lastOp="read") == {"op": "write", "idx": 0, "deferred": True}
    assert _sched(kinds=["hb"], lastOp="write", deferred=True)["op"] == "read"
    assert _sched(kinds=[], lastOp="read")["op"] == "read"


SIM = r"""
/* The page's BLE loop against a robot, 1 ms steps. Writes take wMs, reads
   rMs (a read needs two connection events). The page produces a heartbeat
   every 100 ms and a forward drive every 66 ms (always a queue to send);
   from pressAt it sends an E-STOP every 100 ms until a read shows the
   latch. The robot latches when the E-STOP write completes. */
function sim(wMs, rMs, pressAt, endAt) {
  var q = [], busy = false, doneAt = 0, op = null, deferred = false, lastRead = -1e9, lastOp = '';
  var writesDone = [];   /* completed writes */
  var reads = [], latched = false, latchAt = null, ackAt = null, estopWrites = [];
  var nextHb = 0, nextDrive = 0, nextEstop = pressAt, seq = 1;
  for (var t = 0; t <= endAt; t++) {
    if (busy && t >= doneAt) {
      busy = false;
      if (op.op === 'read') {
        reads.push(op.start);
        if (op.latched && ackAt == null) ackAt = t;
      } else if (op.kind === 'estop' && !latched) { latched = true; latchAt = t; }
      if (op.op === 'write') writesDone.push(t);
    }
    if (t >= nextHb) { q = btQueuePush(q, {kind: 'hb', seq: seq++}); nextHb += 100; }
    if (t >= nextDrive) { q = btQueuePush(q, {kind: 'drive', seq: seq++}); nextDrive += 66; }
    if (ackAt == null && t >= nextEstop) {
      q = btQueuePush(q, {kind: 'estop', seq: seq++}); estopWrites.push(t); nextEstop += 100;
    }
    var d = bleSchedule({busy: busy, now: t, lastRead: lastRead, period: 200, canRead: true,
                         canWrite: true, kinds: q.map(function (i) { return i.kind; }),
                         deferred: deferred, lastOp: lastOp});
    deferred = d.deferred;
    if (d.op !== 'none') lastOp = d.op;
    if (d.op === 'write') {
      var it = q.splice(d.idx, 1)[0];
      busy = true; doneAt = t + wMs; op = {op: 'write', kind: it.kind, start: t};
    } else if (d.op === 'read') {
      busy = true; doneAt = t + rMs; lastRead = t;
      op = {op: 'read', start: t, latched: null};
    }
    /* the robot serves the read in its second event: state at that moment */
    if (busy && op.op === 'read' && op.latched === null && t >= op.start + rMs / 2)
      op.latched = latched;
  }
  var gaps = [], wGaps = [];
  for (var i = 1; i < reads.length; i++) gaps.push(reads[i] - reads[i - 1]);
  for (var j = 1; j < writesDone.length; j++) wGaps.push(writesDone[j] - writesDone[j - 1]);
  return {maxGap: Math.max.apply(null, gaps), nReads: reads.length, latchAt: latchAt,
          writeMaxGap: wGaps.length ? Math.max.apply(null, wGaps) : 1e9,
          ackAt: ackAt, estopSends: estopWrites.length, qLeft: q.length};
}
"""


@pytest.mark.parametrize("w_ms,r_ms", [(10, 60), (30, 60), (50, 100), (100, 200),
                                       (100, 250)])
def test_ble_schedule_saturated_queue_still_reads_on_time(w_ms, r_ms):
    """Writes that take as long as the frame period keep the queue full for
    ever. Reads still come every READ_UP_MS (200), or as soon as the read
    in flight and at most two writes allow; heartbeats still go out too."""
    r = run_js(SIM + "return sim(%d, %d, 1e9, 10000);" % (w_ms, r_ms))
    bound = max(200 + w_ms + max(w_ms, r_ms), r_ms + 2 * w_ms)
    assert r["maxGap"] <= bound, r
    assert r["nReads"] >= 10000 // bound
    # The other way round: a slow read never shuts the frames out (two
    # reads never follow each other while frames wait).
    assert r["writeMaxGap"] <= r_ms + w_ms + 66, r   # 66: the queue may be empty


@pytest.mark.parametrize("w_ms,r_ms", [(10, 60), (50, 100), (100, 200)])
def test_ble_schedule_estop_is_acknowledged_under_a_full_queue(w_ms, r_ms):
    r = run_js(SIM + "return sim(%d, %d, 3000, 8000);" % (w_ms, r_ms))
    assert r["latchAt"] is not None and r["latchAt"] - 3000 <= 2 * max(w_ms, r_ms) + w_ms, r
    assert r["ackAt"] is not None, r
    # Acknowledged within about one read period after the latch, and the
    # repeats stop then.
    assert r["ackAt"] - r["latchAt"] <= 200 + 2 * max(w_ms, r_ms) + w_ms, r
    assert r["estopSends"] <= (r["ackAt"] - 3000) // 100 + 1


def test_ble_scheduler_is_wired_into_the_page():
    from pi_app.web.teleop import _DRIVE_HTML as H
    blk = H.split("/* BLE link (2026-12-17")[1].split("</script>")[0]
    assert "var d = bleSchedule({busy: slot.busy, now: now, lastRead: lastRead," in blk
    assert "queue.length < 2" not in blk          # the old starvation rule is gone
    assert "var READ_UP_MS = 200, READ_HS_MS = 100;" in blk


# -- final review: the one GATT slot across connections --------------------------

def test_ble_slot_late_completion_of_an_old_connection_frees_nothing():
    r = run_js("""
      var s = {busy: false, gen: 0, id: 0, since: 0};
      s = bleSlotTake(s, 1, 0);  var old = s.id;      /* gen 1: an op hangs */
      s = bleSlotFree(s);                              /* drop(): new connection */
      s = bleSlotTake(s, 2, 10); var cur = s.id;      /* gen 2: the LINK write */
      var a = bleSlotDone(s, 1, old).busy;             /* gen 1's op resolves now */
      var twice = bleSlotTake(s, 2, 11);               /* no second op meanwhile */
      var b = bleSlotDone(s, 2, cur).busy;             /* its own completion frees */
      return [a, twice, b];""")
    assert r == [True, None, False]


def test_ble_slot_timeout_frees_and_the_late_completion_is_ignored():
    r = run_js("""
      var s = bleSlotTake({busy: false, gen: 0, id: 0, since: 0}, 3, 1000);
      var hung = s.id;
      var e1 = bleSlotExpired(s, 1000 + BLE_OP_TIMEOUT_MS - 1);
      var e2 = bleSlotExpired(s, 1000 + BLE_OP_TIMEOUT_MS + 1);
      s = bleSlotFree(s);
      s = bleSlotTake(s, 3, 3000);
      var still = bleSlotDone(s, 3, hung).busy;        /* the hung op resolves late */
      return [e1, e2, still, BLE_OP_TIMEOUT_MS < 3000];""")
    assert r == [False, True, True, True]


def test_ble_first_read_after_reconnect_never_overlaps_the_link_write():
    """Page loop over the slot: connection 1 has a read in flight that hangs
    for 1 s; the page drops and reconnects (gen 2, read timer reset, LINK
    queued). The hung read resolves during gen 2. No read of gen 2 may start
    before the LINK write ended, and two operations never overlap."""
    r = run_js("""
      var slot = {busy: false, gen: 0, id: 0, since: 0}, gen = 1, lastRead = 0;
      var hsJob = null, inflight = [], log = [], hsPhase = 'auth';
      function start(kind, dur, t) {
        var g = gen, tk = bleSlotTake(slot, g, t);
        if (!tk) return;
        slot = tk; inflight.push({g: g, id: tk.id, end: t + dur, kind: kind, start: t});
      }
      for (var t = 0; t < 3000; t++) {
        inflight = inflight.filter(function (op) {
          if (t < op.end) return true;
          slot = bleSlotDone(slot, op.g, op.id);
          log.push({g: op.g, kind: op.kind, start: op.start, end: op.end});
          return false;
        });
        if (t === 100) start('read', 1000, t);          /* gen 1's read hangs */
        if (t === 300) {                                 /* drop() and reconnect */
          gen = 2; slot = bleSlotFree(slot); lastRead = 0; hsPhase = 'link';
          hsJob = {g: 2, dur: 80};
        }
        if (bleSlotExpired(slot, t)) slot = bleSlotFree(slot);
        if (gen === 1 && t < 300) continue;              /* gen 1: idle around the hung read */
        var d = bleSchedule({busy: slot.busy, now: t, lastRead: lastRead,
                             period: 100, canRead: hsPhase !== 'off', canWrite: false,
                             kinds: [], deferred: false, lastOp: '', hsPending: !!hsJob});
        if (d.op === 'hs') { start('link', hsJob.dur, t); hsJob = null; }
        else if (d.op === 'read') { lastRead = t; start('read', 60, t); }
      }
      var g2 = log.filter(function (o) { return o.g === 2; });
      var overlap = false;
      for (var i = 1; i < g2.length; i++) if (g2[i].start < g2[i - 1].end) overlap = true;
      return {first: g2[0], firstRead: g2.filter(function (o) { return o.kind === 'read'; })[0],
              overlap: overlap, n: g2.length};""")
    assert r["first"]["kind"] == "link" and r["first"]["start"] == 300
    assert r["firstRead"]["start"] >= r["first"]["end"]
    assert not r["overlap"] and r["n"] > 10


def test_ble_every_gatt_operation_goes_through_the_slot():
    from pi_app.web.teleop import _DRIVE_HTML as H
    blk = H.split("/* BLE link (2026-12-17")[1].split("</script>")[0]
    assert "busy = " not in blk
    assert "slot = bleSlotFree(slot); hsJob = null; lastRead = 0;" in blk   # drop()
    # The LINK write and the AUTH writes are slot jobs, started only by pump.
    assert "hsJob = {g: g, fn: function () {\n          return rx.writeValueWithResponse(link)" in blk
    assert "return writeSeq(bleAuthParts(PID, k.authHex), g)" in blk
    assert blk.count("runOp(") == 4   # definition + hs job + write + read
