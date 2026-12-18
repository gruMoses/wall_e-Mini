"""Tests for tools/oak_usb_capture (decode.py on a synthetic usbmon pcap,
and the pure helpers of watcher.py)."""

import gzip
import importlib.util
import io
import os
import struct
import sys
import tempfile
import time
import unittest

_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "tools", "oak_usb_capture")


def _load(name):
    spec = importlib.util.spec_from_file_location("oakcap_" + name, os.path.join(_DIR, name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # dataclasses need the module registered
    spec.loader.exec_module(mod)
    return mod


decode = _load("decode")
watcher = _load("watcher")

BUS, DEV = 4, 9
T0 = 1797600000.0


def xhdr(ev_id, typ, sid, size=0, name="__x_3_depth", flags=1):
    nm = name.encode().ljust(52, b"\0")
    return struct.pack("<ii52sIIIIII", ev_id, typ, nm, 0, 100, 0, sid, size, flags)


class PcapBuilder:
    """usbmon records, link type 220 (64-byte header), snaplen 160."""

    def __init__(self, snaplen=160, linktype=220):
        self.snap = snaplen
        self.lt = linktype
        self.recs = []
        self.urb = 0x1000

    def _rec(self, ts, kind, ep, status, length, data):
        flag_data = 0 if data else ord("<")
        hlen = 64 if self.lt == 220 else 48
        cap = data[: max(0, self.snap - hlen)]
        hdr = struct.pack("<QcBBBHcBqiiII", self.urb, kind.encode(), 3, ep, DEV, BUS,
                          b"-", flag_data, int(ts), int((ts % 1) * 1e6), status, length, len(cap))
        hdr += b"\0" * (hlen - len(hdr))
        pkt = hdr + cap
        self.recs.append((ts, pkt, hlen + len(data)))

    def out(self, ts, data, status=0):
        """host->device bulk transfer: data in the submission."""
        self.urb += 1
        self._rec(ts, "S", 0x01, -115, len(data), data)
        self._rec(ts + 0.0001, "C", 0x01, status, len(data), b"")

    def inn(self, ts, data, status=0, req=1024 * 1024):
        """device->host bulk transfer: data in the completion."""
        self.urb += 1
        self._rec(ts, "S", 0x81, -115, req, b"")
        self._rec(ts + 0.0001, "C", 0x81, status, len(data) if status == 0 else 0,
                  data if status == 0 else b"")

    def bytes(self):
        b = io.BytesIO()
        b.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, self.snap, self.lt))
        for ts, pkt, orig in sorted(self.recs, key=lambda r: r[0]):
            b.write(struct.pack("<IIII", int(ts), int(round((ts % 1) * 1e6)), len(pkt), orig))
            b.write(pkt)
        return b.getvalue()


def device_message(p, ts, dev_id, host_id, sid, size, name="__x_3_depth", payload=None):
    """One device->host message: WRITE_REQ + data, host WRITE_RESP, then the
    host's release READ_REL_REQ and the device's READ_REL_RESP."""
    p.inn(ts, xhdr(dev_id, 0, sid, size, name))
    p.inn(ts + 0.001, payload if payload is not None else b"\xab" * size)
    p.out(ts + 0.002, xhdr(dev_id, 8, sid, size, name))
    p.out(ts + 0.003, xhdr(host_id, 2, sid, size, name))
    p.inn(ts + 0.004, xhdr(host_id, 10, sid, size, name))


class DecodeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.tmp.cleanup()

    def _write(self, p, gz=False, name="ring_00.pcap"):
        path = os.path.join(self.tmp.name, name + (".gz" if gz else ""))
        data = p.bytes()
        if gz:
            with gzip.open(path, "wb") as fh:
                fh.write(data)
        else:
            with open(path, "wb") as fh:
                fh.write(data)
        return path

    def _run(self, p, **kw):
        path = self._write(p, **kw)
        urbs = decode.read_inputs([path])
        events, errors = decode.decode(urbs)
        anomalies = decode.match(events, urbs[0].ts, urbs[-1].ts)
        return urbs, events, errors, anomalies

    def test_clean_traffic_has_no_anomalies(self):
        p = PcapBuilder()
        for i in range(50):
            device_message(p, T0 + i * 0.1, 500 + i, 9000 + i, 3, 2000)
        _, events, errors, anomalies = self._run(p, gz=True)
        self.assertEqual(errors, [])
        self.assertEqual(anomalies, [])
        self.assertEqual(len(events), 200)  # 4 headers per message
        self.assertEqual({e.type_name for e in events},
                         {"WRITE_REQ", "WRITE_RESP", "READ_REL_REQ", "READ_REL_RESP"})

    def test_data_of_84_bytes_after_write_req_is_not_a_header(self):
        p = PcapBuilder()
        fake = xhdr(777, 10, 3)  # looks exactly like a READ_REL_RESP
        device_message(p, T0 + 5, 1, 2, 3, 84, payload=fake)
        _, events, _, anomalies = self._run(p)
        self.assertNotIn(777, [e.id for e in events])
        self.assertEqual(anomalies, [])

    def test_wrong_id_response_is_flagged_with_the_pending_request(self):
        p = PcapBuilder()
        for i in range(30):
            device_message(p, T0 + i * 0.1, 500 + i, 9000 + i, 3, 2000)
        t = T0 + 5.0
        p.inn(t, xhdr(600, 0, 3, 100))
        p.inn(t + 0.001, b"\0" * 100)
        p.out(t + 0.002, xhdr(600, 8, 3, 100))
        p.out(t + 0.003, xhdr(9100, 2, 3, 100))          # host asks with id 9100
        p.inn(t + 0.004, xhdr(9099, 10, 3, 100))         # device answers id 9099
        for i in range(30):
            device_message(p, t + 1 + i * 0.1, 700 + i, 9200 + i, 5, 50, name="__x_0_1")
        _, events, _, anomalies = self._run(p)
        self.assertEqual(len(anomalies), 2)
        bad = [e for e in events if e.id == 9099 and e.type == 10][0]
        self.assertIn("NO REQUEST", bad.note)
        self.assertIn("9100", bad.note)  # the pending request is shown
        req = [e for e in events if e.id == 9100][0]
        self.assertIn("NO response", req.note)

    def test_duplicate_response_is_flagged(self):
        p = PcapBuilder()
        for i in range(30):
            device_message(p, T0 + i * 0.1, 500 + i, 9000 + i, 3, 2000)
        p.inn(T0 + 3.05, xhdr(9029, 10, 3, 2000))  # second reply to id 9029
        _, events, _, anomalies = self._run(p)
        self.assertEqual(len(anomalies), 1)
        self.assertIn("DUPLICATE", anomalies[0])

    def test_reused_request_id_is_flagged(self):
        p = PcapBuilder()
        for i in range(30):
            device_message(p, T0 + i * 0.1, 500 + i, 9000 + i, 3, 2000)
        device_message(p, T0 + 3.5, 600, 9010, 3, 2000)  # host id 9010 again
        for i in range(30):
            device_message(p, T0 + 4 + i * 0.1, 700 + i, 9300 + i, 3, 2000)
        _, _, _, anomalies = self._run(p)
        self.assertEqual(len(anomalies), 1)
        self.assertIn("REUSED", anomalies[0])

    def test_response_at_capture_start_is_not_flagged(self):
        p = PcapBuilder()
        p.inn(T0, xhdr(42, 10, 3))  # its request is before the capture
        for i in range(30):
            device_message(p, T0 + 0.5 + i * 0.1, 500 + i, 9000 + i, 3, 10)
        _, _, _, anomalies = self._run(p)
        self.assertEqual(anomalies, [])

    def test_usb_errors_reported(self):
        p = PcapBuilder()
        device_message(p, T0, 1, 2, 3, 10)
        p.inn(T0 + 1, b"", status=-71)
        _, _, errors, _ = self._run(p)
        self.assertEqual([e.status for e in errors], [-71])

    def test_link_type_189_and_report_runs(self):
        p = PcapBuilder(linktype=189)
        for i in range(30):
            device_message(p, T0 + i * 0.1, 500 + i, 9000 + i, 3, 2000)
        p.inn(T0 + 3.05, xhdr(9029, 10, 3, 2000))
        path = self._write(p)
        out = io.StringIO()
        self.assertEqual(decode.report([self.tmp.name], None, 1.0, out=out), 0)
        text = out.getvalue()
        self.assertIn("DUPLICATE", text)
        self.assertIn("READ_REL_RESP", text)
        self.assertTrue(os.path.exists(path))

    def test_snaplen_160_keeps_the_whole_header(self):
        self.assertGreaterEqual(160 - 64, decode.XLINK_HEADER_SIZE)


class WatcherHelperTests(unittest.TestCase):
    def test_triggers(self):
        self.assertTrue(watcher.is_trigger(
            "F: [global] [ 302153] [Scheduler00Thr] dispatcherResponseServe:923\tno request for this response: XLINK_READ_REL_RESP 1"))
        self.assertTrue(watcher.is_trigger(
            "OAK IMU stream stalled: no IMU message for 10.0 s (depth age 0.0 s); restarting the OAK session (1 in the last 15 min)"))
        self.assertFalse(watcher.is_trigger("OAK IMU samples stale (age=0.51s > 0.50s)"))

    def test_parse_unix_line(self):
        ts, text = watcher.parse_unix_line("1797600000.123456 walle run_main.sh[1]: hello")
        self.assertAlmostEqual(ts, 1797600000.123456)
        self.assertEqual(text, "walle run_main.sh[1]: hello")
        self.assertEqual(watcher.parse_unix_line("-- No entries --")[0], None)

    def test_select_ring_files_and_caps(self):
        with tempfile.TemporaryDirectory() as d:
            now = time.time()
            paths = []
            for i, age in enumerate((600, 100, 10)):
                p = os.path.join(d, f"ring.pcap{i}")
                open(p, "wb").write(b"x" * 1000)
                os.utime(p, (now - age, now - age))
                paths.append(p)
            self.assertEqual(watcher.select_ring_files(paths, now, 180), paths[1:])
            out = os.path.join(d, "out")
            os.makedirs(os.path.join(out, "a"))
            self.assertTrue(watcher.may_save(out, max_events=2)[0])
            os.makedirs(os.path.join(out, "b"))
            self.assertFalse(watcher.may_save(out, max_events=2)[0])
            open(os.path.join(out, "a", "big"), "wb").write(b"x" * 2_000_000)
            ok, why = watcher.may_save(out, max_events=10, max_total_mb=1)
            self.assertFalse(ok)
            self.assertIn("MB", why)

    def test_runlog_window(self):
        with tempfile.NamedTemporaryFile("wb", delete=False) as fh:
            for ts in (100.0, 150.5, 200.0, 260.0):
                fh.write(b'{"type": "slow", "ts": %.3f, "x": 1}\n' % ts)
            name = fh.name
        try:
            lines = watcher.runlog_window(name, 150.0, 210.0)
            self.assertEqual(len(lines), 2)
        finally:
            os.unlink(name)


if __name__ == "__main__":
    unittest.main()
