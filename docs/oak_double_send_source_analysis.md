# One READ_REL_REQ on the wire twice: root cause (2026-12-18)

> Written 2026-12-18 by an Opus agent from the XLink and libusb sources and the capture of 2026-12-17 22:22:08. Checked afterwards on the robot: depthai 3.6.1 loads its own bundled libusb, `depthai.libs/libusb1-82384abc.0.so`, version 1.0.26.11748 (the system libusb is 1.0.26.11724; Debian 12 offers nothing newer). The count of byte-identical host headers was re-run: 1 in 32,310. The libusb race itself is an inference from the source; it was not seen in the act. Summary and status: `docs/oak_disconnect_root_cause.md` section 14.


Source-reading only. Nothing was run on the robot; nothing was posted.

## 0. Answer in short

- The duplicate is not made by the XLink dispatcher. It is made **below** it: one call to
  `dispatcherEventSend` produced two USB transfers. Proof from the capture: both copies carry the
  same host send timestamp to the nanosecond (`969699.224641247`), and `dispatcherEventSend`
  writes a fresh `steady_clock` stamp into the header on every call.
- The only code that can send the same buffer twice inside one `dispatcherEventSend` is the
  loop in XLink's `usb_write()`: it resends when `libusb_bulk_transfer()` returns 0 (success)
  with `transferred == 0`. The second URB is the full 84 bytes, so `transferred` was exactly 0.
- libusb 1.0.26 (the Luxonis fork pinned by depthai 3.6.1, and still by 3.13.0) has a data race
  in its synchronous transfer path: the thread that reaps a completion (here, almost always the
  XLink `EventRead` thread, which sits in a blocking IN transfer) sets the caller's `completed`
  flag without any lock or barrier. On ARM (Pi 5) the caller can see `completed == 1` before it
  sees `status` and `actual_length`, and read the values from `calloc`: status 0
  (`LIBUSB_TRANSFER_COMPLETED`) and length 0. That gives exactly "rc 0, transferred 0", and
  `usb_write` sends the header again. Upstream libusb fixed this race in 1.0.27 (commit
  `c5aec6bd`, issue #1263, PR #1267). No depthai release has that fix.
- Device side: the second release subtracts the packet count and byte count a second time.
  Both are `uint32_t`; with one packet in flight they wrap to about 4 billion, the stream then
  always reads "full", and the camera's next write on that stream blocks for ever. Other streams
  are not affected. The host's `F: no request for this response` line is a harmless side effect
  of the second answer; the host thread was already woken by the first one.

Confidence: host mechanism about 85 %; device mechanism about 85 % (the device firmware is
closed, the reading is from the same XLink source).

---

## 1. Version check

- depthai-core `v3.6.1`, `cmake/depthaiDependencies.cmake` lines 186-191: XLink
  `GIT_TAG f001d710be6a4010db913510da08caaa3a58466c`. Confirmed; all XLink line numbers below are at this commit.
- depthai-core `v3.6.1`, `cmake/ports/libusb/portfile.cmake`: `luxonis/libusb` at
  `d631db2d91ce72f79ac296e3ff724eee98ad0c46` (branch `cmake-android-mainline`), `version.h`
  says **libusb 1.0.26**. Built as a shared library.
- depthai-core `v3.6.1`, `src/xlink/XLinkStream.cpp` lines 163 and 186: output queues read with
  `XLinkReadMoveData`, which calls `XLinkReleaseData` (one `READ_REL_REQ` per packet).

## 2. Question 1: how one READ_REL_REQ goes out twice

### 2.1 What the capture shows (raw URB level, read from the saved pcap)

I parsed the ring files in `20261217_222208/` with the decoder's pcap reader and printed every
URB, submit (S) and completion (C), with the header's own send timestamp (`tsecMsb:tsecLsb.tnsec`).

```
22:22:08.939380 S urb=..1e1c0 ep=0x01 len=84  id=300093 READ_REL_REQ s=8 t=969699.224580411
22:22:08.939404 C urb=..1e1c0 ep=0x01 st=0 len=84
22:22:08.939441 S urb=..1edc0 ep=0x01 len=84  id=300094 READ_REL_REQ s=6 t=969699.224641247
22:22:08.939468 C urb=..1edc0 ep=0x01 st=0 len=84          <- first copy completed, 84 bytes, no error
22:22:08.939487 S urb=..1ff00 ep=0x01 len=84  id=300094 READ_REL_REQ s=6 t=969699.224641247   <- SAME stamp
22:22:08.939529 C urb=..1ff00 ep=0x01 st=0 len=84
22:22:08.939826 C ep=0x81 st=0 len=84  id=300094 READ_REL_RESP s=6 t=1320.768529355
22:22:08.939908 C ep=0x81 st=0 len=84  id=300094 READ_REL_RESP s=6 t=1320.768596784   <- device answered both, each with its own stamp
```

Facts from this:
- Two separate URBs (different URB addresses), so two separate submissions from user space. The kernel did not repeat anything.
- The first URB completed with status 0 and the full 84 bytes.
- The second URB was submitted 19 µs after the first completed, with the full 84 bytes again.
- Both copies carry the identical host timestamp to the nanosecond. Consecutive host sends
  differ by about 60 µs (`...224580411` then `...224641247`).
- In the whole capture (146 s, 32 310 host header submits), this is the only pair of
  byte-identical host headers. No device header repeats.

### 2.2 The send path in the source

- `XLinkDispatcher.c` `sendEvents()`, line 1243: the scheduler calls `glControlFunc->eventSend(toSend, ...)`, which is
  `dispatcherEventSend` (`XLinkDevice.c` line 109).
- `XLinkDispatcherImpl.c` `dispatcherEventSend()`, lines 306-319: takes `getMonotonicTimestamp(&stime)`
  (`XLinkTime.cpp` line 5, `std::chrono::steady_clock`, nanoseconds), writes it into
  `event->header.tsecLsb/tsecMsb/tnsec`, then calls `XLinkPlatformWrite(&event->header, 84)` once.
- `PlatformData.c` line 93: `usbPlatformWrite()`; `usb_host.cpp` line 1404: `usb_write(usbHandle, data, size, USB_VSC_ENDPOINT_OUT)`.
- `usb_host.cpp` `usb_write()`, lines 1225-1239:

```c
while(size > 0) {
    int bt, ss = (int)size;
    ...
    int rc = libusb_bulk_transfer(f, ep, (unsigned char *)data, ss, &bt, XLINK_USB_DATA_TIMEOUT);
    if(rc) return rc;
    data = (char *)data + bt;
    size -= bt;          // bt == 0  ->  size unchanged  ->  same 84 bytes sent again
}
```

`XLINK_USB_DATA_TIMEOUT` is 0 (no timeout, line 68). There is no other caller of
`XLinkPlatformWrite` for a header, and no other place where a header buffer is written without
a fresh stamp. A second `dispatcherEventSend` would have carried a new stamp about 46 µs later.
So the duplicate came from this loop, with `rc == 0` and `bt == 0`.

### 2.3 Why libusb 1.0.26 can return rc 0 with transferred 0

`luxonis/libusb` `d631db2d`, `libusb/sync.c`:
- `do_sync_bulk_transfer()` lines 169-200: `libusb_alloc_transfer()` (zeroed with `calloc`,
  `io.c` line 1303) -> submit -> `sync_transfer_wait_for_completion()` -> `*transferred = transfer->actual_length;`
  -> `status == LIBUSB_TRANSFER_COMPLETED` (value 0) gives `r = 0`.
- `sync_transfer_cb()` lines 35-41: `*completed = 1;` with no lock and no barrier.
- `sync_transfer_wait_for_completion()` lines 43-64: `while (!*completed)` read with no lock.
- `io.c` `usbi_handle_transfer_completion()` lines 1712-1716: `transfer->status = status;
  transfer->actual_length = itransfer->transferred;` then `transfer->callback(transfer)`,
  with no lock held around the callback.
- `io.c` `libusb_handle_events_timeout_completed()` lines 2369-2372: the waiter checks
  `*completed` under the event-waiters lock, but the completing thread does not hold that lock
  in 1.0.26, so the lock orders nothing.

XLink has two threads in libusb on the same context: `EventRead00Thr` sits in a blocking IN
transfer with no timeout, so it is nearly always the thread that holds the event lock and reaps
completions; `Scheduler00Thr` sends, and waits as an "event waiter" for its OUT transfer. So the
scheduler's OUT completions are normally reaped and signalled by the other thread: the racy case.

On x86 the stores become visible in program order, so this race is mostly harmless there. On
ARMv8 (Pi 5, Cortex-A76) stores to different addresses can become visible out of order and loads
can be reordered. The scheduler thread can see `completed == 1` and still read the zeroed `status`
(0 = COMPLETED) and `actual_length` (0). Result: `rc = 0`, `bt = 0`, and `usb_write` resubmits.

Upstream libusb fixed the race in **1.0.27** (2024-01-31, ChangeLog: "Fix sync transfer
completion race and use-after-free"):
- commit https://github.com/libusb/libusb/commit/c5aec6bd67 (holds the event-waiters lock
  while the callback runs, and sets `completed` last in `sync_transfer_cb`)
- issue https://github.com/libusb/libusb/issues/1263 (crash, Windows, 3 threads in `libusb_bulk_transfer`)
- PR https://github.com/libusb/libusb/pull/1267 (the PR text says the old code relied "on the
  order of operations on memory", "which is not guaranteed by the language")

The upstream issue was found as a use-after-free crash; nobody there names the "rc 0 /
transferred 0" outcome. That outcome is my inference from the same race.

Remaining doubt (inference): upstream master still reads `*completed` without a lock in the
`while` condition of `sync_transfer_wait_for_completion`. With the 1.0.27 fix the window is much
smaller, but I do not think it is zero on ARM. A watertight fix uses an acquire load and a
release store on `completed` (or XLink's own async transfer with a mutex).

### 2.4 Paths ranked

| Rank | Path | For | Against | Confidence |
|---|---|---|---|---|
| 1 | libusb 1.0.26 sync completion race on ARM -> `rc 0, bt 0` -> `usb_write` loop resends (sections 2.2, 2.3) | Same ns stamp; second URB is the full 84 bytes (so bt was exactly 0, not short); 19 µs after the first completion (same thread, no scheduler pass); no error anywhere; the link survives; known upstream race in exactly this code; ARM host | Not reproduced; libusb race inferred from source, not caught in the act | about 85 % |
| 2 | XLink dispatcher sends the same queue slot twice (`getNextQueueElemToProc` / `searchForReadyEvent` picking an already-sent slot; `dispatcherRequestServe` else-branch leaving a slot `EVENT_ALLOCATED`, `XLinkDispatcher.c` lines 890-891 and 1232) | The else-branch really would leave a sent slot re-sendable | A second pass re-runs `dispatcherEventSend`, which would re-stamp the header; the stamps are identical. `READ_REL_REQ` always gets ACK in `dispatcherLocalEventGetResponse` (`XLinkDispatcherImpl.c` line 460), so the else-branch cannot fire for it | under 3 % |
| 3 | API layer calls `XLinkReleaseData` twice | - | Each call goes through `createUniqueID()` (`XLinkDispatcher.c` line 382): a new id; the ids are identical | under 1 % |
| 4 | Kernel / xHCI / usbmon repeats a transfer | - | Two different URB addresses = two user-space submits; the kernel does not clone URBs | under 1 % |
| 5 | Some other libusb route (cancel-and-retry in `sync_transfer_wait_for_completion`) | - | That route ends in `LIBUSB_ERROR_IO`, so `usb_write` returns an error and the scheduler resets the whole link (`XLinkDispatcher.c` lines 1243-1250); the link stayed up | under 5 % |

What in a capture tells them apart (already used): rank 1 gives identical header stamps and a
full-size resubmit within tens of µs of a good completion; rank 2 gives a new stamp; rank 4 gives
one URB address. The id gaps (1 to 4) are not a clue: they are the local `READ_REQ` events
(`localServe`, never on the wire) taking ids from the same counter, 1 per packet read plus the
release.

### 2.5 A prediction for the "silent" faults (inference, not checked)

The same race hits IN transfers on the reader thread when another thread reaps them. Then
`usb_read()` (`usb_host.cpp` lines 1208-1222) sees `bt = 0`, reads again into the same buffer,
and the 84-byte header that already arrived is overwritten and lost. If the lost header is a
`READ_REL_RESP`, the host thread waiting on that release is never woken, the stream stops, and
no `F:` line is printed. That fits the 3 of 22 faults without the line. A capture of a silent fault
should show the device's `READ_REL_RESP` on the wire and the host never acting on it.
(The reader thread is usually the event handler itself, so this variant should be rarer than the
OUT one, as observed: 3 against 19.)

## 3. Question 2: why a double release kills that one stream on the camera

Source (XLink `f001d710`, the device runs the server side of the same code; the firmware
`358472a9` is closed, so its copy is not verified):
- `XLinkStream.h` lines 28-30: `uint32_t remoteFillLevel; uint32_t localFillLevel; uint32_t remoteFillPacketLevel;`
- Device write: `dispatcherLocalEventGetResponse`, `XLINK_WRITE_REQ`, `XLinkDispatcherImpl.c`
  lines 409-421: if `!isStreamSpaceEnoughFor()`, the event gets `block = 1, localServe = 1`
  (BLOCKED, not sent); else `remoteFillLevel += size; remoteFillPacketLevel++`.
- `isStreamSpaceEnoughFor()` lines 866-876: full when `remoteFillPacketLevel >= 64`
  (`XLINK_MAX_PACKETS_PER_STREAM`, `XLinkPublicDefines.h` line 29) or
  `remoteFillLevel + size > writeSize`.
- Host release received: `dispatcherRemoteEventGetResponse`, `XLINK_READ_REL_REQ`, lines 627-643:
  `remoteFillLevel -= event->header.size; remoteFillPacketLevel--;` with **no check** that a
  packet is outstanding, then `DispatcherUnblockEvent(-1, XLINK_WRITE_REQ, stream)` to wake a
  blocked writer.

In the capture, stream 6 had exactly one packet in flight (`WRITE_REQ 157279`, 363 bytes). First
release: 1 -> 0 packets, 363 -> 0 bytes. Second release: 0 -> 4 294 967 295 packets,
0 -> 4 294 966 933 bytes. From then on `isStreamSpaceEnoughFor()` is false for ever. The camera's
next IMU write on stream 6 is parked as BLOCKED. It can only be woken by another host release on
stream 6, and there is none, because the host holds no stream-6 packet. When unblocked anyway it
re-checks the same wrapped counter. So the stream is dead until the link is closed. Other streams
have their own counters and run on, exactly as captured.

Your guess was right, with one correction: it is the device's **remote** fill counters
(`remoteFillPacketLevel` and `remoteFillLevel`, what the camera thinks the host still holds),
and the writer is not stuck on a semaphore wait in the dispatcher but parked as a BLOCKED event
that nothing will unblock. The camera's writer thread waits on it.

If two or more packets were in flight at the duplicate, the counter would only end one too low:
no hang, the stream runs on (one more packet allowed in flight than designed). Such faults leave
no trace.

Host side: the first `READ_REL_RESP` matched the pending request and woke the host thread
(`dispatcherResponseServe`, `XLinkDispatcher.c` lines 896-921). The second found nothing pending
and printed the `F:` line (line 923). That line is a symptom, not the cause. Section 5 of
`docs/oak_disconnect_root_cause.md` ("The waiting thread is never woken") does not fit this
fault and should be corrected.

## 4. Question 3: fixed upstream?

**No.** Nothing in any depthai release up to the latest closes it.

| depthai-core | XLink pin | libusb pin (luxonis fork) | libusb version | has c5aec6bd fix |
|---|---|---|---|---|
| v3.6.1 (ours) | f001d710 | d631db2d | 1.0.26 | no |
| v3.7.1 - v3.11.0 | 05de4c0e | 745c272a | 1.0.26 | no |
| v3.12.0 - v3.12.2 | def3760e | 745c272a | 1.0.26 | no |
| v3.13.0 (latest, 2026-12-03) and `main` | a5b18b12 | 6a2cebf8 | 1.0.26 | no |

(Checked: each fork commit's `io.c` still calls `transfer->callback(transfer)` without the
waiters lock, and `version.h` says 1.0.26.)

- XLink `f001d710..a5b18b12`: 16 commits. None touches `usb_write()`; its loop is identical
  at `05de4c0e`, `def3760e`, `a5b18b12`, and on the branches `feat/usb-async-bulk-read`
  (`3a7a413f`, 2026-10-24) and `feat/xlink-pipelining-v3.10.0` (`b5ec9212`). `afe0e6d6` changes
  read chunk sizes only. `45c3339c` fixes a different bug (timed-out read).
- No check on the device side for a release with nothing outstanding, in any XLink version read.
- Issue trackers (GitHub search for `"no request for this response"` and `XLINK_READ_REL_RESP`
  in luxonis/XLink, depthai-core, depthai-python, depthai): no issue names a duplicate request
  or libusb. Hits are unrelated (crash logs, e.g. depthai-core #462, #621). Forum threads with the
  same line and no cause: https://discuss.luxonis.com/d/4994-error-xlink-read-rel-resp ,
  https://discuss.luxonis.com/d/5766-camera-disconnections (Jetson = ARM, fits),
  https://discuss.luxonis.com/d/5534-help-on-using-multiple-cameras . I did not search the
  forum's own search engine beyond these known threads.
- libusb upstream: fixed in 1.0.27 (see 2.3). Debian bookworm (Raspberry Pi OS) ships 1.0.26,
  so the system libusb is no better.

## 5. Question 4: what we can do without patching depthai or XLink

1. **Swap in a newer libusb (best lever, needs a check first).** The port builds libusb as a
   shared library, so the wheel most likely carries its own `libusb-1.0*.so` (under
   `depthai.libs/` or next to the extension). On the robot, run
   `ldd $(python3 -c "import depthai,os;print(depthai.__file__)") | grep usb` to see which file
   it loads. Build upstream libusb 1.0.29 or later (`--disable-udev` to match the port's
   `WITH_UDEV=OFF`) and put it in place of that file (keep the old one). The C ABI is stable across
   1.0.x; the Luxonis fork's changes are Android/Windows/macOS only. This removes the known race;
   per 2.3 a much smaller window may remain. Not verified: that depthai 3.6.1 starts with it.
   Kevin's call; it changes a library on the robot.
2. **Fewer USB transfers per second = proportionally fewer faults.** Each packet costs about five
   sync transfers (header and data in, WRITE_RESP and READ_REL_REQ out, READ_REL_RESP in).
   The IMU stream at about 50 packets a second is the cheapest to cut: raise the IMU node's
   `setBatchReportThreshold` (with `setMaxBatchReports` at least as high) so it sends, for
   example, 5 reports per packet (10 packets a second). Packets then arrive 5 times further
   apart (about 100 ms), so check what the heading and ZUPT code need first. Drop the RGB preview stream when no one is viewing.
   This lowers the rate; it does not fix the bug.
3. **Faster recovery.** The `F: ... no request for this response: XLINK_READ_REL_RESP` line is an
   exact, immediate signal of this fault (the stream is certainly dead from that moment). Restart
   the OAK session on that line instead of waiting for the 6 s stall watchdog. Keep the watchdog for
   the silent variant (2.5).
4. **No environment variable or XLink setting fixes it.** `XLINK_LEVEL` only changes logging.
   There is no XLink option to use async USB writes or a different read call: every depthai read
   (`XLinkReadMoveData`, `XLinkReadData` + `XLinkReleaseData`) ends in the same `usb_write` of a
   `READ_REL_REQ`, and every write in `usb_write` too. Fewer host threads does not help: the two
   XLink threads (`Scheduler00Thr`, `EventRead00Thr`) are the race, and they are internal.
   Pinning both to one CPU core would in theory remove the cross-core reordering, but it is
   not exposed and would slow the link; not recommended.

## 6. Question 5: draft bug report for Luxonis (text only, NOT posted)

**Title:** XLink sends one READ_REL_REQ twice (libusb 1.0.26 sync-transfer race on ARM); device fill counter wraps and the stream stops for good

**Body:**

Environment: Raspberry Pi 5 (aarch64), OAK-D Lite over USB 3, depthai 3.6.1 (XLink `f001d710`,
libusb fork `d631db2d` = libusb 1.0.26), device firmware `358472a9`. Also checked: depthai 3.13.0
still pins libusb 1.0.26 (`6a2cebf8`) and the same `usb_write()`.

Symptom: about once per 35 h of running, one output stream (IMU, depth or RGB/NN at different
times) stops for good while every other stream runs on. The host prints
`F: [global] [Scheduler00Thr] dispatcherResponseServe:923 no request for this response: XLINK_READ_REL_RESP 1`.
22 occurrences in 5 weeks; no USB error in the kernel; same rate at USB 2 and USB 3 and with
three different cables.

usbmon capture of one fault (2026-12-17 22:22:08, XLink headers on bulk EP 1, header send
timestamp in the last column):
```
S  ep=0x01 id=300094 READ_REL_REQ stream=6 size=363  t=969699.224641247
C  ep=0x01 status=0 len=84
S  ep=0x01 id=300094 READ_REL_REQ stream=6 size=363  t=969699.224641247   (new URB, 19 us later)
C  ep=0x01 status=0 len=84
C  ep=0x81 id=300094 READ_REL_RESP stream=6
C  ep=0x81 id=300094 READ_REL_RESP stream=6                              (host logs the F: line)
```
After this the device never sends another WRITE_REQ on stream 6.

Analysis:
1. Both copies have the identical nanosecond timestamp, which `dispatcherEventSend()` sets fresh
   on every call. So one `dispatcherEventSend()` produced two URBs. The only loop that can do that
   is `usb_write()` (`src/pc/protocols/usb_host.cpp`), which resends when
   `libusb_bulk_transfer()` returns 0 with `transferred == 0`.
2. libusb 1.0.26 sets the sync transfer's `completed` flag from the event-handling thread (here
   `EventRead00Thr`) with no lock or barrier (`sync_transfer_cb`, `usbi_handle_transfer_completion`).
   On ARM the waiting thread (`Scheduler00Thr`) can see `completed == 1` before `status` and
   `actual_length`, and read the zeroed values from `calloc`: status 0 (COMPLETED) and length 0.
   Upstream fixed this race in libusb 1.0.27 (commit c5aec6bd67, issues #1263 / #1267).
3. The device handles both releases: `dispatcherRemoteEventGetResponse` / `XLINK_READ_REL_REQ`
   decrements `remoteFillLevel` and `remoteFillPacketLevel` (both `uint32_t`) with no check that a
   packet is outstanding. With one packet in flight both wrap, `isStreamSpaceEnoughFor()` is false
   for ever, and the next device write on that stream stays BLOCKED.

Suggested fixes:
- Update the libusb fork to 1.0.27 or later (contains c5aec6bd), or apply that commit. Even then,
  consider an acquire load / release store on `completed`, since `sync_transfer_wait_for_completion`
  still reads it unlocked.
- In `usb_write()` / `usb_read()`, treat `rc == 0 && bt == 0` for a non-zero length as an error
  (or log it) instead of silently resending / re-reading.
- In XLink (host and device), ignore a `READ_REL_REQ` / `READ_REL_SPEC_REQ` when
  `remoteFillPacketLevel == 0` and log it, so one stray release cannot kill a stream.
- Optionally: drop duplicate request ids in `dispatcherEventReceive` (the commented-out
  "duplicate ID detection" in `XLinkDispatcherImpl.c` lines 366-371).

We can share the pcap (header-only, about 25 MB) on request.

## 7. Not verified

- The race was not observed inside libusb; it is inferred from the source plus the capture.
  A `LIBUSB_DEBUG` trace would change the timing and is too verbose for a 35 h fault.
- Which thread reaped the first URB is not visible in usbmon. "EventRead thread reaps,
  scheduler waits" is the normal pattern from the source, not a measurement.
- The device firmware's XLink copy is closed; section 3 reads the public source.
- Whether the depthai 3.6.1 wheel on the robot loads its bundled libusb or the system one
  (`ldd` check in section 5).
- That a drop-in libusb 1.0.27+ works with depthai 3.6.1.
- The silent-fault explanation (2.5) is a prediction, not seen in a capture.
- Forum search was limited to known threads; GitHub issue search covered the four Luxonis repos.

Scripts used (read the local capture only): `scripts/raw.py` (all URBs with header stamps in a
time window) and `scripts/dups.py` (byte-identical headers across the capture), both in this folder.
