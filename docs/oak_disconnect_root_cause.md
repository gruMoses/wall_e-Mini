# Why the camera drops: root-cause analysis (2026-12-17)

Read this before you change the OAK session code, the USB wiring, the camera power or the depthai version. `docs/oak_fast_recovery.md` has the recovery side.

## Answer

There are two different faults. Only one of them is a real fault.

1. **The real fault: one stream dies, the link stays up.** It happened 22 times in 779 h of camera time (2026-11-15 to 12-17), about once every 35 h. The USB link, the device and the other streams keep running. The kernel logs nothing at that moment. The fault sits inside the XLink protocol between depthai and the camera's firmware: a release reply arrives that matches no pending request, XLink drops it, and the stream thread waits for it for ever. This is shown in the source and fits every event. The first real capture (2026-12-17 22:22:08, section 14) shows who starts it: the host sent one release request twice, 46 µs apart, and the camera answered both. So the fault starts on the host (the Pi), not in the camera's firmware. The source work of 2026-12-18 puts it one layer below XLink: the USB library that depthai bundles (libusb 1.0.26) has a race on ARM that can report a finished send as "success, 0 bytes"; XLink's `usb_write` loop then sends the same 84 bytes again. libusb fixed that race in 1.0.27; no depthai release up to 3.13.0 has the fix. Likely, not proven: it rests on one capture and on reading the source (section 14, `docs/oak_double_send_source_analysis.md`). It is not the cable, not the USB speed, not heat and not power: the data contradict each of these.
2. **The other fault: the whole camera drops off the bus.** Five drops in the record match a moment when Kevin was working on the cable or right at the robot. For four of them, his own notes give the time to the second. No spontaneous drop of the whole camera is in the record.

The deciding experiment is a USB header capture on the camera's bus, kept in a ring until the next fault (section 7). It shows the request and reply IDs on the wire, and tells host from firmware. It caught its first fault on 2026-12-17 (section 14).

## 1. How the camera is wired and powered today

- OAK-D Lite (`1944301041EB087E00`) straight into a USB 3 port of the Pi 5 (`usb 4-1`, 5000M). There is no hub.
- Hub history:
  - On 2026-11-05 the Pi-to-hub cable got its 5 V wire cut ("hub VBUS cut"). This stopped the hub back-feeding the Pi. The hub then ran on its own supply from the pack.
  - On 11-13 the hub was removed (`docs/rc_arduino_gps_wiring.md`).
  - On 11-15 the camera moved to a Pi port for data and power (`docs/pi_power_architecture.md` 7).
- Power: the camera's 5 V comes from the Pi port. `usb_max_current_enable=1` is set in `config.txt`, which allows 1.6 A for all ports together. The camera declares 896 mA. The Arduino (CH340, `usb 3-2`) is the only other USB device.
- Cord history: old cords until 12-05 12:26. Then a 6 ft Tripp Lite U428-006, with ferrites from 12-08. Since 12-10 15:41, a 3 ft Tripp Lite with ferrites.
- USB speed: USB 2 (`max_usb_speed = "HIGH"`) until 12-08 11:00, USB 3 since.
- Software: depthai 3.6.1, XLink commit `f001d710`, device firmware commit `358472a9`, bootloader 0.0.28 (from the crash dump metadata). Kernel 6.12.34+rpt-rpi-2712.
- Settings: no XLink chunk size is set, and no depthai or XLink log level. Device watchdog: 1500 ms, initial delay 8000 ms (the depthai defaults, read from the crash dump). The camera's USB autosuspend is off (`power/control` = `on`).
- Pi power since the 12-06 boot: `throttled=0x0`, so there was no under-voltage, throttling or capping at any time (the flags stick). EXT5V reads 5.17 V now.

## 2. The real faults: one stream dies

Sources: the `wall-e` journal (from 2026-11-13), the kernel journal (`journalctl _TRANSPORT=kernel`), the run logs (from 12-10; these carry the OAK chip temperature every second). The test faults of 12-17 16:35-16:39 (software unplug) and the deploy restarts are left out.

"F" means depthai logged `dispatcherResponseServe:923 no request for this response: XLINK_READ_REL_RESP 1`. "silent" means the same picture without that line. "Age" is how long the device session had been up. Cord: O = old, 6 = 6 ft Tripp Lite, 3 = 3 ft Tripp Lite.

| # | Time (CST) | Stream | Log | Age h | USB | Cord | Robot | Chip °C | Kernel at the fault |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 11-15 14:58:22 | IMU | F | 1.7 | 2 | O | disarmed | - | nothing until the restart (+10 s) |
| 2 | 11-19 05:53:36 | IMU | silent | 57.1 | 2 | O | disarmed | - | nothing until the restart |
| 3 | 11-19 21:37:35 | IMU | F | 15.7 | 2 | O | disarmed | - | nothing until the restart |
| 4 | 11-22 03:11:59 | IMU | F | 53.6 | 2 | O | disarmed | - | nothing until the restart |
| 5 | 11-22 08:43:46 | depth | F | 5.5 | 2 | O | disarmed | - | nothing (no watchdog then; dead 25.6 h) |
| 6 | 11-25 20:51:38 | depth | F | 3.6 | 2 | O | disarmed | - | nothing (dead 11.8 h) |
| 7 | 11-26 21:33:33 | depth | F | 6.0 | 2 | O | disarmed | - | nothing until the restart |
| 8 | 11-30 00:23:35 | depth | F | 32.7 | 2 | O | disarmed | - | nothing until the restart |
| 9 | 11-30 06:21:31 | depth | F | 6.0 | 2 | O | disarmed, charging | - | nothing until the restart |
| 10 | 12-01 02:02:05 | IMU | F | 3.9 | 2 | O | disarmed | - | nothing until the restart |
| 11 | 12-02 20:38:53 | RGB/NN | silent | 42.6 | 2 | O | disarmed | - | nothing until the restart |
| 12 | 12-03 05:28:04 | IMU | F | 8.8 | 2 | O | disarmed | - | nothing until the restart |
| 13 | 12-04 19:39:06 | IMU | F | 3.5 | 2 | O | disarmed, charging | - | nothing until the restart |
| 14 | 12-06 19:58:51 | IMU | F | 2.9 | 2 | 6 | disarmed | - | nothing until the restart |
| 15 | 12-08 14:57:16 | RGB/NN | F | 0.4 | 2 | 6+f | disarmed | - | nothing until the restart |
| 16 | 12-10 08:42:50 | clock sync (per the 12-15 count) | F | 40.2 | 3 | 6+f | disarmed | - | nothing; no data stream stopped |
| 17 | 12-10 19:46:23 | RGB/NN | silent | 4.1 | 3 | 3 | disarmed | 72-73 | nothing until the restart |
| 18 | 12-13 07:43:11 | RGB/NN | F | 0.4 | 3 | 3+f | disarmed | 75 | nothing until the restart |
| 19 | 12-13 18:44:14 | IMU | F | 0.8 | 3 | 3+f | disarmed | 76 | nothing until the restart |
| 20 | 12-15 14:29:01 | IMU | F | 27.6 | 3 | 3+f | disarmed | 73 | nothing until the restart |
| 21 | 12-15 17:12:42 | RGB/NN | F | 0.5 | 3 | 3+f | **armed** | 57 | nothing until the restart |
| 22 | 12-16 01:42:17 | RGB/NN | F | 3.2 | 3 | 3+f | disarmed | 69 | nothing until the restart |

"Nothing until the restart" means this. The first kernel line is `usb 4-1: USB disconnect` (or `3-1`) 2.8 to 11 s after the fault. That is the watchdog closing the session. Then the camera re-enumerates as the bootloader (`03e7:2485`) and as the booted device (`03e7:f63b`), as on every normal start. There was no xhci error, reset, over-current or under-voltage at any fault. The only over-current lines since 11-13 are one burst on 11-15 at 13:07, during the re-cabling.

### Pattern

- **Rate:** 22 in 779 h, 2.8 per 100 h.
  - USB 2: 15 in 558 h, 2.7 per 100 h.
  - USB 3: 7 in 222 h, 3.2 per 100 h.
  - Old cords: 13 in 488 h, 2.7 per 100 h.
  - 6 ft cord: 3 in 123 h, 2.4 per 100 h.
  - 3 ft cord: 6 in 168 h, 3.6 per 100 h.
  - None of these differ beyond chance.
- **Robot state:** 21 of 22 with the robot disarmed and parked, mostly at night in the garage. That is where the robot spends most of its time. Two were during a charge, about the charger's share of the time. One was armed.
- **Temperature:** chip at 57 °C (#21, outside, cold) up to 76 °C (#19). The chip reached 76.7 °C on 12-13 18:10-18:40 with no fault. The 1 s records before #20 and #22 show no change in frame rate, latency, loop time or temperature.
- **Stream:** IMU 10, depth 5, RGB/NN 6, clock sync 1.
  - The IMU sends about 100 messages a second (50 since 12-15). Depth and NN send 15 each.
  - If the risk were per message, the IMU would take about 77 % of the faults, 16 of 21. It took 10 (binomial p ≈ 0.003).
  - If the risk were per byte, depth (about 7.7 MB/s) would dominate. It took 5.
  - So each stream carries a similar risk per hour, whatever its traffic. This is a measured pattern; the reason is not known.
- **Session age:** in the first 4 h, 10 faults in 192 h (5.2 per 100 h). After that, 12 in 588 h (2.0 per 100 h). Weak: p ≈ 0.05, and early sessions are mostly daytime with more activity.
- **Time of day:** none from 09:00 to 13:59, against 4.5 expected (p ≈ 0.01). This window was picked after looking at the data, so it is probably chance. Keep watching.
- **Clustering:** none. The gaps run from 6 h to 4 days.
- **Since the 12-15 traffic cut** (45 % fewer messages): 1 fault in 46 h. Too short to judge.

## 3. The whole-camera drops: they were cable work

These show `Couldn't read data from stream` on all five streams at once, and `Device likely crashed but did not reboot in time to get the crash dump`. The kernel logs `USB disconnect` within 0.2-0.8 s, with no xhci error. The camera is then off the bus for 6-80 s.

| Time | Off the bus | What was going on (source) |
|---|---|---|
| 11-14 14:23-14:43 (3) | - | The day the X1202 went on the robot. Many reboots and power tests. Kernel log not kept for that boot. |
| 11-26 15:22:32 | about 100 s | Kevin flipped the USB-C plug to get USB 3 (`docs/rtk_float_investigation.md` 2.3e: USB 3 "at 15:24:17 (it needed the USB-C plug flipped)"). |
| 12-05 12:26:29 | 27 s | Cord swap to the 6 ft Tripp Lite ("after the swap (12:26:29)", 2.3g). |
| 12-05 13:18:58 | 6 s | Kevin turned the USB-C plug over ("(13:18:58)", 2.3g). |
| 12-10 15:39:51 | 80 s | Cord swap to the 3 ft Tripp Lite ("reconnected ... at 15:41:15", 2.3h). |
| 12-12 15:01:18 | 23 s | Someone was right at the robot: camera range 1.20 m → 0.66 m at 15:00:55, GPS satellites 33 → 9 → 0 at 15:00:25-15:00:44 (the antenna plate work). Probable, not proven. |

All happened disarmed, between 12:00 and 16:00, which is when Kevin works on the robot. A software unplug (12-17 test) gives the same log lines, so `Device likely crashed` does not mean that the device crashed.

## 4. The crash dumps

There are two dumps besides the test ones:
- **2026-11-11 15:44:15.** errorId 9001, at a device uptime of 9.0 s. The device's once-a-second line shows USB TX at 14.9 MB/s at 3.5 s, then 289 B/s at 4.5 s. The host stopped talking 4.5 s after boot, and the device watchdog (1500 ms) reset it. This is not a firmware crash. The journal does not go back to 11-11, so the reason the host stopped is not known.
- **2026-12-17 16:37:21 (test).** The same errorId 9001, after `VSC2_EVENT_INTERFACE_DOWN`. So 9001 means "the host went away", not a fault inside the camera.

Device load in both: LeonOS 32 %, LeonRT 26 %, heap 48 %. Temperatures 71-77 °C.

No dump exists for a real stream fault. None is expected: the device does not crash in that fault.

## 5. Mechanism (from the XLink source, commit `f001d710`)

- Each depthai output queue has a host thread. It calls `XLinkReadMoveData` (no timeout). That call takes the packet and then calls `XLinkReleaseData`. `XLinkReleaseData` queues a `READ_REL_REQ` with a new event ID and waits on the thread's semaphore with **no timeout**.
- One scheduler thread marks the request PENDING and then sends it. The same thread later matches the device's `READ_REL_RESP` by event ID and type (`dispatcherResponseServe`).
- If nothing PENDING matches, it logs the `F:` line and drops the reply. The waiting thread is never woken. That stream is dead until the session closes. The other streams run on.
- The mark and the match run on the same thread, so the normal host path has no ordering race.

Correction, 2026-12-18 (section 14): in the captured fault the host thread WAS woken (the first reply matched). The stream dies on the camera's side. And the doubled request does not come from the dispatcher; it comes from the USB write below it. Read this section with that in mind.

That leaves two places for the fault:
- (a) The camera sends a reply with an ID the host never had pending: a firmware or device-side XLink fault.
- (b) The host's queue entry was changed by something else.

depthai 3.6.1 makes no timed XLink calls in steady state. The watchdog, timesync and log threads block, and so do the queue readers. So the known host bug fixed in XLink `45c3339c` (in depthai 3.12.0 and later) is probably not our path. That bug was a timed-out read leaving a dangling entry.

The three "silent" faults show the same picture without the `F:` line. Either the line was lost, or the reply matched the wrong request. This is not known.

## 6. Hypotheses, ranked

| Rank | Cause | What it predicts | For | Against | Confidence |
|---|---|---|---|---|---|
| 1 | Protocol defect in XLink: camera firmware or host library (section 5) | One stream hangs, the link stays up, no kernel event, rate set by software not hardware | Every event fits. No kernel event. The same rate at USB 2 and 3, three cords, ferrites on and off. Luxonis forum reports of the same message on Jetson, Windows and other hosts have no cause given. | Cannot yet say host or firmware. The per-stream (not per-message) risk is unexplained. | Likely (about 70 %) |
| 2 | Signal or EMI corruption of one packet | Rate changes with cord, speed and ferrites; byte-heavy depth hit most; USB errors in the kernel | - | USB has CRC and retries. No kernel errors. The rate did not change across 3 cords, 2 speeds and ferrites. The IMU (smallest packets) is hit most. | Unlikely (about 10 %) |
| 3 | Host starved (CPU load, a stalled thread) | Faults during heavy load or stalls | Not tested: host CPU load was never logged | 21 of 22 at idle, mostly at night. No loop or latency change in the second before. The matching thread does not depend on Python. | Unlikely, not excluded (about 10 %) |
| 4 | Camera overheating | Faults at the highest chip temperatures | - | Faults at 57 °C and 76 °C; 76.7 °C without a fault. Luxonis measured 87-100 °C on an OAK-D Lite at 30-40 °C ambient, inside its rating; it crashed only at 125 °C. | Very unlikely |
| 5 | Power: Pi port limit, X1202 charge bursts | Whole-device resets, under-voltage flags | - | A brownout resets the whole camera; this fault keeps it up. `throttled=0x0` over 9 faults since 12-06. `walle-power` logged no input dip except at its own halts, and no charge burst after 11-15; the cells sit at 3.95 V, above the hold. | Ruled out for the stream fault |

For the whole-camera drops: human cable work is proven for four, probable for one. A spontaneous device crash or power drop is not seen.

## 7. The deciding experiment: capture the IDs on the wire

Keep a header-only USB capture of bus 4 in a ring buffer, and save it when the next `F:` line appears.

- **How:** `modprobe usbmon`, then `tcpdump -i usbmon4 -s 128 -B 4096 -C 8 -W 8 -w /run/oakrca/usb.pcap`.
  - That is 8 rotating files of 8 MB in RAM, roughly the last 5-10 minutes.
  - About 500 transfers a second at 128 bytes is about 150 KB/s.
  - A small watcher follows `journalctl -u wall-e -f` and copies the ring files to disk when it sees `no request for this response`.
- **Cost:** a short script, root, and Kevin's go: it loads a kernel module and runs a root capture on the camera bus. It runs at `nice 19` and does not touch the camera. Expect about 35 h to the next fault; there is a 95 % chance of one within 105 h.
- **Read:** decode the XLink event headers (id, type, stream, size) in the second before the fault. Find the stream's last `READ_REL_REQ` (host to device) and the matching `READ_REL_RESP` (device to host).

| What the capture shows | Meaning | Next step |
|---|---|---|
| The reply carries a different ID from the request, or a second reply follows one request | Camera firmware or device-side XLink | Report to Luxonis with the capture; try a newer firmware (depthai upgrade) |
| The IDs match on the wire, yet the host logged "no request" | Host XLink bug (queue entry changed) | Upgrade depthai; report with the capture |
| No reply at all for the last request, and a stray reply elsewhere | Same split as row 1 | As row 1 |
| USB errors (status -71, -32, short or retried transfers) at that moment | Physical layer after all | Cord, port, powered camera path |

Rejected:
- `XLINK_LEVEL=debug`: it logs every event, thousands of lines a second, and would change the timing it is meant to observe.
- A depthai upgrade on its own: it can show whether the rate drops, but not why.

## 8. Logging added on this branch

The 1 Hz `slow` line in the run log gets a `host` block: Pi CPU temperature, 1-min load, all-core busy share since the last second, and the live under-voltage alarm (`rpi_volt` `in0_lcrit_alarm`).
- Code: `pi_app/app/host_health.py`; tests in `pi_app/tests/test_host_health.py`.
- It reads four small kernel files once a second and never touches the camera or USB. Any failed read gives `null`.
- It tests hypothesis 3 at the next fault.

## 9. What would fix it

| Option | What it does | Cost | Risk |
|---|---|---|---|
| Keep the fast recovery (done, about 8 s) | Hides the fault, does not fix it | none | 8 s on the stale floor each time |
| Upgrade depthai to 3.13 or later | New camera firmware and XLink: USB read changes, crash and hang fixes. No release note names this fault. | About a day, plus re-checks: IMU axes (3.6.1 flipped RAW), `camera_fps` latency, `Pipeline.start` freeze, recording, hand tracking | Regressions. It needs about 150 h to judge: with no change, the chance of 0 faults in 150 h is 1.5 %. |
| Fewer streams on the link | Each stream seems to carry its own share of the risk, so dropping one (for example the RGB preview when no viewer is open) cuts faults by about its share | Code change | Loses that function |
| Report to Luxonis with the capture of section 7 | A real fix in firmware or XLink | Free | Slow; not in our hands |
| Separate 5 V for the camera (USB-C Y-cable or powered hub) | Luxonis advice for any Pi. Our data shows no power fault. | About $15-25 | Low. Does not fix the stream fault. |
| Strain relief on the camera plug | Stops drops from cable work and knocks | Cheap | none |

## 10. Side finding

`rpi-connect-wayvnc.service` (user service) fails and restarts every 5 to 6 s. The restart counter was 105,103 on 12-02, and it is still looping on 12-17. That means a process start and a systemd job about 16,000 times a day. It is not shown to cause the camera fault: its period is too short to tell by timing. It is waste and jitter either way. Turning Raspberry Pi Connect off (or its screen sharing) is Kevin's call.

## 11. Sources outside the robot

These cover other cameras, hosts and versions, and none gives a cause:
- The same `no request for this response: XLINK_READ_REL_RESP` line:
  - https://discuss.luxonis.com/d/4994-error-xlink-read-rel-resp (RVC2, Python API, "after a long period"; one user tied it to a chip at 77 °C, anecdotal)
  - https://discuss.luxonis.com/d/5766-camera-disconnections (Jetson Orin Nano, OAK-FFC-4P, depthai 2.29)
  - https://discuss.luxonis.com/d/5534-help-on-using-multiple-cameras (Windows, five OAK-1; fixed with a better supply, alongside device crashes)
  - https://github.com/luxonis/depthai-core/issues/721
- XLink history from `f001d710` (depthai 3.6.1) to `a5b18b12` (3.13.0): 16 commits. None changes the "no request" check or the release path. `45c3339c` fixes a timed-out read that left a dangling queue entry (in 3.12.0 and later). https://github.com/luxonis/XLink
- Power: https://docs.luxonis.com/hardware/platform/deploy/usb-deployment-guide (OAK 500-900 mA with spikes; external power advised for a Pi). https://discuss.luxonis.com/d/5974-pi-5-issue-with-oak-d (Pi 5, staff: brownouts from the port's current limit). Both are about whole-device drops, not one stream.
- Temperature: https://docs.luxonis.com/hardware/platform/environmental-specifications/operating-temperature

## 12. What was not checked

- Host CPU load at past faults: it was never logged (section 8 adds it).
- What sent the bad reply: this needs section 7.
- The 11-14 drops: the kernel log of that boot is lost.
- Run logs before 12-10 were rotated away, so there is no chip temperature for faults 1 to 16.
- The `F:` line's missing cause in the three silent faults.

## 13. The USB capture (built 2026-12-17, Kevin's go)

Files in `tools/oak_usb_capture/`:
- `capture.sh`: runs the capture and the watcher.
- `watcher.py`: saves a fault.
- `decode.py`: reads a saved fault.
- `oak-usb-capture.service`: the systemd unit.
- `install.sh` and `uninstall.sh`.

Tests: `pi_app/tests/test_oak_usb_capture.py` (decoder on synthetic usbmon captures, and the watcher's helpers).

### What it does

- **What it captures.** `tcpdump` on `usbmon0` (all USB buses). The filter keeps bulk transfers on endpoint 1 only (`link[9] == 3 and (link[10] & 0x7f) == 1`).
  - XLink uses endpoints 0x81 and 0x01 (`usb_host.cpp`, `USB_VSC_ENDPOINT_IN/OUT`).
  - The Arduino's CH340 uses bulk endpoint 2 and interrupt 0x81, so it is dropped.
  - `usbmon0` follows the camera wherever it shows up: the unbooted 2485 on the USB 2 bus, the booted f63b on the USB 3 bus, or another port.
  - The cost of `usbmon0` over two per-bus captures: the kernel sees every URB of every bus. The only other device is the Arduino, at a few hundred URBs a second, which the filter drops.
  - `capture.sh` logs the camera's bus, ID and speed at start and on every change.
- **Snap length 160 bytes.** That is the 64-byte usbmon header, plus the 84-byte XLink event header (`xLinkEventHeader_t`: id, type, streamName[52], tnsec, tsecLsb, tsecMsb, streamId, size, flags), plus margin. 128 would cut the header (64 + 84 = 148).
  - A header goes as one bulk transfer of exactly 84 bytes (`dispatcherEventSend`). Data follows in separate transfers of up to 1 MiB (`usb_read`, `DEFAULT_CHUNKSZ`).
- **Ring.** 8 files of 10 MB in `/dev/shm/oak_usb_capture/`: 80 MB of RAM, fixed. The kernel buffer is 8 MB.
  - Estimate, not measured: about 110 messages a second at about 10 URB records each, so 1,100-1,500 records/s at about 125 bytes each, 150-190 KB/s.
  - That gives about 7-9 minutes of history.
- **Watcher.** It follows `journalctl -u wall-e`. It triggers on `no request for this response` or on `restarting the OAK session`. Triggers within 90 s of the last one count as the same fault.
  - At 8 s after the trigger it gzips the ring files written in the last 180 s to `/home/pi/oak_usb_captures/<YYYYMMDD_HHMMSS>/`.
  - At 62 s it adds `walle_journal.txt` and `kernel.txt` (±60 s), the run-log lines from 120 s before to 60 s after (`runlog_*.gz`), and `event.json`.
  - It writes one journal line: `fault at ... saved to ...`.
  - Caps: 20 events and 2 GB; past that it logs `NOT saved`.
  - Expect about 10-20 MB per event.
- **Unit limits.** It runs as root with `Nice=19`, `IOSchedulingClass=idle`, `CPUQuota=25%` and `MemoryMax=512M`. It has no link to `wall-e`, never signals it and never opens the camera. It keeps running through a camera restart (the capture is at bus level) and through a `wall-e` restart (`journalctl -f` keeps following).
- **Estimated cost (not measured).** CPU is 1-3 % of one core. The kernel copies the full payloads (about 8 MB/s, mostly depth) into its buffer, and `tcpdump` writes about 1,500 records a second. RAM is about 110 MB of 16 GB (80 MB ring, 8 MB kernel buffer, about 20 MB of processes).

### Install

Before you start:
1. `tcpdump` is not on the robot (checked 2026-12-17). Install it first: `sudo apt-get install -y tcpdump`.
2. The files must not go into the `wall-e` repo checkout on the robot unless they arrive through `main`. Untracked files there can block the auto-deploy pull.

Steps:
```bash
# from the Mac: copy the folder anywhere outside the repo
scp -r tools/oak_usb_capture pi@walle:/tmp/
ssh pi@walle
sudo apt-get install -y tcpdump
cd /tmp/oak_usb_capture && sudo ./install.sh
```
`install.sh` does this:
- Checks that it runs as root and that `tcpdump` is there.
- Loads `usbmon` and compiles the filter on `usbmon0`. It stops if the filter fails.
- Copies the scripts to `/opt/oak-usb-capture/`.
- Installs and starts `oak-usb-capture.service`.

### Check that it runs

- `systemctl status oak-usb-capture`: there should be two children, `tcpdump` and `python3 ... watcher.py`.
- `journalctl -u oak-usb-capture -n 20`: look for `camera: 4-1 03e7:f63b 5000M` and `following the wall-e journal`.
- `ls -la /dev/shm/oak_usb_capture/`: `ring.pcap0` grows, and `ring.pcap1` appears after about 1 minute. The fill rate gives the real history length: 80 MB divided by the rate.
- `top -p $(pgrep -d, -f 'tcpdump -i usbmon0')`: measure the real CPU and write it here.

### After a fault

```bash
ls /home/pi/oak_usb_captures/
python3 /opt/oak-usb-capture/decode.py /home/pi/oak_usb_captures/<folder>/ --span 3
# or centred on the F: line's time:
python3 /opt/oak-usb-capture/decode.py /home/pi/oak_usb_captures/<folder>/ --at "2026-12-18 03:12:00"
```
Read three things:
- The USB errors. Any status -71, -32, -75 or -110 near the fault points at the physical layer.
- The anomalies.
- The headers around the fault for the dead stream. Its stream ID is in `walle_journal.txt`, from the stall line and the stream name.

How to read the anomalies:

| Decoder shows at the fault | Meaning |
|---|---|
| `DUPLICATE response` | The camera answered one request twice |
| `NO REQUEST ...; pending READ_REL_REQ on stream S: <id>` plus a request `with NO response` | The camera answered with the wrong ID |
| `request id REUSED` | The host sent the same ID twice |
| Nothing: one request and one matching reply on the wire, yet the host logged `F:` | The host lost its own queue entry (host-side XLink bug) |

### Remove

`sudo /tmp/oak_usb_capture/uninstall.sh` (or from any copy of the folder). It does this:
- Stops and disables the unit and removes it.
- Removes `/opt/oak-usb-capture` and the ring.
- Unloads `usbmon` if nothing else holds it.
- Keeps `/home/pi/oak_usb_captures/`.

### Not verified until a real capture exists

All four points were settled by the capture of 2026-12-17 22:22:08 (section 14):
- The filter matches and the decoder read the real capture without a change.
- Every header was in its own 84-byte transfer, in both directions: 64,608 headers decoded, and the requests and replies pair up.
- Record rate 1,107 a second (161,605 records in 146 s). The 160 MB ring holds 146 s. The watcher saved the ring 12 s after the fault line. tcpdump takes about 6 % of one core.
- The decoder's anomaly rules worked on real traffic. After a session restart it flags the first replies of the new session (ids 300 to 305 here) as `NO REQUEST`: they are answers to requests that fell outside the ring. Ignore them.

## 14. First real capture: 2026-12-17 22:22:08 (IMU stream)

This is fault 23. The robot was disarmed and parked in the garage. The device session was 22 min old. USB 3, the 3 ft cord with ferrites. The watchdog restarted the session; the camera was healthy again 10.9 s after the fault.

- Saved on the robot: `/home/pi/oak_usb_captures/20261217_222208/` (16 ring files, 146 s of traffic, the run log, the journal, the kernel lines). The raw capture is not in the repo (25 MB).
- Decoder extract: `docs/data/oak_fault_20261217_222208_decode.txt`.
- USB errors: none before the fault. The only one is `-108 ESHUTDOWN` at 22:22:15.10; that is the watchdog closing the session.

### The wire at the fault

Stream 6 is the IMU stream: packets of 363 bytes, 47 to 50 a second.

| Time 22:22:08 | Direction | Type | ID | Stream | Note |
|---|---|---|---|---|---|
| .939169 | camera to host | WRITE_REQ | 157279 | 6 | the last IMU packet |
| .939301 | host to camera | WRITE_RESP | 157279 | 6 | |
| .939380 | host to camera | READ_REL_REQ | 300093 | 8 | another stream, normal |
| .939441 | host to camera | READ_REL_REQ | 300094 | 6 | release of the IMU packet |
| .939487 | host to camera | READ_REL_REQ | 300094 | 6 | **the same request again, 46 µs later** |
| .939583 | camera to host | READ_REL_RESP | 300093 | 8 | |
| .939826 | camera to host | READ_REL_RESP | 300094 | 6 | reply to the first |
| .939908 | camera to host | READ_REL_RESP | 300094 | 6 | reply to the second |
| .939975 | (host log) | | | | `no request for this response: XLINK_READ_REL_RESP 1` |

### What it shows

- The host sent one release request twice: the same ID, stream and size. Only one IMU packet had arrived since the last release.
- The camera answered both. The host matched the first reply. For the second it had nothing pending, and it logged the `F:` line 67 µs later.
- After that the camera sent no packet on stream 6. The other streams ran on at 61 to 66 packets a second until the restart.
- In the table of section 13 ("After a fault") this is the row `request id REUSED`. The `DUPLICATE response` next to it is the camera's correct answer to the doubled request.

### What it means

- The fault starts in the host library. Case (a) of section 5, the camera sending a reply with an ID the host never had pending, is ruled out for this event: the ID was the host's own, sent twice.
- Section 5 said that the host thread which sent the release "is never woken". For this event that is wrong: the first reply woke it. The stream dies on the camera's side: the camera stops sending on a stream that got two releases for one packet. Why it stops is a guess until the source is read: the device counts each release against the stream's fill level, so a second release probably breaks that count and the device's writer for the stream then waits for ever.
- Section 5 also said the host path "has no ordering race". The dispatcher has none; the race is one layer down (next heading).

### Where the doubled request comes from (source work, 2026-12-18)

Full text with file and line references: `docs/oak_double_send_source_analysis.md`.

- Both copies of the request are byte-identical, the header's nanosecond send stamp included. XLink writes a new stamp on every send call, and consecutive sends differ by about 60 µs. So XLink's send ran once, and one send became two USB transfers. Checked on the capture: 1 byte-identical pair in 32,310 host headers, none from the camera.
- The first transfer completed with status 0 and all 84 bytes. The second went out 19 µs later.
- The only code that does this is the loop in XLink's `usb_write()` (`usb_host.cpp`): it sends again when libusb returns success with 0 bytes transferred.
- libusb 1.0.26 can return that on ARM: the thread that completes a transfer sets "done" with no lock and no barrier, so the sending thread can see "done" before it sees the status and the length, and reads the zeroed defaults. libusb fixed this race in 1.0.27 (commit `c5aec6bd67`, issue 1263). That this race gives "success, 0 bytes" is an inference; nobody upstream names that outcome.
- On the robot depthai loads its own bundled libusb: `~/.local/lib/python3.11/site-packages/depthai.libs/libusb1-82384abc.0.so`, version 1.0.26.11748. The system libusb is 1.0.26 too, and Debian 12 has nothing newer.
- No depthai release fixes it: 3.7.1 to 3.13.0 all pin libusb 1.0.26, and `usb_write` is unchanged.
- Why the stream dies: the camera counts the packets the host still holds, per stream, in unsigned 32-bit counters, and takes one off for each release without a check. With one packet in flight, the second release wraps the counters to about 4 billion. The stream then reads "full" for ever and the camera's next write on it is parked. Other streams have their own counters. (Read in the public XLink source; the firmware's own copy is closed.)
- Prediction for the "silent" faults, not checked: the same race on a read drops an 84-byte header from the camera. A lost release reply freezes a stream with no `F:` line.

### What would fix it

1. Replace the bundled libusb file by a build of upstream 1.0.27 or later (old file kept). **Done on 2026-12-18 14:45 with 1.0.30, Kevin's go (section 15).** About 10 days without a fault would be good evidence (at one fault per 35 h, 10 fault-free days happen by chance in about 1 case in 1000).
2. Fewer USB transfers lower the rate but do not fix it: batch the IMU reports, drop the RGB preview when nobody watches.
3. Faster recovery: restart the session on the `F:` line and keep the stall watchdog for the silent kind.
4. Report it to Luxonis (draft in the analysis file, not posted).
- Hypotheses 2 to 5 of section 6 (signal, host starvation, heat, power) do not fit: no USB error, a clean doubled request, the robot idle.

### Limits

- One capture. Nineteen earlier faults have the same log line and the same picture on the host; whether each was a doubled request is not known. The three "silent" faults are open.
- The capture service stays on the robot to catch a second fault. Removing it stops a service and needs Kevin's go.

## 15. The libusb swap on the robot (2026-12-18 14:45, Kevin's go)

This is a change on the robot outside the repo. A reinstall or an upgrade of depthai (`pip install depthai`) puts libusb 1.0.26 back.

### What was done

- Source: `libusb-1.0.30.tar.bz2` from `github.com/libusb/libusb` releases (656,112 bytes, sha256 `fea36f34f915...c6dbaf`), in `/home/pi/libusb_fix/dl/`.
- Built on the robot: `./configure --disable-udev --disable-static`, as the bundled file was built (it needs only libc). Result: `/home/pi/libusb_fix/out/lib/libusb-1.0.so.0.6.0`, version 1.0.30.12037.
- Load test before the swap: a copy of the depthai module with the new file, imported in a separate process with `LD_BIND_NOW=1`. depthai 3.6.1 loaded, and none of the 22 libusb functions it uses was missing.
- Swap: the new file replaced `~/.local/lib/python3.11/site-packages/depthai.libs/libusb1-82384abc.0.so` by a rename (never write into a mapped library). The old file is kept as `/home/pi/libusb_fix/libusb1-82384abc.0.so.orig-1.0.26` (sha256 starts `56bb36040959cdbd`; the new one starts `861ce4c1ef668072`).
- `wall-e` restarted at 14:45:41 with the robot disarmed. The scripts are in `/home/pi/libusb_fix/scripts/` and in `docs/data/libusb_fix_20261218/`.

### Result at the restart

- The camera was up 10 s after the restart. No traceback.
- First 80 s, robot parked: detection latency 0.190 s median (0.183 to 0.196 before), depth and detections 15 fps, IMU sample age 0.054 s, control loop 22 ms median, chip 74 °C.
- Not checked yet: a drive, a recorded video, a camera restart under the new file.

### How to judge it

- Count the fault lines since the swap: `journalctl -u wall-e --since "2026-12-18 14:45" -a | grep -c "no request for this response"`, and look for new folders in `/home/pi/oak_usb_captures/`. Also count the stall restarts without that line (`stream stalled`), for the silent kind.
- Before the swap: one fault per 35 h. No fault by 2026-12-28 is good evidence. A fault with the same doubled request means the race is not closed (the wait loop of libusb still reads its flag without a lock) or the cause is another one.
- The capture service stays on the robot until then.

### Undo

```bash
# robot disarmed; this restarts wall-e
install -m 644 /home/pi/libusb_fix/libusb1-82384abc.0.so.orig-1.0.26 /home/pi/.local/lib/python3.11/site-packages/depthai.libs/libusb1-82384abc.0.so.new
mv -f /home/pi/.local/lib/python3.11/site-packages/depthai.libs/libusb1-82384abc.0.so.new /home/pi/.local/lib/python3.11/site-packages/depthai.libs/libusb1-82384abc.0.so
sudo systemctl restart wall-e
```

### Open

- If the fix holds: report it to Luxonis (draft in `docs/oak_double_send_source_analysis.md`, section 6; posting needs Kevin's word).
- A line in the journal at start with the libusb version that depthai loaded, so a silent return to 1.0.26 after a depthai reinstall is seen.
