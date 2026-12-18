# Phone Bluetooth link: design (2026-12-17)

Branch `feat/phone-bluetooth-link`. Not deployed. Code: `pi_app/web/phone_link.py`, `pi_app/web/teleop.py`, `pi_app/cli/spp_server.py`, `pi_app/app/phone_override.py`. Tests: `pi_app/tests/test_phone_link.py`, `test_spp_relay.py`, `test_phone_override.py`.

## Why

Kevin wants to drop the RC remote and drive from the phone only. The Drive page talks to the robot over Wi-Fi only (WebSocket `/ws/drive`). Outdoors on 2026-12-17 the heartbeats reached the robot in clumps 600-1000 ms apart (10-12 % packet loss, TCP head-of-line blocking, the robot hopping between access points). The 500 ms deadman stopped the motors again and again.

The plan: send every command on Wi-Fi AND Bluetooth, and let the robot use whichever copy arrives first.

## 1. What already exists

- `wall-e-spp.service` (root) runs `pi_app/cli/spp_server.py`. It owns an RFCOMM socket and an SDP record for the Serial Port Profile (UUID `00001101-0000-1000-8000-00805F9B34FB`, name "WALL-E Control"). BlueZ runs with `--compat` so the SDP record can be registered. It is active on the robot. Its journal shows no client since at least 2026-12-04.
- It speaks the old Android app's line protocol: `CMD2:<left>;<right>;<seq>;<ts>;<nonce>;<hmac>` (the HMAC is ignored), `V1:<l>;<r>;<seq>`, `PING`, `ARM:` (ignored). It answers `ACK2` / `NAK2`.
- Since `a2628f0` (2026-07-17) its writes to the command file are OFF by default (`WALL_E_SPP_CONTROL_ENABLED`). So today Bluetooth cannot move the robot. `docs/spp_writer_audit.md` explains why: the old path had no arming ceremony, no deadman except the 0.6 s file age, no E-STOP latch.
- The old Android app (not in this repo) opened RFCOMM by UUID and sent `CMD2` lines. Its commands went: RFCOMM, `spp_server.py`, the command file `/tmp/wall_e_bt_latest.json`, the main loop (`main.py`, fresh within 0.6 s), `controller.process(bt_override_bytes=...)`.
- The Drive page goes: WebSocket, `TeleopSession` (in the wall-e process: arming, 500 ms deadman, link hold, 5 s disarm, E-STOP latch, driver lock), its watchdog thread, `FileCommandSink`, the same command file, the main loop. The log calls this source `BT` and prints `BT(external SPP)` because of that shared history. Both writers wrote the file in place.
- Dead code: `pi_app/io/bt_input.py` (an in-process SPP server, imported nowhere) and `pi_app/cli/spp_server_backup.py`.
- Adapter `walle` (built-in Cypress chip on the Pi 5, BlueZ 5.66): powered, discoverable with no timeout, pairable. `bt-pin-agent.service` registers a `NoInputNoOutput` agent that auto-confirms every pairing and auto-authorizes every service. So anyone in radio range can pair and open RFCOMM. Paired now: one unrelated device; no phone. The adapter also advertises audio profiles (A2DP, HFP).
- `bt_always_discoverable.sh` segfaulted in `bluetoothctl` at the last boot (2026-12-06); the adapter is still discoverable.

## 2. Browser facts (Chrome on Android, secure context)

- Web Serial over Bluetooth RFCOMM shipped on Android in Chrome 138, June 2025, on for all users, no flag (https://developer.chrome.com/release-notes/138, intent to ship https://groups.google.com/a/chromium.org/g/blink-dev/c/BqUGCcurReE).
- `navigator.serial.requestPort({allowedBluetoothServiceClassIds, filters: [{bluetoothServiceClassId}]})` needs a user gesture and HTTPS (https://developer.mozilla.org/en-US/docs/Web/API/Serial/requestPort). The SPP UUID is allowed; other UUIDs on the Bluetooth base are blocked (https://developer.chrome.com/blog/serial-over-bluetooth).
- The device must be paired in Android settings first; the chooser lists paired devices.
- `getPorts()` returns ports the site was granted before, for reconnecting without a gesture (https://developer.chrome.com/docs/capabilities/serial). NOT confirmed on Android across a page reload.
- On Android, `SerialPort.connected` and the connect / disconnect events are not supported over Bluetooth (intent to ship). The page has to poll and treat `open()` as try-and-catch.
- Not in WebView. Not confirmed in an installed app (PWA) on Android, nor the Nearby-devices permission prompt.
- Web Bluetooth (BLE GATT) is shipped on Android, but `getDevices()` (reconnect without a gesture) is still behind a flag per https://github.com/WebBluetoothCG/web-bluetooth/blob/main/implementation-status.md. So every page load would need a tap. It would also need a new GATT server on the robot.

Choice: Web Serial over Bluetooth RFCOMM. It reuses the SPP server and its SDP record, which already run. BLE stays the fallback if the stand test shows Web Serial does not work on the Pixel.

## 3. Design

### 3.1 One command stream, two links

- The page makes a phone id (`pid`, 16 hex, new on every page load) and keeps ONE sequence counter for every message type (heartbeat, drive, arm, disarm, speed, E-STOP, clear). Each message also carries the phone's send time `t`.
- The page sends the same line on every link that is up.
- The robot (`PhoneLinkHub`) accepts a message only when its `seq` is newer than the last one it accepted from that phone, from whichever link delivers it first. Anything else is dropped and never executed.
- Reason: a delayed "stick forward" must never act after a newer "stick released". No switch-over logic is needed: a link that stalls simply stops winning.
- Everything accepted goes into the SAME `TeleopSession` under one driver id per phone (`ph-<pid>`). The arming ceremony, deadman, link hold, speed caps and driver lock are untouched.
- A page that does not tag its messages (an old cached page) takes the old WebSocket path unchanged.
- Sequence bound: a number more than `SEQ_SLACK` (1000) + `SEQ_RATE_PER_S` (200/s) x the time since the last accepted one ahead is refused; the page sends at most about 50 a second. An E-STOP or disarm with such a number still runs but does not move the counter, so one bad number cannot lock a phone id out.

### 3.1a Age filter (review 2026-12-17)

- Sequence numbers alone let a backlog drive: both links stall for seconds, the backlog arrives in order, its heartbeat marks the link fresh, its neutral ends the link hold, and its seconds-old forward frames run.
- `t` is the page's `performance.now()` (monotonic, ms), never the wall clock.
- Per phone id the robot estimates the phone clock offset: the smallest (arrival - `t`) over the last 60 one-second buckets that had traffic (`CLOCK_WINDOW_BUCKETS`). Only seconds with traffic count, so a stall of any length never ages out the good samples taken before it: a backlog after a 20 s RFCOMM stall still looks 20 s old.
- Age of a frame = (arrival - `t`) - offset. Over `STALE_FRAME_S` = 0.25 s (half the 500 ms deadman; never above it) the frame is old:
  - an old heartbeat is dropped: it does not refresh the deadman and does not mark a link hold fresh;
  - an old forward drive frame, arm, clear or speed is dropped;
  - an old neutral drive frame sets the stick to neutral but does not refresh the deadman and does not end a link hold (`TeleopSession.drive(stale=True)`);
  - an E-STOP and a disarm are never dropped, for age or for order.
- A frame without a usable `t` counts as old.
- First frames: the first frame of a phone id sets the offset from itself (age 0). The estimate is the best path seen so far; it assumes a frame travelled at the link's normal speed at least once in the window. A new page load is a new phone id with its own estimator; the page was just loaded over a live link, and arming takes a 0.5 s hold, so the estimator has data before anything can drive.
- Clock rates: a phone clock that runs fast lowers the offset; the minimum follows at once. One that runs slow raises it; the old minimum stays up to 60 s of traffic, so frames look older than they are by the drift: 6 ms at 100 ppm (the safe side). Test: 180 s at a 200 ppm difference, no frame dropped, ages under 15 ms.
- Cost: a link whose delay rises by more than 0.25 s above its best in the last minute no longer drives (the deadman then holds neutral). Today that link drives with a stale stick. The summaries show `too old` and the oldest frame run per link, so the field log shows if 0.25 s is too tight.

### 3.2 Deadman

- Unchanged numbers, read from `pi_app/web/teleop.py`: `DEADMAN_TIMEOUT_S = 0.50` (motors neutral, link hold), `DEADMAN_DISARM_TIMEOUT_S = 5.0` (full disarm). They now apply to the merged stream.
- A late copy does not refresh the deadman: it is dropped before it reaches the session. So old frames from a stalled link cannot keep the robot alive (test `test_old_frames_from_a_stalled_link_do_not_feed_the_deadman`).
- A clump of newer-but-old frames after both links stalled lands in the link hold: no drive until a heartbeat and an explicit neutral stick (test `test_clump_after_both_links_stalled_cannot_drive_until_neutral`).
- One rule moved: a closed connection used to disarm at once. Now the session disarms when the phone's LAST link closes. With Bluetooth still up, a WebSocket reconnect is not a disarm. Reason: Wi-Fi reconnects every few seconds outdoors; a disarm on each would make Bluetooth useless. The deadman on the merged stream still stops the motors within 500 ms whatever closes. With Wi-Fi only, nothing changes.
- Telemetry: the status message gets `links` (per link: open, up, age, won, late, too old, oldest frame run, max gap, gaps over 500 ms, and the last winner). The journal gets a line when a link comes up or goes down (with its totals) and a summary every 10 s while the phone sends.

### 3.3 E-STOP

- The page sends a press on every link and repeats it every 100 ms until a status from either link shows `estop_latched`.
- The robot executes an E-STOP whatever its sequence number (a stop is never too old). It moves the sequence forward, so a clear sent before it can never undo it.
- It calls the same `TeleopSession.estop()` the Wi-Fi press always called. That is the latch the controller reads every tick through `set_operator_estop_getter` (ends FOLLOW_ME and WAYPOINT_NAV). Clearing is unchanged: RC ch3 cycle when RC was seen, then two taps.
- Disarm (review 2026-12-17): runs whatever its sequence number or age, like the E-STOP, and the page repeats it every 100 ms until a status shows the session disarmed. Before, a disarm sent only on Bluetooth while the WebSocket reconnected was dropped as late when a newer heartbeat won on the fresh WebSocket. Speed is repeated every 300 ms until the status shows the level. Arm and clear are not repeated: a lost one leaves the robot stopped and the operator presses again.
- New journal lines: "E-STOP pressed: latched (link X)", "E-STOP press also arrived via Y, N ms after the latch", "E-STOP cleared (link X)", "E-STOP clear refused: cycle RC ch3 first".

### 3.4 Authentication

- Threat: the adapter is always discoverable and pairable, and the agent auto-accepts every pairing ("Just Works") and every service. Anyone in radio range can pair and open the SPP channel. Pairing proves nothing.
- Gate: the drive token (`~/.config/wall_e/teleop_token`, or `WALL_E_TELEOP_TOKEN`), the same one the WebSocket needs. On a new Bluetooth connection the robot sends a random 16-byte nonce. The page answers HMAC-SHA256(token, "walle-bt-v1|nonce|pid"). The wall-e process checks it with a constant-time compare.
- Nothing from that connection counts before a good answer, the E-STOP included. A bad answer closes it. No answer in 3 s closes it. A connection carries only the phone id it authenticated.
- The token never crosses the radio and is never logged. A recorded answer is useless on the next connection (new nonce).
- With the token off (bench mode), the Bluetooth link is refused outright: Bluetooth reaches anyone in range, the WebSocket only the LAN and the tailnet.
- The SPP server is only a relay. It passes the bytes to the wall-e process over a Linux abstract Unix socket. The wall-e side accepts only root (the relay) or its own user (`SO_PEERCRED`), at most 3 connections, and closes a link that sent nothing for 10 s after the handshake.
- The `mac` must be 64 hex characters before the constant-time compare (which raises on non-ASCII text).
- Slots (`spp_server.ConnTable`): at most 3 connections, at most 2 unauthenticated, so one slot can only be held by a connection that passed the handshake. A new connection evicts the OLDEST unauthenticated one, never an authenticated one. An unauthenticated connection lives at most 5 s (the 3 s handshake plus margin); this also covers the old line protocol, unless `WALL_E_SPP_CONTROL_ENABLED` is set for a bench test. The relay learns that a connection authenticated from the wall-e side's `auth_ok` line. An outsider who reconnects faster than the phone can authenticate can still disturb it, as jamming can; he cannot hold it out.
- Status pump: a failed status send drops that one status; if sends keep failing for more than 2 s the link is closed, so the page reconnects instead of running a link that takes commands but never answers.

### 3.5 The command file

- Fixed with an atomic replace: write a temporary file in `/tmp`, then `os.replace` it over the old one (`phone_override.atomic_write_json`). Both writers use it.
- Reason: in-place writes let the main loop read an empty file; the JSON failed, the phone command dropped out for one tick and the source flipped from BT to RC (2026-12-17 16:43:21, a dip of 7-8 bytes). The test hammers both writers against a reader shaped like `main.py`: zero failures. The old write pattern fails the same reader about 1 time in 5.
- Not chosen: an in-process path from the session to the controller. It would remove the file, but it changes `main.py`, and the file's 0.6 s age check and boot-ID check are audited safety behaviour. The atomic replace fixes the bug without touching the reader.

### 3.6 Coexistence with the BMS link

- One chip (Cypress, on UART) does Wi-Fi, Bluetooth Classic and BLE, with one antenna. The BMS link is BLE central (bleak, polling every few seconds). The phone link is Classic, the robot as the accepting side.
- The controller handles both at once. They share airtime. The BMS traffic is tiny. The phone link is about 25 lines a second up and 5 status lines a second down, a few kB/s.
- If the phone link is busy, the BMS poll can be delayed. The BMS link fails open after 30 s dark; it is not affected by short delays.
- If the BMS link is busy or reconnecting, the phone link can see gaps. The merged stream and the deadman cover that.
- If `bluetoothd` dies, both drop: the BMS fails open after 30 s, the phone falls back to Wi-Fi or the deadman stops it. Nothing in this design scans, pairs, or restarts Bluetooth.
- On 2.4 GHz Wi-Fi the chip time-shares Wi-Fi and Bluetooth. Measure Wi-Fi loss with the Bluetooth link up (section 5).

### 3.7 Phone side

- MORE panel, card BLUETOOTH LINK: CONNECT BLUETOOTH opens Chrome's port chooser (pick "walle"). DISCONNECT turns it off. The choice is kept in the page's storage.
- Auto reconnect: every 3 s while wanted and visible, the page tries `getPorts()` and opens the granted port. If Android forgets the grant, the card says "tap CONNECT BLUETOOTH".
- Link indicator in the header (`linkView`): WIFI, BT, WIFI+BT, or LINK DOWN. A link counts only while statuses arrive on it (the last under 1 s ago); an open socket that went silent does not count. LINK DOWN brings the DISCONNECTED overlay (after a 2 s grace at page load).
- The joystick is unchanged: same heartbeat (100 ms) and drive (66 ms) timing, same messages.
- Bluetooth send queue (`btQueuePush`): one write in flight; queued frames coalesce, a newer frame replacing a queued older one of the same kind; a neutral also replaces queued forward frames. E-STOP, disarm and neutral are never dropped (only replaced by a newer copy). The queue holds at most one frame of each kind, so a stalled link never piles up old frames, and the robot drops whatever old frame still gets through.
- The page itself still loads over Wi-Fi. Bluetooth keeps an open page driving; it cannot load the page.

## 4. What must be measured before anyone relies on it

Robot on the stand, wheels off the ground, Kevin starts each test.

A. Backlog: Wi-Fi off on the phone, hold the stick forward, put the phone in a metal box for 3 s, release and push again inside the box, take it out. The backlog must not drive the wheels.
B. E-STOP over Bluetooth alone with FOLLOW_ME running; then a disarm during a WebSocket reconnect: the robot really disarms.
C. Walk out of Bluetooth range with Wi-Fi off: the header says LINK DOWN, neutral within 500 ms, disarm at 5 s.
D. Radio sharing: on 2026-12-17 the battery BLE link took 1-8 minutes to come back after three service restarts while the robot's Wi-Fi was on 2.4 GHz (4 s on the two days before, on 5 GHz). The phone link uses the same radio. Measure BMS polling and Wi-Fi loss with the phone's Bluetooth link up, on both Wi-Fi bands.

1. Pairing and port: pair the Pixel with "walle", tap CONNECT, confirm the chooser lists it and the card shows UP. Then reload the page and confirm it reconnects with no tap (`getPorts()` on Android). Then the same in the installed app.
2. E-STOP over Bluetooth alone: Wi-Fi off on the phone, press E-STOP, confirm the latch and the journal line. Same over Wi-Fi alone. Same with FOLLOW_ME running (stand, no person needed: the latch must end it).
3. Deadman: Wi-Fi off mid-drive (stick held): the robot keeps driving on Bluetooth. Bluetooth off mid-drive: keeps driving on Wi-Fi. Both off: neutral within 500 ms, disarm at 5 s.
4. Range with the phone in hand, walking away on the ground, Wi-Fi off on the phone: where the card goes STALLED and where the deadman trips. The Pi's antenna is inside the body; access points hear it 12-25 dB weaker than it hears them.
5. Latency and gaps: from the journal summaries (won, late, max gap per link) on a real outdoor drive. Also the Wi-Fi gap count with Bluetooth on and off.
6. BMS: confirm the BMS keeps polling with the phone link up (no "dark" journal lines).
7. A second phone or laptop paired with "walle" without the token: confirm the link is refused and logged.

## 5. Staged install

1. No behaviour change: the atomic command file and the E-STOP journal lines. They ride on any wall-e restart.
2. Behaviour change in the wall-e process (auto-deploy restarts it): the merge (`pid` / `seq`), close-on-last-link, the new page, and the Bluetooth listener (inert until a relay connects). With Wi-Fi only, driving is the same; the header label now says WIFI.
3. Manual, by Kevin: restart `wall-e-spp` so it runs the relay (`sudo systemctl restart wall-e-spp`). Auto-deploy does not restart it. The relay is on by default; `WALL_E_SPP_RELAY_ENABLED=0` on the unit turns it off. The old `WALL_E_SPP_CONTROL_ENABLED` gate stays off.
4. Manual, Kevin's choice: pair the phone. Consider turning discoverable off after that (the token gate holds either way).

Undo: set `WALL_E_SPP_RELAY_ENABLED=0` on the unit and restart `wall-e-spp`; the page's Bluetooth card then never connects, and Wi-Fi works as before.
