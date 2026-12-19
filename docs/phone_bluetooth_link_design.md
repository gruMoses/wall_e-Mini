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

### 3.1a Age filter (review 2026-12-17; round-trip bound since the second review)

- Sequence numbers alone let a backlog drive: both links stall for seconds, the backlog arrives in order, its heartbeat marks the link fresh, its neutral ends the link hold, and its seconds-old forward frames run.
- First version (replaced): a phone clock offset estimated as the smallest (arrival - `t`) over the last minute. The second review found two holes: a phone whose `performance.now()` stops while Android suspends the page looked seconds old for a minute after waking (no arm, no drive, until a reload); and a link with a standing 2 s queue for 60 s became the new zero, so 2 s old frames passed. The estimator is removed, not kept as a diagnostic: a relative estimate that can be wrong both ways is a trap for the next change, and the round-trip bound plus the gap counters already show the delays.
- Now (`PhoneLinkHub._age_bound`, `stamp_status`): every status the robot sends to a phone carries a status counter `sc` (16 bits, one counter per phone over all its links, random start). The robot keeps the time it built each of the last 64 counters (`STATUS_RING`; 3 links x 5 Hz = about 4 s). Every frame from the phone carries the newest counter it has received on any link (`sc`) and how long it has held it on its own monotonic clock (`sh`, ms, floored). The phone sent the frame at least `sh` after the robot sent `sc`, so age <= now - sent(sc) - sh. No clock estimate: the bound is the true age plus the downlink delay of that status, so it errs on the safe side.
- Over `STALE_FRAME_S` = 0.25 s (unchanged) the frame is OLD:
  - an old heartbeat is dropped: it does not refresh the deadman and does not mark a link hold fresh;
  - an old forward drive frame, arm, clear or speed is dropped;
  - an old neutral drive frame sets the stick to neutral but does not refresh the deadman and does not end a link hold (`TeleopSession.drive(stale=True)`);
  - an E-STOP and a disarm are never dropped, for age or for order.
- Also OLD: no counter, a counter the robot never sent or that left the ring, a hold that is negative or over 1000 ms (`STATUS_HOLD_MAX_MS`; BLE saturates at 255 x 4 ms), a bound below -10 ms (a hold longer than the time since the status).
- A suspended phone: a stopped clock makes the hold too short, a running one too long; both make the frames OLD until the next status, one status period (200 ms) after a link is up again. No reload.
- A standing queue of D seconds keeps the bound above D for ever.
- Status rate: the period is not in the bound (the hold subtracts it). It must keep the hold far under 1 s and it is the wait of a woken phone. 5 Hz per link is kept (a hold of about 200 ms).
- First frames: before the page has a status it has no counter, so nothing it sends can drive. The arm button shows WAITING FOR ROBOT STATUS and sends no ARM until it holds a counter younger than 0.8 s (`armReady`). The page takes a counter when it is newer (16-bit wrap) or when the one held is over 1 s old (`scTake`; covers a restarted robot).
- The summaries show `too old`, `malformed` and the largest bound of an executed frame per link (`oldest run`).
- BLE is different (fourth review): its statuses wait in a polled mailbox, so the relay stamps the counter when the phone READS, and the hub takes the relay's bound for BLE frames instead of its own ring. Section 6.5b. Wi-Fi and serial keep the ring above unchanged.

### 3.1b Edge validation (second review)

- `normalize_frame` checks the type of every field of every frame once, for all transports: `type` from a fixed list, `seq` a non-negative int up to 2^53, `t` a finite number, `sc` an int 0..65535, `sh` a finite number, `left`/`right` finite (clamped to -1..1), `hold_ms` a non-negative number, `rc_in_hand` a bool, `level` a string up to 16 characters. A bool is never a number.
- A malformed frame is dropped and counted (`malformed` per link), never an exception. An E-STOP or a disarm is never malformed: a bad field is ignored and the stop runs.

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
- Superseded for serial by section 9 (2026-12-19, afternoon): serial is gated by pairing, with no key, and the Wi-Fi key is off again. The text below is the BLE gate and the history.
- The token (the drive key) was on for the morning of 2026-12-19 (Kevin): `run_main.sh` no longer exported `WALL_E_TELEOP_TOKEN=""`. The `/drive` page shell loads without it and asks for it once; the WebSocket, `/api/teleop/*`, the camera and both Bluetooth handshakes need it.
- With the token off (`WALL_E_TELEOP_TOKEN=""`, bench mode only), the Bluetooth link is refused outright: Bluetooth reaches anyone in range, the WebSocket only the LAN and the tailnet.
- The SPP server is only a relay. It passes the bytes to the wall-e process over a Linux abstract Unix socket. The wall-e side accepts only root (the relay) or its own user (`SO_PEERCRED`), at most 3 connections, and closes a link that sent nothing for 10 s after the handshake.
- The `mac` must be 64 hex characters before the constant-time compare (which raises on non-ASCII text).
- Slots (`spp_server.ConnTable`): at most 3 connections, at most 2 unauthenticated, so one slot can only be held by a connection that passed the handshake. A new connection evicts the OLDEST unauthenticated one that is at least 1 s old (`MIN_EVICT_AGE_S`), never an authenticated one. Second review: before that rule, two outsider connections opened during the phone's handshake (a few hundred ms) evicted the phone, in a loop for ever. Now a newcomer that finds both unauthenticated slots held by younger connections is refused and the page retries. An unauthenticated connection lives at most 5 s (the 3 s handshake plus margin); this also covers the old line protocol, unless `WALL_E_SPP_CONTROL_ENABLED` is set for a bench test. The relay learns that a connection authenticated from the wall-e side's `auth_ok` line. An outsider who reconnects faster than the phone can authenticate can still disturb it, as jamming can; he cannot hold it out.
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
8. Lock the phone for 2 minutes on the Drive page, wake it on the same page (no reload), and arm. Expected: WAITING FOR ROBOT STATUS for at most a moment after a link is back, then arm works.
9. Bluetooth connects while a laptop opens RFCOMM connections to "walle" in a loop (and, for BLE, GATT connections in a loop): the phone still gets through within a few retries.

## 5. Staged install

1. No behaviour change: the atomic command file and the E-STOP journal lines. They ride on any wall-e restart.
2. Behaviour change in the wall-e process (auto-deploy restarts it): the merge (`pid` / `seq`), close-on-last-link, the new page, and the Bluetooth listener (inert until a relay connects). With Wi-Fi only, driving is the same; the header label now says WIFI.
3. Manual, by Kevin: restart `wall-e-spp` so it runs the relay (`sudo systemctl restart wall-e-spp`). Auto-deploy does not restart it. The relay is on by default; `WALL_E_SPP_RELAY_ENABLED=0` on the unit turns it off. The old `WALL_E_SPP_CONTROL_ENABLED` gate stays off.
4. Manual, Kevin's choice: pair the phone. Consider turning discoverable off after that (the token gate holds either way).
5. The drive key is on since 2026-12-19 (`run_main.sh` no longer switches it off), so the Bluetooth links can authenticate. Each phone enters the key once on the Drive page.

Undo: set `WALL_E_SPP_RELAY_ENABLED=0` on the unit and restart `wall-e-spp`; the page's Bluetooth card then never connects, and Wi-Fi works as before.

## 6. BLE transport (branch `feat/phone-ble-transport`, 2026-12-17)

### 6.1 Why a second Bluetooth transport

SPP (RFCOMM) is a reliable byte stream like TCP. When the radio degrades, frames queue and arrive late in a clump; the hub drops them by age, so the link simply stops driving, and Android can take many seconds to declare a dead RFCOMM link. A deadman stream wants datagrams: lose a frame, take the next one. BLE gives that: the phone writes WITHOUT response (no retransmission queue at the GATT layer) and reads the newest status (a read returns the newest, never a backlog). BLE is added beside SPP on the same hub; SPP is unchanged. One stand session compares both (6.9).

### 6.2 Research facts (2026-12-17)

Robot, read-only checks over ssh:

- BlueZ 5.66 (`bluez 5.66-1+rpt1+deb12u2`), Debian 12, kernel 6.12.34+rpt-rpi-2712. `bluetoothd --compat` (drop-in), `main.conf` has only `AutoEnable=true`; all `[LE]` and `[GATT]` keys at their defaults (`ExchangeMTU=517`).
- Controller: Raspberry Pi 5 built-in BCM4345C0 (Cypress CYW43455, `hci_uart_bcm`), HCI/LMP 5.0. `bluetoothctl show`: Roles central and peripheral; Advertising Features: 5 instances supported, 0 active. `btmgmt info`: supported settings include `le advertising`; current settings: `powered connectable discoverable bondable ssp br/edr le secure-conn` (advertising off: nothing advertises today).
- Installed for a GATT server, no new package needed: `python3-dbus` 1.3.2, `python3-gi` 3.42.2 (GLib 2.74.4), `dbus.mainloop.glib` imports. Also present: dbus-fast 4.0.0, bleak 3.0.1 (the BMS), PyBluez 0.23 (SPP). Not installed: bluezero, bless, dbus_next. Choice: `dbus-python` + GLib, the stack of BlueZ's own `test/example-gatt-server`.
- D-Bus policy (`/etc/dbus-1/system.d/bluetooth.conf`): any user may call `org.bluez`; bluetoothd (root) may call back into an application's `GattCharacteristic1` and `LEAdvertisement1`. A root service needs nothing more.
- Wi-Fi at the time of the check: `wwr outdoor`, 2437 MHz (2.4 GHz channel 6). BMS `JHB-50190501094E` connected (BLE central, bleak). The journal shows it was dark and came back at 18:36:47.
- Kernel default LE connection parameters (`btmgmt read-sysconfig`): min interval 0x18 (30 ms), max 0x28 (50 ms), latency 0, supervision timeout 0x2a (420 ms). These are the values the Pi uses for connections it makes (the BMS link).
- NOT checked, and the first gate of the stand test: whether this controller may advertise (connectable) while it is the central of the BMS link and while it is a peripheral of the phone. The kernel decides that from the controller's LE supported states (`is_advertising_allowed` in `net/bluetooth/hci_sync.c`, https://github.com/torvalds/linux/blob/master/net/bluetooth/hci_sync.c); when they forbid it, the kernel silently does not start advertising even though BlueZ accepted the registration. Reading the states needs root (`sudo hciconfig hci0 lestates` is read-only; it failed with "Operation not permitted" as user pi). Web reports for this chip are anecdotal: a linux-bluetooth thread reports advertising data could not be set while connected (https://lore.kernel.org/linux-bluetooth/9390ebceb54942d9999693bb0ff08949@fronius.com/T/).
- `wall-e-spp.service`: root, `/usr/bin/python3 /home/pi/wall_e-Mini/pi_app/cli/spp_server.py`, `Restart=always`, `RestartSec=5`, after `bluetooth.service` and `bt-pin-agent.service`. A new root service needs a unit file in `/etc/systemd/system`, `daemon-reload`, `enable --now` (Kevin, by hand; auto-deploy never installs or restarts root services).

Web Bluetooth in Chrome on Android:

- `requestDevice` needs a user gesture and a secure context (HTTPS); `filters: [{services: [uuid]}]` lists only devices advertising the service (https://developer.chrome.com/docs/capabilities/bluetooth). The Drive page is served over Tailscale HTTPS and on the LAN; on plain-HTTP LAN Web Bluetooth is not available.
- `writeValueWithoutResponse` and `writeValueWithResponse`: Chrome 85+, Android included (https://developer.mozilla.org/en-US/docs/Web/API/BluetoothRemoteGATTCharacteristic/writeValueWithoutResponse). Notifications: `startNotifications` + `characteristicvaluechanged`.
- Reconnect in the same page load: `device.gatt.connect()` on the kept device object, with backoff, is the documented pattern (same Chrome page); characteristics must be fetched again. No gesture is documented as needed; UNCONFIRMED on the Pixel.
- Page reload: `navigator.bluetooth.getDevices()` is still behind a flag on Android (`#enable-experimental-web-platform-features`, persistent permissions via `#enable-web-bluetooth-new-permissions-backend`) per https://github.com/WebBluetoothCG/web-bluetooth/blob/main/implementation-status.md and https://googlechrome.github.io/samples/web-bluetooth/get-devices-async-await.html. So after a reload the operator taps CONNECT BLE again. The page uses `getDevices()` when it exists.
- Installed app (PWA, standalone): UNCONFIRMED; nothing found either way.
- Hidden page: an old Chromium review lists "tab no longer in foreground" among the cases that drop the GATT connection (https://codereview.chromium.org/1611773002); current behaviour UNCONFIRMED. Timers of a hidden page are slowed either way. The page reconnects when visible again.
- MTU: Chrome on Android asks for a larger ATT MTU (https://github.com/WebBluetoothCG/web-bluetooth/issues/383); the page cannot read the MTU (a `getMTU()` is only proposed there). What Chrome does with a write-without-response longer than MTU-3 is UNCONFIRMED. Decision: every packet fits 20 bytes, so nothing depends on the MTU exchange.
- Connection parameters: a web page has no API for connection priority. Android's "balanced" default is 30-50 ms; its supervision timeout default is UNCONFIRMED (one tracker post gives 1 s: https://issuetracker.google.com/issues/37074926). A peripheral can only request an update; the phone decides (https://groups.google.com/g/android-midi/c/awtanDwxaCQ/m/7mkT2BojBgAJ); Android accepts requests and enforces them, also very short timeouts (https://e2e.ti.com/support/wireless-connectivity/bluetooth-group/bluetooth/f/bluetooth-forum/610132/android-le-connection-update-terminates-with-reason-connection-timeout).
- BlueZ peripheral: plain `RegisterAdvertisement` (Type, ServiceUUIDs, LocalName) and the characteristic flags `write`, `write-without-response`, `notify` are not experimental in 5.66 (https://raw.githubusercontent.com/bluez/bluez/5.66/doc/advertising-api.txt, https://raw.githubusercontent.com/bluez/bluez/5.66/doc/gatt-api.txt). Advertising intervals would need `-E`; not used. BlueZ has no D-Bus call for a peripheral connection-parameter request (https://bugreports.qt.io/browse/QTBUG-101308).

Radio sharing:

- One chip does Wi-Fi, BR/EDR and LE on one antenna. No measured numbers for BLE latency on this chip were found. Reports: Cypress acknowledged coexistence problems (https://github.com/raspberrypi/linux/issues/1402); 2.4 GHz Wi-Fi misbehaving with Bluetooth on (https://lists.debian.org/debian-arm/2021/03/msg00053.html); newer coexistence firmware settings trade Bluetooth for Wi-Fi (https://github.com/RPi-Distro/firmware-nonfree/issues/33). The usual fix is 5 GHz Wi-Fi.
- Open risk (2026-12-17): the BMS BLE link took 1-8 minutes to come back after service restarts while the robot was on 2.4 GHz Wi-Fi (4 s on 5 GHz the days before). A BLE peripheral link adds one more connection on the same radio. Measure it (6.9, step 6).

### 6.3 Where the GATT server runs: a new root service `wall-e-ble`

- `pi_app/cli/ble_server.py`, unit `bin/wall-e-ble.service`, root, `Restart=always`, `RestartSec=15`.
- Not inside `wall-e-spp`: the brief requires that a BLE failure never block or crash the SPP relay. A separate process gives that for free (a GLib or D-Bus hang, an exception, BlueZ refusing the registration); it also lets the stand test stop one transport and keep the other.
- Not inside wall-e: auto-deploy restarts wall-e, which would drop the BLE link at every deploy, and a GLib main loop and D-Bus callbacks do not belong in the control process.
- Root: same as `wall-e-spp`; the relay listener in wall-e accepts root or its own user (`SO_PEERCRED`). A non-root user would probably work (the D-Bus policy above) but was not tried.
- A registration failure logs and exits; systemd tries again after 15 s. If bluetoothd restarts, the service exits and registers again. If the advertisement is refused, the GATT service stays and the advertisement is retried every 60 s.
- It never disconnects a device, never scans, pairs, or touches adapter settings. The BMS link is not touched. It does not call `Device1.Disconnect` even for an outsider, because a dual-mode phone's BLE and SPP links can share one device object and that call would drop the SPP link too.

### 6.4 Threat model (round-3 review, 2026-12-17)

In plain words:

- Anyone within radio range can connect to the robot's BLE service; the pairing agent accepts everyone, so pairing proves nothing. They can also listen to the air and, with special radio tools, try to inject packets into someone else's connection.
- What must never happen: an outsider drives, arms, clears an E-STOP, keeps the robot alive after the phone has gone, or switches the phone's BLE link off for good.
- The drive token is the only secret. It never crosses the air.

The first BLE build (commit `917b3d5`) failed this. BlueZ sends a notification to every subscribed central, so an attacker could read the phone's tag, start his own handshake with that tag, let the phone answer the attacker's nonce on the air, replay that answer and become the phone's driver. He could also make the robot broadcast an "unauthorized" error with the phone's tag, which switched the page's BLE off. And two attacker connections re-sending LINK could keep the phone refused for ever.

What stops it now:

1. No notifications. The phone READS its mailbox from TX. BlueZ 5.66 passes the reading central (`device`) to `ReadValue` (and to `WriteValue`). Fourth review: if BlueZ ever omits `device`, the read or write is refused with an ATT error (`org.bluez.Error.NotAuthorized`), counted (`BleBridge.no_device`) and logged once; before, the code fell back to the key `"unknown"`, so every such central would have shared one session and one mailbox. BlueZ passes the device, so a HELLO, an error or a status meant for one central is never sent to another. AcquireNotify was checked and does not help: in BlueZ 5.66 the AcquireNotify socket also ends in `send_notification_to_devices`, which sends to every central (`src/gatt-database.c`, https://raw.githubusercontent.com/bluez/bluez/5.66/src/gatt-database.c). Reads allow several connected centrals, so no "one central at a time" rule is needed, and nothing ever disconnects a device. The BMS is a different connection (the robot is the central there) and is not touched.
2. Both sides bring a nonce. The phone sends a 16-byte nonce in LINK; the robot sends its own in HELLO. The answer is HMAC-SHA256(token, "walle-ble-v2|auth|Nr|Np|pid"), and the session key is K = HMAC-SHA256(token, "walle-ble-v2|key|Nr|Np|pid").
3. Every frame carries a 6-byte MAC, HMAC(K, "F" + frame). The relay checks it in constant time and drops and counts a bad one. Within a session the rising sequence number stops a replay; a new session has a new K, so a frame recorded in another session fails. Every status carries HMAC(K, "S" + status), and AUTH_OK carries HMAC(K, "A" + 0x82): the page acts only on what verifies. A forged status cannot fake an E-STOP or disarm acknowledgement or a fresh status counter.
4. The page answers ONE HELLO, only while it is in its own handshake on the connection it opened, and never after AUTH_OK. An error outside its handshake is ignored; an error inside it means "retry later" with backoff, except `bt_needs_token` and `unauthorized` (2026-12-18): one try every 30 s (`BLE_REFUSED_RETRY_MS`), the reason stays on the card until an attempt gets a HELLO or no fresh refusal came for 75 s (then the real fault shows and the normal backoff returns), and DISCONNECT BLE stays available. Nothing the robot or an attacker sends can change the saved CONNECT choice or stop the retries: only the button does (`bleHandshake`). A spoofed ERROR costs at most 30 s after the spoofer leaves.
5. Slots: the age that protects a young connection counts from the BLE connection, not from its LINK; one LINK per connection (another LINK, or one after a failed handshake, is refused and closes that session; the connection stays muted until it ends, or for `RELINK_MUTE_S` = 5 s after its last LINK in case BlueZ's disconnect signal was missed); a failed handshake closes that session; a connection younger than 1 s is never evicted; one slot is reserved for an authenticated phone.
   Fourth review: the round-3 address cool-down is REMOVED on both transports (BLE and serial). An attacker can send with the phone's Bluetooth address and fail a handshake on purpose; each failure put that address on a 5 s cool-down, so repeating it kept the phone itself out. No slot rule depends on an address any more; the BLE mute belongs to one connection and ends with it (test `test_address_spoof_loop_cannot_keep_the_phone_out`, serial `test_conn_table_has_no_address_cool_down`).
6. Link encryption is on by default (`encrypt-write` on RX, `encrypt-read` on TX; `WALL_E_BLE_REQUIRE_ENCRYPTION=0` turns it off for a bench test only).

What encryption gives here: the robot's agent is NoInputNoOutput, so pairing is "Just Works". With LE Secure Connections (the controller has `secure-conn` on; Pixel phones support it) Just Works protects against listening and against injection by someone who did not take part in the pairing. It does NOT authenticate: anyone can pair, and a man in the middle during the first pairing is not detected. The authenticated flag variants need a pairing with a passkey or numeric comparison, which this agent cannot do, so they are not used. The MACs in item 3 are the real gate; encryption keeps the statuses and the frames from being read on the air. The first CONNECT BLE shows Android's pairing prompt once.

What an attacker in radio range can still do:

- Jam the radio, or keep cycling fresh connections (a new random address each time, or the phone's own address) so the two unauthenticated slots stay busy: the BLE or serial link then does not work, or the phone needs several retries. This remains possible and is equivalent to jamming; it cannot be prevented by protocol. The phone's other links and the deadman are unaffected (neutral in 500 ms, disarm at 5 s). He cannot hold the phone out by its address (no address cool-down) and cannot evict an authenticated phone.
- Overwrite the phone's bond: the robot's pairing agent (`bt-pin-agent.service`, NoInputNoOutput) accepts every pairing and the adapter is discoverable for ever. Someone who pairs with the phone's address can replace the bond, and with it the link key the phone's encrypted connection needs; the phone then has to pair again. This is not a way to drive (the token gate holds), but it breaks the link. After the phone is paired, Kevin switches the accept-everything agent and permanent discoverability off by hand (`sudo systemctl disable --now bt-pin-agent`, `bluetoothctl discoverable off`, and stop whatever runs `bt_always_discoverable.sh` at boot; the unit for it is not in this repo); pairing a new phone then needs them on again for a moment. Nothing in this branch changes them.
- Read the compact statuses when encryption is off (armed, E-STOP, battery). He cannot act on them.
- Relay the phone's own encrypted traffic with delay: frames older than the age bound are not executed.

### 6.5 GATT service

- Service `5a1e0001-77a1-4c3e-9d1f-6b2f0e7a1c55`, advertised with the local name `walle`.
- RX `5a1e0002-...`: flags `write`, `write-without-response`, `encrypt-write`. The phone writes LINK, AUTH (with response) and command frames (without response).
- TX `5a1e0003-...`: flags `read`, `encrypt-read`. Each central reads its own mailbox: nothing, HELLO, ERROR, AUTH_OK, then the newest status.
- The page reads every 100 ms during the handshake and every 200 ms after (`READ_UP_MS`), between frame writes: Chrome on Android runs one GATT operation at a time, so the page runs one queue: the newest frame of each kind, or a read when one is due.
- Scheduler (fourth review, `bleSchedule`, a pure function tested under node): never two GATT operations at once. Frames go E-STOP, disarm, neutral first, then in queue order. A due read takes the next free slot whatever the queue holds; only ONE urgent frame (E-STOP, disarm, neutral) may go just before it. And two reads never follow each other while frames wait, so a slow read at a long connection interval cannot shut the heartbeat out. Before, a read ran only when fewer than 2 frames were queued: a busy queue (heartbeat, drive, E-STOP repeats) could stop the statuses, and the E-STOP repeat then never saw its acknowledgement. Tests: a saturated queue still reads every 200 ms (plus the operation in flight and one urgent write); an E-STOP under a full queue is latched and acknowledged within one read period.
- A status counts for the link only when its MAC verifies, its status counter is new (the same status read twice does not count: a stuck relay cannot look alive) and its `rx_seq` (the newest frame the robot received on this link) is within 50 of what the page sent (`bleStatusFresh`): a link that only delivers downwards does not count either.

### 6.5b Age bound over BLE: the counter is stamped at the READ (fourth review)

The problem: the hub stamps a status counter when it builds the status (5 Hz). Over BLE the status then waits in the mailbox until the phone reads it (5 Hz too). That wait, 0 to 200 ms, counted in the bound now - sent(sc) - hold; the two 5 Hz clocks drift slowly, so the wait stays the same for seconds. With the downlink and uplink on top, the bound passed 250 ms for a large part of every second, or for seconds at a time.

The fix (`ble_server.BleSession.read`, `BleSession.write`; `PhoneLinkHub._relay_bound`; `ble_link_proto.round_trip_bound`):

- The relay serves every read. Each read of a status gets its own counter (16 bits, random start, per connection), and the relay records the moment it served it in a ring of the last 32 (`READ_RING`). The status CONTENT is still the newest one from the hub; only the counter and its time are the relay's.
- A counter is minted only while the hub's newest status is younger than 0.5 s (`HUB_STATUS_FRESH_S`; the hub sends 5 a second). A relay whose wall-e side went quiet serves the same bytes again; the page does not count a repeated counter (`bleStatusFresh`), so the link shows STALLED, as before.
- The page keeps BLE counters apart from the hub's (`bleSc`, `bleScAt`): BLE frames echo the BLE counter and how long the page has held it since that read came back; Wi-Fi and serial frames echo the hub's counter. A BLE status no longer feeds the hub's counter. Arm is ready with either counter younger than 0.8 s.
- For each incoming frame the relay computes the bound with the hub's rules (`round_trip_bound`): now - read_time(sc) - hold. OLD (no bound): no counter, a counter not in this connection's ring (never served, from another connection, or pushed out of the ring), a hold that is negative, saturated or over 1000 ms, a bound below -10 ms (a hold longer than the time since the read).
- The relay passes the bound upstream with the frame: `ab` (seconds, absent = OLD) and `at` (its `time.monotonic()` when the frame arrived). For a link that came over the authenticated local listener as `ble` the hub uses age = ab + (now - at) instead of its own ring; absent `ab`, or a transit below -10 ms, is OLD. Wi-Fi and serial frames never use `ab`/`at` (a Wi-Fi client cannot send its own bound).
- Same clock: the relay and wall-e run on the same host (the abstract Unix socket is local to the host, and `SO_PEERCRED` shows a root or wall-e process) and both read `time.monotonic()`, which on Linux is `CLOCK_MONOTONIC`, one clock for the whole system since boot; neither unit file sets up a separate time namespace (`bin/wall-e-ble.service` has no sandboxing options). Checked at run time too: the relay's open line carries its clock (`mono`), and wall-e refuses the BLE link (logged) unless it is within -10 ms .. +2 s of its own. A relay clock BEHIND only makes bounds longer (safe); one AHEAD by more than its transit plus 10 ms is caught at the open line and on every frame. The correctness rests on the shared clock; the check catches a gross mistake, not a small offset.

What the bound now is: the read's downlink (the relay serves the read, the response goes in the next connection event, Chrome resolves it) + the frame's wait in the page's queue + its uplink (next connection event) + a millisecond from the relay to wall-e. The read period is not in it: the hold subtracts the time the page held the counter. So 5 Hz reads are enough.

Numbers, from a simulation of the page's loop and the radio (`bleSchedule`, heartbeat 100 ms, drive 66 ms, reads every 200 ms; a read = request at the next connection event, served 3 ms later, response at the event after, 8 ms in the phone; a write leaves at the next event after 3 ms, reaches the relay 3 ms later; 40 random phases, 60 s each):

| connection interval | bound now (median / worst) | frames OLD now | before (median / OLD) | longest gap without a fresh frame, now |
|---|---|---|---|---|
| 30 ms | 95 / 162 ms | 0 % | 199 ms / 25 % (stalls up to 2.4 s) | 120 ms |
| 50 ms | 155 / 210 ms | 0 % | 263 ms / 61 % (stalls up to 6 s) | 150 ms |
| 100 ms | 254 / 300 ms | about 63 % | 326 ms / 96 % | unbounded at some phases |

- At 30 and 50 ms every frame passes, with 40 to 90 ms of margin.
- At 100 ms the link stays unusable for driving: the downlink and the uplink take about one interval each, and a read takes one to two intervals during which frames wait. It fails closed (frames OLD, the deadman stops). 100 ms should not persist: when the phone connects outside the robot's 30-50 ms range the kernel asks for 30-50 ms (6.8). If the stand test (6.9 step 1) shows a long interval anyway, narrow `MinConnectionInterval` / `MaxConnectionInterval` in `main.conf` (6.8).
- Not modelled: retransmissions after radio loss (each lost packet adds one interval; a frame then may be OLD, the next one is fresh) and Android's own scheduling delays. The stand test measures `oldest run` and `too old` per link.

Tests: `test_polled_mailbox_at_the_worst_phase_is_not_old` (statuses at 5 Hz, reads at 5 Hz, the status 199 ms old when read: no frame OLD at 30 and 50 ms; the old bound would have been over 250 ms for every one), `test_relay_bound_validity_rules` (unknown counter, hold longer than the time since the read, saturated hold, a frame 300 ms late is OLD), `test_counter_from_another_connection_is_unknown`, `test_read_ring_overflow_makes_the_oldest_counter_unknown`, `test_every_read_gets_its_own_counter_but_only_while_the_hub_is_fresh`, `test_hub_takes_the_relay_bound_only_for_ble`, `test_ble_relay_must_share_the_hosts_monotonic_clock`.

### 6.5a Handshake (version 2)

1. The page connects, then writes LINK `[0x10, 2, Np (16)]` with response.
2. The relay opens one connection to the wall-e listener: `{"ev":"open","addr":...,"link":"ble"}`, `{"type":"link","v":2,"pn":Np}`.
3. wall-e answers `hello` with Nr; the central's mailbox becomes HELLO `[0x81, Nr]`.
4. The page writes AUTH in three parts with response: pid (8 bytes) + the 32-byte answer.
5. wall-e checks it (constant time); on success it hands the relay K (on the local Unix socket only; K never goes on the air) and the mailbox becomes AUTH_OK `[0x82, MAC]`. On failure the mailbox becomes ERROR and the session closes.

Before AUTH_OK the relay forwards nothing but the handshake; wall-e ignores everything else too, the E-STOP included (as on serial). No answer in 3 s: wall-e closes; an unauthenticated session lives at most 5 s.

Handshake writes are WITH response: they happen once, must arrive whole and in order, and a failure must show at once. Frames are WITHOUT response: a lost one is replaced by the next.

### 6.6 Packet format (every packet 20 bytes or less: works at ATT MTU 23)

Little endian. Python: `pi_app/io/ble_link_proto.py`; page: the PURE block of `teleop.py`; tested against each other under node, the MACs included.

Command frame, 19 bytes:

| bytes | field | meaning |
|---|---|---|
| 0 | kind | 1 hb, 2 drive, 3 arm, 4 disarm, 5 estop, 6 clear_estop, 7 speed |
| 1 | flags | bit 0 rc_in_hand (arm), bit 1 sc/sh present |
| 2-5 | seq | uint32, the page's one sequence counter |
| 6-7 | sc | uint16, newest status counter the phone holds |
| 8 | sh | uint8, how long it held it, 4 ms steps, floored; 255 = 1020 ms or more = OLD |
| 9-10 | a | int16: drive left x 10000; arm hold_ms (uint16); speed index |
| 11-12 | b | int16: drive right x 10000 |
| 13-18 | mac | HMAC-SHA256(K, "F" + bytes 0-12), first 6 bytes |

Budget: 13 bytes of fields + 6 of MAC = 19 of 20. The phone time `t` (4 bytes, diagnosis only) was dropped to make room; BLE frames reach the hub without `t`, which only the gap log uses. The E-STOP and the disarm have their own kind byte. A 6-byte (48-bit) MAC: a forger has one guess per frame, about 25 a second; 2^47 guesses take 180,000 years.

Mailbox (TX reads):

| packet | bytes |
|---|---|
| empty | 0 |
| HELLO | 0x81, Nr (16) = 17 |
| ERROR | 0x83, code (1 unauthorized, 2 bt_needs_token, 3 busy) = 2 |
| AUTH_OK | 0x82, HMAC(K, "A" + 0x82)[:6] = 7 |
| STATUS | 0x84, flags (armed, estop_latched, estop_clear_gated, link_hold, has_driver, is_driver, rc present, sc present), rc bits + speed index, tripped reason, heartbeat age ms u16, battery cV u16, sc u16 (the relay's read counter, 6.5b), rx_seq u16, HMAC(K, "S" + bytes 0-11)[:6] = 18; encoded per read |

The compact status carries what the page acts on; the page merges it over the last full status. The RTT echo, the speed cap and the deadman number come only over Wi-Fi.

### 6.6a The relay never blocks

- Lines to wall-e go through a bounded queue (64) and a writer thread with a 0.5 s send timeout; connecting has a 0.5 s timeout. A wall-e that stops reading closes the session; the GLib loop (every write and read of every central) never waits on wall-e. The page notices no fresh status within 3 s, reconnects with backoff, and a new LINK opens a new upstream connection, so a restarted wall-e is picked up.

### 6.7 Page

- MORE panel, the Bluetooth card now has two sections: BLUETOOTH SERIAL (unchanged) and BLUETOOTH LE with its own CONNECT BLE button, badge and counters (frames sent, write errors). The choice is kept in the page's storage.
- Header indicator: `linkView` takes the BLE status time as a fifth argument and names every link that delivered a status within 1 s: WIFI, BT, BLE, joined with `+`, or LINK DOWN (same rule, same 2 s grace).
- Sending: `send()` hands every message to BLE too. The same `btQueuePush` queue: one GATT operation in flight, the newest frame of each kind wins, a neutral, a disarm and an E-STOP always go out. Each frame gets its MAC just before it is written. The E-STOP and disarm repeat (every 100 ms until a status from any link shows it) covers BLE, and a verified BLE status acknowledges them.
- Reconnect within the page: on `gattserverdisconnected`, a refused or failed connect, a robot `busy` during its handshake (after a `bt_needs_token` or `unauthorized` one try every 30 s instead, 2026-12-18), a handshake with no answer in 4 s, or an authenticated link with no fresh verified status for 3 s, the page disconnects and calls `device.gatt.connect()` again after 0.5, 1, 2, 4, then 5 s (`bleBackoffMs`); each try is a new BLE connection. Not while the page is hidden. After a reload: `getDevices()` if Chrome has it, else the card asks for a tap. None of this changes the saved CONNECT choice.

### 6.8 Connection parameters

- From the page: nothing can be set (no Web Bluetooth API).
- From the robot, as a peripheral: BlueZ has no D-Bus call. The Linux kernel itself sends an L2CAP connection-parameter update request when a central connects with an interval outside the robot's configured min..max, and the request carries the configured latency and supervision timeout (`l2cap_le_conn_ready` in `net/bluetooth/l2cap_core.c`, https://github.com/torvalds/linux/blob/master/net/bluetooth/l2cap_core.c). The configured values are today's defaults: 30-50 ms, latency 0, supervision timeout 420 ms. So if Android connects with an interval outside 30-50 ms, the robot already asks for 30-50 ms and a 420 ms supervision timeout; if Android picks inside that range, nothing is asked and Android's own timeout stays.
- To force the request, `/etc/bluetooth/main.conf` `[LE]` `MinConnectionInterval`, `MaxConnectionInterval`, `ConnectionSupervisionTimeout` can be narrowed. These are the defaults for every LE connection, the BMS link included, and need a bluetoothd restart. Not done; an option after the first stand test (6.9 step 5).
- Whether Android accepts the request, and its timeout when it does not get one: measure (6.9).

### 6.9 Install (Kevin, by hand) and stand test

Install (nothing new from apt or pip):

1. Merge the branch; auto-deploy restarts wall-e with the third link in the listener (inert until a relay connects).
2. Read the LE states once, read-only: `sudo hciconfig hci0 lestates`. Look for the lines that combine connectable advertising with the master (central) role and with the slave (peripheral) role. If connectable advertising with a central connection is missing, BLE cannot run while the BMS is connected: stop here and tell Claude.
3. `sudo cp bin/wall-e-ble.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now wall-e-ble`
4. `journalctl -u wall-e-ble -n 20`: expect "BLE GATT service registered" and "BLE advertisement registered". `bluetoothctl show` should then list ActiveInstances 1.
5. Off: `sudo systemctl disable --now wall-e-ble`. The SPP relay and Wi-Fi are not affected either way.

Stand test, robot on the stand, wheels off the ground, Kevin starts each step. Run every step once with serial only (stop `wall-e-ble`), once with BLE only (DISCONNECT BLUETOOTH serial), the same measurements each time, on 5 GHz and on 2.4 GHz Wi-Fi.

0. Gate: the phone's CONNECT BLE chooser lists "walle" while the BMS is connected (journal: BMS polls). If not: the controller cannot advertise with the BMS link up; stop.
1. Connect: CONNECT BLE; Android shows its pairing prompt once (encryption, 6.4); the card goes HANDSHAKE then UP, the header shows WIFI+BLE. Note the status read rate the card's counters imply and the round trip of a read (it adds to the age bound). Reload the page: note whether it reconnects without a tap. Same in the installed app.
2. E-STOP over BLE alone (Wi-Fi off on the phone, serial off): latch and the journal line `E-STOP pressed: latched (link ble`. Disarm over BLE alone.
3. Frames too old and gaps: 5 minutes of driving on the stand with Wi-Fi off; from the journal summaries per link: too old, late, max gap, gaps over 500 ms; and the card's write errors.
4. Range on foot, phone Wi-Fi off: walk away; note where the card goes STALLED and where the deadman trips; compare with serial at the same spot.
5. Time to notice a dead link: switch the phone's Bluetooth off mid-drive: time from the switch to neutral (deadman, 500 ms) and to the journal's "phone link down" line (BlueZ disconnect) for BLE and for serial. Note the supervision timeout this shows; decide on 6.8.
6. Effect on the BMS and on Wi-Fi: with the BLE link up and driving for 10 minutes, count BMS dark lines and BMS poll gaps, and the Wi-Fi gap counts in the summaries; again with BLE off. On both bands.
7. Lock the phone for 2 minutes on the page, wake it (no reload), arm.
8. While a laptop opens GATT connections to "walle" in a loop (and, separately, RFCOMM connections), connect the phone over BLE: it must get through within a few retries.
9. A second phone with the page but a wrong token: refused, journal line, the first phone unaffected.
10. A second central connected and reading TX while the phone drives (for example nRF Connect on another phone): it reads nothing but its own handshake mailbox; the phone's card shows no bad status MACs.

## 7. First live test (2026-12-18, 23:12-23:32, robot parked and disarmed, no motion)

Installed: main `de70e16` (the merge of `feat/phone-ble-transport-r4`) deployed at 23:15:07; `wall-e-spp` restarted at 23:16:03 ("Phone link relay ENABLED"); `wall-e-ble` installed and started at 23:16:12 (Kevin's go, 22:38). Test phone: a Kyocera E6921 (Android 10, Chrome 158), driven over ADB; the Drive page in a normal Chrome tab.

What was seen:

- Serial: Android's scan found "walle", pairing needed no PIN, Chrome's port chooser listed walle. The relay connected to wall-e.
- BLE: the CONNECT BLE chooser listed walle and the phone connected WHILE the BMS link was connected. `hciconfig hci0 lestates` does not list "Connectable Advertising State and Central Role combination", so on paper this chip cannot do it; it does. Gate 0 of 6.9 passes. No Android pairing prompt appeared.
- BMS polling was not disturbed: 0 "BMS link DARK" lines from 23:16:46 on, data age at most 9.7 s, with BLE advertising and ten BLE connections in that time. (The dark spell 23:15:48-23:16:46 is the usual one after a wall-e restart.)
- Every Bluetooth link was REFUSED by wall-e: "phone bt link refused ... the drive token is off" (14 lines). `run_main.sh` exports `WALL_E_TELEOP_TOKEN=""` (Kevin, 2026-06-11: trusted home LAN, no token wanted), and section 3.4 refuses Bluetooth outright in that mode. So no Bluetooth link came UP and nothing was measured on one.
- Wi-Fi with the new page, 5 minutes idle: 2,920 frames, 2,845 won, 0 late, 75 too old, 4 gaps over 500 ms (all while a Chrome chooser covered the page).
- E-STOP once, Wi-Fi only (no Bluetooth link to isolate): "teleop E-STOP pressed: latched (link wifi, client ph-...)". The new journal line works. The latch was left on; it clears with an RC ch3 cycle and two taps on the page.

Found, not fixed:

- FIXED 2026-12-18 (`fix/phone-link-refusal-reason`): the card now shows the refusal in plain words. Serial: the refusal line arrived, then the read error for the close overwrote it. BLE: the refusal was read, then the retries' Android GATT errors overwrote it. Key off and wrong key: serial stops until a tap on CONNECT BLUETOOTH (as before); BLE retries every 30 s with the reason kept on the card. Was: the page does not show why a Bluetooth link was refused. The serial card says "Link lost: An unknown system error has occurred", the BLE card "Connect failed: GATT operation failed for unknown reason". The robot's reason (`bt_needs_token`) should reach the card.
- After a refusal the serial card does not retry and the BLE card retries 10 times; after a reload neither tries again. Expected after a refusal, so auto-reconnect is still not shown.
- With phone-only control, the E-STOP latch cannot be cleared without the RC remote (ch3 cycle). That needs a phone-side clear before the remote goes away.

Still open (all of 6.9 steps 1-10 with an authenticated link): timing per link, E-STOP over Bluetooth alone, reload, range, the BMS with a link carrying frames. They waited for Kevin's decision on the drive token: on since 2026-12-19 (Kevin).

Undo: `sudo systemctl disable --now wall-e-ble`; `WALL_E_SPP_RELAY_ENABLED=0` on the `wall-e-spp` unit and a restart of it; a revert of `de70e16` for the page. On the Kyocera: Bluetooth settings, walle, Forget.

## 8. Night of 2026-12-18/19: tests without the key, and the Bluetooth chip hang

Robot parked and disarmed, key still off (on since 2026-12-19, Kevin), test phone the Kyocera E6921. Times are the robot's clock.

Wi-Fi with the new page, clean 15 minutes (23:42-23:57, phone on 5 GHz at -36 dBm, robot on 2.4 GHz at -61 dBm): 8,955 frames, 262 too old (2.9 %), 10 gaps over 500 ms, longest 2.8 s, in clusters of 11-30 frames. The cause is the robot's 2.4 GHz link, not the page: `docs/phone_link_20261217.md`, "Wi-Fi freezes on 2.4 GHz".

Phone asleep 2 minutes, then awake, no reload: the page sent at full rate for 30 s, then about one frame a second, then nothing; the link was back 5 s after the wake. The robot did not close the link while the screen was off. The link-down line then said "max gap 504430 ms" (the 10 s summaries show 33.9 s): a statistics bug, not fixed.

The E-STOP latch is in memory only: the wall-e restart at 01:35:09 cleared the latch set at 23:31:59.

The page fix (`3751661`: refusal reason on the cards, BLE retry every 30 s after a key refusal, forgotten after 75 s without a fresh one; Grok review 520e3dbd, one finding, fixed) is deployed since 01:35:09. Not seen on a phone: the chip hang below came first.

### The hang

- 23:26: ten BLE connect-and-refuse cycles, all clean ("linked" / "session closed" ten times each).
- 23:59:15: the next BLE round. Android's own history: the phone dropped its bond with "walle" at 23:59:59 and failed to pair again at 00:07. From then on `wall-e-ble` logged no "linked" at all. bluetoothd: "Device is already marked as connected" at every attempt; kernel 00:03:52: "hci0: Opcode 0x200a failed: -16".
- The robot kept two links to the phone: a classic one (authenticated, encrypted, up since the pairing at 23:25; BlueZ also showed a media `player0` for it, so Android had connected an audio profile to the robot) and an LE one stuck in state 7. Both stayed with the phone's Bluetooth switched off for minutes.
- The BMS link stayed connected through all of this, until the wall-e restart at 01:35:09. After it the BMS was never found again ("Device ... was not found").
- 01:53:52 `bluetoothctl disconnect` cleared both links. An LE scan then found 0 devices in 12 s. 01:58 `btmgmt power off` / `power on`: since then every HCI command times out ("command 0x2008 tx timeout", -110), page scan and inquiry scan are off. The controller no longer answers.
- A mgmt power cycle does not reset this chip (no BT_REG_ON toggle, no firmware reload). The real resets are a reboot, or an unbind / bind of the serdev driver. Neither was done unattended (Grok 2e8e0e40: leave it; a stuck close on a dead controller could take ssh with it). The dark BMS is covered by the charger design (wake pulses, no rescue above 46.8 V).

### What it means for the design

- The built-in chip was doing four jobs: Wi-Fi, the BMS link as central, classic serial, and BLE as peripheral. `lestates` says it does not support central and peripheral together. It did for 40 minutes, then the controller hung and took the BMS link with it at the next restart. Section 7's "gate 0 passes" holds only for that first connection.
- Do not run another BLE (peripheral) test on the built-in chip without `btmon` recording and Kevin present. Options to decide with him: serial only on the built-in chip; or a second Bluetooth adapter for the phone link, so the BMS link has the built-in chip alone.
- One phone bonded for classic serial and connecting to an "encryption required" GATT service is the likely trigger for the dropped bond (cross-transport keys with a Just Works agent). Not proven: no `btmon` trace exists.
- After pairing, Android connects media audio to the robot. Either the audio plugins in bluetoothd go off, or "Media audio" is unticked on the phone, so no idle classic link stays up.

### After the reboot (2026-12-19 08:16, Kevin's go)

- Back in 51 s. The controller loaded its firmware and answers again (PSCAN ISCAN), the BMS link was up 21 s after the boot (47.30 V, SOC 74 %), camera and services normal, 0 Traceback.
- `wall-e-ble` was disabled before the reboot and is not running. Enable it only for a watched test (`sudo systemctl enable --now wall-e-ble`).
- The Kyocera's pairing was removed on the robot (`bluetoothctl remove`), so no idle classic link comes back by itself. The phone may still list "walle"; pair again for the next test.
- Still not seen on a phone: the refusal texts of `3751661`.

## 9. Pairing is the lock (2026-12-19, branch `feat/bt-pairing-gate`, not deployed)

Kevin's decision (2026-12-19): no typed key for Bluetooth, ever. Do what products do: the robot takes a new phone only during a pairing window opened on purpose, and only paired phones get the Bluetooth serial link. The Wi-Fi drive key is OFF again (`run_main.sh`, as from 2026-06-11 until the morning of 2026-12-19). Not wide open: a phone that is not paired gets nothing. Scope: serial only. BLE is unchanged (key-gated, so refused while the key is off; `wall-e-ble` stays disabled).

Code: `pi_app/io/bt_pairing.py`, `pi_app/cli/spp_server.py`, `pi_app/web/phone_link.py`, `pi_app/web/teleop.py` (routes and the PAIRING section of the Bluetooth card), `bin/bt_pair_agent.py`, `bin/walle-bt-pair-agent.service`, `bin/install_bt_pairing.sh`. Tests: `pi_app/tests/test_bt_pairing.py`.

### 9.1 How it works

- `wall-e-spp` (root) is the only process that talks to BlueZ (D-Bus, `org.bluez.Adapter1` and `Device1`). The drive process (user pi) never does.
- The drive process asks `wall-e-spp` over a local socket (`\0wall_e_bt_ctl`, one JSON line each way): status, open, close, forget. `wall-e-spp` answers only root and the drive user (`SO_PEERCRED`; user from `WALL_E_BT_CTL_USER`, default `pi`). The drive process trusts the answer only from a root process.
- PAIR A PHONE on the Drive page (MORE, Bluetooth card) calls `POST /api/teleop/bt/pairing` over Wi-Fi (home LAN and tailnet only, `peer_guard`; the drive key too if it is ever on). The drive process refuses unless the robot is known to be disarmed: the phone session is not armed and FRESH telemetry (under 1 s old) says not armed (`make_recorder_armed_state`). Stale or missing telemetry is unknown, and unknown counts as armed. Review fix 1: the session's RC provider turns stale telemetry into "disarmed", so it is not used for this.
- Open: `PairableTimeout` and `DiscoverableTimeout` are set to 120 s first, then `Pairable` and `Discoverable` on. BlueZ closes them by itself after 120 s even if every WALL-E process dies. `wall-e-spp` also closes them at 120 s.
- Arming closes the window: the drive process checks every 0.25 s; anything but a known "disarmed" (armed, or unknown) and a window open, it asks for a close. In that state it also asks every 2 s in case a window was opened before a wall-e restart.
- A repeated open while a window is open does not extend it: the answer is the remaining time, from the page and from the control socket alike.
- Open and close requests from the drive process go one at a time, so a close can never be overtaken by an open in flight; after an open the state is read again and the window is closed at once if the robot armed meanwhile.
- At start `wall-e-spp` closes the adapter (not pairable, not discoverable), whatever it finds. BlueZ may make an adapter pairable at boot (not checked on this robot).
- Every second `wall-e-spp` reads the adapter. Found pairable or discoverable outside a window: a journal warning, every Bluetooth link is refused, and it closes the adapter again. Links are accepted again once a read finds it closed.
- Journal lines (`journalctl -u wall-e-spp`): `pairing: window OPEN`, `pairing: window CLOSED (time | armed | drive page)`, `pairing: phone BONDED`, `pairing: device BONDED OUTSIDE a pairing window`, `pairing: phone FORGOTTEN`, `pairing: adapter ... is OPEN outside a pairing window`.
- Forget a phone: FORGET next to it on the card (disarmed only). It also closes that phone's live serial link at once. By hand: `bluetoothctl remove AA:BB:CC:DD:EE:FF` (the live link then ends when BlueZ drops the connection). On the phone: Bluetooth settings, walle, Forget.
- Old helpers present = fail closed: while `/usr/local/bin/bt_pin_agent.py` exists, or `bt-pin-agent.service` is active or enabled (checked at start and every 5 s; a check that fails counts as present), `wall-e-spp` refuses every serial link (`bt_old_agent`) and every window, with the journal line `the OLD pairing agent is still installed`. Reason: with that agent a stranger could re-pair without bonding under a bonded phone's address. So until `bin/install_bt_pairing.sh` has run, serial does not work at all.

### 9.2 What makes a serial link trusted

1. The RFCOMM socket requires an encrypted link: `BT_SECURITY` level MEDIUM (2). Each accepted socket's level is read back too; below 2 or unreadable refuses. Encryption needs a link key, so the phone must have paired. HIGH (3) would need a key made with a passkey or a numeric comparison; the robot has no screen, its agent is NoInputNoOutput ("Just Works"), so with HIGH no phone could connect. If the level does not stick, `wall-e-spp` does not listen at all.
2. The socket is bound to the chosen adapter's address, and the accepted link's local address must be that adapter.
3. Before one byte is relayed, `wall-e-spp` asks BlueZ about the peer address: it must be known, `Paired`, `Bonded` (its key stored) and not `Blocked`. On BlueZ without the `Bonded` property, the stored key file decides (`/var/lib/bluetooth/<adapter>/<phone>/info` has `[LinkKey]`). Paired but not bonded (a temporary "no bonding" pairing, which the kernel allows even when the adapter is not pairable) is refused.
4. The adapter must not be open outside a window, and the old agent must be gone (9.1).
5. Any error (BlueZ not answering, a timeout, an exception) refuses. A refused peer gets one line, `{"type":"error","error":"not_paired" | "bt_open" | "bt_check_failed" | "bt_old_agent"}`, and the connection closes. Nothing reaches the drive process.
6. Only then the relay opens its link to the drive process with `"bonded": true` in the first line. The drive process believes that word only from a root relay (`SO_PEERCRED` uid 0) and only for the serial link. Without it the serial link is refused with `not_paired`, whether the Wi-Fi key is on or off.
7. The phone then names its phone id (`{"type":"auth","pid":...}`); no key. Everything after that is unchanged: sequence numbers, the age filter, the deadman, the single-driver lock, E-STOP on every link.

### 9.2a SDP record and page scan (robot, 2026-12-19 12:01)

The first install's relay died at once with `no advertisable device`. Cause: PyBluez 0.23's `advertise_service` refuses unless the adapter is UP, RUNNING, PSCAN and ISCAN, that is discoverable (`adv_available` in its `btmodule.c`; strace on the robot: an HCI device-info ioctl, then the error, no SDP contact). The old relay only ever worked because the adapter was discoverable for ever. Binding to `""` or to the adapter address made no difference (both failed in a probe on the robot). Now the relay registers its record with `sdptool add --handle=0x1A1E0 --channel=N SP` after deleting that handle (checked on the robot: class 0x1101, the right channel, deleted again). A failure: a journal line, 60 s wait inside the process, exit (no 5 s loop on the adapter).

BlueZ ties connectable to discoverable: with Discoverable off, `hciconfig` shows `UP RUNNING` without `PSCAN`, so nothing can even page the robot. The kernel turns page scan on for devices in its accept list, and BlueZ is expected to put bonded phones there. Check on the robot (9.5 step 3a).

### 9.3 Trust assumptions (plain words)

- The home network and the tailnet are trusted. Anyone on them can open the Drive page, drive over Wi-Fi (key off) and open a pairing window. This was the state from 2026-06-11 to 2026-12-19.
- During an open window anyone in radio range can pair, not only Kevin's phone. The window is short, opened on purpose, only while disarmed, and every new bond is in the journal and on the card. Forget a phone you do not know.
- Pairing is Just Works: it is encrypted but not authenticated. Someone pairing at the same moment as the phone, in range, could get in the middle of that first pairing. After that the stored key protects the link.
- Copying a paired phone's address: a stranger who knows the address cannot make the link encryption work without the stored key. He could try a fresh pairing without bonding under that address. The relay refuses an unbonded pairing, but for an address that IS bonded the bond check would pass. What should stop him: recent Linux kernels hand such a pairing to the agent because a key for that address already exists (from reading the kernel source, not verified on kernel 6.12 here), and the new agent refuses every pairing outside a window. This needs the new agent installed and has not been seen on the robot (check 9.5 step 6).
- Every root process on the robot is trusted: it could claim a bond. Every process running as `pi` is trusted too (it can open a window).
- BlueZ's `Bonded`, `Paired` and `Blocked` properties are true statements about the stored key.
- Until `bin/install_bt_pairing.sh` runs, the old agent is there, so the relay refuses every serial link (9.1). Every bond made while the robot accepted everyone is removed at install (9.4), so no old bond is trusted.

### 9.4 Install (Kevin, by hand, robot disarmed)

1. Merge; auto-deploy restarts wall-e (new routes, new page, key off). Until step 2 the old relay sends no bonded flag, so every serial link is refused (`not_paired`).
2. `cd /home/pi/wall_e-Mini && sudo bash bin/install_bt_pairing.sh`. It:
   - stops and changes nothing if `wall-e-spp` Requires / BindsTo / Requisite an old unit (systemd cannot remove a dependency in a drop-in; the first version's drop-in for `Wants=bt-pin-agent.service` was a no-op, harmless, and is removed). The robot's unit has only `Wants=` and `After=` on `bt-pin-agent`, which do not block a start;
   - moves `bt_always_discoverable` and `bt-pin-agent` (units and scripts) to `/var/backups/walle-bt-pairing/` (root only, never printed: the old agent holds a PIN);
   - installs `walle-bt-pair-agent` and closes the adapter;
   - clean slate: removes EVERY paired device on the serial adapter except the battery BMS (its MAC from `config.py`; if that cannot be read, nothing is removed). Every bond made while the robot accepted everyone would otherwise be trusted at once. Phones are paired again through a window. Only names and the last two address bytes are printed. `--keep-bonds` skips this step;
   - restarts `wall-e-spp` and lists the paired devices left.
   Every `bluetoothctl` and D-Bus call runs under `timeout`, so a hung chip cannot hang the install.
3. Check: `journalctl -u wall-e-spp -n 30` shows `RFCOMM link security level 2`, `Serial link on adapter hci0`, `adapter ... closed at start`, `N bonded phone(s)`. `bluetoothctl show`: Pairable no, Discoverable no.

Undo: `sudo bash bin/install_bt_pairing.sh --undo` puts the two old helpers back, removes the drop-in and restarts `wall-e-spp` (removed pairings are not restored). With the old agent back the new relay refuses every serial link. For the old behaviour also revert the merge.

### 9.5 Checks on the robot (in this order; none could be tested without a real phone)

1. After install: the journal lines of 9.4 step 3; `bluetoothctl show` not pairable and not discoverable after a reboot too (the relay closes it at start whatever BlueZ did).
2. A phone that is not paired: Android's scan does not list "walle"; Chrome's port chooser does not list it; the card says what to do.
3. PAIR A PHONE disarmed: the badge counts down from 120; `bluetoothctl show` Pairable yes, Discoverable yes; the phone finds "walle", pairs without a PIN; journal `phone BONDED`. Leave it: it closes at 120 s (journal `CLOSED (time)`, `bluetoothctl show` both no).
3a. After the window closes with a phone bonded: `hciconfig hci0` shows `PSCAN` (bonded phone in the accept list). If it does not, a bonded phone cannot connect outside a window: stop and report.
4. CONNECT BLUETOOTH: UP, with the key off. Drive on the stand, E-STOP over serial alone.
5. Arm during a window: the journal shows `CLOSED (armed)` within a second. PAIR A PHONE while armed: refused.
6. Address copy (needs a laptop that can set its address, e.g. `btmgmt public-addr`, and `btmon` on the robot): pair from the laptop with the phone's address outside a window. Expected: the agent logs `REFUSED (no pairing window)` or the kernel refuses; the relay never logs the link as bonded. This checks the kernel behaviour 9.3 relies on.
7. FORGET on the card while that phone is connected over serial: its link drops at once (card leaves UP), the phone is gone from the list, the journal says `FORGOTTEN`, and its next CONNECT fails with the "not paired" words.
7a. Before the install (old agent present): the journal says `OLD pairing agent is still installed` and a CONNECT is refused with the "old pairing helper" words. After it: the clean-slate list shows only the BMS (if it was paired at all).
8. `sudo bluetoothctl discoverable on` outside a window: the journal warns, a CONNECT is refused with "open to every phone" words for about a second, then the adapter is closed again.
9. BMS polling unchanged through all of this (no "BMS link DARK").

### 9.6 Second radio

The adapter is chosen per job, default unchanged:
- serial relay: `WALL_E_SPP_ADAPTER` on the `wall-e-spp` unit (hci name or address; empty: the first adapter BlueZ lists, hci0 today);
- BLE relay: `WALL_E_BLE_ADAPTER` on `wall-e-ble` (empty: the first adapter with GATT and advertising, as before);
- BMS: `BmsConfig.bms_adapter` in `config.py`, an hci name (bleak takes names only; empty: bleak's default, as before).
A choice that matches nothing never falls back to another adapter: the relay waits (serial) or exits (BLE). The pairing window and the checks apply to the serial relay's adapter. An hci number can change when a USB adapter is plugged in later; an address does not, so use the address.

### 9.7 BLE later

Converting BLE the same way would take: link encryption is already required on the GATT characteristics (`encrypt-read` / `encrypt-write`); the relay would add the bond check of 9.2 step 3 on the `device` BlueZ passes to every read and write, the `"bonded"` flag on its open line, and the wall-e side would drop the key handshake for BLE (but keep the per-frame MACs or replace them: today their key comes from the drive key). LE pairing goes through the same window and agent. The open risk is the chip: BLE peripheral plus the BMS link hung the controller on 2026-12-19 (section 8), so this waits for the second radio.
