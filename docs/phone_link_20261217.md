# Phone link: what failed on 2026-12-17

Reference for the phone-only control project. All measurements are from 2026-12-17.

## Phone E-STOP (stand test, 16:43:22)

- The E-STOP was pressed while the phone joystick drove the wheels (motor bytes 155 and 149).
- The command went to 126 and 126 in one log line and stayed there. `phone_estop_latched` was true.
- The press left no line in the journal.
- While driving with the phone, the command source flipped from BT to RC for single log lines twice in 2.8 s, and the motor bytes dipped by 7 to 8. Cause: the command file is rewritten in place. Fixed on the branch `feat/phone-bluetooth-link`, not on `main`.

## Phone driving outdoors (17:23 to 17:32)

Phone driving failed on both Wi-Fi networks.

- Heartbeats left the phone every 50 ms and reached the robot 600 ms to 1000 ms apart. The 500 ms deadman held the motors each time.
- Robot-to-gateway ping at the same time:
  - "WHITE ROCK ROAD", 5180 MHz, -69 dBm: 12 % loss (3 of 25).
  - "wwr outdoor", 2.4 GHz, -74 dBm: 10 % loss, worst reply 1.0 s (6 of 60).
- The robot's Wi-Fi sent only 6 kbit/s, so the camera stream is not the cause.
- The robot had been on the 5 GHz profile `preconfigured` since 2026-12-15. It is on "wwr outdoor" again since 17:27.

## Network facts (from the session that manages the network, the Omada controller)

- The access points hear the robot 12 dB to 25 dB weaker than the robot hears them. On 5 GHz the access point sees -80 dBm to -94 dBm. The Pi 5's built-in antenna sits inside the body.
- Every hop between access points is a full re-association. During the failed drive the robot hopped between the Garage and Field access points three times in 90 s.
- The Container access point (2.4 GHz channel 1, BSSID ending da:00:18) has a long-standing fault: strong signal, traffic fails.
- "wwr outdoor" is 2.4 GHz only. It is on South Garage (channel 6), North Garage (channel 11) and Container.
- Field is 5 GHz channel 36 (BSSID ending f8:cc:29).

## Advice from that session

1. Pin the robot to one BSSID for a drive. First try "wwr outdoor" on South Garage.
2. Send `arping -U` after each association (TP-Link case 525969).
3. Use an external adapter with the antenna mounted high.
4. Use a deadman stream that is not on TCP.

Kevin parked the Wi-Fi work the same evening. None of the advice is applied.

## Phone-only control: on branches, nothing installed

- `feat/phone-bluetooth-link`: serial Bluetooth through the existing `wall-e-spp` server, and Web Serial in the Drive page.
- `feat/phone-ble-transport-r4`: BLE on top of it.
- Design: one command stream on every link with sequence numbers, frames older than 0.25 s dropped, E-STOP and disarm on every link, deadman unchanged (0.50 s neutral, 5.0 s disarm). The design is in `docs/phone_bluetooth_link_design.md` on those branches, not on `main`.
- None of this is available on the robot. Do not describe it as available.

## Why it matters

The remote does not disarm on radio loss (`docs/rc_arduino_gps_wiring.md` section 9, finding 2). Until phone-only control works, the phone Drive page is the second stop in FOLLOW_ME, routes and gate pass, and on Wi-Fi it dropped heartbeats outdoors.

## Wi-Fi freezes on 2.4 GHz (measured 2026-12-19, 00:20 to 02:17, robot parked in the garage)

The robot's link on "wwr outdoor" (2437 MHz, channel 6, South Garage, -61 dBm) freezes for 0.5 to 2.9 s, 6 to 13 times per 10 minutes. The freezes start on a 33 s beat (gaps of 33, 64, 99, 233 s). During a freeze the radio sends nothing and reports almost no failed frames; then it sends the queue in one burst and nothing is lost. The 500 ms phone deadman trips on each one.

| Run (ping to the gateway, 20 a second) | Band | Robot Bluetooth | Freezes per 10 min | Longest | Loss |
|---|---|---|---|---|---|
| 00:20-00:56 | 2.4 GHz | busy (phone links stuck) | 13.3 | 3.2 s | 1.25 % |
| 01:03-01:13 | 2.4 GHz | phone's Bluetooth off | 6.0 | 2.9 s | 1.17 % |
| 01:15-01:25 | 5 GHz (`preconfigured`, 5765 MHz, -59 dBm) | same | 0 | slowest reply 43 ms | 0 % |
| 01:27-01:32 | 5 GHz | phone's Bluetooth on | 0 | slowest reply 57 ms | 0 % |
| 02:01-02:11 | 2.4 GHz | controller dead (no Bluetooth at all) | 6.9 | 2.75 s | 0.02 % |

- Ruled out: Wi-Fi scans (none during any freeze; `iw event`, wpa_supplicant and D-Bus all silent, and all three saw manual scans), power save (off), the Wi-Fi watchdog (15 s period, no match), the BMS polling, and Bluetooth as a whole (the last row).
- From a wired Mac at 02:12-02:17: the robot froze twice (2.3 s and 0.5 s, 100 s apart); the Kasa charger plug (2.4 GHz, access point not known) and the gateway did not at those moments.
- So it is the 2.4 GHz path of this robot at this access point: either that radio (something it does every 33 s, for the cell or for this client) or the robot's Wi-Fi chip on 2.4 GHz (the OAK's USB 3 noise sits in that band, next to the Pi's antenna). Not separated yet. Asked the network session about the 33 s beat (02:20).
- A second, separate cause outdoors: wpa_supplicant's `bgscan` is `simple:30:-70:86400`. Above -70 dBm one scan a day; below it a 4 s scan every 30 s. A manual scan opened a 0.4 to 0.7 s gap each time, and each scan is a chance to hop access points. This fits the drive of 2026-12-17.
- Fixes to choose from, none applied: the robot on 5 GHz (clean here; shorter range outdoors); the background scan off or the BSSID locked for a drive (no roaming); a USB Wi-Fi adapter with its own antenna (also helps the weak uplink).
- Raw data: `/tmp/wifistall/`, `/tmp/wifistall2/` on the robot (lost at a reboot).
