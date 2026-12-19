# Phone app over Tailscale HTTPS (2026-11-25)

The drive page (`/drive`) already has an app manifest (name "WALL-E Drive", standalone, icons; `pi_app/web/teleop.py`). Android Chrome installs a standalone app only from an HTTPS address. The robot serves plain HTTP on port 8080, so Tailscale gives it HTTPS.

## What is on the robot

- Tailscale 1.104.5 from the official apt repo (`/etc/apt/sources.list.d/tailscale.list`, pkgs.tailscale.com, bookworm). Installed by hand on 2026-11-25 with Kevin's OK. Auto-deploy does not manage it.
- History: installed 2026-03-28, removed 2026-03-29 with no recorded reason (`/var/log/apt/history.log`). The old node key expired 2026-09-25. Re-enrolled 2026-11-25 as the same node, `walle`, 100.66.162.38.
- Started with `tailscale up --reset --accept-dns=false --hostname=walle`.
  - `--accept-dns=false`: Tailscale must not take over `/etc/resolv.conf`. The robot needs its normal DNS (192.168.86.1) for the auto-deploy `git fetch` and NTP.
  - No `--accept-routes`: the old state had it on. It would let another tailnet device's subnet route capture the robot's home-network traffic (charger plug, base listener).
- HTTPS: `tailscale serve --bg --https=443 http://127.0.0.1:8080`. The setting persists across reboots. Address: `https://walle.tail67f7fa.ts.net` (tailnet only). WARNING: never turn on Funnel for this. The web POST routes have no authentication except the drive token (`docs/status_audit_2026-11-25.md`, section 2, item 3). Since 2026-12-12 the control routes (follow-me, netting mute, waypoint nav, charger) refuse a peer that is not loopback, private LAN or Tailscale, and refuse a Funnel request (`pi_app/web/peer_guard.py`); any device on the home LAN or the tailnet still passes.
- Node key expiry: 2027-05-24. To avoid a re-approval then, disable key expiry for `walle` in the Tailscale admin console (Kevin's account).

## Checked after the install (2026-11-25)

- `/etc/resolv.conf` unchanged. Default route still `wlan0` via 192.168.86.1.
- `git fetch` to GitHub works, NTP synchronised. `wall-e`, `wifi-watchdog`, `i2c-bus-guard` and `walle-power` are active. `wall-e` was not restarted.
- `/drive`, `/drive/manifest.json`, `/` and the SSE stream `/api/telemetry` work through HTTPS. The first request took 29 s (certificate issue); after that 0.18 s, the same as the direct LAN address. `tailscale ping walle` from the Mac goes direct over the LAN (12 ms), so the phone override's 0.6 s age limit has a large margin.

## Install the app on Android

1. The phone runs the Tailscale app, signed in to the same account, connected.
2. In Chrome, open `https://walle.tail67f7fa.ts.net/drive`.
3. Menu (three dots), then "Install app" (or "Add to Home screen", then "Install").
4. The drive key is OFF again since the afternoon of 2026-12-19 (Kevin; `run_main.sh`; Bluetooth serial is gated by pairing instead, `docs/phone_bluetooth_link_design.md` section 9). If it is ever switched on again, this is how the page handles it. It was on for the morning of 2026-12-19. The page opens without it and asks for it one time, because a new address has its own storage; the phone keeps it from then on. It is in `/home/pi/.config/wall_e/teleop_token` on the robot. If the robot refuses the key (wrong, or blank), the page drops it and asks once more ("Wrong drive key"); after that the DISCONNECTED / WRONG DRIVE KEY screen has an ENTER DRIVE KEY button. No need to clear the browser data. Never put the key in the URL of the home-screen icon.

## The MORE panel (2026-11-28)

MORE (top left of the drive page) replaces the stick with the everyday controls, so the drive session, HOLD TO ARM and the E-STOP stay live underneath. Opening it releases a held stick and sends neutral; the stick ignores touches while it is open. DRIVE closes it.

- Follow-me: status, HOLD TO START (0.8 s hold; needs the robot armed and a person in view), STOP. During a waypoint run, STOP WAYPOINT RUN. With no fresh status both stops show.
- Netting mute, charger (HOLD 50 %, CHARGE FULL, PLUG ON, PLUG OFF, CLEAR FAULT), GPS / RTK status.
- Pages: Waypoints, Map, Calibrate, Dashboard, Debug. Opening one ends the drive session (the phone disarms).
- The MODE chip in the header shows MANUAL, FOLLOW or NAV.
- The E-STOP also ends FOLLOW_ME and a waypoint run, and refuses both (and a ch4 or gesture start) until it is cleared. It needs the RC ch3 cycle, then two taps.
- Status comes from `GET /api/drive/robot` (read-only, no SSE slot). Follow-me starts and stops send `{"on": true|false}` to `/api/follow_me`, so a stale screen never turns a stop into a start.

CAUTION: Tailscale makes the drive page reachable from anywhere on the tailnet, also off the home network. MANUAL assumes that the operator sees the robot (he stops it by letting go of the stick). Drive only with the robot in sight.

## Undo

- HTTPS off: `sudo tailscale serve --https=443 off`.
- Tailscale off: `sudo tailscale down` (keeps the package), or `sudo apt remove tailscale`.
