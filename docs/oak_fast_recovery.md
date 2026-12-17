# Camera drop: cause, recovery, what the robot does meanwhile (2026-12-15)

Use this before you change the OAK session code, the stall watchdogs or the streams.

## What happens

depthai logs `no request for this response: XLINK_READ_REL_RESP` and one stream of a live session stops for good. 18 times from 2026-11-15 to 12-15 (740 h of camera uptime): IMU 9, depth 5, RGB 3, clock sync 1. The RGB stream takes the detections with it after about 1 s. The rate is the same on USB 2 (2.3 per 100 h) and USB 3 (2.9). After each packet the host waits for a reply with no timeout (`XLinkReleaseData`); a reply that matches no request is dropped, and that stream's thread waits for ever. Why the reply does not match is not known. No depthai release up to 3.13.0 changes it.

The only cure is a new session.

## The drop of 2026-12-15 17:12:42 (13.0 s), and now

| Step | Before | Now |
|---|---|---|
| Notice it | 5.3 s | about 2.3 s |
| Close the session | 1.5 s | the same |
| Fixed wait | 2.0 s | 0 (until Linux lists the camera unbooted, at most 2 s) |
| USB search | 0.5 s, froze the controls | about 1 ms |
| Upload and boot | 2.3 s | the same |
| Stop the robot | none | up to 0.4 s |
| Build and start | 0.9 s, froze the controls | the same, with the motors at neutral |
| First detection | 0.4 s | the same |
| **Total** | **13.0 s** | **about 8 s** |

Measured on the robot 2026-12-15 18:26 (camera only, `wall-e` stopped, 5 forced restarts, all came back): from the end of the session to the first new detection 5.3 s and 5.2 s. The other three times are not valid: the tool took the old session's last packet for a new one (fixed since). `Pipeline.start()` froze Python for 0.77 s each time; outside the motor hold the longest freeze was 33 ms. The time to notice the fault (about 2.3 s) and to stop the robot (up to 0.4 s) comes on top and is calculated.

IMU drops took 17 to 19 s; calculated about 12 s. Detections are missing only for the last 5 to 6 s of it.

## Rules

- `Pipeline.start()` holds the Python lock for about 0.8 s and no usable call avoids it. The control loop stands still, and the motors keep the last command. `CameraStartHold` sends neutral first, waits until the wheels stand still (at most 1 s), and stays on for one more neutral tick after the start returns; the next tick ramps from neutral. It never holds longer than 4 s, and never more than 0.5 s after the start returns. The slew limiter also counts at most 0.1 s of a late tick for a step away from neutral (2026-12-17).
- `Pipeline.run()` releases the lock during the start, but then calls `processTasks(false)` in a loop that never waits. It would use one core for the whole session.
- The fixed 2 / 5 / 10 s waits stay for sessions under 30 s and for failed opens.
- Limits: 2.0 s for detections and depth, 6.0 s for the IMU. In 31 days of journal, every pause over 1.0 s (27) and every IMU pause over 0.5 s (37) was next to a real fault or a restart.
- Still the same: the stale floor from 1.5 s, the first-packet gate, 3 watchdog restarts per 15 min, the hang monitor.

## Less USB traffic

Off, because nothing uses them: the stereo confidence map, and the device-side median depth (one log field, `depth_p50_mm`). The IMU sends two reports per message. That is about 45 % fewer messages. It helps only if the fault strikes per message, which is plausible and not proven. Compare the rate after about 150 h.

## Test

`tools/oak_restart_test.py` on the robot, with `wall-e` stopped (Kevin's word). It opens only the camera.

## Stand test 2026-12-17 (wheels free, `wall-e` 53a4071)

The fault was made by taking the camera off the USB bus in software (sysfs `authorized` 0, then 1). That gives XLink read errors at once.

Run 16:35:37, sticks at neutral:
- Stale at 1.4 s, watchdog restart at 1.8 s.
- The start froze Python for 0.77 s.
- First detection 6.45 s after the fault.
- Motors at 126 throughout.

Run 16:39:34, full stick held:
- 10 % floor at 0.56 s (motor 161 to 130 in 0.2 s), then a crawl at 139 until 11.9 s.
- Then neutral: "waited 0.12 s", and the start froze Python for 0.79 s.
- The first tick after the freeze sent 139 in one step. This is a defect. The camera thread ended the hold right after the freeze, before the control loop's next tick. That tick saw no hold and a 0.79 s time step, so the slew limiter allowed 197 bytes (250 bytes/s). Only the 10 % floor kept it at 139. That floor caps forward only: a held reverse or pivot would have gone from neutral to the full stick in one tick.
- Detections live at 13.2 s, then 150, 175, 204, 226, 254 in 0.45 s (the 250 bytes/s ramp).

The fix (branch `fix/camera-hold-release-ramp`):
- The hold now ends in the control loop. After the start returns, the hold stays on until the loop has sent one neutral command on a tick that started after it. That tick pins the slew limiter; the next tick ramps with a normal time step. The pending release ends by itself 0.5 s after the start returns.
- The slew limiter counts at most 0.1 s of a late tick for a step away from neutral (`SLEW_ACCEL_MAX_DT_S`). A step toward neutral keeps the full time, so a stop is never delayed.
- The fix is NOT yet verified on the stand.

Why the recovery took 13.2 s, not 6.5 s, in the two runs with the wheels turning: the software unplug makes the camera's own watchdog reset it. depthai counts that as a crash. When the camera is back in time, depthai boots it once more to fetch the crash dump before the close returns (about 6 s). The robot holds only two crash dumps in all (2026-11-11 and this test), none from the 18 XLink stream kills of the last month. So a real stream kill is expected near 6.5 s. That is not proven.
