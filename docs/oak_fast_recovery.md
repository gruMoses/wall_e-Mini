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

- `Pipeline.start()` holds the Python lock for about 0.8 s and no usable call avoids it. The control loop stands still, and the motors keep the last command. `CameraStartHold` sends neutral first, waits until the wheels stand still (at most 1 s), and gives control back with a ramp. It never holds longer than 4 s.
- `Pipeline.run()` releases the lock during the start, but then calls `processTasks(false)` in a loop that never waits. It would use one core for the whole session.
- The fixed 2 / 5 / 10 s waits stay for sessions under 30 s and for failed opens.
- Limits: 2.0 s for detections and depth, 6.0 s for the IMU. In 31 days of journal, every pause over 1.0 s (27) and every IMU pause over 0.5 s (37) was next to a real fault or a restart.
- Still the same: the stale floor from 1.5 s, the first-packet gate, 3 watchdog restarts per 15 min, the hang monitor.

## Less USB traffic

Off, because nothing uses them: the stereo confidence map, and the device-side median depth (one log field, `depth_p50_mm`). The IMU sends two reports per message. That is about 45 % fewer messages. It helps only if the fault strikes per message, which is plausible and not proven. Compare the rate after about 150 h.

## Test

`tools/oak_restart_test.py` on the robot, with `wall-e` stopped (Kevin's word). It opens only the camera.
