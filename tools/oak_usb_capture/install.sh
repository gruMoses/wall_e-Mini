#!/bin/bash
# Install the OAK USB capture (run as root on the robot: sudo ./install.sh).
# Read docs/oak_disconnect_root_cause.md section 13 first.
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
UNIT=oak-usb-capture.service
FILTER='link[9] == 3 and (link[10] & 0x7f) == 1'

[ "$(id -u)" = 0 ] || { echo "run as root (sudo)"; exit 1; }
DEST=/opt/oak-usb-capture   # outside the auto-deployed repo
command -v tcpdump >/dev/null || {
    echo "tcpdump is not installed. Install it first: sudo apt-get install -y tcpdump"; exit 1; }

modprobe usbmon
echo "usbmon loaded"
tcpdump -i usbmon0 -d "$FILTER" >/dev/null || { echo "the capture filter does not compile on usbmon0"; exit 1; }
echo "filter compiles on usbmon0 (link type: $(tcpdump -i usbmon0 -L 2>/dev/null | head -3 | tr '\n' ' '))"

install -d -m 755 "$DEST"
install -m 755 "$HERE/capture.sh" "$HERE/watcher.py" "$HERE/decode.py" "$DEST/"
echo "copied to $DEST"
install -m 644 "$HERE/$UNIT" /etc/systemd/system/$UNIT
systemctl daemon-reload
systemctl enable --now $UNIT
sleep 5
systemctl --no-pager --lines=8 status $UNIT || true
ls -la /dev/shm/oak_usb_capture/ || true
echo "installed. Check: journalctl -u $UNIT -n 20"
