#!/bin/bash
# Swap depthai's bundled libusb 1.0.26 for the built 1.0.30, restart wall-e, check the camera; put the old file back if it does not come up.
set -euo pipefail
LIBS=/home/pi/.local/lib/python3.11/site-packages/depthai.libs
F=$LIBS/libusb1-82384abc.0.so
B=/home/pi/libusb_fix
NEW=$B/out/lib/libusb-1.0.so.0.6.0
OLD=$B/libusb1-82384abc.0.so.orig-1.0.26
L=$(journalctl -u wall-e --since "-12 s" --no-pager -a | grep "armed=" | tail -n1 || true)
echo "status: ${L##*run_main.sh*]: }" | cut -c1-110
echo "$L" | grep -q "armed=N" || { echo "ABORT: no fresh disarmed status line"; exit 2; }
[ -f "$OLD" ] || cp -p "$F" "$OLD"
sha256sum "$F" "$OLD" "$NEW" | awk '{print substr($1,1,16), $2}'
cmp -s "$F" "$OLD" || { echo "ABORT: the installed file is not the original"; exit 3; }
install -m 644 "$NEW" "$F.new" && mv -f "$F.new" "$F"
T0=$(date '+%Y-%m-%d %H:%M:%S'); echo "swapped, restarting at $T0"
sudo systemctl restart wall-e
ok=0
for i in $(seq 1 45); do
  sleep 2
  if journalctl -u wall-e --since "$T0" --no-pager -a | grep -q "OAK camera health transition -> HEALTHY\|first detection packet of this device session"; then ok=1; echo "camera up after about $((i*2)) s"; break; fi
done
if [ "$ok" != 1 ]; then
  echo "CAMERA NOT UP in 90 s: putting the old file back"
  journalctl -u wall-e --since "$T0" --no-pager -a | grep -i "oak\|traceback\|error" | tail -n 25
  install -m 644 "$OLD" "$F.new" && mv -f "$F.new" "$F"
  sudo systemctl restart wall-e
  echo "REVERTED"; exit 4
fi
sleep 6
echo "--- after restart"
systemctl is-active wall-e
echo "tracebacks: $(journalctl -u wall-e --since "$T0" --no-pager -a | grep -c Traceback || true)"
journalctl -u wall-e --since "$T0" --no-pager -a | grep "OAK device:\|OAK start:\|first H.265\|first detection packet\|health transition\|IMU samples\|no request for this response" | sed 's/^.*run_main.sh[^:]*: //' | cut -c1-200
PID=$(systemctl show -p MainPID --value wall-e)
awk '{print $6, $7}' /proc/$PID/maps | grep "libusb" | sort -u
