#!/bin/bash
# Remove the OAK USB capture (sudo ./uninstall.sh). Saved faults in
# /home/pi/oak_usb_captures/ are kept; delete them by hand when done.
set -u
UNIT=oak-usb-capture.service
[ "$(id -u)" = 0 ] || { echo "run as root (sudo)"; exit 1; }
systemctl disable --now $UNIT 2>/dev/null
rm -f /etc/systemd/system/$UNIT
rm -f /opt/oak-usb-capture/capture.sh /opt/oak-usb-capture/watcher.py /opt/oak-usb-capture/decode.py
rmdir /opt/oak-usb-capture 2>/dev/null
systemctl daemon-reload
rm -f /dev/shm/oak_usb_capture/ring.pcap*
rmdir /dev/shm/oak_usb_capture 2>/dev/null
if [ -d /sys/module/usbmon ]; then
    users="$(cat /sys/module/usbmon/refcnt 2>/dev/null || echo ?)"
    if [ "$users" = 0 ]; then
        rmmod usbmon && echo "usbmon unloaded"
    else
        echo "usbmon still in use (refcnt $users); left loaded"
    fi
fi
echo "removed. Saved faults (if any): /home/pi/oak_usb_captures/"
