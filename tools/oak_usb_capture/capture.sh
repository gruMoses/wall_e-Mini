#!/bin/bash
# OAK USB header capture (docs/oak_disconnect_root_cause.md section 13).
# Runs as root from oak-usb-capture.service. Never opens the camera, never
# touches wall-e. Two children: tcpdump (ring in RAM) and watcher.py.
set -u

RING_DIR=/dev/shm/oak_usb_capture
SNAPLEN=16448        # Pi 5 kernel has 16 KB pages: the usbmon ring minimum is 16384 B and libpcap sizes the ring as (snaplen-64)*5; 160 gave "Can't set ring size: Invalid argument"
FILE_MB=10           # tcpdump -C unit: 1,000,000 bytes
FILES=16             # ring: 16 x 10 MB = 160 MB in RAM, about 2.4 minutes at the measured 1.1 MB/s
# Bulk transfers on endpoint 1 (XLink: 0x81 IN, 0x01 OUT) of any bus.
# The Arduino CH340 uses bulk endpoint 2 and interrupt 0x81, so it is dropped.
# usbmon header: byte 9 = transfer type (3 = bulk), byte 10 = endpoint.
FILTER='link[9] == 3 and (link[10] & 0x7f) == 1'
HERE="$(cd "$(dirname "$0")" && pwd)"

log() { echo "oak-usb-capture: $*"; }

modprobe usbmon || { log "modprobe usbmon failed"; exit 1; }
mkdir -p "$RING_DIR" && chmod 755 "$RING_DIR"

camera_where() {
    # Prints "4-1 03e7:f63b 5000M" for each Movidius/Luxonis device, or "none".
    local found=0 d
    for d in /sys/bus/usb/devices/*; do
        [ -f "$d/idVendor" ] || continue
        [ "$(cat "$d/idVendor")" = "03e7" ] || continue
        echo "$(basename "$d") 03e7:$(cat "$d/idProduct") $(cat "$d/speed")M"
        found=1
    done
    [ $found = 1 ] || echo none
}

TCPDUMP_PID=""
WATCHER_PID=""
stop_all() {
    log "stopping"
    [ -n "$WATCHER_PID" ] && kill "$WATCHER_PID" 2>/dev/null
    [ -n "$TCPDUMP_PID" ] && kill "$TCPDUMP_PID" 2>/dev/null
    wait 2>/dev/null
    rm -f "$RING_DIR"/ring.pcap*
    rmdir "$RING_DIR" 2>/dev/null
    exit 0
}
trap stop_all TERM INT

# usbmon0 = all buses, so the capture follows the camera from the USB 2 bus
# (unbooted 2485) to the USB 3 bus (booted f63b), and to any other port.
tcpdump -i usbmon0 -s "$SNAPLEN" -n -q -Z root \
    -C "$FILE_MB" -W "$FILES" -w "$RING_DIR/ring.pcap" "$FILTER" &
TCPDUMP_PID=$!
log "tcpdump pid $TCPDUMP_PID: usbmon0, snaplen $SNAPLEN, ring $FILES x ${FILE_MB} MB in $RING_DIR"

python3 -I "$HERE/watcher.py" --ring-dir "$RING_DIR" &
WATCHER_PID=$!
log "watcher pid $WATCHER_PID"

last=""
while true; do
    now="$(camera_where | tr '\n' ' ')"
    if [ "$now" != "$last" ]; then
        log "camera: $now"
        last="$now"
    fi
    if ! kill -0 "$TCPDUMP_PID" 2>/dev/null; then
        log "tcpdump exited; stopping so systemd restarts the unit"
        kill "$WATCHER_PID" 2>/dev/null
        wait 2>/dev/null
        exit 1
    fi
    if ! kill -0 "$WATCHER_PID" 2>/dev/null; then
        log "watcher exited; stopping so systemd restarts the unit"
        kill "$TCPDUMP_PID" 2>/dev/null
        wait 2>/dev/null
        exit 1
    fi
    sleep 10 &
    wait $!
done
