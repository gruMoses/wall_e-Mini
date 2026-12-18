#!/bin/bash
# Build upstream libusb 1.0.30 for the depthai wheel on the robot. No swap here.
set -euo pipefail
B=/home/pi/libusb_fix
mkdir -p "$B/dl" "$B/out"
cd "$B/dl"
if [ ! -f libusb-1.0.30.tar.bz2 ]; then
  curl -fsSL -o libusb-1.0.30.tar.bz2 https://github.com/libusb/libusb/releases/download/v1.0.30/libusb-1.0.30.tar.bz2
fi
stat -c '%s bytes %n' libusb-1.0.30.tar.bz2
sha256sum libusb-1.0.30.tar.bz2
rm -rf libusb-1.0.30
tar xjf libusb-1.0.30.tar.bz2
cd libusb-1.0.30
grep -n "completed = 1\|usbi_mutex_lock(&ctx->event_waiters_lock)" libusb/sync.c libusb/io.c | head -n 12
nice -n 15 ./configure --disable-udev --disable-static --prefix="$B/out" > "$B/configure.log" 2>&1
nice -n 15 make -j2 > "$B/make.log" 2>&1
make install > "$B/install.log" 2>&1
ls -la "$B/out/lib"
readelf -d "$B/out/lib/libusb-1.0.so.0" | grep -i "needed\|soname"
