#!/usr/bin/env bash
# Pairing window for the Bluetooth serial link (docs/phone_bluetooth_link_design.md
# section 9). Run by hand, with Kevin, on the robot:
#
#   sudo bash bin/install_bt_pairing.sh          # install
#   sudo bash bin/install_bt_pairing.sh --undo   # put the old helpers back
#
# Install:
#   1. Stops and disables the two robot-only helpers that keep the robot open
#      to every phone: bt_always_discoverable.service (pairable and
#      discoverable for ever) and bt-pin-agent.service (accepts every
#      pairing). Their unit files and scripts are MOVED to $BACKUP (root
#      only), not deleted. Their contents are never printed: the old agent
#      holds a PIN.
#   2. Installs bin/bt_pair_agent.py as /usr/local/sbin/walle-bt-pair-agent
#      and its unit walle-bt-pair-agent.service: it confirms a pairing only
#      while a pairing window is open.
#   3. Closes the adapter (not pairable, not discoverable). Nothing is
#      restarted in Bluetooth itself.
#   4. Restarts wall-e-spp so it runs the new relay (pairing window, bonded
#      phones only). This drops any Bluetooth serial link that is up. Run it
#      with the robot disarmed.
#
# Undo: stops and removes walle-bt-pair-agent, puts the two old helpers back
# from $BACKUP and starts them, restarts wall-e-spp. Note: the new relay
# (on main) still refuses Bluetooth links while the adapter is open outside
# a window and closes it again; to go fully back, also revert the branch.
set -euo pipefail

if [[ $(id -u) -ne 0 ]]; then
  echo "Run this with sudo: sudo bash bin/install_bt_pairing.sh [--undo]" >&2
  exit 1
fi

REPO_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BACKUP=/var/backups/walle-bt-pairing
OLD_UNITS=(bt_always_discoverable.service bt-pin-agent.service)
OLD_FILES=(/usr/local/bin/bt_always_discoverable.sh /usr/local/bin/bt_pin_agent.py)
AGENT_DST=/usr/local/sbin/walle-bt-pair-agent
UNIT_DST=/etc/systemd/system/walle-bt-pair-agent.service
say() { echo "==> $*"; }

if [[ "${1:-}" == "--undo" ]]; then
  say "Stop and remove walle-bt-pair-agent"
  systemctl disable --now walle-bt-pair-agent.service 2>/dev/null || true
  rm -f "$UNIT_DST" "$AGENT_DST"
  say "Put the old helpers back from $BACKUP"
  for f in "${OLD_FILES[@]}"; do
    if [[ -f "$BACKUP/$(basename "$f")" ]]; then install -m 0755 "$BACKUP/$(basename "$f")" "$f"; fi
  done
  for u in "${OLD_UNITS[@]}"; do
    if [[ -f "$BACKUP/$u" ]]; then install -m 0644 "$BACKUP/$u" "/etc/systemd/system/$u"; fi
  done
  systemctl daemon-reload
  for u in "${OLD_UNITS[@]}"; do
    if [[ -f "/etc/systemd/system/$u" ]]; then systemctl enable --now "$u" >/dev/null 2>&1 || true; fi
  done
  say "Restart wall-e-spp"
  systemctl restart wall-e-spp.service
  say "Undone. Old helpers: $(systemctl is-active "${OLD_UNITS[@]}" | tr '\n' ' ')"
  exit 0
fi

say "Check the new agent"
python3 -m py_compile "$REPO_DIR/bin/bt_pair_agent.py"

say "Stop the old helpers and move them to $BACKUP (not printed)"
install -d -m 0700 "$BACKUP"
for u in "${OLD_UNITS[@]}"; do
  systemctl disable --now "$u" >/dev/null 2>&1 || true
  if [[ -f "/etc/systemd/system/$u" ]]; then
    mv -f "/etc/systemd/system/$u" "$BACKUP/$u"
  fi
done
for f in "${OLD_FILES[@]}"; do
  if [[ -f "$f" ]]; then
    mv -f "$f" "$BACKUP/$(basename "$f")"
  fi
done
chmod -R go-rwx "$BACKUP"

say "Install the agent $AGENT_DST and $UNIT_DST"
install -m 0755 -o root -g root "$REPO_DIR/bin/bt_pair_agent.py" "$AGENT_DST"
install -m 0644 "$REPO_DIR/bin/walle-bt-pair-agent.service" "$UNIT_DST"
systemctl daemon-reload
systemctl enable --now walle-bt-pair-agent.service

say "Close the adapter (not pairable, not discoverable)"
bluetoothctl pairable off >/dev/null || true
bluetoothctl discoverable off >/dev/null || true

say "Restart wall-e-spp (the new relay)"
systemctl restart wall-e-spp.service
sleep 3

say "Check"
systemctl is-active walle-bt-pair-agent.service wall-e-spp.service || true
bluetoothctl show | grep -E "Pairable|Discoverable:" || true
journalctl -u wall-e-spp -n 15 --no-pager | grep -iE "pairing|adapter|security|listening" || true
say "Done. Open a window from the Drive page (MORE, Bluetooth card, PAIR A PHONE)."
