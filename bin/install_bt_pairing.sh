#!/usr/bin/env bash
# Pairing window for the Bluetooth serial link (docs/phone_bluetooth_link_design.md
# section 9). Run by hand, with Kevin, on the robot:
#
#   sudo bash bin/install_bt_pairing.sh               # install
#   sudo bash bin/install_bt_pairing.sh --keep-bonds  # install, keep existing pairings
#   sudo bash bin/install_bt_pairing.sh --undo        # put the old helpers back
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
#   3a. Clean slate: removes EVERY paired device on the serial adapter except
#      the battery BMS (its MAC from config.py). Every bond made while the
#      robot accepted everyone would otherwise be trusted at once. Phones pair
#      again through a window. Names and the last two address bytes only are
#      printed. --keep-bonds skips this step. If the BMS MAC cannot be read,
#      nothing is removed.
#   0. If wall-e-spp Requires / BindsTo / Requisite one of the old units, it
#      stops and changes nothing (a drop-in cannot remove a dependency). A
#      Wants= on an old unit is harmless and left alone.
#   Every bluetoothctl / D-Bus call runs under `timeout`: a hung chip cannot
#   hang the install.
#   4. Restarts wall-e-spp so it runs the new relay (pairing window, bonded
#      phones only). This drops any Bluetooth serial link that is up. Run it
#      with the robot disarmed.
#
# Undo: stops and removes walle-bt-pair-agent and the drop-in, puts the two old helpers back
# from $BACKUP and starts them, restarts wall-e-spp. Note: the new relay
# (on main) still refuses Bluetooth links while the adapter is open outside
# a window and closes it again; to go fully back, also revert the branch.
set -euo pipefail

if [[ $(id -u) -ne 0 ]]; then
  echo "Run this with sudo: sudo bash bin/install_bt_pairing.sh [--keep-bonds | --undo]" >&2
  exit 1
fi

REPO_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BACKUP=/var/backups/walle-bt-pairing
OLD_UNITS=(bt_always_discoverable.service bt-pin-agent.service)
OLD_FILES=(/usr/local/bin/bt_always_discoverable.sh /usr/local/bin/bt_pin_agent.py)
AGENT_DST=/usr/local/sbin/walle-bt-pair-agent
UNIT_DST=/etc/systemd/system/walle-bt-pair-agent.service
DROPIN_DIR=/etc/systemd/system/wall-e-spp.service.d
DROPIN=$DROPIN_DIR/50-no-old-bt-helpers.conf
HELPER="$REPO_DIR/pi_app/io/bt_pairing.py"
say() { echo "==> $*"; }
btctl() { timeout 10 bluetoothctl "$@" >/dev/null 2>&1 || echo "   (bluetoothctl $* failed or timed out)"; }

KEEP_BONDS=0
case "${1:-}" in
  "") ;;
  --keep-bonds) KEEP_BONDS=1 ;;
  --undo) ;;
  *) echo "Unknown option $1" >&2; exit 1 ;;
esac

# The serial relay's adapter, from its unit's environment (empty: the first).
SPP_ADAPTER=$(systemctl show -p Environment --value wall-e-spp.service 2>/dev/null \
  | tr ' ' '\n' | sed -n 's/^WALL_E_SPP_ADAPTER=//p' | head -1)

if [[ "${1:-}" == "--undo" ]]; then
  say "Stop and remove walle-bt-pair-agent"
  systemctl disable --now walle-bt-pair-agent.service 2>/dev/null || true
  rm -f "$UNIT_DST" "$AGENT_DST" "$DROPIN"
  rmdir "$DROPIN_DIR" 2>/dev/null || true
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
  systemctl restart wall-e-spp.service || true
  say "Undone. Old helpers: $(systemctl is-active "${OLD_UNITS[@]}" | tr '\n' ' ')"
  say "Removed pairings are not restored: phones pair again."
  exit 0
fi

say "Check the new agent"
python3 -m py_compile "$REPO_DIR/bin/bt_pair_agent.py"

say "wall-e-spp dependencies on the old units"
# systemd cannot reset a dependency list in a drop-in (an empty Wants= is
# ignored; seen on the robot 2026-12-19), so no drop-in. A Wants= on a
# missing unit is harmless. A hard dependency (Requires / BindsTo /
# Requisite) on an old unit would stop wall-e-spp from starting once the
# unit is moved: then stop here and change nothing.
rm -f "$DROPIN"; rmdir "$DROPIN_DIR" 2>/dev/null || true   # the no-op drop-in of the first install
HARD=0
for prop in Requires BindsTo Requisite; do
  vals=$(systemctl show -p "$prop" --value wall-e-spp.service 2>/dev/null || true)
  if echo "$vals" | grep -qE 'bt-pin-agent\.service|bt_always_discoverable\.service'; then
    echo "   $prop names an old unit: edit /etc/systemd/system/wall-e-spp.service first"
    HARD=1
  fi
done
if [[ $HARD -eq 1 ]]; then
  echo "Nothing changed." >&2
  exit 1
fi
echo "   no hard dependency (a Wants= on an old unit is harmless)"
systemctl daemon-reload

say "Stop the old helpers and move them to $BACKUP (not printed)"
install -d -m 0700 "$BACKUP"
for u in "${OLD_UNITS[@]}"; do
  timeout 20 systemctl disable --now "$u" >/dev/null 2>&1 || true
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
btctl pairable off
btctl discoverable off

if [[ $KEEP_BONDS -eq 1 ]]; then
  say "Clean slate SKIPPED (--keep-bonds): existing pairings stay trusted"
else
  say "Clean slate: remove every paired device on ${SPP_ADAPTER:-the first adapter} except the BMS"
  BMS_MAC=$(cd "$REPO_DIR" && timeout 20 python3 -c \
    'from config import BmsConfig; print(BmsConfig().bms_mac_address)' 2>/dev/null || true)
  if [[ ! "$BMS_MAC" =~ ^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$ ]]; then
    echo "   BMS MAC not readable from config.py: nothing removed (run again, or --keep-bonds)"
  else
    timeout 30 python3 "$HELPER" clean-bonds --adapter "$SPP_ADAPTER" --keep "$BMS_MAC" \
      || echo "   clean-bonds failed or timed out: check the list below"
  fi
fi

say "Restart wall-e-spp (the new relay)"
systemctl restart wall-e-spp.service || echo "   wall-e-spp restart FAILED: journalctl -u wall-e-spp"
sleep 3

say "Check"
systemctl is-active walle-bt-pair-agent.service wall-e-spp.service || true
timeout 10 bluetoothctl show 2>/dev/null | grep -E "Pairable|Discoverable:" || echo "   (bluetoothctl show failed or timed out)"
echo "   Paired devices left:"
timeout 30 python3 "$HELPER" list-bonds --adapter "$SPP_ADAPTER" || echo "   (list failed or timed out)"
journalctl -u wall-e-spp -n 20 --no-pager | grep -iE "pairing|adapter|security|listening|old" || true
say "Done. Pair phones again from the Drive page (MORE, Bluetooth card, PAIR A PHONE)."
