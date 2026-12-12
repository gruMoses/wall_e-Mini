#!/usr/bin/env bash
# WALL-E auto-deploy. Pull origin/main and restart wall-e.service when it is safe.
#
# Runs from cron every 5 minutes as user pi (see docs/auto_deploy.md).
# Guards, in order:
#   1. Nothing to do: local HEAD already equals origin/main.
#   2. Kill switch: a file named .deploy_hold in the repo root holds all deploys.
#   3. Divergence: refuse unless origin/main is a fast-forward of local HEAD.
#   4. Local edits to tracked files: refuse (someone is working on the Pi).
#   5. Arm guard: never restart while the robot reports is_armed=true. If the
#      service is up but telemetry cannot be read, hold; after 3 consecutive
#      unreadable checks (15 min) the service is treated as hung and restarted.
#   6. Smoke test after the pull: byte-compile + import the control stack. On
#      failure, roll the checkout back to the previous SHA and do not restart.
# After a deploy, a WARN line names any root service whose installed copy is
# out of date (walle-power, i2c-bus-guard, wifi-watchdog). It never blocks
# and never restarts them; reinstall by hand.
# Every decision is appended to logs/deploy.log.
#
# Tests source this file with AUTO_DEPLOY_FUNCTIONS_ONLY=1: it then defines
# the functions below and returns before doing anything.
set -uo pipefail

REPO=/home/pi/wall_e-Mini
BRANCH=main
SERVICE=wall-e.service
LOG="$REPO/logs/deploy.log"
LOCK=/tmp/walle_auto_deploy.lock
STATE=/tmp/walle_auto_deploy.state
TELEMETRY_URL=http://127.0.0.1:8080/api/telemetry
MAX_UNKNOWN_HOLDS=3
WALLE_POWER_LIB_DIR=${WALLE_POWER_LIB_DIR:-/usr/local/lib/walle-power}
SYSTEMD_UNIT_DIR=${SYSTEMD_UNIT_DIR:-/etc/systemd/system}

log() { printf '%s %s\n' "$(date '+%Y-%m-%dT%H:%M:%S%z')" "$*" >> "$LOG"; }

# Arm state from the first /api/telemetry SSE line: true, false or unknown.
# Real JSON parsing (an optional "data:" prefix, spaced or compact JSON).
# Only a JSON boolean counts; a missing, null or non-bool is_armed, or a line
# that is not a JSON object, is unknown (the hold path), never false.
arm_state_from_sse_line() {
  printf '%s' "${1:-}" | python3 -I -c '
import json, sys
s = sys.stdin.read().strip()
if s.startswith("data:"):
    s = s[5:].strip()
try:
    v = json.loads(s)["is_armed"]
except Exception:
    v = None
print("true" if v is True else "false" if v is False else "unknown")
' 2>/dev/null || echo unknown
}

# One line per root service whose installed copy differs from the checkout.
# $1 = repo dir, $2 = newline-separated paths changed by this deploy.
# walle-power runs a copy in $WALLE_POWER_LIB_DIR; the I2C guard and the
# Wi-Fi watchdog run from the checkout, so a pull that changes them leaves
# the running process on the old code until a restart. Unit files are
# copies in $SYSTEMD_UNIT_DIR. Missing installed files are skipped.
root_service_drift() {
  local repo=$1 changed=${2:-} entry unit script name installer
  if [ -f "$WALLE_POWER_LIB_DIR/walle_power.py" ] \
     && ! cmp -s "$repo/bin/walle_power.py" "$WALLE_POWER_LIB_DIR/walle_power.py"; then
    echo "WARN root service walle-power out of date: $WALLE_POWER_LIB_DIR/walle_power.py differs from bin/walle_power.py; reinstall by hand: sudo bash bin/install_walle_power.sh"
  fi
  for entry in "i2c-bus-guard:i2c_bus_guard.py:install_i2c_bus_guard.sh" \
               "wifi-watchdog:wifi_watchdog.py:install_wifi_watchdog.sh"; do
    IFS=: read -r name script installer <<< "$entry"
    if [ -f "$SYSTEMD_UNIT_DIR/$name.service" ] && printf '%s\n' "$changed" | grep -qx "bin/$script"; then
      echo "WARN root service $name runs the old bin/$script until it is restarted; reinstall by hand: sudo bash bin/$installer"
    fi
  done
  for unit in walle-power.service i2c-bus-guard.service wifi-watchdog.service; do
    if [ -f "$SYSTEMD_UNIT_DIR/$unit" ] && [ -f "$repo/bin/$unit" ] \
       && ! cmp -s "$repo/bin/$unit" "$SYSTEMD_UNIT_DIR/$unit"; then
      echo "WARN installed unit $SYSTEMD_UNIT_DIR/$unit differs from bin/$unit; reinstall by hand"
    fi
  done
}

if [ "${AUTO_DEPLOY_FUNCTIONS_ONLY:-0}" = 1 ]; then
  return 0 2>/dev/null || exit 0
fi

mkdir -p "$(dirname "$LOG")"
exec 9>"$LOCK"
flock -n 9 || exit 0

cd "$REPO" || exit 0
git fetch -q origin "$BRANCH" || { log "WARN fetch failed"; exit 0; }
LOCAL=$(git rev-parse HEAD)
REMOTE=$(git rev-parse "origin/$BRANCH")
[ "$LOCAL" = "$REMOTE" ] && exit 0

if [ -e "$REPO/.deploy_hold" ]; then
  log "HOLD .deploy_hold present; origin/$BRANCH=$REMOTE not deployed"
  exit 0
fi
if ! git merge-base --is-ancestor "$LOCAL" "$REMOTE"; then
  log "REFUSE local $LOCAL is not an ancestor of origin/$BRANCH $REMOTE (diverged); fix by hand"
  exit 0
fi
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  log "REFUSE tracked files modified on the Pi; commit or discard them first"
  exit 0
fi

# Arm guard.
armed=unknown
service_up=false
if systemctl is-active --quiet "$SERVICE"; then
  service_up=true
  first=$(curl -s -N -m 4 "$TELEMETRY_URL" 2>/dev/null | head -n 1 || true)
  armed=$(arm_state_from_sse_line "$first")
fi
if [ "$armed" = true ]; then
  log "HOLD robot is armed; $REMOTE deferred"
  exit 0
fi
if [ "$service_up" = true ] && [ "$armed" = unknown ]; then
  # Count consecutive unreadable checks for this target SHA.
  count=0
  if [ -r "$STATE" ]; then
    read -r prev_sha prev_count < "$STATE" || true
    [ "${prev_sha:-}" = "$REMOTE" ] && count=${prev_count:-0}
  fi
  count=$((count + 1))
  printf '%s %s\n' "$REMOTE" "$count" > "$STATE"
  if [ "$count" -lt "$MAX_UNKNOWN_HOLDS" ]; then
    log "HOLD service up but arm state unreadable ($count/$MAX_UNKNOWN_HOLDS); $REMOTE deferred"
    exit 0
  fi
  log "WARN arm state unreadable $count times; treating service as hung"
fi
rm -f "$STATE"

# Docs-only changes update the checkout without a service restart.
code_changed=$(git diff --name-only "$LOCAL" "$REMOTE" | grep -vE '^(docs/|[^/]*\.md$)' | head -n 1)
if [ -z "$code_changed" ]; then
  if git pull -q --ff-only origin "$BRANCH"; then
    log "DOCS-ONLY $LOCAL -> $REMOTE pulled; service not restarted"
  else
    log "FAIL pull --ff-only failed on docs-only change; nothing changed"
  fi
  exit 0
fi

# Deploy.
if ! git pull -q --ff-only origin "$BRANCH"; then
  log "FAIL pull --ff-only failed; nothing changed"
  exit 0
fi
# Bytecode goes to a scratch prefix: a root-owned __pycache__ left in the
# tree (2026-09-19: pi_app/io/__pycache__) made compileall fail with a
# PermissionError and rolled back a good push. The error text is kept.
export PYTHONPYCACHEPREFIX=/tmp/walle_auto_deploy_pycache
SMOKE_OUT=$(
  { python3 -m compileall -q pi_app config.py bin \
    && python3 -c 'import config, pi_app.control.controller, pi_app.control.follow_me'; } 2>&1
)
SMOKE_RC=$?
if [ "$SMOKE_RC" -ne 0 ]; then
  git reset -q --hard "$LOCAL"
  SMOKE_TAIL=$(printf '%s\n' "$SMOKE_OUT" | tail -n 3 | tr '\n' ' ')
  log "FAIL smoke test (rc=$SMOKE_RC) at $REMOTE; rolled back to $LOCAL; service not restarted; error: $SMOKE_TAIL"
  exit 0
fi
if sudo -n systemctl restart "$SERVICE"; then
  log "DEPLOYED $LOCAL -> $REMOTE (armed=$armed) and restarted $SERVICE"
else
  log "FAIL restart of $SERVICE after deploying $REMOTE; restart it by hand"
fi
# Root services are never restarted here; only warn.
changed_paths=$(git diff --name-only "$LOCAL" "$REMOTE" 2>/dev/null || true)
root_service_drift "$REPO" "$changed_paths" 2>/dev/null | while IFS= read -r line; do
  log "$line"
done
