#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="/home/pi/wall_e-Mini"
VENV_DIR="$PROJECT_ROOT/.venv"
VENV_PY="$VENV_DIR/bin/python3"
APP_DIR="$PROJECT_ROOT/pi_app"
LOCK_FILE="/tmp/wall_e_mini_main.lock"

echo "[run_main] Ensuring previous instances are stopped..."

# Check and start Bluetooth SPP server for Android control
check_and_start_bluetooth_spp() {
    echo "[run_main] Checking Bluetooth SPP server..."
    
    # Check if wall-e-spp service is running
    if systemctl is-active --quiet wall-e-spp.service; then
        echo "[run_main] WALL-E SPP service already running"
    else
        echo "[run_main] Starting WALL-E SPP service..."
        sudo systemctl start wall-e-spp.service 2>/dev/null || true
        sleep 2
        if systemctl is-active --quiet wall-e-spp.service; then
            echo "[run_main] WALL-E SPP service started successfully"
        else
            echo "[run_main] Warning: WALL-E SPP service failed to start"
        fi
    fi
}

# Start Bluetooth SPP server before main application
check_and_start_bluetooth_spp

# Find and terminate any running main module processes (match exact module invocation)
mapfile -t MAIN_PIDS < <(ps -eo pid,cmd | awk '/python3 .* -m app\.main/ {print $1}' || true)

# Find and terminate any Python processes using this venv's interpreter
mapfile -t VENV_PIDS < <(ps -eo pid,cmd | awk -v vpy="$VENV_DIR/bin/python" '$2==vpy || index($0,vpy)>0 {print $1}' || true)

# Merge and de-duplicate PIDs
declare -A PID_SET=()
for pid in "${MAIN_PIDS[@]:-}"; do [[ -n "${pid:-}" ]] && PID_SET[$pid]=1; done
for pid in "${VENV_PIDS[@]:-}"; do [[ -n "${pid:-}" ]] && PID_SET[$pid]=1; done

if (( ${#PID_SET[@]} > 0 )); then
  echo "[run_main] Terminating PIDs: ${!PID_SET[@]}"
  # First try graceful termination
  for pid in "${!PID_SET[@]}"; do
    if [[ "$pid" != "$$" ]]; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
  sleep 1
  # Force kill remaining
  for pid in "${!PID_SET[@]}"; do
    if ps -p "$pid" >/dev/null 2>&1; then
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done
else
  echo "[run_main] No existing processes found."
fi

# Clean up stale lock file if present
if [[ -f "$LOCK_FILE" ]]; then
  echo "[run_main] Removing stale lock file $LOCK_FILE"
  rm -f "$LOCK_FILE" || true
fi

echo "[run_main] Starting main application (using system Python)..."

cd "$APP_DIR"
# Drive key OFF again (Kevin, 2026-12-19, afternoon): the home network and the
# tailnet are the trust anchor for the Wi-Fi page, as from 2026-06-11 until the
# morning of 2026-12-19. Bluetooth serial needs no key: only phones paired
# during a pairing window get it (docs/phone_bluetooth_link_design.md section 9).
# BLE still needs the key, so it is refused while this line stands.
# Set-but-empty switches the key off. To switch it on: delete this line (the
# key then comes from ~/.config/wall_e/teleop_token, made on first start).
export WALL_E_TELEOP_TOKEN=""
# depthai 3.6+ runs AutoCalibration by default, which can change the camera
# geometry the corridor uses; keep it off until evaluated (docs/depthai_upgrade.md).
# Older depthai ignores the variable.
export DEPTHAI_AUTOCALIBRATION="${DEPTHAI_AUTOCALIBRATION:-OFF}"

# --pid-debug spams ~30 journal lines/sec (SD wear, unreadable logs).
# Re-add it temporarily when actively debugging the PID loops.
exec python3 -u -m app.main


