#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
VENV="$SCRIPT_DIR/.venv"
FIRMWARE="$SCRIPT_DIR/firmware/m365_esc_openmi_baseline.xpkg"
if [[ ! -f "$FIRMWARE" ]]; then FIRMWARE="$SCRIPT_DIR/../firmware/m365_esc_openmi_baseline.xpkg"; fi
PYTHON=""
for candidate in python3 python; do
  if command -v "$candidate" >/dev/null 2>&1; then PYTHON="$candidate"; break; fi
done
if [[ -z "$PYTHON" ]]; then echo "Error: Python 3 is required. Install Python 3 and run this script again." >&2; exit 1; fi
if [[ ! -x "$VENV/bin/python" ]]; then echo "Creating local Python environment..."; "$PYTHON" -m venv "$VENV"; fi
if ! "$VENV/bin/python" -c 'import bleak' >/dev/null 2>&1; then
  echo "Installing required Python package: bleak..."
  "$VENV/bin/python" -m pip install bleak
fi
if [[ ! -f "$FIRMWARE" ]]; then echo "Error: firmware package not found: $FIRMWARE" >&2; exit 1; fi
echo "Starting controller BLE firmware update..."
exec "$VENV/bin/python" "$SCRIPT_DIR/ota_flasher.py" flash "$FIRMWARE" "${1:-}"
