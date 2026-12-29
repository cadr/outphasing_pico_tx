#!/usr/bin/env bash
# Flash build/outphasing_pico_tx.uf2 and run it. The board must be in BOOTSEL mode or already
# running this firmware.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
[[ -f build/outphasing_pico_tx.uf2 ]] || { echo "Run scripts/build.sh first." >&2; exit 1; }
mise exec -- picotool load -x -f build/outphasing_pico_tx.uf2
