#!/usr/bin/env bash
# Build the firmware -> build/outphasing_pico_tx.uf2
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mise exec -- cmake -S firmware -B build -G Ninja
mise exec -- cmake --build build
echo "UF2: $PWD/build/outphasing_pico_tx.uf2"
