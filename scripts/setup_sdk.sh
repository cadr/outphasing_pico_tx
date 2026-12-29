#!/usr/bin/env bash
# Fetch the Raspberry Pi Pico SDK (tag 2.3.1) into .deps/pico-sdk, with the
# submodules the firmware needs (tinyusb for USB serial; cyw43-driver, which the
# SDK looks for on Pico W boards, although the radio is unused). Idempotent: if
# .deps/pico-sdk already exists at the right tag with those submodules checked
# out, it does nothing. It never deletes or re-clones an existing checkout.
#   scripts/setup_sdk.sh
# PICO_SDK_PATH (set by mise.toml) points at .deps/pico-sdk.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK_TAG="2.3.1"
SDK_URL="https://github.com/raspberrypi/pico-sdk.git"
SDK_DIR="$ROOT/.deps/pico-sdk"
SUBMODULES=(lib/tinyusb lib/cyw43-driver)

if [[ -d "$SDK_DIR/.git" || -f "$SDK_DIR/.git" ]]; then
    tag="$(git -C "$SDK_DIR" describe --tags --exact-match 2>/dev/null || true)"
    if [[ "$tag" != "$SDK_TAG" ]]; then
        echo "error: $SDK_DIR exists but is at '${tag:-<no exact tag>}', expected $SDK_TAG." >&2
        echo "       Not touching it; move it aside and re-run to fetch $SDK_TAG." >&2
        exit 1
    fi
    missing=()
    for m in "${SUBMODULES[@]}"; do
        [[ -n "$(ls -A "$SDK_DIR/$m" 2>/dev/null)" ]] || missing+=("$m")
    done
    if [[ ${#missing[@]} -eq 0 ]]; then
        echo "Pico SDK $SDK_TAG already present in $SDK_DIR (submodules: ${SUBMODULES[*]}); nothing to do."
        exit 0
    fi
    echo "Pico SDK $SDK_TAG present; initialising missing submodules: ${missing[*]}"
    git -C "$SDK_DIR" submodule update --init --depth 1 "${missing[@]}"
    exit 0
fi

if [[ -e "$SDK_DIR" ]]; then
    echo "error: $SDK_DIR exists but is not a git checkout; move it aside and re-run." >&2
    exit 1
fi

echo "Cloning Pico SDK $SDK_TAG into $SDK_DIR ..."
mkdir -p "$(dirname "$SDK_DIR")"
git clone --depth 1 --branch "$SDK_TAG" "$SDK_URL" "$SDK_DIR"
git -C "$SDK_DIR" submodule update --init --depth 1 "${SUBMODULES[@]}"
tag="$(git -C "$SDK_DIR" describe --tags --exact-match)"
[[ "$tag" == "$SDK_TAG" ]] || { echo "error: cloned SDK is at '$tag', expected $SDK_TAG" >&2; exit 1; }
echo "Pico SDK $SDK_TAG ready in $SDK_DIR"
