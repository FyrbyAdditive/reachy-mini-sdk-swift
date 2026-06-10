#!/bin/bash
# Stage libmujoco + headers from the Python wheel into .mujoco/ so the Swift
# MuJoCo backend links against the EXACT same binary the Python daemon uses
# (mujoco==3.3.0, the version pinned by upstream reachy_mini).
#
# Usage (from the repo root, after `uv pip install -p .venv/bin/python mujoco==3.3.0`):
#   Scripts/setup_mujoco.sh
#
# The .mujoco/ directory is gitignored; re-run after recreating the venv.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
WHEEL_DIR="$REPO/.venv/lib/python3.12/site-packages/mujoco"
DEST="$REPO/.mujoco"

if [[ ! -f "$WHEEL_DIR/libmujoco.3.3.0.dylib" ]]; then
    echo "error: $WHEEL_DIR/libmujoco.3.3.0.dylib not found." >&2
    echo "Install it first: uv pip install -p .venv/bin/python 'mujoco==3.3.0'" >&2
    exit 1
fi

rm -rf "$DEST"
mkdir -p "$DEST"
cp "$WHEEL_DIR/libmujoco.3.3.0.dylib" "$DEST/"
cp -R "$WHEEL_DIR/include" "$DEST/include"

# The wheel dylib's install name expects a framework layout
# (@rpath/mujoco.framework/Versions/A/...). Give it a flat name so a plain
# -L/-lmujoco.3.3.0 + rpath to .mujoco resolves it.
install_name_tool -id "@rpath/libmujoco.3.3.0.dylib" "$DEST/libmujoco.3.3.0.dylib"
codesign --force --sign - "$DEST/libmujoco.3.3.0.dylib" 2>/dev/null || true

echo "staged $(ls "$DEST")"
echo "MuJoCo $(grep -o 'mjVERSION_HEADER [0-9]*' "$DEST/include/mujoco/mujoco.h" || true) ready at $DEST"
