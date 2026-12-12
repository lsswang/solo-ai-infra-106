#!/usr/bin/env bash
# Cold build of the compiled 3D collision engine.
# Removes prior artifacts first so evaluation "from cold compile" is honest.
set -euo pipefail
cd "$(dirname "$0")"

CXX="${CXX:-g++}"
BUILD_DIR="build"
LIB="$BUILD_DIR/libwengine.so"
CLI="$BUILD_DIR/wengine_cli"
mkdir -p data

BUILD_T0="$(date +%s.%N)"

echo "[build] compiler: $($CXX --version | head -1)"
rm -rf "$BUILD_DIR"
mkdir -p "$BUILD_DIR"

# -O3 for the batch kernels; -fPIC for the ctypes shared library.
# -Wall -Wextra keeps the ABI/arithmetic code honest.
COMMON_FLAGS=(-std=c++17 -O3 -ffast-math -fno-trapping-math -Wall -Wextra -Wno-unused-parameter)

echo "[build] compiling src/engine.cpp -> $LIB"
"$CXX" "${COMMON_FLAGS[@]}" -fPIC -shared src/engine.cpp -o "$LIB"

echo "[build] compiling src/cli.cpp -> $CLI"
"$CXX" "${COMMON_FLAGS[@]}" src/cli.cpp src/engine.cpp -o "$CLI"

BUILD_T1="$(date +%s.%N)"
BUILD_SECONDS="$(python3 -c "print(f'{$BUILD_T1 - $BUILD_T0:.3f}')")"

echo "[build] artifacts:"
ls -lh "$LIB" "$CLI" | awk '{print "   ", $5, $9}'

echo "[build] native self test:"
"$CLI" selftest

CXX_VERSION="$($CXX --version | head -1)"
python3 - "$BUILD_SECONDS" "$CXX_VERSION" <<'PY'
import json, sys, platform
from pathlib import Path
meta = {
    "cold_build_seconds": float(sys.argv[1]),
    "compiler": sys.argv[2],
    "platform": platform.platform(),
    "machine": platform.machine(),
    "library": "build/libwengine.so",
}
Path("data/build_meta.json").write_text(json.dumps(meta, indent=2))
print(f"[build] cold compile+link wall time: {sys.argv[1]}s; meta -> data/build_meta.json")
PY

echo "[build] OK"
