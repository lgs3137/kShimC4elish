#!/usr/bin/env bash
# Install Ubuntu 24.04 build dependencies for kShimC4elish.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

sudo apt-get update
sudo apt-get install -y \
  build-essential cmake ninja-build git curl \
  gcc-aarch64-linux-gnu g++-aarch64-linux-gnu \
  python3 python3-venv python3-pip device-tree-compiler

if [ ! -x "$ROOT/build/venv/bin/genconfig" ]; then
  python3 -m venv "$ROOT/build/venv"
  "$ROOT/build/venv/bin/pip" install --upgrade pip kconfiglib
fi

echo
echo "Ubuntu 24.04 toolchain ready."
echo "Next steps:"
echo "  1. bash scripts/fetch_deps.sh"
echo "  2. bash scripts/build_runtime.sh config/elish_defconfig out/runtime"
