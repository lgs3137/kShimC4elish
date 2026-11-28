#!/bin/sh
# Install Alpine Linux (WSL2) build dependencies for kShimC4elish.
set -eu
ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)

apk add --no-cache \
  bash git curl tar gzip xz coreutils \
  build-base cmake ninja \
  gcc-aarch64-none-elf binutils-aarch64-none-elf \
  dtc python3 py3-pip

if [ ! -x "$ROOT/build/venv/bin/genconfig" ]; then
  python3 -m venv "$ROOT/build/venv"
  "$ROOT/build/venv/bin/pip" install --upgrade pip kconfiglib
fi

echo
echo "Alpine Linux toolchain ready."
echo "Next steps:"
echo "  bash scripts/fetch_deps.sh"
echo "  bash scripts/build_runtime.sh config/elish_defconfig out/runtime"
