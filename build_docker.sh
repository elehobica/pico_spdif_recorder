#!/bin/bash
#------------------------------------------------------
# Copyright (c) 2026, Elehobica
# Released under the BSD-2-Clause
# refer to https://opensource.org/licenses/BSD-2-Clause
#------------------------------------------------------
#
# Local Docker build script that mirrors .github/workflows/build-binaries.yml.
# Uses the same SDK image as CI (elehobica/pico-sdk-dev-docker:sdk-2.3.0)
# and runs cmake/make inside the container.

set -e

IMAGE="elehobica/pico-sdk-dev-docker:sdk-2.3.0"
PROJECT_ROOT="$(cd "$(dirname "$0")" && pwd)"

usage() {
  cat <<EOF
Usage: $0 [target] [options]

Targets:
  pico    Build for Pico / Pico W       (rp2040, output: build/)
  pico2   Build for Pico 2 / Pico 2 W   (rp2350, output: build2/)
  all     Build both (default)
  sdio_test
          Build SDIO PoC test (lib/pico_sdio/test) for Pico and Pico 2
          (output: build_sdio_test/, build2_sdio_test/), not included in all

Options:
  -h, --help     Show this help
  -k, --keep     Keep build directory contents (incremental build)
  -s, --sync-interval MBYTES
                 Periodic f_sync interval of wav file in MB (default: 64, 0 = disabled)
  -d, --debug    Debug build with test commands (e.g. 'p' preset of a large file), not for release
                 (same output folders as release)
EOF
}

TARGET=all
KEEP=0
SYNC_MBYTES=
DEBUG=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    pico|pico2|all|sdio_test) TARGET="$1" ;;
    -h|--help)      usage; exit 0 ;;
    -k|--keep)      KEEP=1 ;;
    -d|--debug)     DEBUG=1 ;;
    -s|--sync-interval)
      shift
      if [[ ! "$1" =~ ^[0-9]+$ ]]; then echo "Invalid sync interval: $1" >&2; usage; exit 1; fi
      SYNC_MBYTES="$1" ;;
    *) echo "Unknown option: $1" >&2; usage; exit 1 ;;
  esac
  shift
done

# Run cmake/make inside the SDK container.
# Args: $1=build_dir  $2=extra cmake options (may be empty)  $3=source dir (default: project root)
run_build() {
  local build_dir="$1"
  local cmake_extra="$2"
  local src_dir="/workspace${3:+/$3}"

  if [[ "$KEEP" -eq 0 ]]; then
    rm -rf "$PROJECT_ROOT/$build_dir"
  fi
  mkdir -p "$PROJECT_ROOT/$build_dir"

  docker run --rm \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -e PICO_SDK_PATH=/home/rp2dev/pico/pico-sdk \
    -e PICO_EXTRAS_PATH=/home/rp2dev/pico/pico-extras \
    -e PICO_EXAMPLES_PATH=/home/rp2dev/pico/pico-examples \
    -v "$PROJECT_ROOT":/workspace \
    -w "/workspace/$build_dir" \
    "$IMAGE" \
    bash -c "cmake $cmake_extra $src_dir && make -j\$(nproc)"
}

BUILT_DIRS=()
if [[ -n "$SYNC_MBYTES" ]]; then
  CMAKE_OPT="-DPERIODIC_SYNC_MBYTES=$SYNC_MBYTES"
else
  CMAKE_OPT="-UPERIODIC_SYNC_MBYTES"  # clear cached value to use default
fi
if [[ "$DEBUG" -eq 1 ]]; then
  CMAKE_OPT="$CMAKE_OPT -DDEBUG_BUILD=ON"
else
  CMAKE_OPT="$CMAKE_OPT -DDEBUG_BUILD=OFF"  # override cached value with -k
fi

case "$TARGET" in
  pico|all)
    echo "===== Build Pico (rp2040) ====="
    run_build build "$CMAKE_OPT"
    BUILT_DIRS+=(build)
    ;;
esac
case "$TARGET" in
  pico2|all)
    echo "===== Build Pico 2 (rp2350) ====="
    run_build build2 "-DPICO_PLATFORM=rp2350 -DPICO_BOARD=pico2 $CMAKE_OPT"
    BUILT_DIRS+=(build2)
    ;;
esac
case "$TARGET" in
  sdio_test)
    echo "===== Build SDIO test Pico (rp2040) ====="
    run_build build_sdio_test "" lib/pico_sdio/test
    echo "===== Build SDIO test Pico 2 (rp2350) ====="
    run_build build2_sdio_test "-DPICO_PLATFORM=rp2350 -DPICO_BOARD=pico2" lib/pico_sdio/test
    BUILT_DIRS+=(build_sdio_test build2_sdio_test)
    ;;
esac

echo ""
echo "===== Output ====="
for d in "${BUILT_DIRS[@]}"; do
  for f in "$PROJECT_ROOT/$d"/*.uf2; do
    [[ -f "$f" ]] && echo "  $d/$(basename "$f")"
  done
done
