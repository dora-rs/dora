#!/usr/bin/env bash
# scripts/qa/miri.sh — undefined-behavior check via Miri on the unsafe hotspots
#
# Runs a curated set of tests that exercise `unsafe` code under Miri. Miri
# can't run the workspace wholesale: crates that link zenoh or
# shared-memory-server call FFI (`shm_open`, sockets) that Miri does not
# support. Each target below was verified to run clean; add a target only
# after a verified clean run.
#
#   dora-node-api-c      apis/c/node/src/lib.rs unit tests: the C node's raw
#                        pointer handling (`data_slice`, input readers, null
#                        tolerance). Needs -Zmiri-disable-isolation because
#                        the testing node reads the wall clock.
#   dora-arrow-convert   libraries/arrow-convert/src/ffi_bridge.rs: the
#                        transmutes between the arrow 58 and 59 C Data
#                        Interface structs, and their release callbacks.
#                        Also src/internal.rs: slices of nested arrays built
#                        with `build_unchecked`.
#
# Install: rustup toolchain install nightly --component miri
#          (`make qa-miri-install`)
#
# Budget: ~5 min cold (Miri builds its own sysroot and recompiles the crate
# graph), a few seconds of test time per target.

set -euo pipefail

cd "$(dirname "$0")/../.."

TOOLCHAIN="${MIRI_TOOLCHAIN:-nightly}"

if ! cargo "+$TOOLCHAIN" miri --version >/dev/null 2>&1; then
  echo "Miri not installed for toolchain '$TOOLCHAIN'. Run: make qa-miri-install"
  echo "  (rustup toolchain install $TOOLCHAIN --component miri)"
  exit 2
fi

status=0

echo "=== miri: dora-node-api-c (lib tests) ==="
MIRIFLAGS="${MIRIFLAGS:-} -Zmiri-disable-isolation" \
  cargo "+$TOOLCHAIN" miri test -p dora-node-api-c --lib || status=1

echo "=== miri: dora-arrow-convert ffi_bridge and internal (arrow-v58) ==="
cargo "+$TOOLCHAIN" miri test -p dora-arrow-convert --features arrow-v58 --lib -- ffi_bridge internal \
  || status=1

exit "$status"
