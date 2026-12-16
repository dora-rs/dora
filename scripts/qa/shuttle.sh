#!/usr/bin/env bash
# scripts/qa/shuttle.sh — randomized concurrency tests via Shuttle
#
# Runs the `shuttle_tests` unit tests of every crate that has a
# `#[cfg(dora_shuttle)]` module, built with `--cfg dora_shuttle` in its own
# target dir (the cfg in RUSTFLAGS would otherwise invalidate the normal build
# cache). What Shuttle can and can't test: docs/qa-runbook.md, "Shuttle
# concurrency tests".
#
# Budget: a few minutes cold, seconds of test time.

set -euo pipefail

cd "$(dirname "$0")/../.."

export RUSTFLAGS="${RUSTFLAGS:-} --cfg dora_shuttle"
export CARGO_TARGET_DIR=target/shuttle
# Shuttle warns in every test that it runs atomics as SeqCst; the runbook says so.
export SHUTTLE_SILENCE_WARNINGS=1

# Discover the crates instead of listing them, like kani.sh: a stale list would
# silently skip new tests and report a false green.
mapfile -t CRATES < <(
  grep -rl --include='*.rs' 'cfg(dora_shuttle)' apis binaries libraries \
    | while read -r file; do
        dir="$(dirname "$file")"
        while [[ ! -f "$dir/Cargo.toml" ]]; do dir="$(dirname "$dir")"; done
        sed -n 's/^name *= *"\(.*\)"/\1/p' "$dir/Cargo.toml" | head -1
      done | sort -u
)

if [[ ${#CRATES[@]} -eq 0 ]]; then
  echo "No cfg(dora_shuttle) code found in the workspace." >&2
  exit 1
fi

for crate in "${CRATES[@]}"; do
  echo "=== shuttle: $crate ==="
  out="$(cargo test -p "$crate" --lib shuttle_tests 2>&1 | tee /dev/stderr)"
  # Without the cfg (e.g. a CARGO_ENCODED_RUSTFLAGS in the environment, which
  # cargo prefers over RUSTFLAGS) the tests compile out and 0 of them pass.
  if ! grep -Eq '^test result: ok\. [1-9][0-9]* passed' <<<"$out"; then
    echo "shuttle: no shuttle_tests ran for $crate (is --cfg dora_shuttle reaching rustc?)" >&2
    exit 1
  fi
done
