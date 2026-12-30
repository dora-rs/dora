#!/usr/bin/env sh
# Install the Dora CLI binary from GitHub Releases.
# Usage: curl -fsSL https://github.com/dora-rs/dora/releases/latest/download/dora-cli-installer.sh | sh

set -eu

REPO="dora-rs/dora"
DEST="$HOME/.dora/bin"

# Resolve latest tag
tag=$(curl -fsSL "https://api.github.com/repos/$REPO/releases/latest" | grep '"tag_name"' | cut -d'"' -f4)

# Detect target triple. Releases ship aarch64/x86_64 Linux and aarch64 macOS
# only — no x86_64-apple-darwin asset exists, so Intel Macs get the clear
# unsupported-platform error instead of a confusing download failure.
case "$(uname -m)-$(uname -s)" in
  aarch64-Linux)  target=aarch64-unknown-linux-gnu ;;
  arm64-Darwin)   target=aarch64-apple-darwin ;;
  x86_64-Linux)   target=x86_64-unknown-linux-gnu ;;
  *) echo "Unsupported platform: $(uname -m)-$(uname -s)" >&2; exit 1 ;;
esac

archive="https://github.com/$REPO/releases/download/$tag/dora-cli-$target.tar.gz"
echo "Installing dora $tag ($target) to $DEST"

# Download, extract, install (archive nests the binaries in a dora-cli-<target>/
# dir). `dora record`/`dora replay` look for `dora-record-node` and
# `dora-replay-node` next to the `dora` executable first.
mkdir -p "$DEST"
tmp=$(mktemp -d "$DEST/.install-XXXXXX")
trap 'rm -rf "$tmp"' EXIT
trap 'exit 1' HUP INT TERM
curl -fsSL "$archive" | tar -xz -C "$tmp" --strip-components 1 \
  "dora-cli-$target/dora" \
  "dora-cli-$target/dora-record-node" \
  "dora-cli-$target/dora-replay-node"
chmod 755 "$tmp/dora" "$tmp/dora-record-node" "$tmp/dora-replay-node"

# Check that the new binary runs here before it replaces an installed one. The
# glibc version comes from the `ubuntu-22.04` runners that release.yml builds on.
if ! "$tmp/dora" --version >/dev/null; then
  echo "dora $tag can't run on this system (see the error above), so it was not installed." >&2
  echo "On Linux, it needs glibc 2.34 or newer, as in Ubuntu 22.04 or Debian 12." >&2
  echo "The Python package also runs on older systems: uv tool install dora-rs-cli" >&2
  exit 1
fi
mv -f "$tmp/dora" "$tmp/dora-record-node" "$tmp/dora-replay-node" "$DEST"

# Add to PATH if not already there
add_to_rc() {
  rc="$1"
  if [ -f "$rc" ] && grep -q "$DEST" "$rc"; then
    return
  fi
  echo "export PATH=\"\$PATH:$DEST\"" >> "$rc"
  echo "Added $DEST to PATH in $rc (restart your shell or run: source $rc)"
}

case "${SHELL:-}" in
  */bash) add_to_rc "$HOME/.bashrc" ;;
  */zsh)  add_to_rc "$HOME/.zshrc" ;;
  *)
    echo "Add this to your shell profile:"
    echo "  export PATH=\"\$PATH:$DEST\""
    ;;
esac

echo "Done! Run 'dora --version' to verify."
