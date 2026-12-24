#!/usr/bin/env sh
# Install the Dora CLI binary from GitHub Releases.
# Usage: curl -fsSL https://github.com/dora-rs/dora/releases/latest/download/dora-cli-installer.sh | sh

set -eu

REPO="dora-rs/dora"
DEST="$HOME/.dora/bin"

# Resolve the latest tag from where the release page redirects
# (`.../releases/tag/v1.2.0`). The GitHub API allows only 60 unauthenticated
# requests per hour per IP, and its refusal used to leave the tag empty.
latest=$(curl -fsSLI -o /dev/null -w '%{url_effective}' "https://github.com/$REPO/releases/latest") || latest=
tag=${latest##*/}
case "$tag" in
  v[0-9]*) ;;
  *) echo "Could not determine the latest dora release from GitHub" >&2; exit 1 ;;
esac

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
curl -fsSL "$archive" | tar -xz -C "$DEST" --strip-components 1 \
  "dora-cli-$target/dora" \
  "dora-cli-$target/dora-record-node" \
  "dora-cli-$target/dora-replay-node"
chmod 755 "$DEST/dora" "$DEST/dora-record-node" "$DEST/dora-replay-node"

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
