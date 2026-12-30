# Installation

## From crates.io (recommended)

```bash
cargo install dora-cli           # CLI (dora command)
pip install dora-rs              # Python node/operator API
```

The Python API needs CPython 3.11 or newer.

## From source

```bash
git clone https://github.com/dora-rs/dora.git
cd dora
cargo build --release -p dora-cli
PATH=$PATH:$(pwd)/target/release

# Python API (requires maturin >= 1.8: pip install maturin)
# Must run from the package directory for dependency resolution
cd apis/python/node && maturin develop --uv && cd ../../..
```

## Platform installers

**macOS / Linux:**

```bash
curl --proto '=https' --tlsv1.2 -LsSf \
  https://github.com/dora-rs/dora/releases/latest/download/dora-cli-installer.sh | sh
```

The Linux binaries need glibc 2.34 or newer, as in Ubuntu 22.04 or Debian 12. On
older systems and on Alpine, install the CLI from PyPI instead, for example with
`uv tool install dora-rs-cli`.

**Windows:**

```powershell
powershell -ExecutionPolicy ByPass -c "irm https://github.com/dora-rs/dora/releases/latest/download/dora-cli-installer.ps1 | iex"
```

## Build features

| Feature | Description | Default |
|---------|-------------|---------|
| `tracing` | OpenTelemetry tracing support | Yes |
| `metrics` | OpenTelemetry metrics collection | Yes |
| `redb-backend` | Persistent coordinator state (redb) | Yes |

```bash
# Without OpenTelemetry tracing and metrics
cargo install dora-cli --no-default-features --features redb-backend
```

## Verify

```bash
dora --version
dora status
```
