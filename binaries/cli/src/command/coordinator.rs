use super::Executable;
use crate::LISTEN_DEFAULT;
use dora_coordinator::Event;
use dora_coordinator::{CoordinatorStore, InMemoryStore};
use dora_core::topics::DORA_COORDINATOR_PORT_WS_DEFAULT;

#[cfg(feature = "tracing")]
use dora_tracing::TracingBuilder;

use eyre::Context;
use std::net::{IpAddr, SocketAddr};
use std::sync::Arc;
use tokio::runtime::Builder;
#[cfg(feature = "tracing")]
use tracing::level_filters::LevelFilter;

#[derive(Debug, clap::Args)]
/// Run coordinator
pub struct Coordinator {
    /// Network interface to bind to
    #[clap(long, default_value_t = LISTEN_DEFAULT, env = "DORA_COORDINATOR_INTERFACE")]
    interface: IpAddr,
    /// Port number to bind to
    #[clap(long, default_value_t = DORA_COORDINATOR_PORT_WS_DEFAULT, env = "DORA_COORDINATOR_PORT")]
    port: u16,
    /// Suppresses all log output to stdout.
    #[clap(long)]
    quiet: bool,
    /// State store backend: "redb", "memory", or "redb:/path/to/file.redb".
    /// The "redb" backend persists coordinator state to disk so it survives restarts.
    /// Use "memory" for ephemeral local development. Defaults to "redb", or to
    /// "memory" in a build without the `redb-backend` feature.
    #[clap(long, default_value = DEFAULT_STORE, value_parser = parse_store_spec)]
    store: String,
    /// Enable token authentication.
    ///
    /// When enabled, the coordinator generates a random token on startup
    /// and writes it to `.dora-token` in its working directory and in the
    /// user config directory (`~/.config/dora` on Linux,
    /// `~/Library/Application Support/dora` on macOS, `%APPDATA%\dora` on
    /// Windows). Clients must present this token to connect.
    #[clap(long)]
    auth: bool,
}

impl Executable for Coordinator {
    fn execute(self) -> eyre::Result<()> {
        #[cfg(feature = "tracing")]
        let span_store;
        #[cfg(feature = "tracing")]
        {
            use dora_tracing::span_store::new_shared_store;

            let name = "dora-coordinator";
            let store = new_shared_store();
            span_store = Some(store.clone());
            let mut builder = TracingBuilder::new(name);
            builder = builder.with_span_capture(store);
            if !self.quiet {
                builder = builder.with_stdout("info", false);
            }
            builder = builder.with_file(name, LevelFilter::INFO)?;
            // No OTLP layer, so there is no guard to keep.
            let _no_otlp_guard = builder
                .build()
                .wrap_err("failed to set up tracing subscriber")?;
        }
        #[cfg(not(feature = "tracing"))]
        let span_store = None;

        let store = create_store(&self.store)?;

        let rt = Builder::new_multi_thread()
            .enable_all()
            .build()
            .context("tokio runtime failed")?;
        let auth = self.auth;
        rt.block_on(async {
            let bind = SocketAddr::new(self.interface, self.port);
            let (port, task) = dora_coordinator::start_with_auth(
                bind,
                futures::stream::empty::<Event>(),
                store,
                span_store,
                auth,
            )
            .await?;
            if !self.quiet {
                println!("Listening on port {port}");
            }
            task.await
        })
        .context("failed to run dora-coordinator")
    }
}

/// The `--store` default: the persistent redb store when this build has it.
///
/// `dora up` spawns `dora coordinator` without `--store`, so a `redb` default in
/// a build without `redb-backend` would make every `dora up` fail (#4071).
#[cfg(feature = "redb-backend")]
const DEFAULT_STORE: &str = "redb";
#[cfg(not(feature = "redb-backend"))]
const DEFAULT_STORE: &str = "memory";

fn parse_store_spec(s: &str) -> Result<String, String> {
    match s {
        "memory" => Ok(s.to_string()),
        s if s == "redb" || s.starts_with("redb:") => Ok(s.to_string()),
        other => Err(format!(
            "unknown store backend: `{other}` (expected `memory` or `redb`)"
        )),
    }
}

fn create_store(spec: &str) -> eyre::Result<Arc<dyn CoordinatorStore>> {
    match spec {
        "memory" => Ok(Arc::new(InMemoryStore::new())),

        #[cfg(feature = "redb-backend")]
        "redb" => {
            let path = default_redb_path()?;
            Ok(Arc::new(
                dora_coordinator::dora_coordinator_store::RedbStore::open(&path)?,
            ))
        }

        #[cfg(feature = "redb-backend")]
        s if s.starts_with("redb:") => {
            let raw = &s["redb:".len()..];
            if raw.is_empty() {
                eyre::bail!("redb path cannot be empty; use `redb` for the default path");
            }
            let path = std::path::PathBuf::from(raw);
            if path
                .components()
                .any(|c| c == std::path::Component::ParentDir)
            {
                eyre::bail!("redb path must not contain `..` components");
            }
            Ok(Arc::new(
                dora_coordinator::dora_coordinator_store::RedbStore::open(&path)?,
            ))
        }

        #[cfg(not(feature = "redb-backend"))]
        s if s == "redb" || s.starts_with("redb:") => {
            eyre::bail!(
                "redb store requested but the `redb-backend` feature is not enabled. \
                 Rebuild with `--features redb-backend`."
            )
        }

        other => eyre::bail!("unknown store backend: `{other}` (expected `memory` or `redb`)"),
    }
}

/// `~/.dora` (HOME, falling back to USERPROFILE, then `.`). Path derivation
/// only — callers create the directory with the permissions they need.
pub(crate) fn dora_dir() -> std::path::PathBuf {
    let home = std::env::var("HOME")
        .or_else(|_| std::env::var("USERPROFILE"))
        .unwrap_or_else(|_| ".".into());
    std::path::PathBuf::from(home).join(".dora")
}

#[cfg(feature = "redb-backend")]
pub(crate) fn default_redb_path() -> eyre::Result<std::path::PathBuf> {
    let dir = dora_dir();
    // Create the directory (and any missing parents) as owner-only from the
    // start, closing the TOCTOU window between creation and set_permissions.
    // `DirBuilderExt::mode` does this per call, without changing the
    // process-wide umask (which would race with other threads creating files).
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        std::fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(&dir)?;
    }
    #[cfg(not(unix))]
    std::fs::create_dir_all(&dir)?;
    // Defense-in-depth: also set permissions explicitly.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700))?;
    }
    Ok(dir.join("coordinator.redb"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_store_spec_memory() {
        assert_eq!(parse_store_spec("memory").unwrap(), "memory");
    }

    #[test]
    fn parse_store_spec_redb() {
        assert_eq!(parse_store_spec("redb").unwrap(), "redb");
    }

    #[test]
    fn parse_store_spec_redb_with_path() {
        assert_eq!(
            parse_store_spec("redb:/tmp/test.redb").unwrap(),
            "redb:/tmp/test.redb"
        );
    }

    #[test]
    fn parse_store_spec_unknown() {
        assert!(parse_store_spec("sqlite").is_err());
    }

    /// `dora up` spawns the coordinator without `--store`, so the default
    /// must be a store this build can open.
    #[test]
    fn default_store_is_available_in_this_build() {
        use clap::Parser;

        #[derive(Parser)]
        struct Cli {
            #[clap(flatten)]
            coordinator: Coordinator,
        }

        let cli = Cli::try_parse_from(["dora"]).unwrap();
        assert_eq!(cli.coordinator.store, DEFAULT_STORE);
        // Opening the redb default would touch `~/.dora`; without the
        // feature, the default must not be the store `create_store` refuses.
        #[cfg(not(feature = "redb-backend"))]
        create_store(&cli.coordinator.store).unwrap();
    }
}
