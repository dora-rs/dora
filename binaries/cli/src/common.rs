use crate::{
    LOCALHOST,
    formatting::FormatDataflowError,
    ws_client::{CoordinatorRejected, WsSession},
};
use dora_core::{
    descriptor::{Descriptor, source_is_url},
    topics::DORA_COORDINATOR_PORT_WS_DEFAULT,
};
use dora_download::download_file;
use dora_message::{
    MAX_CONTROL_MESSAGE_BYTES,
    cli_to_coordinator::ControlRequest,
    coordinator_to_cli::{ControlRequestReply, DataflowList, DataflowResult},
    descriptor::Deploy,
    ws_protocol::WsRequest,
};
use eyre::{Context, bail};
use std::{
    env::current_dir,
    io::IsTerminal,
    net::{IpAddr, SocketAddr},
    path::{Path, PathBuf},
};
use tokio::runtime::Builder;
use uuid::Uuid;

/// Whether `key` should leave one of the CLI's TUIs: `q`, `Esc`, or Ctrl-C.
///
/// Raw mode turns off the terminal's signal generation, so Ctrl-C arrives as
/// a `'c'` key event with the CONTROL modifier rather than as SIGINT. Check
/// this before any plain `'c'` binding, which would otherwise swallow it.
pub(crate) fn is_quit_key(key: &crossterm::event::KeyEvent) -> bool {
    use crossterm::event::{KeyCode, KeyModifiers};
    matches!(key.code, KeyCode::Char('q') | KeyCode::Esc)
        || (key.modifiers.contains(KeyModifiers::CONTROL) && key.code == KeyCode::Char('c'))
}

/// Monomorphic wrapper around `duration_str::parse` for use as a clap
/// `value_parser` (the generic signature of `parse` in duration-str 0.21+
/// cannot be used as a parser function directly).
pub(crate) fn parse_duration(s: &str) -> Result<std::time::Duration, String> {
    duration_str::parse(s)
}

/// Whether a coordinator error message indicates the dataflow has already
/// completed and been dropped from the running-dataflows table.
///
/// `LogSubscribe` reports `"no running dataflow with id X"` (see
/// `binaries/coordinator/src/ws_control.rs:164`) and `WaitForSpawn` reports
/// `"unknown dataflow X"` (see `binaries/coordinator/src/lib.rs:696`). Both
/// hit this race for sub-second dataflows: the coordinator removes the
/// entry as soon as the dataflow finishes, so any request that arrives
/// afterwards errors — even though the dataflow ran successfully and the
/// CLI already received `DataflowStartTriggered`.
pub(crate) fn error_indicates_dataflow_finished(msg: &str) -> bool {
    msg.contains("no running dataflow with id") || msg.contains("unknown dataflow")
}

pub(crate) fn handle_dataflow_result(
    result: DataflowResult,
    uuid: Option<Uuid>,
) -> Result<(), eyre::Error> {
    if result.is_ok() {
        Ok(())
    } else {
        Err(match uuid {
            Some(uuid) => {
                eyre::eyre!("Dataflow {uuid} failed:\n{}", FormatDataflowError(&result))
            }
            None => {
                eyre::eyre!("Dataflow failed:\n{}", FormatDataflowError(&result))
            }
        })
    }
}

/// Returns `true` if `request` carries any per-node `config:` block that
/// relies on the coordinator decoding the out-of-band `user_configs` /
/// `user_config` wire fields.
pub(crate) fn request_carries_node_config(request: &ControlRequest) -> bool {
    match request {
        ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. } => {
            dataflow.nodes.iter().any(|n| n.config.is_some())
        }
        ControlRequest::AddNode { node, .. } | ControlRequest::ReplaceNode { node, .. } => {
            node.config.is_some()
        }
        _ => false,
    }
}

/// Explain a failed control request that was larger than the coordinator accepts.
///
/// The coordinator closes the socket on such a message, so all the CLI sees is a
/// closed connection. The request is still sent first: a newer coordinator may
/// accept more than [`MAX_CONTROL_MESSAGE_BYTES`].
///
/// Returns `None` if the request is within the limit.
fn oversized_request_hint(request: &ControlRequest, encoded: &[u8]) -> Option<String> {
    // `WsSession::request` sends `encoded` as the `params` of a `WsRequest`.
    let envelope = serde_json::to_vec(&WsRequest {
        id: Uuid::nil(),
        method: "control".into(),
        params: serde_json::Value::Null,
    })
    .ok()?;
    let size = envelope.len() - "null".len() + encoded.len();
    if size <= MAX_CONTROL_MESSAGE_BYTES {
        return None;
    }

    let mut configs: Vec<_> = match request {
        ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. } => dataflow
            .user_configs_yaml()
            .unwrap_or_default()
            .into_iter()
            .map(|(id, yaml)| (id, yaml.len()))
            .collect(),
        _ => Vec::new(),
    };
    configs.sort_by_key(|(_, size)| std::cmp::Reverse(*size));
    let largest: String = configs
        .iter()
        .take(3)
        .map(|(id, size)| format!(" `{id}` has a {size}-byte `config:`."))
        .collect();
    Some(format!(
        "the request is {size} bytes, and the coordinator closes the connection on messages \
         over its limit ({MAX_CONTROL_MESSAGE_BYTES} bytes in this dora version).{largest} \
         Large `config:` or `env:` values can be stored in files and passed by path"
    ))
}

/// Send a control request and deserialize the reply.
///
/// Returns `Err` if the coordinator replies with
/// [`ControlRequestReply::Error`], so callers don't need to match
/// on the error variant themselves (dora-rs/adora#153).
pub(crate) fn send_control_request(
    session: &WsSession,
    request: &ControlRequest,
) -> eyre::Result<ControlRequestReply> {
    if request_carries_node_config(request) && !session.supports_node_config() {
        eyre::bail!(
            "cannot deliver per-node `config:` blocks: the connected coordinator \
             does not support per-node `config:` delivery; upgrade dora-coordinator"
        );
    }
    let request_bytes = serde_json::to_vec(&request.to_wire_value()?)
        .wrap_err("failed to serialize control request")?;
    let reply_raw = session.request(&request_bytes).wrap_err_with(|| {
        oversized_request_hint(request, &request_bytes)
            .unwrap_or_else(|| "failed to send control request".into())
    })?;
    let reply: ControlRequestReply =
        serde_json::from_slice(&reply_raw).wrap_err("failed to parse reply")?;
    match reply {
        ControlRequestReply::Error(err) => Err(eyre::eyre!("{err}")),
        other => Ok(other),
    }
}

/// Extract a specific reply variant, returning an error for mismatches.
///
/// Eliminates the repetitive
/// `match reply { Variant(x) => x, other => bail!("unexpected: {other:?}") }`
/// at every CLI call site (dora-rs/adora#153).
macro_rules! expect_reply {
    // Tuple variant: ControlRequestReply::Foo(inner)
    ($reply:expr, $variant:ident ($inner:ident)) => {
        match $reply {
            dora_message::coordinator_to_cli::ControlRequestReply::$variant($inner) => {
                Ok($inner)
            }
            other => Err(eyre::eyre!(
                "unexpected reply (expected {}): {other:?}",
                stringify!($variant)
            )),
        }
    };
    // Struct variant with one field: ControlRequestReply::Foo { a, .. }
    ($reply:expr, $variant:ident { $field:ident }) => {
        match $reply {
            dora_message::coordinator_to_cli::ControlRequestReply::$variant { $field, .. } => {
                Ok($field)
            }
            other => Err(eyre::eyre!(
                "unexpected reply (expected {}): {other:?}",
                stringify!($variant)
            )),
        }
    };
    // Struct variant with multiple fields: ControlRequestReply::Foo { a, b, .. }
    ($reply:expr, $variant:ident { $($field:ident),+ $(,)? }) => {
        match $reply {
            dora_message::coordinator_to_cli::ControlRequestReply::$variant { $($field),+ , .. } => {
                Ok(($($field),+))
            }
            other => Err(eyre::eyre!(
                "unexpected reply (expected {}): {other:?}",
                stringify!($variant)
            )),
        }
    };
}
pub(crate) use expect_reply;

pub(crate) fn query_running_dataflows(session: &WsSession) -> eyre::Result<DataflowList> {
    let reply = send_control_request(session, &ControlRequest::List)?;
    expect_reply!(reply, DataflowList(list))
}

/// The dataflow a `stop`/`restart`-style command should act on.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum DataflowTarget {
    Uuid(Uuid),
    Name(String),
    /// Neither an identifier nor `--name` was given.
    Interactive,
}

impl DataflowTarget {
    /// Pick the target from a positional `NAME_OR_UUID` and an explicit
    /// `-n/--name`. A positional value that parses as a UUID is a UUID;
    /// anything else, and every `--name` value, is a name. `--name` never
    /// goes through UUID parsing, so a dataflow started with a UUID-shaped
    /// `--name` can still be addressed by that name.
    pub(crate) fn from_args(identifier: Option<String>, name: Option<String>) -> Self {
        match (identifier, name) {
            (Some(ident), _) => match Uuid::parse_str(&ident) {
                Ok(uuid) => Self::Uuid(uuid),
                Err(_) => Self::Name(ident),
            },
            (None, Some(name)) => Self::Name(name),
            (None, None) => Self::Interactive,
        }
    }
}

pub(crate) fn resolve_dataflow_identifier_interactive(
    session: &WsSession,
    name_or_uuid: Option<&str>,
) -> eyre::Result<Uuid> {
    if let Some(uuid) = name_or_uuid.and_then(|s| Uuid::parse_str(s).ok()) {
        return Ok(uuid);
    }

    let list = query_running_dataflows(session).wrap_err("failed to query running dataflows")?;
    let active: Vec<dora_message::coordinator_to_cli::DataflowIdAndName> = list.get_active();
    if let Some(name) = name_or_uuid {
        let Some(dataflow) = active.iter().find(|it| it.name.as_deref() == Some(name)) else {
            let available: Vec<_> = active.iter().filter_map(|d| d.name.as_deref()).collect();
            if available.is_empty() {
                bail!(
                    "no dataflow with name `{name}` is running\n\n  \
                     hint: use `dora list` to see running dataflows"
                );
            } else {
                bail!(
                    "no dataflow with name `{name}` is running\n\n  \
                     hint: running dataflows: {}",
                    available.join(", ")
                );
            }
        };
        return Ok(dataflow.uuid);
    }
    Ok(match &active[..] {
        [] => bail!(
            "no dataflows are running\n\n  \
             hint: start a dataflow with `dora start` or `dora run`"
        ),
        [entry] => entry.uuid,
        _ => {
            if !std::io::stdin().is_terminal() {
                bail!("Multiple dataflows running. Specify a UUID or name.");
            }
            inquire::Select::new("Choose dataflow:", active)
                .prompt()?
                .uuid
        }
    })
}

#[derive(Debug, clap::Args)]
pub(crate) struct CoordinatorOptions {
    /// Address of the dora coordinator
    #[clap(long, value_name = "IP", default_value_t = LOCALHOST, env = "DORA_COORDINATOR_ADDR")]
    pub coordinator_addr: IpAddr,
    /// Port number of the coordinator WebSocket server
    #[clap(long, value_name = "PORT", default_value_t = DORA_COORDINATOR_PORT_WS_DEFAULT, env = "DORA_COORDINATOR_PORT")]
    pub coordinator_port: u16,
}

impl CoordinatorOptions {
    pub fn socket_addr(&self) -> SocketAddr {
        (self.coordinator_addr, self.coordinator_port).into()
    }

    pub fn connect(&self) -> eyre::Result<WsSession> {
        connect_to_coordinator(self.socket_addr())
    }
}

pub(crate) fn connect_to_coordinator(coordinator_addr: SocketAddr) -> eyre::Result<WsSession> {
    WsSession::connect(coordinator_addr)
}

/// Whether a [`connect_to_coordinator`] error came from a coordinator that is
/// running but turned this CLI away (rejected `--auth` token or version
/// handshake), as opposed to no coordinator answering at all.
///
/// A command that starts a coordinator, or builds locally, when none is
/// reachable must surface this error instead: a second coordinator cannot
/// start on the same port, and a local build skips the `deploy:` targets.
/// `dora logs` still falls back to the local `out/` logs, with a warning,
/// because the refusing coordinator may not be the one that ran the dataflow.
pub(crate) fn coordinator_rejected(err: &eyre::Report) -> bool {
    err.downcast_ref::<CoordinatorRejected>().is_some()
}

/// Try to connect to the coordinator, retrying for `timeout` before giving up.
///
/// A rejection is returned at once: retrying cannot fix a wrong token or a
/// version mismatch.
pub(crate) fn connect_with_retry(
    addr: SocketAddr,
    timeout: std::time::Duration,
) -> eyre::Result<WsSession> {
    let deadline = std::time::Instant::now() + timeout;
    loop {
        match connect_to_coordinator(addr) {
            Ok(session) => return Ok(session),
            Err(err) if !coordinator_rejected(&err) && std::time::Instant::now() < deadline => {
                std::thread::sleep(std::time::Duration::from_millis(50));
            }
            Err(err) => return Err(err),
        }
    }
}

pub(crate) fn resolve_dataflow(dataflow: String) -> eyre::Result<PathBuf> {
    let dataflow = if source_is_url(&dataflow) {
        // try to download the shared library
        let target_path = current_dir().context("Could not access the current dir")?;
        let rt = Builder::new_current_thread()
            .enable_all()
            .build()
            .context("tokio runtime failed")?;
        rt.block_on(async { download_file(&dataflow, &target_path, None).await })
            .wrap_err("failed to download dataflow yaml file")?
    } else {
        PathBuf::from(dataflow)
    };
    Ok(dataflow)
}

/// Resolve the descriptor-relative working dir, preferring an explicit
/// override over `dataflow_path.parent()`. Used for module expansion
/// and relative node binary resolution. See the canonicalizing sibling
/// `canonicalize_working_dir` for the cargo / coordinator path.
pub(crate) fn working_dir_or_parent<'a>(
    override_: Option<&'a Path>,
    dataflow_path: &'a Path,
) -> &'a Path {
    match override_ {
        Some(p) => p,
        None => dataflow_path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new(".")),
    }
}

pub(crate) use dora_core::descriptor::canonicalize_working_dir;

/// Returns `true` if the node's deploy config routes it to a specific
/// (possibly remote) daemon rather than the default/unnamed one.
///
/// This mirrors the coordinator's `resolve_daemon` priority
/// (`machine` > `labels` > unnamed): a node is pinned when it either names a
/// `machine` or carries a non-empty `labels` set, since label-based
/// scheduling can match a remote daemon just as `machine` can. Only nodes
/// that pin nothing land on the local/default daemon and may safely reuse the
/// CLI-side [`local_working_dir`] fast path.
///
/// A `deploy` block that merely sets `working_dir` (no `machine`, no `labels`)
/// does *not* pin a daemon. The previous `map(|d| d.machine.as_ref())`
/// produced an `Option<Option<_>>` whose `is_none()` was true only when the
/// whole `deploy` block was absent, so it both disabled the fast path for
/// harmless `working_dir`-only blocks and ignored `labels` entirely.
fn deploy_pins_daemon(deploy: Option<&Deploy>) -> bool {
    deploy.is_some_and(|d| d.machine.is_some() || !d.labels.is_empty())
}

pub(crate) fn local_working_dir(
    dataflow_path: &Path,
    dataflow_descriptor: &Descriptor,
    coordinator_session: &WsSession,
) -> eyre::Result<Option<PathBuf>> {
    Ok(
        if dataflow_descriptor
            .nodes
            .iter()
            .all(|n| !deploy_pins_daemon(n.deploy.as_ref()))
            && cli_and_daemon_on_same_machine(coordinator_session)?
        {
            Some(canonicalize_working_dir(None, dataflow_path)?)
        } else {
            None
        },
    )
}

pub(crate) fn cli_and_daemon_on_same_machine(session: &WsSession) -> eyre::Result<bool> {
    let reply = send_control_request(session, &ControlRequest::CliAndDefaultDaemonOnSameMachine)?;
    let (default_daemon, cli) = expect_reply!(
        reply,
        CliAndDefaultDaemonIps {
            default_daemon,
            cli
        }
    )?;
    Ok(default_daemon.is_some() && default_daemon == cli)
}

pub(crate) fn write_events_to() -> Option<PathBuf> {
    std::env::var("DORA_WRITE_EVENTS_TO")
        .ok()
        .map(PathBuf::from)
}

/// A loopback address whose connections are refused, for tests of the
/// "coordinator not running" path. Keep the returned guard alive for the
/// whole test: it holds the port so no other test in the binary can bind it.
///
/// The port is the local end of an established loopback connection. No
/// socket listens on it, so a connect gets a RST, i.e. a refusal, on every
/// OS. Two simpler ways to get such a port fail (#4026):
/// - binding a `TcpListener` and dropping it frees the port, and a test
///   running in parallel can take it before the connect, turning the
///   refusal into a reset or a reply;
/// - a bound but non-listening socket holds the port, but macOS drops the
///   SYN to it silently, so the connect times out after ~75 s instead.
#[cfg(test)]
pub(crate) fn refused_port() -> (RefusedPortGuard, std::net::SocketAddr) {
    use std::net::{TcpListener, TcpStream};
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
    let (server, _) = listener.accept().unwrap();
    let addr = client.local_addr().unwrap();
    (
        RefusedPortGuard {
            _client: client,
            _server: server,
        },
        addr,
    )
}

/// Holds the port returned by [`refused_port`]; see there.
#[cfg(test)]
pub(crate) struct RefusedPortGuard {
    _client: std::net::TcpStream,
    _server: std::net::TcpStream,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[test]
    fn dataflow_target_name_flag_skips_uuid_parsing() {
        let uuid_shaped = "0123456789abcdef0123456789abcdef".to_string();
        assert_eq!(
            DataflowTarget::from_args(None, Some(uuid_shaped.clone())),
            DataflowTarget::Name(uuid_shaped)
        );
    }

    #[test]
    fn dataflow_target_positional_uuid_or_name() {
        let uuid = Uuid::new_v4();
        assert_eq!(
            DataflowTarget::from_args(Some(uuid.to_string()), None),
            DataflowTarget::Uuid(uuid)
        );
        assert_eq!(
            DataflowTarget::from_args(Some("my-flow".into()), None),
            DataflowTarget::Name("my-flow".into())
        );
        assert_eq!(
            DataflowTarget::from_args(None, None),
            DataflowTarget::Interactive
        );
    }

    #[test]
    fn working_dir_or_parent_prefers_override() {
        let dataflow = Path::new("/repo/examples/foo/dataflow.yml");
        let override_ = Path::new("/tmp/elsewhere");
        assert_eq!(working_dir_or_parent(Some(override_), dataflow), override_);
    }

    #[test]
    fn working_dir_or_parent_falls_back_to_dataflow_parent() {
        let dataflow = Path::new("/repo/examples/foo/dataflow.yml");
        assert_eq!(
            working_dir_or_parent(None, dataflow),
            Path::new("/repo/examples/foo")
        );
    }

    #[test]
    fn working_dir_or_parent_handles_bare_filename() {
        // `Path::parent()` on "dataflow.yml" returns `Some("")` not `None`.
        // The helper should ultimately treat this as "." (current dir).
        let dataflow = Path::new("dataflow.yml");
        assert_eq!(working_dir_or_parent(None, dataflow), Path::new("."));
    }

    #[test]
    fn canonicalize_working_dir_prefers_override() {
        let tmp = tempfile::tempdir().unwrap();
        let dataflow = tmp.path().join("dataflow.yml");
        std::fs::write(&dataflow, "").unwrap();
        let got = canonicalize_working_dir(Some(tmp.path()), &dataflow).unwrap();
        assert_eq!(got, dunce::canonicalize(tmp.path()).unwrap());
    }

    #[test]
    fn canonicalize_working_dir_falls_back_to_dataflow_parent() {
        let tmp = tempfile::tempdir().unwrap();
        let dataflow = tmp.path().join("dataflow.yml");
        std::fs::write(&dataflow, "").unwrap();
        let got = canonicalize_working_dir(None, &dataflow).unwrap();
        assert_eq!(got, dunce::canonicalize(tmp.path()).unwrap());
    }

    #[test]
    fn canonicalize_working_dir_errors_on_missing_override() {
        let missing = Path::new("/definitely/not/a/real/path/for/tests");
        let dataflow = Path::new("/tmp/does-not-matter.yml");
        assert!(canonicalize_working_dir(Some(missing), dataflow).is_err());
    }

    #[test]
    fn canonicalize_working_dir_symlinked_entrypoint() {
        let tmp = tempfile::tempdir().unwrap();
        let target_dir = tmp.path().join("target");
        let symlink_dir = tmp.path().join("symlink_holder");
        std::fs::create_dir(&target_dir).unwrap();
        std::fs::create_dir(&symlink_dir).unwrap();
        let target_file = target_dir.join("dataflow.yml");
        std::fs::write(&target_file, "").unwrap();
        let symlink_file = symlink_dir.join("entrypoint.yml");

        #[cfg(unix)]
        std::os::unix::fs::symlink(&target_file, &symlink_file).unwrap();
        #[cfg(windows)]
        if std::os::windows::fs::symlink_file(&target_file, &symlink_file).is_err() {
            return;
        }

        let got = canonicalize_working_dir(None, &symlink_file).unwrap();
        assert_eq!(got, dunce::canonicalize(&symlink_dir).unwrap());
    }

    /// Pins the duration grammar accepted by `--stop-after`/`--grace`/
    /// `--since`/`--until` so a future `duration-str` bump can't silently
    /// change CLI flag behavior.
    #[test]
    fn parse_duration_accepts_common_forms() {
        use std::time::Duration;
        assert_eq!(parse_duration("10s"), Ok(Duration::from_secs(10)));
        assert_eq!(parse_duration("500ms"), Ok(Duration::from_millis(500)));
        assert_eq!(parse_duration("2m"), Ok(Duration::from_secs(120)));
        assert_eq!(parse_duration("1h30m"), Ok(Duration::from_secs(5400)));
        // Bare numbers are seconds.
        assert_eq!(parse_duration("15"), Ok(Duration::from_secs(15)));
    }

    #[test]
    fn parse_duration_rejects_garbage() {
        assert!(parse_duration("").is_err());
        assert!(parse_duration("abc").is_err());
        assert!(parse_duration("-5s").is_err());
    }

    fn deploy_with(machine: Option<&str>) -> Deploy {
        // `Deploy` is `#[non_exhaustive]`, so neither a struct literal nor
        // functional-update syntax is available here.
        let mut deploy = Deploy::default();
        deploy.machine = machine.map(str::to_owned);
        deploy
    }

    #[test]
    fn deploy_pins_daemon_on_machine_or_labels() {
        // No deploy block at all -> not pinned.
        assert!(!deploy_pins_daemon(None));
        // Deploy block that only sets working_dir (machine: None, no labels) ->
        // not pinned. This is the case the old `map(...).is_none()` mishandled:
        // it disabled the local fast path for any deploy block at all.
        let mut only_working_dir = deploy_with(None);
        only_working_dir.working_dir = Some("/some/dir".into());
        assert!(!deploy_pins_daemon(Some(&only_working_dir)));
        // Deploy block that pins a machine -> pinned.
        assert!(deploy_pins_daemon(Some(&deploy_with(Some("gpu-box")))));
        // Deploy block that only sets labels (machine: None) -> pinned. The
        // coordinator's `resolve_daemon` routes a labels-only node to a
        // label-matching daemon, which may be remote, so the local
        // working-dir fast path must stay disabled.
        let mut only_labels = deploy_with(None);
        only_labels.labels = BTreeMap::from([("gpu".to_owned(), "true".to_owned())]);
        assert!(deploy_pins_daemon(Some(&only_labels)));
    }
}

/// [`coordinator_rejected`] separates "a coordinator refused us" from "no
/// coordinator answered". Commands that fall back to local data or spawn a
/// coordinator depend on it, so a 401 must not look like a closed port.
#[cfg(test)]
mod coordinator_rejected_tests {
    use super::{connect_to_coordinator, connect_with_retry, coordinator_rejected};
    use std::io::{Read, Write};
    use std::net::{SocketAddr, TcpListener};
    use std::time::{Duration, Instant};

    /// Answers every WS upgrade on a fresh port with `401 Unauthorized`, like
    /// a coordinator started with `--auth` given a wrong token. Returns the
    /// address and a counter of the connections it saw.
    fn unauthorized_server() -> (SocketAddr, std::sync::Arc<std::sync::atomic::AtomicUsize>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let seen = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let counter = seen.clone();
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else { return };
                counter.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                let mut buf = [0u8; 4096];
                let _ = stream.read(&mut buf);
                let _ = stream.write_all(b"HTTP/1.1 401 Unauthorized\r\nContent-Length: 0\r\n\r\n");
            }
        });
        (addr, seen)
    }

    #[test]
    fn auth_failure_is_a_rejection() {
        let (addr, _) = unauthorized_server();
        let err = connect_to_coordinator(addr)
            .err()
            .expect("401 must fail the connection");
        assert!(coordinator_rejected(&err), "{err:#}");
        assert!(
            format!("{err:#}").contains("authentication failed"),
            "{err:#}"
        );
    }

    /// The hint must point at the file the token is really in. The config
    /// copy goes to the platform's config directory, which is `~/.config`
    /// only on Linux, so a hardcoded `~/.config/dora/.dora-token` sent macOS
    /// and Windows users to a file that does not exist.
    #[test]
    fn auth_failure_names_the_real_token_locations() {
        let (addr, _) = unauthorized_server();
        let err = connect_to_coordinator(addr)
            .err()
            .expect("401 must fail the connection");
        let msg = format!("{err:#}");
        assert!(msg.contains("DORA_AUTH_TOKEN"), "{msg}");
        assert!(
            msg.contains(".dora-token in the current directory"),
            "{msg}"
        );
        if let Some(config) = dora_message::auth::config_token_path() {
            assert!(msg.contains(&config.display().to_string()), "{msg}");
        }
        assert!(!msg.contains("~/.config/dora/.dora-token"), "{msg}");
    }

    /// The helper's whole contract: a prompt refusal, not a reset or a
    /// timeout. The callers' assertions can pass on a timeout too, which is
    /// how a macOS-only timeout stayed hidden in all but one of them (#4026).
    #[test]
    fn refused_port_refuses_promptly() {
        let (_port, addr) = super::refused_port();
        let start = Instant::now();
        let err = std::net::TcpStream::connect_timeout(&addr, Duration::from_secs(10))
            .expect_err("nothing listens on the port");
        assert_eq!(err.kind(), std::io::ErrorKind::ConnectionRefused, "{err}");
        assert!(start.elapsed() < Duration::from_secs(10));
    }

    #[test]
    fn refused_connection_is_not_a_rejection() {
        let (_port, addr) = super::refused_port();
        let err = connect_to_coordinator(addr)
            .err()
            .expect("closed port must fail the connection");
        assert!(!coordinator_rejected(&err), "{err:#}");
    }

    #[test]
    fn handshake_rejection_is_a_rejection() {
        // A coordinator from another release accepts the WS upgrade but
        // answers the `Hello` with an error.
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async move {
                use futures::{SinkExt, StreamExt};
                use tokio_tungstenite::tungstenite::Message;
                listener.set_nonblocking(true).unwrap();
                let listener = tokio::net::TcpListener::from_std(listener).unwrap();
                let (stream, _) = listener.accept().await.unwrap();
                let mut ws = tokio_tungstenite::accept_async(stream).await.unwrap();
                while let Some(Ok(msg)) = ws.next().await {
                    if let Message::Text(text) = msg {
                        let req: dora_message::ws_protocol::WsRequest =
                            serde_json::from_str(&text).unwrap();
                        let reply = serde_json::json!({
                            "id": req.id,
                            "error": "incompatible CLI version 0.0.1",
                        });
                        ws.send(Message::Text(reply.to_string().into()))
                            .await
                            .unwrap();
                    }
                }
            });
        });

        let err = connect_to_coordinator(addr)
            .err()
            .expect("a rejected Hello must fail the connection");
        assert!(coordinator_rejected(&err), "{err:#}");
        assert!(
            format!("{err:#}").contains("coordinator rejected CLI"),
            "{err:#}"
        );
    }

    #[test]
    fn retry_gives_up_at_once_on_a_rejection() {
        let (addr, seen) = unauthorized_server();
        let start = Instant::now();
        let err = connect_with_retry(addr, Duration::from_secs(5))
            .err()
            .expect("401 must fail the connection");
        assert!(coordinator_rejected(&err), "{err:#}");
        // Before the fix this retried every 50 ms for the whole 5 s.
        assert_eq!(seen.load(std::sync::atomic::Ordering::SeqCst), 1);
        assert!(start.elapsed() < Duration::from_secs(2));
    }

    #[test]
    fn legacy_coordinator_without_node_config_capability_rejects_config_requests() {
        use crate::common::send_control_request;
        use dora_message::SessionId;
        use dora_message::cli_to_coordinator::ControlRequest;
        use dora_message::descriptor::{Descriptor, Node, NodeUserConfig};

        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async move {
                use futures::{SinkExt, StreamExt};
                use tokio_tungstenite::tungstenite::Message;
                listener.set_nonblocking(true).unwrap();
                let listener = tokio::net::TcpListener::from_std(listener).unwrap();
                let (stream, _) = listener.accept().await.unwrap();
                let mut ws = tokio_tungstenite::accept_async(stream).await.unwrap();
                while let Some(Ok(msg)) = ws.next().await {
                    if let Message::Text(text) = msg {
                        let req: dora_message::ws_protocol::WsRequest =
                            serde_json::from_str(&text).unwrap();
                        // Legacy 1.2 coordinator: HelloOk without `supports_node_config`.
                        let reply = if req.params.get("Hello").is_some() {
                            serde_json::json!({
                                "id": req.id,
                                "result": { "HelloOk": { "dora_version": "1.2.0" } }
                            })
                        } else {
                            serde_json::json!({
                                "id": req.id,
                                "result": { "DaemonConnected": true }
                            })
                        };
                        ws.send(Message::Text(reply.to_string().into()))
                            .await
                            .unwrap();
                    }
                }
            });
        });

        let session = connect_to_coordinator(addr).expect("legacy HelloOk should connect");
        assert!(!session.supports_node_config());

        // Plain requests without `config:` still work against an older coordinator.
        send_control_request(&session, &ControlRequest::DaemonConnected)
            .expect("non-config request should succeed against legacy coordinator");

        // Any request carrying `node.config` must fail fast instead of silently dropping it.
        let mut node = Node::new("worker".parse().unwrap());
        node.path = Some("./worker".into());
        node.config = Some(NodeUserConfig::from_yaml_text("rate_hz: 10").unwrap());
        let start_req = ControlRequest::Start {
            build_id: None,
            session_id: SessionId::generate(),
            dataflow: Descriptor::new(vec![node]),
            name: None,
            local_working_dir: None,
            uv: false,
            write_events_to: None,
        };
        let err = send_control_request(&session, &start_req)
            .expect_err("config-bearing request must fail on legacy coordinator");
        assert!(
            format!("{err:#}").contains("does not support per-node `config:` delivery"),
            "{err:#}"
        );
    }
}

#[cfg(test)]
mod request_size_tests {
    use super::{
        MAX_CONTROL_MESSAGE_BYTES, WsRequest, connect_to_coordinator, oversized_request_hint,
        send_control_request,
    };
    use crate::ws_client::WsSession;
    use dora_message::{
        SessionId,
        cli_to_coordinator::ControlRequest,
        descriptor::{Descriptor, Node, NodeUserConfig},
    };
    use tokio_tungstenite::tungstenite::{Message, protocol::WebSocketConfig};
    use uuid::Uuid;

    /// A `Start` whose nodes are each within the per-node `config:` limit.
    fn start(nodes: usize) -> ControlRequest {
        let blob = "x".repeat(60 * 1024);
        let nodes = (0..nodes).map(|index| {
            let mut node = Node::new(format!("node_{index}").parse().unwrap());
            node.config = Some(NodeUserConfig::from_yaml_text(&format!("blob: {blob}")).unwrap());
            node
        });
        ControlRequest::Start {
            build_id: None,
            session_id: SessionId::generate(),
            dataflow: Descriptor::new(nodes.collect()),
            name: None,
            local_working_dir: None,
            uv: false,
            write_events_to: None,
        }
    }

    /// Connect to a coordinator that accepts messages up to `max_message_size`.
    fn connect(max_message_size: usize) -> WsSession {
        use futures::{SinkExt, StreamExt};

        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let addr = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async move {
                let listener = tokio::net::TcpListener::from_std(listener).unwrap();
                let (stream, _) = listener.accept().await.unwrap();
                let config = WebSocketConfig::default().max_message_size(Some(max_message_size));
                let mut ws = tokio_tungstenite::accept_async_with_config(stream, Some(config))
                    .await
                    .unwrap();
                while let Some(Ok(Message::Text(text))) = ws.next().await {
                    let req: WsRequest = serde_json::from_str(&text).unwrap();
                    let result = if req.params.get("Hello").is_some() {
                        serde_json::json!({
                            "HelloOk": { "dora_version": "1.2.0", "supports_node_config": true }
                        })
                    } else {
                        serde_json::json!({ "DaemonConnected": true })
                    };
                    let reply = serde_json::json!({ "id": req.id, "result": result });
                    ws.send(Message::Text(reply.to_string().into()))
                        .await
                        .unwrap();
                }
            });
        });
        connect_to_coordinator(addr).unwrap()
    }

    #[test]
    fn a_rejected_oversized_request_is_explained() {
        let session = connect(MAX_CONTROL_MESSAGE_BYTES);
        send_control_request(&session, &start(10)).unwrap();

        let err = send_control_request(&session, &start(20)).unwrap_err();
        let err = format!("{err:#}");
        assert!(
            err.contains(&MAX_CONTROL_MESSAGE_BYTES.to_string()) && err.contains("`node_"),
            "{err}"
        );
    }

    #[test]
    fn a_coordinator_with_a_higher_limit_gets_the_request() {
        let session = connect(4 * MAX_CONTROL_MESSAGE_BYTES);
        send_control_request(&session, &start(20)).unwrap();
    }

    #[test]
    fn the_limit_applies_to_the_whole_websocket_message() {
        let message_len = |params: &str| {
            let message = WsRequest {
                id: Uuid::new_v4(),
                method: "control".into(),
                params: serde_json::from_str(params).unwrap(),
            };
            serde_json::to_string(&message).unwrap().len()
        };
        let fill = MAX_CONTROL_MESSAGE_BYTES - message_len("\"\"");
        let largest = format!("\"{}\"", "x".repeat(fill));
        assert_eq!(message_len(&largest), MAX_CONTROL_MESSAGE_BYTES);

        let request = start(0);
        assert_eq!(oversized_request_hint(&request, largest.as_bytes()), None);
        let too_large = format!("\"{}\"", "x".repeat(fill + 1));
        assert!(oversized_request_hint(&request, too_large.as_bytes()).is_some());
    }
}
