use crate::log::NodeLogger;
use clonable_command::Command;
use dora_core::{
    build::managed_python_interpreter,
    descriptor::{
        DYNAMIC_SOURCE, SHELL_SOURCE, resolve_node_path, resolve_path_confined, source_is_url,
    },
    get_python_path,
};
use dora_download::download_file;
use dora_message::common::LogLevel;
use eyre::WrapErr;
use std::path::Path;

#[allow(clippy::too_many_arguments)]
pub(super) async fn path_spawn_command(
    working_dir: &Path,
    uv: bool,
    python_env_dir: Option<&Path>,
    confined: bool,
    logger: &mut NodeLogger<'_>,
    node: &dora_core::descriptor::CustomNode,
    permit_url: bool,
    allow_shell_nodes: bool,
) -> eyre::Result<Option<Command>> {
    let cmd = match node.path.as_str() {
        DYNAMIC_SOURCE => return Ok(None),
        SHELL_SOURCE => {
            let Some(enabled_by) = shell_nodes_enabled_by(allow_shell_nodes) else {
                eyre::bail!(
                    "Shell nodes are disabled by default (security risk). \
                     Pass --allow-shell-nodes or set DORA_ALLOW_SHELL_NODES=true to enable."
                );
            };
            logger
                .log(
                    LogLevel::Warn,
                    Some("spawner".into()),
                    format!(
                        "shell nodes enabled by {enabled_by}: \
                         shell node will execute arbitrary commands"
                    ),
                )
                .await;
            shell_command(&node.args.clone().unwrap_or_default())
        }
        source => {
            // a checksum only means anything for a URL download — reject a
            // `path_sha256` on a local/PATH source rather than silently ignoring it.
            if node.path_sha256.is_some() && !source_is_url(source) {
                eyre::bail!(
                    "node has `path_sha256` set but its path `{source}` is not a URL — \
                     a download checksum only applies to URL paths"
                );
            }
            let resolved_path = if let Some(expected_sha256) = node
                .path_sha256
                .as_deref()
                .filter(|_| source_is_url(source))
            {
                // `path_sha256` is also a descriptor field, so a hand-written
                // descriptor could set it to a traversal string. It is used as a
                // path segment below, and `download_file` creates the target dir
                // before verifying, so enforce the 64-hex-char shape at this
                // trust boundary first (a valid digest has no `/`, `.`, …).
                if expected_sha256.len() != 64
                    || !expected_sha256.bytes().all(|b| b.is_ascii_hexdigit())
                {
                    eyre::bail!("invalid `path_sha256` (must be 64 hex chars)");
                }
                // hub binary artifact (spec §8.2): a sha256-pinned URL download.
                // The checksum is the integrity guarantee, so this is allowed
                // regardless of confinement / `permit_url`. `download_file`
                // re-fetches and re-verifies on every spawn (§8.4).
                //
                // Download under the node's own working dir and return an
                // absolute path: the spawned child's cwd is set to `working_dir`,
                // so a relative download path (resolved against the daemon's cwd)
                // would exec the wrong file or fail to find it. Scope by the
                // sha256 (content-addressed) so two nodes whose artifacts share a
                // filename — and a `working_dir` that defaults to the shared
                // dataflow dir — don't overwrite each other.
                let target_dir = working_dir.join("build").join(expected_sha256);
                let downloaded = download_file(source, &target_dir, Some(expected_sha256))
                    .await
                    .wrap_err("failed to download hub binary artifact")?;
                downloaded.canonicalize().unwrap_or(downloaded)
            } else if confined {
                // hub-sourced node (spec §11): the entrypoint resolves only
                // within the node's own working dir or managed env — no env
                // expansion, no URL download, no ambient-$PATH fallback.
                // (The *interpreter* for a script-only `.py` entrypoint still
                // comes from `uv run` like any non-hub script node — hub
                // Python nodes are expected to ship a `build:` so they get a
                // managed env, spec §15 Q4.)
                resolve_path_confined(source, working_dir, python_env_dir)
                    .wrap_err_with(|| format!("failed to resolve hub entrypoint `{source}`"))?
            } else if source_is_url(source) {
                if !permit_url {
                    eyre::bail!("URL paths are not supported in this case");
                }
                // Download under the node's own working dir and return an
                // absolute path — mirroring the `path_sha256` branch above.
                // The spawned child's cwd is set to `working_dir`, so a
                // relative download path (resolved against the daemon's cwd)
                // would exec the wrong file or fail to find it. No content
                // address is available here, so nodes that share a
                // `working_dir` may still collide on filename in this shared
                // `build/` dir (a content-addressed layout would be a
                // follow-up).
                let target_dir = working_dir.join("build");
                let downloaded = download_file(source, &target_dir, None)
                    .await
                    .wrap_err("failed to download custom node")?;
                downloaded.canonicalize().unwrap_or(downloaded)
            } else {
                let source = shellexpand::env_with_context_no_errors(source, |var| {
                    // Only expand a controlled allowlist of safe variables
                    const ALLOWED_VARS: &[&str] = &[
                        "HOME",
                        "USER",
                        "DORA_WORKSPACE",
                        "CARGO_MANIFEST_DIR",
                        "PWD",
                    ];
                    if ALLOWED_VARS.contains(&var) {
                        std::env::var(var).ok()
                    } else {
                        tracing::warn!(
                            "skipping env expansion for '${var}' in node path \
                             (only HOME, USER, DORA_WORKSPACE, CARGO_MANIFEST_DIR, PWD are allowed)"
                        );
                        None
                    }
                });
                resolve_node_path(source.as_ref(), node.path_fallback.as_deref(), working_dir)
                    .wrap_err_with(|| format!("failed to resolve node source `{source}`"))?
            };

            // If extension is .py, use python to run the script
            let mut cmd = match resolved_path.extension().map(|ext| ext.to_str()) {
                Some(Some("py")) => {
                    let mut cmd = if uv {
                        if let Some(python_env_dir) =
                            python_env_dir.filter(|_| node.build.is_some())
                        {
                            // Reuse the interpreter from Dora's prepared env so
                            // custom Python nodes see the dependencies built there.
                            let python = managed_python_interpreter(python_env_dir);
                            if !python.is_file() {
                                eyre::bail!(
                                    "managed Python interpreter `{}` is missing",
                                    python.display()
                                );
                            }
                            logger
                                .log(
                                    LogLevel::Info,
                                    Some("spawner".into()),
                                    format!(
                                        "spawning managed Python {} -u {}",
                                        python.display(),
                                        resolved_path.display()
                                    ),
                                )
                                .await;
                            Command::new(python)
                        } else {
                            // Nodes without build-time Python setup still rely on
                            // the caller's active uv environment for imports.
                            let mut cmd = Command::new("uv");
                            cmd = cmd.arg("run");
                            cmd = cmd.arg("python");
                            logger
                                .log(
                                    LogLevel::Info,
                                    Some("spawner".into()),
                                    format!(
                                        "spawning: uv run python -u {}",
                                        resolved_path.display()
                                    ),
                                )
                                .await;
                            cmd
                        }
                    } else {
                        let python = get_python_path()
                            .wrap_err("Could not find python path when spawning custom node")?;
                        logger
                            .log(
                                LogLevel::Info,
                                Some("spawner".into()),
                                format!("spawning: {python:?} -u {}", resolved_path.display()),
                            )
                            .await;

                        Command::new(python)
                    };
                    // Force python to always flush stdout/stderr buffer
                    cmd = cmd.arg("-u");
                    cmd = cmd.arg(&resolved_path);
                    cmd
                }
                _ => {
                    if uv {
                        let mut cmd = Command::new("uv");
                        cmd = cmd.arg("run");
                        cmd = cmd.arg(&resolved_path);
                        cmd
                    } else {
                        Command::new(&resolved_path)
                    }
                }
            };

            if let Some(args) = &node.args {
                let parsed = split_node_args(args)
                    .ok_or_else(|| eyre::eyre!("invalid quoting in node args: {args}"))?;
                cmd = cmd.args(parsed);
            }
            cmd
        }
    };

    Ok(Some(cmd))
}

/// Split a non-shell node's `args:` string into argv.
///
/// Unix uses POSIX `shlex`: a backslash escapes the next character, so
/// `C:\data\out.bin` becomes `C:dataout.bin`. Windows follows the MSVC /
/// `CommandLineToArgvW` backslash rule so `\` stays a path separator (#4740)
/// and `\"` still writes a literal quote. Single and double quotes group
/// spaces on both platforms.
fn split_node_args(args: &str) -> Option<Vec<String>> {
    if cfg!(target_os = "windows") {
        split_windows_args(args)
    } else {
        shlex::split(args)
    }
}

/// Quote-aware split using the MSVC / `CommandLineToArgvW` backslash rule.
///
/// `\` is literal unless the run is immediately followed by `"`. `2n`
/// backslashes before `"` emit `n` backslashes and treat the quote as a
/// delimiter; `2n+1` emit `n` backslashes and a literal `"`. That keeps
/// `C:\data\out.bin` and `\\server\share\x` intact while `\"` still works.
///
/// Compiled on every target so the Windows-path regression tests run on Linux
/// CI as well. `#` is not treated as a comment: that is a POSIX shell rule,
/// not a Windows argv rule.
fn split_windows_args(input: &str) -> Option<Vec<String>> {
    let chars: Vec<char> = input.chars().collect();
    let mut args = Vec::new();
    let mut i = 0;

    while i < chars.len() {
        while i < chars.len() && chars[i].is_whitespace() {
            i += 1;
        }
        if i >= chars.len() {
            break;
        }

        let mut word = String::new();
        let mut in_double = false;
        let mut in_single = false;

        while i < chars.len() {
            let c = chars[i];
            if !in_double && !in_single && c.is_whitespace() {
                break;
            }

            if c == '\\' && !in_single {
                let start = i;
                while i < chars.len() && chars[i] == '\\' {
                    i += 1;
                }
                let count = i - start;
                if i < chars.len() && chars[i] == '"' {
                    // MSVC: backslashes are literal unless the run precedes `"`.
                    word.extend(std::iter::repeat_n('\\', count / 2));
                    if count % 2 == 1 {
                        word.push('"');
                    } else {
                        in_double = !in_double;
                    }
                    i += 1;
                } else {
                    word.extend(std::iter::repeat_n('\\', count));
                }
                continue;
            }

            if c == '"' && !in_single {
                in_double = !in_double;
                i += 1;
                continue;
            }
            if c == '\'' && !in_double {
                in_single = !in_single;
                i += 1;
                continue;
            }

            word.push(c);
            i += 1;
        }

        if in_double || in_single {
            return None;
        }
        args.push(word);
    }

    Some(args)
}

/// The command that runs the `args` of a `path: shell` node as a script.
fn shell_command(script: &str) -> Command {
    if cfg!(target_os = "windows") {
        // `to_std_command` passes the script to `cmd` verbatim; `/S` makes `cmd`
        // strip exactly the outer quotes added there.
        Command::new("cmd").args(["/S", "/C", script])
    } else {
        Command::new("sh").args(["-c", script])
    }
}

/// What allows shell nodes to run, for the audit warning: the
/// `--allow-shell-nodes` flag (passed through [`crate::EnvOptions`]) or
/// `DORA_ALLOW_SHELL_NODES=true`. `None` means shell nodes are disabled.
fn shell_nodes_enabled_by(allow_shell_nodes: bool) -> Option<&'static str> {
    if allow_shell_nodes {
        Some("--allow-shell-nodes")
    } else if std::env::var("DORA_ALLOW_SHELL_NODES").as_deref() == Ok("true") {
        Some("DORA_ALLOW_SHELL_NODES=true")
    } else {
        None
    }
}

/// The script of a Windows shell node, i.e. a `cmd /S /C <script>` command.
#[cfg(any(windows, test))]
fn windows_shell_script(command: &Command) -> Option<&std::ffi::OsStr> {
    let [s, c, script] = command.arguments.as_slice() else {
        return None;
    };
    (command.name == "cmd" && s == "/S" && c == "/C").then_some(script.as_os_str())
}

/// Convert `command` for spawning.
///
/// A Windows shell node's script is handed to `cmd` verbatim, inside one pair of
/// quotes: `cmd /S /C "<script>"`. `std` would instead escape each `"` in the
/// script as `\"`, which `cmd` does not understand (`echo "a b"` printed
/// `\"a b\"`). `/S` makes `cmd` strip exactly the outer pair, so a script that
/// itself starts with a quote works too.
pub(super) fn to_std_command(command: &Command) -> std::process::Command {
    #[cfg(windows)]
    if let Some(script) = windows_shell_script(command) {
        use std::os::windows::process::CommandExt as _;

        let mut without_script = command.clone();
        without_script.arguments.pop();
        let mut quoted = std::ffi::OsString::from("\"");
        quoted.push(script);
        quoted.push("\"");
        let mut std_command = without_script.to_std();
        std_command.raw_arg(quoted);
        return std_command;
    }
    command.to_std()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::OsStr;

    /// `--allow-shell-nodes` reaches the spawner as configuration, not as a
    /// `set_var`ed `DORA_ALLOW_SHELL_NODES` (unsound once other threads may
    /// read the environment), so the flag alone must enable shell nodes.
    #[tokio::test]
    async fn shell_nodes_run_when_allowed_by_config_without_the_env_var() {
        let logger = crate::log::Logger {
            destination: crate::log::LogDestination::Tracing,
            daemon_id: dora_message::common::DaemonId::new(None),
            clock: std::sync::Arc::new(dora_core::uhlc::HLC::default()),
        };
        let mut daemon_logger = logger.for_daemon(dora_message::common::DaemonId::new(None));
        let mut logger = daemon_logger
            .for_dataflow(uuid::Uuid::nil())
            .try_clone()
            .await
            .expect("clone dataflow logger")
            .for_node(dora_core::config::NodeId::from("shell".to_string()));
        let mut node = dora_core::descriptor::CustomNode::new(SHELL_SOURCE.to_string());
        node.args = Some("echo hi".into());
        let working_dir = std::env::temp_dir();

        let command = path_spawn_command(
            &working_dir,
            false,
            None,
            false,
            &mut logger,
            &node,
            true,
            true,
        )
        .await
        .expect("config flag allows shell nodes");
        assert!(command.is_some(), "a shell node must yield a command");

        // The env var is still honoured on its own, so only check the
        // default-deny half when the environment running the tests does not enable it.
        if shell_nodes_enabled_by(false).is_none() {
            let err = path_spawn_command(
                &working_dir,
                false,
                None,
                false,
                &mut logger,
                &node,
                true,
                false,
            )
            .await
            .expect_err("denied without flag or env var");
            let err = err.to_string();
            assert!(err.contains("DORA_ALLOW_SHELL_NODES=true"), "{err}");
            assert!(err.contains("--allow-shell-nodes"), "{err}");
        }
    }

    #[test]
    fn config_flag_is_reported_as_what_enabled_shell_nodes() {
        // #4433: the audit warning names what enabled shell nodes. The flag
        // wins even when the env var is also set.
        assert_eq!(shell_nodes_enabled_by(true), Some("--allow-shell-nodes"));
    }

    #[test]
    fn windows_shell_script_recognizes_only_the_shell_node_form() {
        let script = "echo \"a b\"";
        let shell = Command::new("cmd").args(["/S", "/C", script]);
        assert_eq!(windows_shell_script(&shell), Some(OsStr::new(script)));

        // Anything else is an ordinary command and keeps `std`'s quoting.
        for other in [
            Command::new("cmd").args(["/C", script]),
            Command::new("cmd").args(["/S", "/C", script, "extra"]),
            Command::new("cmd").args(["/S", "/K", script]),
            Command::new("sh").args(["/S", "/C", script]),
        ] {
            assert_eq!(windows_shell_script(&other), None, "{other:?}");
        }
    }

    #[cfg(windows)]
    #[test]
    fn shell_command_has_the_form_the_converter_recognizes() {
        let command = shell_command("echo hi");
        assert_eq!(
            windows_shell_script(&command),
            Some(OsStr::new("echo hi")),
            "`shell_command` and `windows_shell_script` must agree"
        );
    }

    /// Runs `script` as a shell node would and returns (success, stdout, stderr).
    fn run_shell_node(script: &str) -> (bool, String, String) {
        let output = to_std_command(&shell_command(script))
            .output()
            .expect("failed to run the shell");
        (
            output.status.success(),
            String::from_utf8_lossy(&output.stdout).replace("\r\n", "\n"),
            String::from_utf8_lossy(&output.stderr).into_owned(),
        )
    }

    #[test]
    fn shell_node_runs_a_plain_command() {
        let (ok, stdout, stderr) = run_shell_node("echo hello world");
        assert!(ok, "{stderr}");
        assert_eq!(stdout.trim(), "hello world");
    }

    /// `std` escapes a quote inside an argument as `\"`, which `cmd` does not
    /// understand: it echoed `\"hello world\"` here.
    #[cfg(windows)]
    #[test]
    fn windows_shell_node_keeps_quotes_in_the_script() {
        let (ok, stdout, stderr) = run_shell_node(r#"echo "hello world""#);
        assert!(ok, "{stderr}");
        assert_eq!(stdout.trim(), r#""hello world""#);
    }

    #[cfg(windows)]
    #[test]
    fn windows_shell_node_chains_quoted_commands() {
        let (ok, stdout, stderr) = run_shell_node(r#"echo "a" && echo "b c""#);
        assert!(ok, "{stderr}");
        assert_eq!(
            stdout.lines().map(str::trim).collect::<Vec<_>>(),
            [r#""a""#, r#""b c""#]
        );
    }

    /// A script that starts with a quote (a quoted program path) triggers
    /// `cmd`'s quote-stripping rule unless `/S` is given.
    #[cfg(windows)]
    #[test]
    fn windows_shell_node_may_start_with_a_quoted_program() {
        let (ok, stdout, stderr) = run_shell_node(r#""%ComSpec%" /c echo "a b""#);
        assert!(ok, "{stderr}");
        assert_eq!(stdout.trim(), r#""a b""#);
    }

    #[cfg(unix)]
    #[test]
    fn unix_shell_node_keeps_quotes_in_the_script() {
        let (ok, stdout, stderr) = run_shell_node(r#"echo "a b" && echo 'c d'"#);
        assert!(ok, "{stderr}");
        assert_eq!(stdout, "a b\nc d\n");
    }

    #[test]
    fn shlex_splits_quoted_args() {
        let input = "--foo 'hello world' --bar";
        let result = split_node_args(input).unwrap();
        assert_eq!(result, vec!["--foo", "hello world", "--bar"]);
    }

    #[test]
    fn shlex_rejects_unmatched_quote() {
        let input = "--foo 'unclosed";
        assert!(split_node_args(input).is_none());
    }

    #[test]
    fn windows_args_keep_unquoted_backslashes() {
        assert_eq!(
            split_windows_args(r"writer.py C:\data\out.bin").unwrap(),
            vec!["writer.py", r"C:\data\out.bin"]
        );
        assert_eq!(
            split_windows_args(r"copy \\server\share\file.txt").unwrap(),
            vec!["copy", r"\\server\share\file.txt"]
        );
    }

    #[test]
    fn windows_args_keep_quoted_paths_and_spaces() {
        assert_eq!(
            split_windows_args(r#"--foo "hello world" --bar"#).unwrap(),
            vec!["--foo", "hello world", "--bar"]
        );
        assert_eq!(
            split_windows_args(r#"writer.py "C:\data\out.bin""#).unwrap(),
            vec!["writer.py", r"C:\data\out.bin"]
        );
        assert_eq!(
            split_windows_args(r"writer.py 'C:\data\out.bin'").unwrap(),
            vec!["writer.py", r"C:\data\out.bin"]
        );
    }

    #[test]
    fn windows_args_reject_unmatched_quote() {
        assert!(split_windows_args("--foo 'unclosed").is_none());
        assert!(split_windows_args("--foo \"unclosed").is_none());
        // Trailing `\"` is a literal quote, so the opening quote never closes.
        assert!(split_windows_args(r#""C:\dir\""#).is_none());
    }

    #[test]
    fn windows_args_keep_escaped_quotes_and_msvc_backslash_runs() {
        // shlex and MSVC both turn `\"` into a literal quote. Keeping every
        // backslash, as the first Windows splitter did, produced `{\a\: 1}`.
        assert_eq!(
            split_windows_args(r#"--json "{\"a\": 1}""#).unwrap(),
            vec!["--json", r#"{"a": 1}"#]
        );
        // 2n backslashes before `"` emit n backslashes and a delimiter.
        assert_eq!(
            split_windows_args(r#"foo\\"bar baz""#).unwrap(),
            vec![r"foo\bar baz"]
        );
        // Backslash-space is not an escape on Windows.
        assert_eq!(
            split_windows_args(r"--msg say\ hi").unwrap(),
            vec!["--msg", r"say\", "hi"]
        );
    }

    #[cfg(windows)]
    #[test]
    fn windows_node_args_do_not_posix_unescape_paths() {
        assert_eq!(
            split_node_args(r"writer.py C:\data\out.bin").unwrap(),
            vec!["writer.py", r"C:\data\out.bin"]
        );
    }

    #[cfg(unix)]
    #[test]
    fn unix_node_args_keep_posix_backslash_escapes() {
        assert_eq!(
            split_node_args(r"writer.py C:\data\out.bin").unwrap(),
            vec!["writer.py", "C:dataout.bin"]
        );
    }
}
