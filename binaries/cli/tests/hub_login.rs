//! `dora hub login` is a token-paste flow (like `cargo login`), not a
//! username/password sign-in: the token is created on the Hub website and the
//! CLI only stores it. These tests cover the non-interactive half — the
//! positional argument and piped stdin — plus the surface that would tell a
//! user the old flow is back.

use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

/// Placeholder registry: there is no built-in default, so every login names one.
const TEST_REGISTRY: &str = "https://hub.example.com";

fn login(token_file: &Path) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_dora"));
    command
        .args(["hub", "login"])
        .env("DORA_HUB_TOKEN_FILE", token_file)
        .env("DORA_HUB_REGISTRY_URL", TEST_REGISTRY)
        .env_remove("DORA_HUB_TOKEN");
    command
}

/// Point the platform config dir into `root` (`XDG_CONFIG_HOME` on Linux,
/// `$HOME/Library/Application Support` on macOS) so a test never writes the
/// user's real token files.
fn isolate_config(command: &mut Command, root: &Path) {
    command
        .env("HOME", root.join("home"))
        .env("XDG_CONFIG_HOME", root.join("config"));
}

/// Every `hub-token-*` file written below `root`.
fn keyed_token_files(root: &Path) -> Vec<PathBuf> {
    let mut found = Vec::new();
    let mut pending = vec![root.to_path_buf()];
    while let Some(dir) = pending.pop() {
        let Ok(entries) = fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries {
            let path = entry.unwrap().path();
            if path.is_dir() {
                pending.push(path);
            } else if path
                .file_name()
                .is_some_and(|name| name.to_string_lossy().starts_with("hub-token-"))
            {
                found.push(path);
            }
        }
    }
    found
}

fn temp_token_file(dir: &tempfile::TempDir) -> PathBuf {
    dir.path().join("hub-token")
}

#[test]
fn saves_a_token_piped_on_stdin() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let mut child = login(&token_file)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    stdin.write_all(b"dora_secret_token\n").unwrap();
    drop(stdin);

    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "login failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains(
            "please paste the token found on https://hub.example.com/account/tokens below"
        ),
        "prompt missing from stdout: {stdout}"
    );
    assert!(
        stdout.contains(&format!("token saved to {}", token_file.display())),
        "saved path missing from stdout: {stdout}"
    );
    assert_eq!(
        fs::read_to_string(&token_file).unwrap(),
        "dora_secret_token\n"
    );

    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = fs::metadata(&token_file).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600, "the token file must be private");
    }
}

#[test]
fn accepts_the_token_as_an_argument() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let output = login(&token_file)
        .arg("dora_argument_token")
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "login failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        !stdout.contains("please paste"),
        "an argument should skip the prompt: {stdout}"
    );
    assert_eq!(
        fs::read_to_string(&token_file).unwrap(),
        "dora_argument_token\n"
    );
}

#[test]
fn prompts_for_the_configured_registry() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let mut child = login(&token_file)
        .env("DORA_HUB_REGISTRY_URL", "http://127.0.0.1:8080")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    stdin.write_all(b"mirror_token\n").unwrap();
    drop(stdin);

    let output = child.wait_with_output().unwrap();
    assert!(output.status.success());
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout
            .contains("please paste the token found on http://127.0.0.1:8080/account/tokens below"),
        "prompt should follow DORA_HUB_REGISTRY_URL: {stdout}"
    );
    assert_eq!(fs::read_to_string(&token_file).unwrap(), "mirror_token\n");
}

#[test]
fn rejects_an_empty_token() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let output = login(&token_file).arg("   ").output().unwrap();
    assert!(!output.status.success(), "an empty token must be rejected");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("token must not be empty"),
        "unexpected error: {stderr}"
    );
    assert!(!token_file.exists(), "a rejected token must not be saved");
}

#[test]
fn fails_without_a_configured_registry() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let output = login(&token_file)
        .env_remove("DORA_HUB_REGISTRY_URL")
        .arg("some-token")
        .output()
        .unwrap();
    assert!(
        !output.status.success(),
        "login must fail when no registry is configured"
    );
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("no Hub registry is configured"),
        "unexpected error: {stderr}"
    );
    assert!(
        !token_file.exists(),
        "nothing may be saved without a registry"
    );
}

#[test]
fn blank_registry_env_counts_as_unset() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let output = login(&token_file)
        .env("DORA_HUB_REGISTRY_URL", "  ")
        .arg("some-token")
        .output()
        .unwrap();
    assert!(
        !output.status.success(),
        "a blank registry URL is no registry"
    );
    assert!(!token_file.exists());
}

#[test]
fn token_file_override_only_applies_to_the_env_registry() {
    let dir = tempfile::tempdir().unwrap();
    let token_file = temp_token_file(&dir);
    let mut command = login(&token_file);
    isolate_config(&mut command, dir.path());
    let output = command
        .args(["--registry", "https://other.example.com", "other-token"])
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "login failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        !token_file.exists(),
        "DORA_HUB_TOKEN_FILE belongs to DORA_HUB_REGISTRY_URL, not to --registry"
    );
    let keyed = keyed_token_files(dir.path());
    assert_eq!(keyed.len(), 1, "unexpected token files: {keyed:?}");
    assert_eq!(fs::read_to_string(&keyed[0]).unwrap(), "other-token\n");
}

#[test]
fn help_describes_the_token_paste_flow_only() {
    let output = Command::new(env!("CARGO_BIN_EXE_dora"))
        .args(["hub", "login", "--help"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let help = String::from_utf8_lossy(&output.stdout);
    assert!(help.contains("TOKEN"), "TOKEN argument missing: {help}");
    assert!(
        help.contains("account/tokens"),
        "the token page should be discoverable from help: {help}"
    );
    for stale in ["--email", "--password", "--token-name", "--scopes"] {
        assert!(
            !help.contains(stale),
            "`{stale}` is part of the removed sign-in flow: {help}"
        );
    }
}

#[test]
fn saves_a_registry_keyed_token_for_a_mirror() {
    let dir = tempfile::tempdir().unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_dora"));
    isolate_config(&mut command, dir.path());
    let output = command
        .args(["hub", "login", "mirror-token"])
        .env("DORA_HUB_REGISTRY_URL", "http://127.0.0.1:8080")
        .env_remove("DORA_HUB_TOKEN_FILE")
        .env_remove("DORA_HUB_TOKEN")
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "login failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let keyed = keyed_token_files(dir.path());
    assert_eq!(keyed.len(), 1, "unexpected token files: {keyed:?}");
    assert_eq!(fs::read_to_string(&keyed[0]).unwrap(), "mirror-token\n");
}

#[cfg(unix)]
#[test]
fn refuses_to_write_a_token_through_a_symlink() {
    use std::os::unix::fs::symlink;

    let dir = tempfile::tempdir().unwrap();
    let target = dir.path().join("target");
    let link = dir.path().join("hub-token");
    fs::write(&target, "unchanged\n").unwrap();
    symlink(&target, &link).unwrap();

    let output = login(&link).arg("attacker-token").output().unwrap();
    assert!(!output.status.success(), "a symlinked token path must fail");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("symlink"), "unexpected error: {stderr}");
    assert_eq!(fs::read_to_string(&target).unwrap(), "unchanged\n");
}

#[test]
fn help_does_not_reveal_the_token_environment_value() {
    for subcommand in ["publish", "yank"] {
        let output = Command::new(env!("CARGO_BIN_EXE_dora"))
            .args(["hub", subcommand, "--help"])
            .env("DORA_HUB_TOKEN", "dora_SECRET_should_not_appear")
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "`hub {subcommand} --help` failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        let help = String::from_utf8_lossy(&output.stdout);
        assert!(
            !help.contains("dora_SECRET_should_not_appear"),
            "`hub {subcommand} --help` leaked the token: {help}"
        );
    }
}
