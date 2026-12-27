use std::{
    path::PathBuf,
    time::{Duration, Instant},
};

use clap::Args;

use crate::{
    command::{Executable, default_tracing, up::dora_executable_path},
    common::connect_to_coordinator,
};

use super::config::ClusterConfig;
use super::{query_connected_daemons, run_ssh, scp_target, ssh_failure, ssh_target};

/// Rolling upgrade: SCP the local dora binary to each machine and restart daemons.
///
/// For each machine sequentially:
///   1. SCP the local dora binary to a staging file in the SSH user's home
///   2. `sudo install` it as `/usr/local/bin/dora`, but only if it runs there
///   3. Restart the systemd service
///   4. Wait for the daemon to reconnect
///
/// Examples:
///
///   dora cluster upgrade cluster.yml
#[derive(Debug, Args)]
#[clap(verbatim_doc_comment)]
pub struct Upgrade {
    /// Path to the cluster configuration file
    #[clap(value_name = "PATH", value_hint = clap::ValueHint::FilePath)]
    config: PathBuf,
}

impl Executable for Upgrade {
    fn execute(self) -> eyre::Result<()> {
        default_tracing()?;
        if let Some(refusal) = upgrade_refusal(cfg!(feature = "python")) {
            eyre::bail!(refusal);
        }
        let config = ClusterConfig::load(&self.config)?;
        let local_binary = dora_executable_path()?;
        let coordinator_addr =
            std::net::SocketAddr::from((config.coordinator.addr, config.coordinator.port));
        let session = connect_to_coordinator(coordinator_addr)?;

        let mut failures = Vec::new();

        for machine in &config.machines {
            let target = ssh_target(machine);
            let service_name = format!("dora-daemon-{}", machine.id);

            println!("Upgrading {} ({target})...", machine.id);

            // 1. SCP the binary to a staging file. Copying straight onto
            // `/usr/local/bin/dora` fails: the directory is root-owned for the
            // non-root user `cluster install` assumes, and the running daemon
            // holds the file open, so writing it fails with ETXTBSY.
            let staged = staging_path(&machine.id);
            let local_binary_str = local_binary
                .to_str()
                .ok_or_else(|| eyre::eyre!("local binary path is not valid UTF-8"))?;
            let mut scp = std::process::Command::new("scp");
            scp.args(["-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]);
            if let Some(p) = machine.port {
                // scp uses `-P` (capital) for the port; `-p` means "preserve mtimes"
                scp.args(["-P", &p.to_string()]);
            }
            scp.args([local_binary_str, &scp_target(machine, &staged)]);
            let scp_status = scp.status();

            match scp_status {
                Ok(s) if s.success() => {}
                Ok(s) => {
                    let msg = format!("scp failed with {s}");
                    eprintln!("  FAILED: {msg}");
                    failures.push((machine.id.clone(), msg));
                    continue;
                }
                Err(e) => {
                    let msg = format!("scp error: {e}");
                    eprintln!("  FAILED: {msg}");
                    failures.push((machine.id.clone(), msg));
                    continue;
                }
            }

            // 2. Install the staged binary, then clean up whether or not that
            // worked, so a failing `sudo` does not leave a binary-sized file
            // behind on every retry.
            let installed = run_ssh(&target, machine.port, &install_command(&staged));
            let _ = run_ssh(&target, machine.port, &cleanup_command(&staged));
            let built_for = env!("TARGET");
            if let Some(msg) = ssh_failure(
                &format!("kept the old dora, because installing the {built_for} build"),
                installed,
            ) {
                eprintln!("  FAILED: {msg}");
                failures.push((machine.id.clone(), msg));
                continue;
            }

            // 3. Restart the systemd service
            let restart_cmd = format!("sudo systemctl restart {service_name}");
            if let Some(msg) = ssh_failure(
                "binary installed, but restarting the service",
                run_ssh(&target, machine.port, &restart_cmd),
            ) {
                eprintln!("  FAILED: {msg}");
                failures.push((machine.id.clone(), msg));
                continue;
            }

            // 4. Wait for daemon to reconnect (30s timeout)
            let deadline = Instant::now() + Duration::from_secs(30);
            let mut reconnected = false;
            while Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(500));
                if let Ok(connected) = query_connected_daemons(&session)
                    && connected
                        .iter()
                        .any(|d| d.daemon_id.matches_machine_id(&machine.id))
                {
                    reconnected = true;
                    break;
                }
            }

            if reconnected {
                println!("  OK: {} upgraded and reconnected", machine.id);
            } else {
                let msg = "daemon did not reconnect within 30s".to_string();
                eprintln!("  WARNING: {msg}");
                failures.push((machine.id.clone(), msg));
            }
        }

        if failures.is_empty() {
            println!("All {} machine(s) upgraded", config.machines.len());
            Ok(())
        } else {
            println!(
                "Upgraded {}/{} machine(s)",
                config.machines.len() - failures.len(),
                config.machines.len()
            );
            for (id, reason) in &failures {
                eprintln!("  {id}: {reason}");
            }
            eyre::bail!(
                "upgrade failed on {}/{} machine(s)",
                failures.len(),
                config.machines.len()
            )
        }
    }
}

/// Why `dora cluster upgrade` must not copy the running CLI, if it must not.
///
/// `wheel` is whether this CLI was built with the `python` feature, which
/// marks the build shipped in the `dora-rs-cli` wheel. There `dora` is a small
/// script that needs the Python environment it was installed into.
fn upgrade_refusal(wheel: bool) -> Option<&'static str> {
    wheel.then_some(
        "this dora CLI was installed from the `dora-rs-cli` Python package, so it can't be \
         copied to other machines; run `dora cluster upgrade` with a standalone dora CLI \
         instead, for example from `cargo install dora-cli --locked`",
    )
}

/// Staging file for the uploaded binary, relative to the SSH user's home.
///
/// `machine_id` is shell-safe (`ClusterConfig::validate`), so the path can be
/// interpolated into the remote command unquoted.
fn staging_path(machine_id: &str) -> String {
    format!(".dora-upgrade-{machine_id}")
}

/// Where the new binary is installed until it is known to run.
const NEW_BINARY: &str = "/usr/local/bin/.dora-upgrade";

/// Remote command that moves the staged binary into place, if it runs there.
///
/// A dora built for another CPU, or for a newer glibc than the machine has,
/// must not replace a working one. The final rename is atomic, so any failure
/// (including a full disk) leaves the old binary as it was. It also replaces
/// the executable of the running daemon instead of writing into it.
fn install_command(staged: &str) -> String {
    format!(
        "sudo install -m 755 {staged} {NEW_BINARY} && {NEW_BINARY} --version > /dev/null \
         && sudo mv -f {NEW_BINARY} /usr/local/bin/dora"
    )
}

/// Remote command that removes the temporary files of an upgrade.
fn cleanup_command(staged: &str) -> String {
    format!("rm -f {staged}; sudo rm -f {NEW_BINARY}")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Upgrades from an "old" dora to the script `new`. The remote commands run
    /// in a local shell, with temporary directories as the SSH user's home and
    /// as `/usr/local/bin`. Returns whether the installation succeeded, and the
    /// installed dora.
    #[cfg(unix)]
    fn upgrade_to(new: &str) -> (bool, String) {
        let (home, bin) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        let files = |dir: &tempfile::TempDir| std::fs::read_dir(dir).unwrap().count();
        let run = |cmd: String| {
            let cmd = cmd.replace("/usr/local/bin", bin.path().to_str().unwrap());
            let mut sh = std::process::Command::new("sh");
            sh.args(["-c", &cmd.replace("sudo ", "")]);
            sh.current_dir(&home).status().unwrap().success()
        };
        let staged = staging_path("robot-1");
        std::fs::write(home.path().join(&staged), new).unwrap();
        std::fs::write(bin.path().join("dora"), "old").unwrap();

        let installed = run(install_command(&staged));
        run(cleanup_command(&staged));
        assert_eq!((files(&home), files(&bin)), (0, 1), "files left behind");
        let dora = std::fs::read_to_string(bin.path().join("dora")).unwrap();
        (installed, dora)
    }

    #[cfg(unix)]
    #[test]
    fn upgrade_installs_the_staged_binary() {
        let new = "#!/bin/sh\n";
        assert_eq!(upgrade_to(new), (true, new.to_owned()));
    }

    /// The script is like the `dora` of a pip install, whose Python only exists
    /// on the computer it was installed on.
    #[cfg(unix)]
    #[test]
    fn upgrade_keeps_the_old_binary_if_the_new_one_does_not_run() {
        let new = "#!/missing/python3\n";
        assert_eq!(upgrade_to(new), (false, "old".to_owned()));
    }

    #[test]
    fn a_wheel_build_refuses_to_copy_itself() {
        let refusal = upgrade_refusal(true).expect("a wheel must not be copied");
        assert!(refusal.contains("`dora-rs-cli`"), "{refusal}");
        assert_eq!(upgrade_refusal(false), None);
    }
}
