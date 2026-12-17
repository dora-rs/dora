use std::ffi::OsStr;

use clap::CommandFactory;
use clap_complete::Shell;
use sysinfo::{ProcessRefreshKind, ProcessesToUpdate};

use crate::command::Executable;

#[derive(Debug, clap::Args)]
#[command(after_help = r#"
USAGE:
  eval $(dora completion)              # Auto-detect shell
  eval $(dora completion <SHELL>)      # Specify shell explicitly

PERSIST COMPLETION:

  Bash:
    echo 'eval "$(dora completion bash)"' >> ~/.bashrc
    # Then restart shell

  Zsh:
    echo 'eval "$(dora completion zsh)"' >> ~/.zshrc
    # Then restart shell

    # If you get 'command not found: compdef', add this before the eval line:
    autoload -Uz compinit
    compinit

  Fish:
    # Add to ~/.config/fish/config.fish
    if status is-interactive
        eval "$(dora completion fish)"
    end
    # Then restart shell

  PowerShell:
    # Add to $PROFILE
    dora completion powershell | Out-String | Invoke-Expression

"#)]
pub struct Completion {
    /// The shell to generate the script for
    #[arg(value_enum)]
    shell: Option<Shell>,
}
impl Executable for Completion {
    fn execute(self) -> eyre::Result<()> {
        let shell = if let Some(sh) = self.shell {
            sh
        } else {
            get_shell().map_err(|e| {
                eyre::eyre!(
                    "Please specify the shell via parameter. Unable to get the current shell. ({})",
                    e
                )
            })?
        };
        clap_complete::generate(
            shell,
            &mut crate::Args::command(),
            "dora",
            &mut std::io::stdout(),
        );
        Ok(())
    }
}

fn get_shell() -> eyre::Result<Shell> {
    let pid =
        sysinfo::get_current_pid().map_err(|_| eyre::eyre!("Unable to get the current PID"))?;
    // Load only the two processes needed, not every process on the machine:
    // this runs from shell startup files.
    let mut system = sysinfo::System::new();
    refresh_process(&mut system, pid);
    let parent_pid = system
        .process(pid)
        .ok_or(eyre::eyre!("Unable to get the current process"))?
        .parent()
        .ok_or(eyre::eyre!("Unable to get the parent process PID"))?;
    refresh_process(&mut system, parent_pid);
    let parent_process = system
        .process(parent_pid)
        .ok_or(eyre::eyre!("Unable to get the parent process"))?;
    let name = parent_process.name();
    shell_from_process_name(name)
        .ok_or_else(|| eyre::eyre!("unsupported shell `{}`", name.to_string_lossy()))
}

fn refresh_process(system: &mut sysinfo::System, pid: sysinfo::Pid) {
    // `nothing()` still loads the process's name and parent.
    system.refresh_processes_specifics(
        ProcessesToUpdate::Some(&[pid]),
        false,
        ProcessRefreshKind::nothing(),
    );
}

/// Case-insensitive [`Shell::from_shell_path`], so `pwsh` and `PowerShell.exe` resolve.
fn shell_from_process_name(name: &OsStr) -> Option<Shell> {
    Shell::from_shell_path(name.to_str()?.to_ascii_lowercase())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shell_from_process_name_detects_known_shells() {
        for (name, shell) in [
            ("bash", Shell::Bash),
            ("zsh", Shell::Zsh),
            ("fish", Shell::Fish),
            ("elvish", Shell::Elvish),
            ("pwsh", Shell::PowerShell),
            ("pwsh.exe", Shell::PowerShell),
            ("powershell.exe", Shell::PowerShell),
            ("PowerShell.exe", Shell::PowerShell),
            ("bash.exe", Shell::Bash),
        ] {
            assert_eq!(
                shell_from_process_name(OsStr::new(name)),
                Some(shell),
                "{name}"
            );
        }
    }

    #[test]
    fn shell_from_process_name_rejects_unknown_processes() {
        for name in ["", "cmd.exe", "sh", "python3", "explorer.exe"] {
            assert_eq!(shell_from_process_name(OsStr::new(name)), None, "{name}");
        }
    }
}
