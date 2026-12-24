//! Deliberate error stub: there is no global install step (spec §9).

use crate::command::Executable;

/// Not a real command — hub packages are resolved per-dataflow
#[derive(Debug, clap::Args)]
pub struct Install {
    /// Ignored; present so the error message appears for any invocation
    #[clap(value_name = "ARGS", allow_hyphen_values = true, num_args = 0..)]
    _args: Vec<String>,
}

impl Executable for Install {
    fn execute(self) -> eyre::Result<()> {
        eyre::bail!(
            "`dora hub install` does not exist — hub packages are resolved \
             per-dataflow, cargo-style, not installed into a global store.\n\n  \
             hint: reference the package in your dataflow YAML:\n\n    \
             - id: my-node\n      hub: <name>@<version-req>\n\n  \
             then `dora build dataflow.yml` fetches and builds it.\n  \
             To mirror the pinned sources of a locked dataflow, run `dora hub fetch dataflow.yml`\n  \
             (`dora build` does not reuse the mirror yet)."
        )
    }
}

#[cfg(test)]
mod tests {
    use super::Install;
    use crate::command::Executable;
    use clap::CommandFactory;

    #[test]
    fn hint_points_at_the_existing_fetch_command() {
        let error = Install { _args: Vec::new() }
            .execute()
            .unwrap_err()
            .to_string();
        assert!(error.contains("`dora hub fetch "), "{error}");
        assert!(!error.contains("planned"), "{error}");
        let cli = crate::Args::command();
        let hub = cli.find_subcommand("hub").expect("dora hub");
        assert!(hub.find_subcommand("fetch").is_some());
    }
}
