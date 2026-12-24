//! Every visible argument of the `dora` command must say what it is for.
//!
//! clap prints an argument without a doc comment with an empty description,
//! which is easy to miss in review (`dora node add --from-yaml` shipped that
//! way).

use clap::{Command, CommandFactory};
use dora_cli::Args;

fn walk(command: &Command, path: &str, missing: &mut Vec<String>) {
    if command.is_hide_set() {
        return;
    }
    for arg in command.get_arguments() {
        if arg.is_hide_set() || arg.get_help().is_some() || arg.get_long_help().is_some() {
            continue;
        }
        missing.push(format!("{path} {}", arg.get_id()));
    }
    for sub in command.get_subcommands() {
        walk(sub, &format!("{path} {}", sub.get_name()), missing);
    }
}

#[test]
fn every_visible_argument_has_help() {
    let mut missing = Vec::new();
    walk(&Args::command(), "dora", &mut missing);
    assert!(
        missing.is_empty(),
        "arguments without help text: {missing:#?}"
    );
}
