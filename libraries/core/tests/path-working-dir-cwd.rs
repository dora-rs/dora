//! A node's `path` is resolved against the dataflow's directory, so the result
//! must not depend on the directory dora was started from (#4726). Its own test
//! binary, because it changes the current directory.

use dora_core::descriptor::resolve_path;
use std::{env::consts::EXE_SUFFIX, fs, path::Path, process::Command};

fn executable(path: &Path) {
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(path, "").unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
    }
}

/// One test, so the two current-directory changes cannot race.
#[test]
fn a_relative_node_path_is_looked_up_in_the_dataflow_dir_only() {
    let dataflow = tempfile::tempdir().unwrap();
    let elsewhere = tempfile::tempdir().unwrap();

    // A relative path missing under the dataflow directory is not taken from
    // the current directory, where another project has a file of that name.
    executable(
        &elsewhere
            .path()
            .join("build")
            .join(format!("my-node{EXE_SUFFIX}")),
    );
    std::env::set_current_dir(elsewhere.path()).unwrap();
    let result = resolve_path("build/my-node", dataflow.path(), true);
    assert!(
        result.is_err(),
        "found outside the dataflow dir: {result:?}"
    );

    // A node pinned to a machine runs in a directory the daemon makes, not the
    // dataflow's, so its relative path keeps the old lookup from the current
    // directory (e.g. `../../target/debug/...` in examples/multiple-daemons).
    let work_dir = tempfile::tempdir().unwrap();
    let resolved = resolve_path("build/my-node", work_dir.path(), false).unwrap();
    assert_eq!(
        resolved.canonicalize().unwrap(),
        elsewhere
            .path()
            .join("build")
            .join(format!("my-node{EXE_SUFFIX}"))
            .canonicalize()
            .unwrap()
    );

    // A command installed in the dataflow directory's own uv environment is
    // found whatever the current directory is. Needs `uv` and a local Python
    // (`--offline`: nothing is downloaded), and no activated venv, which uv
    // would use instead.
    if std::env::var_os("VIRTUAL_ENV").is_some() {
        eprintln!("skipping the uv case: a virtual environment is active");
        return;
    }
    let venv = Command::new("uv")
        .args(["venv", "--offline", "--quiet"])
        .current_dir(dataflow.path())
        .status();
    if !venv.is_ok_and(|status| status.success()) {
        eprintln!("skipping the uv case: no `uv` or no local Python");
        return;
    }
    let bin = if cfg!(windows) { "Scripts" } else { "bin" };
    let script = dataflow
        .path()
        .join(".venv")
        .join(bin)
        .join(format!("hv-my-node{EXE_SUFFIX}"));
    executable(&script);
    let resolved = resolve_path("hv-my-node", dataflow.path(), true).unwrap();
    assert_eq!(
        resolved.canonicalize().unwrap(),
        script.canonicalize().unwrap()
    );
}
