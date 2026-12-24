//! A relative node `path:` is looked up in the dataflow's directory; finding
//! it from the directory dora was started from is a deprecated fallback that
//! warns (#4726). Its own test binary, because it changes the current
//! directory.

use dora_core::descriptor::{resolve_path, resolve_path_noting_fallback};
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

fn same_file(a: &Path, b: &Path) {
    assert_eq!(a.canonicalize().unwrap(), b.canonicalize().unwrap());
}

/// One test, so the current-directory changes cannot race.
#[test]
fn a_relative_node_path_is_looked_up_in_the_dataflow_dir() {
    let dataflow = tempfile::tempdir().unwrap();
    let elsewhere = tempfile::tempdir().unwrap();
    let node = format!("my-node{EXE_SUFFIX}");
    let in_cwd = elsewhere.path().join("build").join(&node);
    executable(&in_cwd);
    std::env::set_current_dir(elsewhere.path()).unwrap();

    // Missing under the dataflow directory, present under the current one:
    // still found (deprecated), with a warning naming the dataflow directory.
    let (resolved, deprecation) =
        resolve_path_noting_fallback("build/my-node", dataflow.path(), Some(dataflow.path()))
            .unwrap();
    same_file(&resolved, &in_cwd);
    let deprecation = deprecation.expect("the current-directory fallback must warn");
    assert!(
        deprecation.contains(&format!(
            "is not in the dataflow directory `{}`",
            dataflow.path().display()
        )),
        "{deprecation}"
    );

    // A node with its own `deploy.working_dir` runs in `<dataflow>/logs`, but
    // its `path:` is relative to the dataflow, like `check_dataflow` checks
    // it: the dataflow's file wins over the one in the current directory.
    let in_dataflow = dataflow.path().join("build").join(&node);
    executable(&in_dataflow);
    let logs = dataflow.path().join("logs");
    fs::create_dir_all(&logs).unwrap();
    let (resolved, deprecation) =
        resolve_path_noting_fallback("build/my-node", &logs, Some(dataflow.path())).unwrap();
    same_file(&resolved, &in_dataflow);
    assert_eq!(deprecation, None);
    fs::remove_file(&in_dataflow).unwrap();

    // A node pinned to a machine runs in a directory the daemon makes, so a
    // path found from the current directory is its documented meaning: no
    // warning.
    let work_dir = tempfile::tempdir().unwrap();
    let (resolved, deprecation) =
        resolve_path_noting_fallback("build/my-node", work_dir.path(), None).unwrap();
    same_file(&resolved, &in_cwd);
    assert_eq!(deprecation, None);

    // Not found anywhere: the error says where paths are resolved from.
    let err = resolve_path("build/missing", dataflow.path(), Some(dataflow.path())).unwrap_err();
    assert!(
        format!("{err:?}").contains(&format!(
            "paths are resolved relative to the dataflow directory `{}`",
            dataflow.path().display()
        )),
        "{err:?}"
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
    let (resolved, deprecation) =
        resolve_path_noting_fallback("hv-my-node", dataflow.path(), Some(dataflow.path())).unwrap();
    same_file(&resolved, &script);
    assert_eq!(deprecation, None);

    // A command only in the uv environment of the current directory: still
    // found (deprecated), with a warning naming the working directory.
    let venv = Command::new("uv")
        .args(["venv", "--offline", "--quiet"])
        .current_dir(elsewhere.path())
        .status();
    assert!(venv.is_ok_and(|status| status.success()));
    let cwd_script = elsewhere
        .path()
        .join(".venv")
        .join(bin)
        .join(format!("hv-cwd-node{EXE_SUFFIX}"));
    executable(&cwd_script);
    let (resolved, deprecation) =
        resolve_path_noting_fallback("hv-cwd-node", dataflow.path(), Some(dataflow.path()))
            .unwrap();
    same_file(&resolved, &cwd_script);
    let deprecation = deprecation.expect("the uv current-directory fallback must warn");
    assert!(
        deprecation.contains(&format!(
            "is not in the uv environment of `{}`",
            dataflow.path().display()
        )),
        "{deprecation}"
    );
}
