//! **Internal to dora — not a public API.**
//!
//! This crate is published to crates.io only because cargo requires every
//! dependency of a published crate to be published; `dora-node-api` and
//! `dora-cli` depend on it. It is not covered by dora's 1.0 stability
//! guarantee and may change in any release, including a patch.
//!
//! Depend on it directly at your own risk. See the "Stability scope at 1.0"
//! section of `docs/api-rust.md`.
//!
use eyre::{Context, bail, eyre};
use std::{
    env::consts::{DLL_PREFIX, DLL_SUFFIX},
    ffi::OsStr,
    path::{Path, PathBuf},
    process::Command,
};

pub use dora_message::{config, uhlc};

#[cfg(feature = "build")]
pub mod build;
pub mod debug_topic;
pub mod descriptor;
pub mod manifest;
pub mod schema_once;
pub mod topics;
pub mod types;

/// Adjusts a shared library path by adding the platform-specific prefix and suffix.
///
/// Takes a base path (without platform-specific prefix and extension) and returns
/// a path with the appropriate shared library naming conventions using
/// [`DLL_PREFIX`] and [`DLL_SUFFIX`].
///
/// # Errors
///
/// Returns an error if the path has no file name, contains invalid UTF-8,
/// already starts with `lib`, or already has an extension.
///
/// # Example
///
/// ```
/// use std::path::Path;
/// use dora_core::adjust_shared_library_path;
///
/// let adjusted = adjust_shared_library_path(Path::new("mylib")).unwrap();
/// let expected = format!("{}mylib{}", std::env::consts::DLL_PREFIX, std::env::consts::DLL_SUFFIX);
/// assert_eq!(adjusted.file_name().unwrap().to_str().unwrap(), expected);
/// ```
pub fn adjust_shared_library_path(path: &Path) -> Result<PathBuf, eyre::ErrReport> {
    let file_name = path
        .file_name()
        .ok_or_else(|| eyre!("shared library path has no file name"))?
        .to_str()
        .ok_or_else(|| eyre!("shared library file name is not valid UTF8"))?;
    if file_name.starts_with("lib") {
        bail!("Shared library file name must not start with `lib`, prefix is added automatically");
    }
    if path.extension().is_some() {
        bail!("Shared library file name must have no extension, it is added automatically");
    }

    let library_filename = format!("{DLL_PREFIX}{file_name}{DLL_SUFFIX}");

    let path = path.with_file_name(library_filename);
    Ok(path)
}

/// Locate a Python 3 interpreter, in order of preference:
///
/// 1. The Python that `uv python find` reports, unless uv manages it. This is e.g.
///    the activated virtual or conda environment, a `.venv` in the current
///    directory, or a system Python.
/// 2. If uv manages that Python: `python` on `PATH`, or else `python3`. The `pip` of
///    a `build:` command is looked up on `PATH` too, so this is usually the Python
///    that it installed the node's dependencies into. A Python that doesn't match
///    the project's `.python-version` or `requires-python` is skipped.
/// 3. The Python that uv manages.
/// 4. Without a result from uv: `python` on `PATH` if it is Python 3, or else
///    `python3`.
///
/// Returns an error only if none of the above yields a usable Python 3.
pub fn get_python_path() -> Result<PathBuf, eyre::ErrReport> {
    find_python(
        get_uv_path().ok().as_deref(),
        &std::env::var_os("PATH").unwrap_or_default(),
    )
    .ok_or_else(|| {
        eyre!("failed to find a valid Python 3 installation. Make sure that python3 is available.")
    })
}

/// Implements [`get_python_path`] for the given `uv` binary and `PATH`.
fn find_python(uv: Option<&Path>, path: &OsStr) -> Option<PathBuf> {
    let on_path = |name: &str| which::which_in(name, Some(path), ".").ok();

    if let Some(uv) = uv
        && let Some(uv_python) = uv_find_python(Command::new(uv).env("PATH", path))
    {
        if !is_uv_managed(uv, &uv_python) {
            return Some(uv_python);
        }
        // uv prefers the Pythons that it manages over the one on `PATH`, but `pip`
        // did not install anything into those.
        return ["python", "python3"]
            .into_iter()
            .filter_map(on_path)
            .find(|python| satisfies_version_request(uv, python, path))
            .or(Some(uv_python));
    }

    on_path("python")
        .filter(|python| is_python3(python))
        .or_else(|| on_path("python3"))
}

/// The interpreter that `uv python find` reports.
///
/// uv takes the `.python-version` and the `requires-python` of the current project
/// into account.
fn uv_find_python(uv: &mut Command) -> Option<PathBuf> {
    let python = PathBuf::from(stdout_if_success(uv.args(["python", "find"]))?);
    python.exists().then_some(python)
}

/// Whether `python` is one of the interpreters that uv installed itself.
///
/// This is `false` for a virtual environment that is based on such an interpreter.
fn is_uv_managed(uv: &Path, python: &Path) -> bool {
    stdout_if_success(Command::new(uv).args(["python", "dir"]))
        .is_some_and(|dir| python.starts_with(dir))
}

/// Whether uv would accept `python` for the current project.
///
/// uv has no command to check this, so let it search for a system Python with the
/// directory of `python` at the front of `PATH`, and see if it stops there.
fn satisfies_version_request(uv: &Path, python: &Path, path: &OsStr) -> bool {
    let Some(identity) = python_identity(python) else {
        return false;
    };
    let Some(dir) = python.parent() else {
        return false;
    };
    let dirs = std::iter::once(dir.to_path_buf()).chain(std::env::split_paths(path));
    let Ok(path) = std::env::join_paths(dirs) else {
        return false;
    };

    let mut command = Command::new(uv);
    command
        .env("PATH", path)
        .env("UV_PYTHON_PREFERENCE", "only-system");
    // uv doesn't count a virtual environment that is based on a Python it manages as
    // a system Python, unless the environment is activated.
    if let Some(venv) = dir.parent().filter(|dir| dir.join("pyvenv.cfg").is_file()) {
        command.env("VIRTUAL_ENV", venv);
    }
    uv_find_python(&mut command)
        .and_then(|found| python_identity(&found))
        .is_some_and(|found| found == identity)
}

/// Identifies the installation behind `python`, which can be a link or a shim.
///
/// Returns `None` if `python` doesn't run. Windows has an app execution alias that
/// only points to the Microsoft Store, and a pyenv shim fails if no version is
/// selected.
fn python_identity(python: &Path) -> Option<String> {
    stdout_if_success(
        Command::new(python).args(["-c", "import sys; print(sys.prefix, sys.version)"]),
    )
}

fn is_python3(python: &Path) -> bool {
    // Python 2 prints its version to stderr.
    stdout_if_success(Command::new(python).arg("--version"))
        .is_some_and(|version| version.starts_with("Python 3"))
}

fn stdout_if_success(command: &mut Command) -> Option<String> {
    let output = command.output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

/// Locate the `uv` binary on `PATH`, erroring with an install hint if it is
/// not found.
pub fn get_uv_path() -> Result<PathBuf, eyre::ErrReport> {
    which::which("uv")
        .context("failed to find `uv`. Make sure to install it using: https://docs.astral.sh/uv/getting-started/installation/")
}

#[cfg(test)]
#[cfg(unix)]
mod tests {
    use super::*;
    use std::{ffi::OsString, os::unix::fs::PermissionsExt};

    fn script(path: PathBuf, body: &str) -> PathBuf {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        // Let another process write the file. If this one did, a child that another test
        // spawns at the same time could inherit the open file, and running the script
        // would fail with "text file busy".
        let status = std::process::Command::new("sh")
            .args(["-c", r#"printf '#!/bin/sh\n%s\n' "$2" > "$1""#, "sh"])
            .arg(&path)
            .arg(body)
            .status()
            .unwrap();
        assert!(status.success());
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755)).unwrap();
        path
    }

    fn python(path: PathBuf, version: &str) -> PathBuf {
        script(
            path,
            &format!(
                r#"if [ "$1" = --version ]; then echo Python {version}; else echo {version}; fi"#
            ),
        )
    }

    /// A `uv` that reports `python`, or `system_python` when it may only use system
    /// Pythons, and that manages the Pythons in `managed`.
    fn uv(root: &Path, python: &Path, system_python: Option<&Path>) -> PathBuf {
        let system = match system_python {
            Some(python) => format!("echo '{}'", python.display()),
            None => "exit 2".to_owned(),
        };
        script(
            root.join("uv"),
            &format!(
                r#"if [ "$2" = dir ]; then echo '{}'
elif [ "$UV_PYTHON_PREFERENCE" = only-system ]; then {system}
else echo '{}'; fi"#,
                root.join("managed").display(),
                python.display(),
            ),
        )
    }

    fn path_of(dirs: &[&Path]) -> OsString {
        std::env::join_paths(dirs).unwrap()
    }

    #[test]
    fn python_on_path_wins_over_uv_managed_python() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let managed = python(root.join("managed/bin/python3.14"), "3.14.0");

        for name in ["python", "python3"] {
            let bin = root.join(name);
            let on_path = python(bin.join(name), "3.12.1");
            let uv = uv(root, &managed, Some(&on_path));
            assert_eq!(find_python(Some(&uv), &path_of(&[&bin])), Some(on_path));
        }
    }

    #[test]
    fn uv_managed_python_is_kept_if_the_one_on_path_does_not_fit() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let managed = python(root.join("managed/bin/python3.11"), "3.11.0");
        let bin = root.join("bin");
        python(bin.join("python"), "3.13.0");
        let other = python(root.join("other/python3.11"), "3.11.5");

        // The project requires a version that `python` on `PATH` doesn't have.
        for system_python in [None, Some(other.as_path())] {
            let uv = uv(root, &managed, system_python);
            assert_eq!(
                find_python(Some(&uv), &path_of(&[&bin])),
                Some(managed.clone())
            );
        }

        // `python` on `PATH` doesn't run.
        let broken = script(root.join("broken/python"), "exit 1");
        let uv = uv(root, &managed, Some(&broken));
        let path = path_of(&[broken.parent().unwrap()]);
        assert_eq!(find_python(Some(&uv), &path), Some(managed));
    }

    #[test]
    fn virtual_environment_on_path_does_not_have_to_be_activated() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        python(root.join("managed/bin/python3.14"), "3.14.0");
        let bin = root.join("venv/bin");
        let on_path = python(bin.join("python"), "3.12.1");
        std::fs::write(root.join("venv/pyvenv.cfg"), "").unwrap();

        let uv = script(
            root.join("uv"),
            &format!(
                r#"if [ "$2" = dir ]; then echo '{0}/managed'
elif [ "$VIRTUAL_ENV" = '{0}/venv' ]; then echo '{0}/venv/bin/python'
else echo '{0}/managed/bin/python3.14'; fi"#,
                root.display()
            ),
        );
        assert_eq!(find_python(Some(&uv), &path_of(&[&bin])), Some(on_path));
    }

    #[test]
    fn python_from_uv_wins_if_uv_does_not_manage_it() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let bin = root.join("bin");
        let on_path = python(bin.join("python"), "3.13.0");

        // E.g. a virtual environment, or a system Python that the project pins.
        let from_uv = python(root.join("venv/bin/python"), "3.11.0");
        let uv = uv(root, &from_uv, Some(&on_path));
        assert_eq!(find_python(Some(&uv), &path_of(&[&bin])), Some(from_uv));
    }

    #[test]
    fn uses_python3_on_path_without_uv() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let python2 = root.join("python2");
        script(python2.join("python"), "echo Python 2.7.18 >&2");
        let bin = root.join("bin");
        let python3 = python(bin.join("python3"), "3.12.1");

        assert_eq!(find_python(None, &path_of(&[&python2])), None);
        assert_eq!(
            find_python(None, &path_of(&[&python2, &bin])),
            Some(python3)
        );
    }
}
