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
    path::{Path, PathBuf},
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
/// 1. The virtual or conda environment that `uv python find` reports, e.g. the
///    activated one or a `.venv` in the current directory.
/// 2. `python` on `PATH`, if it runs and is Python 3. The `pip` of a `build:`
///    command is looked up on `PATH` too, so this is usually the Python that it
///    installed the node's dependencies into.
/// 3. Any other Python that `uv python find` reports, e.g. one that uv manages.
/// 4. `python3` on `PATH`.
///
/// Returns an error only if none of the above yields a usable Python 3.
pub fn get_python_path() -> Result<PathBuf, eyre::ErrReport> {
    if let Some(python) = select_python(find_uv_python(), || which::which("python").ok()) {
        return Ok(python);
    }

    // Fall back to python3
    which::which("python3").context(
        "failed to find a valid Python 3 installation. Make sure that python3 is available.",
    )
}

/// Applies steps 1 to 3 of [`get_python_path`].
fn select_python(
    uv_python: Option<PathBuf>,
    path_python: impl FnOnce() -> Option<PathBuf>,
) -> Option<PathBuf> {
    // Outside of an environment, uv prefers the Pythons that it manages over the
    // one on `PATH`, and `pip` did not install anything into those.
    if uv_python.as_deref().is_some_and(is_in_python_env) {
        return uv_python;
    }
    path_python()
        .filter(|python| is_python3(python))
        .or(uv_python)
}

/// The interpreter that `uv python find` reports, if uv is available.
fn find_uv_python() -> Option<PathBuf> {
    let output = std::process::Command::new(get_uv_path().ok()?)
        .args(["python", "find"])
        .output()
        .ok()?;
    if !output.status.success() {
        return None;
    }
    let python = PathBuf::from(String::from_utf8_lossy(&output.stdout).trim());
    python.exists().then_some(python)
}

/// Whether `python` belongs to a virtual or conda environment.
fn is_in_python_env(python: &Path) -> bool {
    // The interpreter is in `bin` or `Scripts`, except in a conda environment on
    // Windows, where it is in the root. Don't resolve symlinks: the interpreter
    // of a virtual environment is often a link to the base interpreter.
    python
        .ancestors()
        .skip(1)
        .take(2)
        .any(|dir| dir.join("pyvenv.cfg").is_file() || dir.join("conda-meta").is_dir())
}

/// Whether `python` runs and is Python 3.
///
/// Not every `python` on `PATH` runs: Windows has an app execution alias that only
/// points to the Microsoft Store, and a pyenv shim fails if no version is selected.
fn is_python3(python: &Path) -> bool {
    std::process::Command::new(python)
        .arg("--version")
        .output()
        // Python 2 prints its version to stderr.
        .is_ok_and(|output| output.status.success() && output.stdout.starts_with(b"Python 3"))
}

/// Locate the `uv` binary on `PATH`, erroring with an install hint if it is
/// not found.
pub fn get_uv_path() -> Result<PathBuf, eyre::ErrReport> {
    which::which("uv")
        .context("failed to find `uv`. Make sure to install it using: https://docs.astral.sh/uv/getting-started/installation/")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn touch(path: PathBuf) -> PathBuf {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, "").unwrap();
        path
    }

    #[test]
    fn recognizes_python_environments() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();

        touch(root.join("venv/pyvenv.cfg"));
        assert!(is_in_python_env(&root.join("venv/bin/python")));
        assert!(is_in_python_env(&root.join("venv/Scripts/python.exe")));

        std::fs::create_dir_all(root.join("conda/conda-meta")).unwrap();
        assert!(is_in_python_env(&root.join("conda/bin/python")));
        assert!(is_in_python_env(&root.join("conda/python.exe")));

        assert!(!is_in_python_env(&root.join("managed/bin/python3.14")));
    }

    #[test]
    fn python_environment_from_uv_wins_over_path() {
        let dir = tempfile::tempdir().unwrap();
        touch(dir.path().join("venv/pyvenv.cfg"));
        let venv = dir.path().join("venv/bin/python");

        let selected = select_python(Some(venv.clone()), || panic!("should not look at PATH"));
        assert_eq!(selected, Some(venv));
    }

    #[cfg(unix)]
    #[test]
    fn python_on_path_wins_over_uv_managed_python() {
        use std::os::unix::fs::PermissionsExt;

        let dir = tempfile::tempdir().unwrap();
        let script = |name: &str, body: &str| {
            let path = touch(dir.path().join(name));
            std::fs::write(&path, format!("#!/bin/sh\n{body}\n")).unwrap();
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755)).unwrap();
            path
        };
        let managed = || Some(dir.path().join("managed/bin/python3.14"));

        let python3 = script("python3/python", "echo Python 3.12.1");
        assert_eq!(
            select_python(managed(), || Some(python3.clone())),
            Some(python3.clone())
        );
        assert_eq!(
            select_python(None, || Some(python3.clone())),
            Some(python3.clone())
        );

        // A `python` that is Python 2, or doesn't run, is skipped.
        let python2 = script("python2/python", "echo Python 2.7.18 >&2");
        let broken = script("broken/python", "echo Python 3.12.1; exit 1");
        for unusable in [python2, broken, dir.path().join("missing")] {
            assert_eq!(
                select_python(managed(), || Some(unusable.clone())),
                managed()
            );
            assert_eq!(select_python(None, || Some(unusable)), None);
        }
        assert_eq!(select_python(managed(), || None), managed());
    }
}
