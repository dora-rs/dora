use std::process::Command;

#[test]
fn noninteractive_uninstall_requires_the_installer_or_confirmation() {
    let output = Command::new(env!("CARGO_BIN_EXE_dora"))
        .args(["self", "uninstall"])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(!output.status.success());
    if cfg!(feature = "python") {
        assert!(stderr.contains("dora-rs-cli"), "{stderr}");
        assert!(!stderr.contains("use --force"), "{stderr}");
    } else {
        assert!(stderr.contains("use --force"), "{stderr}");
    }
}

#[cfg(feature = "python")]
#[test]
fn force_cannot_uninstall_from_an_unrelated_python_environment() {
    // Keep the developer's real package managers out of reach even on regression.
    let bin = tempfile::tempdir().unwrap();
    // Simulate installers that report success when they skip a missing package.
    #[cfg(unix)]
    for name in ["uv", "pip"] {
        use std::{fs, os::unix::fs::PermissionsExt};
        let stub = bin.path().join(name);
        fs::write(&stub, "#!/bin/sh\n: > called\nexit 0\n").unwrap();
        fs::set_permissions(&stub, fs::Permissions::from_mode(0o755)).unwrap();
    }
    let output = Command::new(env!("CARGO_BIN_EXE_dora"))
        .args(["self", "uninstall", "--force"])
        .current_dir(bin.path())
        .env("PATH", bin.path())
        .output()
        .unwrap();
    assert!(!bin.path().join("called").exists());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(!output.status.success());
    assert!(
        stderr.contains("python -m pip uninstall dora-rs-cli"),
        "{stderr}"
    );
    assert!(stderr.contains("uv pip uninstall dora-rs-cli"), "{stderr}");
    assert!(stderr.contains("uv tool uninstall dora-rs-cli"), "{stderr}");
    assert!(stderr.contains("pipx uninstall dora-rs-cli"), "{stderr}");
}
