//! Offline integration tests for `dora validate` covering valid configs,
//! malformed inputs, wiring failures, bad user types, and CLI argument errors.

use std::process::Command;

fn dora() -> Command {
    Command::new(env!("CARGO_BIN_EXE_dora"))
}

#[test]
fn validate_accepts_minimal_valid_dataflow() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("dataflow.yml"),
        "\
nodes:
  - id: producer
    path: dynamic
    outputs:
      - tick
  - id: consumer
    path: dynamic
    inputs:
      tick: producer/tick
",
    )
    .unwrap();

    let output = dora()
        .current_dir(dir.path())
        .args(["validate", "dataflow.yml"])
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "stdout: {stdout}\nstderr: {stderr}"
    );
    assert!(
        stdout.contains("Input/output wiring OK."),
        "stdout: {stdout}"
    );
    assert!(stdout.contains("Descriptor config OK."), "stdout: {stdout}");
}

#[test]
fn validate_rejects_missing_dataflow_file() {
    let dir = tempfile::tempdir().unwrap();
    let output = dora()
        .current_dir(dir.path())
        .args(["validate", "does-not-exist.yml"])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "expected failure for missing file"
    );
    assert!(
        stderr.contains("failed to read dataflow"),
        "stderr: {stderr}"
    );
}

#[test]
fn validate_rejects_malformed_yaml() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("broken.yml"), "nodes:\n  - id: [unclosed\n").unwrap();

    let output = dora()
        .current_dir(dir.path())
        .args(["validate", "broken.yml"])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "expected failure for invalid YAML"
    );
    assert!(
        stderr.contains("failed to read dataflow"),
        "stderr: {stderr}"
    );
}

#[test]
fn validate_rejects_broken_input_wiring() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("bad_wiring.yml"),
        "\
nodes:
  - id: consumer
    path: dynamic
    inputs:
      tick: nonexistent_producer/tick
",
    )
    .unwrap();

    let output = dora()
        .current_dir(dir.path())
        .args(["validate", "bad_wiring.yml"])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(!output.status.success(), "expected failure for bad wiring");
    assert!(stderr.contains("wiring check failed"), "stderr: {stderr}");
}

#[test]
fn validate_rejects_invalid_user_types_file() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("dataflow.yml"),
        "nodes:\n  - id: worker\n    path: dynamic\n",
    )
    .unwrap();
    let types_dir = dir.path().join("types");
    std::fs::create_dir(&types_dir).unwrap();
    std::fs::write(types_dir.join("bad.yml"), "not: [valid: yaml").unwrap();

    let output = dora()
        .current_dir(dir.path())
        .args(["validate", "dataflow.yml"])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "expected failure for malformed types/ file"
    );
    assert!(
        stderr.contains("failed to load user types"),
        "stderr: {stderr}"
    );
}

#[test]
fn validate_rejects_missing_node_manifest() {
    let dir = tempfile::tempdir().unwrap();
    let output = dora()
        .current_dir(dir.path())
        .args(["validate", "--node-manifest", "missing-manifest.yml"])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "expected failure for missing node manifest"
    );
    assert!(
        stderr.contains("failed to read node manifest"),
        "stderr: {stderr}"
    );
}

#[test]
fn validate_rejects_conflicting_dataflow_and_node_manifest_flags() {
    let dir = tempfile::tempdir().unwrap();
    let output = dora()
        .current_dir(dir.path())
        .args([
            "validate",
            "dataflow.yml",
            "--node-manifest",
            "dora-node.yml",
        ])
        .output()
        .unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        !output.status.success(),
        "expected clap conflict error when both dataflow and --node-manifest are passed"
    );
    assert!(stderr.contains("cannot be used with"), "stderr: {stderr}");
}
