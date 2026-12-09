//! Manifest → descriptor contract injection (spec §6.2, P1.4).
//!
//! A `dora-node.yml` sitting next to a plain `path:` node is picked up at
//! validate/build time: the manifest's typed ports surface as the node's
//! `input_types`/`output_types` descriptor annotations (the dataflow author's
//! own annotations win), its custom types are registered, and the dataflow's
//! wiring is checked against the declared ports. Local development thereby
//! gets the same contract validation as hub consumption (UC11).
//!
//! Scope (P1.4): injection runs in `dora build` and `dora validate` only —
//! compose-time checking. The injected annotations do not reach the runtime
//! first-message type check or `dora graph`, which read the descriptor
//! through paths that don't inject (deliberate for now; see plan §6.2).

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use crate::descriptor::normalize_path;

use dora_message::{
    config::InputMapping,
    descriptor::Descriptor,
    id::{DataId, NodeId},
};

use super::{
    MANIFEST_FILENAME, NodeManifest, PortDef,
    validate::{check_shipped_type_urn, sanitize},
};
use crate::{descriptor::source_is_url, types::TypeRegistry};

/// Outcome of scanning a dataflow for adjacent node manifests.
#[derive(Debug, Default)]
pub struct InjectionResult {
    /// Human-readable notes about applied injections.
    pub notes: Vec<String>,
    /// Contract warnings (port wiring / manifest issues); callers print these
    /// and fail on them under `--strict-types` (or always for `hub:` packages).
    pub warnings: Vec<String>,
    /// Hard validation errors (e.g. `config:` violating a manifest's
    /// `config_schema`, or an invalid `config_schema` definition). Callers
    /// treat these as errors everywhere, regardless of `--strict-types`.
    pub errors: Vec<String>,
}

/// Scan a dataflow for `path:` nodes with an adjacent `dora-node.yml` and
/// inject the manifest contracts into the descriptor (spec §6.2).
///
/// Custom types shipped by matched manifests are registered into `registry`
/// so the subsequent type check can resolve them.
pub fn inject_adjacent_manifests(
    dataflow: &mut Descriptor,
    working_dir: &Path,
    registry: &mut TypeRegistry,
) -> InjectionResult {
    let mut result = InjectionResult::default();

    // Pass 1: locate each node's manifest.
    let mut matched = Vec::new();
    for (idx, node) in dataflow.nodes.iter().enumerate() {
        // Only plain local-path nodes: URL paths are downloaded artifacts,
        // git sources are not cloned yet at this stage, and runtime/operator/
        // ros2 nodes have no node-level executable.
        let Some(path) = node.path.as_deref() else {
            continue;
        };
        if source_is_url(path)
            || node.git.is_some()
            || node.operators.is_some()
            || node.operator.is_some()
            || node.ros2.is_some()
        {
            continue;
        }
        if let Some(found) = find_manifest_for(path, working_dir, &node.id, &mut result) {
            matched.push((idx, found));
        }
    }

    // Register shipped types before validating ports, so a manifest can
    // reference a type shipped by another node regardless of node order.
    //
    // Two gates must pass before a type reaches the *shared* registry, where a
    // sibling node's port check can rely on it:
    //  - namespace ownership — an invalid manifest (e.g. an `acme` node
    //    shipping a `beta/…` URN) must not grant a definition another node
    //    relies on; ownership is intrinsic, so it is safe to check up front.
    //  - body-resolvability — every field type must resolve, so a sibling that
    //    ships `acme/foo/v1/X` with an unresolvable field can't make a
    //    *referencing* node's port check pass against a type that can never be
    //    materialized into an Arrow schema.
    // Field bodies may reference *other* shipped types, so resolvability is
    // checked against a scratch registry. Admission is a *fixpoint*: a
    // candidate enters `scratch` only once its `arrow:` discriminant is known
    // and every field type resolves against what is already admitted. A type
    // referencing a body-invalid sibling is therefore never admitted, and a
    // third type referencing *it* can't be admitted either — the gate is
    // transitively tight (a plain "insert every candidate first" pass would
    // let `field_type_resolves` see a body-invalid sibling by key presence and
    // wrongly admit its referent). Already-present URNs are left untouched:
    // `types/` definitions and same-manifest re-ships win.
    let mut scratch = registry.clone();
    let mut candidates = Vec::new();
    for (_, (_, manifest)) in &matched {
        for (urn, def) in &manifest.types {
            if check_shipped_type_urn(urn, &manifest.namespace).is_none() {
                candidates.push((urn, def));
            }
        }
    }
    loop {
        let mut admitted = false;
        for &(urn, def) in &candidates {
            if scratch.resolve(urn).is_some() {
                continue;
            }
            // body-valid = a known `arrow:` discriminant AND every field type
            // resolves; matches `NodeManifest::validate`.
            let pkg = crate::types::package_prefix_of(urn);
            let body_valid = crate::types::is_known_arrow_type(&def.arrow)
                && def
                    .fields
                    .iter()
                    .all(|f| scratch.field_type_resolves_in_package(&f.r#type, pkg));
            if body_valid {
                scratch.insert_type(urn.clone(), def.clone());
                admitted = true;
            }
        }
        if !admitted {
            break;
        }
    }
    // Register the survivors into the shared registry, skipping URNs already
    // present so preserved definitions win. `candidates` is a flat list across
    // all manifests and is NOT deduplicated by URN, so two matched manifests
    // may ship the same URN with differing bodies. Register the *admitted*
    // definition from `scratch` — the body-valid one the fixpoint chose — not
    // this candidate's own `def`, which may be a body-invalid duplicate listed
    // first. Registering `def` here would write an unmaterializable definition
    // into the shared registry and let a referencing node's port check pass
    // against a type that can never become an Arrow schema (dora-rs/dora#2599).
    for &(urn, _def) in &candidates {
        if registry.resolve(urn).is_none()
            && let Some(admitted) = scratch.resolve(urn)
        {
            let _ = registry.add_user_type(urn, admitted.clone());
        }
    }

    // Pass 2: validate each manifest against the full registry and inject.
    for (idx, (manifest_path, manifest)) in matched {
        apply_manifest_contracts(
            &mut dataflow.nodes[idx],
            &manifest,
            &manifest_path.display().to_string(),
            registry,
            &mut result,
        );
    }
    result
}

/// Find the manifest governing `path` by walking up from the executable's
/// directory. A manifest applies iff its `entrypoint` names the same file —
/// `<manifest dir>/<entrypoint> == <working_dir>/<path>` — which makes the
/// association exact for build outputs like `target/release/<bin>` where the
/// manifest sits at the node's source root, not next to the binary.
fn find_manifest_for(
    path: &str,
    working_dir: &Path,
    node_id: &NodeId,
    result: &mut InjectionResult,
) -> Option<(PathBuf, NodeManifest)> {
    // A bare `path:` (no separator) is still a local file the daemon resolves
    // as `working_dir/<path>` (a console script or a local executable next to
    // `dora-node.yml`), so it is not skipped: `containment_roots` roots it at
    // the working dir and the walk below matches an adjacent manifest whose
    // entrypoint names it. A path that escapes the working dir returns `None`.
    let Some((full, working_dir)) = containment_roots(path, working_dir) else {
        // absolute or `..`-escaping paths point outside the dataflow tree —
        // never walk unrelated directories looking for a manifest. (Env-var
        // paths like `$HOME/bin/node` also land here or miss below: the
        // daemon expands them at spawn time, injection does not.)
        return None;
    };
    for dir in full.parent()?.ancestors() {
        if !dir.starts_with(&working_dir) {
            break;
        }
        let candidate = dir.join(MANIFEST_FILENAME);
        if candidate.is_file() {
            let manifest = match NodeManifest::read(&candidate) {
                Ok(manifest) => manifest,
                Err(err) => {
                    result.warnings.push(sanitize(&format!(
                        "node \"{node_id}\": failed to read {}: {err:#}",
                        candidate.display()
                    )));
                    return None;
                }
            };
            // manifests are written once and consumed on any platform —
            // treat `\` in the entrypoint as a separator everywhere
            let entrypoint = manifest.entrypoint.replace('\\', "/");
            if normalize_path(&dir.join(entrypoint)) == full {
                return Some((candidate, manifest));
            }
            // A bare `path:` (console script) commonly shares its working dir
            // with an unrelated node's manifest, so a mismatch there is not a
            // mistake — warn only when the path has a directory component that
            // strongly associates it with the manifest it sits under.
            if path.contains('/') || path.contains('\\') {
                result.warnings.push(sanitize(&format!(
                    "node \"{node_id}\": {} has entrypoint `{}`, which does not name \
                     the node's path `{path}` — contracts not injected",
                    candidate.display(),
                    manifest.entrypoint,
                )));
            }
            return None;
        }
    }
    None
}

/// Compute the normalized executable path and working-dir root used for the
/// manifest walk, or `None` if the node path escapes the working directory.
///
/// The working dir is absolutized first: a relative working dir like `.`
/// (the default when the dataflow sits in the invocation directory) would
/// otherwise normalize to an empty prefix, which trivially "contains" every
/// path — including absolute ones — and lets leading `..` components be
/// silently dropped instead of detected as escapes.
fn containment_roots(path: &str, working_dir: &Path) -> Option<(PathBuf, PathBuf)> {
    let working_dir = if working_dir.is_absolute() {
        normalize_path(working_dir)
    } else {
        let cwd = std::env::current_dir().ok()?;
        normalize_path(&cwd.join(working_dir))
    };
    let full = normalize_path(&working_dir.join(path));
    if full.starts_with(&working_dir) {
        Some((full, working_dir))
    } else {
        None
    }
}

/// Apply a manifest's contracts to a descriptor node: validate the
/// manifest, check the dataflow's wiring against the declared ports, and
/// inject port types (the dataflow author's own annotations win).
/// `source_label` names where the manifest came from in messages (a file
/// path for adjacent manifests, a `namespace/name@version` for hub packages).
pub fn apply_manifest_contracts(
    node: &mut dora_message::descriptor::Node,
    manifest: &NodeManifest,
    source_label: &str,
    registry: &TypeRegistry,
    result: &mut InjectionResult,
) {
    let issues = manifest.validate(registry);
    let (schema_issues, other_issues): (Vec<_>, Vec<_>) = issues
        .into_iter()
        .partition(|issue| issue.field == "config_schema");

    // Always validate `config_schema` and the node's `config:` block as hard
    // errors even if unrelated manifest problems (`other_issues`, e.g. an
    // unknown port type URN) prevent port-contract injection.
    for schema_issue in &schema_issues {
        result.errors.push(sanitize(&format!(
            "node \"{}\": invalid `config_schema` in {}: {}",
            node.id, source_label, schema_issue.message
        )));
    }
    if schema_issues.is_empty()
        && let Some(schema) = &manifest.config_schema
    {
        for err in super::config_schema::validate_user_config(schema, node.config.as_ref()) {
            result.errors.push(sanitize(&format!(
                "node \"{}\": config violates schema from {}: {err}",
                node.id, source_label
            )));
        }
    }

    if !other_issues.is_empty() {
        result.warnings.push(sanitize(&format!(
            "node \"{}\": {} has {} problem(s) — contracts not injected (first: {})",
            node.id,
            source_label,
            other_issues.len(),
            other_issues[0]
        )));
        return;
    }

    // the dataflow's wiring must stay within the declared ports (spec §10.1).
    // Only user data-port subscriptions are governed by the manifest; built-in
    // `dora/timer/*` and `dora/logs/*` subscriptions are dataflow-level wiring,
    // not node contract ports, so they must not be flagged as "not declared"
    // (which is fatal under `strict_types`).
    for (input, def) in &node.inputs {
        if !matches!(def.mapping, InputMapping::User(_)) {
            continue;
        }
        if !manifest.inputs.contains_key(input.as_str()) {
            result.warnings.push(sanitize(&format!(
                "node \"{}\": input `{input}` is not declared in {}",
                node.id, source_label
            )));
        }
    }
    for output in &node.outputs {
        if !manifest.outputs.contains_key(output.as_str()) {
            result.warnings.push(sanitize(&format!(
                "node \"{}\": output `{output}` is not declared in {}",
                node.id, source_label
            )));
        }
    }
    for (name, def) in &manifest.inputs {
        if def.is_required() && !node.inputs.keys().any(|k| k.as_str() == name) {
            result.warnings.push(sanitize(&format!(
                "node \"{}\": required input `{name}` is not wired",
                node.id
            )));
        }
    }

    // inject contract types; the dataflow author's own annotations win.
    // Only ports the dataflow wires get one: the type check flags a
    // `*_types` key with no matching input/output, so a type for an optional
    // input left unwired would fail a valid dataflow under `--strict-types`.
    let injected = inject_port_types(
        &manifest.inputs,
        |id| node.inputs.contains_key(id),
        &mut node.input_types,
    ) + inject_port_types(
        &manifest.outputs,
        |id| node.outputs.contains(id),
        &mut node.output_types,
    );
    if injected > 0 {
        result.notes.push(sanitize(&format!(
            "node \"{}\": injected {injected} contract type(s) from {}",
            node.id, source_label
        )));
    }
}

/// Copy each typed port's contract type into `annotations`, for ports the
/// dataflow wires (`is_wired`) and has not annotated itself. Returns how many
/// types were added.
fn inject_port_types(
    ports: &BTreeMap<String, PortDef>,
    is_wired: impl Fn(&DataId) -> bool,
    annotations: &mut BTreeMap<DataId, String>,
) -> usize {
    let mut injected = 0;
    for (name, def) in ports {
        let Some(urn) = &def.r#type else {
            continue;
        };
        // manifest validation guarantees port names parse as DataId
        let Ok(id) = name.parse::<DataId>() else {
            continue;
        };
        if !is_wired(&id) {
            continue;
        }
        if let std::collections::btree_map::Entry::Vacant(entry) = annotations.entry(id) {
            entry.insert(urn.clone());
            injected += 1;
        }
    }
    injected
}

/// Validate a `git:` node's `config:` block against a `dora-node.yml` found in
/// its freshly cloned `node_working_dir` (called by `dora build` after cloning).
///
/// Looks for `dora-node.yml` using the exact same `find_manifest_for`
/// containment walk and `entrypoint` match as adjacent local manifests, so a
/// multi-node repo's root `dora-node.yml` never gets applied to another node.
/// Returns `Ok(())` when no matching manifest or no `config_schema` is present,
/// and an error listing all schema or config violations otherwise.
pub fn validate_cloned_git_node_config(
    node: &dora_message::descriptor::ResolvedNode,
    node_working_dir: &Path,
) -> eyre::Result<()> {
    let dora_message::descriptor::CoreNodeKind::Custom(custom) = &node.kind else {
        return Ok(());
    };
    let mut scratch = InjectionResult::default();
    let found = find_manifest_for(&custom.path, node_working_dir, &node.id, &mut scratch);
    for warning in &scratch.warnings {
        tracing::warn!("{warning}");
    }
    let Some((manifest_path, manifest)) = found else {
        return Ok(());
    };
    let Some(schema) = &manifest.config_schema else {
        return Ok(());
    };
    let source_label = manifest_path.display().to_string();
    if manifest.api_version < 2 {
        eyre::bail!(
            "node \"{}\": invalid `config_schema` in {}: `config_schema` requires apiVersion 2 (got {})",
            node.id,
            sanitize(&source_label),
            manifest.api_version
        );
    }
    let schema_errors = super::config_schema::validate_schema_definition(schema);
    if !schema_errors.is_empty() {
        eyre::bail!(
            "node \"{}\": invalid `config_schema` in {}:\n  - {}",
            node.id,
            sanitize(&source_label),
            schema_errors
                .into_iter()
                .map(|e| sanitize(&e))
                .collect::<Vec<_>>()
                .join("\n  - ")
        );
    }
    let config_errors = super::config_schema::validate_user_config(schema, node.config.as_ref());
    if !config_errors.is_empty() {
        eyre::bail!(
            "node \"{}\": config violates schema from {}:\n  - {}",
            node.id,
            sanitize(&source_label),
            config_errors
                .into_iter()
                .map(|e| sanitize(&e))
                .collect::<Vec<_>>()
                .join("\n  - ")
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const MANIFEST: &str = r#"
apiVersion: 1
name: dora-yolo
namespace: dora-rs
runtime: rust
entrypoint: target/release/dora-yolo
inputs:
  image:
    type: std/media/v1/Image
outputs:
  bbox:
    type: std/vision/v1/BoundingBox
"#;

    fn dataflow(yaml: &str) -> Descriptor {
        serde_yaml::from_str(yaml).unwrap()
    }

    fn write_manifest(dir: &Path, content: &str) {
        std::fs::create_dir_all(dir).unwrap();
        std::fs::write(dir.join(MANIFEST_FILENAME), content).unwrap();
    }

    #[test]
    fn injects_types_from_adjacent_manifest() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(&tmp.path().join("yolo"), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: camera
    path: cam
    outputs: [image]
  - id: detector
    path: yolo/target/release/dora-yolo
    inputs:
      image: camera/image
    outputs: [bbox]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.warnings, Vec::<String>::new());
        assert_eq!(result.notes.len(), 1);
        let detector = &df.nodes[1];
        assert_eq!(
            detector
                .input_types
                .get(&"image".parse::<dora_message::id::DataId>().unwrap()),
            Some(&"std/media/v1/Image".to_string())
        );
        assert_eq!(
            detector
                .output_types
                .get(&"bbox".parse::<dora_message::id::DataId>().unwrap()),
            Some(&"std/vision/v1/BoundingBox".to_string())
        );
    }

    /// A typed port the dataflow leaves unwired gets no injected type: the
    /// type check would flag it as a `*_types` key with no matching port, and
    /// `--strict-types` would reject a dataflow the manifest allows.
    #[test]
    fn unwired_optional_ports_get_no_type() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            &tmp.path().join("yolo"),
            r#"
apiVersion: 1
name: dora-yolo
namespace: dora-rs
runtime: rust
entrypoint: target/release/dora-yolo
inputs:
  image:
    type: std/media/v1/Image
  config:
    type: std/core/v1/Bytes
    required: false
outputs:
  bbox:
    type: std/vision/v1/BoundingBox
  debug:
    type: std/core/v1/Bytes
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: camera
    path: cam
    outputs: [image]
    output_types:
      image: std/media/v1/Image
  - id: detector
    path: yolo/target/release/dora-yolo
    inputs:
      image: camera/image
    outputs: [bbox]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.warnings, Vec::<String>::new());
        let detector = &df.nodes[1];
        assert_eq!(
            detector
                .input_types
                .keys()
                .map(|k| k.as_str())
                .collect::<Vec<_>>(),
            ["image"]
        );
        assert_eq!(
            detector
                .output_types
                .keys()
                .map(|k| k.as_str())
                .collect::<Vec<_>>(),
            ["bbox"]
        );

        let check = crate::descriptor::validate::check_type_annotations_full(&df, &registry, true);
        assert!(check.warnings.is_empty(), "{:?}", check.warnings);
    }

    #[test]
    fn author_annotations_win() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(&tmp.path().join("yolo"), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: detector
    path: yolo/target/release/dora-yolo
    inputs:
      image: other/image
    input_types:
      image: std/core/v1/Bytes
    outputs: [bbox]
"#,
        );
        let mut registry = TypeRegistry::new();
        inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(
            df.nodes[0]
                .input_types
                .get(&"image".parse::<dora_message::id::DataId>().unwrap()),
            Some(&"std/core/v1/Bytes".to_string()),
            "explicit dataflow annotation must not be overwritten"
        );
    }

    #[test]
    fn entrypoint_mismatch_warns_and_skips() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(&tmp.path().join("yolo"), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: detector
    path: yolo/other-binary
    inputs:
      image: camera/image
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.warnings.len(), 1);
        assert!(result.warnings[0].contains("does not name"), "{result:?}");
        assert!(df.nodes[0].input_types.is_empty());
    }

    #[test]
    fn undeclared_wiring_and_missing_required_input_warn() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(&tmp.path().join("yolo"), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: detector
    path: yolo/target/release/dora-yolo
    inputs:
      depth: camera/depth
    outputs: [points]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        let all = result.warnings.join("\n");
        assert!(all.contains("input `depth` is not declared"), "{all}");
        assert!(all.contains("output `points` is not declared"), "{all}");
        assert!(all.contains("required input `image` is not wired"), "{all}");
    }

    #[test]
    fn timer_and_log_inputs_do_not_warn_as_undeclared() {
        // A node commonly subscribes to a built-in timer/log stream alongside
        // its manifest data ports. Those subscriptions are dataflow wiring, not
        // node contract ports, so they must not be reported as "not declared"
        // (which is fatal under `strict_types`).
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(&tmp.path().join("yolo"), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: camera
    path: cam
    outputs: [image]
  - id: detector
    path: yolo/target/release/dora-yolo
    inputs:
      image: camera/image
      tick: dora/timer/millis/100
      logs: dora/logs
    outputs: [bbox]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(
            result.warnings,
            Vec::<String>::new(),
            "timer/log subscriptions must not be flagged as undeclared inputs"
        );
    }

    #[test]
    fn custom_types_are_registered() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            &tmp.path().join("lidar"),
            r#"
apiVersion: 1
name: lidar
namespace: acme
runtime: rust
entrypoint: target/release/lidar
outputs:
  cloud:
    type: acme/lidar/v1/PointCloud
types:
  acme/lidar/v1/PointCloud:
    arrow: Struct
    fields:
      - name: x
        type: Float32
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: lidar
    path: lidar/target/release/lidar
    outputs: [cloud]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.warnings, Vec::<String>::new());
        assert!(registry.resolve("acme/lidar/v1/PointCloud").is_some());
        assert_eq!(
            df.nodes[0]
                .output_types
                .get(&"cloud".parse::<dora_message::id::DataId>().unwrap()),
            Some(&"acme/lidar/v1/PointCloud".to_string())
        );
    }

    #[test]
    fn invalid_manifest_warns_and_skips() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            &tmp.path().join("bad"),
            r#"
apiVersion: 1
name: bad
namespace: dora-rs
runtime: rust
entrypoint: run
env:
  LD_PRELOAD:
    default: x
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: bad
    path: bad/run
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.warnings.len(), 1);
        assert!(
            result.warnings[0].contains("contracts not injected"),
            "{result:?}"
        );
    }

    #[test]
    fn bare_command_and_url_and_git_nodes_are_skipped() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(tmp.path(), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: console-script
    path: dora-yolo
  - id: url
    path: https://example.com/node
  - id: git-node
    path: target/release/dora-yolo
    git: https://github.com/x/y
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.notes, Vec::<String>::new());
        assert_eq!(result.warnings, Vec::<String>::new());
    }

    #[test]
    fn paths_outside_working_dir_are_skipped() {
        let tmp = tempfile::tempdir().unwrap();
        // a manifest exists at the working dir root, but escaping paths must
        // never be associated with anything
        write_manifest(tmp.path(), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: absolute
    path: /opt/builds/some-node
  - id: escaping
    path: ../outside/target/release/dora-yolo
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.notes, Vec::<String>::new());
        assert_eq!(result.warnings, Vec::<String>::new());
        assert!(df.nodes.iter().all(|n| n.input_types.is_empty()));
    }

    #[test]
    fn relative_working_dir_does_not_collapse_containment() {
        // `dora build dataflow.yml` run inside the dataflow's directory uses
        // working_dir = "." — which must NOT normalize to an empty prefix
        // that trivially contains absolute paths or eats leading `..`
        assert!(
            containment_roots("/opt/builds/some-node", Path::new(".")).is_none(),
            "absolute path must not be contained by a relative working dir"
        );
        assert!(
            containment_roots("../outside/target/release/bin", Path::new(".")).is_none(),
            "`..`-escaping path must be detected, not remapped"
        );
        let (full, wd) = containment_roots("yolo/target/release/bin", Path::new(".")).unwrap();
        assert!(wd.is_absolute());
        assert!(full.starts_with(&wd));
    }

    #[test]
    fn cross_manifest_types_resolve_regardless_of_node_order() {
        let tmp = tempfile::tempdir().unwrap();
        // `consumer` (listed first) references a type shipped by `lidar`
        // (listed second) — pass-1 registration makes this order-independent
        write_manifest(
            &tmp.path().join("consumer"),
            r#"
apiVersion: 1
name: consumer
namespace: beta
runtime: rust
entrypoint: target/release/consumer
inputs:
  cloud:
    type: acme/lidar/v1/PointCloud
    required: false
"#,
        );
        write_manifest(
            &tmp.path().join("lidar"),
            r#"
apiVersion: 1
name: lidar
namespace: acme
runtime: rust
entrypoint: target/release/lidar
outputs:
  cloud:
    type: acme/lidar/v1/PointCloud
types:
  acme/lidar/v1/PointCloud:
    arrow: Struct
    fields:
      - name: x
        type: Float32
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: consumer
    path: consumer/target/release/consumer
    inputs:
      cloud: lidar/cloud
  - id: lidar
    path: lidar/target/release/lidar
    outputs: [cloud]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.warnings, Vec::<String>::new());
        assert_eq!(result.notes.len(), 2, "{result:?}");
    }

    #[test]
    fn invalid_sibling_cannot_contaminate_the_registry() {
        let tmp = tempfile::tempdir().unwrap();
        // `bad` (namespace acme) ships a type under the *beta* namespace —
        // a violation. It must not be registered, so the unrelated `victim`
        // node referencing it must NOT validate against a definition `bad`
        // was never entitled to ship.
        write_manifest(
            &tmp.path().join("bad"),
            r#"
apiVersion: 1
name: bad
namespace: acme
runtime: rust
entrypoint: target/release/bad
types:
  beta/foo/v1/X:
    arrow: Struct
    fields:
      - name: x
        type: Float32
"#,
        );
        write_manifest(
            &tmp.path().join("victim"),
            r#"
apiVersion: 1
name: victim
namespace: gamma
runtime: rust
entrypoint: target/release/victim
outputs:
  out:
    type: beta/foo/v1/X
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: bad
    path: bad/target/release/bad
  - id: victim
    path: victim/target/release/victim
    outputs: [out]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        // the out-of-namespace type was never registered
        assert!(registry.resolve("beta/foo/v1/X").is_none());
        // victim's port type does not resolve → its manifest fails validation
        // and contributes no injection
        let all = result.warnings.join("\n");
        assert!(
            all.contains("victim") && all.contains("contracts not injected"),
            "{result:?}"
        );
        assert!(df.nodes[1].output_types.is_empty());
    }

    #[test]
    fn unresolvable_sibling_body_cannot_contaminate_the_registry() {
        let tmp = tempfile::tempdir().unwrap();
        // `bad` owns its namespace but ships a type whose field type does not
        // resolve — it must not register, or a referencing node's port check
        // would pass against a type that can never be materialized.
        write_manifest(
            &tmp.path().join("bad"),
            r#"
apiVersion: 1
name: bad
namespace: acme
runtime: rust
entrypoint: target/release/bad
types:
  acme/foo/v1/X:
    arrow: Struct
    fields:
      - name: x
        type: NotARealType
"#,
        );
        write_manifest(
            &tmp.path().join("victim"),
            r#"
apiVersion: 1
name: victim
namespace: gamma
runtime: rust
entrypoint: target/release/victim
outputs:
  out:
    type: acme/foo/v1/X
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: bad
    path: bad/target/release/bad
  - id: victim
    path: victim/target/release/victim
    outputs: [out]
"#,
        );
        let mut registry = TypeRegistry::new();
        let _ = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        // the type with an unresolvable body was never registered, so victim's
        // port check correctly fails to resolve it
        assert!(registry.resolve("acme/foo/v1/X").is_none());
        assert!(df.nodes[1].output_types.is_empty());
    }

    #[test]
    fn unknown_arrow_sibling_cannot_contaminate_the_registry() {
        let tmp = tempfile::tempdir().unwrap();
        // valid fields but a bogus `arrow:` — still unmaterializable, so it
        // must not register where a sibling could resolve it
        write_manifest(
            &tmp.path().join("bad"),
            "apiVersion: 1\nname: bad\nnamespace: acme\nruntime: rust\n\
             entrypoint: target/release/bad\ntypes:\n  acme/foo/v1/X:\n    arrow: NotAnArrowType\n",
        );
        write_manifest(
            &tmp.path().join("victim"),
            "apiVersion: 1\nname: victim\nnamespace: gamma\nruntime: rust\n\
             entrypoint: target/release/victim\noutputs:\n  out:\n    type: acme/foo/v1/X\n",
        );
        let mut df = dataflow(
            "nodes:\n  - id: bad\n    path: bad/target/release/bad\n  \
             - id: victim\n    path: victim/target/release/victim\n    outputs: [out]\n",
        );
        let mut registry = TypeRegistry::new();
        let _ = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert!(registry.resolve("acme/foo/v1/X").is_none());
        assert!(df.nodes[1].output_types.is_empty());
    }

    #[test]
    fn type_referencing_a_body_invalid_sibling_is_not_registered() {
        let tmp = tempfile::tempdir().unwrap();
        // `bad` ships two own-namespace types: `Y` is body-invalid (its field
        // type doesn't resolve), and `X` references `Y`. `X`'s body is only
        // "resolvable" if `Y` is treated as present — but `Y` can never
        // materialize, so neither may reach the shared registry. The fixpoint
        // admission must reject `X` transitively, not just `Y`.
        write_manifest(
            &tmp.path().join("bad"),
            r#"
apiVersion: 1
name: bad
namespace: acme
runtime: rust
entrypoint: target/release/bad
types:
  acme/foo/v1/Y:
    arrow: Struct
    fields:
      - name: y
        type: NotARealType
  acme/foo/v1/X:
    arrow: Struct
    fields:
      - name: inner
        type: acme/foo/v1/Y
"#,
        );
        write_manifest(
            &tmp.path().join("victim"),
            r#"
apiVersion: 1
name: victim
namespace: gamma
runtime: rust
entrypoint: target/release/victim
outputs:
  out:
    type: acme/foo/v1/X
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: bad
    path: bad/target/release/bad
  - id: victim
    path: victim/target/release/victim
    outputs: [out]
"#,
        );
        let mut registry = TypeRegistry::new();
        let _ = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert!(registry.resolve("acme/foo/v1/Y").is_none());
        assert!(registry.resolve("acme/foo/v1/X").is_none());
        assert!(df.nodes[1].output_types.is_empty());
    }

    #[test]
    fn duplicate_urn_registers_the_body_valid_definition_not_the_first_listed() {
        let tmp = tempfile::tempdir().unwrap();
        // Two same-namespace manifests ship the SAME urn `acme/foo/v1/X` with
        // differing bodies. `bad` (listed first) is body-invalid — its field
        // type does not resolve; `good` (listed second) is body-valid. The
        // fixpoint admits only the valid body into `scratch`, and the shared
        // registry must end up holding THAT definition — not the first-listed
        // invalid candidate, which would let a referencing node's port check
        // pass against a type that can never materialize (dora-rs/dora#2599).
        write_manifest(
            &tmp.path().join("bad"),
            r#"
apiVersion: 1
name: bad
namespace: acme
runtime: rust
entrypoint: target/release/bad
types:
  acme/foo/v1/X:
    arrow: Struct
    fields:
      - name: bad
        type: NotARealType
"#,
        );
        write_manifest(
            &tmp.path().join("good"),
            r#"
apiVersion: 1
name: good
namespace: acme
runtime: rust
entrypoint: target/release/good
types:
  acme/foo/v1/X:
    arrow: Struct
    fields:
      - name: x
        type: Float32
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: bad
    path: bad/target/release/bad
  - id: good
    path: good/target/release/good
"#,
        );
        let mut registry = TypeRegistry::new();
        let _ = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        // The URN is registered (a body-valid definition exists for it)...
        let def = registry
            .resolve("acme/foo/v1/X")
            .expect("a body-valid duplicate should register the type");
        // ...and it is the body-valid one (field `x: Float32`), never the
        // body-invalid first-listed candidate (field `bad: NotARealType`).
        assert_eq!(def.fields.len(), 1, "{def:?}");
        assert_eq!(def.fields[0].name, "x", "{def:?}");
        assert_eq!(def.fields[0].r#type, "Float32", "{def:?}");
    }

    #[test]
    fn bare_path_with_adjacent_manifest_is_injected() {
        // a console-script / bare local-exe `path:` next to its manifest must
        // still get its contracts injected (the entrypoint names the bare path)
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            tmp.path(),
            "apiVersion: 1\nname: dora-yolo\nnamespace: acme\nruntime: python\n\
             entrypoint: dora-yolo\noutputs:\n  bbox:\n    type: std/vision/v1/BoundingBox\n",
        );
        let mut df =
            dataflow("nodes:\n  - id: detector\n    path: dora-yolo\n    outputs: [bbox]\n");
        let mut registry = TypeRegistry::new();
        inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(
            df.nodes[0]
                .output_types
                .get(&"bbox".parse::<dora_message::id::DataId>().unwrap()),
            Some(&"std/vision/v1/BoundingBox".to_string())
        );
    }

    #[test]
    fn backslash_entrypoint_matches_cross_platform() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            &tmp.path().join("yolo"),
            r#"
apiVersion: 1
name: dora-yolo
namespace: dora-rs
runtime: rust
entrypoint: target\release\dora-yolo
outputs:
  bbox:
    type: std/vision/v1/BoundingBox
"#,
        );
        let mut df = dataflow(
            r#"
nodes:
  - id: detector
    path: yolo/target/release/dora-yolo
    outputs: [bbox]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.notes.len(), 1, "{result:?}");
    }

    #[test]
    fn dot_segments_in_path_still_match() {
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(&tmp.path().join("yolo"), MANIFEST);
        let mut df = dataflow(
            r#"
nodes:
  - id: detector
    path: ./yolo/target/release/dora-yolo
    inputs:
      image: camera/image
    outputs: [bbox]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert_eq!(result.notes.len(), 1, "{result:?}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn apply_manifest_contracts_validates_config_as_error_without_leaking_values() {
        let manifest: NodeManifest = serde_yaml::from_str(
            r#"
apiVersion: 2
name: dora-bridge
namespace: dora-rs
runtime: rust
entrypoint: target/release/dora-bridge
outputs:
  status:
    type: std/core/v1/String
config_schema:
  type: object
  required: [device, token]
  additionalProperties: false
  properties:
    device:
      type: string
      pattern: "^/dev/"
    token:
      type: string
      minLength: 16
"#,
        )
        .unwrap();

        let mut df = dataflow(
            r#"
nodes:
  - id: bridge
    path: ./target/release/dora-bridge
    outputs: [status]
    config:
      device: /dev/ttyUSB0
      token: super-secret-valid-token
"#,
        );
        let registry = TypeRegistry::new();
        let mut ok_res = InjectionResult::default();
        apply_manifest_contracts(
            &mut df.nodes[0],
            &manifest,
            "dora-node.yml",
            &registry,
            &mut ok_res,
        );
        assert!(ok_res.errors.is_empty(), "{ok_res:?}");
        assert!(ok_res.warnings.is_empty(), "{ok_res:?}");
        assert_eq!(
            df.nodes[0].output_types.get("status").map(String::as_str),
            Some("std/core/v1/String")
        );

        let mut bad_df = dataflow(
            r#"
nodes:
  - id: bridge
    path: ./target/release/dora-bridge
    outputs: [status]
    config:
      device: bad-secret-hunter2
      token: hunter2
      typo: hunter2
"#,
        );
        let mut bad_res = InjectionResult::default();
        apply_manifest_contracts(
            &mut bad_df.nodes[0],
            &manifest,
            "dora-node.yml",
            &registry,
            &mut bad_res,
        );
        assert!(bad_res.warnings.is_empty(), "{bad_res:?}");
        assert!(
            bad_res.errors.len() >= 3,
            "violations must be errors, not warnings: {bad_res:?}"
        );
        for err in &bad_res.errors {
            assert!(
                !err.contains("hunter2"),
                "error message must never leak config value: {err}"
            );
        }
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn apply_manifest_contracts_validates_omitted_config_as_empty_object() {
        let optional_manifest: NodeManifest = serde_yaml::from_str(
            r#"
apiVersion: 2
name: dora-bridge
namespace: dora-rs
runtime: rust
entrypoint: dora-bridge
config_schema:
  type: object
  properties:
    rate_hz:
      type: integer
"#,
        )
        .unwrap();
        let mut df = dataflow("nodes:\n  - id: bridge\n    path: dora-bridge\n");
        let registry = TypeRegistry::new();
        let mut res = InjectionResult::default();
        apply_manifest_contracts(
            &mut df.nodes[0],
            &optional_manifest,
            "dora-node.yml",
            &registry,
            &mut res,
        );
        assert!(res.errors.is_empty(), "{res:?}");

        let required_manifest: NodeManifest = serde_yaml::from_str(
            r#"
apiVersion: 2
name: dora-bridge
namespace: dora-rs
runtime: rust
entrypoint: dora-bridge
config_schema:
  type: object
  required: [device]
  properties:
    device:
      type: string
"#,
        )
        .unwrap();
        let mut req_res = InjectionResult::default();
        apply_manifest_contracts(
            &mut df.nodes[0],
            &required_manifest,
            "dora-node.yml",
            &registry,
            &mut req_res,
        );
        assert_eq!(req_res.errors.len(), 1, "{req_res:?}");
        assert!(req_res.errors[0].contains("device"), "{req_res:?}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn apply_manifest_contracts_invalid_config_schema_keeps_port_and_type_contracts() {
        let manifest: NodeManifest = serde_yaml::from_str(
            r##"
apiVersion: 2
name: dora-bridge
namespace: dora-rs
runtime: rust
entrypoint: dora-bridge
outputs:
  status:
    type: std/core/v1/String
config_schema:
  type: object
  properties:
    rate_hz:
      type: integer
      minimum: "not-a-number"
"##,
        )
        .unwrap();
        let mut df = dataflow(
            r#"
nodes:
  - id: bridge
    path: dora-bridge
    outputs: [status, undeclared_out]
"#,
        );
        let registry = TypeRegistry::new();
        let mut res = InjectionResult::default();
        apply_manifest_contracts(
            &mut df.nodes[0],
            &manifest,
            "dora-node.yml",
            &registry,
            &mut res,
        );
        assert!(
            res.errors
                .iter()
                .any(|e| e.contains("invalid `config_schema`")),
            "schema compile/validation failure must be reported as error: {res:?}"
        );
        assert!(
            res.warnings.iter().any(|w| w.contains("undeclared_out")),
            "port wiring checks must still run despite broken config_schema: {res:?}"
        );
        assert_eq!(
            df.nodes[0].output_types.get("status").map(String::as_str),
            Some("std/core/v1/String"),
            "port type contracts must still be injected despite broken config_schema"
        );
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn validate_cloned_git_node_config_checks_manifest_after_clone() {
        use crate::descriptor::DescriptorExt;

        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            tmp.path(),
            r#"
apiVersion: 2
name: dora-git-node
namespace: dora-rs
runtime: rust
entrypoint: target/release/dora-git-node
config_schema:
  type: object
  required: [rate_hz]
  properties:
    rate_hz:
      type: integer
      minimum: 1
"#,
        );
        let ok_df = dataflow(
            r#"
nodes:
  - id: worker
    git: https://example.com/repo.git
    path: target/release/dora-git-node
    config:
      rate_hz: 50
"#,
        );
        let ok_node = ok_df
            .resolve_aliases_and_set_defaults()
            .unwrap()
            .remove(&"worker".parse().unwrap())
            .unwrap();
        validate_cloned_git_node_config(&ok_node, tmp.path()).unwrap();

        let bad_df = dataflow(
            r#"
nodes:
  - id: worker
    git: https://example.com/repo.git
    path: target/release/dora-git-node
    config:
      rate_hz: 0
"#,
        );
        let bad_node = bad_df
            .resolve_aliases_and_set_defaults()
            .unwrap()
            .remove(&"worker".parse().unwrap())
            .unwrap();
        let err = validate_cloned_git_node_config(&bad_node, tmp.path())
            .unwrap_err()
            .to_string();
        assert!(err.contains("worker") && err.contains("/rate_hz"), "{err}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn validate_cloned_git_node_config_ignores_unrelated_root_manifest() {
        use crate::descriptor::DescriptorExt;

        let tmp = tempfile::tempdir().unwrap();
        write_manifest(
            tmp.path(),
            r#"
apiVersion: 2
name: node-a
namespace: dora-rs
runtime: rust
entrypoint: target/release/node-a
config_schema:
  type: object
  required: [device]
  additionalProperties: false
  properties:
    device:
      type: string
"#,
        );
        // Node B lives in the same repo clone with a different entrypoint and
        // must NOT be validated against node-a's root manifest.
        let df_b = dataflow(
            r#"
nodes:
  - id: b
    git: https://example.com/monorepo.git
    path: target/release/node-b
    config:
      rate_hz: 5
"#,
        );
        let node_b = df_b
            .resolve_aliases_and_set_defaults()
            .unwrap()
            .remove(&"b".parse().unwrap())
            .unwrap();
        validate_cloned_git_node_config(&node_b, tmp.path()).unwrap();
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn api_version_1_with_config_schema_errors_uniformly_across_all_sources() {
        use crate::descriptor::DescriptorExt;

        let v1_manifest_yaml = r#"
apiVersion: 1
name: dora-v1-node
namespace: dora-rs
runtime: rust
entrypoint: target/release/dora-v1-node
outputs:
  status:
    type: std/core/v1/String
config_schema:
  type: object
  properties:
    rate_hz:
      type: integer
"#;
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(tmp.path(), v1_manifest_yaml);
        let mut registry = TypeRegistry::new();

        // 1. Adjacent local manifest via `inject_adjacent_manifests`.
        let mut local_df = dataflow(
            r#"
nodes:
  - id: local_n
    path: target/release/dora-v1-node
    outputs: [status]
"#,
        );
        let local_res = inject_adjacent_manifests(&mut local_df, tmp.path(), &mut registry);
        assert!(
            local_res
                .errors
                .iter()
                .any(|e| e.contains("requires apiVersion 2")),
            "adjacent local manifest must produce hard error: {local_res:?}"
        );
        assert_eq!(
            local_df.nodes[0]
                .output_types
                .get("status")
                .map(String::as_str),
            Some("std/core/v1/String"),
            "port contracts must still be injected alongside config_schema error"
        );

        // 2. Hub manifest via `apply_manifest_contracts`.
        let manifest = NodeManifest::parse(v1_manifest_yaml).unwrap();
        let mut hub_df = dataflow(
            r#"
nodes:
  - id: hub_n
    path: target/release/dora-v1-node
    outputs: [status]
"#,
        );
        let mut hub_res = InjectionResult::default();
        apply_manifest_contracts(
            &mut hub_df.nodes[0],
            &manifest,
            "dora-rs/dora-v1-node@0.1.0",
            &registry,
            &mut hub_res,
        );
        assert!(
            hub_res
                .errors
                .iter()
                .any(|e| e.contains("requires apiVersion 2")),
            "hub manifest must produce hard error: {hub_res:?}"
        );

        // 3. Plain `git:` node post-clone via `validate_cloned_git_node_config`.
        let git_df = dataflow(
            r#"
nodes:
  - id: git_n
    git: https://example.com/repo.git
    path: target/release/dora-v1-node
"#,
        );
        let git_node = git_df
            .resolve_aliases_and_set_defaults()
            .unwrap()
            .remove(&"git_n".parse().unwrap())
            .unwrap();
        let git_err = validate_cloned_git_node_config(&git_node, tmp.path())
            .unwrap_err()
            .to_string();
        assert!(
            git_err.contains("requires apiVersion 2"),
            "git manifest must produce hard error: {git_err}"
        );
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn unrelated_manifest_warning_does_not_skip_config_schema_enforcement() {
        // Manifest has an unknown output type URN (normally a warning that
        // skips port-contract injection) AND a `config_schema` requiring
        // `device`. The missing `device` must still be a hard error.
        let manifest_yaml = r#"
apiVersion: 2
namespace: dora-rs
name: dora-warn-node
runtime: rust
entrypoint: target/release/dora-warn-node
outputs:
  status:
    type: custom/unknown/v1/Foo
config_schema:
  type: object
  required: [device]
  properties:
    device:
      type: string
"#;
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(tmp.path(), manifest_yaml);
        let mut registry = TypeRegistry::new();

        // 1. Adjacent local manifest.
        let mut local_df = dataflow(
            r#"
nodes:
  - id: local_n
    path: target/release/dora-warn-node
    outputs: [status]
"#,
        );
        let local_res = inject_adjacent_manifests(&mut local_df, tmp.path(), &mut registry);
        assert!(
            local_res
                .warnings
                .iter()
                .any(|w| w.contains("contracts not injected")),
            "expected warning for unknown output type: {local_res:?}"
        );
        assert!(
            local_res.errors.iter().any(|e| e.contains("device")),
            "missing required config key must still fail hard: {local_res:?}"
        );

        // 2. Hub manifest via `apply_manifest_contracts`.
        let manifest = NodeManifest::parse(manifest_yaml).unwrap();
        let mut hub_df = dataflow(
            r#"
nodes:
  - id: hub_n
    path: target/release/dora-warn-node
    outputs: [status]
"#,
        );
        let mut hub_res = InjectionResult::default();
        apply_manifest_contracts(
            &mut hub_df.nodes[0],
            &manifest,
            "dora-rs/dora-warn-node@0.1.0",
            &registry,
            &mut hub_res,
        );
        assert!(
            hub_res
                .warnings
                .iter()
                .any(|w| w.contains("contracts not injected")),
            "expected warning for unknown output type: {hub_res:?}"
        );
        assert!(
            hub_res.errors.iter().any(|e| e.contains("device")),
            "hub manifest must still enforce config_schema hard error: {hub_res:?}"
        );
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn git_node_config_schema_survives_build_dataflow_nodes_wire_roundtrip() {
        use crate::descriptor::DescriptorExt;
        use dora_message::{
            BuildId, SessionId,
            coordinator_to_daemon::{BuildDataflowNodes, DaemonCoordinatorEvent},
            id::NodeId,
        };
        use std::collections::{BTreeMap, BTreeSet};

        let manifest_yaml = r#"
apiVersion: 2
namespace: dora-rs
name: dora-git-probe
runtime: rust
entrypoint: target/release/dora-git-probe
config_schema:
  type: object
  required: [rate_hz]
  properties:
    rate_hz:
      type: integer
"#;
        let tmp = tempfile::tempdir().unwrap();
        write_manifest(tmp.path(), manifest_yaml);
        let probe_id: NodeId = "probe".to_string().into();
        let ts = crate::uhlc::HLC::default().new_timestamp();

        // 1. Valid config must PASS post-clone validation after going through
        //    BuildDataflowNodes coordinator->daemon wire serialization (NOT
        //    falsely fail against `{}`).
        let valid_df = dataflow(
            r#"
nodes:
  - id: probe
    git: https://example.com/repo.git
    path: target/release/dora-git-probe
    config:
      rate_hz: 10
"#,
        );
        let valid_build = BuildDataflowNodes {
            build_id: BuildId::generate(),
            session_id: SessionId::generate(),
            local_working_dir: None,
            git_sources: BTreeMap::new(),
            prev_git_sources: BTreeMap::new(),
            dataflow_descriptor: valid_df,
            nodes_on_machine: BTreeSet::from([probe_id.clone()]),
            uv: false,
        };
        let bytes = valid_build.encode_timestamped_event(ts, true).unwrap();
        let decoded = BuildDataflowNodes::decode_timestamped_event(&bytes).unwrap();
        let DaemonCoordinatorEvent::Build(decoded_build) = decoded.inner else {
            panic!("expected Build event");
        };
        let resolved = decoded_build
            .dataflow_descriptor
            .resolve_aliases_and_set_defaults()
            .unwrap()
            .remove(&probe_id)
            .unwrap();
        validate_cloned_git_node_config(&resolved, tmp.path())
            .expect("valid git node config must pass after BuildDataflowNodes roundtrip");

        // 2. Invalid config must FAIL post-clone validation after the same
        //    coordinator->daemon wire roundtrip.
        let invalid_df = dataflow(
            r#"
nodes:
  - id: probe
    git: https://example.com/repo.git
    path: target/release/dora-git-probe
    config:
      rate_hz: "not-an-integer"
"#,
        );
        let invalid_build = BuildDataflowNodes {
            build_id: BuildId::generate(),
            session_id: SessionId::generate(),
            local_working_dir: None,
            git_sources: BTreeMap::new(),
            prev_git_sources: BTreeMap::new(),
            dataflow_descriptor: invalid_df,
            nodes_on_machine: BTreeSet::from([probe_id.clone()]),
            uv: false,
        };
        let bytes = invalid_build.encode_timestamped_event(ts, true).unwrap();
        let decoded = BuildDataflowNodes::decode_timestamped_event(&bytes).unwrap();
        let DaemonCoordinatorEvent::Build(decoded_build) = decoded.inner else {
            panic!("expected Build event");
        };
        let resolved = decoded_build
            .dataflow_descriptor
            .resolve_aliases_and_set_defaults()
            .unwrap()
            .remove(&probe_id)
            .unwrap();
        let err = validate_cloned_git_node_config(&resolved, tmp.path())
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("/rate_hz"),
            "invalid git node config must fail schema check after roundtrip: {err}"
        );
    }

    #[test]
    fn shipped_tensor_and_tensor_batch_short_name_admitted() {
        let tmp = tempfile::tempdir().unwrap();
        let manifest = r#"
apiVersion: 1
name: producer
namespace: acme
runtime: rust
entrypoint: target/release/producer
outputs:
  out:
    type: acme/ml/v1/TensorBatch
types:
  acme/ml/v1/Tensor:
    arrow: Struct
    fields:
      - name: data
        type: LargeBinary
  acme/ml/v1/TensorBatch:
    arrow: Struct
    fields:
      - name: items
        type: List<Tensor>
"#;
        write_manifest(&tmp.path().join("producer"), manifest);
        let mut df = dataflow(
            r#"
nodes:
  - id: producer
    path: producer/target/release/producer
    outputs: [out]
"#,
        );
        let mut registry = TypeRegistry::new();
        let result = inject_adjacent_manifests(&mut df, tmp.path(), &mut registry);
        assert!(
            result.warnings.is_empty(),
            "unexpected warnings: {:?}",
            result.warnings
        );
        assert_eq!(result.notes.len(), 1, "{result:?}");
        assert!(registry.resolve("acme/ml/v1/TensorBatch").is_some());
        assert!(registry.schema_for_urn("acme/ml/v1/TensorBatch").is_some());
    }
}
