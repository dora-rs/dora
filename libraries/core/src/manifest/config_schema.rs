//! JSON Schema validation for a node's `config:` block declared in
//! `dora-node.yml`'s `config_schema` field.
//!
//! Backed by the [`boon`] crate behind the optional `config-schema` feature
//! enabled only by `dora-cli` (kept out of node builds).
//!
//! Security properties:
//! - External `$ref` targets (anything other than local `#/...` fragments) are
//!   rejected both by the structural precheck and by a custom `NoExternalRefs`
//!   [`boon::UrlLoader`] (which blocks `file://`, `http://`, `https://`, etc.
//!   when compiling from `mem:///config_schema.json`).
//! - Schema node count, nesting depth, and unguarded self-referencing `$ref`
//!   cycles are bounded before compilation, and `boon` uses Rust's linear-time
//!   `regex` crate so a hostile third-party manifest cannot hang `dora validate`
//!   or `dora build`.
//! - Validation error messages are built strictly from the error kind and the
//!   JSON Pointer path — never from `ValidationError::to_string()` or the
//!   config instance value — so secrets in `config:` never leak into logs.

use std::collections::{HashMap, HashSet};

use dora_message::descriptor::NodeUserConfig;
use serde_json::Value;

use super::validate::sanitize;

/// Maximum JSON values allowed in a single `config_schema` document.
const MAX_SCHEMA_NODES: usize = 4096;
/// Maximum nesting depth allowed in a `config_schema` document.
const MAX_SCHEMA_DEPTH: usize = 64;
/// Maximum combined `$ref` + subschema evaluation nesting depth allowed from
/// any subschema, preventing both long `$ref` chains (`a0 -> a1 -> ... -> a1900`)
/// and nested combinators (`not`/`allOf` inside each `$defs` hop) from
/// overflowing worker thread stacks during compilation.
const MAX_REF_CHAIN_DEPTH: usize = 128;
/// Stack size for the dedicated thread that runs `boon` schema compilation and
/// validation, isolating callers on small (e.g. 2 MiB tokio worker) stacks.
#[cfg(feature = "config-schema")]
const VALIDATION_THREAD_STACK_BYTES: usize = 16 * 1024 * 1024;
/// Maximum number of validation errors reported for a single node config.
#[cfg(feature = "config-schema")]
const MAX_VALIDATION_ERRORS: usize = 32;
/// Synthetic in-memory URL used as the base URI when compiling `config_schema`
/// so relative references never resolve against the local filesystem.
#[cfg(feature = "config-schema")]
const SCHEMA_MEM_URL: &str = "mem:///config_schema.json";

/// Validate that `schema` is a well-formed, bounded, self-contained JSON Schema
/// (object or boolean, local `#/...` refs only, no unguarded `$ref` cycles).
///
/// Returns a list of human-readable problem descriptions; empty means valid.
pub fn validate_schema_definition(schema: &Value) -> Vec<String> {
    #[allow(unused_mut)]
    let mut errors = precheck_schema(schema);
    if !errors.is_empty() {
        return errors;
    }

    #[cfg(feature = "config-schema")]
    {
        let schema_owned = schema.clone();
        match run_on_validation_thread(move || {
            compile_schema(&schema_owned)
                .map(|_| ())
                .map_err(|e| format_compile_error(&e))
        }) {
            Ok(Ok(())) => {}
            Ok(Err(msg)) => errors.push(msg),
            Err(msg) => errors.push(msg),
        }
    }

    errors
}

/// Validate an optional [`NodeUserConfig`] against a manifest's `config_schema`.
///
/// - An omitted `config:` block (`None`) is validated as `{}` (not `null`), so
///   schemas with `required` keys catch missing config while schemas with only
///   optional properties pass.
/// - A `config:` block containing YAML constructs that JSON cannot represent
///   (`.inf`, `.nan`, custom tags, non-string map keys) is reported as an error
///   rather than skipped.
pub fn validate_user_config(schema: &Value, config: Option<&NodeUserConfig>) -> Vec<String> {
    let instance = match config {
        Some(cfg) => match cfg.to_json() {
            Ok(json) => json,
            Err(err) => return vec![sanitize(&err.to_string())],
        },
        None => Value::Object(serde_json::Map::new()),
    };
    validate_value(schema, &instance)
}

/// Validate a JSON `instance` against `schema`.
///
/// Error messages are constructed purely from the JSON Pointer path and error
/// kind — never including the config value itself.
pub fn validate_value(schema: &Value, instance: &Value) -> Vec<String> {
    let precheck = precheck_schema(schema);
    if !precheck.is_empty() {
        return precheck;
    }

    #[cfg(feature = "config-schema")]
    {
        let schema_owned = schema.clone();
        let instance_owned = instance.clone();
        match run_on_validation_thread(move || {
            let (schemas, sch_index) = match compile_schema(&schema_owned) {
                Ok(compiled) => compiled,
                Err(err) => return vec![format_compile_error(&err)],
            };
            let Err(err) = schemas.validate(&instance_owned, sch_index) else {
                return Vec::new();
            };
            let mut out = Vec::new();
            collect_validation_errors(&err, &mut out);
            out
        }) {
            Ok(errs) => errs,
            Err(msg) => vec![msg],
        }
    }

    #[cfg(not(feature = "config-schema"))]
    {
        let _ = instance;
        Vec::new()
    }
}

/// A [`boon::UrlLoader`] that refuses every external URL (including `file://`,
/// `http://`, and `https://`) so schema compilation never touches the local
/// filesystem or network. Standard JSON Schema metaschemas bundled in `boon`
/// are still resolved internally before the loader is consulted.
#[cfg(feature = "config-schema")]
struct NoExternalRefs;

#[cfg(feature = "config-schema")]
impl boon::UrlLoader for NoExternalRefs {
    fn load(&self, url: &str) -> Result<Value, Box<dyn std::error::Error>> {
        Err(format!(
            "external schema reference `{}` is not allowed",
            sanitize(url)
        )
        .into())
    }
}

#[cfg(feature = "config-schema")]
fn run_on_validation_thread<T: Send + 'static>(
    f: impl FnOnce() -> T + Send + 'static,
) -> Result<T, String> {
    let handle = std::thread::Builder::new()
        .name("dora-config-schema".into())
        .stack_size(VALIDATION_THREAD_STACK_BYTES)
        .spawn(f)
        .map_err(|err| format!("failed to spawn config_schema validation thread: {err}"))?;
    handle
        .join()
        .map_err(|_| "config_schema validation aborted unexpectedly".to_owned())
}

#[cfg(feature = "config-schema")]
fn compile_schema(
    schema: &Value,
) -> Result<(boon::Schemas, boon::SchemaIndex), Box<boon::CompileError>> {
    let mut schemas = boon::Schemas::new();
    let mut compiler = boon::Compiler::new();
    compiler.set_default_draft(boon::Draft::V2020_12);
    compiler.use_loader(Box::new(NoExternalRefs));
    compiler
        .add_resource(SCHEMA_MEM_URL, schema.clone())
        .map_err(Box::new)?;
    let idx = compiler
        .compile(SCHEMA_MEM_URL, &mut schemas)
        .map_err(Box::new)?;
    Ok((schemas, idx))
}

/// Fast O(N) structural guards run before compiling with `boon`:
/// - root must be an object or boolean;
/// - bounded node count and nesting depth across the whole JSON document;
/// - schema-position-aware local-fragment `$ref` / `$dynamicRef` /
///   `$recursiveRef` check (non-schema positions such as `properties` keys,
///   `const`, `enum`, `default`, and `examples` are never mistaken for refs);
/// - no unguarded same-instance `$ref` cycles (such as `{"$ref": "#"}` or a
///   self-referencing `oneOf`/`anyOf`/`allOf` that never descends into an
///   object property or array item);
/// - bounded acyclic `$ref` chain depth (`MAX_REF_CHAIN_DEPTH`) so an
///   adversarial chain like `a0 -> a1 -> ... -> a2000` cannot overflow a small
///   tokio worker thread stack during `boon` compilation.
fn precheck_schema(schema: &Value) -> Vec<String> {
    let mut errors = Vec::new();
    if !schema.is_object() && !schema.is_boolean() {
        errors.push("config_schema must be a JSON object or boolean".into());
        return errors;
    }

    let mut nodes = 0usize;
    let mut subschemas = Vec::new();
    let mut anchors: HashMap<&str, &Value> = HashMap::new();
    walk_subschema(
        schema,
        0,
        &mut nodes,
        &mut subschemas,
        &mut anchors,
        &mut errors,
    );
    if !errors.is_empty() {
        return errors;
    }

    // Reject unresolvable local `#/...` JSON pointers (unless the schema
    // defines a nested `$id` sub-resource) so unusual encodings cannot bypass
    // the cycle and depth checks below.
    let has_nested_id = subschemas.iter().skip(1).any(|sub| {
        sub.as_object()
            .is_some_and(|map| map.contains_key("$id") || map.contains_key("id"))
    });
    if !has_nested_id {
        for node in &subschemas {
            if let Some(map) = node.as_object() {
                for ref_kw in ["$ref", "$dynamicRef", "$recursiveRef"] {
                    if let Some(target_str) = map.get(ref_kw).and_then(Value::as_str)
                        && target_str.starts_with("#/")
                        && resolve_local_ref(schema, &anchors, target_str).is_none()
                    {
                        errors.push(format!(
                            "config_schema `{ref_kw}` target `{}` could not be resolved",
                            sanitize(target_str)
                        ));
                        return errors;
                    }
                }
            }
        }
    }

    // Reject deep `$ref` + combinator nesting chains FIRST so neither
    // `has_unguarded_cycle` nor `boon` can recurse thousands of frames deep on
    // a 2 MiB tokio worker stack. Valid recursive schemas pass through
    // `visiting` and terminate without adding unbounded acyclic chain depth.
    let mut depth_memo: HashMap<*const Value, usize> = HashMap::new();
    let mut chain_visiting: HashSet<*const Value> = HashSet::new();
    for node in &subschemas {
        if ref_chain_exceeds_limit(
            schema,
            node,
            &anchors,
            0,
            &mut chain_visiting,
            &mut depth_memo,
        ) {
            errors.push(format!(
                "config_schema exceeds maximum `$ref` chain depth ({MAX_REF_CHAIN_DEPTH})"
            ));
            return errors;
        }
    }

    // Reject unguarded same-instance `$ref` cycles in linear O(V + E) time
    // (safe to recurse now that max ref+combinator depth is bounded to
    // `MAX_REF_CHAIN_DEPTH`).
    let mut safe: HashSet<*const Value> = HashSet::new();
    let mut visiting: HashSet<*const Value> = HashSet::new();
    for node in &subschemas {
        if has_unguarded_cycle(schema, node, &anchors, &mut visiting, &mut safe) {
            errors.push(
                "config_schema contains an unguarded recursive `$ref` cycle \
                 (a `$ref` cycle must pass through a property or array item)"
                    .into(),
            );
            return errors;
        }
    }

    errors
}

/// Walk opaque JSON data (such as `const`, `enum`, `default`, `examples`, or
/// unknown annotations) to enforce size and nesting limits without treating
/// arbitrary object keys like `"$ref"` as schema keywords.
fn walk_data_limits(value: &Value, depth: usize, nodes: &mut usize, errors: &mut Vec<String>) {
    if !errors.is_empty() {
        return;
    }
    if depth > MAX_SCHEMA_DEPTH {
        errors.push(format!(
            "config_schema exceeds maximum nesting depth ({MAX_SCHEMA_DEPTH})"
        ));
        return;
    }
    *nodes += 1;
    if *nodes > MAX_SCHEMA_NODES {
        errors.push(format!(
            "config_schema exceeds maximum size ({MAX_SCHEMA_NODES} JSON values)"
        ));
        return;
    }

    match value {
        Value::Object(map) => {
            for child in map.values() {
                walk_data_limits(child, depth + 1, nodes, errors);
                if !errors.is_empty() {
                    return;
                }
            }
        }
        Value::Array(items) => {
            for item in items {
                walk_data_limits(item, depth + 1, nodes, errors);
                if !errors.is_empty() {
                    return;
                }
            }
        }
        _ => {}
    }
}

/// Walk a value that is in a JSON Schema subschema position.
fn walk_subschema<'a>(
    value: &'a Value,
    depth: usize,
    nodes: &mut usize,
    subschemas: &mut Vec<&'a Value>,
    anchors: &mut HashMap<&'a str, &'a Value>,
    errors: &mut Vec<String>,
) {
    if !errors.is_empty() {
        return;
    }
    if depth > MAX_SCHEMA_DEPTH {
        errors.push(format!(
            "config_schema exceeds maximum nesting depth ({MAX_SCHEMA_DEPTH})"
        ));
        return;
    }
    *nodes += 1;
    if *nodes > MAX_SCHEMA_NODES {
        errors.push(format!(
            "config_schema exceeds maximum size ({MAX_SCHEMA_NODES} JSON values)"
        ));
        return;
    }

    let Some(map) = value.as_object() else {
        // Boolean schemas and malformed non-object subschemas (which `boon`
        // will reject during compilation) still have their subtree bounded.
        if let Value::Array(items) = value {
            for item in items {
                walk_data_limits(item, depth + 1, nodes, errors);
                if !errors.is_empty() {
                    return;
                }
            }
        }
        return;
    };

    subschemas.push(value);

    for anchor_kw in ["$anchor", "$dynamicAnchor"] {
        if let Some(name) = map.get(anchor_kw).and_then(Value::as_str) {
            anchors.entry(name).or_insert(value);
        }
    }

    for ref_kw in ["$ref", "$dynamicRef", "$recursiveRef"] {
        if let Some(ref_val) = map.get(ref_kw) {
            match ref_val.as_str() {
                Some(target) if target.starts_with('#') => {}
                Some(_) => {
                    errors.push(format!(
                        "config_schema `{ref_kw}` must be a local fragment (`#`, `#/...`, or `#anchor`); \
                         external references are not allowed"
                    ));
                    return;
                }
                None => {
                    errors.push(format!("config_schema `{ref_kw}` must be a string"));
                    return;
                }
            }
        }
    }

    for (key, child) in map {
        match key.as_str() {
            // Single-subschema keywords.
            "additionalProperties"
            | "additionalItems"
            | "contains"
            | "propertyNames"
            | "unevaluatedItems"
            | "unevaluatedProperties"
            | "not"
            | "if"
            | "then"
            | "else"
            | "contentSchema" => {
                walk_subschema(child, depth + 1, nodes, subschemas, anchors, errors);
            }
            // `items` is a single subschema in Draft 2020-12 or an array of
            // subschemas in Draft-07.
            "items" => match child {
                Value::Array(items) => {
                    walk_subschema_array(items, depth + 1, nodes, subschemas, anchors, errors);
                }
                _ => {
                    walk_subschema(child, depth + 1, nodes, subschemas, anchors, errors);
                }
            },
            // Array-of-subschemas keywords.
            "allOf" | "anyOf" | "oneOf" | "prefixItems" => match child {
                Value::Array(items) => {
                    walk_subschema_array(items, depth + 1, nodes, subschemas, anchors, errors);
                }
                _ => walk_data_limits(child, depth + 1, nodes, errors),
            },
            // Map of arbitrary names (which may include `"$ref"`) -> subschema.
            "properties" | "patternProperties" | "$defs" | "definitions" | "dependentSchemas" => {
                walk_subschema_map(child, depth + 1, nodes, subschemas, anchors, false, errors);
            }
            // Draft-07 `dependencies` maps property names to either a subschema
            // (object/boolean) or a property-name list (array of strings).
            "dependencies" => {
                walk_subschema_map(child, depth + 1, nodes, subschemas, anchors, true, errors);
            }
            // Non-schema keywords (`const`, `enum`, `default`, `examples`,
            // annotations, etc.): enforce size/depth limits only.
            _ => walk_data_limits(child, depth + 1, nodes, errors),
        }
        if !errors.is_empty() {
            return;
        }
    }
}

fn walk_subschema_array<'a>(
    items: &'a [Value],
    depth: usize,
    nodes: &mut usize,
    subschemas: &mut Vec<&'a Value>,
    anchors: &mut HashMap<&'a str, &'a Value>,
    errors: &mut Vec<String>,
) {
    if depth > MAX_SCHEMA_DEPTH {
        errors.push(format!(
            "config_schema exceeds maximum nesting depth ({MAX_SCHEMA_DEPTH})"
        ));
        return;
    }
    *nodes += 1;
    if *nodes > MAX_SCHEMA_NODES {
        errors.push(format!(
            "config_schema exceeds maximum size ({MAX_SCHEMA_NODES} JSON values)"
        ));
        return;
    }
    for item in items {
        walk_subschema(item, depth + 1, nodes, subschemas, anchors, errors);
        if !errors.is_empty() {
            return;
        }
    }
}

fn walk_subschema_map<'a>(
    value: &'a Value,
    depth: usize,
    nodes: &mut usize,
    subschemas: &mut Vec<&'a Value>,
    anchors: &mut HashMap<&'a str, &'a Value>,
    allow_array_values: bool,
    errors: &mut Vec<String>,
) {
    if depth > MAX_SCHEMA_DEPTH {
        errors.push(format!(
            "config_schema exceeds maximum nesting depth ({MAX_SCHEMA_DEPTH})"
        ));
        return;
    }
    let Some(map) = value.as_object() else {
        walk_data_limits(value, depth, nodes, errors);
        return;
    };
    *nodes += 1;
    if *nodes > MAX_SCHEMA_NODES {
        errors.push(format!(
            "config_schema exceeds maximum size ({MAX_SCHEMA_NODES} JSON values)"
        ));
        return;
    }
    for child in map.values() {
        if allow_array_values && child.is_array() {
            walk_data_limits(child, depth + 1, nodes, errors);
        } else {
            walk_subschema(child, depth + 1, nodes, subschemas, anchors, errors);
        }
        if !errors.is_empty() {
            return;
        }
    }
}

/// Returns `true` if `node` can reach itself via `$ref`/`$dynamicRef`/
/// `$recursiveRef` and same-instance combinators (`allOf`, `anyOf`, `oneOf`,
/// `not`, `if`, `then`, `else`, `dependentSchemas`) without ever descending
/// into a child property or array element.
fn has_unguarded_cycle(
    root: &Value,
    node: &Value,
    anchors: &HashMap<&str, &Value>,
    visiting: &mut HashSet<*const Value>,
    safe: &mut HashSet<*const Value>,
) -> bool {
    let ptr = std::ptr::from_ref(node);
    if safe.contains(&ptr) {
        return false;
    }
    if !visiting.insert(ptr) {
        return true;
    }

    let mut cyclic = false;
    if let Some(map) = node.as_object() {
        for ref_kw in ["$ref", "$dynamicRef", "$recursiveRef"] {
            if let Some(target_str) = map.get(ref_kw).and_then(Value::as_str)
                && let Some(target) = resolve_local_ref(root, anchors, target_str)
                && has_unguarded_cycle(root, target, anchors, visiting, safe)
            {
                cyclic = true;
                break;
            }
        }

        if !cyclic {
            for kw in ["allOf", "anyOf", "oneOf"] {
                if let Some(branches) = map.get(kw).and_then(Value::as_array) {
                    for branch in branches {
                        if has_unguarded_cycle(root, branch, anchors, visiting, safe) {
                            cyclic = true;
                            break;
                        }
                    }
                }
                if cyclic {
                    break;
                }
            }
        }

        if !cyclic {
            for kw in ["not", "if", "then", "else"] {
                if let Some(sub) = map.get(kw)
                    && has_unguarded_cycle(root, sub, anchors, visiting, safe)
                {
                    cyclic = true;
                    break;
                }
            }
        }

        if !cyclic && let Some(dep_schemas) = map.get("dependentSchemas").and_then(Value::as_object)
        {
            for sub in dep_schemas.values() {
                if has_unguarded_cycle(root, sub, anchors, visiting, safe) {
                    cyclic = true;
                    break;
                }
            }
        }
    }

    visiting.remove(&ptr);
    if !cyclic {
        safe.insert(ptr);
    }
    cyclic
}

/// Returns `true` if `node` can reach an acyclic `$ref` + subschema nesting
/// depth exceeding [`MAX_REF_CHAIN_DEPTH`] (counting both `$ref` hops and
/// nested combinator/property/item descents so nesting between hops cannot
/// multiply past the bound).
fn ref_chain_exceeds_limit(
    root: &Value,
    node: &Value,
    anchors: &HashMap<&str, &Value>,
    current_depth: usize,
    visiting: &mut HashSet<*const Value>,
    memo: &mut HashMap<*const Value, usize>,
) -> bool {
    if current_depth > MAX_REF_CHAIN_DEPTH {
        return true;
    }
    let ptr = std::ptr::from_ref(node);
    if let Some(&tail_depth) = memo.get(&ptr) {
        return current_depth.saturating_add(tail_depth) > MAX_REF_CHAIN_DEPTH;
    }
    if !visiting.insert(ptr) {
        // Guarded recursive cycle (e.g. tree node referencing itself through
        // `properties`/`items`): does not add unbounded acyclic chain depth.
        return false;
    }

    let mut max_tail = 0usize;
    let mut exceeded = false;
    if let Some(map) = node.as_object() {
        for ref_kw in ["$ref", "$dynamicRef", "$recursiveRef"] {
            if let Some(target_str) = map.get(ref_kw).and_then(Value::as_str)
                && let Some(target) = resolve_local_ref(root, anchors, target_str)
            {
                if ref_chain_exceeds_limit(root, target, anchors, current_depth + 1, visiting, memo)
                {
                    exceeded = true;
                    break;
                }
                let child_tail = memo.get(&std::ptr::from_ref(target)).copied().unwrap_or(0);
                max_tail = max_tail.max(child_tail.saturating_add(1));
            }
        }

        if !exceeded {
            for (key, child) in map {
                let mut check_child = |sub: &Value| -> bool {
                    if ref_chain_exceeds_limit(
                        root,
                        sub,
                        anchors,
                        current_depth + 1,
                        visiting,
                        memo,
                    ) {
                        return true;
                    }
                    let child_tail = memo.get(&std::ptr::from_ref(sub)).copied().unwrap_or(0);
                    max_tail = max_tail.max(child_tail.saturating_add(1));
                    false
                };
                match key.as_str() {
                    "additionalProperties"
                    | "additionalItems"
                    | "contains"
                    | "propertyNames"
                    | "unevaluatedItems"
                    | "unevaluatedProperties"
                    | "not"
                    | "if"
                    | "then"
                    | "else"
                    | "contentSchema" => {
                        if check_child(child) {
                            exceeded = true;
                            break;
                        }
                    }
                    "items" => match child {
                        Value::Array(items) => {
                            if items.iter().any(&mut check_child) {
                                exceeded = true;
                                break;
                            }
                        }
                        _ => {
                            if check_child(child) {
                                exceeded = true;
                                break;
                            }
                        }
                    },
                    "allOf" | "anyOf" | "oneOf" | "prefixItems" => {
                        if let Some(items) = child.as_array()
                            && items.iter().any(&mut check_child)
                        {
                            exceeded = true;
                            break;
                        }
                    }
                    // Note: `$defs` and `definitions` are not evaluated in-place
                    // (only when reached via `$ref`); each definition is still
                    // checked independently as a root in `precheck_schema`.
                    "properties" | "patternProperties" | "dependentSchemas" => {
                        if let Some(submap) = child.as_object()
                            && submap.values().any(&mut check_child)
                        {
                            exceeded = true;
                            break;
                        }
                    }
                    "dependencies" => {
                        if let Some(submap) = child.as_object()
                            && submap
                                .values()
                                .filter(|v| !v.is_array())
                                .any(&mut check_child)
                        {
                            exceeded = true;
                            break;
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    visiting.remove(&ptr);
    if !exceeded {
        memo.insert(ptr, max_tail);
    }
    exceeded
}

/// Percent-decode an RFC 3986 URI fragment (e.g. `#/%24defs/a1` -> `/$defs/a1`)
/// so `resolve_local_ref` matches `boon`'s fragment resolution.
fn percent_decode_fragment(input: &str) -> Option<String> {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            if i + 2 >= bytes.len() {
                return None;
            }
            let hi = (bytes[i + 1] as char).to_digit(16)?;
            let lo = (bytes[i + 2] as char).to_digit(16)?;
            out.push(((hi << 4) | lo) as u8);
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    String::from_utf8(out).ok()
}

fn resolve_local_ref<'a>(
    root: &'a Value,
    anchors: &HashMap<&str, &'a Value>,
    ref_str: &str,
) -> Option<&'a Value> {
    if ref_str == "#" {
        return Some(root);
    }
    if let Some(raw_fragment) = ref_str.strip_prefix('#') {
        let decoded = percent_decode_fragment(raw_fragment)?;
        if decoded.starts_with('/') {
            return root.pointer(&decoded);
        }
        return anchors.get(decoded.as_str()).copied();
    }
    None
}

#[cfg(feature = "config-schema")]
fn format_pointer(loc: &boon::InstanceLocation<'_>) -> String {
    let s = loc.to_string();
    if s.is_empty() {
        "/".to_string()
    } else {
        sanitize(&s)
    }
}

#[cfg(feature = "config-schema")]
fn format_compile_error(error: &boon::CompileError) -> String {
    format!("invalid JSON Schema: {}", sanitize(&error.to_string()))
}

#[cfg(feature = "config-schema")]
fn collect_validation_errors(error: &boon::ValidationError<'_, '_>, out: &mut Vec<String>) {
    use boon::ErrorKind as K;

    if out.len() > MAX_VALIDATION_ERRORS {
        return;
    }

    let is_wrapper = matches!(
        error.kind,
        K::Schema { .. } | K::Group | K::Reference { .. } | K::AllOf
    );
    if is_wrapper && !error.causes.is_empty() {
        for cause in &error.causes {
            collect_validation_errors(cause, out);
            if out.len() > MAX_VALIDATION_ERRORS {
                return;
            }
        }
        return;
    }

    if out.len() == MAX_VALIDATION_ERRORS {
        out.push(format!(
            "... truncated after {MAX_VALIDATION_ERRORS} config schema errors"
        ));
        return;
    }

    out.push(format_validation_error(error));
}

/// Format a validation error using ONLY the instance JSON Pointer and the
/// error kind (schema constraint), never the config value itself.
#[cfg(feature = "config-schema")]
fn format_validation_error(error: &boon::ValidationError<'_, '_>) -> String {
    let path = format_pointer(&error.instance_location);
    format!("{path}: {}", describe_kind(&error.kind))
}

#[cfg(feature = "config-schema")]
fn describe_kind(kind: &boon::ErrorKind<'_, '_>) -> String {
    use boon::ErrorKind as K;
    match kind {
        K::AdditionalItems { got } => {
            format!("array has {got} unexpected additional item(s)")
        }
        K::AdditionalProperties { got } => {
            let names: Vec<String> = got.iter().take(8).map(|k| sanitize(k)).collect();
            let suffix = if got.len() > 8 { ", ..." } else { "" };
            format!(
                "unexpected additional property(ies): {}{suffix}",
                names.join(", ")
            )
        }
        K::AnyOf => "value does not match any schema in `anyOf`".into(),
        K::AllOf => "value does not match all schemas in `allOf`".into(),
        K::OneOf(None) => "value does not match any schema in `oneOf`".into(),
        K::OneOf(Some(_)) => "value matches more than one schema in `oneOf`".into(),
        K::Const { .. } => "value does not match expected `const`".into(),
        K::Contains => "array does not contain a matching item for `contains`".into(),
        K::ContentEncoding { want, .. } => {
            format!("value does not match contentEncoding `{}`", sanitize(want))
        }
        K::ContentMediaType { want, .. } => {
            format!("value does not match contentMediaType `{}`", sanitize(want))
        }
        K::ContentSchema => "decoded content does not match `contentSchema`".into(),
        K::Dependency { prop, missing } | K::DependentRequired { prop, missing } => {
            let names: Vec<String> = missing.iter().take(8).map(|k| sanitize(k)).collect();
            let suffix = if missing.len() > 8 { ", ..." } else { "" };
            format!(
                "property `{}` requires property(ies): {}{suffix}",
                sanitize(prop),
                names.join(", ")
            )
        }
        K::Enum { .. } => "value is not one of the allowed `enum` values".into(),
        K::ExclusiveMaximum { want, .. } => format!("value must be < {want}"),
        K::ExclusiveMinimum { want, .. } => format!("value must be > {want}"),
        K::FalseSchema => "value is disallowed by schema".into(),
        K::Format { want, .. } => format!("value does not match format `{}`", sanitize(want)),
        K::MaxContains { want, .. } => {
            format!("array has more matching items than `maxContains` ({want})")
        }
        K::MaxItems { want, .. } => format!("array must have at most {want} item(s)"),
        K::Maximum { want, .. } => format!("value must be <= {want}"),
        K::MaxLength { want, .. } => format!("string length must be at most {want}"),
        K::MaxProperties { want, .. } => {
            format!("object must have at most {want} property(ies)")
        }
        K::MinContains { want, .. } => {
            format!("array must have at least {want} matching item(s) for `minContains`")
        }
        K::MinItems { want, .. } => format!("array must have at least {want} item(s)"),
        K::Minimum { want, .. } => format!("value must be >= {want}"),
        K::MinLength { want, .. } => format!("string length must be at least {want}"),
        K::MinProperties { want, .. } => {
            format!("object must have at least {want} property(ies)")
        }
        K::MultipleOf { want, .. } => format!("value must be a multiple of {want}"),
        K::Not => "value must not match the disallowed `not` subschema".into(),
        K::Pattern { want, .. } => {
            let pat = sanitize(want);
            format!("string does not match pattern `{pat}`")
        }
        K::PropertyName { .. } => "object contains a property name failing `propertyNames`".into(),
        K::Required { want } => {
            if want.len() == 1 {
                format!("missing required property `{}`", sanitize(want[0]))
            } else {
                let names: Vec<String> = want
                    .iter()
                    .take(8)
                    .map(|k| format!("`{}`", sanitize(k)))
                    .collect();
                let suffix = if want.len() > 8 { ", ..." } else { "" };
                format!("missing required properties {}{suffix}", names.join(", "))
            }
        }
        K::Type { want, .. } => {
            let list: Vec<String> = want.iter().map(|t| format!("`{t}`")).collect();
            if list.len() == 1 {
                format!("invalid type (expected {})", list[0])
            } else {
                format!("invalid type (expected one of {})", list.join(", "))
            }
        }
        K::UniqueItems { .. } => "array items must be unique".into(),
        K::RefCycle { .. } => "schema contains a recursive `$ref` cycle".into(),
        K::Reference { .. } | K::Schema { .. } | K::Group => "value does not match schema".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn rejects_external_ref_and_unguarded_cycles() {
        let external = json!({"$ref": "https://example.com/schema.json"});
        let errs = validate_schema_definition(&external);
        assert!(!errs.is_empty(), "external $ref must be rejected");
        assert!(errs[0].contains("local fragment"), "{errs:?}");

        let file_ref = json!({"$ref": "file:///etc/passwd"});
        let errs = validate_schema_definition(&file_ref);
        assert!(!errs.is_empty(), "file:/// $ref must be rejected");
        assert!(errs[0].contains("local fragment"), "{errs:?}");

        let self_ref = json!({"$ref": "#"});
        let errs = validate_schema_definition(&self_ref);
        assert!(!errs.is_empty(), "direct self $ref must be rejected");
        assert!(errs[0].contains("cycle"), "{errs:?}");

        // Exact adversarial schema from PR #4557 review #1: 4-way branching
        // self-referencing oneOf that would blow up exponentially without
        // cycle rejection.
        let one_of_bomb = json!({
            "$defs": {
                "a": {
                    "oneOf": [
                        {"$ref": "#/$defs/a"},
                        {"$ref": "#/$defs/a"},
                        {"$ref": "#/$defs/a"},
                        {"$ref": "#/$defs/a"}
                    ]
                }
            },
            "$ref": "#/$defs/a"
        });
        let start = std::time::Instant::now();
        let errs = validate_schema_definition(&one_of_bomb);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(1),
            "cycle rejection must be instantaneous"
        );
        assert!(!errs.is_empty(), "self-referencing oneOf must be rejected");
        assert!(errs[0].contains("cycle"), "{errs:?}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn no_external_refs_loader_blocks_file_url_even_when_target_exists() {
        let dir = tempfile::tempdir().unwrap();
        let target = dir.path().join("external.json");
        std::fs::write(&target, r#"{"type": "string"}"#).unwrap();
        let file_url = format!("file://{}", target.display());

        // Exercise `compile_schema` directly (bypassing `precheck_schema`) to
        // prove `boon`'s `NoExternalRefs` UrlLoader itself blocks `file:///`
        // loads rather than falling back to `boon::FileLoader`.
        let schema = json!({"$ref": file_url});
        let err = compile_schema(&schema)
            .err()
            .expect("NoExternalRefs must reject file:/// ref");
        let msg = format!("{err:#}");
        assert!(
            msg.contains("external schema reference"),
            "unexpected compile error for file:/// ref: {msg}"
        );
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn valid_recursive_tree_schema_is_allowed() {
        let tree = json!({
            "$defs": {
                "node": {
                    "type": "object",
                    "required": ["name"],
                    "properties": {
                        "name": {"type": "string"},
                        "children": {
                            "type": "array",
                            "items": {"$ref": "#/$defs/node"}
                        }
                    },
                    "additionalProperties": false
                }
            },
            "$ref": "#/$defs/node"
        });
        assert!(validate_schema_definition(&tree).is_empty());
        assert!(
            validate_value(
                &tree,
                &json!({"name": "root", "children": [{"name": "leaf"}]})
            )
            .is_empty()
        );
        let errs = validate_value(&tree, &json!({"name": "root", "children": [{}]}));
        assert_eq!(errs.len(), 1, "{errs:?}");
        assert!(errs[0].contains("/children/0"), "{errs:?}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn validates_full_json_schema_keywords_and_never_leaks_config_values() {
        let schema = json!({
            "type": "object",
            "required": ["device", "token", "mode", "rate_hz"],
            "additionalProperties": false,
            "properties": {
                "device": { "type": "string", "pattern": "^/dev/" },
                "token": { "type": "string", "minLength": 20, "const": "expected-secret-shape" },
                "mode": { "type": "string", "enum": ["shm", "rpmsg"] },
                "rate_hz": { "type": "integer", "minimum": 1, "multipleOf": 10 },
                "tags": { "type": "array", "uniqueItems": true, "items": { "type": "string" } }
            }
        });
        assert!(validate_schema_definition(&schema).is_empty());

        let secret = "hunter2-super-secret";
        let bad = json!({
            "device": format!("bad-{secret}"),
            "token": secret,
            "mode": secret,
            "rate_hz": 5,
            "tags": [secret, secret],
            "extra": secret
        });
        let errs = validate_value(&schema, &bad);
        assert!(
            errs.len() >= 5,
            "expected multiple violations, got: {errs:?}"
        );
        for err in &errs {
            assert!(
                !err.contains(secret),
                "error message must never leak config value: {err}"
            );
        }
        assert!(errs.iter().any(|e| e.starts_with("/device:")), "{errs:?}");
        assert!(errs.iter().any(|e| e.starts_with("/mode:")), "{errs:?}");
        assert!(errs.iter().any(|e| e.starts_with("/rate_hz:")), "{errs:?}");
        assert!(errs.iter().any(|e| e.starts_with("/tags:")), "{errs:?}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn omitted_config_validates_as_empty_object_and_non_json_yaml_is_rejected() {
        let optional_schema = json!({
            "type": "object",
            "properties": { "rate_hz": { "type": "integer" } }
        });
        assert!(validate_user_config(&optional_schema, None).is_empty());

        let required_schema = json!({
            "type": "object",
            "required": ["device"],
            "properties": { "device": { "type": "string" } }
        });
        let errs = validate_user_config(&required_schema, None);
        assert_eq!(errs.len(), 1, "{errs:?}");
        assert!(errs[0].contains("device"), "{errs:?}");

        let non_json = NodeUserConfig::from_yaml_text("{ rate_hz: .inf, secret: !tag hunter2 }")
            .expect("valid YAML");
        let errs = validate_user_config(&optional_schema, Some(&non_json));
        assert_eq!(errs.len(), 1, "{errs:?}");
        assert!(!errs[0].contains("hunter2"), "{errs:?}");
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn rejects_invalid_schema_meta_keywords() {
        let bad_schema = json!({
            "type": "object",
            "properties": {
                "rate_hz": { "type": "integer", "minimum": "not-a-number" }
            }
        });
        let errs = validate_schema_definition(&bad_schema);
        assert!(
            !errs.is_empty(),
            "malformed minimum keyword must be rejected"
        );
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn allows_ref_property_name_const_data_and_local_anchor() {
        // `"$ref"` as a property name in `properties` and inside `const` data
        // is ordinary data, not a JSON Schema `$ref` keyword.
        let prop_named_ref = json!({
            "type": "object",
            "required": ["$ref"],
            "properties": {
                "$ref": { "type": "string" },
                "example": { "const": { "$ref": "https://example.com/not-a-schema" } }
            }
        });
        assert!(
            validate_schema_definition(&prop_named_ref).is_empty(),
            "property named `$ref` and `const` data with `$ref` must be allowed"
        );
        assert!(
            validate_value(
                &prop_named_ref,
                &json!({
                    "$ref": "hello",
                    "example": { "$ref": "https://example.com/not-a-schema" }
                })
            )
            .is_empty()
        );
        let errs = validate_value(&prop_named_ref, &json!({"$ref": 123}));
        assert!(!errs.is_empty(), "type check on property `$ref` must run");

        // Local `$anchor` referenced via `#my_anchor`.
        let anchored = json!({
            "$defs": {
                "pos_int": {
                    "$anchor": "pos_int",
                    "type": "integer",
                    "minimum": 1
                }
            },
            "type": "object",
            "properties": {
                "rate_hz": { "$ref": "#pos_int" }
            }
        });
        assert!(
            validate_schema_definition(&anchored).is_empty(),
            "local `$anchor` must be allowed"
        );
        assert!(validate_value(&anchored, &json!({"rate_hz": 50})).is_empty());
        assert!(!validate_value(&anchored, &json!({"rate_hz": 0})).is_empty());
    }

    #[cfg(feature = "config-schema")]
    #[test]
    fn deep_ref_chain_is_rejected_without_stack_overflow_on_2mb_thread() {
        // Build a 1500-hop `$ref` chain inside `$defs` (fits under
        // MAX_SCHEMA_NODES=4096) and verify it fails cleanly on a 2 MiB
        // tokio-sized worker stack without overflowing.
        let mut defs = serde_json::Map::new();
        let hops = 1500usize;
        for i in 0..hops {
            let next = format!("#/$defs/a{}", i + 1);
            defs.insert(format!("a{i}"), json!({"$ref": next}));
        }
        defs.insert(format!("a{hops}"), json!({"type": "string"}));
        let chain_schema = json!({
            "$defs": defs,
            "$ref": "#/$defs/a0"
        });

        let handle = std::thread::Builder::new()
            .stack_size(2 * 1024 * 1024)
            .spawn(move || validate_schema_definition(&chain_schema))
            .expect("spawn 2 MiB stack thread");
        let errs = handle.join().expect("must not panic or overflow stack");
        assert!(!errs.is_empty(), "deep $ref chain must be rejected");
        assert!(
            errs[0].contains("chain depth"),
            "unexpected error for deep $ref chain: {errs:?}"
        );

        // Percent-encoded variant (`#/%24defs/a{i}`) must ALSO be caught and
        // never overflow a 2 MiB tokio-sized worker stack.
        let mut pct_defs = serde_json::Map::new();
        let pct_hops = 1900usize;
        for i in 0..pct_hops {
            let next = format!("#/%24defs/a{}", i + 1);
            pct_defs.insert(format!("a{i}"), json!({"$ref": next}));
        }
        pct_defs.insert(format!("a{pct_hops}"), json!({"type": "string"}));
        let pct_schema = json!({
            "$defs": pct_defs,
            "$ref": "#/%24defs/a0"
        });
        let handle = std::thread::Builder::new()
            .stack_size(2 * 1024 * 1024)
            .spawn(move || validate_value(&pct_schema, &json!({})))
            .expect("spawn 2 MiB stack thread");
        let errs = handle.join().expect("percent-encoded chain must not abort");
        assert!(
            !errs.is_empty(),
            "percent-encoded deep $ref chain must be rejected"
        );
        assert!(errs[0].contains("chain depth"), "{errs:?}");

        // Nested combinators between `$ref` hops (`not` x 10 inside each of 30
        // hops = 300 evaluation levels) must also be caught.
        let mut nested_defs = serde_json::Map::new();
        for i in 0..30usize {
            let mut inner = json!({"$ref": format!("#/$defs/n{}", i + 1)});
            for _ in 0..10 {
                inner = json!({"not": inner});
            }
            nested_defs.insert(format!("n{i}"), inner);
        }
        nested_defs.insert("n30".into(), json!({"type": "string"}));
        let nested_schema = json!({
            "$defs": nested_defs,
            "$ref": "#/$defs/n0"
        });
        let handle = std::thread::Builder::new()
            .stack_size(2 * 1024 * 1024)
            .spawn(move || validate_value(&nested_schema, &json!({})))
            .expect("spawn 2 MiB stack thread");
        let errs = handle
            .join()
            .expect("nested combinator chain must not abort");
        assert!(!errs.is_empty(), "nested combinator chain must be rejected");
        assert!(errs[0].contains("chain depth"), "{errs:?}");
    }
}
