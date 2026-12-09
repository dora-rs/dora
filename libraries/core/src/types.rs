use arrow_schema::{DataType, Field, Fields, Schema};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

/// A field definition within a struct type.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct FieldDef {
    /// Field name
    pub name: String,
    /// Arrow type name or URN reference
    pub r#type: String,
    /// Whether the field is nullable (default: true)
    #[serde(default = "default_true")]
    pub nullable: bool,
}

fn default_true() -> bool {
    true
}

/// A type parameter declaration (e.g. `sample_type` on AudioFrame).
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct TypeParam {
    /// Parameter name
    pub name: String,
    /// Default value (used when parameter is not specified)
    #[serde(default)]
    pub default: Option<String>,
}

/// Metadata key required on outputs of a given type.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct MetadataDef {
    /// Key name that must be present in message metadata
    pub key: String,
    /// Description of the metadata key
    #[serde(default)]
    pub description: Option<String>,
}

/// A single type definition from the standard type library.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct TypeDef {
    /// Arrow data type name (e.g. "Float32", "Struct", "LargeBinary")
    pub arrow: String,
    /// Human-readable description
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// Type parameters (e.g. sample_type for AudioFrame)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub params: Vec<TypeParam>,
    /// Struct field definitions (only for Struct arrow types)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fields: Vec<FieldDef>,
    /// Required metadata keys
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub metadata: Vec<MetadataDef>,
}

impl TypeDef {
    /// Convert the arrow type name to an `arrow_schema::DataType`.
    ///
    /// Returns `None` for complex types (Struct, etc.) that cannot be validated
    /// from the type name alone.
    pub fn arrow_data_type(&self) -> Option<DataType> {
        arrow_type_from_name(&self.arrow)
    }

    /// Build an Arrow `Schema` resolving nested struct refs and `List<T>` via the registry.
    ///
    /// Returns `None` if the type has no field definitions or any of them could
    /// not be resolved.
    ///
    /// Also `None` when the schema, with every struct reference expanded,
    /// would hold more than `MAX_SCHEMA_FIELDS` fields: see
    /// [`resolve_field_type`].
    pub fn to_arrow_schema_with_registry(&self, registry: &TypeRegistry) -> Option<Schema> {
        self.to_arrow_schema_in_package(registry, None)
    }

    /// Convert to an Arrow `Schema`, preferring short-name matches in `package`
    /// before falling back to globally unique short names.
    pub fn to_arrow_schema_in_package(
        &self,
        registry: &TypeRegistry,
        package: Option<&str>,
    ) -> Option<Schema> {
        let mut budget = MAX_SCHEMA_FIELDS;
        self.build_schema(|t| resolve_field_type_in_package(t, registry, package, 0, &mut budget))
    }

    /// Fail-closed: if any declared field cannot be resolved, returns `None`
    /// rather than a partial schema that could mask type errors.
    fn build_schema(&self, mut resolve: impl FnMut(&str) -> Option<DataType>) -> Option<Schema> {
        if self.fields.is_empty() {
            return None;
        }
        let fields: Vec<Field> = self
            .fields
            .iter()
            .map(|f| {
                let dt = resolve(&f.r#type)?;
                Some(Field::new(&f.name, dt, f.nullable))
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Schema::new(fields))
    }
}

/// Convert an arrow type name string to a `DataType`.
fn arrow_type_from_name(name: &str) -> Option<DataType> {
    match name {
        "Float32" => Some(DataType::Float32),
        "Float64" => Some(DataType::Float64),
        "Int8" => Some(DataType::Int8),
        "Int16" => Some(DataType::Int16),
        "Int32" => Some(DataType::Int32),
        "Int64" => Some(DataType::Int64),
        "UInt8" => Some(DataType::UInt8),
        "UInt16" => Some(DataType::UInt16),
        "UInt32" => Some(DataType::UInt32),
        "UInt64" => Some(DataType::UInt64),
        "Utf8" => Some(DataType::Utf8),
        "LargeBinary" => Some(DataType::LargeBinary),
        "Boolean" => Some(DataType::Boolean),
        _ => None, // Struct, FixedSizeBinary, etc. — skip runtime validation
    }
}

/// Whether `name` is an arrow discriminant dora recognizes for a shipped type's
/// `arrow:` field: a known primitive, or `Struct` (whose shape is its fields).
/// Anything else cannot be materialized into a schema, so it must be rejected
/// at manifest validation rather than silently failing later at build time.
///
/// ```
/// use dora_core::types::is_known_arrow_type;
///
/// assert!(is_known_arrow_type("Float64"));
/// assert!(is_known_arrow_type("Struct"));
/// // Arrow discriminants dora does not materialize are rejected:
/// assert!(!is_known_arrow_type("FixedSizeBinary"));
/// // A struct type referenced by its own name is not an arrow discriminant:
/// assert!(!is_known_arrow_type("Vector3"));
/// ```
pub fn is_known_arrow_type(name: &str) -> bool {
    arrow_type_from_name(name).is_some() || name == "Struct"
}

const MAX_TYPE_DEPTH: u8 = 8;

/// The most field types one schema may resolve, counting every struct
/// reference (and `List` item) as often as it is expanded. The std types
/// need a few dozen.
const MAX_SCHEMA_FIELDS: usize = 4096;

/// Resolve a field type string to an Arrow `DataType`, supporting:
/// - Primitive Arrow types (`Float64`, `Utf8`, etc.)
/// - `List<T>` syntax (mapped to `LargeList`)
/// - Struct type references by short name (`Vector3`) or full URN (`std/math/v1/Vector3`)
///
/// Each call spends one unit of `budget` and fails once it is used up.
/// `MAX_TYPE_DEPTH` bounds how deep the expansion goes but not how wide: a
/// chain of shipped types whose fields each reference the next type several
/// times expands to `fanout^depth` fields (10^8 for eight types of ten
/// fields). Building, comparing and printing such a schema would hang
/// `dora build` / `dora validate` on an untrusted package; the budget stops
/// it after `MAX_SCHEMA_FIELDS` resolutions instead.
/// Extract the package prefix (`<ns>/<pkg>/v<N>`) from a URN (ignoring any `[...]` params).
pub fn package_prefix_of(urn: &str) -> Option<&str> {
    let base = urn.split('[').next().unwrap_or(urn);
    base.rsplit_once('/').map(|(pkg, _)| pkg)
}

fn resolve_field_type_in_package(
    type_str: &str,
    registry: &TypeRegistry,
    current_package: Option<&str>,
    depth: u8,
    budget: &mut usize,
) -> Option<DataType> {
    if depth > MAX_TYPE_DEPTH {
        return None;
    }
    *budget = budget.checked_sub(1)?;

    // Trim surrounding whitespace so a padded field type (e.g. a quoted
    // `"Float32 "` in YAML) resolves the same way here as in
    // `TypeRegistry::field_type_resolves`, which already trims. Without this,
    // the admission gate would accept the type but this materializer would
    // return `None`, silently skipping the schema-compatibility check.
    let type_str = type_str.trim();

    // 1. Try primitive Arrow type
    if let Some(dt) = arrow_type_from_name(type_str) {
        return Some(dt);
    }

    // 2. Try List<inner> syntax — match outermost brackets to support nesting
    if let Some(inner) = type_str
        .strip_prefix("List<")
        .and_then(|s| s.strip_suffix('>'))
        .map(str::trim)
    {
        let inner_dt =
            resolve_field_type_in_package(inner, registry, current_package, depth + 1, budget)?;
        return Some(DataType::LargeList(Arc::new(Field::new(
            "item", inner_dt, true,
        ))));
    }

    // 3. Try registry lookup (full URN, referencing package short name, or unique short name)
    let (resolved_urn, def) = registry.resolve_entry_in_package(type_str, current_package)?;
    let nested_package = package_prefix_of(resolved_urn);

    if def.fields.is_empty() {
        // A primitive-backed type (`std/core/v1/String`, `Bytes`, ...) maps to
        // its own `arrow:` type, which `TypeRegistry::field_type_resolves`
        // already accepts as a field type. A `Struct` with no field
        // definitions still can't build a DataType and stays `None`.
        return def.arrow_data_type();
    }

    let fields: Vec<Field> = def
        .fields
        .iter()
        .map(|f| {
            let dt = resolve_field_type_in_package(
                &f.r#type,
                registry,
                nested_package,
                depth + 1,
                budget,
            )?;
            Some(Field::new(&f.name, dt, f.nullable))
        })
        .collect::<Option<Vec<_>>>()?;

    Some(DataType::Struct(Fields::from(fields)))
}

/// Parsed URN with optional type parameters.
///
/// Example: `std/media/v1/AudioFrame[sample_type=f32,channels=2]`
/// -> base = `std/media/v1/AudioFrame`, params = `{sample_type: f32, channels: 2}`
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedUrn {
    /// Base URN without parameters
    pub base: String,
    /// Parameter key-value pairs
    pub params: BTreeMap<String, String>,
}

/// Parse a URN string into base + optional parameters.
///
/// Accepted formats:
/// - `std/core/v1/Float32` (no params)
/// - `std/media/v1/AudioFrame[sample_type=f32]` (with params)
/// - `std/media/v1/AudioFrame[sample_type=f32,channels=2]` (multiple params)
///
/// Returns `None` for malformed input: a `[` with no closing `]`, empty
/// brackets `[]`, an empty parameter key or value, or a `[params]` block with
/// no base type (e.g. `[sample_type=f32]`).
///
/// ```
/// use dora_core::types::parse_urn;
///
/// // With parameters:
/// let Some(parsed) = parse_urn("std/media/v1/AudioFrame[sample_type=f32,channels=2]")
/// else { unreachable!() };
/// assert_eq!(parsed.base, "std/media/v1/AudioFrame");
/// assert_eq!(parsed.params.get("sample_type"), Some(&"f32".to_string()));
/// assert_eq!(parsed.params.get("channels"), Some(&"2".to_string()));
///
/// // No-param URN parses with an empty parameter map:
/// let Some(plain) = parse_urn("std/core/v1/Float32") else { unreachable!() };
/// assert_eq!(plain.base, "std/core/v1/Float32");
/// assert!(plain.params.is_empty());
///
/// // Malformed inputs return None:
/// assert!(parse_urn("std/media/v1/AudioFrame[").is_none()); // no closing ]
/// assert!(parse_urn("std/media/v1/AudioFrame[]").is_none()); // empty brackets
/// assert!(parse_urn("std/media/v1/AudioFrame[=f32]").is_none()); // empty key
/// assert!(parse_urn("[sample_type=f32]").is_none()); // no base type
/// assert!(parse_urn("").is_none());
/// ```
pub fn parse_urn(urn: &str) -> Option<ParsedUrn> {
    if urn.is_empty() {
        return None;
    }
    let Some(bracket_start) = urn.find('[') else {
        return Some(ParsedUrn {
            base: urn.to_string(),
            params: BTreeMap::new(),
        });
    };
    if !urn.ends_with(']') {
        return None; // malformed: has `[` but no closing `]`
    }
    let base = urn[..bracket_start].to_string();
    if base.is_empty() {
        return None; // malformed: a `[params]` block with no base type
    }
    let params_str = &urn[bracket_start + 1..urn.len() - 1];
    if params_str.is_empty() {
        return None; // malformed: empty brackets
    }
    let mut params = BTreeMap::new();
    for part in params_str.split(',') {
        let part = part.trim();
        let (k, v) = part.split_once('=')?;
        let k = k.trim();
        let v = v.trim();
        if k.is_empty() || v.is_empty() {
            return None;
        }
        params.insert(k.to_string(), v.to_string());
    }
    Some(ParsedUrn { base, params })
}

/// Parameter-agreement rule shared by [`types_match`] and
/// [`CompatibilityGraph::is_compatible`]: two parameter maps agree when every
/// key present in *both* maps has an equal value. An empty map on either side is
/// a wildcard that matches anything.
///
/// Keeping this in one place ensures the two type-compatibility code paths can
/// never silently diverge on the parameter contract.
fn params_agree(a: &BTreeMap<String, String>, b: &BTreeMap<String, String>) -> bool {
    if a.is_empty() || b.is_empty() {
        return true;
    }
    a.iter().all(|(k, va)| b.get(k).is_none_or(|vb| vb == va))
}

/// Check if two type URNs are compatible (considering parameters).
///
/// Rules:
/// - Same base + same params -> compatible
/// - Same base + one side unparameterized -> compatible (wildcard)
/// - Same base + different param values -> mismatch
/// - Different base -> mismatch
///
/// Note that "different param values" only rejects when the two sides
/// disagree on a *shared* key; params on disjoint keys never conflict.
///
/// # Examples
///
/// ```
/// use dora_core::types::types_match;
///
/// // Identical URNs match.
/// assert!(types_match("std/media/v1/Image", "std/media/v1/Image"));
/// // An unparameterized side acts as a wildcard.
/// assert!(types_match("std/media/v1/Image[encoding=jpeg]", "std/media/v1/Image"));
/// // Disjoint parameter keys never conflict.
/// assert!(types_match("x/T[a=1]", "x/T[b=2]"));
/// // A shared key with different values is a mismatch.
/// assert!(!types_match(
///     "std/media/v1/Image[encoding=jpeg]",
///     "std/media/v1/Image[encoding=png]"
/// ));
/// // Different bases never match.
/// assert!(!types_match("std/core/v1/Int32", "std/core/v1/Int64"));
/// ```
pub fn types_match(a: &str, b: &str) -> bool {
    let Some(pa) = parse_urn(a) else {
        return a == b;
    };
    let Some(pb) = parse_urn(b) else {
        return a == b;
    };
    if pa.base != pb.base {
        return false;
    }
    params_agree(&pa.params, &pb.params)
}

/// YAML file format for a type package.
#[derive(Debug, Deserialize)]
struct TypePackage {
    types: BTreeMap<String, TypeDef>,
}

/// Extract the short type name from a URN (e.g. `std/media/v1/Image` -> `Image`).
///
/// Any `[...]` type-parameter block is stripped first, then the last `/`-delimited
/// segment is returned. A bare name with no `/` is returned unchanged.
///
/// ```
/// use dora_core::types::urn_short_name;
///
/// assert_eq!(urn_short_name("std/media/v1/Image"), "Image");
/// // Type parameters are stripped before taking the last path segment:
/// assert_eq!(urn_short_name("std/media/v1/AudioFrame[sample_type=f32]"), "AudioFrame");
/// // A bare name (no `/`) is returned unchanged:
/// assert_eq!(urn_short_name("BareName"), "BareName");
/// ```
pub fn urn_short_name(urn: &str) -> &str {
    // Strip params first
    let base = urn.split('[').next().unwrap_or(urn);
    base.rsplit('/').next().unwrap_or(base)
}

// --- Compatibility graph (Phase 4) ---

/// A user-defined type compatibility rule.
#[derive(Debug, Clone, Deserialize)]
pub struct TypeRule {
    /// Source type URN
    pub from: String,
    /// Target type URN
    pub to: String,
}

/// Graph of type compatibility rules for checking implicit conversions.
pub struct CompatibilityGraph {
    /// Adjacency list keyed by the base of each rule's `from` URN.
    edges: BTreeMap<String, Vec<Edge>>,
}

/// One compatibility rule, stored under the base of its `from` URN.
struct Edge {
    /// Parameters of the rule's `from` URN, which the source must agree with.
    from_params: BTreeMap<String, String>,
    /// Base of the rule's `to` URN.
    to_base: String,
    /// Parameters of the rule's `to` URN.
    to_params: BTreeMap<String, String>,
    /// Whether the source's parameters survive the conversion, overridden by
    /// the rule's own `to` parameters. True for the built-in widening within
    /// one numeric family (`Int32[unit=s]` is an `Int64[unit=s]`) and for a
    /// user rule within one base, which changes only the parameters it names.
    /// Across a user rule between two types the same key may mean something
    /// else, so only the rule's `to` parameters hold.
    keeps_params: bool,
}

impl Edge {
    /// The parameters known after following this edge from `params`.
    fn next_params(&self, params: &BTreeMap<String, String>) -> BTreeMap<String, String> {
        let mut next = if self.keeps_params {
            params.clone()
        } else {
            BTreeMap::new()
        };
        next.extend(self.to_params.iter().map(|(k, v)| (k.clone(), v.clone())));
        next
    }
}

/// Split a URN into base and parameters, treating an unparseable one as a
/// bare base (the same fallback `is_compatible` applies to its arguments).
fn base_and_params(urn: &str) -> (String, BTreeMap<String, String>) {
    match parse_urn(urn) {
        Some(parsed) => (parsed.base, parsed.params),
        None => (urn.to_string(), BTreeMap::new()),
    }
}

impl CompatibilityGraph {
    /// Create a new compatibility graph with hardcoded rules + optional user rules.
    pub fn new(user_rules: &[TypeRule]) -> Self {
        let mut edges: BTreeMap<String, Vec<Edge>> = BTreeMap::new();
        let mut add = |from: &str, to: &str, builtin: bool| {
            let (from_base, from_params) = base_and_params(from);
            let (to_base, to_params) = base_and_params(to);
            let keeps_params = builtin || from_base == to_base;
            edges.entry(from_base).or_default().push(Edge {
                from_params,
                to_base,
                to_params,
                keeps_params,
            });
        };

        // Hardcoded widening rules
        let builtins = [
            ("std/core/v1/UInt8", "std/core/v1/UInt32"),
            ("std/core/v1/UInt32", "std/core/v1/UInt64"),
            ("std/core/v1/Int32", "std/core/v1/Int64"),
            ("std/core/v1/Float32", "std/core/v1/Float64"),
        ];
        for (from, to) in builtins {
            add(from, to, true);
        }

        // User-defined rules. A rule endpoint may carry parameters
        // (`acme/Image[encoding=jpeg]`): edges are keyed by base, and the
        // parameters are matched with the same agreement rule as `types_match`.
        for rule in user_rules {
            add(&rule.from, &rule.to, false);
        }

        Self { edges }
    }

    /// Check if `from` can be implicitly converted to `to`.
    ///
    /// Uses BFS with a depth limit of 3 to prevent surprise transitive chains.
    /// Also handles the universal `* -> Bytes` sink.
    ///
    /// # Examples
    ///
    /// ```
    /// use dora_core::types::{CompatibilityGraph, TypeRule};
    ///
    /// let graph = CompatibilityGraph::new(&[]);
    /// // Anything widens into the universal `Bytes` sink.
    /// assert!(graph.is_compatible("std/media/v1/Image", "std/core/v1/Bytes"));
    /// // Built-in numeric widening, including a two-hop chain (UInt8 -> UInt32 -> UInt64).
    /// assert!(graph.is_compatible("std/core/v1/UInt8", "std/core/v1/UInt32"));
    /// assert!(graph.is_compatible("std/core/v1/UInt8", "std/core/v1/UInt64"));
    /// // Same base with an unparameterized target is a wildcard match.
    /// assert!(graph.is_compatible("std/media/v1/Image[encoding=jpeg]", "std/media/v1/Image"));
    ///
    /// // Transitive chains are bounded at depth 3.
    /// let rule = |from: &str, to: &str| TypeRule { from: from.into(), to: to.into() };
    /// let chain = CompatibilityGraph::new(&[
    ///     rule("a", "b"),
    ///     rule("b", "c"),
    ///     rule("c", "d"),
    ///     rule("d", "e"),
    /// ]);
    /// assert!(chain.is_compatible("a", "d")); // three hops: reachable
    /// assert!(!chain.is_compatible("a", "e")); // four hops: beyond the depth limit
    /// ```
    pub fn is_compatible(&self, from: &str, to: &str) -> bool {
        // Universal sink: anything -> Bytes
        if to == "std/core/v1/Bytes" {
            return true;
        }

        // Parse URNs once and reuse for both matching and BFS. An unparsed
        // side (no params map) is treated as a wildcard.
        let (from_base, from_params) = base_and_params(from);
        let (to_base, to_params) = base_and_params(to);

        // Same base — check params via the shared agreement rule. Disagreeing
        // params can only be bridged by a single rule within that base
        // (`Image[encoding=bgr8]` -> `Image[encoding=rgb8]`), which keeps the
        // params it does not name. A detour through other types drops params
        // and would hide a mismatch, so it is not searched.
        if from_base == to_base {
            return params_agree(&from_params, &to_params)
                || self.edges.get(&from_base).is_some_and(|edges| {
                    edges.iter().any(|edge| {
                        edge.to_base == to_base
                            && params_agree(&edge.from_params, &from_params)
                            && params_agree(&edge.next_params(&from_params), &to_params)
                    })
                });
        }

        // BFS with depth limit 3. Each state carries the parameters known so
        // far: a rule applies when they agree with its `from` parameters, and
        // the next state is `Edge::next_params`.
        let mut queue = std::collections::VecDeque::new();
        let mut visited = std::collections::BTreeSet::new();
        queue.push_back((from_base.as_str(), from_params, 0u32));

        while let Some((current, params, depth)) = queue.pop_front() {
            if depth >= 3 {
                continue;
            }
            let Some(neighbors) = self.edges.get(current) else {
                continue;
            };
            for edge in neighbors {
                if !params_agree(&edge.from_params, &params) {
                    continue;
                }
                let next_params = edge.next_params(&params);
                if edge.to_base == to_base && params_agree(&next_params, &to_params) {
                    return true;
                }
                if visited.insert((edge.to_base.as_str(), next_params.clone())) {
                    queue.push_back((edge.to_base.as_str(), next_params, depth + 1));
                }
            }
        }

        false
    }
}

// --- Arrow schema compatibility (Phase 6) ---

/// Check if `actual` schema is compatible with `expected` schema.
///
/// Rules:
/// - Actual superset of expected -> OK (additive fields fine)
/// - Missing expected field -> incompatible
/// - Wrong field type -> incompatible
/// - Field order is irrelevant (lookup by name)
pub fn schema_compatible(expected: &Schema, actual: &Schema) -> Result<(), SchemaError> {
    for expected_field in expected.fields() {
        match actual.field_with_name(expected_field.name()) {
            Ok(actual_field) => {
                if actual_field.data_type() != expected_field.data_type() {
                    return Err(SchemaError::TypeMismatch {
                        field: expected_field.name().to_string(),
                        expected: format!("{:?}", expected_field.data_type()),
                        actual: format!("{:?}", actual_field.data_type()),
                    });
                }
            }
            Err(_) => {
                return Err(SchemaError::MissingField {
                    field: expected_field.name().to_string(),
                });
            }
        }
    }
    Ok(())
}

/// Schema compatibility error.
#[derive(Debug)]
pub enum SchemaError {
    /// A required field is missing
    MissingField { field: String },
    /// A field has the wrong type
    TypeMismatch {
        field: String,
        expected: String,
        actual: String,
    },
}

impl std::fmt::Display for SchemaError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SchemaError::MissingField { field } => write!(f, "missing field \"{field}\""),
            SchemaError::TypeMismatch {
                field,
                expected,
                actual,
            } => write!(
                f,
                "field \"{field}\" type mismatch: expected {expected}, got {actual}"
            ),
        }
    }
}

// --- Metadata pattern resolution (Phase 5) ---

/// Resolve a communication-pattern shorthand to the metadata keys it requires.
///
/// The recognized shorthands are `"service-server"` / `"service-client"`,
/// `"action-server"`, and `"action-client"` (see `docs/patterns.md`). Any other
/// string returns `None`.
///
/// ```
/// use dora_core::types::pattern_metadata_keys;
///
/// assert_eq!(pattern_metadata_keys("service-server"), Some(&["request_id"][..]));
/// assert_eq!(pattern_metadata_keys("service-client"), Some(&["request_id"][..]));
/// assert_eq!(
///     pattern_metadata_keys("action-server"),
///     Some(&["goal_id", "goal_status"][..]),
/// );
/// assert_eq!(pattern_metadata_keys("action-client"), Some(&["goal_id"][..]));
/// // An unknown shorthand has no required keys:
/// assert_eq!(pattern_metadata_keys("topic"), None);
/// ```
pub fn pattern_metadata_keys(pattern: &str) -> Option<&'static [&'static str]> {
    match pattern {
        "service-server" | "service-client" => Some(&["request_id"]),
        "action-server" => Some(&["goal_id", "goal_status"]),
        "action-client" => Some(&["goal_id"]),
        _ => None,
    }
}

/// Registry of known type URNs, loaded from embedded YAML files.
///
/// URN format: `std/<category>/v<version>/<TypeName>`
#[derive(Clone)]
pub struct TypeRegistry {
    types: BTreeMap<String, TypeDef>,
}

const PACKAGES: &[(&str, &str)] = &[
    ("std/core/v1", include_str!("../types/std/core/v1.yml")),
    ("std/math/v1", include_str!("../types/std/math/v1.yml")),
    (
        "std/control/v1",
        include_str!("../types/std/control/v1.yml"),
    ),
    ("std/media/v1", include_str!("../types/std/media/v1.yml")),
    ("std/vision/v1", include_str!("../types/std/vision/v1.yml")),
    ("std/tensor/v1", include_str!("../types/std/tensor/v1.yml")),
];

impl TypeRegistry {
    /// Create a new registry with all built-in standard types loaded.
    pub fn new() -> Self {
        let mut types = BTreeMap::new();
        for (prefix, yaml) in PACKAGES {
            let pkg: TypePackage =
                serde_yaml::from_str(yaml).expect("built-in type YAML should be valid");
            for (name, def) in pkg.types {
                let urn = format!("{prefix}/{name}");
                types.insert(urn, def);
            }
        }
        Self { types }
    }

    /// Register a single type definition at the given URN, overwriting any
    /// existing entry. Used to load manifest-shipped types for validation.
    pub fn insert_type(&mut self, urn: impl Into<String>, def: TypeDef) {
        self.types.insert(urn.into(), def);
    }

    /// Whether a struct field's type string is known: a primitive Arrow type,
    /// `List<T>` of a known type, or any type (URN or short name) registered
    /// here. Lenient by design — it accepts primitive-backed std types (e.g.
    /// `std/core/v1/Bytes`) and only rejects genuinely-unknown names.
    pub fn field_type_resolves(&self, type_str: &str) -> bool {
        self.field_type_resolves_in_package(type_str, None)
    }

    /// Same as [`field_type_resolves`](Self::field_type_resolves), preferring a
    /// match in `current_package` when `type_str` is a short name.
    pub fn field_type_resolves_in_package(
        &self,
        type_str: &str,
        current_package: Option<&str>,
    ) -> bool {
        self.field_type_resolves_depth(type_str, current_package, 0)
    }

    fn field_type_resolves_depth(
        &self,
        type_str: &str,
        current_package: Option<&str>,
        depth: u8,
    ) -> bool {
        // bound the `List<…>` recursion: this runs on untrusted shipped-type
        // field bodies (only the URN key is charset-checked), and a 1 MiB
        // manifest can nest `List<` deep enough to overflow the stack. Match
        // the cap `resolve_field_type` uses — anything deeper doesn't resolve.
        if depth > MAX_TYPE_DEPTH {
            return false;
        }
        let t = type_str.trim();
        if arrow_type_from_name(t).is_some() {
            return true;
        }
        if let Some(inner) = t.strip_prefix("List<").and_then(|s| s.strip_suffix('>')) {
            return self.field_type_resolves_depth(inner, current_package, depth + 1);
        }
        self.resolve_entry_in_package(t, current_package).is_some()
    }

    fn resolve_entry(&self, urn: &str) -> Option<(&str, &TypeDef)> {
        if let Some((k, v)) = self.types.get_key_value(urn) {
            return Some((k.as_str(), v));
        }
        if let Some(parsed) = parse_urn(urn)
            && parsed.base != urn
        {
            return self
                .types
                .get_key_value(&parsed.base)
                .map(|(k, v)| (k.as_str(), v));
        }
        None
    }

    fn resolve_short_name_unique(
        &self,
        name: &str,
        non_std_only: bool,
    ) -> Option<(&str, &TypeDef)> {
        let suffix = format!("/{name}");
        let mut found = None;
        for (urn, def) in &self.types {
            if non_std_only && urn.starts_with("std/") {
                continue;
            }
            if urn.ends_with(&suffix) {
                if found.is_some() {
                    return None; // ambiguous
                }
                found = Some((urn.as_str(), def));
            }
        }
        found
    }

    fn resolve_entry_in_package(
        &self,
        type_str: &str,
        current_package: Option<&str>,
    ) -> Option<(&str, &TypeDef)> {
        if let Some(entry) = self.resolve_entry(type_str) {
            return Some(entry);
        }
        if let Some(pkg) = current_package
            && !type_str.contains('/')
            && let Some(entry) = self.resolve_entry(&format!("{pkg}/{type_str}"))
        {
            return Some(entry);
        }
        if let Some(entry) = self.resolve_short_name_unique(type_str, false) {
            return Some(entry);
        }
        if current_package.is_some_and(|pkg| !pkg.starts_with("std/")) {
            return self.resolve_short_name_unique(type_str, true);
        }
        None
    }

    /// Build an Arrow `Schema` for `urn`, preferring short-name field matches
    /// in `urn`'s own package before falling back to globally unique short names.
    pub fn schema_for_urn(&self, urn: &str) -> Option<Schema> {
        let (resolved_urn, def) = self.resolve_entry(urn)?;
        def.to_arrow_schema_in_package(self, package_prefix_of(resolved_urn))
    }

    /// Resolve a type URN to its definition.
    ///
    /// Handles parameterized URNs by stripping parameters before lookup.
    pub fn resolve(&self, urn: &str) -> Option<&TypeDef> {
        // Try exact match first
        if let Some(def) = self.types.get(urn) {
            return Some(def);
        }
        // Try stripping parameters
        if let Some(parsed) = parse_urn(urn)
            && parsed.base != urn
        {
            return self.types.get(&parsed.base);
        }
        None
    }

    /// Resolve a type URN to its Arrow DataType. Returns `None` if unknown or complex.
    pub fn resolve_arrow_type(&self, urn: &str) -> Option<DataType> {
        self.resolve(urn).and_then(|def| def.arrow_data_type())
    }

    /// Resolve a short type name (e.g., `Vector3`) by finding a unique URN suffix match.
    ///
    /// Returns `None` if the name is ambiguous (multiple matches) or not found.
    pub fn resolve_short_name(&self, name: &str) -> Option<&TypeDef> {
        let suffix = format!("/{name}");
        let mut found = None;
        for (urn, def) in &self.types {
            if urn.ends_with(&suffix) {
                if found.is_some() {
                    return None; // ambiguous
                }
                found = Some(def);
            }
        }
        found
    }

    /// Load user-defined types from a directory tree.
    ///
    /// Convention: `types/<prefix>/<category>/v<N>.yml`
    /// URN prefix derived from directory structure.
    /// The `std/` prefix is rejected.
    pub fn load_from_dir(&mut self, dir: &Path) -> Result<usize, String> {
        if !dir.is_dir() {
            return Ok(0);
        }
        let mut count = 0;
        for path in walkdir_iter(dir) {
            if path.extension().and_then(|e| e.to_str()) != Some("yml") {
                continue;
            }
            let rel = path.strip_prefix(dir).map_err(|e| e.to_string())?;
            let prefix = rel
                .parent()
                .map(|p| p.to_string_lossy().replace('\\', "/"))
                .unwrap_or_default();
            let stem = rel
                .file_stem()
                .and_then(|s| s.to_str())
                .ok_or_else(|| format!("invalid file name: {}", path.display()))?;
            let urn_prefix = if prefix.is_empty() {
                stem.to_string()
            } else {
                format!("{prefix}/{stem}")
            };
            // Check the URN prefix, not just the directory: a top-level
            // `types/std.yml` has no parent directory but still yields
            // `std/<name>` URNs, which would overwrite the built-in types.
            if urn_prefix.starts_with("std/") || urn_prefix == "std" {
                return Err(format!(
                    "user types cannot use the \"std/\" prefix: {}",
                    path.display()
                ));
            }
            let content =
                std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            let pkg: TypePackage =
                serde_yaml::from_str(&content).map_err(|e| format!("{}: {e}", path.display()))?;
            crate::descriptor::reject_duplicate_keys(content.as_bytes())
                .map_err(|e| format!("{}: {e}", path.display()))?;
            for (name, def) in pkg.types {
                let urn = format!("{urn_prefix}/{name}");
                self.types.insert(urn, def);
                count += 1;
            }
        }
        Ok(count)
    }

    /// Register a single user-defined type at the given URN (e.g. one shipped
    /// in a node manifest, spec §6.3). The `std/` prefix is reserved.
    pub fn add_user_type(&mut self, urn: &str, def: TypeDef) -> Result<(), String> {
        if urn.starts_with("std/") || urn == "std" {
            return Err(format!("user types cannot use the \"std/\" prefix: {urn}"));
        }
        // reject control characters and other unexpected bytes so a registered
        // URN can be safely echoed and used as a map key (namespace ownership
        // remains the caller's responsibility — the registry has no namespace)
        let valid_char = |c: char| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.' | '/');
        if urn.is_empty() || !urn.chars().all(valid_char) {
            return Err(format!(
                "invalid type URN `{}`",
                urn.chars().filter(|c| !c.is_control()).collect::<String>()
            ));
        }
        self.types.insert(urn.to_string(), def);
        Ok(())
    }

    /// Suggest the closest URN for a typo. Returns `None` if no close match.
    /// Prefers matches in the same package prefix (e.g. `std/media/v1`).
    pub fn suggest(&self, urn: &str) -> Option<&str> {
        let target_name = urn_short_name(urn).to_lowercase();
        let target_prefix = urn.split('[').next().unwrap_or(urn);
        let target_prefix = target_prefix.rsplit_once('/').map(|(p, _)| p);
        self.types
            .keys()
            .filter_map(|k| {
                let name = urn_short_name(k).to_lowercase();
                let dist = edit_distance(&target_name, &name);
                (dist <= 2).then(|| {
                    let prefix_penalty = if target_prefix == k.rsplit_once('/').map(|(p, _)| p) {
                        0
                    } else {
                        100
                    };
                    (k.as_str(), dist + prefix_penalty)
                })
            })
            .min_by_key(|&(_, score)| score)
            .map(|(k, _)| k)
    }
}

/// Walk a directory tree yielding file paths lazily.
///
/// Depth-limited to 8 levels. Uses `file_type()` to avoid following symlinks.
fn walkdir_iter(dir: &Path) -> Vec<std::path::PathBuf> {
    const MAX_DEPTH: u32 = 8;
    let mut result = Vec::new();
    let mut stack: Vec<(std::path::PathBuf, u32)> = vec![(dir.to_path_buf(), 0)];
    while let Some((path, depth)) = stack.pop() {
        if depth >= MAX_DEPTH {
            continue;
        }
        let Ok(entries) = std::fs::read_dir(&path) else {
            continue;
        };
        for entry in entries.flatten() {
            let is_dir = entry.file_type().map(|t| t.is_dir()).unwrap_or(false);
            if is_dir {
                stack.push((entry.path(), depth + 1));
            } else {
                result.push(entry.path());
            }
        }
    }
    result
}

impl Default for TypeRegistry {
    fn default() -> Self {
        Self::new()
    }
}

/// Simple edit distance (Levenshtein) for typo suggestions.
/// Returns `usize::MAX` for inputs longer than 256 characters to prevent DoS.
///
/// The 256-character cap is measured in [`char`]s, not bytes, so a multibyte
/// input well under 256 characters is still scored rather than rejected.
///
/// ```
/// use dora_core::types::edit_distance;
///
/// assert_eq!(edit_distance("kitten", "sitting"), 3);
/// assert_eq!(edit_distance("image", "image"), 0);
/// // Inputs longer than 256 characters short-circuit to `usize::MAX`:
/// assert_eq!(edit_distance(&"a".repeat(257), "a"), usize::MAX);
/// ```
pub fn edit_distance(a: &str, b: &str) -> usize {
    // Guard on character count, not byte length: the DP matrix below is sized
    // by `chars().count()`, so that is the quantity the DoS cap must bound. A
    // byte-length check also over-rejects a multibyte input that is well under
    // 256 characters (>256 bytes), silently suppressing an otherwise valid typo
    // suggestion — contrary to this function's documented "256 characters".
    // `take(257)` keeps the guard bounded: it stops scanning after 257
    // characters rather than walking a hostile, arbitrarily long string in
    // full, and it runs before the `collect`s below so an oversized input
    // never allocates the `Vec<char>`.
    if a.chars().take(257).count() > 256 || b.chars().take(257).count() > 256 {
        return usize::MAX;
    }
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut dp = vec![vec![0usize; b.len() + 1]; a.len() + 1];
    for (i, row) in dp.iter_mut().enumerate() {
        row[0] = i;
    }
    for (j, val) in dp[0].iter_mut().enumerate() {
        *val = j;
    }
    for i in 1..=a.len() {
        for j in 1..=b.len() {
            let cost = if a[i - 1] == b[j - 1] { 0 } else { 1 };
            dp[i][j] = (dp[i - 1][j] + 1)
                .min(dp[i][j - 1] + 1)
                .min(dp[i - 1][j - 1] + cost);
        }
    }
    dp[a.len()][b.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_resolves_known_urns() {
        let reg = TypeRegistry::new();
        assert!(reg.resolve("std/core/v1/Float32").is_some());
        assert!(reg.resolve("std/media/v1/Image").is_some());
        assert!(reg.resolve("std/vision/v1/BoundingBox").is_some());
    }

    #[test]
    fn registry_returns_none_for_unknown() {
        let reg = TypeRegistry::new();
        assert!(reg.resolve("std/core/v1/NonExistent").is_none());
        assert!(reg.resolve("custom/MyType").is_none());
    }

    #[test]
    fn all_embedded_yaml_loads() {
        // TypeRegistry::new() panics if any YAML is invalid
        let reg = TypeRegistry::new();
        assert!(reg.types.len() > 10);
    }

    #[test]
    fn suggest_finds_typo() {
        let reg = TypeRegistry::new();
        let suggestion = reg.suggest("std/media/v1/Imag");
        assert_eq!(suggestion, Some("std/media/v1/Image"));
    }

    #[test]
    fn suggest_returns_none_for_unrelated() {
        let reg = TypeRegistry::new();
        assert!(reg.suggest("std/core/v1/Xyzzy").is_none());
    }

    #[test]
    fn edit_distance_guards_on_characters_not_bytes() {
        // Two 200-character multibyte strings are >256 bytes but well under the
        // documented 256-character cap, so they must be measured, not bailed on
        // with `usize::MAX`. `é` is 2 bytes, so 200 of them is 400 bytes.
        let a: String = "é".repeat(200);
        let mut b: String = "é".repeat(199);
        b.push('e'); // one differing character
        assert!(a.len() > 256 && b.len() > 256, "inputs exceed 256 bytes");
        assert_eq!(edit_distance(&a, &b), 1);

        // Genuinely over the character cap still short-circuits.
        let long: String = "a".repeat(257);
        assert_eq!(edit_distance(&long, "a"), usize::MAX);
    }

    #[test]
    fn type_def_has_arrow_field() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/core/v1/Float32").unwrap();
        assert_eq!(def.arrow, "Float32");
    }

    #[test]
    fn arrow_data_type_primitives() {
        let reg = TypeRegistry::new();
        assert_eq!(
            reg.resolve_arrow_type("std/core/v1/Float32"),
            Some(DataType::Float32)
        );
        assert_eq!(
            reg.resolve_arrow_type("std/core/v1/UInt64"),
            Some(DataType::UInt64)
        );
        assert_eq!(
            reg.resolve_arrow_type("std/core/v1/String"),
            Some(DataType::Utf8)
        );
        assert_eq!(
            reg.resolve_arrow_type("std/core/v1/Bool"),
            Some(DataType::Boolean)
        );
        assert_eq!(
            reg.resolve_arrow_type("std/core/v1/Bytes"),
            Some(DataType::LargeBinary)
        );
    }

    #[test]
    fn arrow_data_type_complex_returns_none() {
        let reg = TypeRegistry::new();
        assert_eq!(reg.resolve_arrow_type("std/media/v1/Image"), None);
        assert_eq!(reg.resolve_arrow_type("std/math/v1/Vector3"), None);
    }

    #[test]
    fn arrow_data_type_unknown_urn_returns_none() {
        let reg = TypeRegistry::new();
        assert_eq!(reg.resolve_arrow_type("std/core/v1/NonExistent"), None);
    }

    // --- Phase 2: parse_urn tests ---

    #[test]
    fn parse_urn_no_params() {
        let parsed = parse_urn("std/media/v1/Image").unwrap();
        assert_eq!(parsed.base, "std/media/v1/Image");
        assert!(parsed.params.is_empty());
    }

    #[test]
    fn parse_urn_single_param() {
        let parsed = parse_urn("std/media/v1/AudioFrame[sample_type=f32]").unwrap();
        assert_eq!(parsed.base, "std/media/v1/AudioFrame");
        assert_eq!(parsed.params.len(), 1);
        assert_eq!(parsed.params["sample_type"], "f32");
    }

    #[test]
    fn parse_urn_multiple_params() {
        let parsed = parse_urn("std/media/v1/AudioFrame[sample_type=f32,channels=2]").unwrap();
        assert_eq!(parsed.base, "std/media/v1/AudioFrame");
        assert_eq!(parsed.params.len(), 2);
        assert_eq!(parsed.params["sample_type"], "f32");
        assert_eq!(parsed.params["channels"], "2");
    }

    #[test]
    fn parse_urn_malformed() {
        assert!(parse_urn("").is_none());
        assert!(parse_urn("foo[").is_none()); // no closing bracket
        assert!(parse_urn("foo[]").is_none()); // empty brackets
        assert!(parse_urn("foo[=val]").is_none()); // empty key
        assert!(parse_urn("foo[key=]").is_none()); // empty value
    }

    #[test]
    fn parse_urn_rejects_empty_base() {
        // A `[params]` block with no base type is malformed: the bracket is at
        // offset 0, so the base is empty. It must be rejected, not accepted as a
        // `ParsedUrn { base: "", .. }`.
        assert!(parse_urn("[sample_type=f32]").is_none());
        assert!(parse_urn("[a=1,b=2]").is_none());

        // Before the fix, both parsed to an empty base with disjoint params, so
        // `params_agree` treated them as a wildcard match — two unrelated
        // empty-base strings spuriously `types_match`. Now they are unparseable
        // and fall back to exact string equality, so they no longer match.
        assert!(!types_match("[a=1]", "[b=2]"));
    }

    #[test]
    fn types_match_exact() {
        assert!(types_match("std/core/v1/Float32", "std/core/v1/Float32"));
    }

    #[test]
    fn types_match_wildcard() {
        assert!(types_match(
            "std/media/v1/AudioFrame",
            "std/media/v1/AudioFrame[sample_type=f32]"
        ));
        assert!(types_match(
            "std/media/v1/AudioFrame[sample_type=f32]",
            "std/media/v1/AudioFrame"
        ));
    }

    #[test]
    fn types_match_param_mismatch() {
        assert!(!types_match(
            "std/media/v1/AudioFrame[sample_type=f32]",
            "std/media/v1/AudioFrame[sample_type=i16]"
        ));
    }

    #[test]
    fn types_match_different_base() {
        assert!(!types_match("std/core/v1/Float32", "std/core/v1/Float64"));
    }

    // --- Fallback path: parse_urn returns None ---
    //
    // The two `let Some(...) else { return a == b; }` branches in
    // types_match() were uncovered (caught by mutation testing: mutants at
    // lines 168 and 171 escaped the existing suite). These tests exercise
    // empty-string and malformed-URN inputs so that the fallback equality
    // check is both reachable and semantically load-bearing.

    #[test]
    fn types_match_first_unparseable_falls_back_to_equality() {
        // `a` is empty -> parse_urn(a) is None -> falls back to a == b.
        // These assertions fail for both the unmutated code and mutations
        // that would change `==` to `!=` only if the result differs.
        assert!(!types_match("", "std/core/v1/Float32"));
        assert!(!types_match("std/core/v1/Float32[", "std/core/v1/Float32"));
    }

    #[test]
    fn types_match_second_unparseable_falls_back_to_equality() {
        // `a` parses, `b` does not -> falls back to a == b (= false since
        // a is a valid URN and b is empty/malformed).
        assert!(!types_match("std/core/v1/Float32", ""));
        assert!(!types_match("std/core/v1/Float32", "std/core/v1/Float32["));
    }

    #[test]
    fn types_match_both_unparseable_equal_strings() {
        // Both fail to parse but are byte-identical: fallback says true.
        assert!(types_match("", ""));
        assert!(types_match("malformed[", "malformed["));
    }

    #[test]
    fn types_match_both_unparseable_different_strings() {
        // Both fail to parse and differ: fallback says false.
        assert!(!types_match("malformed[", "other["));
        assert!(!types_match("", "[empty-base]"));
    }

    // --- Phase 4: compatibility graph tests ---

    #[test]
    fn compat_uint8_to_uint32() {
        let g = CompatibilityGraph::new(&[]);
        assert!(g.is_compatible("std/core/v1/UInt8", "std/core/v1/UInt32"));
    }

    #[test]
    fn compat_uint8_to_uint64_transitive() {
        let g = CompatibilityGraph::new(&[]);
        assert!(g.is_compatible("std/core/v1/UInt8", "std/core/v1/UInt64"));
    }

    #[test]
    fn compat_uint8_to_int32_mismatch() {
        let g = CompatibilityGraph::new(&[]);
        assert!(!g.is_compatible("std/core/v1/UInt8", "std/core/v1/Int32"));
    }

    #[test]
    fn compat_any_to_bytes() {
        let g = CompatibilityGraph::new(&[]);
        assert!(g.is_compatible("std/media/v1/Image", "std/core/v1/Bytes"));
        assert!(g.is_compatible("std/core/v1/Float32", "std/core/v1/Bytes"));
    }

    #[test]
    fn compat_depth_limit() {
        // Create a chain of 4: A->B->C->D->E
        let rules = vec![
            TypeRule {
                from: "a/A".into(),
                to: "a/B".into(),
            },
            TypeRule {
                from: "a/B".into(),
                to: "a/C".into(),
            },
            TypeRule {
                from: "a/C".into(),
                to: "a/D".into(),
            },
            TypeRule {
                from: "a/D".into(),
                to: "a/E".into(),
            },
        ];
        let g = CompatibilityGraph::new(&rules);
        assert!(g.is_compatible("a/A", "a/C")); // depth 2
        assert!(g.is_compatible("a/A", "a/D")); // depth 3
        assert!(!g.is_compatible("a/A", "a/E")); // depth 4 — exceeds limit
    }

    #[test]
    fn compat_user_defined_rule() {
        let rules = vec![TypeRule {
            from: "myproject/SensorV1".into(),
            to: "myproject/SensorV2".into(),
        }];
        let g = CompatibilityGraph::new(&rules);
        assert!(g.is_compatible("myproject/SensorV1", "myproject/SensorV2"));
    }

    #[test]
    fn compat_user_rule_with_parameterized_endpoints() {
        let rule = |from: &str, to: &str| TypeRule {
            from: from.into(),
            to: to.into(),
        };
        let g = CompatibilityGraph::new(&[
            rule("acme/Img[enc=jpeg]", "acme/Blob"),
            rule("acme/Scan", "acme/Cloud[frame=lidar]"),
        ]);
        // parameterized `from`: matches a source that agrees with its params
        assert!(g.is_compatible("acme/Img[enc=jpeg]", "acme/Blob"));
        assert!(g.is_compatible("acme/Img", "acme/Blob"));
        assert!(!g.is_compatible("acme/Img[enc=png]", "acme/Blob"));
        // parameterized `to`: reaches a target that agrees with its params
        assert!(g.is_compatible("acme/Scan", "acme/Cloud[frame=lidar]"));
        assert!(g.is_compatible("acme/Scan", "acme/Cloud"));
        assert!(!g.is_compatible("acme/Scan", "acme/Cloud[frame=radar]"));
    }

    #[test]
    fn compat_params_carry_across_a_hop() {
        let g = CompatibilityGraph::new(&[TypeRule {
            from: "std/core/v1/Int64[unit=m]".into(),
            to: "acme/Meters".into(),
        }]);
        // Int32 -> Int64 keeps `unit`, so only metres reach the metres rule
        assert!(g.is_compatible("std/core/v1/Int32[unit=m]", "acme/Meters"));
        assert!(!g.is_compatible("std/core/v1/Int32[unit=s]", "acme/Meters"));
        assert!(!g.is_compatible("std/core/v1/Int32[unit=s]", "std/core/v1/Int64[unit=m]"));
    }

    #[test]
    fn compat_user_rule_does_not_carry_source_params() {
        // a parameter-free rule between two types matches on base alone, as
        // before: `encoding` on `Raw` says nothing about `encoding` on `Compressed`
        let g = CompatibilityGraph::new(&[TypeRule {
            from: "acme/Raw".into(),
            to: "acme/Compressed".into(),
        }]);
        assert!(g.is_compatible("acme/Raw[encoding=rgb8]", "acme/Compressed[encoding=jpeg]"));
    }

    #[test]
    fn compat_rule_between_params_of_one_type() {
        let rule = |from: &str, to: &str| TypeRule {
            from: from.into(),
            to: to.into(),
        };
        let g = CompatibilityGraph::new(&[
            rule("acme/Image[encoding=bgr8]", "acme/Image[encoding=rgb8]"),
            rule("acme/A", "acme/B"),
            rule("acme/B", "acme/A"),
        ]);
        assert!(g.is_compatible("acme/Image[encoding=bgr8]", "acme/Image[encoding=rgb8]"));
        assert!(!g.is_compatible("acme/Image[encoding=rgb8]", "acme/Image[encoding=bgr8]"));
        assert!(!g.is_compatible("acme/Image[encoding=yuv]", "acme/Image[encoding=rgb8]"));
        // a parameter-free cycle does not convert between params of one type
        assert!(!g.is_compatible("acme/A[x=1]", "acme/A[x=2]"));
        // a same-base rule changes only the params it names
        assert!(g.is_compatible(
            "acme/Image[encoding=bgr8,frame=cam0]",
            "acme/Image[encoding=rgb8,frame=cam0]"
        ));
        assert!(!g.is_compatible(
            "acme/Image[encoding=bgr8,frame=cam0]",
            "acme/Image[encoding=rgb8,frame=cam1]"
        ));
    }

    #[test]
    fn compat_detour_does_not_hide_a_same_base_mismatch() {
        let rule = |from: &str, to: &str| TypeRule {
            from: from.into(),
            to: to.into(),
        };
        let g = CompatibilityGraph::new(&[
            rule("acme/Image", "acme/Blob"),
            rule("acme/Blob", "acme/Image[encoding=raw]"),
        ]);
        assert!(!g.is_compatible("acme/Image[frame=cam0]", "acme/Image[frame=cam1]"));
    }

    // --- Phase 5: metadata pattern tests ---

    #[test]
    fn pattern_service_server() {
        let keys = pattern_metadata_keys("service-server").unwrap();
        assert!(keys.contains(&"request_id"));
    }

    #[test]
    fn pattern_action_server() {
        let keys = pattern_metadata_keys("action-server").unwrap();
        assert!(keys.contains(&"goal_id"));
        assert!(keys.contains(&"goal_status"));
    }

    #[test]
    fn pattern_unknown() {
        assert!(pattern_metadata_keys("unknown").is_none());
    }

    // --- Phase 6: schema compatibility tests ---

    #[test]
    fn schema_superset_compatible() {
        let expected = Schema::new(vec![Field::new("x", DataType::Float64, true)]);
        let actual = Schema::new(vec![
            Field::new("x", DataType::Float64, true),
            Field::new("y", DataType::Float64, true),
        ]);
        assert!(schema_compatible(&expected, &actual).is_ok());
    }

    #[test]
    fn schema_missing_field() {
        let expected = Schema::new(vec![
            Field::new("x", DataType::Float64, true),
            Field::new("y", DataType::Float64, true),
        ]);
        let actual = Schema::new(vec![Field::new("x", DataType::Float64, true)]);
        let err = schema_compatible(&expected, &actual).unwrap_err();
        assert!(matches!(err, SchemaError::MissingField { .. }));
    }

    #[test]
    fn schema_wrong_type() {
        let expected = Schema::new(vec![Field::new("x", DataType::Float64, true)]);
        let actual = Schema::new(vec![Field::new("x", DataType::Int32, true)]);
        let err = schema_compatible(&expected, &actual).unwrap_err();
        assert!(matches!(err, SchemaError::TypeMismatch { .. }));
    }

    // --- Phase 7: user-defined types tests ---

    #[test]
    fn load_user_types_from_dir() {
        let dir = tempfile::tempdir().unwrap();
        let pkg_dir = dir.path().join("myproject").join("sensors");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("v1.yml"),
            "types:\n  MySensor:\n    arrow: Struct\n    description: test\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        let count = reg.load_from_dir(dir.path()).unwrap();
        assert_eq!(count, 1);
        assert!(reg.resolve("myproject/sensors/v1/MySensor").is_some());
    }

    /// A type defined twice in one file must fail instead of the second
    /// definition silently replacing the first.
    #[test]
    fn load_user_types_repeated_key_rejected() {
        let dir = tempfile::tempdir().unwrap();
        let pkg_dir = dir.path().join("myproject").join("sensors");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("v1.yml"),
            "types:\n  MySensor:\n    arrow: Struct\n  MySensor:\n    arrow: Binary\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        let err = reg.load_from_dir(dir.path()).unwrap_err();
        assert!(
            err.contains(r#"duplicate entry with key "MySensor""#),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn load_user_types_std_prefix_rejected() {
        let dir = tempfile::tempdir().unwrap();
        let pkg_dir = dir.path().join("std").join("foo");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("v1.yml"),
            "types:\n  Foo:\n    arrow: Struct\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        let err = reg.load_from_dir(dir.path());
        assert!(err.is_err());
        assert!(err.unwrap_err().contains("std/"));
    }

    #[test]
    fn load_user_types_top_level_std_file_rejected() {
        // `types/std.yml` has no `std/` directory, but its types would land at
        // `std/<name>` and could replace a built-in type.
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(
            dir.path().join("std.yml"),
            "types:\n  core/v1/Float32:\n    arrow: Int8\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        let err = reg.load_from_dir(dir.path()).unwrap_err();
        assert!(err.contains("std/"), "{err}");
        assert_eq!(reg.resolve("std/core/v1/Float32").unwrap().arrow, "Float32");
    }

    // --- Phase 2: resolve parameterized URN ---

    #[test]
    fn resolve_parameterized_urn() {
        let reg = TypeRegistry::new();
        // AudioFrame exists as std/media/v1/AudioFrame
        let def = reg.resolve("std/media/v1/AudioFrame[sample_type=f32]");
        assert!(def.is_some());
        assert_eq!(def.unwrap().arrow, "Struct");
    }

    // --- resolve_field_type tests ---

    /// [`super::resolve_field_type_in_package`] with a full budget.
    fn resolve_field_type(type_str: &str, registry: &TypeRegistry, depth: u8) -> Option<DataType> {
        let mut budget = MAX_SCHEMA_FIELDS;
        super::resolve_field_type_in_package(type_str, registry, None, depth, &mut budget)
    }

    #[test]
    fn resolve_field_type_primitive() {
        let reg = TypeRegistry::new();
        assert_eq!(
            resolve_field_type("Float64", &reg, 0),
            Some(DataType::Float64)
        );
        assert_eq!(resolve_field_type("Utf8", &reg, 0), Some(DataType::Utf8));
    }

    #[test]
    fn resolve_field_type_list() {
        let reg = TypeRegistry::new();
        let dt = resolve_field_type("List<Float32>", &reg, 0).unwrap();
        assert!(matches!(dt, DataType::LargeList(_)));
        if let DataType::LargeList(field) = &dt {
            assert_eq!(field.data_type(), &DataType::Float32);
        }
    }

    #[test]
    fn resolve_field_type_struct_ref() {
        let reg = TypeRegistry::new();
        let dt = resolve_field_type("Vector3", &reg, 0).unwrap();
        if let DataType::Struct(fields) = &dt {
            assert_eq!(fields.len(), 3);
            assert_eq!(fields[0].name(), "x");
            assert_eq!(fields[0].data_type(), &DataType::Float64);
        } else {
            panic!("expected Struct, got {dt:?}");
        }
    }

    #[test]
    fn resolve_field_type_full_urn() {
        let reg = TypeRegistry::new();
        let dt = resolve_field_type("std/math/v1/Quaternion", &reg, 0).unwrap();
        if let DataType::Struct(fields) = &dt {
            assert_eq!(fields.len(), 4); // x, y, z, w
        } else {
            panic!("expected Struct");
        }
    }

    #[test]
    fn resolve_field_type_nested_list_struct() {
        let reg = TypeRegistry::new();
        let dt = resolve_field_type("List<BoundingBox>", &reg, 0).unwrap();
        if let DataType::LargeList(field) = &dt {
            if let DataType::Struct(fields) = field.data_type() {
                assert_eq!(fields.len(), 6); // x, y, width, height, confidence, label
            } else {
                panic!("expected Struct inside LargeList");
            }
        } else {
            panic!("expected LargeList");
        }
    }

    #[test]
    fn resolve_field_type_nested_list_of_list() {
        let reg = TypeRegistry::new();
        let dt = resolve_field_type("List<List<Float32>>", &reg, 0).unwrap();
        if let DataType::LargeList(outer) = &dt {
            if let DataType::LargeList(inner) = outer.data_type() {
                assert_eq!(inner.data_type(), &DataType::Float32);
            } else {
                panic!("expected LargeList inside LargeList");
            }
        } else {
            panic!("expected LargeList");
        }
    }

    #[test]
    fn resolve_field_type_unknown_returns_none() {
        let reg = TypeRegistry::new();
        assert!(resolve_field_type("CompletelyUnknown", &reg, 0).is_none());
    }

    #[test]
    fn resolve_field_type_depth_limit() {
        // Should return None, not panic
        let reg = TypeRegistry::new();
        assert!(resolve_field_type("Float64", &reg, MAX_TYPE_DEPTH + 1).is_none());
    }

    #[test]
    fn resolve_short_name_unique() {
        let reg = TypeRegistry::new();
        let def = reg.resolve_short_name("Vector3");
        assert!(def.is_some());
        assert_eq!(def.unwrap().arrow, "Struct");
    }

    #[test]
    fn resolve_short_name_ambiguous() {
        let dir = tempfile::tempdir().unwrap();
        let pkg_dir = dir.path().join("myproject").join("math");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("v1.yml"),
            "types:\n  Vector3:\n    arrow: Struct\n    description: duplicate\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        reg.load_from_dir(dir.path()).unwrap();
        // Two types now end in /Vector3 — should return None
        assert!(reg.resolve_short_name("Vector3").is_none());
    }

    #[test]
    fn resolve_short_name_unknown() {
        let reg = TypeRegistry::new();
        assert!(reg.resolve_short_name("Nonexistent").is_none());
    }

    // --- schema_with_registry tests ---

    #[test]
    fn pose_schema_resolves_with_registry() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/math/v1/Pose").unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 2);
        assert_eq!(schema.fields()[0].name(), "position");
        assert_eq!(schema.fields()[1].name(), "orientation");
        // position should be Struct with x, y, z
        if let DataType::Struct(fields) = schema.fields()[0].data_type() {
            assert_eq!(fields.len(), 3);
        } else {
            panic!("expected Struct for position field");
        }
    }

    #[test]
    fn twist_schema_resolves_with_registry() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/control/v1/Twist").unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 2);
        assert_eq!(schema.fields()[0].name(), "linear");
        assert_eq!(schema.fields()[1].name(), "angular");
    }

    #[test]
    fn joint_state_schema_resolves_with_registry() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/control/v1/JointState").unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 4);
        // All fields should be LargeList
        for field in schema.fields() {
            assert!(
                matches!(field.data_type(), DataType::LargeList(_)),
                "expected LargeList for field {}, got {:?}",
                field.name(),
                field.data_type()
            );
        }
    }

    #[test]
    fn odometry_schema_resolves_nested() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/control/v1/Odometry").unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 3); // pose, twist, frame_id
        // pose is Struct(position: Struct, orientation: Struct)
        if let DataType::Struct(pose_fields) = schema.fields()[0].data_type() {
            assert_eq!(pose_fields.len(), 2);
        } else {
            panic!("expected Struct for pose");
        }
        assert_eq!(schema.fields()[2].data_type(), &DataType::Utf8);
    }

    #[test]
    fn detection_schema_resolves_with_registry() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/vision/v1/Detection").unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 1); // boxes
        assert_eq!(schema.fields()[0].name(), "boxes");
        if let DataType::LargeList(inner) = schema.fields()[0].data_type() {
            assert!(matches!(inner.data_type(), DataType::Struct(_)));
        } else {
            panic!("expected LargeList for boxes");
        }
    }

    #[test]
    fn segmentation_schema_resolves_with_registry() {
        let reg = TypeRegistry::new();
        let def = reg.resolve("std/vision/v1/Segmentation").unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 5);
    }

    /// Registers `acme/dag/v1/T0..T7`, where every field of `Ti` is a
    /// `T(i+1)` and `T7`'s fields are `Float32`: within `MAX_TYPE_DEPTH`, and
    /// `fanout^8` leaf fields once expanded.
    fn struct_dag(fanout: usize) -> TypeRegistry {
        let mut reg = TypeRegistry::new();
        let last = usize::from(MAX_TYPE_DEPTH) - 1;
        for level in 0..=last {
            let field_type = if level == last {
                "Float32".to_string()
            } else {
                format!("acme/dag/v1/T{}", level + 1)
            };
            let def = TypeDef {
                arrow: "Struct".to_string(),
                description: None,
                params: vec![],
                fields: (0..fanout)
                    .map(|i| FieldDef {
                        name: format!("f{i}"),
                        r#type: field_type.clone(),
                        nullable: true,
                    })
                    .collect(),
                metadata: vec![],
            };
            reg.insert_type(format!("acme/dag/v1/T{level}"), def);
        }
        reg
    }

    fn dag_schema(reg: &TypeRegistry) -> Option<Schema> {
        reg.resolve("acme/dag/v1/T0")
            .unwrap()
            .to_arrow_schema_with_registry(reg)
    }

    /// A struct DAG that expands to 10^8 fields must be refused once it
    /// exceeds the field budget, not built (which used to hang).
    #[test]
    fn a_struct_dag_past_the_field_budget_does_not_resolve() {
        assert!(dag_schema(&struct_dag(10)).is_none());
    }

    /// The same shape at a fanout whose expansion fits the budget (510
    /// fields) still resolves, so the budget only cuts off blow-ups.
    #[test]
    fn a_struct_dag_within_the_field_budget_resolves() {
        let schema = dag_schema(&struct_dag(2)).expect("510 fields fit the budget");
        assert_eq!(schema.fields().len(), 2);
    }

    #[test]
    fn all_std_struct_types_have_schemas() {
        let reg = TypeRegistry::new();
        let struct_types = [
            "std/math/v1/Vector3",
            "std/math/v1/Quaternion",
            "std/math/v1/Pose",
            "std/math/v1/Transform",
            "std/control/v1/Twist",
            "std/control/v1/JointState",
            "std/control/v1/Odometry",
            "std/media/v1/Image",
            "std/media/v1/PointCloud",
            "std/media/v1/AudioFrame",
            "std/vision/v1/BoundingBox",
            "std/vision/v1/Detection",
            "std/vision/v1/Segmentation",
            "std/tensor/v1/Tensor",
            "std/tensor/v1/Embedding",
            "std/tensor/v1/Logits",
        ];
        for urn in struct_types {
            let def = reg.resolve(urn).unwrap_or_else(|| panic!("missing {urn}"));
            assert!(
                def.to_arrow_schema_with_registry(&reg).is_some(),
                "{urn} has no resolvable schema"
            );
        }
    }

    #[test]
    fn primitive_backed_std_field_types_resolve() {
        // `field_type_resolves` admits registry types backed by a primitive
        // Arrow type, so the schema builder must materialize them too rather
        // than failing closed on a field the validator accepted.
        let field = |name: &str, ty: &str| FieldDef {
            name: name.to_string(),
            r#type: ty.to_string(),
            nullable: true,
        };
        let def = TypeDef {
            arrow: "Struct".to_string(),
            description: None,
            params: vec![],
            fields: vec![
                field("label", "String"),
                field("value", "std/core/v1/Float32"),
                field("blob", "std/core/v1/Bytes"),
                field("tags", "List<String>"),
            ],
            metadata: vec![],
        };
        let reg = TypeRegistry::new();
        for f in &def.fields {
            assert!(reg.field_type_resolves(&f.r#type), "{}", f.r#type);
        }
        let schema = def
            .to_arrow_schema_with_registry(&reg)
            .expect("primitive-backed field types must resolve");
        assert_eq!(schema.field(0).data_type(), &DataType::Utf8);
        assert_eq!(schema.field(1).data_type(), &DataType::Float32);
        assert_eq!(schema.field(2).data_type(), &DataType::LargeBinary);
        assert_eq!(
            schema.field(3).data_type(),
            &DataType::LargeList(Arc::new(Field::new("item", DataType::Utf8, true)))
        );
    }

    #[test]
    fn field_less_struct_field_type_returns_none() {
        let mut reg = TypeRegistry::new();
        reg.insert_type(
            "acme/v1/Opaque",
            TypeDef {
                arrow: "Struct".to_string(),
                description: None,
                params: vec![],
                fields: vec![],
                metadata: vec![],
            },
        );
        let def = TypeDef {
            arrow: "Struct".to_string(),
            description: None,
            params: vec![],
            fields: vec![FieldDef {
                name: "inner".to_string(),
                r#type: "acme/v1/Opaque".to_string(),
                nullable: true,
            }],
            metadata: vec![],
        };
        assert!(def.to_arrow_schema_with_registry(&reg).is_none());
    }

    #[test]
    fn unresolvable_nested_field_returns_none() {
        // A struct with an unknown nested type should fail closed (return None),
        // not produce a partial schema.
        let def = TypeDef {
            arrow: "Struct".to_string(),
            description: None,
            params: vec![],
            fields: vec![
                FieldDef {
                    name: "good".to_string(),
                    r#type: "Float64".to_string(),
                    nullable: true,
                },
                FieldDef {
                    name: "bad".to_string(),
                    r#type: "Nonexistent".to_string(),
                    nullable: true,
                },
            ],
            metadata: vec![],
        };
        let reg = TypeRegistry::new();
        assert!(
            def.to_arrow_schema_with_registry(&reg).is_none(),
            "schema with unresolvable field should return None"
        );
    }

    #[test]
    fn ambiguous_short_name_in_nested_field_returns_none() {
        let dir = tempfile::tempdir().unwrap();
        let pkg_dir = dir.path().join("myproject").join("math");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("v1.yml"),
            "types:\n  Vector3:\n    arrow: Struct\n    description: dup\n    fields:\n      - name: a\n        type: Float64\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        reg.load_from_dir(dir.path()).unwrap();

        // A struct referencing the now-ambiguous "Vector3" short name
        let def = TypeDef {
            arrow: "Struct".to_string(),
            description: None,
            params: vec![],
            fields: vec![FieldDef {
                name: "pos".to_string(),
                r#type: "Vector3".to_string(),
                nullable: true,
            }],
            metadata: vec![],
        };
        assert!(
            def.to_arrow_schema_with_registry(&reg).is_none(),
            "ambiguous short name should fail closed"
        );
    }

    #[test]
    fn parameterized_struct_schema_resolves() {
        let reg = TypeRegistry::new();
        // AudioFrame has fields + params; schema should resolve via registry
        let def = reg
            .resolve("std/media/v1/AudioFrame[sample_type=f32]")
            .unwrap();
        let schema = def.to_arrow_schema_with_registry(&reg).unwrap();
        assert_eq!(schema.fields().len(), 3); // sample_rate, channels, data
    }

    #[test]
    fn field_type_resolves_bounds_list_nesting() {
        let reg = TypeRegistry::new();
        // shallow nesting still resolves
        assert!(reg.field_type_resolves("List<List<Float32>>"));
        // a pathologically deep `List<…>` from an untrusted manifest must be
        // rejected (return false), not overflow the stack
        let deep = format!("{}Float32{}", "List<".repeat(100_000), ">".repeat(100_000));
        assert!(!reg.field_type_resolves(&deep));
    }

    #[test]
    fn padded_field_type_gate_and_schema_agree() {
        // Regression: `field_type_resolves` trims but `resolve_field_type` did
        // not, so a whitespace-padded field type (e.g. a quoted `"Float32 "`
        // in YAML) passed the admission gate yet failed to materialize into a
        // schema — silently skipping the schema-compatibility check. Both must
        // now agree.
        let reg = TypeRegistry::new();

        // The gate accepts the padded primitive and its padded `List<…>` form.
        assert!(reg.field_type_resolves("Float32 "));
        assert!(reg.field_type_resolves(" List<Float32> "));

        let def = TypeDef {
            arrow: "Struct".to_string(),
            description: None,
            params: vec![],
            fields: vec![
                FieldDef {
                    name: "x".to_string(),
                    r#type: "Float32 ".to_string(),
                    nullable: true,
                },
                FieldDef {
                    name: "xs".to_string(),
                    r#type: " List<Float32> ".to_string(),
                    nullable: true,
                },
            ],
            metadata: vec![],
        };

        // …and the materializer now builds the same fields rather than None.
        let schema = def
            .to_arrow_schema_with_registry(&reg)
            .expect("padded field types should build a schema, matching the gate");
        assert_eq!(schema.fields().len(), 2);
        assert_eq!(schema.fields()[0].data_type(), &DataType::Float32);
        assert!(matches!(
            schema.fields()[1].data_type(),
            DataType::LargeList(_)
        ));
    }

    #[test]
    fn tensor_types_resolve_and_build_schemas() {
        let reg = TypeRegistry::new();
        for urn in [
            "std/tensor/v1/Tensor",
            "std/tensor/v1/Tensor[dtype=f32,rank=1]",
            "std/tensor/v1/Embedding",
            "std/tensor/v1/Embedding[dtype=f32,rank=1]",
            "std/tensor/v1/Logits",
            "std/tensor/v1/Logits[dtype=f32,rank=2]",
        ] {
            let def = reg.resolve(urn).unwrap_or_else(|| panic!("missing {urn}"));
            let schema = def
                .to_arrow_schema_with_registry(&reg)
                .unwrap_or_else(|| panic!("{urn} should resolve to an Arrow Struct schema"));
            assert_eq!(schema.fields().len(), 3);
            assert_eq!(schema.field(0).name(), "dtype");
            assert_eq!(schema.field(0).data_type(), &DataType::Utf8);
            assert!(!schema.field(0).is_nullable());
            assert_eq!(schema.field(1).name(), "shape");
            assert_eq!(
                schema.field(1).data_type(),
                &DataType::LargeList(Arc::new(Field::new("item", DataType::UInt64, true)))
            );
            assert!(!schema.field(1).is_nullable());
            assert_eq!(schema.field(2).name(), "data");
            assert_eq!(schema.field(2).data_type(), &DataType::LargeBinary);
            assert!(!schema.field(2).is_nullable());
        }

        assert!(reg.resolve_short_name("Tensor").is_some());
        assert!(reg.resolve_short_name("Embedding").is_some());
        assert!(reg.resolve_short_name("Logits").is_some());
        // Struct-backed tensor types skip primitive runtime checks (same as Image/AudioFrame)
        assert_eq!(reg.resolve_arrow_type("std/tensor/v1/Tensor"), None);
    }

    #[test]
    fn tensor_param_matching_and_no_implicit_widening() {
        assert!(types_match(
            "std/tensor/v1/Tensor[dtype=f32,rank=1]",
            "std/tensor/v1/Tensor"
        ));
        assert!(types_match(
            "std/tensor/v1/Tensor[dtype=f32,rank=1]",
            "std/tensor/v1/Tensor[dtype=f32]"
        ));
        assert!(!types_match(
            "std/tensor/v1/Tensor[dtype=f32,rank=1]",
            "std/tensor/v1/Tensor[dtype=f16,rank=1]"
        ));
        assert!(!types_match(
            "std/tensor/v1/Tensor[dtype=f32,rank=1]",
            "std/tensor/v1/Tensor[dtype=f32,rank=2]"
        ));

        let g = CompatibilityGraph::new(&[]);
        assert!(g.is_compatible(
            "std/tensor/v1/Embedding[dtype=f32,rank=1]",
            "std/tensor/v1/Embedding[dtype=f32]"
        ));
        assert!(!g.is_compatible("std/tensor/v1/Embedding", "std/tensor/v1/Tensor"));
        assert!(!g.is_compatible("std/tensor/v1/Logits", "std/tensor/v1/Tensor"));
        assert!(!g.is_compatible("std/tensor/v1/Embedding", "std/tensor/v1/Logits"));
        assert!(g.is_compatible("std/tensor/v1/Tensor", "std/core/v1/Bytes"));
    }

    #[test]
    fn user_package_short_name_takes_precedence_over_std_tensor() {
        let dir = tempfile::tempdir().unwrap();
        let pkg_dir = dir.path().join("acme").join("ml");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("v1.yml"),
            "types:\n  Tensor:\n    arrow: Struct\n    fields:\n      - name: data\n        type: LargeBinary\n  Batch:\n    arrow: Struct\n    fields:\n      - name: items\n        type: List<Tensor>\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        reg.load_from_dir(dir.path()).unwrap();

        // Global short name remains ambiguous across acme/ml/v1 and std/tensor/v1
        assert!(reg.resolve_short_name("Tensor").is_none());
        // Package-scoped field resolution resolves List<Tensor> to acme/ml/v1/Tensor
        assert!(reg.field_type_resolves_in_package("List<Tensor>", Some("acme/ml/v1")));
        let schema = reg.schema_for_urn("acme/ml/v1/Batch").unwrap();
        assert_eq!(schema.fields().len(), 1);
        assert_eq!(schema.field(0).name(), "items");
    }

    #[test]
    fn cross_package_user_short_name_prefers_unique_non_std_over_std_tensor() {
        let dir = tempfile::tempdir().unwrap();
        let ml_dir = dir.path().join("acme").join("ml");
        let vision_dir = dir.path().join("acme").join("vision");
        std::fs::create_dir_all(&ml_dir).unwrap();
        std::fs::create_dir_all(&vision_dir).unwrap();
        std::fs::write(
            ml_dir.join("v1.yml"),
            "types:\n  Tensor:\n    arrow: Struct\n    fields:\n      - name: data\n        type: LargeBinary\n",
        )
        .unwrap();
        std::fs::write(
            vision_dir.join("v1.yml"),
            "types:\n  Det:\n    arrow: Struct\n    fields:\n      - name: t\n        type: Tensor\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        reg.load_from_dir(dir.path()).unwrap();

        assert!(reg.field_type_resolves_in_package("Tensor", Some("acme/vision/v1")));
        let schema = reg.schema_for_urn("acme/vision/v1/Det").unwrap();
        assert_eq!(schema.fields().len(), 1);
        assert_eq!(schema.field(0).name(), "t");
    }

    #[test]
    fn std_package_does_not_resolve_to_user_type_on_short_name_tie() {
        let dir = tempfile::tempdir().unwrap();
        let geo_dir = dir.path().join("acme").join("geo");
        std::fs::create_dir_all(&geo_dir).unwrap();
        std::fs::write(
            geo_dir.join("v1.yml"),
            "types:\n  Vector3:\n    arrow: Struct\n    fields:\n      - name: data\n        type: LargeBinary\n",
        )
        .unwrap();
        let mut reg = TypeRegistry::new();
        reg.load_from_dir(dir.path()).unwrap();

        // A user Vector3 must not hijack std/control/v1/Twist's linear/angular fields
        assert!(!reg.field_type_resolves_in_package("Vector3", Some("std/control/v1")));
        assert!(reg.schema_for_urn("std/control/v1/Twist").is_none());
    }
}
