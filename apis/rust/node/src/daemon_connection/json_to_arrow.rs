use std::{
    io::{BufRead, Read},
    sync::Arc,
};

use arrow::array::{Array, ArrayData};
use eyre::{Context, ContextCompat};

pub fn read_json_bytes_as_arrow(data: &[u8]) -> eyre::Result<ArrayData> {
    // Splice the raw bytes into `{ "inner":<data>}` only when they are exactly
    // one JSON value (`from_slice` rejects trailing characters). Otherwise
    // input like `1, "x": 2` or `"a", "inner": "b"` becomes a valid object once
    // wrapped and is silently truncated or overridden (#4603). The bytes, not
    // a parsed `serde_json::Value`, are still what arrow-json decodes, because
    // arrow-json parses floats exactly and serde_json (without
    // `float_roundtrip`) can be off by one ULP.
    let single_value = serde_json::from_slice::<serde::de::IgnoredAny>(data).is_ok();
    let inferred = single_value
        .then(|| arrow_json::reader::infer_json_schema(wrapped(data), None).ok())
        .flatten();
    match inferred {
        Some((schema, _)) => read_from_json_with_schema(wrapped(data), schema),
        None => {
            // Try again by treating the input as a plain string. The bytes may
            // contain characters that are not valid on their own inside a JSON
            // string literal (`"`, `\`, raw control characters), so JSON-escape
            // them first instead of wrapping the raw bytes in quotes — otherwise
            // any such input produces invalid JSON and is rejected.
            let quoted = json_quote(data);
            match arrow_json::reader::infer_json_schema(wrapped(quoted.as_bytes()), None) {
                Ok((schema, _)) => read_from_json_with_schema(wrapped(quoted.as_bytes()), schema),
                Err(err) => eyre::bail!("failed to infer JSON schema: {err}"),
            }
        }
    }
}

fn read_from_json_with_schema(
    data: impl BufRead,
    schema: arrow_schema::Schema,
) -> eyre::Result<ArrayData> {
    // `infer_json_schema` widens conflicting scalar types (e.g. `[1, "a"]`)
    // to `Utf8`, so the reader has to coerce the non-string values to match.
    let mut reader = arrow_json::reader::ReaderBuilder::new(Arc::new(schema))
        .with_coerce_primitive(true)
        .build(data)
        .context("failed to build JSON reader")?;
    let batch = reader
        .next()
        .context("no record batch in JSON")?
        .context("failed to read record batch")?;

    if batch.num_columns() == 0 {
        eyre::bail!("JSON record batch has no columns");
    }
    Ok(batch.column(0).to_data())
}

// wrap data into JSON object to also allow bare JSON values
fn wrapped(data: impl BufRead) -> impl BufRead {
    "{ \"inner\":".as_bytes().chain(data).chain("}".as_bytes())
}

/// JSON-encode the given bytes as a quoted string literal, escaping any
/// characters that are not valid inside a JSON string (`"`, `\`, control
/// characters). Non-UTF-8 bytes are replaced lossily.
fn json_quote(data: &[u8]) -> String {
    // Serializing a `String` into JSON never fails.
    serde_json::Value::String(String::from_utf8_lossy(data).into_owned()).to_string()
}

/// convert the given JSON object to the closed arrow representation
///
/// Set `coerce_primitive` when `schema` was inferred from `data`: inference
/// widens conflicting scalar types (e.g. `[1, "a"]`) to `Utf8`, so the
/// non-string values have to be coerced to match.
pub fn read_json_value_as_arrow(
    data: &[serde_json::Value],
    schema: Arc<arrow_schema::Schema>,
    coerce_primitive: bool,
) -> eyre::Result<ArrayData> {
    let mut decoder = arrow_json::reader::ReaderBuilder::new(schema)
        .with_coerce_primitive(coerce_primitive)
        .build_decoder()
        .context("failed to build JSON decoder")?;
    decoder
        .serialize(data)
        .context("failed to decode JSON to arrow array")?;
    let batch = decoder
        .flush()
        .context("failed to read record batch")?
        .context("no record batch in JSON")?;
    if batch.num_columns() == 0 {
        eyre::bail!("JSON record batch has no columns");
    }
    Ok(batch.column(0).to_data())
}

#[cfg(test)]
mod tests {
    use super::*;
    use arrow::array::{StringArray, make_array};
    use arrow_schema::Schema;

    fn as_single_string(data: ArrayData) -> String {
        let array = make_array(data);
        let strings = array
            .as_any()
            .downcast_ref::<StringArray>()
            .expect("expected a string array");
        assert_eq!(strings.len(), 1);
        strings.value(0).to_owned()
    }

    #[test]
    fn empty_field_schema_errors_instead_of_panicking() {
        // A caller-supplied schema with no fields yields a zero-column record
        // batch; `column(0)` would otherwise index out of bounds and panic.
        let schema = Arc::new(Schema::empty());
        let values = [serde_json::json!({})];
        let result = read_json_value_as_arrow(&values, schema, false);
        assert!(result.is_err());
    }

    #[test]
    fn plain_text_with_double_quotes_round_trips() {
        // Previously this produced invalid JSON (`{ "inner":"say "hi""}`) and
        // was rejected instead of being treated as a plain string.
        let data = read_json_bytes_as_arrow(br#"say "hi""#).unwrap();
        assert_eq!(as_single_string(data), r#"say "hi""#);
    }

    #[test]
    fn plain_text_with_backslash_round_trips() {
        let data = read_json_bytes_as_arrow(br"C:\Users\node").unwrap();
        assert_eq!(as_single_string(data), r"C:\Users\node");
    }

    #[test]
    fn plain_text_with_control_characters_round_trips() {
        let data = read_json_bytes_as_arrow(b"line1\nline2\ttab").unwrap();
        assert_eq!(as_single_string(data), "line1\nline2\ttab");
    }

    #[test]
    fn input_that_is_not_one_json_value_is_kept_as_plain_text() {
        // Splicing these into `{ "inner":<data>}` used to yield a valid
        // object, so the value was silently truncated or overridden (#4603).
        for input in [
            r#"1, "x": 2"#,
            r#""a", "inner": "b""#,
            "hello, world}",
            "1 2",
        ] {
            let data = read_json_bytes_as_arrow(input.as_bytes()).unwrap();
            assert_eq!(as_single_string(data), input);
        }
    }

    #[test]
    fn floats_are_parsed_exactly() {
        use arrow::array::Float64Array;

        // serde_json's default float parser can be off by one ULP for these.
        for literal in [
            "7.038531e-26",
            "1e-45",
            "9007199254740993.0",
            "2.2250738585072011e-308",
        ] {
            let array = make_array(read_json_bytes_as_arrow(literal.as_bytes()).unwrap());
            let floats = array
                .as_any()
                .downcast_ref::<Float64Array>()
                .expect("expected a float array");
            let expected: f64 = literal.parse().unwrap();
            assert_eq!(floats.value(0).to_bits(), expected.to_bits(), "{literal}");
        }
    }

    #[test]
    fn bare_json_values_still_parse_natively() {
        // A bare JSON number is parsed as a number, not wrapped as a string.
        let data = read_json_bytes_as_arrow(b"42").unwrap();
        let array = make_array(data);
        assert_eq!(array.len(), 1);
        assert!(
            array.as_any().downcast_ref::<StringArray>().is_none(),
            "bare JSON number should not be parsed as a string"
        );
    }

    /// The strings in the first element of a `List<Utf8>` array.
    fn first_list_strings(array: &dyn Array) -> Vec<String> {
        let list = array
            .as_any()
            .downcast_ref::<arrow::array::ListArray>()
            .expect("expected a list array");
        let values = list.value(0);
        let strings = values
            .as_any()
            .downcast_ref::<StringArray>()
            .expect("expected a string list");
        strings.iter().map(|s| s.unwrap().to_owned()).collect()
    }

    #[test]
    fn mixed_type_arrays_are_coerced_to_strings() {
        // Schema inference widens conflicting scalar types to `Utf8`; the
        // reader must then coerce the non-string values instead of failing
        // with "expected string got 1" (#4022).
        let array = make_array(read_json_bytes_as_arrow(br#"[1, "a"]"#).unwrap());
        assert_eq!(first_list_strings(&array), ["1", "a"]);

        let array = make_array(read_json_bytes_as_arrow(b"[true, 1]").unwrap());
        assert_eq!(first_list_strings(&array), ["true", "1"]);

        let array = make_array(read_json_bytes_as_arrow(br#"{"a":[1,"x"]}"#).unwrap());
        let fields = array
            .as_any()
            .downcast_ref::<arrow::array::StructArray>()
            .expect("expected a struct array");
        assert_eq!(
            first_list_strings(fields.column_by_name("a").unwrap()),
            ["1", "x"]
        );

        let array = make_array(read_json_bytes_as_arrow(br#"[[1],["a"]]"#).unwrap());
        let outer = array
            .as_any()
            .downcast_ref::<arrow::array::ListArray>()
            .expect("expected a list array");
        let inner = outer.value(0);
        let inner = inner
            .as_any()
            .downcast_ref::<arrow::array::ListArray>()
            .expect("expected a nested list array");
        assert_eq!(first_list_strings(inner), ["1"]);
        assert_eq!(make_array(inner.value(1).to_data()).len(), 1);
    }

    #[test]
    fn same_type_number_arrays_stay_numeric() {
        use arrow::array::ListArray;

        let data = read_json_bytes_as_arrow(b"[1, 2.5]").unwrap();
        let array = make_array(data);
        let list = array.as_any().downcast_ref::<ListArray>().unwrap();
        assert_eq!(list.value_type(), arrow_schema::DataType::Float64);
    }
}
