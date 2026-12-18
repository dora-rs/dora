use std::sync::Arc;

use arrow::array::{Array, ArrayData};
use eyre::{Context, ContextCompat};
use serde_json::Value;

/// Convert user-supplied bytes (e.g. typed at an interactive node's `Data`
/// prompt) to arrow.
///
/// Input that is exactly one JSON value is converted natively; anything else
/// becomes a plain string. The value is wrapped as `{"inner": value}` so that
/// bare scalars and arrays also go through the record-batch reader. The
/// wrapper is built as a `serde_json::Value` rather than by splicing bytes,
/// so input such as `1, "x": 2` can't turn into a different valid object and
/// be silently truncated or overridden (#4603).
pub fn read_json_bytes_as_arrow(data: &[u8]) -> eyre::Result<ArrayData> {
    let as_string = || Value::String(String::from_utf8_lossy(data).into_owned());
    match serde_json::from_slice::<Value>(data) {
        // Fall back to a string if no arrow schema fits the value.
        Ok(value) => read_wrapped(value).or_else(|_| read_wrapped(as_string())),
        Err(_) => read_wrapped(as_string()),
    }
}

fn read_wrapped(value: Value) -> eyre::Result<ArrayData> {
    let wrapper = [serde_json::json!({ "inner": value })];
    let schema = arrow_json::reader::infer_json_schema_from_iterator(wrapper.iter().map(Ok))
        .context("failed to infer JSON schema")?;
    // Inference widens conflicting scalar types (e.g. `[1, "a"]`) to `Utf8`,
    // so the non-string values have to be coerced to match.
    read_json_value_as_arrow(&wrapper, Arc::new(schema), true)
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
