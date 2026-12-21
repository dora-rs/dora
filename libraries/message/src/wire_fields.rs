//! Fields that a JSON control-plane message carries beside the fields of its
//! Rust type.
//!
//! The control-plane enums are exhaustive and frozen for 1.x, so a variant
//! cannot grow a field without breaking Rust code that matches on it. Data
//! that has to travel with such a variant instead goes into a small serde
//! struct of its own, whose fields are merged into the variant's JSON object
//! on the way out and read back from it on the way in. An older peer ignores
//! the extra keys; a newer one defaults them when an older peer leaves them
//! out. The struct keeps the keys visible to the breaking-change gate, which
//! checks every serde type of this crate.

use serde::{Serialize, de::DeserializeOwned};
use serde_json::Value;

/// The JSON object of an externally tagged enum value: the payload of its
/// single variant.
fn payload(value: &Value) -> Option<&serde_json::Map<String, Value>> {
    match value.as_object()?.values().next()? {
        Value::Object(payload) if value.as_object()?.len() == 1 => Some(payload),
        _ => None,
    }
}

/// Merge the fields of `fields` into the variant object of `value`.
pub(crate) fn add(value: &mut Value, fields: &impl Serialize) -> Result<(), serde_json::Error> {
    let Value::Object(fields) = serde_json::to_value(fields)? else {
        return Err(serde::ser::Error::custom("wire fields must be a struct"));
    };
    if fields.is_empty() {
        return Ok(());
    }
    let payload = value
        .as_object_mut()
        .filter(|object| object.len() == 1)
        .and_then(|object| object.values_mut().next())
        .and_then(Value::as_object_mut)
        .ok_or_else(|| <serde_json::Error as serde::ser::Error>::custom("invalid message shape"))?;
    payload.extend(fields);
    Ok(())
}

/// Read `T` out of the variant object of `value`; the variant's own fields
/// are ignored. A value without a variant object yields `T::default()`.
pub(crate) fn read<T: DeserializeOwned + Default>(value: &Value) -> Result<T, serde_json::Error> {
    match payload(value) {
        Some(payload) => T::deserialize(payload),
        None => Ok(T::default()),
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    #[derive(Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    struct Extra {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        extra: Option<u32>,
    }

    #[test]
    fn add_merges_into_the_variant_object() {
        let mut value = json!({"Variant": {"a": 1}});
        super::add(&mut value, &Extra { extra: Some(2) }).unwrap();
        assert_eq!(value, json!({"Variant": {"a": 1, "extra": 2}}));
        assert_eq!(
            super::read::<Extra>(&value).unwrap(),
            Extra { extra: Some(2) }
        );
    }

    #[test]
    fn empty_fields_leave_any_value_alone() {
        for original in [json!({"Variant": {"a": 1}}), json!("Unit")] {
            let mut value = original.clone();
            super::add(&mut value, &Extra::default()).unwrap();
            assert_eq!(value, original);
            assert_eq!(super::read::<Extra>(&value).unwrap(), Extra::default());
        }
    }

    #[test]
    fn add_rejects_a_value_without_a_variant_object() {
        for mut value in [json!("Unit"), json!({"A": {}, "B": {}}), json!({"A": 1})] {
            assert!(super::add(&mut value, &Extra { extra: Some(2) }).is_err());
        }
    }
}
