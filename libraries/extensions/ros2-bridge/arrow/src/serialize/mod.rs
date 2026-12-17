use std::{borrow::Cow, collections::HashMap, fmt::Display};

use arrow::{
    array::{Array, ArrayRef, AsArray},
    error,
};
use dora_ros2_bridge_msg_gen::types::{
    MemberType,
    primitives::{GenericString, NestableType},
};
use eyre::Context;
use serde::ser::SerializeTupleStruct;

use super::{DUMMY_STRUCT_NAME, TypeInfo};

mod array;
pub mod defaults;
mod primitive;
mod sequence;

#[derive(Debug, Clone)]
pub struct TypedValue<'a> {
    pub value: &'a ArrayRef,
    pub type_info: &'a TypeInfo<'a>,
}

impl serde::Serialize for TypedValue<'_> {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let empty = HashMap::new();
        let package_messages = self
            .type_info
            .messages
            .get(self.type_info.package_name.as_ref())
            .unwrap_or(&empty);
        let message = package_messages
            .get(self.type_info.message_name.as_ref())
            .ok_or_else(|| {
                error(format!(
                    "could not find message type {}::{}",
                    self.type_info.package_name, self.type_info.message_name
                ))
            })?;

        let input = self.value.as_struct_opt().ok_or_else(|| {
            error(format!(
                "expected struct array for message: {}, with following format: {:#?} \n But, got type: {:#?}",
               self.type_info.message_name, message, self.value.data_type()
            ))
        })?;
        for column_name in input.column_names() {
            if !message.members.iter().any(|m| m.name == column_name) {
                Err(error(format!(
                    "given struct has unknown field {column_name}"
                )))?;
            }
        }
        if input.len() > 1 {
            Err(error(format!(
                "expected single struct instance, got struct array with {} entries",
                input.len()
            )))?;
        }
        // A null message, e.g. a null element of an `Inner[]` sequence, would
        // otherwise go out as its masked child values.
        if !input.is_empty() && input.is_null(0) {
            Err(error(format!(
                "a {} message is null, but ROS2 messages cannot represent null",
                self.type_info.message_name
            )))?;
        }
        let len = message.members.len().max(1);
        let mut s = serializer.serialize_tuple_struct(DUMMY_STRUCT_NAME, len)?;
        if message.members.is_empty() {
            // ROS gives a message with no fields one `uint8` member
            // (`structure_needs_at_least_one_member`), so it is one byte.
            s.serialize_field(&0u8)?;
        }
        for field in message.members.iter() {
            let column: Cow<_> = match input.column_by_name(&field.name) {
                Some(input) => Cow::Borrowed(input),
                None => {
                    let default = defaults::default_for_member(
                        field,
                        &self.type_info.package_name,
                        &self.type_info.messages,
                    )
                    .with_context(|| {
                        format!(
                            "failed to calculate default value for field {}.{}",
                            message.name, field.name
                        )
                    })
                    .map_err(|e| error(format!("{e:?}")))?;
                    Cow::Owned(arrow::array::make_array(default))
                }
            };

            // A ROS2 field always has a value. A null row would otherwise go
            // out as whatever its masked buffers hold: for a sequence, array
            // or nested message, values the producer never meant to send.
            if !column.is_empty() && column.is_null(0) {
                return Err(error(format!(
                    "field {}.{} is null, but ROS2 messages cannot represent null",
                    message.name, field.name
                )));
            }
            self.serialize_field::<S>(field, column, &mut s)
                .map_err(|e| {
                    error(format!(
                        "failed to serialize field {}.{}: {e}",
                        message.name, field.name
                    ))
                })?;
        }
        s.end()
    }
}

impl TypedValue<'_> {
    fn serialize_field<S>(
        &self,
        field: &dora_ros2_bridge_msg_gen::types::Member,
        column: Cow<'_, std::sync::Arc<dyn Array>>,
        s: &mut S::SerializeTupleStruct,
    ) -> Result<(), S::Error>
    where
        S: serde::Serializer,
    {
        match &field.r#type {
            MemberType::NestableType(t) => match t {
                NestableType::BasicType(t) => {
                    s.serialize_field(&primitive::SerializeWrapper {
                        t,
                        column: column.as_ref(),
                    })?;
                }
                NestableType::NamedType(name) => {
                    let referenced_value = &TypedValue {
                        value: column.as_ref(),
                        type_info: &TypeInfo {
                            package_name: Cow::Borrowed(&self.type_info.package_name),
                            message_name: Cow::Borrowed(&name.0),
                            messages: self.type_info.messages.clone(),
                        },
                    };
                    s.serialize_field(&referenced_value)?;
                }
                NestableType::NamespacedType(reference) => {
                    if reference.namespace != "msg" {
                        return Err(error(format!(
                            "struct field {} references non-message type {reference:?}",
                            field.name
                        )));
                    }

                    let referenced_value: &TypedValue<'_> = &TypedValue {
                        value: column.as_ref(),
                        type_info: &TypeInfo {
                            package_name: Cow::Borrowed(&reference.package),
                            message_name: Cow::Borrowed(&reference.name),
                            messages: self.type_info.messages.clone(),
                        },
                    };
                    s.serialize_field(&referenced_value)?;
                }
                NestableType::GenericString(t) => match t {
                    GenericString::String | GenericString::BoundedString(_) => {
                        let string = if let Some(string_array) = column.as_string_opt::<i32>() {
                            check_single_element(string_array.len(), "StringArray")?;
                            check_not_null(string_array, "StringArray")?;
                            string_array.value(0)
                        } else {
                            let string_array = column
                                .as_string_opt::<i64>()
                                .ok_or_else(|| error("expected string array"))?;
                            check_single_element(string_array.len(), "LargeStringArray")?;
                            check_not_null(string_array, "LargeStringArray")?;
                            string_array.value(0)
                        };
                        check_string_bound(string, string_bound(t))?;
                        s.serialize_field(string)?;
                    }
                    GenericString::WString | GenericString::BoundedWString(_) => {
                        let string = if let Some(string_array) = column.as_string_opt::<i32>() {
                            check_single_element(string_array.len(), "StringArray (WString)")?;
                            check_not_null(string_array, "StringArray (WString)")?;
                            string_array.value(0)
                        } else {
                            let string_array = column
                                .as_string_opt::<i64>()
                                .ok_or_else(|| error("expected string array for WString"))?;
                            check_single_element(string_array.len(), "LargeStringArray (WString)")?;
                            check_not_null(string_array, "LargeStringArray (WString)")?;
                            string_array.value(0)
                        };
                        s.serialize_field(&encode_wstring(string, string_bound(t))?)?;
                    }
                },
            },
            dora_ros2_bridge_msg_gen::types::MemberType::Array(a) => {
                s.serialize_field(&array::ArraySerializeWrapper {
                    array_info: a,
                    column: column.as_ref(),
                    type_info: self.type_info,
                })?;
            }
            dora_ros2_bridge_msg_gen::types::MemberType::Sequence(v) => {
                s.serialize_field(&sequence::SequenceSerializeWrapper {
                    item_type: &v.value_type,
                    column: column.as_ref(),
                    type_info: self.type_info,
                    max_size: None,
                })?;
            }
            dora_ros2_bridge_msg_gen::types::MemberType::BoundedSequence(v) => {
                s.serialize_field(&sequence::SequenceSerializeWrapper {
                    item_type: &v.value_type,
                    column: column.as_ref(),
                    type_info: self.type_info,
                    max_size: Some(v.max_size),
                })?;
            }
        }
        Ok(())
    }
}

fn error<E, T>(e: T) -> E
where
    T: Display,
    E: serde::ser::Error,
{
    serde::ser::Error::custom(e)
}

fn check_single_element<E: serde::ser::Error>(len: usize, type_name: &str) -> Result<(), E> {
    if len != 1 {
        return Err(serde::ser::Error::custom(format!(
            "expected single-element {type_name}, got length {len}"
        )));
    }
    Ok(())
}

/// Reject a null in a single-element scalar/string field column.
///
/// ROS2 messages (and the CDR wire format) have no null concept, but
/// `Array::value(0)` returns the physical buffer slot regardless of the
/// validity bit — for a null it silently yields a default (`0`/`false`/`""`).
/// Serializing that would invent a value the producer never sent, so reject it
/// instead, matching the sibling `arrow-convert` and `mavlink2-bridge` layers
/// which also refuse nulls rather than substitute a default. Callers must have
/// already checked that the column has exactly one element.
fn check_not_null<E: serde::ser::Error>(
    array: &dyn arrow::array::Array,
    type_name: &str,
) -> Result<(), E> {
    if array.is_null(0) {
        return Err(serde::ser::Error::custom(format!(
            "{type_name} field is null at row 0, but ROS2 messages cannot represent null"
        )));
    }
    Ok(())
}

/// The maximum length of a `string<=N>` (bytes) or `wstring<=N>` (UTF-16
/// code units), or `None` for an unbounded `string`/`wstring`.
pub(crate) fn string_bound(ty: &GenericString) -> Option<usize> {
    match ty {
        GenericString::BoundedString(max) | GenericString::BoundedWString(max) => Some(*max),
        GenericString::String | GenericString::WString => None,
    }
}

/// Reject a `string<=N>` value longer than `N` bytes.
///
/// Applies to a scalar field and to every element of a `string<=N>[]` /
/// `string<=N>[M]` column alike: ROS bounds each string, wherever it sits.
fn check_string_bound<E: serde::ser::Error>(string: &str, bound: Option<usize>) -> Result<(), E> {
    match bound {
        Some(max) if string.len() > max => Err(error(format!(
            "string length {} exceeds BoundedString max {max}",
            string.len()
        ))),
        _ => Ok(()),
    }
}

/// Encode a `wstring` as UTF-16, rejecting a `wstring<=N>` value longer than
/// `N` code units.
fn encode_wstring<E: serde::ser::Error>(string: &str, bound: Option<usize>) -> Result<Vec<u16>, E> {
    let utf16: Vec<u16> = string.encode_utf16().collect();
    match bound {
        Some(max) if utf16.len() > max => Err(error(format!(
            "wstring length {} exceeds BoundedWString max {max}",
            utf16.len()
        ))),
        _ => Ok(utf16),
    }
}

/// Reject a null element in a ROS2 `string[]`/`string[N]` (or wstring) column.
///
/// The scalar-string path already refuses nulls via [`check_not_null`]; the
/// array and sequence string paths must honor the same invariant. A ROS2 string
/// array element is non-nullable on the CDR wire, so a null in the Arrow column
/// would otherwise be silently encoded as `""` — inventing an empty string the
/// producer never sent. Reject it instead, matching the scalar path and the
/// sibling `arrow-convert`/`mavlink2-bridge` layers that also refuse nulls
/// rather than substitute a default.
fn reject_null_string_element<E: serde::ser::Error>(
    element: Option<&str>,
    index: usize,
) -> Result<&str, E> {
    element.ok_or_else(|| {
        serde::ser::Error::custom(format!(
            "string array element at index {index} is null, but ROS2 messages cannot represent null"
        ))
    })
}

/// Reject a null element in a ROS2 numeric/bool `T[]`/`T[N]` column.
///
/// The scalar-primitive and scalar-bool paths already refuse nulls via
/// [`check_not_null`]; the array and sequence primitive/bool paths must honor
/// the same invariant. `PrimitiveArray::values()` / `BooleanArray::values()`
/// return the raw value buffer, so a null slot silently reads as the buffer
/// default (`0` / `false`) — inventing a value the producer never sent. Reject
/// it instead, matching the scalar path and the string-element helper
/// [`reject_null_string_element`] introduced in #3254.
fn reject_null_element<E: serde::ser::Error>(
    array: &dyn arrow::array::Array,
    type_name: &str,
) -> Result<(), E> {
    if array.null_count() == 0 {
        return Ok(());
    }
    let index = (0..array.len())
        .find(|&i| array.is_null(i))
        .unwrap_or_default();
    Err(serde::ser::Error::custom(format!(
        "{type_name} element at index {index} is null, but ROS2 messages cannot represent null"
    )))
}

/// Guard for fixed-size array fields: a ROS2 `T[N]` array has no length prefix
/// on the CDR wire, so the Arrow column must have exactly `expected` elements.
/// A mismatch would otherwise emit the wrong element count into a fixed tuple
/// and silently corrupt the message (dora-rs/dora#2027).
fn check_array_len<E: serde::ser::Error>(actual: usize, expected: usize) -> Result<(), E> {
    if actual != expected {
        return Err(serde::ser::Error::custom(format!(
            "expected array with length {expected}, got length {actual}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::{collections::HashMap, sync::Arc};

    use arrow::{
        array::{ArrayRef, Int32Array, StringArray, StructArray},
        buffer::NullBuffer,
        datatypes::{DataType, Field},
    };
    use byteorder::LittleEndian;
    use dora_ros2_bridge_msg_gen::types::{
        Member, MemberType, Message,
        primitives::{BasicType, GenericString, NestableType},
    };

    use super::*;

    /// A one-field message whose single member has the given name/type.
    fn single_field_message(
        field: &str,
        ty: NestableType,
    ) -> Arc<HashMap<String, HashMap<String, Message>>> {
        let message = Message {
            package: "test_msgs".to_string(),
            name: "OneField".to_string(),
            members: vec![Member {
                name: field.to_string(),
                r#type: MemberType::NestableType(ty),
                default: None,
            }],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("OneField".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_msgs".to_string(), package);
        Arc::new(messages)
    }

    fn struct_of(field: &str, data_type: DataType, column: ArrayRef) -> ArrayRef {
        Arc::new(StructArray::from(vec![(
            Arc::new(Field::new(field, data_type, true)),
            column,
        )])) as ArrayRef
    }

    fn serialize(
        messages: &Arc<HashMap<String, HashMap<String, Message>>>,
        value: &ArrayRef,
    ) -> Result<Vec<u8>, String> {
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("OneField"),
            messages: messages.clone(),
        };
        let typed = TypedValue {
            value,
            type_info: &type_info,
        };
        cdr_encoding::to_vec::<_, LittleEndian>(&typed).map_err(|e| e.to_string())
    }

    #[test]
    fn null_scalar_field_is_rejected() {
        let messages = single_field_message("x", NestableType::BasicType(BasicType::I32));
        // A present value serializes fine...
        let ok = struct_of(
            "x",
            DataType::Int32,
            Arc::new(Int32Array::from(vec![Some(7)])),
        );
        assert!(serialize(&messages, &ok).is_ok());
        // ...but a null must be rejected rather than silently encoded as 0.
        let null = struct_of("x", DataType::Int32, Arc::new(Int32Array::from(vec![None])));
        let err = serialize(&messages, &null).unwrap_err();
        assert!(
            err.to_string().contains("null"),
            "expected a null-rejection error, got: {err}"
        );
    }

    #[test]
    fn null_string_field_is_rejected() {
        let messages =
            single_field_message("s", NestableType::GenericString(GenericString::String));
        let ok = struct_of(
            "s",
            DataType::Utf8,
            Arc::new(StringArray::from(vec![Some("hi")])),
        );
        assert!(serialize(&messages, &ok).is_ok());
        let null = struct_of(
            "s",
            DataType::Utf8,
            Arc::new(StringArray::from(vec![Option::<&str>::None])),
        );
        let err = serialize(&messages, &null).unwrap_err();
        assert!(
            err.to_string().contains("null"),
            "expected a null-rejection error, got: {err}"
        );
    }

    /// A null nested-message row must error too, not go out as its masked
    /// child values (here `x = 7`).
    #[test]
    fn null_nested_message_field_is_rejected() {
        let mut messages = Arc::unwrap_or_clone(single_field_message(
            "inner",
            NestableType::NamedType(dora_ros2_bridge_msg_gen::types::primitives::NamedType(
                "Inner".to_string(),
            )),
        ));
        let inner_message = Message {
            package: "test_msgs".to_string(),
            name: "Inner".to_string(),
            members: vec![Member {
                name: "x".to_string(),
                r#type: MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                default: None,
            }],
            constants: vec![],
        };
        messages
            .get_mut("test_msgs")
            .unwrap()
            .insert("Inner".to_string(), inner_message);
        let messages = Arc::new(messages);

        let inner_fields = vec![Arc::new(Field::new("x", DataType::Int32, true))];
        let value = |nulls| {
            let inner = StructArray::new(
                inner_fields.clone().into(),
                vec![Arc::new(Int32Array::from(vec![7])) as ArrayRef],
                nulls,
            );
            struct_of(
                "inner",
                DataType::Struct(inner_fields.clone().into()),
                Arc::new(inner),
            )
        };
        assert!(serialize(&messages, &value(None)).is_ok());
        let err = serialize(&messages, &value(Some(NullBuffer::new_null(1)))).unwrap_err();
        assert!(
            err.contains("inner is null"),
            "expected a null-rejection error, got: {err}"
        );
    }

    /// A null element of a sequence or array of messages must error too: its
    /// child columns still hold values (here `x = 0`).
    #[test]
    fn null_nested_message_element_is_rejected() {
        use arrow::array::ListArray;
        use arrow::buffer::OffsetBuffer;
        use dora_ros2_bridge_msg_gen::types::primitives::NamedType;
        use dora_ros2_bridge_msg_gen::types::sequences::{Array, Sequence};

        let inner_type = || NestableType::NamedType(NamedType("Inner".to_string()));
        let inner_fields = vec![Arc::new(Field::new("x", DataType::Int32, true))];
        let items = |nulls| {
            let inner = StructArray::new(
                inner_fields.clone().into(),
                vec![Arc::new(Int32Array::from(vec![1, 0])) as ArrayRef],
                nulls,
            );
            let item_field = Arc::new(Field::new(
                "item",
                DataType::Struct(inner_fields.clone().into()),
                true,
            ));
            let list = ListArray::new(
                item_field.clone(),
                OffsetBuffer::from_lengths([2]),
                Arc::new(inner),
                None,
            );
            struct_of("items", DataType::List(item_field), Arc::new(list))
        };

        for member_type in [
            MemberType::Sequence(Sequence {
                value_type: inner_type(),
            }),
            MemberType::Array(Array {
                value_type: inner_type(),
                size: 2,
            }),
        ] {
            let messages = Arc::new(HashMap::from([(
                "test_msgs".to_string(),
                HashMap::from([
                    (
                        "OneField".to_string(),
                        Message {
                            package: "test_msgs".to_string(),
                            name: "OneField".to_string(),
                            members: vec![Member {
                                name: "items".to_string(),
                                r#type: member_type.clone(),
                                default: None,
                            }],
                            constants: vec![],
                        },
                    ),
                    (
                        "Inner".to_string(),
                        Message {
                            package: "test_msgs".to_string(),
                            name: "Inner".to_string(),
                            members: vec![Member {
                                name: "x".to_string(),
                                r#type: MemberType::NestableType(NestableType::BasicType(
                                    BasicType::I32,
                                )),
                                default: None,
                            }],
                            constants: vec![],
                        },
                    ),
                ]),
            )]));
            assert!(
                serialize(&messages, &items(None)).is_ok(),
                "{member_type:?} without nulls must serialize"
            );
            let err = serialize(&messages, &items(Some(NullBuffer::from(vec![true, false]))))
                .unwrap_err();
            assert!(
                err.contains("Inner message is null"),
                "{member_type:?}: expected a null-rejection error, got: {err}"
            );
        }
    }

    /// `test_msgs/Empty` (no fields) and `test_msgs/Outer { Empty e; int32 x }`.
    fn empty_and_outer() -> Arc<HashMap<String, HashMap<String, Message>>> {
        use dora_ros2_bridge_msg_gen::types::primitives::NamedType;
        let mut package = HashMap::new();
        for (name, members) in [
            ("Empty", vec![]),
            (
                "Outer",
                vec![
                    Member {
                        name: "e".to_string(),
                        r#type: MemberType::NestableType(NestableType::NamedType(NamedType(
                            "Empty".to_string(),
                        ))),
                        default: None,
                    },
                    Member {
                        name: "x".to_string(),
                        r#type: MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                        default: None,
                    },
                ],
            ),
        ] {
            let message = Message {
                package: "test_msgs".to_string(),
                name: name.to_string(),
                members,
                constants: vec![],
            };
            package.insert(name.to_string(), message);
        }
        Arc::new(HashMap::from([("test_msgs".to_string(), package)]))
    }

    fn serialize_as(
        messages: &Arc<HashMap<String, HashMap<String, Message>>>,
        message_name: &str,
        value: &ArrayRef,
    ) -> Vec<u8> {
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed(message_name),
            messages: messages.clone(),
        };
        let typed = TypedValue {
            value,
            type_info: &type_info,
        };
        cdr_encoding::to_vec::<_, LittleEndian>(&typed).unwrap()
    }

    /// ROS gives a message with no fields one `uint8` member
    /// (`structure_needs_at_least_one_member`, from rosidl_adapter's
    /// `struct.idl.em`), so it is one byte on the wire, nested or not.
    #[test]
    fn an_empty_message_is_one_byte_like_ros() {
        let messages = empty_and_outer();
        let empty: ArrayRef = Arc::new(StructArray::new_empty_fields(1, None));
        assert_eq!(serialize_as(&messages, "Empty", &empty), [0]);

        let outer: ArrayRef = Arc::new(StructArray::from(vec![
            (
                Arc::new(Field::new(
                    "e",
                    DataType::Struct(arrow::datatypes::Fields::empty()),
                    true,
                )),
                empty,
            ),
            (
                Arc::new(Field::new("x", DataType::Int32, true)),
                Arc::new(Int32Array::from(vec![7])) as ArrayRef,
            ),
        ]));
        // The byte, three bytes of padding to align the int32, then `x`.
        assert_eq!(
            serialize_as(&messages, "Outer", &outer),
            [0, 0, 0, 0, 7, 0, 0, 0]
        );
    }
}
