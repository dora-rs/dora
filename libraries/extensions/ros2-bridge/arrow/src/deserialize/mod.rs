use super::{DUMMY_STRUCT_NAME, TypeInfo, serialize::string_bound};
use arrow::{
    array::{ArrayData, StructArray, make_array},
    datatypes::{DataType, Field},
};
use core::fmt;
use dora_ros2_bridge_msg_gen::types::Message;
use std::{borrow::Cow, fmt::Display, sync::Arc};

mod array;
mod primitive;
mod sequence;
mod string;

#[derive(Debug, Clone)]
pub struct StructDeserializer<'a> {
    type_info: Cow<'a, TypeInfo<'a>>,
}

impl<'a> StructDeserializer<'a> {
    pub fn new(type_info: Cow<'a, TypeInfo<'a>>) -> Self {
        Self { type_info }
    }

    /// Computes the Arrow [`DataType`] this deserializer produces, without
    /// requiring any input bytes.
    ///
    /// Used to build a length-0 child array for an empty `sequence<struct>`,
    /// where there is no element to infer the struct type from.
    pub(crate) fn struct_data_type(&self) -> Result<DataType, String> {
        struct_data_type(self.type_info.as_ref())
    }
}

/// Resolves the message definition referenced by `type_info`.
fn lookup_message<'a>(type_info: &'a TypeInfo<'a>) -> Result<&'a Message, String> {
    type_info
        .messages
        .get(type_info.package_name.as_ref())
        .and_then(|pkg| pkg.get(type_info.message_name.as_ref()))
        .ok_or_else(|| {
            format!(
                "could not find message type {}::{}",
                type_info.package_name, type_info.message_name
            )
        })
}

/// Builds the `DataType::Struct` produced when deserializing the message
/// referenced by `type_info`. The field types mirror the mapping used by the
/// deserializers in this module exactly, so a zero-row array built from this
/// type matches what an equivalent non-empty sequence would produce.
fn struct_data_type(type_info: &TypeInfo<'_>) -> Result<DataType, String> {
    use dora_ros2_bridge_msg_gen::types::{
        MemberType,
        primitives::{BasicType, NestableType},
    };

    fn nestable_data_type(t: &NestableType, type_info: &TypeInfo<'_>) -> Result<DataType, String> {
        Ok(match t {
            NestableType::BasicType(t) => match t {
                BasicType::I8 => DataType::Int8,
                BasicType::I16 => DataType::Int16,
                BasicType::I32 => DataType::Int32,
                BasicType::I64 => DataType::Int64,
                BasicType::U8 | BasicType::Char | BasicType::Byte => DataType::UInt8,
                BasicType::U16 => DataType::UInt16,
                BasicType::U32 => DataType::UInt32,
                BasicType::U64 => DataType::UInt64,
                BasicType::F32 => DataType::Float32,
                BasicType::F64 => DataType::Float64,
                BasicType::Bool => DataType::Boolean,
            },
            NestableType::GenericString(_) => DataType::Utf8,
            NestableType::NamedType(name) => struct_data_type(&TypeInfo {
                package_name: type_info.package_name.clone(),
                message_name: Cow::Owned(name.0.clone()),
                messages: type_info.messages.clone(),
            })?,
            NestableType::NamespacedType(reference) => {
                if reference.namespace != "msg" {
                    return Err(format!("field references non-message type {reference:?}"));
                }
                struct_data_type(&TypeInfo {
                    package_name: Cow::Owned(reference.package.clone()),
                    message_name: Cow::Owned(reference.name.clone()),
                    messages: type_info.messages.clone(),
                })?
            }
        })
    }

    fn list_data_type(
        value_type: &NestableType,
        type_info: &TypeInfo<'_>,
    ) -> Result<DataType, String> {
        let item = nestable_data_type(value_type, type_info)?;
        Ok(DataType::List(Arc::new(Field::new("item", item, true))))
    }

    let message = lookup_message(type_info)?;
    let mut fields = Vec::with_capacity(message.members.len());
    for member in &message.members {
        let data_type = match &member.r#type {
            MemberType::NestableType(t) => nestable_data_type(t, type_info)?,
            MemberType::Array(a) => list_data_type(&a.value_type, type_info)?,
            MemberType::Sequence(s) => list_data_type(&s.value_type, type_info)?,
            MemberType::BoundedSequence(s) => list_data_type(&s.value_type, type_info)?,
        };
        fields.push(Field::new(&member.name, data_type, true));
    }
    Ok(DataType::Struct(fields.into()))
}

impl<'de> serde::de::DeserializeSeed<'de> for StructDeserializer<'_> {
    type Value = ArrayData;

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let type_info = self.type_info.as_ref();
        let message = lookup_message(type_info).map_err(error)?;

        let visitor = StructVisitor { type_info, message };
        // A message with no fields still has ROS's one-byte member.
        let len = message.members.len().max(1);
        deserializer.deserialize_tuple_struct(DUMMY_STRUCT_NAME, len, visitor)
    }
}

struct StructVisitor<'a> {
    type_info: &'a TypeInfo<'a>,
    /// Message definition for `type_info`, resolved once in `deserialize` and
    /// reused here so `visit_seq` does not repeat the `messages` lookup (and the
    /// throwaway `HashMap` allocation) for every struct — including every
    /// element of a `sequence<struct>` / `struct[N]`.
    message: &'a Message,
}

impl<'de> serde::de::Visitor<'de> for StructVisitor<'_> {
    type Value = ArrayData;

    fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        formatter.write_str("a struct encoded as TupleStruct")
    }

    fn visit_seq<A>(self, mut data: A) -> Result<Self::Value, A::Error>
    where
        A: serde::de::SeqAccess<'de>,
    {
        let message = self.message;
        if message.members.is_empty() {
            // ROS gives a message with no fields one `uint8` member
            // (`structure_needs_at_least_one_member`); skip its byte so the
            // fields after a nested empty message are read from the right place.
            data.next_element::<u8>()?.ok_or_else(|| {
                serde::de::Error::invalid_length(0, &"the one byte of a message with no fields")
            })?;
        }

        let mut fields = vec![];
        for member in &message.members {
            let value = match &member.r#type {
                dora_ros2_bridge_msg_gen::types::MemberType::NestableType(t) => match t {
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::BasicType(t) => {
                        data.next_element_seed(primitive::PrimitiveDeserializer(t))?
                    }
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::NamedType(name) => {
                        data.next_element_seed(StructDeserializer {
                            type_info: Cow::Owned(TypeInfo {
                                package_name: Cow::Borrowed(&self.type_info.package_name),
                                message_name: Cow::Borrowed(&name.0),
                                messages: self.type_info.messages.clone(),
                            }),
                        })?
                    }
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::NamespacedType(
                        reference,
                    ) => {
                        if reference.namespace != "msg" {
                            return Err(error(format!(
                                "struct field {} references non-message type {reference:?}",
                                member.name
                            )));
                        }
                        data.next_element_seed(StructDeserializer {
                            type_info: Cow::Owned(TypeInfo {
                                package_name: Cow::Borrowed(&reference.package),
                                message_name: Cow::Borrowed(&reference.name),
                                messages: self.type_info.messages.clone(),
                            }),
                        })?
                    }
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::GenericString(t) => {
                        match t {
                            dora_ros2_bridge_msg_gen::types::primitives::GenericString::String | dora_ros2_bridge_msg_gen::types::primitives::GenericString::BoundedString(_)=> {
                                data.next_element_seed(string::StringDeserializer(string_bound(t)))?
                            },
                            dora_ros2_bridge_msg_gen::types::primitives::GenericString::WString | dora_ros2_bridge_msg_gen::types::primitives::GenericString::BoundedWString(_) => {
                                data.next_element_seed(string::WStringDeserializer(string_bound(t)))?
                            },
                        }
                    }
                },
                dora_ros2_bridge_msg_gen::types::MemberType::Array(a) => {
                    data.next_element_seed(array::ArrayDeserializer{ array_type : a, type_info: self.type_info})?
                },
                dora_ros2_bridge_msg_gen::types::MemberType::Sequence(s) => {
                    data.next_element_seed(sequence::SequenceDeserializer{item_type: &s.value_type, type_info: self.type_info})?
                },
                dora_ros2_bridge_msg_gen::types::MemberType::BoundedSequence(s) => {
                    let value = data.next_element_seed(sequence::SequenceDeserializer{ item_type: &s.value_type, type_info: self.type_info})?;
                    if let Some(value) = &value {
                        check_sequence_bound(value, s.max_size, &member.name)?;
                    }
                    value
                },
            };

            let value = value.ok_or_else(|| {
                error(format!(
                    "struct member {} not present in message",
                    member.name
                ))
            })?;

            fields.push((
                Arc::new(Field::new(&member.name, value.data_type().clone(), true)),
                make_array(value),
            ));
        }

        // A message type with zero fields (e.g. `std_msgs/msg/Empty`) yields an
        // empty `fields` vec. `StructArray::from(Vec<..>)` panics on an empty vec
        // because the array length is ambiguous, so build a length-1 empty-fields
        // struct explicitly instead.
        let struct_array: StructArray = if fields.is_empty() {
            StructArray::new_empty_fields(1, None)
        } else {
            fields.into()
        };

        Ok(struct_array.into())
    }
}

/// Rejects a received `T[<=N]` field with more than `N` elements: the
/// serializer refuses to publish one, so only a malformed or hostile sample
/// can carry it.
fn check_sequence_bound<E: serde::de::Error>(
    value: &ArrayData,
    max: usize,
    member: &str,
) -> Result<(), E> {
    // `value` is a one-row list; its child holds the sequence elements.
    let len = value.child_data().first().map_or(0, ArrayData::len);
    if len > max {
        return Err(error(format!(
            "received sequence {member} of {len} elements exceeds its bound of {max}"
        )));
    }
    Ok(())
}

fn error<E, T>(e: T) -> E
where
    T: Display,
    E: serde::de::Error,
{
    serde::de::Error::custom(e)
}

#[cfg(test)]
mod tests {
    use super::*;
    use arrow::array::{Array, AsArray};
    use byteorder::LittleEndian;
    use dora_ros2_bridge_msg_gen::types::{
        Member, MemberType, Message,
        primitives::{BasicType, NamedType, NestableType},
        sequences::Sequence,
    };
    use std::collections::HashMap;

    fn member(name: &str, r#type: MemberType) -> Member {
        Member {
            name: name.to_string(),
            r#type,
            default: None,
        }
    }

    /// Builds a `test_pkg` with a `Point { int32 x }` message and a
    /// `Container { int32 count; Point[] points }` message.
    fn container_messages() -> Arc<HashMap<String, HashMap<String, Message>>> {
        let point = Message {
            package: "test_pkg".to_string(),
            name: "Point".to_string(),
            members: vec![member(
                "x",
                MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
            )],
            constants: vec![],
        };
        let container = Message {
            package: "test_pkg".to_string(),
            name: "Container".to_string(),
            members: vec![
                member(
                    "count",
                    MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                ),
                member(
                    "points",
                    MemberType::Sequence(Sequence {
                        value_type: NestableType::NamedType(NamedType("Point".to_string())),
                    }),
                ),
            ],
            constants: vec![],
        };

        let mut package = HashMap::new();
        package.insert("Point".to_string(), point);
        package.insert("Container".to_string(), container);
        let mut messages = HashMap::new();
        messages.insert("test_pkg".to_string(), package);
        Arc::new(messages)
    }

    /// Regression test for #2033: an empty `sequence<struct>` field must not
    /// fail the whole message deserialize. Previously this hit
    /// `arrow::compute::concat` on an empty slice, which errors out.
    #[test]
    fn empty_struct_sequence_deserializes() {
        let messages = container_messages();
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_pkg"),
            message_name: Cow::Borrowed("Container"),
            messages,
        };

        // CDR (little-endian): int32 count = 42, then a sequence with a u32
        // length prefix of 0 (no elements).
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&42i32.to_le_bytes());
        bytes.extend_from_slice(&0u32.to_le_bytes());

        let seed = StructDeserializer::new(Cow::Owned(type_info));
        let mut deserializer = cdr_encoding::CdrDeserializer::<LittleEndian>::new(&bytes);
        let data = serde::de::DeserializeSeed::deserialize(seed, &mut deserializer)
            .expect("empty struct-sequence message must deserialize successfully");

        let array = make_array(data);
        let container = array.as_struct();
        let count = container
            .column_by_name("count")
            .unwrap()
            .as_primitive::<arrow::datatypes::Int32Type>();
        assert_eq!(count.value(0), 42);

        let points = container.column_by_name("points").unwrap().as_list::<i32>();
        // The outer list wraps the whole sequence in a single row.
        assert_eq!(points.len(), 1);
        let inner = points.value(0);
        // The sequence itself is empty.
        assert_eq!(inner.len(), 0);
        // ...but the child type is the correct `Point` struct.
        assert!(matches!(inner.data_type(), DataType::Struct(fields)
            if fields.len() == 1 && fields[0].name() == "x"));
    }

    /// Regression test for #2804: a message type with zero fields (e.g.
    /// `std_msgs/msg/Empty`) must not panic the deserializer. Previously
    /// `StructArray::from(Vec<..>)` panicked on the empty field vec because the
    /// array length was ambiguous, which poisoned the DDS cache lock held on the
    /// take path and killed the whole participant.
    #[test]
    fn empty_message_deserializes() {
        let empty = Message {
            package: "test_pkg".to_string(),
            name: "Empty".to_string(),
            members: vec![],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("Empty".to_string(), empty);
        let mut messages = HashMap::new();
        messages.insert("test_pkg".to_string(), package);

        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_pkg"),
            message_name: Cow::Borrowed("Empty"),
            messages: Arc::new(messages),
        };

        // ROS sends one byte for a message with no fields (its
        // `structure_needs_at_least_one_member`).
        let bytes: Vec<u8> = vec![0];

        let seed = StructDeserializer::new(Cow::Owned(type_info));
        let mut deserializer = cdr_encoding::CdrDeserializer::<LittleEndian>::new(&bytes);
        let data = serde::de::DeserializeSeed::deserialize(seed, &mut deserializer)
            .expect("empty message must deserialize successfully");

        let array = make_array(data);
        let empty = array.as_struct();
        // One struct row with no columns.
        assert_eq!(empty.len(), 1);
        assert_eq!(empty.num_columns(), 0);
    }

    /// `Outer { Empty e; int32 x }` as ROS writes it: the empty message's one
    /// byte, three bytes of padding, then `x`. Reading no byte for `e` would
    /// read `x` from the padding.
    #[test]
    fn a_nested_empty_message_from_ros_decodes_the_fields_after_it() {
        let empty = Message {
            package: "test_pkg".to_string(),
            name: "Empty".to_string(),
            members: vec![],
            constants: vec![],
        };
        let outer = Message {
            package: "test_pkg".to_string(),
            name: "Outer".to_string(),
            members: vec![
                member(
                    "e",
                    MemberType::NestableType(NestableType::NamedType(NamedType(
                        "Empty".to_string(),
                    ))),
                ),
                member(
                    "x",
                    MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                ),
            ],
            constants: vec![],
        };
        let package = HashMap::from([("Empty".to_string(), empty), ("Outer".to_string(), outer)]);
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_pkg"),
            message_name: Cow::Borrowed("Outer"),
            messages: Arc::new(HashMap::from([("test_pkg".to_string(), package)])),
        };

        let bytes = [0u8, 0, 0, 0, 7, 0, 0, 0];
        let seed = StructDeserializer::new(Cow::Owned(type_info));
        let mut deserializer = cdr_encoding::CdrDeserializer::<LittleEndian>::new(&bytes);
        let data = serde::de::DeserializeSeed::deserialize(seed, &mut deserializer)
            .expect("Outer must deserialize");

        let array = make_array(data);
        let x = array
            .as_struct()
            .column_by_name("x")
            .unwrap()
            .as_primitive::<arrow::datatypes::Int32Type>();
        assert_eq!(x.value(0), 7);
    }

    /// Decodes CDR `bytes` as a `test_pkg/Bounded` message with one member `v`.
    fn decode_one_member(r#type: MemberType, bytes: &[u8]) -> Result<ArrayData, String> {
        let message = Message {
            package: "test_pkg".to_string(),
            name: "Bounded".to_string(),
            members: vec![member("v", r#type)],
            constants: vec![],
        };
        let package = HashMap::from([("Bounded".to_string(), message)]);
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_pkg"),
            message_name: Cow::Borrowed("Bounded"),
            messages: Arc::new(HashMap::from([("test_pkg".to_string(), package)])),
        };
        let seed = StructDeserializer::new(Cow::Owned(type_info));
        let mut deserializer = cdr_encoding::CdrDeserializer::<LittleEndian>::new(bytes);
        serde::de::DeserializeSeed::deserialize(seed, &mut deserializer).map_err(|e| e.to_string())
    }

    /// CDR of an `int32[]` holding `values`.
    fn cdr_i32_sequence(values: &[i32]) -> Vec<u8> {
        let mut bytes = (values.len() as u32).to_le_bytes().to_vec();
        for v in values {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
        bytes
    }

    /// CDR of a `string`: length with the NUL, the bytes, the NUL.
    fn cdr_string(s: &str) -> Vec<u8> {
        let mut bytes = (s.len() as u32 + 1).to_le_bytes().to_vec();
        bytes.extend_from_slice(s.as_bytes());
        bytes.push(0);
        bytes
    }

    #[test]
    fn a_received_bounded_sequence_longer_than_its_bound_is_rejected() {
        use dora_ros2_bridge_msg_gen::types::sequences::BoundedSequence;
        let int32_upto_2 = || {
            MemberType::BoundedSequence(BoundedSequence {
                value_type: NestableType::BasicType(BasicType::I32),
                max_size: 2,
            })
        };

        decode_one_member(int32_upto_2(), &cdr_i32_sequence(&[1, 2]))
            .expect("a sequence at its bound must decode");
        let err = decode_one_member(int32_upto_2(), &cdr_i32_sequence(&[1, 2, 3]))
            .expect_err("a sequence past its bound must be rejected");
        assert!(err.contains("exceeds its bound of 2"), "{err}");
    }

    #[test]
    fn a_received_bounded_string_longer_than_its_bound_is_rejected() {
        use dora_ros2_bridge_msg_gen::types::primitives::GenericString;
        let string_upto_3 = || {
            MemberType::NestableType(NestableType::GenericString(GenericString::BoundedString(3)))
        };

        decode_one_member(string_upto_3(), &cdr_string("abc"))
            .expect("a string at its bound must decode");
        let err = decode_one_member(string_upto_3(), &cdr_string("abcd"))
            .expect_err("a string past its bound must be rejected");
        assert!(err.contains("exceeds its bound of 3"), "{err}");
    }

    #[test]
    fn a_received_element_of_a_bounded_string_sequence_is_bound_checked() {
        use dora_ros2_bridge_msg_gen::types::primitives::GenericString;
        let strings_upto_3 = || {
            MemberType::Sequence(Sequence {
                value_type: NestableType::GenericString(GenericString::BoundedString(3)),
            })
        };
        let cdr_strings = |items: &[&str]| {
            let mut bytes = (items.len() as u32).to_le_bytes().to_vec();
            for item in items {
                // Each string length prefix is 4-byte aligned.
                while !bytes.len().is_multiple_of(4) {
                    bytes.push(0);
                }
                bytes.extend_from_slice(&cdr_string(item));
            }
            bytes
        };

        decode_one_member(strings_upto_3(), &cdr_strings(&["ab", "abc"]))
            .expect("elements at their bound must decode");
        let err = decode_one_member(strings_upto_3(), &cdr_strings(&["ab", "abcd"]))
            .expect_err("an element past its bound must be rejected");
        assert!(err.contains("exceeds its bound of 3"), "{err}");
    }
}
