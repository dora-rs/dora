use arrow::{
    array::{
        Array, ArrayData, BooleanBuilder, ListArray, ListBuilder, PrimitiveBuilder, StringBuilder,
    },
    buffer::OffsetBuffer,
    datatypes::{self, ArrowPrimitiveType, Field},
};
use core::fmt;
use dora_ros2_bridge_msg_gen::types::primitives::{self, BasicType, NestableType};
use serde::Deserialize;
use std::{borrow::Cow, ops::Deref, sync::Arc};

use crate::{TypeInfo, serialize::string_bound};

use super::{StructDeserializer, error, string::check_bound};

/// Maximum number of elements allowed in a deserialized sequence.
/// This prevents unbounded allocations from malformed CDR packets.
/// 16 million elements is ~128 MB for f64 or ~16 MB for u8.
pub(super) const MAX_SEQUENCE_ELEMENTS: usize = 16_000_000;

pub struct SequenceDeserializer<'a> {
    pub item_type: &'a NestableType,
    pub type_info: &'a TypeInfo<'a>,
}

impl<'de> serde::de::DeserializeSeed<'de> for SequenceDeserializer<'_> {
    type Value = ArrayData;

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        if let NestableType::BasicType(BasicType::U8 | BasicType::Char | BasicType::Byte) =
            self.item_type
        {
            // A CDR byte sequence is a length prefix followed by the raw bytes,
            // which is exactly what `deserialize_bytes` reads: copy them in one
            // go instead of one `next_element` call per byte (images, point
            // clouds and other large payloads are byte sequences). This
            // relies on cdr-encoding >= 0.11, whose `serialize_bytes` /
            // `deserialize_bytes` carry the u32 length prefix (0.10 did not);
            // `byte_sequences_keep_the_cdr_wire_layout` pins the layout.
            return deserializer.deserialize_bytes(ByteSequenceVisitor);
        }
        deserializer.deserialize_seq(SequenceVisitor {
            item_type: self.item_type,
            type_info: self.type_info,
        })
    }
}

struct ByteSequenceVisitor;

impl<'de> serde::de::Visitor<'de> for ByteSequenceVisitor {
    type Value = ArrayData;

    fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        write!(formatter, "a byte sequence")
    }

    fn visit_bytes<E>(self, bytes: &[u8]) -> Result<Self::Value, E>
    where
        E: serde::de::Error,
    {
        if bytes.len() > MAX_SEQUENCE_ELEMENTS {
            return Err(error(format!(
                "sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
            )));
        }
        let values = arrow::array::UInt8Array::from(bytes.to_vec());
        // wrap array into list of length 1
        let list = ListArray::new(
            Arc::new(Field::new_list_field(values.data_type().clone(), true)),
            OffsetBuffer::from_lengths([values.len()]),
            Arc::new(values),
            None,
        );
        Ok(list.to_data())
    }

    // Formats that encode bytes as a plain sequence of `u8`.
    fn visit_seq<A>(self, seq: A) -> Result<Self::Value, A::Error>
    where
        A: serde::de::SeqAccess<'de>,
    {
        deserialize_primitive_seq::<_, datatypes::UInt8Type>(seq)
    }
}

pub struct SequenceVisitor<'a> {
    pub item_type: &'a NestableType,
    pub type_info: &'a TypeInfo<'a>,
}

impl<'de> serde::de::Visitor<'de> for SequenceVisitor<'_> {
    type Value = ArrayData;

    fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        write!(formatter, "a sequence")
    }

    fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
    where
        A: serde::de::SeqAccess<'de>,
    {
        match &self.item_type {
            NestableType::BasicType(t) => match t {
                BasicType::I8 => deserialize_primitive_seq::<_, datatypes::Int8Type>(seq),
                BasicType::I16 => deserialize_primitive_seq::<_, datatypes::Int16Type>(seq),
                BasicType::I32 => deserialize_primitive_seq::<_, datatypes::Int32Type>(seq),
                BasicType::I64 => deserialize_primitive_seq::<_, datatypes::Int64Type>(seq),
                BasicType::U8 | BasicType::Char | BasicType::Byte => {
                    deserialize_primitive_seq::<_, datatypes::UInt8Type>(seq)
                }
                BasicType::U16 => deserialize_primitive_seq::<_, datatypes::UInt16Type>(seq),
                BasicType::U32 => deserialize_primitive_seq::<_, datatypes::UInt32Type>(seq),
                BasicType::U64 => deserialize_primitive_seq::<_, datatypes::UInt64Type>(seq),
                BasicType::F32 => deserialize_primitive_seq::<_, datatypes::Float32Type>(seq),
                BasicType::F64 => deserialize_primitive_seq::<_, datatypes::Float64Type>(seq),
                BasicType::Bool => {
                    let mut array = BooleanBuilder::new();
                    let mut count = 0usize;
                    while let Some(value) = seq.next_element()? {
                        count += 1;
                        if count > MAX_SEQUENCE_ELEMENTS {
                            return Err(error(format!(
                                "bool sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
                            )));
                        }
                        array.append_value(value);
                    }
                    let mut list = ListBuilder::new(array);
                    list.append(true);
                    Ok(list.finish().into())
                }
            },
            NestableType::NamedType(name) => {
                let deserializer = StructDeserializer {
                    type_info: Cow::Owned(TypeInfo {
                        package_name: Cow::Borrowed(&self.type_info.package_name),
                        message_name: Cow::Borrowed(&name.0),
                        messages: self.type_info.messages.clone(),
                    }),
                };
                deserialize_struct_seq(&mut seq, deserializer)
            }
            NestableType::NamespacedType(reference) => {
                if reference.namespace != "msg" {
                    return Err(error(format!(
                        "sequence item references non-message type {reference:?}",
                    )));
                }
                let deserializer = StructDeserializer {
                    type_info: Cow::Owned(TypeInfo {
                        package_name: Cow::Borrowed(&reference.package),
                        message_name: Cow::Borrowed(&reference.name),
                        messages: self.type_info.messages.clone(),
                    }),
                };
                deserialize_struct_seq(&mut seq, deserializer)
            }
            NestableType::GenericString(t) => match t {
                primitives::GenericString::String | primitives::GenericString::BoundedString(_) => {
                    let mut array = StringBuilder::new();
                    let mut count = 0usize;
                    while let Some(value) = seq.next_element::<String>()? {
                        count += 1;
                        if count > MAX_SEQUENCE_ELEMENTS {
                            return Err(error(format!(
                                "string sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
                            )));
                        }
                        check_bound("string", value.len(), string_bound(t))?;
                        array.append_value(value);
                    }
                    let mut list = ListBuilder::new(array);
                    list.append(true);
                    Ok(list.finish().into())
                }
                primitives::GenericString::WString
                | primitives::GenericString::BoundedWString(_) => {
                    let mut array = StringBuilder::new();
                    let mut count = 0usize;
                    while let Some(u16_vec) = seq.next_element::<Vec<u16>>()? {
                        count += 1;
                        if count > MAX_SEQUENCE_ELEMENTS {
                            return Err(error(format!(
                                "wstring sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
                            )));
                        }
                        check_bound("wstring", u16_vec.len(), string_bound(t))?;
                        let utf8 =
                            String::from_utf16(&u16_vec).map_err(serde::de::Error::custom)?;
                        array.append_value(utf8);
                    }
                    let mut list = ListBuilder::new(array);
                    list.append(true);
                    Ok(list.finish().into())
                }
            },
        }
    }
}

fn deserialize_struct_seq<'de, A>(
    seq: &mut A,
    deserializer: StructDeserializer<'_>,
) -> Result<ArrayData, <A as serde::de::SeqAccess<'de>>::Error>
where
    A: serde::de::SeqAccess<'de>,
{
    let mut values = Vec::new();
    while let Some(value) = seq.next_element_seed(deserializer.clone())? {
        if values.len() >= MAX_SEQUENCE_ELEMENTS {
            return Err(error(format!(
                "struct sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
            )));
        }
        values.push(arrow::array::make_array(value));
    }

    // `arrow::compute::concat` errors on an empty slice, so an empty
    // `sequence<struct>` (e.g. `MarkerArray.markers`, `Path.poses`,
    // `DiagnosticArray.status`) would otherwise fail the whole message
    // deserialize. Build a length-0 array of the correct child type instead.
    let concatenated = if values.is_empty() {
        let child_type = deserializer.struct_data_type().map_err(error)?;
        arrow::array::new_empty_array(&child_type)
    } else {
        let refs: Vec<_> = values.iter().map(|a| a.deref()).collect();
        arrow::compute::concat(&refs).map_err(super::error)?
    };

    let list = ListArray::try_new(
        Arc::new(Field::new("item", concatenated.data_type().clone(), true)),
        OffsetBuffer::from_lengths([concatenated.len()]),
        concatenated,
        None,
    )
    .map_err(error)?;

    Ok(list.to_data())
}

fn deserialize_primitive_seq<'de, S, T>(
    mut seq: S,
) -> Result<ArrayData, <S as serde::de::SeqAccess<'de>>::Error>
where
    S: serde::de::SeqAccess<'de>,
    T: ArrowPrimitiveType,
    T::Native: Deserialize<'de>,
{
    let mut array = PrimitiveBuilder::<T>::new();
    let mut count = 0usize;
    while let Some(value) = seq.next_element::<T::Native>()? {
        count += 1;
        if count > MAX_SEQUENCE_ELEMENTS {
            return Err(error(format!(
                "sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
            )));
        }
        array.append_value(value);
    }
    // wrap array into list of length 1
    let mut list = ListBuilder::new(array);
    list.append(true);
    Ok(list.finish().into())
}
