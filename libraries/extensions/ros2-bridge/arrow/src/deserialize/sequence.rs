use arrow::{
    array::{
        ArrayBuilder, BooleanBuilder, ListBuilder, PrimitiveBuilder, StringBuilder, StructBuilder,
        UInt8Builder,
    },
    datatypes::{self, ArrowPrimitiveType},
};
use core::fmt;
use dora_ros2_bridge_msg_gen::types::primitives::{self, BasicType, NestableType};
use serde::Deserialize;
use std::borrow::Cow;

use crate::TypeInfo;

use super::{RowDeserializer, downcast, error};

/// Maximum number of elements allowed in a deserialized sequence.
/// This prevents unbounded allocations from malformed CDR packets.
/// 16 million elements is ~128 MB for f64 or ~16 MB for u8. Struct
/// sequences store one such column per field.
pub(super) const MAX_SEQUENCE_ELEMENTS: usize = 16_000_000;

pub struct SequenceDeserializer<'a> {
    pub item_type: &'a NestableType,
    pub type_info: &'a TypeInfo<'a>,
    pub builder: &'a mut dyn ArrayBuilder,
}

impl<'de> serde::de::DeserializeSeed<'de> for SequenceDeserializer<'_> {
    type Value = ();

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let list: &mut ListBuilder<Box<dyn ArrayBuilder>> = downcast(self.builder)?;
        let out = list.values().as_mut();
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
            deserializer.deserialize_bytes(ByteSequenceVisitor(out))?;
        } else {
            deserializer.deserialize_seq(SequenceVisitor {
                item_type: self.item_type,
                type_info: self.type_info,
                out,
            })?;
        }
        list.append(true);
        Ok(())
    }
}

struct ByteSequenceVisitor<'a>(&'a mut dyn ArrayBuilder);

impl<'de> serde::de::Visitor<'de> for ByteSequenceVisitor<'_> {
    type Value = ();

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
        downcast::<UInt8Builder, _>(self.0)?.append_slice(bytes);
        Ok(())
    }

    // Formats that encode bytes as a plain sequence of `u8`.
    fn visit_seq<A>(self, seq: A) -> Result<Self::Value, A::Error>
    where
        A: serde::de::SeqAccess<'de>,
    {
        deserialize_primitive_seq::<_, datatypes::UInt8Type>(seq, self.0)
    }
}

pub struct SequenceVisitor<'a> {
    pub item_type: &'a NestableType,
    pub type_info: &'a TypeInfo<'a>,
    pub out: &'a mut dyn ArrayBuilder,
}

impl<'de> serde::de::Visitor<'de> for SequenceVisitor<'_> {
    type Value = ();

    fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        write!(formatter, "a sequence")
    }

    fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
    where
        A: serde::de::SeqAccess<'de>,
    {
        let out = self.out;
        match &self.item_type {
            NestableType::BasicType(t) => match t {
                BasicType::I8 => deserialize_primitive_seq::<_, datatypes::Int8Type>(seq, out),
                BasicType::I16 => deserialize_primitive_seq::<_, datatypes::Int16Type>(seq, out),
                BasicType::I32 => deserialize_primitive_seq::<_, datatypes::Int32Type>(seq, out),
                BasicType::I64 => deserialize_primitive_seq::<_, datatypes::Int64Type>(seq, out),
                BasicType::U8 | BasicType::Char | BasicType::Byte => {
                    deserialize_primitive_seq::<_, datatypes::UInt8Type>(seq, out)
                }
                BasicType::U16 => deserialize_primitive_seq::<_, datatypes::UInt16Type>(seq, out),
                BasicType::U32 => deserialize_primitive_seq::<_, datatypes::UInt32Type>(seq, out),
                BasicType::U64 => deserialize_primitive_seq::<_, datatypes::UInt64Type>(seq, out),
                BasicType::F32 => deserialize_primitive_seq::<_, datatypes::Float32Type>(seq, out),
                BasicType::F64 => deserialize_primitive_seq::<_, datatypes::Float64Type>(seq, out),
                BasicType::Bool => {
                    let array: &mut BooleanBuilder = downcast(out)?;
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
                    Ok(())
                }
            },
            NestableType::NamedType(name) => {
                let type_info = TypeInfo {
                    package_name: Cow::Borrowed(&self.type_info.package_name),
                    message_name: Cow::Borrowed(&name.0),
                    messages: self.type_info.messages.clone(),
                };
                deserialize_struct_seq(seq, &type_info, out)
            }
            NestableType::NamespacedType(reference) => {
                let type_info = TypeInfo {
                    package_name: Cow::Borrowed(&reference.package),
                    message_name: Cow::Borrowed(&reference.name),
                    messages: self.type_info.messages.clone(),
                };
                deserialize_struct_seq(seq, &type_info, out)
            }
            NestableType::GenericString(t) => match t {
                primitives::GenericString::String | primitives::GenericString::BoundedString(_) => {
                    let array: &mut StringBuilder = downcast(out)?;
                    let mut count = 0usize;
                    while let Some(value) = seq.next_element::<String>()? {
                        count += 1;
                        if count > MAX_SEQUENCE_ELEMENTS {
                            return Err(error(format!(
                                "string sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
                            )));
                        }
                        array.append_value(value);
                    }
                    Ok(())
                }
                primitives::GenericString::WString
                | primitives::GenericString::BoundedWString(_) => {
                    let array: &mut StringBuilder = downcast(out)?;
                    let mut count = 0usize;
                    while let Some(u16_vec) = seq.next_element::<Vec<u16>>()? {
                        count += 1;
                        if count > MAX_SEQUENCE_ELEMENTS {
                            return Err(error(format!(
                                "wstring sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
                            )));
                        }
                        let utf8 =
                            String::from_utf16(&u16_vec).map_err(serde::de::Error::custom)?;
                        array.append_value(utf8);
                    }
                    Ok(())
                }
            },
        }
    }
}

fn deserialize_struct_seq<'de, A>(
    mut seq: A,
    type_info: &TypeInfo<'_>,
    out: &mut dyn ArrayBuilder,
) -> Result<(), <A as serde::de::SeqAccess<'de>>::Error>
where
    A: serde::de::SeqAccess<'de>,
{
    let builder: &mut StructBuilder = downcast(out)?;
    let mut count = 0usize;
    while let Some(()) = seq.next_element_seed(RowDeserializer { type_info, builder })? {
        count += 1;
        if count > MAX_SEQUENCE_ELEMENTS {
            return Err(error(format!(
                "struct sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
            )));
        }
    }
    Ok(())
}

fn deserialize_primitive_seq<'de, S, T>(
    mut seq: S,
    out: &mut dyn ArrayBuilder,
) -> Result<(), <S as serde::de::SeqAccess<'de>>::Error>
where
    S: serde::de::SeqAccess<'de>,
    T: ArrowPrimitiveType,
    T::Native: Deserialize<'de>,
{
    // Appending the whole slice at once is faster than one value at a time.
    let mut values = Vec::new();
    let mut count = 0usize;
    while let Some(value) = seq.next_element::<T::Native>()? {
        count += 1;
        if count > MAX_SEQUENCE_ELEMENTS {
            return Err(error(format!(
                "sequence exceeds maximum of {MAX_SEQUENCE_ELEMENTS} elements"
            )));
        }
        values.push(value);
    }
    downcast::<PrimitiveBuilder<T>, _>(out)?.append_slice(&values);
    Ok(())
}
