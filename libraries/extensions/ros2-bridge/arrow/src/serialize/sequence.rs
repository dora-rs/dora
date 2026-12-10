use std::{any::type_name, borrow::Cow, marker::PhantomData, sync::Arc};

use arrow::{
    array::{
        Array, ArrayRef, AsArray, GenericBinaryArray, OffsetSizeTrait, PrimitiveArray, UInt8Array,
    },
    buffer::{Buffer, ScalarBuffer},
    datatypes::{self, ArrowPrimitiveType, DataType, UInt8Type},
};
use dora_ros2_bridge_msg_gen::types::primitives::{BasicType, GenericString, NestableType};
use serde::ser::SerializeSeq;

use crate::TypeInfo;

use super::{
    TypedValue, check_single_element, check_string_bound, encode_wstring, error,
    reject_null_element, reject_null_string_element, string_bound,
};

/// Serialize a variable-sized sequence.
pub struct SequenceSerializeWrapper<'a> {
    pub item_type: &'a NestableType,
    pub column: &'a ArrayRef,
    pub type_info: &'a TypeInfo<'a>,
    /// Maximum number of elements (for BoundedSequence). None = unbounded.
    pub max_size: Option<usize>,
}

impl serde::Serialize for SequenceSerializeWrapper<'_> {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        // `entry` is the flat array of sequence elements, so `entry.len()` is
        // the element count the `BoundedSequence` bound is checked against.
        let entry: ArrayRef = if let Some(list) = self.column.as_list_opt::<i32>() {
            check_single_element(list.len(), "list")?;
            list.value(0)
        } else if let Some(list) = self.column.as_list_opt::<i64>() {
            check_single_element(list.len(), "large list")?;
            list.value(0)
        } else if let Some(list) = self.column.as_fixed_size_list_opt() {
            // e.g. a row of a 2-D numpy array or a Polars `Array` column (#4149).
            check_single_element(list.len(), "fixed-size list")?;
            list.value(0)
        } else if is_binary_like(self.column.data_type()) {
            // e.g. `pa.binary(16)` into `uint8[]`; accepted by the fixed-array
            // path too, so both take the same byte representations (#4149).
            self.column.clone()
        } else {
            return Err(error(format!(
                "value is not compatible with expected sequence type: {:?}",
                self.column
            )));
        };
        let entry = binary_row_as_bytes(entry)?;
        let seq_len = entry.len();
        // Enforce BoundedSequence max_size
        if let Some(max) = self.max_size
            && seq_len > max
        {
            return Err(error(format!(
                "sequence length {seq_len} exceeds BoundedSequence max_size {max}"
            )));
        }
        match &self.item_type {
            NestableType::BasicType(t) => match t {
                BasicType::I8 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::Int8Type>,
                }
                .serialize(serializer),
                BasicType::I16 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::Int16Type>,
                }
                .serialize(serializer),
                BasicType::I32 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::Int32Type>,
                }
                .serialize(serializer),
                BasicType::I64 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::Int64Type>,
                }
                .serialize(serializer),
                BasicType::U8 | BasicType::Char | BasicType::Byte => {
                    ByteSequence { value: &entry }.serialize(serializer)
                }
                BasicType::U16 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::UInt16Type>,
                }
                .serialize(serializer),
                BasicType::U32 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::UInt32Type>,
                }
                .serialize(serializer),
                BasicType::U64 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::UInt64Type>,
                }
                .serialize(serializer),
                BasicType::F32 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::Float32Type>,
                }
                .serialize(serializer),
                BasicType::F64 => BasicSequence {
                    value: &entry,
                    ty: PhantomData::<datatypes::Float64Type>,
                }
                .serialize(serializer),
                BasicType::Bool => BoolArray { value: &entry }.serialize(serializer),
            },
            NestableType::NamedType(name) => {
                let array = entry
                    .as_struct_opt()
                    .ok_or_else(|| error("not a struct array"))?;
                let mut seq = serializer.serialize_seq(Some(array.len()))?;
                for i in 0..array.len() {
                    let row = array.slice(i, 1);
                    seq.serialize_element(&TypedValue {
                        value: &(Arc::new(row) as ArrayRef),
                        type_info: &TypeInfo {
                            package_name: Cow::Borrowed(&self.type_info.package_name),
                            message_name: Cow::Borrowed(&name.0),
                            messages: self.type_info.messages.clone(),
                        },
                    })?;
                }
                seq.end()
            }
            NestableType::NamespacedType(reference) => {
                if reference.namespace != "msg" {
                    return Err(error(format!(
                        "sequence references non-message type {reference:?}"
                    )));
                }

                let array = entry
                    .as_struct_opt()
                    .ok_or_else(|| error("not a struct array"))?;
                let mut seq = serializer.serialize_seq(Some(array.len()))?;
                for i in 0..array.len() {
                    let row = array.slice(i, 1);
                    seq.serialize_element(&TypedValue {
                        value: &(Arc::new(row) as ArrayRef),
                        type_info: &TypeInfo {
                            package_name: Cow::Borrowed(&reference.package),
                            message_name: Cow::Borrowed(&reference.name),
                            messages: self.type_info.messages.clone(),
                        },
                    })?;
                }
                seq.end()
            }
            NestableType::GenericString(s) => match s {
                GenericString::String | GenericString::BoundedString(_) => {
                    let bound = string_bound(s);
                    match entry.as_string_opt::<i32>() {
                        Some(array) => serialize_arrow_string(serializer, array, bound),
                        None => {
                            let array = entry
                                .as_string_opt::<i64>()
                                .ok_or_else(|| error("expected string array"))?;
                            serialize_arrow_string(serializer, array, bound)
                        }
                    }
                }
                GenericString::WString | GenericString::BoundedWString(_) => {
                    let bound = string_bound(s);
                    match entry.as_string_opt::<i32>() {
                        Some(array) => serialize_arrow_wstring(serializer, array, bound),
                        None => {
                            let array = entry
                                .as_string_opt::<i64>()
                                .ok_or_else(|| error("expected string array for WString"))?;
                            serialize_arrow_wstring(serializer, array, bound)
                        }
                    }
                }
            },
        }
    }
}

fn serialize_arrow_string<S, O>(
    serializer: S,
    array: &arrow::array::GenericByteArray<datatypes::GenericStringType<O>>,
    bound: Option<usize>,
) -> Result<<S as serde::Serializer>::Ok, <S as serde::Serializer>::Error>
where
    S: serde::Serializer,
    O: OffsetSizeTrait,
{
    let mut seq = serializer.serialize_seq(Some(array.len()))?;
    for (i, s) in array.iter().enumerate() {
        let s = reject_null_string_element(s, i)?;
        check_string_bound(s, bound)?;
        seq.serialize_element(s)?;
    }
    seq.end()
}

fn serialize_arrow_wstring<S, O>(
    serializer: S,
    array: &arrow::array::GenericByteArray<datatypes::GenericStringType<O>>,
    bound: Option<usize>,
) -> Result<<S as serde::Serializer>::Ok, <S as serde::Serializer>::Error>
where
    S: serde::Serializer,
    O: OffsetSizeTrait,
{
    let mut seq = serializer.serialize_seq(Some(array.len()))?;
    for (i, s) in array.iter().enumerate() {
        seq.serialize_element(&encode_wstring(reject_null_string_element(s, i)?, bound)?)?;
    }
    seq.end()
}

struct BasicSequence<'a, T> {
    value: &'a ArrayRef,
    ty: PhantomData<T>,
}

impl<T> serde::Serialize for BasicSequence<'_, T>
where
    T: ArrowPrimitiveType,
    T::Native: serde::Serialize,
{
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let array: &PrimitiveArray<T> = self
            .value
            .as_primitive_opt()
            .ok_or_else(|| error(format!("not a primitive {} array", type_name::<T>())))?;
        reject_null_element(array, type_name::<T>())?;

        let mut seq = serializer.serialize_seq(Some(array.len()))?;

        for value in array.values() {
            seq.serialize_element(value)?;
        }

        seq.end()
    }
}

fn is_binary_like(data_type: &DataType) -> bool {
    matches!(
        data_type,
        DataType::Binary | DataType::LargeBinary | DataType::FixedSizeBinary(_)
    )
}

/// A `Binary`-like array holds a byte sequence as the bytes of its single row:
/// turn it into a zero-copy `UInt8` array over those bytes, so that its length
/// is the element count (#2816). This covers both a top-level `Binary` column
/// and the item array of a `List<Binary>`; for the latter, anything but exactly
/// one non-null row is rejected instead of sending only the first row (#4503).
/// Any other array is returned unchanged.
fn binary_row_as_bytes<E: serde::ser::Error>(entry: ArrayRef) -> Result<ArrayRef, E> {
    if !is_binary_like(entry.data_type()) {
        return Ok(entry);
    }
    check_single_element(entry.len(), &entry.data_type().to_string())?;
    reject_null_element(entry.as_ref(), "binary")?;
    let (buffer, start, len) = if let Some(binary) = entry.as_binary_opt::<i32>() {
        row_0_range(binary)
    } else if let Some(binary) = entry.as_binary_opt::<i64>() {
        row_0_range(binary)
    } else {
        // A sliced `FixedSizeBinaryArray` slices its buffer, so row 0 starts
        // at byte 0.
        let binary = entry.as_fixed_size_binary();
        (binary.values(), 0, binary.value_size())
    };
    Ok(Arc::new(UInt8Array::new(
        ScalarBuffer::new(buffer.clone(), start, len),
        None,
    )))
}

/// The value buffer of `binary` with the byte offset and length of row 0.
fn row_0_range<O: OffsetSizeTrait>(binary: &GenericBinaryArray<O>) -> (&Buffer, usize, usize) {
    let offsets = binary.value_offsets();
    let start = offsets[0].as_usize();
    (binary.values(), start, offsets[1].as_usize() - start)
}

struct ByteSequence<'a> {
    value: &'a ArrayRef,
}

impl serde::Serialize for ByteSequence<'_> {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        if let Some(bytes) = self.value.as_primitive_opt::<UInt8Type>()
            && bytes.null_count() == 0
        {
            // Same wire bytes as a per-element `u8` sequence (length prefix,
            // then the raw bytes), written in one call.
            serializer.serialize_bytes(bytes.values())
        } else {
            BasicSequence {
                value: self.value,
                ty: PhantomData::<UInt8Type>,
            }
            .serialize(serializer)
        }
    }
}

struct BoolArray<'a> {
    value: &'a ArrayRef,
}

impl serde::Serialize for BoolArray<'_> {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let array = self
            .value
            .as_boolean_opt()
            .ok_or_else(|| error("not a boolean array"))?;
        reject_null_element(array, "bool")?;
        // Variable-length `sequence<bool>` / `bool[]` must be encoded with a
        // serde sequence so the CDR codec emits the mandatory u32 length
        // prefix. Using `serialize_tuple` here omits that prefix, which makes
        // the deserializer (and every field after it) decode garbage.
        let mut seq = serializer.serialize_seq(Some(array.len()))?;

        for value in array.values() {
            seq.serialize_element(&value)?;
        }

        seq.end()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use arrow::{
        array::{
            ArrayRef, BinaryArray, BooleanArray, FixedSizeBinaryArray, FixedSizeListArray,
            Int32Array, LargeBinaryArray, ListArray, StringArray, StructArray, UInt8Array,
        },
        buffer::{NullBuffer, OffsetBuffer},
        datatypes::{DataType, Field},
    };
    use byteorder::LittleEndian;
    use dora_ros2_bridge_msg_gen::types::{
        Member, MemberType, Message,
        primitives::{BasicType, GenericString, NestableType},
        sequences::{BoundedSequence, Sequence},
    };

    use super::*;

    /// Builds a message type with a `sequence<bool>` field followed by an
    /// `int32` field, so we can verify the trailing field survives.
    fn bool_seq_then_int32_message() -> Arc<HashMap<String, HashMap<String, Message>>> {
        let message = Message {
            package: "test_msgs".to_string(),
            name: "BoolSeqMsg".to_string(),
            members: vec![
                Member {
                    name: "flags".to_string(),
                    r#type: MemberType::Sequence(Sequence {
                        value_type: NestableType::BasicType(BasicType::Bool),
                    }),
                    default: None,
                },
                Member {
                    name: "tail".to_string(),
                    r#type: MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                    default: None,
                },
            ],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("BoolSeqMsg".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_msgs".to_string(), package);
        Arc::new(messages)
    }

    fn build_value(flags: &[bool], tail: i32) -> ArrayRef {
        let bool_array = BooleanArray::from(flags.to_vec());
        let list = ListArray::new(
            Arc::new(Field::new("item", DataType::Boolean, true)),
            OffsetBuffer::from_lengths([flags.len()]),
            Arc::new(bool_array),
            None,
        );
        let struct_array = StructArray::from(vec![
            (
                Arc::new(Field::new(
                    "flags",
                    DataType::List(Arc::new(Field::new("item", DataType::Boolean, true))),
                    false,
                )),
                Arc::new(list) as ArrayRef,
            ),
            (
                Arc::new(Field::new("tail", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![tail])) as ArrayRef,
            ),
        ]);
        Arc::new(struct_array) as ArrayRef
    }

    /// Regression test for #2032: a variable-length `sequence<bool>` must be
    /// CDR-encoded with a u32 length prefix. Without it, an actual CDR reader
    /// misparses both the sequence and every following field.
    #[test]
    fn bool_sequence_round_trips_through_real_cdr() {
        // Choose flags whose first element is `true` so that, under the buggy
        // (no length prefix) encoding, the reader would interpret the leading
        // `0x01` byte as a length of 1 and stop after a single element.
        let flags = vec![true, false, true, true];
        let tail = 0x1234_5678_i32;

        let messages = bool_seq_then_int32_message();
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("BoolSeqMsg"),
            messages,
        };
        let value = build_value(&flags, tail);
        let typed = TypedValue {
            value: &value,
            type_info: &type_info,
        };

        let bytes = cdr_encoding::to_vec::<_, LittleEndian>(&typed).expect("serialize to CDR");

        // The first 4 bytes must be the little-endian u32 sequence length.
        let prefix = u32::from_le_bytes(bytes[..4].try_into().unwrap());
        assert_eq!(
            prefix,
            flags.len() as u32,
            "missing/incorrect CDR length prefix for sequence<bool>"
        );

        // Decode with a real CDR reader as `(Vec<bool>, i32)` and confirm both
        // the sequence values and the trailing field are intact.
        let (decoded, _consumed): ((Vec<bool>, i32), _) =
            cdr_encoding::from_bytes::<(Vec<bool>, i32), LittleEndian>(&bytes)
                .expect("deserialize from CDR");
        assert_eq!(decoded.0, flags, "bool sequence values corrupted");
        assert_eq!(
            decoded.1, tail,
            "trailing field after bool sequence corrupted"
        );
    }

    /// Builds a message type with a `sequence<uint8>` (`uint8[]`) field
    /// followed by an `int32` field, so we can verify the trailing field
    /// survives the byte-sequence encoding.
    fn byte_seq_then_int32_message() -> Arc<HashMap<String, HashMap<String, Message>>> {
        let message = Message {
            package: "test_msgs".to_string(),
            name: "ByteSeqMsg".to_string(),
            members: vec![
                Member {
                    name: "data".to_string(),
                    r#type: MemberType::Sequence(Sequence {
                        value_type: NestableType::BasicType(BasicType::U8),
                    }),
                    default: None,
                },
                Member {
                    name: "tail".to_string(),
                    r#type: MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                    default: None,
                },
            ],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("ByteSeqMsg".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_msgs".to_string(), package);
        Arc::new(messages)
    }

    /// The `data` field as an Arrow `List<UInt8>` (the representation the
    /// deserializer emits).
    fn build_byte_value_list(data: &[u8], tail: i32) -> ArrayRef {
        build_byte_value_list_of(Arc::new(UInt8Array::from(data.to_vec())), tail)
    }

    /// The same `data` field as an Arrow `Binary` array (the idiomatic Arrow
    /// encoding for a bytes field, e.g. what a `pyarrow` producer yields).
    fn build_byte_value_binary(data: &[u8], tail: i32) -> ArrayRef {
        let binary = BinaryArray::from_vec(vec![data]);
        let struct_array = StructArray::from(vec![
            (
                Arc::new(Field::new("data", DataType::Binary, false)),
                Arc::new(binary) as ArrayRef,
            ),
            (
                Arc::new(Field::new("tail", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![tail])) as ArrayRef,
            ),
        ]);
        Arc::new(struct_array) as ArrayRef
    }

    /// Regression test for #2507: a byte sequence supplied as an Arrow `Binary`
    /// column must CDR-encode identically to the same value supplied as a
    /// `List<UInt8>`. The buggy encoder emitted an extra outer `u32` length
    /// prefix (`[u32 1][u32 N][N bytes]`), so a real ROS2 peer read the length
    /// as 1 and misaligned every following field.
    #[test]
    fn byte_sequence_binary_matches_list_through_real_cdr() {
        let data = vec![10u8, 20, 30];
        let tail = 0x1234_5678_i32;

        let messages = byte_seq_then_int32_message();
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("ByteSeqMsg"),
            messages,
        };

        let list_value = build_byte_value_list(&data, tail);
        let list_bytes = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &list_value,
            type_info: &type_info,
        })
        .expect("serialize List<UInt8> to CDR");

        let binary_value = build_byte_value_binary(&data, tail);
        let binary_bytes = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &binary_value,
            type_info: &type_info,
        })
        .expect("serialize Binary to CDR");

        assert_eq!(
            binary_bytes, list_bytes,
            "Binary byte-sequence encoding diverges from List<UInt8>"
        );

        // The length prefix must be the byte count, not the row count (1).
        let prefix = u32::from_le_bytes(binary_bytes[..4].try_into().unwrap());
        assert_eq!(
            prefix,
            data.len() as u32,
            "missing/incorrect CDR length prefix for byte sequence"
        );

        // Decode with a real CDR reader and confirm the trailing field aligns.
        let (decoded, _consumed): ((Vec<u8>, i32), _) =
            cdr_encoding::from_bytes::<(Vec<u8>, i32), LittleEndian>(&binary_bytes)
                .expect("deserialize from CDR");
        assert_eq!(decoded.0, data, "byte sequence values corrupted");
        assert_eq!(
            decoded.1, tail,
            "trailing field after byte sequence corrupted"
        );
    }

    /// Builds a message type with a bounded `uint8[<=max_size]` field followed
    /// by an `int32` field.
    fn bounded_byte_seq_then_int32_message(
        max_size: usize,
    ) -> Arc<HashMap<String, HashMap<String, Message>>> {
        let message = Message {
            package: "test_msgs".to_string(),
            name: "ByteSeqMsg".to_string(),
            members: vec![
                Member {
                    name: "data".to_string(),
                    r#type: MemberType::BoundedSequence(BoundedSequence {
                        value_type: NestableType::BasicType(BasicType::U8),
                        max_size,
                    }),
                    default: None,
                },
                Member {
                    name: "tail".to_string(),
                    r#type: MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                    default: None,
                },
            ],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("ByteSeqMsg".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_msgs".to_string(), package);
        Arc::new(messages)
    }

    /// Regression test for #2816: a `BoundedSequence` (`uint8[<=N]`) supplied as
    /// an Arrow `Binary` column must enforce `max_size` on the byte count, just
    /// like the `List<UInt8>` representation. The buggy check compared against
    /// the 1-row array length (always 1), so an over-capacity Binary payload was
    /// silently accepted.
    #[test]
    fn bounded_byte_sequence_binary_enforces_max_size() {
        let max_size = 10;
        let over: Vec<u8> = (0..100u32).map(|i| i as u8).collect();
        let tail = 0x1234_5678_i32;

        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("ByteSeqMsg"),
            messages: bounded_byte_seq_then_int32_message(max_size),
        };

        // Over-capacity as a `List<UInt8>` column: rejected (the already-working
        // representation).
        let list_err = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &build_byte_value_list(&over, tail),
            type_info: &type_info,
        })
        .expect_err("List over max_size must be rejected");
        assert!(
            list_err
                .to_string()
                .contains("exceeds BoundedSequence max_size"),
            "unexpected error for List: {list_err}"
        );

        // Over-capacity as a `Binary` column: must be rejected identically.
        let binary_err = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &build_byte_value_binary(&over, tail),
            type_info: &type_info,
        })
        .expect_err("Binary over max_size must be rejected");
        assert!(
            binary_err
                .to_string()
                .contains("sequence length 100 exceeds BoundedSequence max_size 10"),
            "unexpected error for Binary: {binary_err}"
        );

        // Within capacity as a `Binary` column: must still serialize fine.
        let ok: Vec<u8> = vec![1, 2, 3];
        cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &build_byte_value_binary(&ok, tail),
            type_info: &type_info,
        })
        .expect("Binary within max_size must serialize");
    }

    /// The `data` field as a single-row `List<inner>` column.
    fn build_byte_value_list_of(inner: ArrayRef, tail: i32) -> ArrayRef {
        let item = Arc::new(Field::new("item", inner.data_type().clone(), true));
        let list = ListArray::new(
            item.clone(),
            OffsetBuffer::from_lengths([inner.len()]),
            inner,
            None,
        );
        let struct_array = StructArray::from(vec![
            (
                Arc::new(Field::new("data", DataType::List(item), false)),
                Arc::new(list) as ArrayRef,
            ),
            (
                Arc::new(Field::new("tail", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![tail])) as ArrayRef,
            ),
        ]);
        Arc::new(struct_array) as ArrayRef
    }

    /// Regression test for #4503: a byte sequence given as `List<Binary>`
    /// (or `List<FixedSizeBinary>`) used to send only the first inner row and
    /// check `BoundedSequence` `max_size` against the number of rows. Exactly
    /// one inner row is still accepted, with the same wire bytes as a plain
    /// `Binary` column and the bound checked against its bytes. Anything else
    /// is rejected instead of being truncated.
    #[test]
    fn byte_sequence_list_of_binary() {
        let encode = |messages, value: &ArrayRef| {
            let type_info = TypeInfo {
                package_name: Cow::Borrowed("test_msgs"),
                message_name: Cow::Borrowed("ByteSeqMsg"),
                messages,
            };
            cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
                value,
                type_info: &type_info,
            })
        };

        // One inner row: same bytes as a `Binary` column.
        let expected = encode(
            byte_seq_then_int32_message(),
            &build_byte_value_binary(&[1, 2, 3], 7),
        )
        .unwrap();
        let one_row: Vec<ArrayRef> = vec![
            Arc::new(BinaryArray::from_vec(vec![&[1u8, 2, 3][..]])),
            Arc::new(LargeBinaryArray::from_vec(vec![&[1u8, 2, 3][..]])),
            Arc::new(FixedSizeBinaryArray::try_from_iter([[1u8, 2, 3]].into_iter()).unwrap()),
            // A sliced inner array must still read its own row.
            Arc::new(BinaryArray::from_vec(vec![&[9u8][..], &[1, 2, 3]]).slice(1, 1)),
        ];
        for inner in one_row {
            let name = inner.data_type().to_string();
            let value = build_byte_value_list_of(inner, 7);
            let bytes = encode(byte_seq_then_int32_message(), &value)
                .unwrap_or_else(|e| panic!("one-row List<{name}> must serialize: {e}"));
            assert_eq!(
                bytes, expected,
                "List<{name}> wire bytes differ from Binary"
            );
        }

        // The bound is checked against the bytes of that row, not the rows.
        let over =
            build_byte_value_list_of(Arc::new(BinaryArray::from_vec(vec![&[0xAB; 100][..]])), 7);
        let err = encode(bounded_byte_seq_then_int32_message(4), &over)
            .expect_err("100 bytes for uint8[<=4] must be rejected");
        assert!(
            err.to_string()
                .contains("sequence length 100 exceeds BoundedSequence max_size 4"),
            "unexpected error: {err}"
        );

        // Zero, several, or a null inner row: rejected, not truncated.
        let empty: Vec<&[u8]> = vec![];
        let rejected: Vec<(&str, ArrayRef, &str)> = vec![
            (
                "two rows",
                Arc::new(BinaryArray::from_vec(vec![&[1u8, 2][..], &[3, 4, 5]])),
                "got length 2",
            ),
            (
                "empty list",
                Arc::new(BinaryArray::from_vec(empty)),
                "got length 0",
            ),
            (
                "two fixed-size rows",
                Arc::new(
                    FixedSizeBinaryArray::try_from_iter([[1u8, 2], [3, 4]].into_iter()).unwrap(),
                ),
                "got length 2",
            ),
            (
                "null row",
                Arc::new(BinaryArray::from_opt_vec(vec![None])),
                "is null",
            ),
        ];
        for (name, inner, expected_err) in rejected {
            let value = build_byte_value_list_of(inner, 7);
            for messages in [
                byte_seq_then_int32_message(),
                bounded_byte_seq_then_int32_message(4),
            ] {
                let err = encode(messages, &value)
                    .expect_err(&format!("List<Binary> ({name}) must be rejected"));
                assert!(
                    err.to_string().contains(expected_err),
                    "unexpected error for {name}: {err}"
                );
            }
        }
    }

    /// A message with a single `sequence<string>` (`string[]`) field.
    fn string_seq_message() -> Arc<HashMap<String, HashMap<String, Message>>> {
        string_seq_message_of(GenericString::String)
    }

    /// A message with a single sequence field of the given string type.
    fn string_seq_message_of(
        element: GenericString,
    ) -> Arc<HashMap<String, HashMap<String, Message>>> {
        let message = Message {
            package: "test_msgs".to_string(),
            name: "StrSeqMsg".to_string(),
            members: vec![Member {
                name: "names".to_string(),
                r#type: MemberType::Sequence(Sequence {
                    value_type: NestableType::GenericString(element),
                }),
                default: None,
            }],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("StrSeqMsg".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_msgs".to_string(), package);
        Arc::new(messages)
    }

    fn string_seq_serializes_ok(
        messages: &Arc<HashMap<String, HashMap<String, Message>>>,
        names: Vec<Option<&str>>,
    ) -> bool {
        let item = Arc::new(Field::new("item", DataType::Utf8, true));
        let list = ListArray::new(
            item.clone(),
            OffsetBuffer::from_lengths([names.len()]),
            Arc::new(StringArray::from(names)),
            None,
        );
        let value = Arc::new(StructArray::from(vec![(
            Arc::new(Field::new("names", DataType::List(item), false)),
            Arc::new(list) as ArrayRef,
        )])) as ArrayRef;
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("StrSeqMsg"),
            messages: messages.clone(),
        };
        cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &value,
            type_info: &type_info,
        })
        .is_ok()
    }

    /// A null element in a `sequence<string>` (`string[]`) field must error
    /// rather than be silently encoded as `""` — the scalar-string path already
    /// rejects nulls (ROS2/CDR cannot represent null) and the sequence path must
    /// honor the same invariant.
    #[test]
    fn string_sequence_null_element_is_rejected() {
        let messages = string_seq_message();
        assert!(
            !string_seq_serializes_ok(&messages, vec![Some("a"), None, Some("c")]),
            "a null element in a string[] field must error, not encode as \"\""
        );
        assert!(
            string_seq_serializes_ok(&messages, vec![Some("a"), Some("b"), Some("c")]),
            "an all-present string[] field must still serialize"
        );
    }

    /// Each element of a `string<=N>[]` field is bounded like a scalar
    /// `string<=N>` field: an over-long element must error rather than be
    /// published as an over-bound CDR string.
    #[test]
    fn bounded_string_sequence_element_length_is_checked() {
        let messages = string_seq_message_of(GenericString::BoundedString(3));
        assert!(
            !string_seq_serializes_ok(&messages, vec![Some("abc"), Some("abcd")]),
            "a 4-byte element of a string<=3[] field must error"
        );
        assert!(string_seq_serializes_ok(
            &messages,
            vec![Some("abc"), Some("")]
        ));
    }

    /// Same for `wstring<=N>[]`, whose bound counts UTF-16 code units.
    #[test]
    fn bounded_wstring_sequence_element_length_is_checked() {
        let messages = string_seq_message_of(GenericString::BoundedWString(2));
        assert!(
            !string_seq_serializes_ok(&messages, vec![Some("abc")]),
            "a 3-unit element of a wstring<=2[] field must error"
        );
        // One character outside the BMP is two UTF-16 units but four bytes.
        assert!(string_seq_serializes_ok(&messages, vec![Some("\u{1F600}")]));
    }

    /// A message with a single `sequence<T>` field of the given `value_type`.
    fn primitive_seq_message(
        value_type: NestableType,
    ) -> Arc<HashMap<String, HashMap<String, Message>>> {
        let message = Message {
            package: "test_msgs".to_string(),
            name: "PrimSeqMsg".to_string(),
            members: vec![Member {
                name: "values".to_string(),
                r#type: MemberType::Sequence(Sequence { value_type }),
                default: None,
            }],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("PrimSeqMsg".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_msgs".to_string(), package);
        Arc::new(messages)
    }

    fn primitive_seq_serializes_ok(
        messages: &Arc<HashMap<String, HashMap<String, Message>>>,
        list: ArrayRef,
        item_ty: DataType,
    ) -> bool {
        let value = Arc::new(StructArray::from(vec![(
            Arc::new(Field::new(
                "values",
                DataType::List(Arc::new(Field::new("item", item_ty, true))),
                false,
            )),
            list,
        )])) as ArrayRef;
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("PrimSeqMsg"),
            messages: messages.clone(),
        };
        cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &value,
            type_info: &type_info,
        })
        .is_ok()
    }

    /// #3271: a null element in a `sequence<int32>` (`int32[]`) field must
    /// error. `BasicSequence::serialize` previously iterated `array.values()`,
    /// which returns the raw value buffer — a null slot decoded as `0` on the
    /// receiving ROS2 peer, inventing a value the producer never sent.
    #[test]
    fn int32_sequence_null_element_is_rejected() {
        let messages = primitive_seq_message(NestableType::BasicType(BasicType::I32));
        let item = Arc::new(Field::new("item", DataType::Int32, true));
        let with_null = ListArray::new(
            item.clone(),
            OffsetBuffer::from_lengths([3usize]),
            Arc::new(Int32Array::from(vec![Some(1), None, Some(3)])),
            None,
        );
        assert!(
            !primitive_seq_serializes_ok(&messages, Arc::new(with_null), DataType::Int32),
            "a null element in an int32[] field must error, not encode as 0"
        );
        let all_present = ListArray::new(
            item,
            OffsetBuffer::from_lengths([3usize]),
            Arc::new(Int32Array::from(vec![Some(1), Some(2), Some(3)])),
            None,
        );
        assert!(
            primitive_seq_serializes_ok(&messages, Arc::new(all_present), DataType::Int32),
            "an all-present int32[] field must still serialize"
        );
    }

    /// #3271: same guard on the `sequence<bool>` (`bool[]`) path.
    #[test]
    fn bool_sequence_null_element_is_rejected() {
        let messages = primitive_seq_message(NestableType::BasicType(BasicType::Bool));
        let item = Arc::new(Field::new("item", DataType::Boolean, true));
        let with_null = ListArray::new(
            item.clone(),
            OffsetBuffer::from_lengths([3usize]),
            Arc::new(BooleanArray::from(vec![Some(true), None, Some(false)])),
            None,
        );
        assert!(
            !primitive_seq_serializes_ok(&messages, Arc::new(with_null), DataType::Boolean),
            "a null element in a bool[] field must error, not encode as false"
        );
        let all_present = ListArray::new(
            item,
            OffsetBuffer::from_lengths([3usize]),
            Arc::new(BooleanArray::from(vec![
                Some(true),
                Some(false),
                Some(true),
            ])),
            None,
        );
        assert!(
            primitive_seq_serializes_ok(&messages, Arc::new(all_present), DataType::Boolean),
            "an all-present bool[] field must still serialize"
        );
    }

    /// Like `primitive_seq_serializes_ok`, but for any column type and with a
    /// nullable field, so a null row can reach the serializer.
    fn nullable_column_serializes_ok(
        messages: &Arc<HashMap<String, HashMap<String, Message>>>,
        column: ArrayRef,
    ) -> bool {
        let value = Arc::new(StructArray::from(vec![(
            Arc::new(Field::new("values", column.data_type().clone(), true)),
            column,
        )])) as ArrayRef;
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("PrimSeqMsg"),
            messages: messages.clone(),
        };
        cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &value,
            type_info: &type_info,
        })
        .is_ok()
    }

    /// A null `int32[]` row is "no sequence", which ROS2 cannot represent.
    /// It used to go out as whatever its offsets spanned: here the masked
    /// `[1, 2, 3]`, published as if the producer had sent it.
    #[test]
    fn null_sequence_row_is_rejected() {
        let messages = primitive_seq_message(NestableType::BasicType(BasicType::I32));
        let item = Arc::new(Field::new("item", DataType::Int32, true));
        let list = |nulls| {
            Arc::new(ListArray::new(
                item.clone(),
                OffsetBuffer::from_lengths([3usize]),
                Arc::new(Int32Array::from(vec![1, 2, 3])),
                nulls,
            )) as ArrayRef
        };
        assert!(
            !nullable_column_serializes_ok(&messages, list(Some(NullBuffer::new_null(1)))),
            "a null int32[] row must error, not publish its masked values"
        );
        assert!(
            nullable_column_serializes_ok(&messages, list(None)),
            "a valid int32[] row must still serialize"
        );
    }

    /// Same for a `uint8[]` field given as a `Binary` column: a null row
    /// used to go out as its (masked) bytes.
    #[test]
    fn null_binary_sequence_row_is_rejected() {
        let messages = primitive_seq_message(NestableType::BasicType(BasicType::U8));
        let binary = |nulls| {
            Arc::new(BinaryArray::new(
                OffsetBuffer::from_lengths([3usize]),
                vec![1u8, 2, 3].into(),
                nulls,
            )) as ArrayRef
        };
        assert!(
            !nullable_column_serializes_ok(&messages, binary(Some(NullBuffer::new_null(1)))),
            "a null uint8[] row must error"
        );
        assert!(
            nullable_column_serializes_ok(&messages, binary(None)),
            "a valid uint8[] row must still serialize"
        );
    }
    /// #4149: a `FixedSizeList<UInt8, N>` column is a valid input for `uint8[]`
    /// and CDR-encodes identically to `List<UInt8>`.
    #[test]
    fn byte_sequence_fixed_size_list_matches_list() {
        let data = vec![10u8, 20, 30];
        let tail = 0x1234_5678_i32;
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("ByteSeqMsg"),
            messages: byte_seq_then_int32_message(),
        };
        let item = Arc::new(Field::new("item", DataType::UInt8, true));
        let fsl = FixedSizeListArray::new(
            item.clone(),
            data.len() as i32,
            Arc::new(UInt8Array::from(data.clone())),
            None,
        );
        let value = Arc::new(StructArray::from(vec![
            (
                Arc::new(Field::new(
                    "data",
                    DataType::FixedSizeList(item, data.len() as i32),
                    false,
                )),
                Arc::new(fsl) as ArrayRef,
            ),
            (
                Arc::new(Field::new("tail", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![tail])) as ArrayRef,
            ),
        ])) as ArrayRef;
        let fsl_bytes = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &value,
            type_info: &type_info,
        })
        .expect("serialize FixedSizeList<UInt8> sequence to CDR");
        let list_bytes = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &build_byte_value_list(&data, tail),
            type_info: &type_info,
        })
        .unwrap();
        assert_eq!(fsl_bytes, list_bytes);
    }
    /// #4149 review: a `FixedSizeBinary(N)` column is a valid input for
    /// `uint8[]` too, and CDR-encodes identically to `List<UInt8>`.
    #[test]
    fn byte_sequence_fixed_size_binary_matches_list() {
        let data = vec![10u8, 20, 30];
        let tail = 0x1234_5678_i32;
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("ByteSeqMsg"),
            messages: byte_seq_then_int32_message(),
        };
        let fsb = FixedSizeBinaryArray::try_from_iter(vec![data.clone()].into_iter()).unwrap();
        let value = Arc::new(StructArray::from(vec![
            (
                Arc::new(Field::new(
                    "data",
                    DataType::FixedSizeBinary(data.len() as i32),
                    false,
                )),
                Arc::new(fsb) as ArrayRef,
            ),
            (
                Arc::new(Field::new("tail", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![tail])) as ArrayRef,
            ),
        ])) as ArrayRef;
        let fsb_bytes = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &value,
            type_info: &type_info,
        })
        .expect("serialize FixedSizeBinary byte sequence to CDR");
        let list_bytes = cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
            value: &build_byte_value_list(&data, tail),
            type_info: &type_info,
        })
        .unwrap();
        assert_eq!(fsb_bytes, list_bytes);
    }

    /// The `uint8[<=N]` bound counts the bytes of a `FixedSizeBinary` row.
    #[test]
    fn bounded_byte_sequence_fixed_size_binary_enforces_max_size() {
        let type_info = TypeInfo {
            package_name: Cow::Borrowed("test_msgs"),
            message_name: Cow::Borrowed("ByteSeqMsg"),
            messages: bounded_byte_seq_then_int32_message(2),
        };
        let fsb = FixedSizeBinaryArray::try_from_iter(vec![vec![1u8, 2, 3]].into_iter()).unwrap();
        let value = Arc::new(StructArray::from(vec![
            (
                Arc::new(Field::new("data", DataType::FixedSizeBinary(3), false)),
                Arc::new(fsb) as ArrayRef,
            ),
            (
                Arc::new(Field::new("tail", DataType::Int32, false)),
                Arc::new(Int32Array::from(vec![0])) as ArrayRef,
            ),
        ])) as ArrayRef;
        assert!(
            cdr_encoding::to_vec::<_, LittleEndian>(&TypedValue {
                value: &value,
                type_info: &type_info,
            })
            .is_err()
        );
    }
}
