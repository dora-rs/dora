use super::{DUMMY_STRUCT_NAME, TypeInfo};
use arrow::{
    array::{ArrayBuilder, ArrayData, ListBuilder, StructBuilder, make_builder},
    datatypes::{DataType, Field, Fields},
};
use core::fmt;
use dora_ros2_bridge_msg_gen::types::Message;
use std::{borrow::Cow, collections::HashMap, fmt::Display, sync::Arc};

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
}

/// Resolves the message definition referenced by `type_info`.
fn lookup_message<'a>(type_info: &'a TypeInfo<'a>) -> Result<&'a Message, String> {
    find_message(
        type_info.messages.as_ref(),
        type_info.package_name.as_ref(),
        type_info.message_name.as_ref(),
    )
}

fn find_message<'m>(
    messages: &'m HashMap<String, HashMap<String, Message>>,
    package_name: &str,
    message_name: &str,
) -> Result<&'m Message, String> {
    messages
        .get(package_name)
        .and_then(|pkg| pkg.get(message_name))
        .ok_or_else(|| format!("could not find message type {package_name}::{message_name}"))
}

/// Builds the Arrow fields of the message referenced by `type_info`. The
/// deserializers in this module append to builders made from these fields, so
/// both must use the same type mapping.
fn struct_fields(type_info: &TypeInfo<'_>) -> Result<Fields, String> {
    use dora_ros2_bridge_msg_gen::types::{
        Member, MemberType,
        primitives::{BasicType, NestableType},
    };

    enum Attach {
        Root,
        Field(String),
        List(String),
    }

    struct Frame<'a> {
        package_name: String,
        members: &'a [Member],
        next: usize,
        fields: Vec<Field>,
        attach: Attach,
    }

    fn basic_data_type(t: &BasicType) -> DataType {
        match t {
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
        }
    }

    fn leaf_data_type(t: &NestableType) -> Option<DataType> {
        match t {
            NestableType::BasicType(t) => Some(basic_data_type(t)),
            NestableType::GenericString(_) => Some(DataType::Utf8),
            NestableType::NamedType(_) | NestableType::NamespacedType(_) => None,
        }
    }

    fn nested_message<'a>(
        t: &'a NestableType,
        package_name: &'a str,
        context: fmt::Arguments<'_>,
    ) -> Result<(&'a str, &'a str), String> {
        match t {
            NestableType::NamedType(name) => Ok((package_name, name.0.as_str())),
            NestableType::NamespacedType(reference) => {
                if reference.namespace != "msg" {
                    Err(format!(
                        "{context} references non-message type {reference:?}"
                    ))
                } else {
                    Ok((reference.package.as_str(), reference.name.as_str()))
                }
            }
            NestableType::BasicType(_) | NestableType::GenericString(_) => {
                Err(format!("{context} references non-message type {t:?}"))
            }
        }
    }

    fn enter<'a>(
        messages: &'a HashMap<String, HashMap<String, Message>>,
        package_name: String,
        message_name: String,
        attach: Attach,
        path: &mut Vec<(String, String)>,
        stack: &mut Vec<Frame<'a>>,
    ) -> Result<(), String> {
        if path.contains(&(package_name.clone(), message_name.clone())) {
            return Err(format!(
                "message type {package_name}::{message_name} contains itself"
            ));
        }
        path.push((package_name.clone(), message_name.clone()));
        let message = match find_message(messages, &package_name, &message_name) {
            Ok(message) => message,
            Err(err) => {
                path.pop();
                return Err(err);
            }
        };
        stack.push(Frame {
            package_name,
            members: &message.members,
            next: 0,
            fields: Vec::with_capacity(message.members.len()),
            attach,
        });
        Ok(())
    }

    fn push_list_field(stack: &mut [Frame<'_>], name: &str, item: DataType) {
        if let Some(frame) = stack.last_mut() {
            frame.fields.push(Field::new(
                name,
                DataType::List(Arc::new(Field::new("item", item, true))),
                true,
            ));
        }
    }

    // Walk nested types on the heap so a deep nest does not overflow the stack.
    let messages = type_info.messages.as_ref();
    let mut path = Vec::new();
    let mut stack = Vec::new();
    enter(
        messages,
        type_info.package_name.to_string(),
        type_info.message_name.to_string(),
        Attach::Root,
        &mut path,
        &mut stack,
    )?;

    while let Some(frame) = stack.last_mut() {
        if frame.next < frame.members.len() {
            let member_name = frame.members[frame.next].name.clone();
            let member_type = frame.members[frame.next].r#type.clone();
            let package_name = frame.package_name.clone();
            frame.next += 1;
            match member_type {
                MemberType::NestableType(t) => {
                    if let Some(data_type) = leaf_data_type(&t) {
                        if let Some(frame) = stack.last_mut() {
                            frame.fields.push(Field::new(member_name, data_type, true));
                        }
                    } else {
                        let (package, name) = nested_message(
                            &t,
                            package_name.as_ref(),
                            format_args!("struct field {member_name}"),
                        )?;
                        enter(
                            messages,
                            package.to_string(),
                            name.to_string(),
                            Attach::Field(member_name),
                            &mut path,
                            &mut stack,
                        )?;
                    }
                }
                MemberType::Array(_) | MemberType::Sequence(_) | MemberType::BoundedSequence(_) => {
                    let value_type = member_type.nestable_type();
                    if let Some(item) = leaf_data_type(value_type) {
                        push_list_field(&mut stack, &member_name, item);
                    } else {
                        let (package, name) = nested_message(
                            value_type,
                            package_name.as_ref(),
                            format_args!("sequence item"),
                        )?;
                        enter(
                            messages,
                            package.to_string(),
                            name.to_string(),
                            Attach::List(member_name),
                            &mut path,
                            &mut stack,
                        )?;
                    }
                }
            }
            continue;
        }

        let Some(frame) = stack.pop() else {
            break;
        };
        path.pop();
        let fields: Fields = frame.fields.into();
        match frame.attach {
            Attach::Root => return Ok(fields),
            Attach::Field(name) => {
                if let Some(parent) = stack.last_mut() {
                    parent
                        .fields
                        .push(Field::new(name, DataType::Struct(fields), true));
                }
            }
            Attach::List(name) => {
                push_list_field(&mut stack, &name, DataType::Struct(fields));
            }
        }
    }
    Err(format!(
        "could not find message type {}::{}",
        type_info.package_name, type_info.message_name
    ))
}

/// Builds a `StructBuilder` for `fields`. Arrow's `from_fields` recurses once
/// per nested type, so this walk keeps the pending types on the heap.
fn struct_builder(fields: Fields, capacity: usize) -> StructBuilder {
    let builders = fields
        .iter()
        .map(|field| nested_builder(field.data_type(), capacity))
        .collect();
    StructBuilder::new(fields, builders)
}

fn nested_builder(data_type: &DataType, capacity: usize) -> Box<dyn ArrayBuilder> {
    enum Work {
        Build(DataType),
        List(arrow::datatypes::FieldRef),
        Struct(Fields),
    }

    let mut work = vec![Work::Build(data_type.clone())];
    let mut built: Vec<Box<dyn ArrayBuilder>> = Vec::new();
    while let Some(item) = work.pop() {
        match item {
            Work::Build(DataType::List(field)) => {
                work.push(Work::List(field.clone()));
                work.push(Work::Build(field.data_type().clone()));
            }
            Work::Build(DataType::Struct(fields)) => {
                work.push(Work::Struct(fields.clone()));
                for field in fields.iter().rev() {
                    work.push(Work::Build(field.data_type().clone()));
                }
            }
            Work::Build(other) => built.push(make_builder(&other, capacity)),
            Work::List(field) => {
                if let Some(child) = built.pop() {
                    built.push(Box::new(
                        ListBuilder::<Box<dyn ArrayBuilder>>::with_capacity(child, capacity)
                            .with_field(field),
                    ));
                }
            }
            Work::Struct(fields) => {
                let start = built.len().saturating_sub(fields.len());
                let children = built.split_off(start);
                built.push(Box::new(StructBuilder::new(fields, children)));
            }
        }
    }
    match built.pop() {
        Some(builder) => builder,
        None => make_builder(data_type, capacity),
    }
}

impl<'de> serde::de::DeserializeSeed<'de> for StructDeserializer<'_> {
    type Value = ArrayData;

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let type_info = self.type_info.as_ref();
        let mut builder = struct_builder(struct_fields(type_info).map_err(error)?, 1);
        RowDeserializer {
            type_info,
            builder: &mut builder,
        }
        .deserialize(deserializer)?;
        Ok(builder.finish().into())
    }
}

/// Decodes one message and appends it to `builder` as a row, so a sequence of
/// messages fills one set of columns instead of building an array per element.
struct RowDeserializer<'a> {
    type_info: &'a TypeInfo<'a>,
    builder: &'a mut StructBuilder,
}

impl<'de> serde::de::DeserializeSeed<'de> for RowDeserializer<'_> {
    type Value = ();

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let message = lookup_message(self.type_info).map_err(error)?;

        let visitor = StructVisitor {
            type_info: self.type_info,
            message,
            builder: self.builder,
        };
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
    builder: &'a mut StructBuilder,
}

impl<'de> serde::de::Visitor<'de> for StructVisitor<'_> {
    type Value = ();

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

        let builders = self.builder.field_builders_mut();
        for (member, builder) in message.members.iter().zip(builders) {
            let builder = builder.as_mut();
            let value = match &member.r#type {
                dora_ros2_bridge_msg_gen::types::MemberType::NestableType(t) => match t {
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::BasicType(t) => {
                        primitive::append_next(&mut data, t, builder)?
                    }
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::NamedType(name) => {
                        data.next_element_seed(RowDeserializer {
                            type_info: &TypeInfo {
                                package_name: Cow::Borrowed(&self.type_info.package_name),
                                message_name: Cow::Borrowed(&name.0),
                                messages: self.type_info.messages.clone(),
                            },
                            builder: downcast(builder)?,
                        })?
                    }
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::NamespacedType(
                        reference,
                    ) => {
                        data.next_element_seed(RowDeserializer {
                            type_info: &TypeInfo {
                                package_name: Cow::Borrowed(&reference.package),
                                message_name: Cow::Borrowed(&reference.name),
                                messages: self.type_info.messages.clone(),
                            },
                            builder: downcast(builder)?,
                        })?
                    }
                    dora_ros2_bridge_msg_gen::types::primitives::NestableType::GenericString(t) => {
                        match t {
                            dora_ros2_bridge_msg_gen::types::primitives::GenericString::String | dora_ros2_bridge_msg_gen::types::primitives::GenericString::BoundedString(_)=> {
                                data.next_element_seed(string::StringDeserializer(downcast(builder)?))?
                            },
                            dora_ros2_bridge_msg_gen::types::primitives::GenericString::WString | dora_ros2_bridge_msg_gen::types::primitives::GenericString::BoundedWString(_) => {
                                data.next_element_seed(string::WStringDeserializer(downcast(builder)?))?
                            },
                        }
                    }
                },
                dora_ros2_bridge_msg_gen::types::MemberType::Array(a) => {
                    data.next_element_seed(array::ArrayDeserializer{ array_type : a, type_info: self.type_info, builder })?
                },
                dora_ros2_bridge_msg_gen::types::MemberType::Sequence(s) => {
                    data.next_element_seed(sequence::SequenceDeserializer{item_type: &s.value_type, type_info: self.type_info, builder })?
                },
                dora_ros2_bridge_msg_gen::types::MemberType::BoundedSequence(s) => {
                    data.next_element_seed(sequence::SequenceDeserializer{ item_type: &s.value_type, type_info: self.type_info, builder })?
                },
            };

            value.ok_or_else(|| {
                error(format!(
                    "struct member {} not present in message",
                    member.name
                ))
            })?;
        }

        self.builder.append(true);
        Ok(())
    }
}

/// Casts `builder` to the builder type `struct_fields` picks for a field.
fn downcast<T: 'static, E: serde::de::Error>(builder: &mut dyn ArrayBuilder) -> Result<&mut T, E> {
    builder
        .as_any_mut()
        .downcast_mut()
        .ok_or_else(|| error("Arrow builder does not match the ROS2 field type"))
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
    use arrow::array::{Array, AsArray, make_array};
    use byteorder::LittleEndian;
    use dora_ros2_bridge_msg_gen::types::{
        Member, MemberType, Message,
        primitives::{BasicType, GenericString, NamedType, NamespacedType, NestableType},
        sequences::{Array as FixedArray, BoundedSequence, Sequence},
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

    fn message(name: &str, members: Vec<Member>) -> (String, Message) {
        let message = Message {
            package: "test_pkg".to_string(),
            name: name.to_string(),
            members,
            constants: vec![],
        };
        (name.to_string(), message)
    }

    /// `Outer` of `test_pkg`, plus the messages of `other_pkg`.
    fn outer_type_info(
        messages: Vec<(String, Message)>,
        other_messages: Vec<(String, Message)>,
    ) -> TypeInfo<'static> {
        TypeInfo {
            package_name: Cow::Borrowed("test_pkg"),
            message_name: Cow::Borrowed("Outer"),
            messages: Arc::new(HashMap::from([
                ("test_pkg".to_string(), messages.into_iter().collect()),
                (
                    "other_pkg".to_string(),
                    other_messages.into_iter().collect(),
                ),
            ])),
        }
    }

    fn other_pkg(namespace: &str, name: &str) -> NestableType {
        NestableType::NamespacedType(NamespacedType {
            package: "other_pkg".to_string(),
            namespace: namespace.to_string(),
            name: name.to_string(),
        })
    }

    /// Every field kind, in every sequence shape, must come back with the same
    /// values, row order, and schema.
    #[test]
    fn struct_sequences_keep_rows_and_schema() {
        use BasicType::*;
        use arrow::{array::*, buffer::OffsetBuffer};
        use serde::de::DeserializeSeed;

        fn list(lengths: &[usize], values: ArrayRef) -> ArrayRef {
            let field = Field::new("item", values.data_type().clone(), true);
            let offsets = OffsetBuffer::from_lengths(lengths.iter().copied());
            Arc::new(ListArray::new(Arc::new(field), offsets, values, None))
        }
        fn structs(columns: Vec<(&str, ArrayRef)>) -> ArrayRef {
            let columns = columns.into_iter().map(|(name, array)| {
                let field = Field::new(name, array.data_type().clone(), true);
                (Arc::new(field), array)
            });
            Arc::new(StructArray::from(columns.collect::<Vec<_>>()))
        }
        let points = |x: ArrayRef| structs(vec![("x", x)]);
        let nested = |y: ArrayRef| structs(vec![("point", structs(vec![("y", y)]))]);
        let empties = || Arc::new(StructArray::new_empty_fields(3, None));

        let one = MemberType::NestableType;
        let seq = |value_type| MemberType::Sequence(Sequence { value_type });
        let basic = NestableType::BasicType;
        let text = NestableType::GenericString;
        let named = |name: &str| NestableType::NamedType(NamedType(name.to_string()));
        let (string, wstring) = (GenericString::String, GenericString::WString);
        let pair = MemberType::Array(FixedArray {
            value_type: named("Point"),
            size: 2,
        });

        // One column per field kind, with three rows each.
        let fields: Vec<(MemberType, ArrayRef)> = vec![
            (one(basic(I8)), create_array!(Int8, [-1, 2, 3])),
            (one(basic(I16)), create_array!(Int16, [-1, 2, 3])),
            (one(basic(I32)), create_array!(Int32, [-1, 2, 3])),
            (one(basic(I64)), create_array!(Int64, [-1, 2, 3])),
            (one(basic(U8)), create_array!(UInt8, [1, 2, 3])),
            (one(basic(Char)), create_array!(UInt8, [4, 5, 6])),
            (one(basic(Byte)), create_array!(UInt8, [7, 8, 9])),
            (one(basic(U16)), create_array!(UInt16, [1, 2, 3])),
            (one(basic(U32)), create_array!(UInt32, [1, 2, 3])),
            (one(basic(U64)), create_array!(UInt64, [1, 2, 3])),
            (one(basic(F32)), create_array!(Float32, [0.5, 1.5, 2.5])),
            (one(basic(F64)), create_array!(Float64, [0.5, 1.5, 2.5])),
            (
                one(basic(Bool)),
                create_array!(Boolean, [true, false, true]),
            ),
            (one(text(string)), create_array!(Utf8, ["a", "", "c"])),
            (one(text(wstring)), create_array!(Utf8, ["ä", "", "c"])),
            (one(named("Point")), points(create_array!(Int32, [1, 2, 3]))),
            (one(named("Empty")), empties()),
            (
                one(other_pkg("msg", "Nested")),
                nested(create_array!(Int32, [1, 2, 3])),
            ),
            (
                seq(basic(I32)),
                list(&[2, 0, 1], create_array!(Int32, [1, 2, 3])),
            ),
            (
                seq(basic(U8)),
                list(&[0, 2, 1], create_array!(UInt8, [1, 2, 3])),
            ),
            (
                seq(basic(Bool)),
                list(&[1, 0, 1], create_array!(Boolean, [true, false])),
            ),
            (
                seq(text(string)),
                list(&[1, 0, 1], create_array!(Utf8, ["a", "b"])),
            ),
            (
                seq(text(wstring)),
                list(&[0, 1, 1], create_array!(Utf8, ["a", "ö"])),
            ),
            (
                seq(other_pkg("msg", "Nested")),
                list(&[2, 0, 1], nested(create_array!(Int32, [1, 2, 3]))),
            ),
            (seq(named("Empty")), list(&[0, 2, 1], empties())),
            (
                pair,
                list(&[2; 3], points(create_array!(Int32, [1, 2, 3, 4, 5, 6]))),
            ),
        ];
        let names: Vec<_> = (0..fields.len()).map(|i| format!("f{i}")).collect();
        let (types, columns): (Vec<_>, Vec<_>) = fields.into_iter().unzip();
        let members = names.iter().zip(types).map(|(name, t)| member(name, t));
        let messages = vec![
            message("Point", vec![member("x", one(basic(I32)))]),
            message("Empty", vec![]),
            message("Row", members.collect()),
        ];
        // `Nested` must use the `Point` of its own package.
        let other_messages = vec![
            message("Point", vec![member("y", one(basic(I32)))]),
            message("Nested", vec![member("point", one(named("Point")))]),
        ];
        let rows = structs(names.iter().map(String::as_str).zip(columns).collect());
        let value = structs(vec![("rows", list(&[3], rows))]);

        let value_type = named("Row");
        for shape in [
            seq(value_type.clone()),
            MemberType::BoundedSequence(BoundedSequence {
                value_type: value_type.clone(),
                max_size: 3,
            }),
            MemberType::Array(FixedArray {
                value_type,
                size: 3,
            }),
        ] {
            let mut messages = messages.clone();
            messages.push(message("Outer", vec![member("rows", shape)]));
            let type_info = outer_type_info(messages, other_messages.clone());
            let typed = crate::TypedValue {
                value: &value,
                type_info: &type_info,
            };
            let bytes = crate::serialize_raw_cdr(&typed).unwrap();
            let decode = |bytes| crate::deserialize_raw_cdr(bytes, type_info.clone(), 1 << 20);

            assert_eq!(decode(&bytes).unwrap(), value.to_data());
            // A truncated payload is an error at every length.
            for len in 0..bytes.len() {
                assert!(decode(&bytes[..len]).is_err(), "accepted {len} bytes");
            }

            // The Python bridge tests decode from tokens instead of CDR.
            let serializer = serde_assert::Serializer::builder().build();
            let tokens = serde::Serialize::serialize(&typed, &serializer).unwrap();
            let decoded = StructDeserializer::new(Cow::Borrowed(&type_info))
                .deserialize(&mut serde_assert::Deserializer::builder(tokens).build())
                .unwrap();
            assert_eq!(decoded, value.to_data());
        }
    }

    #[test]
    fn invalid_message_references_are_rejected() {
        let sequence = |value_type| MemberType::Sequence(Sequence { value_type });
        for (member_type, expected) in [
            (
                MemberType::NestableType(other_pkg("srv", "Point")),
                "struct field f references non-message type",
            ),
            (
                sequence(other_pkg("srv", "Point")),
                "sequence item references non-message type",
            ),
            (
                sequence(other_pkg("msg", "Missing")),
                "could not find message type other_pkg::Missing",
            ),
        ] {
            let type_info = outer_type_info(
                vec![message("Outer", vec![member("f", member_type)])],
                vec![],
            );
            let error = crate::deserialize_raw_cdr(&[0, 1, 0, 0, 1, 0, 0, 0], type_info, 1 << 20)
                .unwrap_err()
                .to_string();
            assert!(error.contains(expected), "unexpected error: {error}");
        }
    }

    /// A hand built type that contains itself must be a decode error, not a
    /// stack overflow. The same nested type used twice is not a cycle.
    #[test]
    fn recursive_message_types_are_rejected() {
        fn type_info(name: &'static str, messages: Vec<(String, Message)>) -> TypeInfo<'static> {
            TypeInfo {
                package_name: Cow::Borrowed("test_pkg"),
                message_name: Cow::Borrowed(name),
                messages: Arc::new(HashMap::from([(
                    "test_pkg".to_string(),
                    messages.into_iter().collect(),
                )])),
            }
        }
        let named = |name: &str| NestableType::NamedType(NamedType(name.to_string()));
        let header = [0, 1, 0, 0];

        for messages in [
            vec![message(
                "A",
                vec![member(
                    "xs",
                    MemberType::Sequence(Sequence {
                        value_type: named("A"),
                    }),
                )],
            )],
            vec![message(
                "A",
                vec![member("child", MemberType::NestableType(named("A")))],
            )],
            vec![
                message("A", vec![member("b", MemberType::NestableType(named("B")))]),
                message("B", vec![member("a", MemberType::NestableType(named("A")))]),
            ],
        ] {
            let error = crate::deserialize_raw_cdr(&header, type_info("A", messages), 1024)
                .unwrap_err()
                .to_string();
            assert!(
                error.contains("contains itself"),
                "unexpected error: {error}"
            );
        }

        let type_info = type_info(
            "Pair",
            vec![
                message(
                    "Point",
                    vec![member(
                        "x",
                        MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                    )],
                ),
                message(
                    "Pair",
                    vec![
                        member("left", MemberType::NestableType(named("Point"))),
                        member("right", MemberType::NestableType(named("Point"))),
                    ],
                ),
            ],
        );
        let mut bytes = header.to_vec();
        bytes.extend_from_slice(&1i32.to_le_bytes());
        bytes.extend_from_slice(&2i32.to_le_bytes());
        let data = crate::deserialize_raw_cdr(&bytes, type_info, 1024).unwrap();
        let pair = make_array(data);
        let pair = pair.as_struct();
        let x = |name| {
            pair.column_by_name(name)
                .unwrap()
                .as_struct()
                .column_by_name("x")
                .unwrap()
                .as_primitive::<arrow::datatypes::Int32Type>()
                .value(0)
        };
        assert_eq!(x("left"), 1);
        assert_eq!(x("right"), 2);
    }
}
