use arrow::{
    array::{ArrayBuilder, BooleanBuilder, PrimitiveBuilder},
    datatypes::{self, ArrowPrimitiveType},
};
use dora_ros2_bridge_msg_gen::types::primitives::BasicType;
use serde::{Deserialize, de::SeqAccess};

use super::downcast;

/// Appends the next element of `seq` to `builder`, or returns `None` if there
/// is none.
pub fn append_next<'de, A: SeqAccess<'de>>(
    seq: &mut A,
    ty: &BasicType,
    builder: &mut dyn ArrayBuilder,
) -> Result<Option<()>, A::Error> {
    match ty {
        BasicType::I8 => append::<_, datatypes::Int8Type>(seq, builder),
        BasicType::I16 => append::<_, datatypes::Int16Type>(seq, builder),
        BasicType::I32 => append::<_, datatypes::Int32Type>(seq, builder),
        BasicType::I64 => append::<_, datatypes::Int64Type>(seq, builder),
        BasicType::U8 | BasicType::Char | BasicType::Byte => {
            append::<_, datatypes::UInt8Type>(seq, builder)
        }
        BasicType::U16 => append::<_, datatypes::UInt16Type>(seq, builder),
        BasicType::U32 => append::<_, datatypes::UInt32Type>(seq, builder),
        BasicType::U64 => append::<_, datatypes::UInt64Type>(seq, builder),
        BasicType::F32 => append::<_, datatypes::Float32Type>(seq, builder),
        BasicType::F64 => append::<_, datatypes::Float64Type>(seq, builder),
        BasicType::Bool => {
            let builder: &mut BooleanBuilder = downcast(builder)?;
            Ok(seq.next_element()?.map(|value| builder.append_value(value)))
        }
    }
}

fn append<'de, A, T>(seq: &mut A, builder: &mut dyn ArrayBuilder) -> Result<Option<()>, A::Error>
where
    A: SeqAccess<'de>,
    T: ArrowPrimitiveType,
    T::Native: Deserialize<'de>,
{
    let builder: &mut PrimitiveBuilder<T> = downcast(builder)?;
    Ok(seq.next_element()?.map(|value| builder.append_value(value)))
}
