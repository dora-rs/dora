use arrow::array::{ArrayBuilder, ListBuilder};
use dora_ros2_bridge_msg_gen::types::sequences;

use crate::TypeInfo;

use super::{downcast, sequence::SequenceVisitor};

pub struct ArrayDeserializer<'a> {
    pub array_type: &'a sequences::Array,
    pub type_info: &'a TypeInfo<'a>,
    pub builder: &'a mut dyn ArrayBuilder,
}

impl<'de> serde::de::DeserializeSeed<'de> for ArrayDeserializer<'_> {
    type Value = ();

    fn deserialize<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let list: &mut ListBuilder<Box<dyn ArrayBuilder>> = downcast(self.builder)?;
        deserializer.deserialize_tuple(
            self.array_type.size,
            SequenceVisitor {
                item_type: &self.array_type.value_type,
                type_info: self.type_info,
                out: list.values().as_mut(),
            },
        )?;
        list.append(true);
        Ok(())
    }
}
