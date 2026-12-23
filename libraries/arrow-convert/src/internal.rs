//! Raw access to the Arrow array inside a [`DoraArray`], for dora's own crates.
//!
//! # Not public API
//!
//! Everything in this module names dora's **internal** Arrow major and is
//! **exempt from dora's semver guarantee**. It changes — silently, in a minor
//! release — whenever dora bumps its internal Arrow. It is `pub` only because
//! `DoraArray` lives in this crate while the code that has to build and unwrap
//! it (`dora-node-api`, the C/C++/Python bindings, the record/replay nodes)
//! lives in others; Rust has no cross-crate `pub(crate)`.
//!
//! This module is deliberately **not** re-exported from `dora-node-api`, so it
//! is not reachable from the frozen 1.x surface. Do not depend on it from
//! outside the dora workspace. If you need the Arrow array, enable the feature
//! that names your major (`arrow-v59`, `arrow-v58`, …) and use
//! [`DoraArray::as_array`](crate::DoraArray::as_array) or the `TryFrom` impls
//! in the `ffi_bridge` module, which are version-honest and therefore cannot
//! drift under you.

use crate::DoraArray;
use arrow::{
    array::ArrayData,
    datatypes::{DataType, UnionMode},
};

/// Wrap an Arrow array (internal major) as a dora payload.
pub fn from_array_ref(array: arrow::array::ArrayRef) -> DoraArray {
    DoraArray(array)
}

/// Wrap Arrow [`ArrayData`] as a dora payload.
///
/// Use this rather than `make_array` for data that comes from another Arrow
/// implementation: `make_array` panics on some valid slices of nested structs.
pub fn from_array_data(data: ArrayData) -> DoraArray {
    let data = if has_nested_offset(&data) {
        slice_data(&data, 0, data.len())
    } else {
        data
    };
    DoraArray(arrow::array::make_array(data))
}

/// Whether any array with children has an offset. Received arrays have none, so
/// they skip `slice_data`.
fn has_nested_offset(data: &ArrayData) -> bool {
    let children = data.child_data();
    !children.is_empty() && (data.offset() != 0 || children.iter().any(has_nested_offset))
}

/// Like [`ArrayData::slice`], but for a struct, fixed-size list or sparse
/// union the offset ends up on the children only.
///
/// pyarrow and Arrow C++ keep the offset of a slice on the outermost array, so
/// `make_array` has to slice the children itself. In Arrow 59 that counts the
/// offset twice for a child that is a struct, and then panics
/// (apache/arrow-rs#7750, fixed in Arrow 60). With the offset already on the
/// children, there is nothing left for it to slice.
///
/// Panics if `offset + len` is greater than the length of `data`.
fn slice_data(data: &ArrayData, offset: usize, len: usize) -> ArrayData {
    assert!(
        offset.checked_add(len).is_some_and(|end| end <= data.len()),
        "slice is out of bounds"
    );
    if data.child_data().is_empty() {
        return data.slice(offset, len);
    }

    let start = data.offset() + offset;
    let mut slice = data
        .clone()
        .into_builder()
        .offset(0)
        .len(len)
        .nulls(data.nulls().map(|nulls| nulls.slice(offset, len)));
    let child_range = match data.data_type() {
        DataType::Struct(_) => Some((start, len)),
        DataType::FixedSizeList(_, size) => Some((start * *size as usize, len * *size as usize)),
        DataType::Union(_, UnionMode::Sparse) => {
            let type_ids = data.buffers()[0].slice_with_length(start, len);
            slice = slice.buffers(vec![type_ids]);
            Some((start, len))
        }
        // The other types find their values through offsets, keys or run ends.
        _ => {
            slice = slice.offset(start);
            None
        }
    };
    let children = data.child_data().iter().map(|child| {
        let (offset, len) = child_range.unwrap_or((0, child.len()));
        slice_data(child, offset, len)
    });
    let slice = slice.child_data(children.collect());
    // SAFETY: this describes a part of `data`, which is valid: the same buffers
    // and children, limited to the elements from `offset` to `offset + len`,
    // which the assertion above keeps in bounds.
    unsafe { slice.build_unchecked() }
}

/// Borrow the Arrow array (internal major) inside a dora payload.
pub fn array_ref(data: &DoraArray) -> &arrow::array::ArrayRef {
    &data.0
}

/// Take the Arrow array (internal major) out of a dora payload.
pub fn into_array_ref(data: DoraArray) -> arrow::array::ArrayRef {
    data.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use arrow::{
        array::{
            Array, ArrayData, ArrayRef, FixedSizeListArray, Int32Array, ListArray, StringArray,
            StructArray, UnionArray,
        },
        buffer::{NullBuffer, OffsetBuffer, ScalarBuffer},
        datatypes::{Field, UnionFields},
    };
    use std::sync::Arc;

    /// Slice `array` the way pyarrow and Arrow C++ do: the offset stays on the
    /// outermost array and its children stay whole.
    fn foreign_slice(array: &dyn Array, offset: usize, len: usize) -> ArrayData {
        array
            .to_data()
            .into_builder()
            .offset(offset)
            .len(len)
            .nulls(array.nulls().map(|nulls| nulls.slice(offset, len)))
            .build()
            .expect("a slice of a valid array is valid")
    }

    fn field(name: &str, array: &dyn Array) -> Arc<Field> {
        Arc::new(Field::new(name, array.data_type().clone(), true))
    }

    /// `{x: int32, name: string}`, with nulls in the struct and in a field.
    fn point(len: i32) -> ArrayRef {
        let x: ArrayRef = Arc::new(Int32Array::from_iter_values(0..len));
        let name: ArrayRef = Arc::new(StringArray::from_iter(
            (0..len).map(|i| (i % 4 != 0).then(|| format!("p{i}"))),
        ));
        let nulls = NullBuffer::from_iter((0..len).map(|i| i % 5 != 3));
        let fields = vec![field("x", &x), field("name", &name)];
        Arc::new(StructArray::new(fields.into(), vec![x, name], Some(nulls)))
    }

    fn pose(len: i32) -> ArrayRef {
        let (position, target) = (point(len), point(len));
        let nulls = NullBuffer::from_iter((0..len).map(|i| i % 6 != 4));
        let fields = vec![field("position", &position), field("target", &target)];
        Arc::new(StructArray::new(
            fields.into(),
            vec![position, target],
            Some(nulls),
        ))
    }

    /// Arrow 59 applied the offset of such a slice twice to the children of a
    /// nested struct and panicked with `assertion failed: end <= self.len()`.
    #[test]
    fn from_array_data_accepts_foreign_slices_of_nested_structs() {
        let pose = pose(12);
        let deep = {
            let fields = vec![field("pose", &pose)];
            Arc::new(StructArray::new(fields.into(), vec![pose.clone()], None)) as ArrayRef
        };
        let pair = {
            let points = point(24);
            let nulls = NullBuffer::from_iter((0..12).map(|i| i % 7 != 5));
            Arc::new(FixedSizeListArray::new(
                field("item", &points),
                2,
                points,
                Some(nulls),
            )) as ArrayRef
        };
        let struct_of_pair = {
            let fields = vec![field("pair", &pair)];
            Arc::new(StructArray::new(fields.into(), vec![pair.clone()], None)) as ArrayRef
        };
        let sparse_union = {
            let (points, ints) = (
                point(12),
                Arc::new(Int32Array::from_iter_values(100..112)) as ArrayRef,
            );
            let fields: UnionFields = [(0, field("point", &points)), (1, field("int", &ints))]
                .into_iter()
                .collect();
            let type_ids: ScalarBuffer<i8> = (0..12).map(|i| i % 2).collect();
            Arc::new(UnionArray::try_new(fields, type_ids, None, vec![points, ints]).unwrap())
                as ArrayRef
        };

        for array in [pose, deep, pair, struct_of_pair, sparse_union] {
            for (offset, len) in [(0, 12), (0, 5), (3, 7), (11, 1), (4, 0), (12, 0)] {
                let actual = from_array_data(foreign_slice(&array, offset, len));
                assert_eq!(
                    array_ref(&actual),
                    &array.slice(offset, len),
                    "{offset}..+{len} of {}",
                    array.data_type()
                );
            }
        }
    }

    /// The values of a list are not sliced with the list, but can be a slice
    /// themselves.
    #[test]
    fn from_array_data_accepts_a_list_of_a_foreign_slice() {
        let pose = pose(12);
        let list = |values: ArrayRef| {
            let offsets = OffsetBuffer::from_lengths([3, 0, 4]);
            ListArray::new(field("item", &values), offsets, values, None)
        };
        let expected = list(pose.slice(4, 7));
        let data = expected
            .to_data()
            .into_builder()
            .child_data(vec![foreign_slice(&pose, 4, 7)])
            .build()
            .unwrap();

        let whole = from_array_data(data.clone());
        assert_eq!(array_ref(&whole).as_ref(), &expected as &dyn Array);

        let sliced = data.into_builder().offset(1).len(2).build().unwrap();
        let sliced = from_array_data(sliced);
        assert_eq!(
            array_ref(&sliced).as_ref(),
            &expected.slice(1, 2) as &dyn Array
        );
    }

    /// The buffers have to be shared: payloads can be large.
    #[test]
    fn from_array_data_does_not_copy_a_nested_slice() {
        let values = Int32Array::from_iter_values(0..12);
        let first = values.values().as_ptr();
        let values: ArrayRef = Arc::new(values);
        let inner: ArrayRef = Arc::new(StructArray::new(
            vec![field("x", &values)].into(),
            vec![values],
            None,
        ));
        let outer = StructArray::new(vec![field("inner", &inner)].into(), vec![inner], None);

        let data = array_ref(&from_array_data(foreign_slice(&outer, 3, 7))).to_data();
        let x = &data.child_data()[0].child_data()[0];
        assert_eq!(x.buffer::<i32>(0)[..x.len()], [3, 4, 5, 6, 7, 8, 9]);
        assert_eq!(x.buffer::<i32>(0).as_ptr(), first.wrapping_add(3));
    }

    #[test]
    #[should_panic(expected = "slice is out of bounds")]
    fn slice_past_the_end_of_a_list_panics() {
        let list = ListArray::new(
            Arc::new(Field::new_list_field(DataType::Int32, true)),
            OffsetBuffer::from_lengths([1, 2]),
            Arc::new(Int32Array::from(vec![1, 2, 3])),
            None,
        );
        slice_data(&list.to_data(), 0, 3);
    }
}
