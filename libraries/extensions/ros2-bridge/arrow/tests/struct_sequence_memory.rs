//! Regression test for #4843. It has its own file because it replaces the global
//! allocator to measure heap use, and no other test may allocate meanwhile.

use arrow::{
    array::{Array, AsArray, make_array},
    datatypes::DataType,
};
use dora_ros2_bridge_arrow::{TypeInfo, deserialize_raw_cdr};
use dora_ros2_bridge_msg_gen::types::{
    Member, MemberType, Message,
    primitives::{BasicType, NamedType, NestableType},
    sequences::Sequence,
};
use std::{
    alloc::{GlobalAlloc, Layout, System},
    borrow::Cow,
    collections::HashMap,
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering::Relaxed},
    },
};

static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

struct CountingAllocator;

// SAFETY: every call is forwarded to `System`.
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let live = LIVE.fetch_add(layout.size(), Relaxed) + layout.size();
        PEAK.fetch_max(live, Relaxed);
        // SAFETY: the caller upholds the `GlobalAlloc` contract.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        LIVE.fetch_sub(layout.size(), Relaxed);
        // SAFETY: `ptr` came from `System.alloc` with the same layout.
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

fn message(name: &str, member: &str, r#type: MemberType) -> (String, Message) {
    let message = Message {
        package: "test_pkg".to_string(),
        name: name.to_string(),
        members: vec![Member {
            name: member.to_string(),
            r#type,
            default: None,
        }],
        constants: vec![],
    };
    (name.to_string(), message)
}

/// A struct can take a single byte in the payload, so heap use must follow the
/// payload size and not add a fixed cost per element.
#[test]
fn struct_sequence_heap_use_follows_the_payload() {
    const ELEMENTS: usize = 10_000;

    let byte = MemberType::NestableType(NestableType::BasicType(BasicType::U8));
    let elements = MemberType::Sequence(Sequence {
        value_type: NestableType::NamedType(NamedType("Element".to_string())),
    });
    let package = HashMap::from([
        message("Element", "b", byte),
        message("Outer", "elements", elements),
    ]);
    let type_info = TypeInfo {
        package_name: Cow::Borrowed("test_pkg"),
        message_name: Cow::Borrowed("Outer"),
        messages: Arc::new(HashMap::from([("test_pkg".to_string(), package)])),
    };
    // Encapsulation header, element count, then one byte per element.
    let mut payload = vec![0, 1, 0, 0];
    payload.extend_from_slice(&(ELEMENTS as u32).to_le_bytes());
    payload.resize(payload.len() + ELEMENTS, 0);

    let before = LIVE.load(Relaxed);
    PEAK.store(before, Relaxed);
    let data = deserialize_raw_cdr(&payload, type_info, payload.len()).unwrap();
    let peak = PEAK.load(Relaxed) - before;

    let limit = 10 * payload.len();
    assert!(
        peak < limit,
        "peak heap use was {peak} bytes, limit is {limit}"
    );

    let array = make_array(data);
    assert_eq!(array.len(), 1);
    let elements = array
        .as_struct()
        .column_by_name("elements")
        .unwrap()
        .as_list::<i32>();
    let rows = elements.value(0);
    assert_eq!(rows.len(), ELEMENTS);
    assert!(matches!(
        rows.data_type(),
        DataType::Struct(fields) if fields.len() == 1 && fields[0].name() == "b"
    ));
}
