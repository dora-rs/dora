use super::*;
use crate::{
    aligned_vec::AVec,
    daemon_to_node::NodeConfig,
    metadata::{Metadata, Parameter},
    node_to_daemon::NodeRegisterRequest,
};

fn timestamp() -> uhlc::Timestamp {
    uhlc::HLC::default().new_timestamp()
}

fn metadata() -> Metadata {
    Metadata::from_parameters(
        timestamp(),
        [
            ("count".into(), Parameter::Integer(-12345)),
            (
                "names".into(),
                Parameter::ListString(vec!["rgb".into(), "Δ".into()]),
            ),
            ("scale".into(), Parameter::ListFloat(vec![0.125, -1.0])),
            ("enabled".into(), Parameter::Bool(true)),
        ]
        .into(),
    )
}

fn data(n: usize) -> DataMessage {
    let mut bytes = AVec::with_capacity(128, n);
    bytes.resize(n, 0xab);
    DataMessage::Vec(bytes)
}

fn check(frame: TcpFrame<'_>, value: &impl serde::Serialize, hint: usize) {
    let body = crate::encode_presized(value, hint).unwrap();
    let mut parts = frame.segments();
    let first = parts.next().unwrap();
    assert_eq!(&first[..8], &(body.len() as u64).to_le_bytes());
    if body.len() <= COALESCE_THRESHOLD {
        assert_eq!(first.len(), 8 + body.len());
    }
    let mut rest = body.as_slice();
    for part in std::iter::once(&first[8..]).chain(parts) {
        rest = rest
            .strip_prefix(part)
            .expect("frame differs from encode_presized");
    }
    assert!(rest.is_empty());
}

fn request(inner: DaemonRequest) {
    let value = Timestamped {
        inner,
        timestamp: timestamp(),
    };
    check(
        TcpFrame::request(&value).unwrap(),
        &value,
        value.inner.encode_size_hint(),
    );
}

fn reply(value: DaemonReply) {
    check(
        TcpFrame::reply(&value).unwrap(),
        &value,
        value.encode_size_hint(),
    );
}

#[test]
fn request_wire_matches_postcard() {
    use DaemonRequest::*;
    let name = || "name".to_string();
    request(Register(NodeRegisterRequest::new(
        crate::DataflowId::nil(),
        name().into(),
    )));
    request(Subscribe);
    request(SendMessage {
        output_id: name().into(),
        metadata: metadata(),
        data: None,
    });
    request(OutputSent {
        output_id: name().into(),
        metadata: metadata(),
    });
    request(CloseOutputs(vec![name().into()]));
    request(OutputsDone);
    request(NextEvent);
    request(EventStreamDropped);
    request(NodeConfig {
        node_id: name().into(),
    });
    request(ExtensionLoad {
        namespace: name(),
        key: name(),
        remove: true,
    });
    request(ExtensionDrop {
        namespace: name(),
        key: name(),
    });
    for n in [0, 1, 127, 128, 16383, 16384, 4 << 20] {
        request(SendMessage {
            output_id: name().into(),
            metadata: metadata(),
            data: Some(data(n)),
        });
        request(ExtensionStore {
            namespace: name(),
            key: name(),
            value: vec![3; n],
        });
        request(ExtensionRequest {
            namespace: name(),
            payload: vec![4; n],
        });
    }
}

#[test]
fn reply_wire_matches_postcard() {
    reply(DaemonReply::Result(Ok(())));
    reply(DaemonReply::Result(Err("failure".into())));
    reply(DaemonReply::NodeConfig {
        result: Err("unknown".into()),
    });
    reply(DaemonReply::NodeConfig {
        result: Ok(NodeConfig {
            dataflow_id: crate::DataflowId::nil(),
            node_id: "node".to_string().into(),
            run_config: Default::default(),
            daemon_communication: None,
            dataflow_descriptor: serde_yaml::Value::Null,
            dynamic: true,
            write_events_to: None,
            restart_count: 0,
            output_routing: None,
        }),
    });
    reply(DaemonReply::Empty);
    reply(DaemonReply::ExtensionValue { value: None });
    reply(DaemonReply::NextEvents(vec![]));
    for n in [0, 1, 127, 128, 16383, 16384, 4 << 20] {
        reply(DaemonReply::ExtensionValue {
            value: Some(vec![1; n]),
        });
        reply(DaemonReply::ExtensionReply {
            payload: vec![2; n],
        });
    }
}

#[test]
fn small_input_batches_use_one_segment() {
    let timestamp = timestamp();
    for (count, size) in [(1000, 64), (300, 1024), (1000, 4096)] {
        let value = DaemonReply::NextEvents(
            (0..count)
                .map(|_| Timestamped {
                    inner: NodeEvent::Input {
                        id: "in".to_string().into(),
                        metadata: Metadata::new(timestamp).into(),
                        data: Some(data(size).into()),
                    },
                    timestamp,
                })
                .collect(),
        );
        let frame = TcpFrame::reply(&value).unwrap();
        assert_eq!(
            frame.segments().count(),
            1,
            "{count} inputs of {size} bytes"
        );
        check(frame, &value, value.encode_size_hint());
    }
}

#[test]
fn interleaved_events_borrow_the_original_payloads() {
    use NodeEvent::*;
    let id = || "in".to_string().into();
    let input = |n| Input {
        id: id(),
        metadata: metadata().into(),
        data: Some(data(n).into()),
    };
    let events = vec![
        input(0),
        input(12),
        input(COALESCE_THRESHOLD),
        input(4 << 20),
        InputClosed { id: id() },
        InputRecovered { id: id() },
        input(128),
        input(COALESCE_THRESHOLD - 1),
        Reload { operator_id: None },
        Input {
            id: id(),
            metadata: metadata().into(),
            data: None,
        },
        NodeRestarted {
            id: "node".to_string().into(),
        },
        ParamUpdate {
            key: "param".into(),
            value_json: vec![5; 65536],
        },
        ParamDeleted {
            key: "param".into(),
        },
        input(2 << 20),
        NodeFailed {
            affected_input_ids: vec![id()],
            error: "failed".into(),
            source_node_id: "source".to_string().into(),
        },
        ExtensionDropped {
            namespace: "ns".into(),
            key: "key".into(),
        },
        AllInputsClosed,
        Stop,
    ]
    .into_iter()
    .map(|inner| Timestamped {
        inner,
        timestamp: timestamp(),
    })
    .collect();
    let value = DaemonReply::NextEvents(events);
    let frame = TcpFrame::reply(&value).unwrap();
    // Three large inputs and one parameter, each separated by owned bytes.
    assert_eq!(frame.segments().count(), 9);
    let DaemonReply::NextEvents(events) = &value else {
        unreachable!()
    };
    for event in events {
        if let Input {
            data: Some(bytes), ..
        } = &event.inner
        {
            let DataMessage::Vec(payload) = &**bytes;
            if payload.len() >= COALESCE_THRESHOLD {
                assert!(frame.segments().any(|s| std::ptr::eq(s, &payload[..])));
            }
        }
        if let ParamUpdate { value_json, .. } = &event.inner {
            assert!(frame.segments().any(|s| std::ptr::eq(s, &value_json[..])));
        }
    }
    check(frame, &value, value.encode_size_hint());
}

#[test]
fn small_payloads_coalesce_even_if_the_envelope_crosses_the_threshold() {
    for len in [
        COALESCE_THRESHOLD - 1,
        COALESCE_THRESHOLD,
        COALESCE_THRESHOLD + 1,
    ] {
        // One variant byte and a two-byte length varint.
        let value = DaemonReply::ExtensionReply {
            payload: vec![1; len - 3],
        };
        assert_eq!(crate::serialized_size(&value).unwrap(), len);
        let frame = TcpFrame::reply(&value).unwrap();
        assert_eq!(frame.segments().count(), 1);
        check(frame, &value, value.encode_size_hint());

        let timestamp = timestamp();
        let overhead = 1 + 1 + 2 + crate::serialized_size(&timestamp).unwrap();
        let request = Timestamped {
            inner: DaemonRequest::ExtensionRequest {
                namespace: String::new(),
                payload: vec![2; len - overhead],
            },
            timestamp,
        };
        assert_eq!(crate::serialized_size(&request).unwrap(), len);
        let frame = TcpFrame::request(&request).unwrap();
        assert_eq!(frame.segments().count(), 1);
        check(frame, &request, request.inner.encode_size_hint());
    }
}

#[test]
fn large_metadata_and_small_payload_share_one_segment() {
    let mut metadata = metadata();
    metadata
        .parameters
        .insert("description".into(), Parameter::String("x".repeat(100_000)));
    let value = Timestamped {
        inner: DaemonRequest::SendMessage {
            output_id: "frame".to_string().into(),
            metadata,
            data: Some(data(16)),
        },
        timestamp: timestamp(),
    };
    let frame = TcpFrame::request(&value).unwrap();
    assert_eq!(frame.segments().count(), 1);
    check(frame, &value, value.inner.encode_size_hint());
}
