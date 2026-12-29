//! Startup-handshake routing: which consumers must ack a producer's startup
//! markers, and which outputs must stay on the daemon path.
//!
//! The daemon computes this from the **actual** placement of the dataflow's
//! nodes at spawn time (`spawn_nodes` — the set this daemon was told to run),
//! not from the descriptor's `deploy` section, which is scheduling *intent*
//! that label-based placement can resolve differently. The result is delivered
//! to each node via `NodeConfigV2::output_routing`
//! (`dora_message::node_config::NodeConfigV2`).
//!
//! Policy (see the `OutputRouting` docs for the consumer-side contract):
//! - a consumer declaring **backpressure** pins the output to the daemon path.
//!   Direct zenoh callbacks `try_send` into the receiver's shared ingress
//!   channel and drop when it is full, before the per-input scheduler ever
//!   sees the event, so a timer or a busier input can discard a backpressure
//!   input outright. The daemon path feeds that channel with a blocking send,
//!   and when the receiver's per-node channel is full too, the producer's
//!   listener holds the producer's send until there is room
//!   (`DeferredDelivery` in `local_delivery.rs`, [`backpressured_outputs`]),
//!   so a local producer stalls rather than loses the message. Cross-daemon
//!   forwarding is still a bounded `try_send`: a remote producer cannot be
//!   held, so that drop is counted and logged instead. The pin applies to
//!   every fan-out consumer of the output, and the daemon path carries the
//!   daemon message size limit.
//! - an output in the producer's `retained_outputs` is pinned to the daemon
//!   path whatever its consumers are, even with none: the daemon can only
//!   retain a message it sees.
//! - a **static** consumer becomes a required acker, wherever it runs: the
//!   producer keeps the output on the lossless daemon path until this
//!   consumer's startup ack proves the direct zenoh route end-to-end. The
//!   producer gives that proof a bounded startup window and pins the output to
//!   the daemon path for the run if it does not arrive in time, so adding a
//!   required acker that is slow to answer costs the fast path rather than
//!   reordering a live topic (dora-rs/dora#2891).
//! - a **remote static** consumer only qualifies when its producer has an
//!   endpoint that consumer's machine can dial — `routable_producers`, decided
//!   by `spawn::reserve_node_listeners`. Without one there is no route to
//!   prove, so waiting for an ack that cannot come would spend a whole startup
//!   window before falling back to where the output belonged all along:
//!   `daemon_only`.
//! - a consumer under another daemon that is **dynamic** pins the output to the
//!   daemon path unconditionally: it joins at an arbitrary time, so no endpoint
//!   can be planned for it and only forwarding can ever reach it.
//! - **local dynamic** consumers are neither: they join at arbitrary times (or
//!   never), so nothing may wait on them, and their pre-join messages are
//!   inherently out of scope.
//!
//! A remote static consumer that acks takes its edge off the daemon path
//! entirely — producer node to consumer node, one zenoh hop, no daemon on
//! either side of the wire. Note that `daemon_only` remains sticky per
//! *output*, not per consumer: an output with a remote dynamic consumer stays
//! pinned for all of them, because only daemon-path sends feed the inter-daemon
//! forwarder (dora #2738).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use dora_core::{
    config::{Input, InputMapping},
    descriptor::ResolvedNode,
};
use dora_message::{
    daemon_to_node::{OutputRouting, RequiredAcker},
    id::{DataId, NodeId},
};

use crate::{CoreNodeKindExt, OutputId, node_inputs};

/// Whether an input declares `queue_policy: backpressure` — the one input
/// policy that decides routing. Single definition so the spawn-time routing,
/// the live-dataflow routing and the add/replace admission check cannot drift.
pub fn input_is_backpressure(input: &Input) -> bool {
    input.queue_policy == Some(dora_message::config::QueuePolicy::Backpressure)
}

/// The outputs of every producer in `nodes` that feed at least one
/// `queue_policy: backpressure` input of a consumer accepted by `consumers`,
/// keyed by producer. With every consumer, these are the outputs a
/// producer's listener asks the daemon loop to hand back rather than drop
/// (`DeferredDelivery`); with only the consumers on other daemons, the
/// outputs whose cross-daemon forward must not be lost quietly. Producers on
/// other daemons are included and simply never looked up.
pub fn backpressured_outputs(
    nodes: &BTreeMap<NodeId, ResolvedNode>,
    consumers: impl Fn(&NodeId) -> bool,
) -> BTreeMap<NodeId, BTreeSet<DataId>> {
    let mut outputs: BTreeMap<NodeId, BTreeSet<DataId>> = BTreeMap::new();
    for consumer in nodes.values().filter(|consumer| consumers(&consumer.id)) {
        for (_, input) in node_inputs(consumer) {
            if !input_is_backpressure(&input) {
                continue;
            }
            let InputMapping::User(mapping) = input.mapping else {
                continue;
            };
            outputs
                .entry(mapping.source)
                .or_default()
                .insert(mapping.output);
        }
    }
    outputs
}

/// [`backpressured_outputs`] for one node entering a running dataflow, judged
/// from the live routing table: the outputs among `outputs` with a current
/// receiver whose input `requires_backpressure`. A backpressure consumer
/// added *later* behind a running producer is not in that producer's set:
/// `unpinnable_backpressure_input` refuses it unless the output is already
/// on the daemon path, and in that case its overflow is a counted drop
/// rather than a held producer.
pub fn added_node_backpressured_outputs(
    node_id: &NodeId,
    outputs: &BTreeSet<DataId>,
    mappings: &HashMap<OutputId, BTreeSet<(NodeId, DataId)>>,
    requires_backpressure: impl Fn(&NodeId, &DataId) -> bool,
) -> BTreeSet<DataId> {
    outputs
        .iter()
        .filter(|output_id| {
            mappings
                .get(&OutputId(node_id.clone(), (*output_id).clone()))
                .is_some_and(|receivers| {
                    receivers
                        .iter()
                        .any(|(receiver, input_id)| requires_backpressure(receiver, input_id))
                })
        })
        .cloned()
        .collect()
}

/// Computes the per-output routing for every producer in `local_nodes`, from
/// the full resolved node set of the dataflow.
///
/// Every declared output of a local producer gets an entry (a zero-consumer
/// output resolves to the default routing: no pin, no required ackers — the
/// producer may use the direct zenoh path immediately). Consumers of remote
/// producers are ignored here; the remote producer's own daemon decides those.
///
/// `routable_producers` are the local nodes that were given an endpoint
/// reachable from other machines, which is what makes a *remote* consumer's
/// direct route possible at all.
pub fn compute_output_routing(
    nodes: &BTreeMap<NodeId, ResolvedNode>,
    local_nodes: &BTreeSet<NodeId>,
    routable_producers: &BTreeSet<NodeId>,
) -> BTreeMap<NodeId, BTreeMap<DataId, OutputRouting>> {
    let mut routing: BTreeMap<NodeId, BTreeMap<DataId, OutputRouting>> = local_nodes
        .iter()
        .filter_map(|id| nodes.get(id))
        .map(|producer| {
            let mut outputs = producer
                .kind
                .run_config()
                .outputs
                .into_iter()
                .map(|output_id| (output_id, OutputRouting::default()))
                .collect();
            pin_retained_outputs(&producer.retained_outputs, &mut outputs);
            (producer.id.clone(), outputs)
        })
        .collect();

    for consumer in nodes.values() {
        let consumer_local = local_nodes.contains(&consumer.id);
        let consumer_dynamic = consumer.kind.dynamic();
        for (input_id, input) in node_inputs(consumer) {
            // A liveness deadline on a *remote* input is only fed by the
            // daemon path (see the `daemon_only` reasoning below).
            let watches_liveness = input.input_timeout.is_some();
            let requires_backpressure = input_is_backpressure(&input);
            let InputMapping::User(mapping) = input.mapping else {
                continue;
            };
            // Producer not local (or not declared): not this daemon's call.
            let Some(outputs) = routing.get_mut(&mapping.source) else {
                continue;
            };
            // Input referencing an undeclared output: descriptor validation's
            // problem, not routing's.
            let Some(entry) = outputs.get_mut(&mapping.output) else {
                continue;
            };
            if requires_backpressure {
                entry.daemon_only = true;
                continue;
            }
            // A dynamic consumer is never an acker — nothing may wait on a node
            // that may never join — and a *remote* one additionally pins the
            // output, since forwarding is the only way to reach it.
            if consumer_dynamic {
                if !consumer_local {
                    entry.daemon_only = true;
                }
            } else if consumer_local
                || (routable_producers.contains(&mapping.source) && !watches_liveness)
            {
                entry.required_ackers.insert(RequiredAcker {
                    node_id: consumer.id.clone(),
                    input_id,
                });
            } else {
                // Two reasons to pin a remote static consumer's output.
                //
                // No dialable producer endpoint: there is no direct route to
                // prove, so pinning beats spending a startup window waiting for
                // an ack that cannot arrive.
                //
                // Or the consumer declares an `input_timeout`: its deadline is
                // armed unfired and refreshed only when its *own* daemon sees
                // the message — either delivering it (`send_output_to_local_
                // receivers`) or being told about it by a local producer
                // (`note_output_sent_to_local_receivers`, which walks local
                // mappings only). A direct cross-machine send reaches neither,
                // so `last_received` would stay `None`, the deadline would
                // never fire, and `input_timeout` — plus the circuit breaker
                // built on it — would silently stop working on exactly the
                // edges most likely to need it. The fast path is not worth a
                // liveness guarantee the descriptor asked for.
                entry.daemon_only = true;
            }
        }
    }

    routing
}

/// Routing for a node added to a *running* dataflow (`dora node add`),
/// computed from the live dataflow state rather than the (stale) descriptor.
///
/// Receivers exist at add time only when a node of the same id ran before
/// (remove + re-add) — their subscribers and ack publishers are still alive,
/// so the ordinary handshake proves those routes again. An output with **no**
/// current receivers is pinned to the daemon path: its future consumers can
/// only be wired via `dora node connect` (`AddMapping`), and connect-edges
/// deliver solely on the daemon path — a direct-zenoh output would starve
/// them (the consumer has no zenoh subscriber for a source it didn't declare).
/// Live input policies also retain a backpressure consumer's daemon-route pin
/// when its producer is added again or replaced.
pub fn added_node_output_routing(
    node_id: &NodeId,
    outputs: BTreeSet<DataId>,
    mappings: &HashMap<OutputId, BTreeSet<(NodeId, DataId)>>,
    open_external_mappings: &BTreeSet<OutputId>,
    dynamic_nodes: &BTreeSet<NodeId>,
    requires_backpressure: impl Fn(&NodeId, &DataId) -> bool,
) -> BTreeMap<DataId, OutputRouting> {
    outputs
        .into_iter()
        .map(|output_id| {
            let output = OutputId(node_id.clone(), output_id.clone());
            let mut routing = OutputRouting {
                daemon_only: open_external_mappings.contains(&output),
                ..Default::default()
            };
            match mappings
                .get(&output)
                .filter(|receivers| !receivers.is_empty())
            {
                Some(receivers) => {
                    for (receiver, input_id) in receivers {
                        if requires_backpressure(receiver, input_id) {
                            routing.daemon_only = true;
                            continue;
                        }
                        if !dynamic_nodes.contains(receiver) {
                            routing.required_ackers.insert(RequiredAcker {
                                node_id: receiver.clone(),
                                input_id: input_id.clone(),
                            });
                        }
                    }
                }
                None => {
                    routing.daemon_only = true;
                }
            }
            (output_id, routing)
        })
        .collect()
}

/// Pins a producer's retained outputs to the daemon path, so that the daemon
/// sees every message it has to retain.
pub fn pin_retained_outputs(
    retained: &BTreeSet<DataId>,
    routing: &mut BTreeMap<DataId, OutputRouting>,
) {
    for output in retained {
        if let Some(entry) = routing.get_mut(output) {
            entry.daemon_only = true;
        }
    }
}

/// Pins the outputs a node feeds back into itself through a backpressure
/// input. [`added_node_output_routing`] works from the live mappings, and a
/// node entering the dataflow has none of its own yet — they are installed
/// after its spawn succeeds — so its self-loops are invisible there. Any
/// other consumer's policy is already in the live state; only the node's own
/// inputs need this pass.
pub fn pin_backpressure_self_loops(
    node_id: &NodeId,
    inputs: &BTreeMap<DataId, Input>,
    routing: &mut BTreeMap<DataId, OutputRouting>,
) {
    for input in inputs.values().filter(|input| input_is_backpressure(input)) {
        let InputMapping::User(mapping) = &input.mapping else {
            continue;
        };
        if &mapping.source != node_id {
            continue;
        }
        if let Some(entry) = routing.get_mut(&mapping.output) {
            entry.daemon_only = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_core::descriptor::{Descriptor, DescriptorExt};
    use dora_message::config::QueuePolicy;

    /// Routing where every local producer is dialable from other machines —
    /// the state after a successful endpoint exchange.
    fn routing_for(
        yaml: &str,
        local: &[&str],
    ) -> BTreeMap<NodeId, BTreeMap<DataId, OutputRouting>> {
        routing_with_routable(yaml, local, local)
    }

    fn routing_with_routable(
        yaml: &str,
        local: &[&str],
        routable: &[&str],
    ) -> BTreeMap<NodeId, BTreeMap<DataId, OutputRouting>> {
        let descriptor: Descriptor = serde_yaml::from_str(yaml).expect("parse descriptor");
        let nodes = descriptor
            .resolve_aliases_and_set_defaults()
            .expect("resolve descriptor");
        let local_nodes: BTreeSet<NodeId> = local
            .iter()
            .map(|id| NodeId::from(id.to_string()))
            .collect();
        let routable_producers: BTreeSet<NodeId> = routable
            .iter()
            .map(|id| NodeId::from(id.to_string()))
            .collect();
        compute_output_routing(&nodes, &local_nodes, &routable_producers)
    }

    /// A retained output stays on the daemon path with no consumer at all, and
    /// next to an ordinary one that would otherwise get the direct path.
    #[test]
    fn retained_outputs_are_pinned_whatever_their_consumers_are() {
        let yaml = r#"
nodes:
  - id: source
    path: ./source
    outputs: [calibration, unconsumed, image]
    retained_outputs: [calibration, unconsumed]
  - id: sink
    path: ./sink
    inputs:
      calibration: source/calibration
      image: source/image
"#;
        let routing = routing_for(yaml, &["source", "sink"]);
        let outputs = &routing[&NodeId::from("source".to_string())];
        let daemon_only = |id: &str| outputs[&DataId::from(id.to_string())].daemon_only;
        assert!(daemon_only("calibration"));
        assert!(daemon_only("unconsumed"));
        assert!(!daemon_only("image"));
    }

    /// `backpressured_outputs` names exactly the outputs with a backpressure
    /// consumer, keyed by producer, whatever else consumes them.
    #[test]
    fn backpressured_outputs_are_keyed_by_producer() {
        let descriptor: Descriptor = serde_yaml::from_str(
            r#"
nodes:
  - id: source
    path: ./source
    outputs: [image, depth, unconsumed]
  - id: viewer
    path: ./viewer
    inputs:
      camera: source/image
  - id: recorder
    path: ./recorder
    inputs:
      camera:
        source: source/image
        queue_policy: backpressure
      depth:
        source: source/depth
        queue_policy: drop_oldest
  - id: other
    path: ./other
    outputs: [status]
"#,
        )
        .expect("parse descriptor");
        let nodes = descriptor
            .resolve_aliases_and_set_defaults()
            .expect("resolve descriptor");
        let outputs = backpressured_outputs(&nodes, |_| true);
        assert_eq!(
            outputs,
            BTreeMap::from([(
                NodeId::from("source".to_string()),
                BTreeSet::from([DataId::from("image".to_string())]),
            )]),
            "only `image` has a backpressure consumer; `depth` (drop_oldest), `unconsumed` \
             and the consumer-less `other` node must not appear"
        );
        assert!(
            backpressured_outputs(&nodes, |consumer| consumer.as_ref() != "recorder").is_empty(),
            "the consumer filter decides which inputs count"
        );
    }

    /// The live variant reads the routing table and the caller's policy
    /// predicate, for a node added to a running dataflow.
    #[test]
    fn added_node_backpressured_outputs_follow_the_live_receivers() {
        let source = NodeId::from("source".to_string());
        let image = DataId::from("image".to_string());
        let depth = DataId::from("depth".to_string());
        let recorder = NodeId::from("recorder".to_string());
        let viewer = NodeId::from("viewer".to_string());
        let camera = DataId::from("camera".to_string());
        let mappings = HashMap::from([
            (
                OutputId(source.clone(), image.clone()),
                BTreeSet::from([
                    (viewer.clone(), camera.clone()),
                    (recorder.clone(), camera.clone()),
                ]),
            ),
            (
                OutputId(source.clone(), depth.clone()),
                BTreeSet::from([(recorder.clone(), depth.clone())]),
            ),
        ]);
        let outputs = added_node_backpressured_outputs(
            &source,
            &BTreeSet::from([
                image.clone(),
                depth.clone(),
                DataId::from("unconsumed".to_string()),
            ]),
            &mappings,
            |receiver, input_id| *receiver == recorder && *input_id == camera,
        );
        assert_eq!(outputs, BTreeSet::from([image]));
    }

    #[test]
    fn backpressure_consumers_pin_the_output_for_every_placement() {
        for dynamic in [false, true] {
            for local_consumer in [false, true] {
                for policy in ["drop_oldest", "backpressure"] {
                    let path = if dynamic { "dynamic" } else { "./sink" };
                    let graph = format!(
                        r#"
nodes:
  - id: source
    path: ./source
    outputs: [image, unconsumed]
  - id: sink
    path: {path}
    inputs:
      camera:
        source: source/image
        queue_policy: {policy}
"#
                    );
                    let local = if local_consumer {
                        vec!["source", "sink"]
                    } else {
                        vec!["source"]
                    };
                    let routing = routing_for(&graph, &local);
                    assert_eq!(
                        output(&routing, "source", "image").daemon_only,
                        policy == "backpressure" || (dynamic && !local_consumer),
                        "dynamic={dynamic}, local={local_consumer}, policy={policy}"
                    );
                    assert!(!output(&routing, "source", "unconsumed").daemon_only);
                }
            }
        }
    }

    /// Fan-out with mixed policies: one backpressure consumer pins the output
    /// for everyone, whichever order the consumers are visited in, and the
    /// backpressure consumer itself is never registered as a startup acker
    /// (a pinned output runs no handshake).
    #[test]
    fn a_backpressure_consumer_pins_a_mixed_fan_out_and_is_no_acker() {
        for (first, second) in [("fast", "slow"), ("slow", "fast")] {
            let yaml = format!(
                r#"
nodes:
  - id: source
    path: ./source
    outputs: [image]
  - id: {first}
    path: ./{first}
    inputs:
      camera:
        source: source/image
        queue_policy: {}
  - id: {second}
    path: ./{second}
    inputs:
      camera:
        source: source/image
        queue_policy: {}
"#,
                if first == "slow" {
                    "backpressure"
                } else {
                    "drop_oldest"
                },
                if second == "slow" {
                    "backpressure"
                } else {
                    "drop_oldest"
                },
            );
            let routing = routing_for(&yaml, &["source", "fast", "slow"]);
            let out = output(&routing, "source", "image");
            assert!(out.daemon_only, "order {first},{second}");
            assert!(
                out.required_ackers
                    .iter()
                    .all(|acker| acker.node_id.as_ref() != "slow"),
                "the backpressure consumer is not an acker (order {first},{second})"
            );
        }
    }

    /// `dora node add`/`replace` compute routing from live mappings, which do
    /// not yet contain the entering node's own edges; its backpressure
    /// self-loops are pinned by a separate pass.
    #[test]
    fn a_readded_producer_pins_its_own_backpressure_self_loop() {
        let node = NodeId::from("loop".to_string());
        let mut routing = BTreeMap::from([
            (
                DataId::from("fed_back".to_string()),
                OutputRouting::default(),
            ),
            (DataId::from("plain".to_string()), OutputRouting::default()),
            (
                DataId::from("dropping".to_string()),
                OutputRouting::default(),
            ),
        ]);
        let inputs = BTreeMap::from([
            (
                DataId::from("again".to_string()),
                input_with_policy("loop", "fed_back", Some(QueuePolicy::Backpressure)),
            ),
            (
                DataId::from("lossy".to_string()),
                input_with_policy("loop", "dropping", Some(QueuePolicy::DropOldest)),
            ),
            (
                DataId::from("other".to_string()),
                input_with_policy("elsewhere", "plain", Some(QueuePolicy::Backpressure)),
            ),
        ]);
        pin_backpressure_self_loops(&node, &inputs, &mut routing);
        assert!(routing[&DataId::from("fed_back".to_string())].daemon_only);
        assert!(!routing[&DataId::from("dropping".to_string())].daemon_only);
        assert!(
            !routing[&DataId::from("plain".to_string())].daemon_only,
            "an input from another producer is that producer's business"
        );
    }

    fn input_with_policy(source: &str, output: &str, policy: Option<QueuePolicy>) -> Input {
        Input {
            mapping: InputMapping::User(dora_message::config::UserInputMapping {
                source: NodeId::from(source.to_string()),
                output: DataId::from(output.to_string()),
            }),
            queue_size: None,
            input_timeout: None,
            queue_policy: policy,
        }
    }

    fn acker(node: &str, input: &str) -> RequiredAcker {
        RequiredAcker {
            node_id: NodeId::from(node.to_string()),
            input_id: DataId::from(input.to_string()),
        }
    }

    fn output<'a>(
        routing: &'a BTreeMap<NodeId, BTreeMap<DataId, OutputRouting>>,
        node: &str,
        output: &str,
    ) -> &'a OutputRouting {
        routing
            .get(&NodeId::from(node.to_string()))
            .unwrap_or_else(|| panic!("no routing for node {node}"))
            .get(&DataId::from(output.to_string()))
            .unwrap_or_else(|| panic!("no routing for output {node}/{output}"))
    }

    const CHAIN: &str = r#"
nodes:
  - id: source
    path: ./source
    outputs:
      - image
      - unconsumed
  - id: static-sink
    path: ./sink
    inputs:
      camera: source/image
  - id: dynamic-sink
    path: dynamic
    inputs:
      camera: source/image
"#;

    #[test]
    fn local_static_consumer_is_a_required_acker() {
        let routing = routing_for(CHAIN, &["source", "static-sink", "dynamic-sink"]);
        let image = output(&routing, "source", "image");
        assert!(!image.daemon_only);
        assert_eq!(
            image.required_ackers,
            BTreeSet::from([acker("static-sink", "camera")])
        );
    }

    #[test]
    fn local_dynamic_consumer_is_neither_acker_nor_pin() {
        // Dynamic nodes join at arbitrary times and nothing may wait on them,
        // and a local dynamic consumer needs no daemon forwarding — so an
        // output consumed *only* by a local dynamic node is immediately
        // eligible for the direct zenoh path.
        let yaml = r#"
nodes:
  - id: source
    path: ./source
    outputs:
      - image
  - id: dynamic-sink
    path: dynamic
    inputs:
      camera: source/image
"#;
        let routing = routing_for(yaml, &["source", "dynamic-sink"]);
        let image = output(&routing, "source", "image");
        assert!(!image.daemon_only);
        assert!(image.required_ackers.is_empty());
    }

    #[test]
    fn zero_consumer_output_gets_default_routing() {
        // Present with no pin and no ackers: the producer may go direct-zenoh
        // immediately (late/debug subscribers can still attach).
        let routing = routing_for(CHAIN, &["source", "static-sink", "dynamic-sink"]);
        let unconsumed = output(&routing, "source", "unconsumed");
        assert_eq!(unconsumed, &OutputRouting::default());
    }

    #[test]
    fn a_remote_static_consumer_acks_instead_of_pinning() {
        // `static-sink` runs under another daemon and `source` is dialable from
        // there, so the edge has a direct route to prove — the whole point of
        // the cross-machine node mesh. Until it is proven the producer stays on
        // the daemon path, so this is a fast path won, never a message lost.
        let routing = routing_with_routable(CHAIN, &["source", "dynamic-sink"], &["source"]);
        let image = output(&routing, "source", "image");
        assert!(!image.daemon_only);
        assert_eq!(
            image.required_ackers,
            BTreeSet::from([acker("static-sink", "camera")])
        );
    }

    #[test]
    fn a_remote_static_consumer_pins_when_its_producer_is_undialable() {
        // No routable endpoint for `source` — a single-machine bind, or an
        // endpoint exchange that timed out. There is no route to prove, and
        // waiting for an ack that cannot arrive would burn a whole startup
        // window before landing on the daemon path anyway.
        let routing = routing_with_routable(CHAIN, &["source", "dynamic-sink"], &[]);
        let image = output(&routing, "source", "image");
        assert!(image.daemon_only);
        assert!(image.required_ackers.is_empty());
    }

    /// An `input_timeout` on a remote input is refreshed only when the
    /// consumer's *own* daemon sees the message, and a direct cross-machine
    /// send bypasses it. Taking the fast path would leave the deadline armed
    /// but unfired forever — the descriptor asked for liveness detection, so
    /// the daemon path wins.
    #[test]
    fn a_remote_consumer_watching_liveness_keeps_the_daemon_path() {
        let yaml = r#"
nodes:
  - id: source
    path: ./source
    outputs:
      - image
  - id: watchful-sink
    path: ./sink
    inputs:
      camera:
        source: source/image
        input_timeout: 5
"#;
        let routing = routing_with_routable(yaml, &["source"], &["source"]);
        let image = output(&routing, "source", "image");
        assert!(image.daemon_only);
        assert!(image.required_ackers.is_empty());

        // The same consumer on this machine is unaffected: its daemon is the
        // one delivering (or being notified of) every message either way.
        let routing = routing_with_routable(yaml, &["source", "watchful-sink"], &["source"]);
        let image = output(&routing, "source", "image");
        assert!(!image.daemon_only);
        assert_eq!(
            image.required_ackers,
            BTreeSet::from([acker("watchful-sink", "camera")])
        );
    }

    #[test]
    fn a_remote_dynamic_consumer_still_pins() {
        // A dynamic node on another daemon joins at an arbitrary time, so no
        // endpoint can be planned for it and only inter-daemon forwarding can
        // reach it — which only daemon-path sends feed (#2738).
        let routing = routing_with_routable(CHAIN, &["source", "static-sink"], &["source"]);
        let image = output(&routing, "source", "image");
        assert!(image.daemon_only);
        // The local acker is still recorded accurately alongside the pin.
        assert_eq!(
            image.required_ackers,
            BTreeSet::from([acker("static-sink", "camera")])
        );
    }

    #[test]
    fn remote_producers_are_absent_from_the_result() {
        let routing = routing_for(CHAIN, &["static-sink"]);
        assert!(!routing.contains_key(&NodeId::from("source".to_string())));
        // The consumer has no outputs; it still gets an (empty) entry.
        assert_eq!(
            routing
                .get(&NodeId::from("static-sink".to_string()))
                .map(BTreeMap::len),
            Some(0)
        );
    }

    #[test]
    fn self_loop_consumer_acks_itself() {
        let yaml = r#"
nodes:
  - id: looper
    path: ./looper
    outputs:
      - state
    inputs:
      previous: looper/state
"#;
        let routing = routing_for(yaml, &["looper"]);
        assert_eq!(
            output(&routing, "looper", "state").required_ackers,
            BTreeSet::from([acker("looper", "previous")])
        );
    }

    #[test]
    fn runtime_operator_inputs_are_operator_prefixed() {
        // A runtime (operator) consumer's acks arrive under the
        // `operator_id/input_id` key that `runtime_node_inputs` assigns, so the
        // required-acker identity must use the same prefixing.
        let yaml = r#"
nodes:
  - id: source
    path: ./source
    outputs:
      - image
  - id: runtime-consumer
    operators:
      - id: op
        shared-library: ./op
        inputs:
          camera: source/image
"#;
        let routing = routing_for(yaml, &["source", "runtime-consumer"]);
        assert_eq!(
            output(&routing, "source", "image").required_ackers,
            BTreeSet::from([acker("runtime-consumer", "op/camera")])
        );
    }

    #[test]
    fn added_node_without_receivers_is_pinned_to_the_daemon_path() {
        // A freshly added id has no receivers; future consumers can only be
        // wired via `dora node connect`, which delivers on the daemon path
        // only — going direct-zenoh would starve them.
        let node = NodeId::from("added".to_string());
        let routing = added_node_output_routing(
            &node,
            BTreeSet::from([DataId::from("out".to_string())]),
            &HashMap::new(),
            &BTreeSet::new(),
            &BTreeSet::new(),
            |_, _| false,
        );
        let out = routing.get(&DataId::from("out".to_string())).unwrap();
        assert!(out.daemon_only);
        assert!(out.required_ackers.is_empty());
    }

    #[test]
    fn readded_node_requires_acks_from_its_existing_static_receivers() {
        // remove + re-add: the old consumers' subscribers and ack publishers
        // are still alive, so the ordinary handshake proves the routes again.
        let node = NodeId::from("sender".to_string());
        let out_id = DataId::from("value".to_string());
        let mappings = HashMap::from([(
            OutputId(node.clone(), out_id.clone()),
            BTreeSet::from([
                (
                    NodeId::from("receiver".to_string()),
                    DataId::from("value".to_string()),
                ),
                (
                    NodeId::from("dyn-sink".to_string()),
                    DataId::from("value".to_string()),
                ),
            ]),
        )]);
        let dynamic_nodes = BTreeSet::from([NodeId::from("dyn-sink".to_string())]);
        let routing = added_node_output_routing(
            &node,
            BTreeSet::from([out_id.clone()]),
            &mappings,
            &BTreeSet::new(),
            &dynamic_nodes,
            |_, _| false,
        );
        let out = routing.get(&out_id).unwrap();
        assert!(!out.daemon_only);
        // The static receiver must ack; the dynamic one must not be required.
        assert_eq!(
            out.required_ackers,
            BTreeSet::from([RequiredAcker {
                node_id: NodeId::from("receiver".to_string()),
                input_id: DataId::from("value".to_string()),
            }])
        );
    }

    #[test]
    fn readded_producer_keeps_live_backpressure_consumers_on_daemon_route() {
        let node = NodeId::from("source".to_string());
        let out_id = DataId::from("image".to_string());
        let sink = NodeId::from("sink".to_string());
        let input = DataId::from("camera".to_string());
        let mappings = HashMap::from([(
            OutputId(node.clone(), out_id.clone()),
            BTreeSet::from([(sink.clone(), input.clone())]),
        )]);
        for dynamic in [false, true] {
            let dynamic_nodes = if dynamic {
                BTreeSet::from([sink.clone()])
            } else {
                BTreeSet::new()
            };
            let routing = added_node_output_routing(
                &node,
                BTreeSet::from([out_id.clone()]),
                &mappings,
                &BTreeSet::new(),
                &dynamic_nodes,
                |receiver, id| receiver == &sink && id == &input,
            );
            assert!(routing.get(&out_id).unwrap().daemon_only);
        }
    }

    #[test]
    fn readded_node_with_remote_receiver_is_pinned() {
        let node = NodeId::from("sender".to_string());
        let out_id = DataId::from("value".to_string());
        let output = OutputId(node.clone(), out_id.clone());
        let mappings = HashMap::from([(
            output.clone(),
            BTreeSet::from([(
                NodeId::from("local-receiver".to_string()),
                DataId::from("value".to_string()),
            )]),
        )]);
        let routing = added_node_output_routing(
            &node,
            BTreeSet::from([out_id.clone()]),
            &mappings,
            &BTreeSet::from([output]),
            &BTreeSet::new(),
            |_, _| false,
        );
        assert!(routing.get(&out_id).unwrap().daemon_only);
    }

    #[test]
    fn multiple_local_consumers_are_all_required() {
        let yaml = r#"
nodes:
  - id: source
    path: ./source
    outputs:
      - image
  - id: sink-a
    path: ./sink
    inputs:
      camera: source/image
  - id: sink-b
    path: ./sink
    inputs:
      cam: source/image
      cam2: source/image
"#;
        let routing = routing_for(yaml, &["source", "sink-a", "sink-b"]);
        assert_eq!(
            output(&routing, "source", "image").required_ackers,
            BTreeSet::from([
                acker("sink-a", "camera"),
                acker("sink-b", "cam"),
                acker("sink-b", "cam2"),
            ])
        );
    }
}
