use std::{
    io::ErrorKind,
    sync::{Arc, atomic::AtomicU64},
};

use super::{BackpressureConfig, Connection, Listener};
use crate::{
    Event,
    socket_stream_utils::{
        accept_failed, socket_stream_receive_with_header_timeout, socket_stream_send,
    },
};
use dora_core::uhlc::HLC;
use dora_message::{
    common::Timestamped, daemon_to_node::DaemonReply, node_to_daemon::DaemonRequest,
};
use eyre::Context;
use tokio::{
    net::{TcpListener, TcpStream},
    sync::mpsc,
};

#[tracing::instrument(
    skip(listener, daemon_tx, clock, last_activity, backpressure),
    level = "trace"
)]
#[allow(clippy::too_many_arguments)]
pub async fn listener_loop(
    listener: TcpListener,
    generation: Arc<AtomicU64>,
    daemon_tx: mpsc::Sender<Timestamped<Event>>,
    clock: Arc<HLC>,
    last_activity: Arc<AtomicU64>,
    backpressure: Arc<BackpressureConfig>,
    mut shutdown: tokio::sync::watch::Receiver<bool>,
    mut node_shutdown: tokio::sync::watch::Receiver<bool>,
) {
    let mut backoff = None;
    loop {
        // Sleep off the backoff inside the accept branch, so a shutdown is
        // still noticed while a resource-exhaustion error is being waited out.
        let accept = async {
            if let Some(delay) = backoff {
                tokio::time::sleep(delay).await;
            }
            listener.accept().await
        };
        tokio::select! {
            result = accept => {
                match result {
                    Err(err) => backoff = accept_failed(backoff, &err),
                    Ok((connection, _)) => {
                        backoff = None;
                        tokio::spawn(handle_connection_loop(
                            connection,
                            generation.clone(),
                            daemon_tx.clone(),
                            clock.clone(),
                            last_activity.clone(),
                            backpressure.clone(),
                        ));
                    }
                }
            }
            _ = shutdown.changed() => {
                tracing::trace!("TCP listener shutting down");
                break;
            }
            // Per-node lifetime (dora-rs/dora#2988 review, finding 3): the
            // senders live in the node's RunningNode entry and its restart
            // loop, so removing the node (replace/remove/teardown) closes
            // this listener instead of leaking it until the whole dataflow
            // finishes. `changed()` errors when the last sender drops —
            // either way, stop accepting. Existing connections are
            // unaffected (their tasks run independently and are
            // generation-gated).
            result = node_shutdown.changed() => {
                let _ = result;
                tracing::trace!("TCP listener shutting down (node retired)");
                break;
            }
        }
    }
}

#[tracing::instrument(
    skip(connection, daemon_tx, clock, last_activity, backpressure),
    level = "trace"
)]
async fn handle_connection_loop(
    connection: TcpStream,
    generation: Arc<AtomicU64>,
    daemon_tx: mpsc::Sender<Timestamped<Event>>,
    clock: Arc<HLC>,
    last_activity: Arc<AtomicU64>,
    backpressure: Arc<BackpressureConfig>,
) {
    if let Err(err) = connection.set_nodelay(true) {
        tracing::warn!("failed to set nodelay for connection: {err}");
    }

    Listener::run(
        TcpConnection(connection),
        generation,
        daemon_tx,
        clock,
        last_activity,
        backpressure,
    )
    .await
}

struct TcpConnection(TcpStream);

impl Connection for TcpConnection {
    async fn receive_message(&mut self) -> eyre::Result<Option<Timestamped<DaemonRequest>>> {
        loop {
            // No header timeout: a node connection may legitimately stay idle
            // between requests, so only mid-frame (body) stalls are faults.
            let raw = match socket_stream_receive_with_header_timeout(&mut self.0, None).await {
                Ok(raw) => raw,
                Err(err) => {
                    // Any error leaves the stream at an unknown offset inside a
                    // frame (e.g. an oversized length header, or a body stalled
                    // past `TCP_READ_TIMEOUT`), so the next "header" would be old
                    // body bytes. Treat it as a disconnect: the node sees EOF
                    // instead of waiting forever on a reply.
                    if !matches!(
                        err.kind(),
                        ErrorKind::UnexpectedEof
                            | ErrorKind::ConnectionAborted
                            | ErrorKind::ConnectionReset
                    ) {
                        tracing::warn!(
                            "closing node connection after I/O error while receiving \
                             DaemonRequest: {err}"
                        );
                    }
                    return Ok(None);
                }
            };
            match dora_message::decode(&raw) {
                Ok(message) => return Ok(Some(message)),
                Err(err) => {
                    // The whole frame was consumed, so the stream is still
                    // aligned. A node built against the same `dora-message`
                    // never sends an undecodable frame: this is a newer node,
                    // sending either a `DaemonRequest` variant this daemon
                    // predates or a known variant whose payload uses a newer
                    // type (e.g. a new metadata `Parameter` kind).
                    if !DaemonRequest::frame_expects_reply(&raw) {
                        // `SendMessage` / `OutputSent`: the node reads no reply,
                        // so answering would shift every later request/reply
                        // pair on this connection by one. Drop the frame.
                        tracing::warn!(
                            "dropping an output message this daemon cannot decode \
                             (is the node newer than this daemon?): {err}"
                        );
                        continue;
                    }
                    // Every other request expects a reply (the rule on
                    // `DaemonRequest`), and the node blocks on it with no
                    // timeout, so answer with an error and keep serving the
                    // connection. Skipping the frame would hang the node.
                    tracing::warn!(
                        "failed to deserialize DaemonRequest (is the node newer than \
                         this daemon?): {err}"
                    );
                    let reply = DaemonReply::Result(Err(format!(
                        "unsupported request: this daemon (dora {}) cannot decode it; \
                         the node is likely newer than the daemon",
                        dora_message::current_crate_version()
                    )));
                    if let Err(err) = self.send_reply(reply).await {
                        tracing::warn!("closing node connection: {err:?}");
                        return Ok(None);
                    }
                }
            }
        }
    }

    async fn send_reply(&mut self, message: DaemonReply) -> eyre::Result<()> {
        if matches!(message, DaemonReply::Empty) {
            // don't send empty replies
            return Ok(());
        }
        let serialized = dora_message::encode_presized(&message, message.encode_size_hint())
            .wrap_err("failed to serialize DaemonReply")?;
        socket_stream_send(&mut self.0, &serialized)
            .await
            .wrap_err("failed to send DaemonReply")?;
        Ok(())
    }

    async fn wait_closed(&self) {
        let mut buf = [0u8; 1];
        match self.0.peek(&mut buf).await {
            Ok(0) | Err(_) => {}
            // Unexpected pipelined bytes while awaiting a reply: do not busy-spin
            // or drop them; let the active wait finish normally.
            Ok(_) => std::future::pending().await,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::io::AsyncWriteExt;

    async fn connected_pair() -> (TcpConnection, TcpStream) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (client, server) = tokio::join!(TcpStream::connect(addr), listener.accept());
        (TcpConnection(server.unwrap().0), client.unwrap())
    }

    #[tokio::test]
    async fn oversized_header_closes_the_connection() {
        let (mut conn, mut client) = connected_pair().await;
        let len = dora_message::MAX_MESSAGE_BYTES as u64 + 1;
        client.write_all(&len.to_le_bytes()).await.unwrap();
        // Bytes that would otherwise be misread as the next frame header.
        client.write_all(&[0xAB; 32]).await.unwrap();

        let received = conn.receive_message().await;
        assert!(
            matches!(received, Ok(None)),
            "a frame the listener cannot consume must end the connection, got {received:?}"
        );
    }

    #[tokio::test]
    async fn undecodable_frame_gets_an_error_reply_and_keeps_the_connection() {
        use tokio::io::AsyncReadExt;

        let (mut conn, mut client) = connected_pair().await;
        // Typically a request variant from a newer node.
        let body = [0xFF; 16];
        client
            .write_all(&(body.len() as u64).to_le_bytes())
            .await
            .unwrap();
        client.write_all(&body).await.unwrap();
        // A valid request right behind it, which must still be served.
        let valid = dora_message::encode(&Timestamped {
            inner: DaemonRequest::Subscribe,
            timestamp: HLC::default().new_timestamp(),
        })
        .unwrap();
        client
            .write_all(&(valid.len() as u64).to_le_bytes())
            .await
            .unwrap();
        client.write_all(&valid).await.unwrap();

        let received = conn.receive_message().await.unwrap();
        assert!(
            matches!(
                received.as_ref().map(|m| &m.inner),
                Some(DaemonRequest::Subscribe)
            ),
            "the connection must stay usable after an undecodable request, got {received:?}"
        );

        // The node, blocked on its reply, gets an error instead of a hang.
        let mut len = [0; 8];
        client.read_exact(&mut len).await.unwrap();
        let mut reply = vec![0; u64::from_le_bytes(len) as usize];
        client.read_exact(&mut reply).await.unwrap();
        let reply: DaemonReply = dora_message::decode(&reply).unwrap();
        assert!(
            matches!(&reply, DaemonReply::Result(Err(msg)) if msg.contains("unsupported request")),
            "expected an error reply, got {reply:?}"
        );
    }

    #[tokio::test]
    async fn undecodable_send_message_gets_no_reply() {
        use tokio::io::AsyncReadExt;

        let (mut conn, mut client) = connected_pair().await;
        // A valid `SendMessage` tag followed by a payload this daemon cannot
        // decode, as from a newer node using a new metadata parameter kind.
        let mut body = dora_message::encode(&Timestamped {
            inner: DaemonRequest::SendMessage {
                output_id: "out".to_string().into(),
                metadata: dora_message::metadata::Metadata::new(HLC::default().new_timestamp()),
                data: None,
            },
            timestamp: HLC::default().new_timestamp(),
        })
        .unwrap();
        // Keep the tag, the output id's length (3) and its first byte, then
        // corrupt the rest: invalid UTF-8 in the id fails the decode.
        body.truncate(3);
        body.extend_from_slice(&[0xFF; 8]);
        let valid = dora_message::encode(&Timestamped {
            inner: DaemonRequest::Subscribe,
            timestamp: HLC::default().new_timestamp(),
        })
        .unwrap();
        for frame in [&body, &valid] {
            client
                .write_all(&(frame.len() as u64).to_le_bytes())
                .await
                .unwrap();
            client.write_all(frame).await.unwrap();
        }

        let received = conn.receive_message().await.unwrap();
        assert!(
            matches!(
                received.as_ref().map(|m| &m.inner),
                Some(DaemonRequest::Subscribe)
            ),
            "the connection must stay usable after an undecodable output, got {received:?}"
        );
        // The node reads no reply for `SendMessage`, so none may be written:
        // it would be taken as the reply to the node's next request.
        let mut byte = [0; 1];
        let read = tokio::time::timeout(
            std::time::Duration::from_millis(200),
            client.read(&mut byte),
        )
        .await;
        assert!(
            read.is_err(),
            "the daemon must not reply to an undecodable SendMessage, got {read:?}"
        );
    }

    #[tokio::test]
    async fn disconnect_while_waiting_in_next_event_closes_subscribed_channel() {
        use dora_message::{DataflowId, node_to_daemon::NodeRegisterRequest};
        use tokio::io::AsyncReadExt;

        let (conn, mut client) = connected_pair().await;
        let clock = Arc::new(HLC::default());
        let (daemon_tx, mut daemon_rx) = mpsc::channel(8);
        let generation = Arc::new(AtomicU64::new(1));
        let last_activity = Arc::new(AtomicU64::new(0));
        let backpressure = Arc::new(BackpressureConfig {
            outputs: Default::default(),
            ft_stats: Default::default(),
        });

        let listener_task = tokio::spawn(Listener::run(
            conn,
            generation,
            daemon_tx,
            clock.clone(),
            last_activity,
            backpressure,
        ));

        async fn send_req(client: &mut TcpStream, clock: &HLC, req: DaemonRequest) {
            let body = dora_message::encode(&Timestamped {
                inner: req,
                timestamp: clock.new_timestamp(),
            })
            .unwrap();
            client
                .write_all(&(body.len() as u64).to_le_bytes())
                .await
                .unwrap();
            client.write_all(&body).await.unwrap();
        }
        async fn read_reply(client: &mut TcpStream) -> DaemonReply {
            let mut len = [0u8; 8];
            client.read_exact(&mut len).await.unwrap();
            let mut buf = vec![0u8; u64::from_le_bytes(len) as usize];
            client.read_exact(&mut buf).await.unwrap();
            dora_message::decode::<DaemonReply>(&buf).unwrap()
        }

        let df = DataflowId::new_v4();
        let node: dora_core::config::NodeId = "inputless_dyn".to_string().into();

        // 1. Register.
        send_req(
            &mut client,
            &clock,
            DaemonRequest::Register(NodeRegisterRequest::new(df, node.clone())),
        )
        .await;
        assert!(matches!(
            read_reply(&mut client).await,
            DaemonReply::Result(Ok(()))
        ));

        // 2. Subscribe -> capture the daemon-side `event_sender`.
        send_req(&mut client, &clock, DaemonRequest::Subscribe).await;
        let subscribe_event = daemon_rx.recv().await.expect("daemon receives Subscribe");
        let event_sender = match subscribe_event.inner {
            Event::Node {
                event:
                    crate::DaemonNodeEvent::Subscribe {
                        event_sender,
                        param_replay,
                        reply_sender,
                        ..
                    },
                ..
            } => {
                let _ = param_replay.send(Default::default());
                let _ = reply_sender.send(DaemonReply::Result(Ok(())));
                event_sender
            }
            other => panic!("expected Subscribe event, got {other:?}"),
        };
        assert!(matches!(
            read_reply(&mut client).await,
            DaemonReply::Result(Ok(()))
        ));
        assert!(!event_sender.is_closed());

        // 3. Park the listener inside `NextEvent` with zero incoming events,
        //    then abruptly drop the client TCP stream (simulating SIGKILL).
        send_req(&mut client, &clock, DaemonRequest::NextEvent).await;
        tokio::time::sleep(std::time::Duration::from_millis(25)).await;
        assert!(!event_sender.is_closed());
        drop(client);

        // 4. Listener must detect EOF promptly and close `event_sender`.
        tokio::time::timeout(std::time::Duration::from_secs(2), listener_task)
            .await
            .expect("listener must exit promptly on peer EOF while parked in NextEvent")
            .unwrap();
        assert!(
            event_sender.is_closed(),
            "subscribe channel must close as soon as the peer disconnects"
        );
    }

    #[tokio::test]
    async fn control_channel_eof_after_report_health_emits_control_connection_closed() {
        use dora_message::{
            DataflowId,
            node_to_daemon::{NodeHealth, NodeRegisterRequest},
        };
        use tokio::io::AsyncReadExt;

        let (conn, mut client) = connected_pair().await;
        let clock = Arc::new(HLC::default());
        let (daemon_tx, mut daemon_rx) = mpsc::channel(8);
        let generation = Arc::new(AtomicU64::new(1));
        let last_activity = Arc::new(AtomicU64::new(0));
        let backpressure = Arc::new(BackpressureConfig {
            outputs: Default::default(),
            ft_stats: Default::default(),
        });

        let listener_task = tokio::spawn(Listener::run(
            conn,
            generation,
            daemon_tx,
            clock.clone(),
            last_activity,
            backpressure,
        ));

        async fn send_req(client: &mut TcpStream, clock: &HLC, req: DaemonRequest) {
            let body = dora_message::encode(&Timestamped {
                inner: req,
                timestamp: clock.new_timestamp(),
            })
            .unwrap();
            client
                .write_all(&(body.len() as u64).to_le_bytes())
                .await
                .unwrap();
            client.write_all(&body).await.unwrap();
        }
        async fn read_reply(client: &mut TcpStream) -> DaemonReply {
            let mut len = [0u8; 8];
            client.read_exact(&mut len).await.unwrap();
            let mut buf = vec![0u8; u64::from_le_bytes(len) as usize];
            client.read_exact(&mut buf).await.unwrap();
            dora_message::decode::<DaemonReply>(&buf).unwrap()
        }

        let df = DataflowId::new_v4();
        let node: dora_core::config::NodeId = "output_only_dyn".to_string().into();

        // 1. Register + ReportHealth (without Subscribe/OutputsDone).
        send_req(
            &mut client,
            &clock,
            DaemonRequest::Register(NodeRegisterRequest::new(df, node.clone())),
        )
        .await;
        assert!(matches!(
            read_reply(&mut client).await,
            DaemonReply::Result(Ok(()))
        ));

        send_req(
            &mut client,
            &clock,
            DaemonRequest::ReportHealth(NodeHealth::degraded("link down")),
        )
        .await;
        let health_ev = daemon_rx
            .recv()
            .await
            .expect("daemon receives ReportHealth");
        let reported_id = match health_ev.inner {
            Event::Node {
                event:
                    crate::DaemonNodeEvent::ReportHealth {
                        reporter_id,
                        reply_sender,
                        ..
                    },
                ..
            } => {
                let _ = reply_sender.send(DaemonReply::Result(Ok(())));
                reporter_id
            }
            other => panic!("expected ReportHealth, got {other:?}"),
        };
        assert!(matches!(
            read_reply(&mut client).await,
            DaemonReply::Result(Ok(()))
        ));

        // 2. Abruptly drop TCP stream (SIGKILL) -> listener must emit ControlConnectionClosed
        //    carrying the matching `reporter_id`.
        drop(client);
        tokio::time::timeout(std::time::Duration::from_secs(2), listener_task)
            .await
            .expect("listener must exit on EOF")
            .unwrap();
        let closed_ev = tokio::time::timeout(std::time::Duration::from_secs(2), daemon_rx.recv())
            .await
            .expect("must receive ControlConnectionClosed")
            .expect("channel open");
        assert!(
            matches!(
                closed_ev.inner,
                Event::Node {
                    event: crate::DaemonNodeEvent::ControlConnectionClosed { reporter_id },
                    ..
                } if reporter_id == reported_id
            ),
            "expected ControlConnectionClosed({reported_id}), got {:?}",
            closed_ev.inner
        );
    }
}
