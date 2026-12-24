use dora_message::{
    daemon_to_node::DaemonReply,
    dynamic_node::DynamicNodeConfigReplyV2 as DynamicNodeConfigReply,
    node_to_daemon::{DaemonRequest, Timestamped},
    tcp_frame::TcpFrame,
};
use eyre::Context;
use std::{
    io::{Read, Write},
    net::TcpStream,
};

/// The configuration reply is JSON and may carry additive bootstrap fields
/// that the ordinary (binary-compatible) `DaemonReply` deliberately omits.
pub(super) fn request_dynamic_node_config(
    connection: &mut TcpStream,
    request: &Timestamped<DaemonRequest>,
) -> eyre::Result<DynamicNodeConfigReply> {
    send_message(connection, request)?;
    receive_reply(connection, |raw| Ok(serde_json::from_slice(raw)?))
}

pub fn request(
    connection: &mut TcpStream,
    request: &Timestamped<DaemonRequest>,
) -> eyre::Result<DaemonReply> {
    send_message(connection, request)?;
    if request.inner.expects_tcp_binary_reply() {
        receive_reply(connection, |raw| dora_message::decode(raw))
    } else if request.inner.expects_tcp_json_reply() {
        receive_reply(connection, |raw| Ok(serde_json::from_slice(raw)?))
    } else {
        Ok(DaemonReply::Empty)
    }
}

fn send_message(
    connection: &mut impl DaemonWrite,
    message: &Timestamped<DaemonRequest>,
) -> eyre::Result<()> {
    let frame = TcpFrame::request(message).wrap_err("failed to serialize DaemonRequest")?;
    send_frame(connection, &frame).wrap_err("failed to send DaemonRequest")
}

fn receive_reply<T>(
    connection: &mut TcpStream,
    decode: impl FnOnce(&[u8]) -> eyre::Result<T>,
) -> eyre::Result<T> {
    let raw =
        match tcp_receive(connection) {
            Ok(raw) => raw,
            Err(err) => match err.kind() {
                std::io::ErrorKind::UnexpectedEof | std::io::ErrorKind::ConnectionAborted => {
                    eyre::bail!("server disconnected unexpectedly");
                }
                other => return Err(err).with_context(|| {
                    format!(
                        "unexpected I/O error (kind {other:?}) while trying to receive DaemonReply"
                    )
                }),
            },
        };
    decode(&raw).wrap_err("failed to deserialize DaemonReply")
}

/// A daemon connection that can also try a write without blocking.
trait DaemonWrite: Write {
    /// Writes as much of `buf` as the connection takes without blocking and
    /// returns how much that was. `Ok(0)` for a non-empty `buf` means none of
    /// it fit.
    fn write_now(&mut self, buf: &[u8]) -> std::io::Result<usize>;
}

impl DaemonWrite for TcpStream {
    fn write_now(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        // Switch the socket to non-blocking for this one write. A per-call
        // `MSG_DONTWAIT` would save the two mode changes, but macOS ignores it
        // on `send` and blocks anyway. Each channel owns its stream, so no
        // other thread sees the mode change. The cost is in the
        // `blocking_hook` module docs.
        self.set_nonblocking(true)?;
        let result = loop {
            match self.write(buf) {
                Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => break Ok(0),
                other => break other,
            }
        };
        if let Err(err) = self.set_nonblocking(false) {
            // Part of a frame may be on the wire already. Close the connection
            // rather than let a later request follow it out of step.
            let _ = self.shutdown(std::net::Shutdown::Both);
            return Err(err);
        }
        result
    }
}

impl DaemonWrite for Vec<u8> {
    fn write_now(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.write(buf)
    }
}

/// Writes all of `buf`. With a [`crate::blocking_hook`] installed, it first
/// writes what fits without blocking, and only the rest that has to wait for
/// the daemon goes through the hook. Without one, it is a plain `write_all`.
fn write_all(connection: &mut impl DaemonWrite, buf: &[u8]) -> std::io::Result<()> {
    if !crate::blocking_hook::installed() {
        return connection.write_all(buf);
    }
    let mut written = 0;
    while written < buf.len() {
        match connection.write_now(&buf[written..])? {
            0 => break,
            n => written += n,
        }
    }
    if written == buf.len() {
        return Ok(());
    }
    let mut result = Ok(());
    // SAFETY: the closure only writes to the daemon connection.
    unsafe {
        crate::blocking_hook::run_blocking(|| result = connection.write_all(&buf[written..]))
    };
    result
}

fn send_frame(connection: &mut impl DaemonWrite, frame: &TcpFrame<'_>) -> std::io::Result<()> {
    for part in frame.segments() {
        write_all(connection, part)?;
    }
    connection.flush()
}

fn tcp_receive(connection: &mut (impl Read + Unpin)) -> std::io::Result<Vec<u8>> {
    let reply_len = {
        let mut raw = [0; 8];
        connection.read_exact(&mut raw)?;
        usize::try_from(u64::from_le_bytes(raw)).map_err(|_| {
            std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "message length overflows usize",
            )
        })?
    };
    if reply_len > dora_message::MAX_MESSAGE_BYTES {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!(
                "message size {reply_len} exceeds maximum {}",
                dora_message::MAX_MESSAGE_BYTES
            ),
        ));
    }
    let mut reply = vec![0; reply_len];
    connection.read_exact(&mut reply)?;
    Ok(reply)
}

#[cfg(test)]
mod tests {
    use super::tcp_receive;
    use std::io::Cursor;

    fn tcp_send(connection: &mut impl super::DaemonWrite, body: &[u8]) -> std::io::Result<()> {
        super::send_frame(connection, &super::TcpFrame::raw(body)?)
    }

    // Length-prefixed framing guards on the node side of the daemon<->node TCP
    // transport (dora-rs/dora#2027 verified test gap). A malformed/hostile frame
    // must error, not over-allocate or hang.

    /// dora-rs/dora#4378: once the daemon stops reading, a write must hand
    /// its blocking rest to the installed hook instead of blocking inside
    /// the caller, and the frames must still arrive whole and in order.
    mod blocking_hook {
        use super::{tcp_receive, tcp_send};
        use std::{
            net::{TcpListener, TcpStream},
            sync::atomic::{AtomicBool, AtomicUsize, Ordering},
            time::{Duration, Instant},
        };

        static HOOK_CALLS: AtomicUsize = AtomicUsize::new(0);
        static START_READING: AtomicBool = AtomicBool::new(false);

        /// Lets the reader drain the socket, then runs the blocking write.
        fn hook(blocking: &mut dyn FnMut()) {
            HOOK_CALLS.fetch_add(1, Ordering::SeqCst);
            START_READING.store(true, Ordering::SeqCst);
            blocking();
        }

        fn frame(seq: u32) -> Vec<u8> {
            let mut payload = seq.to_le_bytes().to_vec();
            payload.resize(1024, (seq % 251) as u8);
            payload
        }

        #[test]
        fn a_write_that_would_block_goes_through_the_hook() {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let mut client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
            let (mut server, _) = listener.accept().unwrap();

            // The daemon side: reads nothing until the hook runs (or, if the
            // hook is never called, after 10 s, so the test fails instead of
            // hanging), then reads every frame until the node side closes.
            let reader = std::thread::spawn(move || {
                let deadline = Instant::now() + Duration::from_secs(10);
                while !START_READING.load(Ordering::SeqCst) && Instant::now() < deadline {
                    std::thread::sleep(Duration::from_millis(5));
                }
                let mut frames = Vec::new();
                while let Ok(frame) = tcp_receive(&mut server) {
                    frames.push(frame);
                }
                frames
            });

            // SAFETY: `hook` is a safe function.
            let hook = unsafe { crate::blocking_hook::Hook::new(hook) };
            let sent = crate::blocking_hook::with_hook(hook, || {
                // A write that fits does not call the hook.
                tcp_send(&mut client, &frame(0)).unwrap();
                assert_eq!(HOOK_CALLS.load(Ordering::SeqCst), 0);
                // Fill the socket buffers until a write has to wait.
                let mut seq = 1;
                while HOOK_CALLS.load(Ordering::SeqCst) == 0 && seq < 1_000_000 {
                    tcp_send(&mut client, &frame(seq)).unwrap();
                    seq += 1;
                }
                seq
            });
            drop(client);

            assert_eq!(
                HOOK_CALLS.load(Ordering::SeqCst),
                1,
                "the write that blocked did not go through the hook"
            );
            let frames = reader.join().unwrap();
            assert_eq!(frames.len(), sent as usize);
            for (seq, got) in frames.iter().enumerate() {
                assert!(*got == frame(seq as u32), "frame {seq} arrived corrupted");
            }
        }
    }

    #[test]
    fn oversize_request_writes_nothing() {
        let request = super::Timestamped {
            inner: super::DaemonRequest::ExtensionRequest {
                namespace: "test".into(),
                payload: vec![0; dora_message::MAX_MESSAGE_BYTES],
            },
            timestamp: dora_message::uhlc::HLC::default().new_timestamp(),
        };
        let mut wire = Vec::new();
        let err = super::send_message(&mut wire, &request).unwrap_err();
        assert!(format!("{err:#}").contains("exceeds maximum"));
        assert!(wire.is_empty());
    }

    #[test]
    fn partial_payload_write_resumes_in_hook_and_preserves_timestamp() {
        use crate::blocking_hook::{Hook, with_hook};
        use dora_message::{aligned_vec::AVec, common::DataMessage, metadata::Metadata};
        use std::{
            cell::Cell,
            io::{self, Write},
        };

        thread_local! { static IN_HOOK: Cell<bool> = const { Cell::new(false) }; }
        struct Partial {
            wire: Vec<u8>,
            payload: *const u8,
            remaining: usize,
            blocked: bool,
        }
        impl Write for Partial {
            fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
                assert!(IN_HOOK.get());
                assert_eq!(bytes.len(), self.remaining);
                self.remaining = 0;
                self.blocked = true;
                self.wire.write(bytes)
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        impl super::DaemonWrite for Partial {
            fn write_now(&mut self, bytes: &[u8]) -> io::Result<usize> {
                if self.remaining != 0 {
                    return Ok(0);
                }
                if bytes.as_ptr() == self.payload {
                    self.remaining = bytes.len() - 13;
                    return self.wire.write(&bytes[..13]);
                }
                self.wire.write(bytes)
            }
        }

        let timestamp = dora_message::uhlc::HLC::default().new_timestamp();
        let bytes = AVec::from_slice(128, &[0x23; 32768]);
        let mut writer = Partial {
            wire: vec![],
            payload: bytes.as_ptr(),
            remaining: 0,
            blocked: false,
        };
        let request = super::Timestamped {
            inner: super::DaemonRequest::SendMessage {
                output_id: "frame".to_string().into(),
                metadata: Metadata::new(timestamp),
                data: Some(DataMessage::Vec(bytes)),
            },
            timestamp,
        };
        // SAFETY: this hook only sets a test flag around the supplied write.
        let hook = unsafe {
            Hook::new(|write| {
                IN_HOOK.set(true);
                write();
                IN_HOOK.set(false);
            })
        };
        with_hook(hook, || super::send_message(&mut writer, &request)).unwrap();
        assert!(writer.blocked);
        assert_eq!(writer.remaining, 0);
        assert_eq!(
            tcp_receive(&mut Cursor::new(writer.wire)).unwrap(),
            dora_message::encode(&request).unwrap()
        );
    }

    #[test]
    fn framing_roundtrip() {
        let payload = b"hello dora framing".to_vec();
        let mut wire = Vec::new();
        tcp_send(&mut wire, &payload).expect("send");
        // 8-byte little-endian length prefix + payload.
        assert_eq!(wire.len(), 8 + payload.len());
        let got = tcp_receive(&mut Cursor::new(wire)).expect("receive");
        assert_eq!(got, payload);
    }

    #[test]
    fn empty_payload_roundtrips() {
        let mut wire = Vec::new();
        tcp_send(&mut wire, &[]).expect("send empty");
        let got = tcp_receive(&mut Cursor::new(wire)).expect("receive empty");
        assert!(got.is_empty());
    }

    #[test]
    fn large_payload_roundtrips_uncoalesced() {
        // A borrowed body still follows the 8-byte length prefix on the wire.
        let payload = vec![0xCD_u8; dora_message::tcp_frame::COALESCE_THRESHOLD + 1];
        let mut wire = Vec::new();
        tcp_send(&mut wire, &payload).expect("send large");
        assert_eq!(wire.len(), 8 + payload.len());
        let got = tcp_receive(&mut Cursor::new(wire)).expect("receive large");
        assert_eq!(got, payload);
    }

    #[test]
    fn receive_rejects_oversized_length_prefix() {
        // A hostile peer announces a body larger than MAX_MESSAGE_BYTES. The
        // guard must reject *before* allocating the body buffer; we therefore
        // supply only the 8-byte header (no body).
        let claimed = dora_message::MAX_MESSAGE_BYTES as u64 + 1;
        let header = claimed.to_le_bytes().to_vec();
        let err = tcp_receive(&mut Cursor::new(header)).expect_err("must reject oversized frame");
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
        assert!(
            err.to_string().contains("exceeds maximum"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn receive_rejects_truncated_header() {
        // Fewer than 8 length bytes -> EOF, not a hang or panic.
        let err = tcp_receive(&mut Cursor::new(vec![1, 2, 3])).expect_err("truncated header");
        assert_eq!(err.kind(), std::io::ErrorKind::UnexpectedEof);
    }

    #[test]
    fn receive_rejects_truncated_body() {
        // Header claims 16 bytes but only 4 follow.
        let mut wire = 16u64.to_le_bytes().to_vec();
        wire.extend_from_slice(&[0xAB; 4]);
        let err = tcp_receive(&mut Cursor::new(wire)).expect_err("truncated body");
        assert_eq!(err.kind(), std::io::ErrorKind::UnexpectedEof);
    }
}
