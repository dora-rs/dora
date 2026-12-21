use dora_message::{daemon_to_node::DaemonReply, tcp_frame::TcpFrame};
use std::io::{self, IoSlice};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};

pub async fn socket_stream_send(
    connection: &mut (impl AsyncWrite + Unpin),
    message: &[u8],
) -> std::io::Result<()> {
    socket_stream_send_segments(connection, TcpFrame::raw(message)?.segments()).await
}

pub async fn send_daemon_reply(
    connection: &mut (impl AsyncWrite + Unpin),
    reply: &DaemonReply,
) -> std::io::Result<()> {
    socket_stream_send_segments(connection, TcpFrame::reply(reply)?.segments()).await
}

async fn socket_stream_send_segments<'a>(
    connection: &mut (impl AsyncWrite + Unpin),
    segments: impl Iterator<Item = &'a [u8]>,
) -> std::io::Result<()> {
    // Coalesced frames need only one ordinary write. Gather larger frames
    // so TCP_NODELAY doesn't send the header and timestamps on their own.
    if segments.size_hint().1 == Some(1) || !connection.is_write_vectored() {
        for part in segments {
            connection.write_all(part).await?;
        }
        return Ok(());
    }

    const MAX_SLICES: usize = 64;
    let mut segments = segments.filter(|part| !part.is_empty()).map(IoSlice::new);
    let mut batch =
        Vec::with_capacity(segments.size_hint().1.unwrap_or(MAX_SLICES).min(MAX_SLICES));
    loop {
        batch.clear();
        batch.extend(segments.by_ref().take(MAX_SLICES));
        if batch.is_empty() {
            return Ok(());
        }
        let mut pending = batch.as_mut_slice();
        while !pending.is_empty() {
            let n = connection.write_vectored(pending).await?;
            if n == 0 {
                return Err(io::ErrorKind::WriteZero.into());
            }
            IoSlice::advance_slices(&mut pending, n);
        }
    }
}

/// Receive a length-prefixed frame, with a configurable timeout for the header
/// read. Pass `Some(dora_message::TCP_READ_TIMEOUT)` for request/response
/// connections, or `None` for connections that may legitimately stay idle
/// between requests; the body read always uses
/// [`dora_message::TCP_READ_TIMEOUT`] because a mid-frame stall is a fault.
pub async fn socket_stream_receive_with_header_timeout(
    connection: &mut (impl AsyncRead + Unpin),
    header_timeout: Option<std::time::Duration>,
) -> std::io::Result<Vec<u8>> {
    let reply_len = {
        let mut raw = [0; 8];
        let read_header = connection.read_exact(&mut raw);
        match header_timeout {
            Some(timeout) => {
                tokio::time::timeout(timeout, read_header)
                    .await
                    .map_err(|_| {
                        std::io::Error::new(
                            std::io::ErrorKind::TimedOut,
                            "TCP read header timed out",
                        )
                    })??;
            }
            None => {
                read_header.await?;
            }
        }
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
    tokio::time::timeout(
        dora_message::TCP_READ_TIMEOUT,
        connection.read_exact(&mut reply),
    )
    .await
    .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "TCP read body timed out"))??;
    Ok(reply)
}

/// Delay before the next `accept()` after one failed with `kind`, given the
/// delay used after the previous failure (`None` if the last attempt was
/// fine or transient).
///
/// A persistent error (e.g. `EMFILE` — too many open files) leaves the
/// listener readable, so retrying at once would busy-spin the accept loop at
/// 100% CPU and flood the logs (dora-rs/dora#2027). Per-connection errors (a
/// peer that reset before `accept` completed) are transient and retried
/// immediately, matching the standard accept-loop idiom — only resource
/// exhaustion warrants the pause, which doubles from 10ms up to 1s.
pub fn next_accept_backoff(
    previous: Option<std::time::Duration>,
    kind: std::io::ErrorKind,
) -> Option<std::time::Duration> {
    use std::{io::ErrorKind, time::Duration};
    const ACCEPT_BACKOFF_MAX: Duration = Duration::from_secs(1);
    match kind {
        ErrorKind::ConnectionAborted | ErrorKind::ConnectionReset | ErrorKind::Interrupted => None,
        _ => Some(
            previous
                .map_or(Duration::from_millis(10), |d| d * 2)
                .min(ACCEPT_BACKOFF_MAX),
        ),
    }
}

/// Logs a failed `accept()` and returns the delay to wait before the next
/// one (see [`next_accept_backoff`]).
pub fn accept_failed(
    previous: Option<std::time::Duration>,
    err: &std::io::Error,
) -> Option<std::time::Duration> {
    let delay = next_accept_backoff(previous, err.kind());
    match delay {
        // Transient: the offending connection is already gone, so the next
        // `accept` makes progress. Retry without a penalty.
        None => tracing::warn!("failed to accept new connection: {err}"),
        Some(delay) => {
            tracing::warn!("failed to accept new connection: {err} (retrying in {delay:?})")
        }
    }
    delay
}

#[cfg(test)]
mod tests {
    use super::{
        next_accept_backoff, socket_stream_receive_with_header_timeout, socket_stream_send,
    };
    use std::{
        io::{self, ErrorKind, IoSlice},
        pin::Pin,
        task::{Context, Poll},
        time::Duration,
    };
    use tokio::io::{AsyncWrite, AsyncWriteExt, duplex};

    #[derive(Default)]
    struct TestWriter {
        vectored: bool,
        limit: usize,
        batches: Vec<usize>,
        wire: Vec<u8>,
    }

    impl AsyncWrite for TestWriter {
        fn is_write_vectored(&self) -> bool {
            self.vectored
        }

        fn poll_write_vectored(
            mut self: Pin<&mut Self>,
            _: &mut Context<'_>,
            bufs: &[IoSlice<'_>],
        ) -> Poll<io::Result<usize>> {
            assert!(self.vectored);
            self.batches.push(bufs.len());
            let mut written = 0;
            for buf in bufs {
                let n = buf.len().min(self.limit - written);
                self.wire.extend_from_slice(&buf[..n]);
                written += n;
                if written == self.limit {
                    break;
                }
            }
            Poll::Ready(Ok(written))
        }

        fn poll_write(
            mut self: Pin<&mut Self>,
            _: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<io::Result<usize>> {
            let n = buf.len().min(self.limit);
            self.wire.extend_from_slice(&buf[..n]);
            Poll::Ready(Ok(n))
        }

        fn poll_flush(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    const PARTS: [&[u8]; 3] = [b"ab", b"cdefg", b"hij"];

    #[tokio::test]
    async fn partial_vectored_writes_resume_across_boundaries() {
        let mut writer = TestWriter {
            vectored: true,
            limit: 4,
            ..Default::default()
        };
        super::socket_stream_send_segments(&mut writer, PARTS.into_iter())
            .await
            .unwrap();
        assert_eq!(writer.wire, b"abcdefghij");
        assert_eq!(writer.batches, [3, 2, 1]);
    }

    #[tokio::test]
    async fn vectored_write_zero_is_an_error() {
        let mut writer = TestWriter {
            vectored: true,
            ..Default::default()
        };
        let err = super::socket_stream_send_segments(&mut writer, PARTS.into_iter())
            .await
            .unwrap_err();
        assert_eq!(err.kind(), ErrorKind::WriteZero);
        assert_eq!(writer.batches, [3]);
    }

    #[tokio::test]
    async fn non_vectored_writer_handles_short_writes() {
        let mut writer = TestWriter {
            limit: 2,
            ..Default::default()
        };
        super::socket_stream_send_segments(&mut writer, PARTS.into_iter())
            .await
            .unwrap();
        assert_eq!(writer.wire, b"abcdefghij");
        assert!(writer.batches.is_empty());
    }

    #[tokio::test]
    async fn vectored_writes_are_batched() {
        let mut writer = TestWriter {
            vectored: true,
            limit: usize::MAX,
            ..Default::default()
        };
        let bytes: Vec<u8> = (0..131).collect();
        super::socket_stream_send_segments(&mut writer, bytes.chunks(1))
            .await
            .unwrap();
        assert_eq!(writer.wire, bytes);
        assert_eq!(writer.batches, [64, 64, 3]);
    }

    /// Receive a frame using the default header timeout, mirroring the
    /// production request/response call sites.
    async fn socket_stream_receive(
        connection: &mut (impl tokio::io::AsyncRead + Unpin),
    ) -> std::io::Result<Vec<u8>> {
        socket_stream_receive_with_header_timeout(connection, Some(dora_message::TCP_READ_TIMEOUT))
            .await
    }

    // Length-prefixed framing guards on the daemon side of the daemon<->node TCP
    // transport (dora-rs/dora#2027 verified test gap): DoS-sized frames must be
    // rejected before allocation, a stalled peer must time out, and well-formed
    // frames must round-trip.

    #[tokio::test]
    async fn oversize_reply_writes_nothing() {
        let reply = dora_message::daemon_to_node::DaemonReply::ExtensionReply {
            payload: vec![0; dora_message::MAX_MESSAGE_BYTES],
        };
        let mut wire = Vec::new();
        let err = super::send_daemon_reply(&mut wire, &reply)
            .await
            .unwrap_err();
        assert!(err.to_string().contains("exceeds maximum"));
        assert!(wire.is_empty());
    }

    #[tokio::test]
    async fn framing_roundtrip() {
        let (mut a, mut b) = duplex(64 * 1024);
        let payload = b"hello dora framing".to_vec();
        socket_stream_send(&mut a, &payload).await.expect("send");
        let got = socket_stream_receive(&mut b).await.expect("receive");
        assert_eq!(got, payload);
    }

    #[tokio::test]
    async fn large_payload_above_coalesce_threshold_roundtrips() {
        // Borrowing the body separately must preserve the wire format.
        let (mut a, mut b) = duplex(1024 * 1024);
        let payload: Vec<u8> = (0..(dora_message::tcp_frame::COALESCE_THRESHOLD + 4096))
            .map(|i| i as u8)
            .collect();
        let writer = tokio::spawn(async move {
            socket_stream_send(&mut a, &payload).await.expect("send");
            payload
        });
        let got = socket_stream_receive(&mut b).await.expect("receive");
        let sent = writer.await.expect("writer task");
        assert_eq!(got, sent);
    }

    #[tokio::test]
    async fn empty_payload_roundtrips() {
        let (mut a, mut b) = duplex(64);
        socket_stream_send(&mut a, &[]).await.expect("send empty");
        let got = socket_stream_receive(&mut b).await.expect("receive empty");
        assert!(got.is_empty());
    }

    #[tokio::test]
    async fn send_rejects_oversized_message() {
        let (mut a, _b) = duplex(64);
        let oversized = vec![0u8; dora_message::MAX_MESSAGE_BYTES + 1];
        let err = socket_stream_send(&mut a, &oversized)
            .await
            .expect_err("must reject oversized outgoing message");
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
        assert!(err.to_string().contains("exceeds maximum"), "{err}");
    }

    #[tokio::test]
    async fn receive_rejects_oversized_length_prefix() {
        // Hostile peer announces a body larger than MAX_MESSAGE_BYTES. The guard
        // must reject from the 8-byte header alone, before allocating the body.
        let (mut a, mut b) = duplex(64);
        let claimed = dora_message::MAX_MESSAGE_BYTES as u64 + 1;
        a.write_all(&claimed.to_le_bytes())
            .await
            .expect("write hdr");
        let err = socket_stream_receive(&mut b)
            .await
            .expect_err("must reject oversized frame");
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
        assert!(err.to_string().contains("exceeds maximum"), "{err}");
    }

    #[tokio::test(start_paused = true)]
    async fn no_header_timeout_stays_pending_while_idle() {
        // Without a header timeout, an idle peer is not a fault (dora-rs/dora#2089):
        // the receive future must stay pending well past TCP_READ_TIMEOUT and still
        // deliver a frame that arrives after the long idle period.
        let (mut writer, mut reader) = duplex(64);
        let receive = socket_stream_receive_with_header_timeout(&mut reader, None);
        tokio::pin!(receive);
        let idle = tokio::time::timeout(dora_message::TCP_READ_TIMEOUT * 4, receive.as_mut()).await;
        assert!(
            idle.is_err(),
            "receive must stay pending while the peer is idle"
        );
        let payload = b"after long idle".to_vec();
        socket_stream_send(&mut writer, &payload)
            .await
            .expect("send");
        let got = receive.await.expect("receive after idle");
        assert_eq!(got, payload);
    }

    #[tokio::test(start_paused = true)]
    async fn no_header_timeout_still_times_out_on_stalled_body() {
        // A peer that sends a header but stalls mid-frame is a genuine fault:
        // the body read keeps TCP_READ_TIMEOUT even without a header timeout.
        let (mut writer, mut reader) = duplex(64);
        writer
            .write_all(&16u64.to_le_bytes())
            .await
            .expect("write header");
        let err = socket_stream_receive_with_header_timeout(&mut reader, None)
            .await
            .expect_err("must time out on a stalled body");
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
        assert!(err.to_string().contains("body"), "{err}");
    }

    #[tokio::test(start_paused = true)]
    async fn receive_times_out_on_stalled_peer() {
        // Writer stays open but sends nothing: the header read must time out
        // (not hang). Paused time auto-advances past TCP_READ_TIMEOUT, so the
        // test is instant.
        let (_writer, mut reader) = duplex(64);
        let err = socket_stream_receive(&mut reader)
            .await
            .expect_err("must time out on a stalled peer");
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
    }

    #[test]
    fn accept_backoff_retries_transient_errors_at_once() {
        for kind in [
            ErrorKind::ConnectionAborted,
            ErrorKind::ConnectionReset,
            ErrorKind::Interrupted,
        ] {
            assert_eq!(next_accept_backoff(None, kind), None);
            // A transient error also clears an earlier backoff.
            assert_eq!(
                next_accept_backoff(Some(Duration::from_millis(80)), kind),
                None
            );
        }
    }

    #[test]
    fn accept_backoff_doubles_up_to_one_second() {
        // Any non-transient kind; EMFILE has no stable `ErrorKind` of its own.
        let kind = ErrorKind::Other;
        let mut delay = None;
        let mut seen = Vec::new();
        for _ in 0..10 {
            delay = next_accept_backoff(delay, kind);
            seen.push(delay.unwrap().as_millis());
        }
        assert_eq!(seen, [10, 20, 40, 80, 160, 320, 640, 1000, 1000, 1000]);
    }
}
