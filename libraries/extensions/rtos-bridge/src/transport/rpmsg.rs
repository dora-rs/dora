//! Linux `/dev/rpmsg*` OpenAMP character device transport.

use crate::transport::RecvError;
use std::io::ErrorKind;

/// Classifies an I/O error from `/dev/rpmsg*` into [`RecvError`].
///
/// Maps `WouldBlock` (`EAGAIN` / `EWOULDBLOCK`) to [`RecvError::Empty`], transient
/// interruptions/timeouts to [`RecvError::Transient`], and unrecoverable failures
/// to [`RecvError::Fatal`].
pub fn classify_io_error(err: &std::io::Error) -> RecvError {
    if err.kind() == ErrorKind::WouldBlock {
        return RecvError::Empty;
    }
    #[cfg(unix)]
    if matches!(
        err.raw_os_error(),
        Some(code) if code == libc::EAGAIN || code == libc::EWOULDBLOCK
    ) {
        return RecvError::Empty;
    }
    if matches!(err.kind(), ErrorKind::Interrupted | ErrorKind::TimedOut) {
        return RecvError::Transient(err.to_string());
    }
    RecvError::Fatal(err.to_string())
}

#[cfg(target_os = "linux")]
mod linux_impl {
    use super::classify_io_error;
    use crate::error::BridgeError;
    use crate::transport::{PeerMeta, RecvError, RtosTransport};
    use dora_node_rtos::wire::{CRC_LEN, FRAME_HEADER_LEN};
    use std::fs::{File, OpenOptions};
    use std::io::{Read, Write};
    use std::os::unix::fs::OpenOptionsExt;
    use std::path::Path;

    /// Non-blocking Linux `/dev/rpmsg*` character-device transport.
    pub struct RpmsgTransport {
        file: File,
        device_name: String,
        max_frame_bytes: usize,
        peer_online: bool,
    }

    impl RpmsgTransport {
        /// Opens a `/dev/rpmsg*` character device with `O_RDWR | O_NONBLOCK`.
        pub fn open(device: impl AsRef<Path>, max_payload: usize) -> Result<Self, BridgeError> {
            if max_payload == 0 || max_payload > usize::from(u16::MAX) {
                return Err(BridgeError::Config(format!(
                    "rpmsg max_payload ({max_payload}) must be in 1..={}",
                    u16::MAX
                )));
            }
            let path = device.as_ref();
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NONBLOCK)
                .open(path)?;

            Ok(Self {
                file,
                device_name: path.display().to_string(),
                max_frame_bytes: max_payload + FRAME_HEADER_LEN + CRC_LEN,
                peer_online: true,
            })
        }
    }

    impl RtosTransport for RpmsgTransport {
        fn send_raw(&mut self, frame: &[u8]) -> Result<(), RecvError> {
            if frame.len() > self.max_frame_bytes {
                return Err(RecvError::Transient(format!(
                    "frame length {} exceeds rpmsg max_frame_bytes {}",
                    frame.len(),
                    self.max_frame_bytes
                )));
            }
            match self.file.write(frame) {
                Ok(n) if n == frame.len() => Ok(()),
                Ok(n) => Err(RecvError::Transient(format!(
                    "short rpmsg write: {n} of {} bytes",
                    frame.len()
                ))),
                Err(err) => match classify_io_error(&err) {
                    RecvError::Empty => Err(RecvError::Transient(
                        "rpmsg write would block (TX buffers full)".to_string(),
                    )),
                    RecvError::Fatal(msg) => {
                        self.peer_online = false;
                        Err(RecvError::Fatal(msg))
                    }
                    other => Err(other),
                },
            }
        }

        fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
            match self.file.read(out) {
                Ok(0) => {
                    self.peer_online = false;
                    Err(RecvError::Fatal(
                        "rpmsg device returned EOF (endpoint closed)".to_string(),
                    ))
                }
                Ok(n) => Ok(n),
                Err(err) => match classify_io_error(&err) {
                    RecvError::Fatal(msg) => {
                        self.peer_online = false;
                        Err(RecvError::Fatal(msg))
                    }
                    other => Err(other),
                },
            }
        }

        fn poll_peer_meta(&mut self) -> PeerMeta {
            PeerMeta {
                peer_online: self.peer_online,
                rtos_boot_epoch: 1,
                banner: self.device_name.clone(),
                tick_jitter_max_ns: 0,
                rtos_ticks: 0,
            }
        }

        fn max_frame_bytes(&self) -> usize {
            self.max_frame_bytes
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux_impl::RpmsgTransport;

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Error, ErrorKind};

    #[test]
    fn classify_io_error_maps_would_block_transient_and_fatal() {
        assert_eq!(
            classify_io_error(&Error::from(ErrorKind::WouldBlock)),
            RecvError::Empty
        );
        assert!(matches!(
            classify_io_error(&Error::from(ErrorKind::Interrupted)),
            RecvError::Transient(_)
        ));
        assert!(matches!(
            classify_io_error(&Error::from(ErrorKind::TimedOut)),
            RecvError::Transient(_)
        ));
        assert!(matches!(
            classify_io_error(&Error::from(ErrorKind::BrokenPipe)),
            RecvError::Fatal(_)
        ));
        assert!(matches!(
            classify_io_error(&Error::from(ErrorKind::NotFound)),
            RecvError::Fatal(_)
        ));

        #[cfg(unix)]
        {
            assert_eq!(
                classify_io_error(&Error::from_raw_os_error(libc::EAGAIN)),
                RecvError::Empty
            );
            assert_eq!(
                classify_io_error(&Error::from_raw_os_error(libc::EWOULDBLOCK)),
                RecvError::Empty
            );
            assert!(matches!(
                classify_io_error(&Error::from_raw_os_error(libc::EINTR)),
                RecvError::Transient(_)
            ));
            assert!(matches!(
                classify_io_error(&Error::from_raw_os_error(libc::ENODEV)),
                RecvError::Fatal(_)
            ));
        }
    }
}
