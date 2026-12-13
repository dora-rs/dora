//! Linux `/dev/rpmsg*` OpenAMP character device transport.

use crate::transport::RecvError;
use std::io::ErrorKind;

/// Classifies an I/O error from `/dev/rpmsg*` into [`RecvError`].
///
/// Maps `WouldBlock` (`EAGAIN` / `EWOULDBLOCK`) to [`RecvError::Empty`], endpoint
/// teardown / remote-core reboot errors (`ENODEV`, `EPIPE`, `ECONNRESET`, `ESHUTDOWN`,
/// `ENXIO`) to [`RecvError::PeerOffline`], transient interruptions/timeouts to
/// [`RecvError::Transient`], and unrecoverable failures to [`RecvError::Fatal`].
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
    if matches!(
        err.kind(),
        ErrorKind::BrokenPipe | ErrorKind::ConnectionReset
    ) {
        return RecvError::PeerOffline;
    }
    #[cfg(unix)]
    if matches!(
        err.raw_os_error(),
        Some(code)
            if code == libc::ENODEV
                || code == libc::ENXIO
                || code == libc::EPIPE
                || code == libc::ECONNRESET
                || code == libc::ESHUTDOWN
    ) {
        return RecvError::PeerOffline;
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
    use std::path::{Path, PathBuf};

    /// Non-blocking Linux `/dev/rpmsg*` character-device transport.
    ///
    /// When the remote core reboots and tears down its OpenAMP endpoint (signalled
    /// via EOF or `ENODEV`/`EPIPE`/`ECONNRESET`/`ESHUTDOWN`), the transport closes
    /// the stale file descriptor, transitions to `PeerOffline`, and re-opens the
    /// endpoint device on subsequent polls—bumping `rtos_boot_epoch` so
    /// [`crate::RtosBridge`] automatically re-syncs `PORT_WATCHDOG_CFG`.
    pub struct RpmsgTransport {
        file: Option<File>,
        device_path: PathBuf,
        device_name: String,
        max_frame_bytes: usize,
        peer_online: bool,
        rtos_boot_epoch: u32,
    }

    impl RpmsgTransport {
        fn open_nonblock(path: &Path) -> std::io::Result<File> {
            OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NONBLOCK)
                .open(path)
        }

        /// Opens a `/dev/rpmsg*` character device with `O_RDWR | O_NONBLOCK`.
        pub fn open(device: impl AsRef<Path>, max_payload: usize) -> Result<Self, BridgeError> {
            if max_payload == 0 || max_payload > usize::from(u16::MAX) {
                return Err(BridgeError::Config(format!(
                    "rpmsg max_payload ({max_payload}) must be in 1..={}",
                    u16::MAX
                )));
            }
            let path = device.as_ref();
            let file = Self::open_nonblock(path)?;

            Ok(Self {
                file: Some(file),
                device_path: path.to_path_buf(),
                device_name: path.display().to_string(),
                max_frame_bytes: max_payload + FRAME_HEADER_LEN + CRC_LEN,
                peer_online: true,
                rtos_boot_epoch: 1,
            })
        }

        fn mark_endpoint_closed(&mut self) {
            self.file = None;
            self.peer_online = false;
        }

        fn try_reconnect(&mut self) -> bool {
            if self.file.is_some() {
                return self.peer_online;
            }
            match Self::open_nonblock(&self.device_path) {
                Ok(file) => {
                    self.file = Some(file);
                    self.peer_online = true;
                    self.rtos_boot_epoch = if self.rtos_boot_epoch == u32::MAX {
                        1
                    } else {
                        self.rtos_boot_epoch + 1
                    };
                    tracing::info!(
                        device = %self.device_name,
                        epoch = self.rtos_boot_epoch,
                        "reconnected to rpmsg endpoint after remote restart"
                    );
                    true
                }
                Err(_) => {
                    self.peer_online = false;
                    false
                }
            }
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
            if self.file.is_none() && !self.try_reconnect() {
                return Err(RecvError::PeerOffline);
            }
            let Some(file) = self.file.as_mut() else {
                return Err(RecvError::PeerOffline);
            };
            match file.write(frame) {
                Ok(n) if n == frame.len() => Ok(()),
                Ok(n) => Err(RecvError::Transient(format!(
                    "short rpmsg write: {n} of {} bytes",
                    frame.len()
                ))),
                Err(err) => match classify_io_error(&err) {
                    RecvError::Empty => Err(RecvError::Transient(
                        "rpmsg write would block (TX buffers full)".to_string(),
                    )),
                    RecvError::PeerOffline => {
                        self.mark_endpoint_closed();
                        Err(RecvError::PeerOffline)
                    }
                    RecvError::Fatal(msg) => {
                        self.mark_endpoint_closed();
                        Err(RecvError::Fatal(msg))
                    }
                    other => Err(other),
                },
            }
        }

        fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
            if self.file.is_none() && !self.try_reconnect() {
                return Err(RecvError::PeerOffline);
            }
            let Some(file) = self.file.as_mut() else {
                return Err(RecvError::PeerOffline);
            };
            match file.read(out) {
                Ok(0) => {
                    self.mark_endpoint_closed();
                    Err(RecvError::PeerOffline)
                }
                Ok(n) => Ok(n),
                Err(err) => match classify_io_error(&err) {
                    RecvError::PeerOffline => {
                        self.mark_endpoint_closed();
                        Err(RecvError::PeerOffline)
                    }
                    RecvError::Fatal(msg) => {
                        self.mark_endpoint_closed();
                        Err(RecvError::Fatal(msg))
                    }
                    other => Err(other),
                },
            }
        }

        fn poll_peer_meta(&mut self) -> PeerMeta {
            if self.file.is_none() {
                let _ = self.try_reconnect();
            }
            PeerMeta {
                peer_online: self.peer_online,
                rtos_boot_epoch: self.rtos_boot_epoch,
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
    fn classify_io_error_maps_would_block_peer_offline_transient_and_fatal() {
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
        assert_eq!(
            classify_io_error(&Error::from(ErrorKind::BrokenPipe)),
            RecvError::PeerOffline
        );
        assert_eq!(
            classify_io_error(&Error::from(ErrorKind::ConnectionReset)),
            RecvError::PeerOffline
        );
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
            assert_eq!(
                classify_io_error(&Error::from_raw_os_error(libc::ENODEV)),
                RecvError::PeerOffline
            );
            assert_eq!(
                classify_io_error(&Error::from_raw_os_error(libc::ESHUTDOWN)),
                RecvError::PeerOffline
            );
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn rpmsg_transport_bumps_boot_epoch_across_endpoint_reopen() {
        use crate::transport::RtosTransport;
        use tempfile::TempDir;

        let dir = TempDir::new().expect("tempdir");
        let dev_path = dir.path().join("rpmsg_mock0");
        std::fs::write(&dev_path, b"").expect("create mock endpoint");

        let mut tp = RpmsgTransport::open(&dev_path, 256).expect("open mock rpmsg");
        let m1 = tp.poll_peer_meta();
        assert!(m1.peer_online);
        assert_eq!(m1.rtos_boot_epoch, 1);

        // Reading EOF from an empty file simulates endpoint close when the remote core reboots.
        let mut buf = [0u8; 64];
        assert_eq!(tp.try_recv_raw(&mut buf), Err(RecvError::PeerOffline));

        // Remove the endpoint path while remote core is rebooting -> stays offline.
        std::fs::remove_file(&dev_path).expect("remove mock endpoint");
        let m_down = tp.poll_peer_meta();
        assert!(!m_down.peer_online);
        assert_eq!(m_down.rtos_boot_epoch, 1);

        // Remote core finishes rebooting and recreates the endpoint -> reconnects with epoch 2.
        std::fs::write(&dev_path, b"hello").expect("recreate mock endpoint");
        let m2 = tp.poll_peer_meta();
        assert!(m2.peer_online);
        assert_eq!(m2.rtos_boot_epoch, 2);
        let n = tp.try_recv_raw(&mut buf).expect("read after reconnect");
        assert_eq!(&buf[..n], b"hello");
    }
}
