//! `mmap` shared-memory dual-SPSC ring transport (`shm_ring`).

use crate::error::BridgeError;
use crate::transport::{PeerMeta, RecvError, RtosTransport};
use std::path::Path;

#[cfg(unix)]
mod unix_impl {
    use super::*;
    use dora_node_rtos::ring::{ByteLogRing, SpscControlBlock, SpscSlotRing, shm_copy_from};
    use dora_node_rtos::shm::{DoraRtosShmHeader, SHM_HEADER_LEN, SHM_MAGIC, validate_shm_header};
    use dora_node_rtos::wire::{CRC_LEN, FRAME_HEADER_LEN};
    use std::collections::HashSet;
    use std::fs::{File, OpenOptions};
    use std::os::fd::AsRawFd;
    use std::sync::atomic::{AtomicU32, Ordering};
    use std::sync::{LazyLock, Mutex};

    static OPEN_SHM_INODES: LazyLock<Mutex<HashSet<(u64, u64)>>> =
        LazyLock::new(|| Mutex::new(HashSet::new()));

    struct InodeGuard(Option<(u64, u64)>);

    impl InodeGuard {
        fn acquire(dev_ino: (u64, u64)) -> Result<Self, BridgeError> {
            let mut open = OPEN_SHM_INODES
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if !open.insert(dev_ino) {
                return Err(BridgeError::Transport(RecvError::Fatal(
                    "SHM region is already locked by another transport".to_string(),
                )));
            }
            Ok(Self(Some(dev_ino)))
        }

        fn disarm(&mut self) -> (u64, u64) {
            self.0.take().unwrap_or((0, 0))
        }
    }

    impl Drop for InodeGuard {
        fn drop(&mut self) {
            if let Some(dev_ino) = self.0.take() {
                let mut open = OPEN_SHM_INODES
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                open.remove(&dev_ino);
            }
        }
    }

    #[allow(clippy::unnecessary_cast)]
    fn fstat_dev_ino(file: &File) -> Result<(u64, u64), BridgeError> {
        let mut stat = std::mem::MaybeUninit::<libc::stat>::uninit();
        // SAFETY: `file.as_raw_fd()` is an open descriptor and `stat.as_mut_ptr()` is valid.
        if unsafe { libc::fstat(file.as_raw_fd(), stat.as_mut_ptr()) } != 0 {
            return Err(BridgeError::Io(std::io::Error::last_os_error()));
        }
        // SAFETY: `libc::fstat` returned 0, so `stat` is fully initialized.
        let stat = unsafe { stat.assume_init() };
        Ok((stat.st_dev as u64, stat.st_ino as u64))
    }

    fn acquire_exclusive_flock(file: &File) -> Result<(), BridgeError> {
        loop {
            // SAFETY: `file.as_raw_fd()` is an open descriptor and `LOCK_EX | LOCK_NB` is valid.
            let rc = unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) };
            if rc == 0 {
                return Ok(());
            }
            let err = std::io::Error::last_os_error();
            if err.kind() == std::io::ErrorKind::Interrupted {
                continue;
            }
            if matches!(
                err.raw_os_error(),
                Some(code) if code == libc::EWOULDBLOCK || code == libc::EAGAIN
            ) {
                return Err(BridgeError::Transport(RecvError::Fatal(
                    "SHM region is already locked by another transport".to_string(),
                )));
            }
            if matches!(
                err.raw_os_error(),
                Some(code)
                    if code == libc::EOPNOTSUPP
                        || code == libc::ENOTSUP
                        || code == libc::ENOTTY
                        || code == libc::EINVAL
            ) {
                tracing::debug!(
                    "flock(LOCK_EX | LOCK_NB) unsupported on SHM device ({err}); relying on process-local inode guard"
                );
                return Ok(());
            }
            return Err(BridgeError::Io(err));
        }
    }

    struct MmapRegion {
        map_ptr: *mut u8,
        map_len: usize,
        view_offset: usize,
        view_len: usize,
        dev_ino: (u64, u64),
        // Kept open for the entire lifetime of the mapping; dropped in `Drop::drop`
        // right after `munmap` and before releasing `OPEN_SHM_INODES`.
        file: Option<File>,
    }

    // SAFETY: `MmapRegion` owns a unique `mmap` mapping handle and only mutates
    // SHM bytes through lock-free SPSC ring primitives.
    unsafe impl Send for MmapRegion {}

    impl MmapRegion {
        fn map(path: &Path, map_size: usize, map_offset: usize) -> Result<Self, BridgeError> {
            if map_size < SHM_HEADER_LEN {
                return Err(BridgeError::Config(format!(
                    "shm_ring map_size ({map_size}) must be at least SHM_HEADER_LEN ({SHM_HEADER_LEN})"
                )));
            }
            if !map_offset.is_multiple_of(8) {
                return Err(BridgeError::Config(format!(
                    "shm_ring map_offset ({map_offset}) must be 8-byte aligned"
                )));
            }
            let end_offset = map_offset.checked_add(map_size).ok_or_else(|| {
                BridgeError::Config("shm_ring map_offset + map_size overflows usize".to_string())
            })?;

            let file = OpenOptions::new().read(true).write(true).open(path)?;
            let raw_dev_ino = fstat_dev_ino(&file)?;
            let mut inode_guard = InodeGuard::acquire(raw_dev_ino)?;
            acquire_exclusive_flock(&file)?;

            let meta = file.metadata()?;
            if meta.file_type().is_file() && meta.len() < end_offset as u64 {
                return Err(BridgeError::Transport(RecvError::Fatal(format!(
                    "SHM backing file '{}' is {} bytes, smaller than required {} bytes (map_offset {map_offset} + map_size {map_size})",
                    path.display(),
                    meta.len(),
                    end_offset
                ))));
            }

            // SAFETY: `_SC_PAGESIZE` is a standard read-only POSIX sysconf query.
            let raw_page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
            if raw_page <= 0 {
                return Err(BridgeError::Transport(RecvError::Fatal(
                    "OS reported invalid page size from sysconf(_SC_PAGESIZE)".to_string(),
                )));
            }
            let page_size = raw_page as usize;
            let view_offset = map_offset % page_size;
            let aligned_offset = map_offset - view_offset;
            let map_len = map_size.checked_add(view_offset).ok_or_else(|| {
                BridgeError::Config(
                    "shm_ring map_size + page alignment delta overflows".to_string(),
                )
            })?;
            let off_t = libc::off_t::try_from(aligned_offset).map_err(|_| {
                BridgeError::Config("shm_ring aligned offset overflows off_t".to_string())
            })?;

            // SAFETY: `fd` is a valid open descriptor, `map_len > 0`, and `off_t` is page-aligned.
            let raw_ptr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    map_len,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    file.as_raw_fd(),
                    off_t,
                )
            };
            if raw_ptr == libc::MAP_FAILED {
                return Err(BridgeError::Io(std::io::Error::last_os_error()));
            }

            let dev_ino = inode_guard.disarm();
            Ok(Self {
                map_ptr: raw_ptr.cast::<u8>(),
                map_len,
                view_offset,
                view_len: map_size,
                dev_ino,
                file: Some(file),
            })
        }

        fn view_ptr(&self) -> *mut u8 {
            // SAFETY: `view_offset < map_len` and `view_offset + view_len == map_len`.
            unsafe { self.map_ptr.add(self.view_offset) }
        }

        fn view_len(&self) -> usize {
            self.view_len
        }
    }

    impl Drop for MmapRegion {
        fn drop(&mut self) {
            // SAFETY: `map_ptr` and `map_len` came from a successful `libc::mmap` call.
            unsafe {
                libc::munmap(self.map_ptr.cast::<libc::c_void>(), self.map_len);
            }
            // Drop `File` after `munmap` (releasing the OS advisory `flock`) and before
            // releasing the process-local inode guard so a concurrent `open` cannot race.
            drop(self.file.take());
            let mut open = OPEN_SHM_INODES
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            open.remove(&self.dev_ino);
        }
    }

    struct AttachedRings {
        epoch: u32,
        tx_ring: SpscSlotRing,
        rx_ring: SpscSlotRing,
        log_ring: ByteLogRing,
        banner: String,
    }

    enum LinkPhase {
        WaitingForPeer,
        Attached(AttachedRings),
        PeerRebooting { last_epoch: u32 },
    }

    /// `mmap`-backed dual-SPSC ring + byte-log-ring transport.
    pub struct ShmRingTransport {
        // Drop `phase` before `mmap` so ring pointers never outlive the mapping.
        phase: LinkPhase,
        mmap: MmapRegion,
    }

    impl ShmRingTransport {
        /// Maps an SHM device or backing file at `map_offset` for `map_size` bytes.
        pub fn open(
            device: impl AsRef<Path>,
            map_size: usize,
            map_offset: usize,
        ) -> Result<Self, BridgeError> {
            let mmap = MmapRegion::map(device.as_ref(), map_size, map_offset)?;
            let mut transport = Self {
                phase: LinkPhase::WaitingForPeer,
                mmap,
            };

            if read_magic(transport.mmap.view_ptr()) == SHM_MAGIC {
                transport.refresh_state()?;
            }

            Ok(transport)
        }

        fn refresh_state(&mut self) -> Result<(), RecvError> {
            let view_ptr = self.mmap.view_ptr();
            let Some(hdr) = read_header_snapshot(view_ptr) else {
                self.phase = match &self.phase {
                    LinkPhase::WaitingForPeer => LinkPhase::WaitingForPeer,
                    LinkPhase::Attached(rings) => LinkPhase::PeerRebooting {
                        last_epoch: rings.epoch,
                    },
                    LinkPhase::PeerRebooting { last_epoch } => LinkPhase::PeerRebooting {
                        last_epoch: *last_epoch,
                    },
                };
                return Ok(());
            };

            if let LinkPhase::Attached(rings) = &self.phase
                && rings.epoch == hdr.rtos_boot_epoch
            {
                return Ok(());
            }

            if !(view_ptr as usize).is_multiple_of(core::mem::align_of::<DoraRtosShmHeader>()) {
                return Err(RecvError::Fatal(
                    "SHM view base is not 8-byte aligned for DoraRtosShmHeader".to_string(),
                ));
            }

            if let Err(err) = validate_shm_header(&hdr, self.mmap.view_len()) {
                self.phase = match &self.phase {
                    LinkPhase::WaitingForPeer => LinkPhase::WaitingForPeer,
                    LinkPhase::Attached(rings) => LinkPhase::PeerRebooting {
                        last_epoch: rings.epoch,
                    },
                    LinkPhase::PeerRebooting { last_epoch } => LinkPhase::PeerRebooting {
                        last_epoch: *last_epoch,
                    },
                };
                return Err(RecvError::Fatal(format!("invalid SHM header: {err}")));
            }

            let ctrl_len = core::mem::size_of::<SpscControlBlock>();
            // SAFETY: `validate_shm_header` verified 64B-aligned offsets, non-overlap,
            // and bounds within `hdr.region_size <= mmap.view_len()`, and `view_ptr` is 8B aligned.
            let tx_ring = unsafe {
                SpscSlotRing::from_raw(
                    view_ptr
                        .add(hdr.tx_ring_offset as usize)
                        .cast::<SpscControlBlock>(),
                    view_ptr.add(hdr.tx_ring_offset as usize + ctrl_len),
                    hdr.tx_slot_count,
                    hdr.tx_slot_stride,
                )
            }
            .map_err(|err| RecvError::Fatal(format!("invalid SHM tx_ring: {err}")))?;

            // SAFETY: Same validated SHM bounds as `tx_ring`.
            let rx_ring = unsafe {
                SpscSlotRing::from_raw(
                    view_ptr
                        .add(hdr.rx_ring_offset as usize)
                        .cast::<SpscControlBlock>(),
                    view_ptr.add(hdr.rx_ring_offset as usize + ctrl_len),
                    hdr.rx_slot_count,
                    hdr.rx_slot_stride,
                )
            }
            .map_err(|err| RecvError::Fatal(format!("invalid SHM rx_ring: {err}")))?;

            // SAFETY: Same validated SHM bounds as `tx_ring`.
            let log_ring = unsafe {
                ByteLogRing::from_raw(
                    view_ptr
                        .add(hdr.log_ring_offset as usize)
                        .cast::<SpscControlBlock>(),
                    view_ptr.add(hdr.log_ring_offset as usize + ctrl_len),
                    hdr.log_ring_capacity,
                )
            }
            .map_err(|err| RecvError::Fatal(format!("invalid SHM log_ring: {err}")))?;

            self.phase = LinkPhase::Attached(AttachedRings {
                epoch: hdr.rtos_boot_epoch,
                tx_ring,
                rx_ring,
                log_ring,
                banner: decode_banner(&hdr.banner),
            });
            Ok(())
        }

        fn unattached_max_frame(&self) -> usize {
            self.mmap
                .view_len()
                .saturating_sub(SHM_HEADER_LEN)
                .min(usize::from(u16::MAX) + FRAME_HEADER_LEN + CRC_LEN)
        }
    }

    impl RtosTransport for ShmRingTransport {
        fn send_raw(&mut self, frame: &[u8]) -> Result<(), RecvError> {
            self.refresh_state()?;
            let LinkPhase::Attached(rings) = &mut self.phase else {
                return Err(RecvError::PeerOffline);
            };
            if frame.len() > rings.tx_ring.max_frame_bytes() {
                return Err(RecvError::Transient(format!(
                    "frame length {} exceeds SHM tx slot capacity {}",
                    frame.len(),
                    rings.tx_ring.max_frame_bytes()
                )));
            }
            if rings.tx_ring.try_push(frame) {
                Ok(())
            } else if read_magic(self.mmap.view_ptr()) != SHM_MAGIC {
                let last_epoch = rings.epoch;
                self.phase = LinkPhase::PeerRebooting { last_epoch };
                Err(RecvError::PeerOffline)
            } else {
                Err(RecvError::Transient("SHM tx ring full".to_string()))
            }
        }

        fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
            self.refresh_state()?;
            let LinkPhase::Attached(rings) = &mut self.phase else {
                return Err(RecvError::PeerOffline);
            };
            match rings.rx_ring.try_pop(out) {
                Ok(Some(n)) => Ok(n),
                Ok(None) => {
                    if read_magic(self.mmap.view_ptr()) != SHM_MAGIC {
                        let last_epoch = rings.epoch;
                        self.phase = LinkPhase::PeerRebooting { last_epoch };
                        Err(RecvError::PeerOffline)
                    } else {
                        Err(RecvError::Empty)
                    }
                }
                Err(err) => Err(RecvError::Transient(format!("skipped SHM rx slot: {err}"))),
            }
        }

        fn drain_logs(&mut self, out: &mut [u8]) -> usize {
            if self.refresh_state().is_err() {
                return 0;
            }
            match &mut self.phase {
                LinkPhase::Attached(rings) => rings.log_ring.drain(out),
                LinkPhase::WaitingForPeer | LinkPhase::PeerRebooting { .. } => 0,
            }
        }

        fn poll_peer_meta(&mut self) -> PeerMeta {
            if self.refresh_state().is_err() {
                return PeerMeta::default();
            }
            match &self.phase {
                LinkPhase::Attached(rings) => {
                    let view_ptr = self.mmap.view_ptr();
                    let Some(hdr) = read_header_snapshot(view_ptr) else {
                        let last_epoch = rings.epoch;
                        self.phase = LinkPhase::PeerRebooting { last_epoch };
                        return PeerMeta {
                            peer_online: false,
                            rtos_boot_epoch: last_epoch,
                            ..Default::default()
                        };
                    };
                    if hdr.rtos_boot_epoch != rings.epoch {
                        if self.refresh_state().is_err() {
                            return PeerMeta::default();
                        }
                        return match &self.phase {
                            LinkPhase::Attached(new_rings) => PeerMeta {
                                peer_online: true,
                                rtos_boot_epoch: new_rings.epoch,
                                banner: new_rings.banner.clone(),
                                tick_jitter_max_ns: hdr.tick_jitter_max_ns,
                                rtos_ticks: read_rtos_ticks(view_ptr, hdr.rtos_ticks),
                            },
                            _ => PeerMeta::default(),
                        };
                    }
                    PeerMeta {
                        peer_online: true,
                        rtos_boot_epoch: rings.epoch,
                        banner: rings.banner.clone(),
                        tick_jitter_max_ns: hdr.tick_jitter_max_ns,
                        rtos_ticks: read_rtos_ticks(view_ptr, hdr.rtos_ticks),
                    }
                }
                LinkPhase::WaitingForPeer => PeerMeta::default(),
                LinkPhase::PeerRebooting { last_epoch } => PeerMeta {
                    peer_online: false,
                    rtos_boot_epoch: *last_epoch,
                    ..Default::default()
                },
            }
        }

        fn max_frame_bytes(&self) -> usize {
            match &self.phase {
                LinkPhase::Attached(rings) => rings
                    .tx_ring
                    .max_frame_bytes()
                    .min(rings.rx_ring.max_frame_bytes()),
                LinkPhase::WaitingForPeer | LinkPhase::PeerRebooting { .. } => {
                    self.unattached_max_frame()
                }
            }
        }

        fn max_tx_frame_bytes(&self) -> usize {
            match &self.phase {
                LinkPhase::Attached(rings) => rings.tx_ring.max_frame_bytes(),
                LinkPhase::WaitingForPeer | LinkPhase::PeerRebooting { .. } => {
                    self.unattached_max_frame()
                }
            }
        }

        fn max_rx_frame_bytes(&self) -> usize {
            match &self.phase {
                LinkPhase::Attached(rings) => rings.rx_ring.max_frame_bytes(),
                LinkPhase::WaitingForPeer | LinkPhase::PeerRebooting { .. } => {
                    self.unattached_max_frame()
                }
            }
        }
    }

    fn read_magic(view_ptr: *const u8) -> u32 {
        if (view_ptr as usize).is_multiple_of(4) {
            // SAFETY: `view_ptr` points to a valid mapped `SHM_HEADER_LEN`-byte header and is 4B aligned.
            let atomic = unsafe { &*view_ptr.cast::<AtomicU32>() };
            u32::from_le(atomic.load(Ordering::Acquire))
        } else {
            let mut buf = [0u8; 4];
            // SAFETY: `view_ptr` points to at least 4 mapped bytes.
            unsafe { shm_copy_from(view_ptr, &mut buf) };
            u32::from_le_bytes(buf)
        }
    }

    fn read_rtos_ticks(view_ptr: *const u8, fallback: u64) -> u64 {
        #[cfg(target_pointer_width = "64")]
        if (view_ptr as usize).is_multiple_of(8) {
            // SAFETY: Offset `0x38` lies inside the mapped 128B header and is 8B aligned.
            let raw = unsafe { core::ptr::read_volatile(view_ptr.add(0x38).cast::<u64>()) };
            return u64::from_le(raw);
        }
        let _ = view_ptr;
        fallback
    }

    fn read_header_snapshot(view_ptr: *const u8) -> Option<DoraRtosShmHeader> {
        if read_magic(view_ptr) != SHM_MAGIC {
            return None;
        }
        let mut raw = [0u8; SHM_HEADER_LEN];
        // SAFETY: `view_ptr` spans at least `SHM_HEADER_LEN` mapped bytes.
        unsafe { shm_copy_from(view_ptr, &mut raw) };
        let hdr = DoraRtosShmHeader::from_le_bytes(raw);
        if hdr.magic != SHM_MAGIC || read_magic(view_ptr) != SHM_MAGIC {
            return None;
        }
        let mut epoch_buf = [0u8; 4];
        // SAFETY: Offset `0x34` lies within the 128-byte header.
        unsafe { shm_copy_from(view_ptr.add(0x34), &mut epoch_buf) };
        if u32::from_le_bytes(epoch_buf) != hdr.rtos_boot_epoch {
            return None;
        }
        Some(hdr)
    }

    fn decode_banner(banner: &[u8; 40]) -> String {
        let end = banner.iter().position(|&b| b == 0).unwrap_or(banner.len());
        String::from_utf8_lossy(&banner[..end]).into_owned()
    }
}

#[cfg(unix)]
pub use unix_impl::ShmRingTransport;

#[cfg(not(unix))]
mod non_unix_impl {
    use super::*;

    /// Stub `shm_ring` transport returning a clean unsupported error on non-Unix platforms.
    pub struct ShmRingTransport;

    impl ShmRingTransport {
        pub fn open(
            _device: impl AsRef<Path>,
            _map_size: usize,
            _map_offset: usize,
        ) -> Result<Self, BridgeError> {
            Err(BridgeError::Transport(RecvError::Fatal(
                "shm_ring transport is only supported on Unix platforms".to_string(),
            )))
        }
    }

    impl RtosTransport for ShmRingTransport {
        fn send_raw(&mut self, _frame: &[u8]) -> Result<(), RecvError> {
            Err(RecvError::Fatal(
                "shm_ring transport is unsupported on this platform".to_string(),
            ))
        }

        fn try_recv_raw(&mut self, _out: &mut [u8]) -> Result<usize, RecvError> {
            Err(RecvError::Fatal(
                "shm_ring transport is unsupported on this platform".to_string(),
            ))
        }

        fn poll_peer_meta(&mut self) -> PeerMeta {
            PeerMeta::default()
        }

        fn max_frame_bytes(&self) -> usize {
            0
        }
    }
}

#[cfg(not(unix))]
pub use non_unix_impl::ShmRingTransport;

#[cfg(test)]
mod tests {
    #[cfg(unix)]
    mod unix_tests {
        use super::super::*;
        use dora_node_rtos::ring::{ByteLogRing, SpscControlBlock, SpscSlotRing};
        use dora_node_rtos::shm::{
            DoraRtosShmHeader, SHM_HEADER_LEN, SHM_MAGIC, SHM_VERSION, ShmLayoutConfig,
            compute_shm_layout, init_shm_region,
        };
        use std::io::{Read, Seek, SeekFrom, Write};
        use tempfile::NamedTempFile;

        fn create_backing_file(total_len: usize) -> NamedTempFile {
            let mut f = NamedTempFile::new().expect("create tempfile");
            f.as_file_mut()
                .set_len(total_len as u64)
                .expect("set_len tempfile");
            f
        }

        fn write_header_at(file: &mut NamedTempFile, offset: usize, hdr: &DoraRtosShmHeader) {
            let bytes = hdr.to_le_bytes();
            file.as_file_mut()
                .seek(SeekFrom::Start(offset as u64))
                .expect("seek");
            file.as_file_mut().write_all(&bytes).expect("write hdr");
            file.as_file_mut().flush().expect("flush");
        }

        fn read_header_at(file: &mut NamedTempFile, offset: usize) -> DoraRtosShmHeader {
            let mut bytes = [0u8; SHM_HEADER_LEN];
            file.as_file_mut()
                .seek(SeekFrom::Start(offset as u64))
                .expect("seek");
            file.as_file_mut().read_exact(&mut bytes).expect("read hdr");
            DoraRtosShmHeader::from_le_bytes(bytes)
        }

        fn valid_base_header(region_size: u32) -> DoraRtosShmHeader {
            let layout = compute_shm_layout(&ShmLayoutConfig::default()).expect("layout");
            assert!(region_size >= layout.total_size);
            DoraRtosShmHeader {
                magic: SHM_MAGIC,
                version: SHM_VERSION,
                region_size,
                flags: 0,
                tx_ring_offset: layout.tx_ring_offset,
                tx_slot_count: 64,
                tx_slot_stride: 512,
                rx_ring_offset: layout.rx_ring_offset,
                rx_slot_count: 64,
                rx_slot_stride: 512,
                log_ring_offset: layout.log_ring_offset,
                log_ring_capacity: 16384,
                rtos_state: 0,
                rtos_boot_epoch: 1,
                rtos_ticks: 0,
                heartbeat_ts_ns: 0,
                tick_jitter_min_ns: 0,
                tick_jitter_max_ns: 0,
                tick_jitter_last_ns: 0,
                reserved0: 0,
                banner: [0u8; 40],
            }
        }

        #[test]
        fn shm_ring_rejects_corrupted_geometry() {
            let map_size = 256 * 1024;
            let map_offset = 0x10000;

            // 1. Non-power-of-2 slot_count
            {
                let mut f = create_backing_file(map_offset + map_size);
                let mut hdr = valid_base_header(map_size as u32);
                hdr.tx_slot_count = 3;
                write_header_at(&mut f, map_offset, &hdr);
                assert!(ShmRingTransport::open(f.path(), map_size, map_offset).is_err());
            }

            // 2. slot_stride < 26
            {
                let mut f = create_backing_file(map_offset + map_size);
                let mut hdr = valid_base_header(map_size as u32);
                hdr.tx_slot_stride = 16;
                write_header_at(&mut f, map_offset, &hdr);
                assert!(ShmRingTransport::open(f.path(), map_size, map_offset).is_err());
            }

            // 3. Out-of-bounds tx_ring_offset
            {
                let mut f = create_backing_file(map_offset + map_size);
                let mut hdr = valid_base_header(map_size as u32);
                hdr.tx_ring_offset = (map_size as u32) - 64;
                write_header_at(&mut f, map_offset, &hdr);
                assert!(ShmRingTransport::open(f.path(), map_size, map_offset).is_err());
            }

            // 4. Open zeroed file (WaitingForPeer), then write corrupted geometry mid-run -> Fatal without UB
            {
                let mut f = create_backing_file(map_offset + map_size);
                let mut tp =
                    ShmRingTransport::open(f.path(), map_size, map_offset).expect("open zeroed");
                assert!(!tp.poll_peer_meta().peer_online);

                let mut hdr = valid_base_header(map_size as u32);
                hdr.rx_slot_count = 6; // invalid non-power-of-2
                write_header_at(&mut f, map_offset, &hdr);

                let mut buf = [0u8; 64];
                assert!(matches!(
                    tp.try_recv_raw(&mut buf),
                    Err(RecvError::Fatal(_))
                ));
                assert!(matches!(tp.send_raw(&[1, 2, 3]), Err(RecvError::Fatal(_))));
            }
        }

        #[test]
        fn shm_ring_treats_invalid_magic_as_peer_offline() {
            let map_size = 128 * 1024;
            let map_offset = 0x10000;
            let mut f = create_backing_file(map_offset + map_size);

            // Zeroed magic -> PeerOffline, never Fatal.
            let mut tp =
                ShmRingTransport::open(f.path(), map_size, map_offset).expect("open zeroed");
            let mut buf = [0u8; 64];
            assert!(!tp.poll_peer_meta().peer_online);
            assert_eq!(tp.try_recv_raw(&mut buf), Err(RecvError::PeerOffline));
            assert_eq!(tp.send_raw(&[1, 2, 3]), Err(RecvError::PeerOffline));

            // Bogus magic -> PeerOffline, never Fatal.
            let mut hdr = valid_base_header(map_size as u32);
            hdr.magic = 0xDEAD_BEEF;
            write_header_at(&mut f, map_offset, &hdr);
            assert!(!tp.poll_peer_meta().peer_online);
            assert_eq!(tp.try_recv_raw(&mut buf), Err(RecvError::PeerOffline));
        }

        #[test]
        fn shm_ring_handles_non_zero_page_aligned_and_unaligned_map_offset() {
            // 512 is 64B/8B aligned for SHM structs, while non-page-aligned on 4K and 16K OSes.
            for map_offset in [0x10000usize, 512usize] {
                let map_size = 128 * 1024;
                let mut f = create_backing_file(map_offset + map_size);

                // Initialize region in memory and copy into backing file at `map_offset`.
                let mut region = vec![0u8; map_size];
                let epoch = unsafe {
                    init_shm_region(
                        region.as_mut_ptr(),
                        region.len(),
                        &ShmLayoutConfig::default(),
                        b"offset-test-peer",
                    )
                }
                .expect("init shm");
                assert_eq!(epoch, 1);

                f.as_file_mut()
                    .seek(SeekFrom::Start(map_offset as u64))
                    .expect("seek");
                f.as_file_mut().write_all(&region).expect("write region");
                f.as_file_mut().flush().expect("flush");

                let mut tp = ShmRingTransport::open(f.path(), map_size, map_offset).expect("open");
                let meta = tp.poll_peer_meta();
                assert!(meta.peer_online);
                assert_eq!(meta.rtos_boot_epoch, 1);
                assert_eq!(meta.banner, "offset-test-peer");

                // Host sends frame via ShmRingTransport; read header and verify via mmap'd peer handle.
                let hdr = read_header_at(&mut f, map_offset);
                assert_eq!(hdr.magic, SHM_MAGIC);
                let mut tx_bytes = [0u8; 32];
                tx_bytes[..4].copy_from_slice(&[0x31, 0x54, 0x52, 0x44]);
                tp.send_raw(&tx_bytes[..28]).expect("send_raw");

                // Open a raw mmap view of the same region to simulate the peer reading/writing rings.
                let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as usize;
                let delta = map_offset % page;
                let aligned_off = (map_offset - delta) as libc::off_t;
                let raw_map = unsafe {
                    libc::mmap(
                        std::ptr::null_mut(),
                        map_size + delta,
                        libc::PROT_READ | libc::PROT_WRITE,
                        libc::MAP_SHARED,
                        std::os::fd::AsRawFd::as_raw_fd(f.as_file()),
                        aligned_off,
                    )
                };
                assert_ne!(raw_map, libc::MAP_FAILED);
                let peer_base = unsafe { raw_map.cast::<u8>().add(delta) };
                let ctrl_len = core::mem::size_of::<SpscControlBlock>();

                let mut peer_tx_reader = unsafe {
                    SpscSlotRing::from_raw(
                        peer_base.add(hdr.tx_ring_offset as usize).cast(),
                        peer_base.add(hdr.tx_ring_offset as usize + ctrl_len),
                        hdr.tx_slot_count,
                        hdr.tx_slot_stride,
                    )
                }
                .expect("peer tx_ring");
                let mut got = [0u8; 64];
                let got_n = peer_tx_reader
                    .try_pop(&mut got)
                    .expect("pop ok")
                    .expect("pop host frame");
                assert_eq!(got_n, 28);
                assert_eq!(&got[..4], &[0x31, 0x54, 0x52, 0x44]);

                let mut peer_rx_writer = unsafe {
                    SpscSlotRing::from_raw(
                        peer_base.add(hdr.rx_ring_offset as usize).cast(),
                        peer_base.add(hdr.rx_ring_offset as usize + ctrl_len),
                        hdr.rx_slot_count,
                        hdr.rx_slot_stride,
                    )
                }
                .expect("peer rx_ring");
                assert!(peer_rx_writer.try_push(b"peer->host-frame-bytes-0001"));
                let mut host_rx = [0u8; 64];
                let rx_n = tp.try_recv_raw(&mut host_rx).expect("host recv");
                assert_eq!(&host_rx[..rx_n], b"peer->host-frame-bytes-0001");

                let mut peer_log_writer = unsafe {
                    ByteLogRing::from_raw(
                        peer_base.add(hdr.log_ring_offset as usize).cast(),
                        peer_base.add(hdr.log_ring_offset as usize + ctrl_len),
                        hdr.log_ring_capacity,
                    )
                }
                .expect("peer log_ring");
                assert_eq!(peer_log_writer.write(b"hello log\n"), 10);
                let mut log_out = [0u8; 32];
                let drained = tp.drain_logs(&mut log_out);
                assert_eq!(&log_out[..drained], b"hello log\n");

                unsafe {
                    libc::munmap(raw_map, map_size + delta);
                }
            }
        }

        #[test]
        fn shm_ring_enforces_exclusive_ownership_and_offset_alignment() {
            let map_size = 128 * 1024;
            let map_offset = 0x10000;
            let f = create_backing_file(map_offset + map_size);

            // Unaligned map_offset must be rejected immediately.
            let unaligned_err = ShmRingTransport::open(f.path(), map_size, 4)
                .err()
                .expect("unaligned map_offset must fail");
            assert!(matches!(unaligned_err, BridgeError::Config(_)));

            // Open first transport -> succeeds.
            let tp1 = ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("first ShmRingTransport::open succeeds");

            // Second open on same file while first is alive -> deterministically rejected.
            let dup_err = ShmRingTransport::open(f.path(), map_size, map_offset)
                .err()
                .expect("second open while first is alive must fail");
            assert!(
                matches!(dup_err, BridgeError::Transport(RecvError::Fatal(_))),
                "unexpected error variant: {dup_err:?}"
            );
            assert!(
                dup_err
                    .to_string()
                    .contains("SHM region is already locked by another transport"),
                "unexpected error message: {dup_err}"
            );

            // Drop first transport -> subsequent open on the same file succeeds.
            drop(tp1);
            let tp2 = ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("open after drop must succeed");
            drop(tp2);

            // Also verify external OS flock contention (cross-process simulation) is rejected
            // and released cleanly once the external lock fd drops.
            let ext_file = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(f.path())
                .expect("open ext file");
            let rc = unsafe {
                libc::flock(
                    std::os::fd::AsRawFd::as_raw_fd(&ext_file),
                    libc::LOCK_EX | libc::LOCK_NB,
                )
            };
            assert_eq!(rc, 0, "external flock should succeed");

            let flock_err = ShmRingTransport::open(f.path(), map_size, map_offset)
                .err()
                .expect("open under external flock must fail");
            assert!(
                flock_err
                    .to_string()
                    .contains("SHM region is already locked by another transport"),
                "unexpected flock error: {flock_err}"
            );

            drop(ext_file);
            let _tp3 = ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("open after external flock released must succeed");
        }
    }
}
