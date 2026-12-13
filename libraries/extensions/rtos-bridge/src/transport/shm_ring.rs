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
    use std::fs::{File, OpenOptions};
    use std::os::fd::AsRawFd;
    use std::sync::atomic::{AtomicU32, Ordering};
    use std::sync::{LazyLock, Mutex};

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct ShmRangeKey {
        dev: u64,
        ino: u64,
        start: u64,
        end: u64,
    }

    impl ShmRangeKey {
        fn overlaps(&self, other: &Self) -> bool {
            self.dev == other.dev
                && self.ino == other.ino
                && self.start < other.end
                && other.start < self.end
        }
    }

    static OPEN_SHM_RANGES: LazyLock<Mutex<Vec<ShmRangeKey>>> =
        LazyLock::new(|| Mutex::new(Vec::new()));

    struct RangeGuard(Option<ShmRangeKey>);

    impl RangeGuard {
        fn acquire(key: ShmRangeKey) -> Result<Self, BridgeError> {
            let mut open = OPEN_SHM_RANGES
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if open.iter().any(|existing| existing.overlaps(&key)) {
                return Err(BridgeError::Transport(RecvError::Fatal(
                    "SHM region is already locked by another transport".to_string(),
                )));
            }
            open.push(key);
            Ok(Self(Some(key)))
        }

        fn disarm(&mut self) -> ShmRangeKey {
            self.0.take().unwrap_or(ShmRangeKey {
                dev: 0,
                ino: 0,
                start: 0,
                end: 0,
            })
        }
    }

    impl Drop for RangeGuard {
        fn drop(&mut self) {
            if let Some(key) = self.0.take() {
                let mut open = OPEN_SHM_RANGES
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                if let Some(pos) = open.iter().position(|k| *k == key) {
                    open.swap_remove(pos);
                }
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

    /// Acquires a cross-process exclusive advisory lock on `[map_offset, map_offset + map_size)`.
    ///
    /// On Linux this uses an OFD byte-range lock (`F_OFD_SETLK`) so multiple bridges
    /// mapping disjoint slices of one shared device (e.g. `/dev/mem` or a multi-core
    /// carveout) can coexist safely. On non-Linux Unix targets where `F_OFD_SETLK` is
    /// unavailable, it falls back to whole-file `flock(LOCK_EX | LOCK_NB)`.
    fn acquire_exclusive_range_lock(
        file: &File,
        map_offset: usize,
        map_size: usize,
    ) -> Result<(), BridgeError> {
        #[cfg(target_os = "linux")]
        {
            let start = libc::off_t::try_from(map_offset).map_err(|_| {
                BridgeError::Config("shm_ring map_offset overflows off_t for lock".to_string())
            })?;
            let len = libc::off_t::try_from(map_size).map_err(|_| {
                BridgeError::Config("shm_ring map_size overflows off_t for lock".to_string())
            })?;
            let fl = libc::flock {
                l_type: libc::F_WRLCK as libc::c_short,
                l_whence: libc::SEEK_SET as libc::c_short,
                l_start: start,
                l_len: len,
                l_pid: 0,
            };
            loop {
                // SAFETY: `file.as_raw_fd()` is open and `fl` is a valid `libc::flock` with `l_pid == 0`.
                let rc = unsafe { libc::fcntl(file.as_raw_fd(), libc::F_OFD_SETLK, &fl) };
                if rc == 0 {
                    return Ok(());
                }
                let err = std::io::Error::last_os_error();
                if err.kind() == std::io::ErrorKind::Interrupted {
                    continue;
                }
                if matches!(
                    err.raw_os_error(),
                    Some(code)
                        if code == libc::EWOULDBLOCK
                            || code == libc::EAGAIN
                            || code == libc::EACCES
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
                        "fcntl(F_OFD_SETLK) unsupported on SHM device ({err}); relying on process-local range guard"
                    );
                    return Ok(());
                }
                return Err(BridgeError::Io(err));
            }
        }

        #[cfg(not(target_os = "linux"))]
        {
            let _ = (map_offset, map_size);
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
                        "flock(LOCK_EX | LOCK_NB) unsupported on SHM device ({err}); relying on process-local range guard"
                    );
                    return Ok(());
                }
                return Err(BridgeError::Io(err));
            }
        }
    }

    struct MmapRegion {
        map_ptr: *mut u8,
        map_len: usize,
        view_offset: usize,
        view_len: usize,
        range_key: ShmRangeKey,
        // Kept open for the entire lifetime of the mapping; dropped in `Drop::drop`
        // right after `munmap` and before releasing `OPEN_SHM_RANGES`.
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
            let (dev, ino) = fstat_dev_ino(&file)?;
            let raw_key = ShmRangeKey {
                dev,
                ino,
                start: map_offset as u64,
                end: end_offset as u64,
            };
            let mut range_guard = RangeGuard::acquire(raw_key)?;
            acquire_exclusive_range_lock(&file, map_offset, map_size)?;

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

            let range_key = range_guard.disarm();
            Ok(Self {
                map_ptr: raw_ptr.cast::<u8>(),
                map_len,
                view_offset,
                view_len: map_size,
                range_key,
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
            // Drop `File` after `munmap` (releasing the OS range lock) and before
            // releasing the process-local range guard so a concurrent `open` cannot race.
            drop(self.file.take());
            let mut open = OPEN_SHM_RANGES
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if let Some(pos) = open.iter().position(|k| *k == self.range_key) {
                open.swap_remove(pos);
            }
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
                // Re-check once in case the RTOS just started re-initializing SHM.
                match read_header_snapshot(view_ptr) {
                    None => {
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
                    }
                    Some(retry_hdr) if !header_geometry_matches(&hdr, &retry_hdr) => {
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
                    }
                    Some(_) => {}
                }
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
            if let Err(err) = self.refresh_state() {
                tracing::warn!("SHM refresh_state failed during drain_logs: {err}");
                return 0;
            }
            match &mut self.phase {
                LinkPhase::Attached(rings) => rings.log_ring.drain(out),
                LinkPhase::WaitingForPeer | LinkPhase::PeerRebooting { .. } => 0,
            }
        }

        fn poll_peer_meta(&mut self) -> PeerMeta {
            if let Err(err) = self.refresh_state() {
                tracing::warn!("SHM refresh_state failed during poll_peer_meta: {err}");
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

    pub(super) fn header_geometry_matches(a: &DoraRtosShmHeader, b: &DoraRtosShmHeader) -> bool {
        a.magic == b.magic
            && a.version == b.version
            && a.region_size == b.region_size
            && a.flags == b.flags
            && a.tx_ring_offset == b.tx_ring_offset
            && a.tx_slot_count == b.tx_slot_count
            && a.tx_slot_stride == b.tx_slot_stride
            && a.rx_ring_offset == b.rx_ring_offset
            && a.rx_slot_count == b.rx_slot_count
            && a.rx_slot_stride == b.rx_slot_stride
            && a.log_ring_offset == b.log_ring_offset
            && a.log_ring_capacity == b.log_ring_capacity
            && a.rtos_boot_epoch == b.rtos_boot_epoch
            && a.banner == b.banner
    }

    /// Takes a torn-free snapshot of `DoraRtosShmHeader` using a double-read
    /// consistency check around `SHM_MAGIC`.
    ///
    /// If the RTOS core clears `magic` and rewrites the header while the host is
    /// preempted mid-copy, the two consecutive snapshots either observe invalid
    /// `magic` or disagree on geometry/`rtos_boot_epoch`, and this retries or
    /// returns `None` so the caller transitions cleanly to `PeerRebooting`
    /// instead of returning a torn header.
    pub(super) fn read_consistent_header_snapshot<FM, FH>(
        mut read_magic_fn: FM,
        mut read_header_fn: FH,
    ) -> Option<DoraRtosShmHeader>
    where
        FM: FnMut() -> u32,
        FH: FnMut() -> DoraRtosShmHeader,
    {
        const MAX_ATTEMPTS: usize = 4;
        for _ in 0..MAX_ATTEMPTS {
            if read_magic_fn() != SHM_MAGIC {
                return None;
            }
            let hdr1 = read_header_fn();
            if hdr1.magic != SHM_MAGIC || read_magic_fn() != SHM_MAGIC {
                return None;
            }

            let hdr2 = read_header_fn();
            if hdr2.magic != SHM_MAGIC || read_magic_fn() != SHM_MAGIC {
                return None;
            }

            if header_geometry_matches(&hdr1, &hdr2) {
                return Some(hdr2);
            }
            std::hint::spin_loop();
        }
        None
    }

    fn read_header_snapshot(view_ptr: *const u8) -> Option<DoraRtosShmHeader> {
        read_consistent_header_snapshot(
            || read_magic(view_ptr),
            || {
                let mut raw = [0u8; SHM_HEADER_LEN];
                // SAFETY: `view_ptr` spans at least `SHM_HEADER_LEN` mapped bytes.
                unsafe { shm_copy_from(view_ptr, &mut raw) };
                DoraRtosShmHeader::from_le_bytes(raw)
            },
        )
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
            let disjoint_offset = map_offset + map_size;
            let f = create_backing_file(disjoint_offset + map_size);

            // Unaligned map_offset must be rejected immediately.
            let unaligned_err = ShmRingTransport::open(f.path(), map_size, 4)
                .err()
                .expect("unaligned map_offset must fail");
            assert!(matches!(unaligned_err, BridgeError::Config(_)));

            // Open first transport -> succeeds.
            let tp1 = ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("first ShmRingTransport::open succeeds");

            // Disjoint slice on the same backing file -> succeeds concurrently!
            #[cfg(target_os = "linux")]
            let tp_disjoint = ShmRingTransport::open(f.path(), map_size, disjoint_offset)
                .expect("disjoint range on same SHM device must succeed");

            // Overlapping slice (same range or partial overlap) while first is alive -> rejected.
            for overlap_off in [map_offset, map_offset + 0x1000] {
                let dup_err = ShmRingTransport::open(f.path(), map_size, overlap_off)
                    .err()
                    .expect("overlapping range while first is alive must fail");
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
            }

            // Drop first transport -> subsequent open on the same range succeeds.
            drop(tp1);
            let tp2 = ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("open after drop must succeed");
            drop(tp2);
            #[cfg(target_os = "linux")]
            drop(tp_disjoint);

            // Also verify external OS byte-range lock contention (cross-process simulation)
            // blocks the locked range while allowing disjoint ranges on Linux.
            let ext_file = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(f.path())
                .expect("open ext file");
            #[cfg(target_os = "linux")]
            {
                let fl = libc::flock {
                    l_type: libc::F_WRLCK as libc::c_short,
                    l_whence: libc::SEEK_SET as libc::c_short,
                    l_start: map_offset as libc::off_t,
                    l_len: map_size as libc::off_t,
                    l_pid: 0,
                };
                let rc = unsafe {
                    libc::fcntl(
                        std::os::fd::AsRawFd::as_raw_fd(&ext_file),
                        libc::F_OFD_SETLK,
                        &fl,
                    )
                };
                assert_eq!(rc, 0, "external F_OFD_SETLK should succeed");

                // Disjoint slice still opens cleanly while external lock holds [map_offset, +map_size).
                let _tp_other = ShmRingTransport::open(f.path(), map_size, disjoint_offset)
                    .expect("disjoint range must succeed under external OFD lock");
            }
            #[cfg(not(target_os = "linux"))]
            {
                let rc = unsafe {
                    libc::flock(
                        std::os::fd::AsRawFd::as_raw_fd(&ext_file),
                        libc::LOCK_EX | libc::LOCK_NB,
                    )
                };
                assert_eq!(rc, 0, "external flock should succeed");
            }

            let lock_err = ShmRingTransport::open(f.path(), map_size, map_offset)
                .err()
                .expect("open under external lock must fail");
            assert!(
                lock_err
                    .to_string()
                    .contains("SHM region is already locked by another transport"),
                "unexpected lock error: {lock_err}"
            );

            drop(ext_file);
            let _tp3 = ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("open after external lock released must succeed");
        }

        #[test]
        fn double_read_snapshot_rejects_torn_header_and_accepts_live_tick_updates() {
            use super::super::unix_impl::{
                header_geometry_matches, read_consistent_header_snapshot,
            };
            use std::collections::VecDeque;

            let map_size = 128 * 1024;
            let mut valid_new = valid_base_header(map_size as u32);
            valid_new.rtos_boot_epoch = 2;
            valid_new.tx_slot_count = 32;
            valid_new.tx_slot_stride = 256;

            // Simulate preemption mid-copy while RTOS zeroed and rewrote the header:
            // magic is SHM_MAGIC around the copy and epoch is already 2, but early
            // geometry fields still contain zeroed/stale values (a single-read snapshot
            // would return this torn header and trigger Fatal validation failure).
            let mut torn = valid_new;
            torn.tx_slot_count = 0;

            assert!(!header_geometry_matches(&torn, &valid_new));

            // 1. Torn first read followed by stable valid reads -> rejects torn header and recovers.
            let mut reads = VecDeque::from([torn, valid_new, valid_new, valid_new]);
            let snap = read_consistent_header_snapshot(
                || SHM_MAGIC,
                || reads.pop_front().expect("header sample"),
            )
            .expect("should converge to stable header on retry");
            assert_eq!(snap.rtos_boot_epoch, 2);
            assert_eq!(snap.tx_slot_count, 32);
            assert_eq!(snap.tx_slot_stride, 256);

            // 2. Continuously changing geometry across all retries -> returns None (PeerRebooting).
            let mut unstable_a = valid_new;
            let mut unstable_b = valid_new;
            unstable_b.tx_slot_count = 64;
            let mut toggle = false;
            let res_unstable = read_consistent_header_snapshot(
                || SHM_MAGIC,
                || {
                    toggle = !toggle;
                    if toggle { unstable_a } else { unstable_b }
                },
            );
            assert!(
                res_unstable.is_none(),
                "persistently torn geometry must return None, never a torn snapshot"
            );

            // 3. Dynamic runtime fields (rtos_ticks / heartbeat_ts_ns) advancing between
            //    the two reads must still be accepted, returning the newer snapshot.
            let mut live_a = valid_new;
            live_a.rtos_ticks = 100;
            live_a.heartbeat_ts_ns = 1_000;
            let mut live_b = valid_new;
            live_b.rtos_ticks = 101;
            live_b.heartbeat_ts_ns = 2_000;
            let mut live_reads = VecDeque::from([live_a, live_b]);
            let live_snap = read_consistent_header_snapshot(
                || SHM_MAGIC,
                || live_reads.pop_front().expect("live sample"),
            )
            .expect("tick advance between reads must succeed");
            assert_eq!(live_snap.rtos_ticks, 101);
            assert_eq!(live_snap.heartbeat_ts_ns, 2_000);

            // 4. Magic dropping to 0 between the two reads -> returns None immediately.
            let mut magics = VecDeque::from([SHM_MAGIC, 0u32]);
            let mut one_read = VecDeque::from([valid_new]);
            let res_drop = read_consistent_header_snapshot(
                || magics.pop_front().unwrap_or(0),
                || one_read.pop_front().expect("first copy"),
            );
            assert!(res_drop.is_none());
            // Keep `unstable_a` referenced cleanly.
            unstable_a.rtos_ticks = 0;
            assert_eq!(unstable_a.rtos_ticks, 0);
        }
    }
}
