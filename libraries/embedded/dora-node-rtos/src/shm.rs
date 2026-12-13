//! Self-describing 128-byte shared-memory region header, geometry validation,
//! and cold-boot initialization protocol.

use core::sync::atomic::{Ordering, fence};

use crate::ring::{SpscControlBlock, shm_copy_to, shm_zero};

pub const SHM_MAGIC: u32 = 0x4452_5348;
pub const SHM_VERSION: u32 = 1;
pub const SHM_HEADER_LEN: usize = 128;
pub const DEFAULT_SLOT_COUNT: u32 = 64;
pub const DEFAULT_SLOT_STRIDE: u32 = 512;
pub const DEFAULT_LOG_CAPACITY: u32 = 16384;

const SPSC_CTRL_LEN: u32 = core::mem::size_of::<SpscControlBlock>() as u32;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ShmError {
    NullPointer,
    UnalignedPointer,
    BufferTooSmall,
    InvalidMagic(u32),
    UnsupportedVersion(u32),
    InvalidRegionSize,
    InvalidSlotCount(u32),
    InvalidSlotStride(u32),
    InvalidLogCapacity(u32),
    UnalignedOffset(u32),
    OutOfBounds,
    OverlappingRegions,
    ArithmeticOverflow,
}

impl core::fmt::Display for ShmError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NullPointer => write!(f, "null shared-memory pointer"),
            Self::UnalignedPointer => write!(f, "unaligned shared-memory pointer"),
            Self::BufferTooSmall => write!(f, "shared-memory buffer too small"),
            Self::InvalidMagic(m) => write!(f, "invalid SHM magic: 0x{m:08x}"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported SHM version: {v}"),
            Self::InvalidRegionSize => write!(f, "invalid SHM region_size"),
            Self::InvalidSlotCount(c) => write!(f, "invalid slot_count (must be power of 2): {c}"),
            Self::InvalidSlotStride(s) => {
                write!(f, "invalid slot_stride (must be >= 26 and 8B aligned): {s}")
            }
            Self::InvalidLogCapacity(c) => {
                write!(f, "invalid log_ring_capacity (must be power of 2): {c}")
            }
            Self::UnalignedOffset(o) => write!(f, "unaligned ring offset: {o}"),
            Self::OutOfBounds => write!(f, "SHM ring exceeds mapped region bounds"),
            Self::OverlappingRegions => write!(f, "SHM sub-regions overlap"),
            Self::ArithmeticOverflow => write!(f, "SHM layout arithmetic overflow"),
        }
    }
}

impl core::error::Error for ShmError {}

#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DoraRtosShmHeader {
    pub magic: u32,
    pub version: u32,
    pub region_size: u32,
    pub flags: u32,
    pub tx_ring_offset: u32,
    pub tx_slot_count: u32,
    pub tx_slot_stride: u32,
    pub rx_ring_offset: u32,
    pub rx_slot_count: u32,
    pub rx_slot_stride: u32,
    pub log_ring_offset: u32,
    pub log_ring_capacity: u32,
    pub rtos_state: u32,
    pub rtos_boot_epoch: u32,
    pub rtos_ticks: u64,
    pub heartbeat_ts_ns: u64,
    pub tick_jitter_min_ns: u32,
    pub tick_jitter_max_ns: u32,
    pub tick_jitter_last_ns: u32,
    pub reserved0: u32,
    pub banner: [u8; 40],
}

impl DoraRtosShmHeader {
    pub fn to_le_bytes(&self) -> [u8; SHM_HEADER_LEN] {
        let mut out = [0u8; SHM_HEADER_LEN];
        out[0x00..0x04].copy_from_slice(&self.magic.to_le_bytes());
        out[0x04..0x08].copy_from_slice(&self.version.to_le_bytes());
        out[0x08..0x0C].copy_from_slice(&self.region_size.to_le_bytes());
        out[0x0C..0x10].copy_from_slice(&self.flags.to_le_bytes());
        out[0x10..0x14].copy_from_slice(&self.tx_ring_offset.to_le_bytes());
        out[0x14..0x18].copy_from_slice(&self.tx_slot_count.to_le_bytes());
        out[0x18..0x1C].copy_from_slice(&self.tx_slot_stride.to_le_bytes());
        out[0x1C..0x20].copy_from_slice(&self.rx_ring_offset.to_le_bytes());
        out[0x20..0x24].copy_from_slice(&self.rx_slot_count.to_le_bytes());
        out[0x24..0x28].copy_from_slice(&self.rx_slot_stride.to_le_bytes());
        out[0x28..0x2C].copy_from_slice(&self.log_ring_offset.to_le_bytes());
        out[0x2C..0x30].copy_from_slice(&self.log_ring_capacity.to_le_bytes());
        out[0x30..0x34].copy_from_slice(&self.rtos_state.to_le_bytes());
        out[0x34..0x38].copy_from_slice(&self.rtos_boot_epoch.to_le_bytes());
        out[0x38..0x40].copy_from_slice(&self.rtos_ticks.to_le_bytes());
        out[0x40..0x48].copy_from_slice(&self.heartbeat_ts_ns.to_le_bytes());
        out[0x48..0x4C].copy_from_slice(&self.tick_jitter_min_ns.to_le_bytes());
        out[0x4C..0x50].copy_from_slice(&self.tick_jitter_max_ns.to_le_bytes());
        out[0x50..0x54].copy_from_slice(&self.tick_jitter_last_ns.to_le_bytes());
        out[0x54..0x58].copy_from_slice(&self.reserved0.to_le_bytes());
        out[0x58..0x80].copy_from_slice(&self.banner);
        out
    }

    pub fn from_le_bytes(b: [u8; SHM_HEADER_LEN]) -> Self {
        let mut banner = [0u8; 40];
        banner.copy_from_slice(&b[0x58..0x80]);
        Self {
            magic: u32::from_le_bytes([b[0x00], b[0x01], b[0x02], b[0x03]]),
            version: u32::from_le_bytes([b[0x04], b[0x05], b[0x06], b[0x07]]),
            region_size: u32::from_le_bytes([b[0x08], b[0x09], b[0x0A], b[0x0B]]),
            flags: u32::from_le_bytes([b[0x0C], b[0x0D], b[0x0E], b[0x0F]]),
            tx_ring_offset: u32::from_le_bytes([b[0x10], b[0x11], b[0x12], b[0x13]]),
            tx_slot_count: u32::from_le_bytes([b[0x14], b[0x15], b[0x16], b[0x17]]),
            tx_slot_stride: u32::from_le_bytes([b[0x18], b[0x19], b[0x1A], b[0x1B]]),
            rx_ring_offset: u32::from_le_bytes([b[0x1C], b[0x1D], b[0x1E], b[0x1F]]),
            rx_slot_count: u32::from_le_bytes([b[0x20], b[0x21], b[0x22], b[0x23]]),
            rx_slot_stride: u32::from_le_bytes([b[0x24], b[0x25], b[0x26], b[0x27]]),
            log_ring_offset: u32::from_le_bytes([b[0x28], b[0x29], b[0x2A], b[0x2B]]),
            log_ring_capacity: u32::from_le_bytes([b[0x2C], b[0x2D], b[0x2E], b[0x2F]]),
            rtos_state: u32::from_le_bytes([b[0x30], b[0x31], b[0x32], b[0x33]]),
            rtos_boot_epoch: u32::from_le_bytes([b[0x34], b[0x35], b[0x36], b[0x37]]),
            rtos_ticks: u64::from_le_bytes([
                b[0x38], b[0x39], b[0x3A], b[0x3B], b[0x3C], b[0x3D], b[0x3E], b[0x3F],
            ]),
            heartbeat_ts_ns: u64::from_le_bytes([
                b[0x40], b[0x41], b[0x42], b[0x43], b[0x44], b[0x45], b[0x46], b[0x47],
            ]),
            tick_jitter_min_ns: u32::from_le_bytes([b[0x48], b[0x49], b[0x4A], b[0x4B]]),
            tick_jitter_max_ns: u32::from_le_bytes([b[0x4C], b[0x4D], b[0x4E], b[0x4F]]),
            tick_jitter_last_ns: u32::from_le_bytes([b[0x50], b[0x51], b[0x52], b[0x53]]),
            reserved0: u32::from_le_bytes([b[0x54], b[0x55], b[0x56], b[0x57]]),
            banner,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ShmLayoutConfig {
    pub tx_slot_count: u32,
    pub tx_slot_stride: u32,
    pub rx_slot_count: u32,
    pub rx_slot_stride: u32,
    pub log_ring_capacity: u32,
}

impl Default for ShmLayoutConfig {
    fn default() -> Self {
        Self {
            tx_slot_count: DEFAULT_SLOT_COUNT,
            tx_slot_stride: DEFAULT_SLOT_STRIDE,
            rx_slot_count: DEFAULT_SLOT_COUNT,
            rx_slot_stride: DEFAULT_SLOT_STRIDE,
            log_ring_capacity: DEFAULT_LOG_CAPACITY,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ComputedShmLayout {
    pub header_len: u32,
    pub tx_ring_offset: u32,
    pub tx_slots_offset: u32,
    pub tx_slots_bytes: u32,
    pub rx_ring_offset: u32,
    pub rx_slots_offset: u32,
    pub rx_slots_bytes: u32,
    pub log_ring_offset: u32,
    pub log_buf_offset: u32,
    pub total_size: u32,
}

fn validate_ring_params(
    tx_slot_count: u32,
    tx_slot_stride: u32,
    rx_slot_count: u32,
    rx_slot_stride: u32,
    log_ring_capacity: u32,
) -> Result<(), ShmError> {
    for count in [tx_slot_count, rx_slot_count] {
        if count == 0 || !count.is_power_of_two() {
            return Err(ShmError::InvalidSlotCount(count));
        }
    }
    for stride in [tx_slot_stride, rx_slot_stride] {
        if stride < 26 || !stride.is_multiple_of(8) {
            return Err(ShmError::InvalidSlotStride(stride));
        }
    }
    if log_ring_capacity == 0 || !log_ring_capacity.is_power_of_two() {
        return Err(ShmError::InvalidLogCapacity(log_ring_capacity));
    }
    Ok(())
}

fn align_up_64(val: u32) -> Result<u32, ShmError> {
    val.checked_add(63)
        .map(|v| v & !63)
        .ok_or(ShmError::ArithmeticOverflow)
}

fn checked_ring_span(
    offset: u32,
    data_bytes: u32,
    region_size: u32,
) -> Result<(u32, u32), ShmError> {
    if !offset.is_multiple_of(64) {
        return Err(ShmError::UnalignedOffset(offset));
    }
    if offset < SHM_HEADER_LEN as u32 {
        return Err(ShmError::OverlappingRegions);
    }
    let end = offset
        .checked_add(SPSC_CTRL_LEN)
        .and_then(|v| v.checked_add(data_bytes))
        .ok_or(ShmError::ArithmeticOverflow)?;
    if end > region_size {
        return Err(ShmError::OutOfBounds);
    }
    Ok((offset, end))
}

fn spans_overlap(a: (u32, u32), b: (u32, u32)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

/// Computes cache-line-aligned offsets and total byte size for a shared-memory region.
pub fn compute_shm_layout(cfg: &ShmLayoutConfig) -> Result<ComputedShmLayout, ShmError> {
    validate_ring_params(
        cfg.tx_slot_count,
        cfg.tx_slot_stride,
        cfg.rx_slot_count,
        cfg.rx_slot_stride,
        cfg.log_ring_capacity,
    )?;

    let header_len = SHM_HEADER_LEN as u32;
    let tx_ring_offset = align_up_64(header_len)?;
    let tx_slots_offset = tx_ring_offset
        .checked_add(SPSC_CTRL_LEN)
        .ok_or(ShmError::ArithmeticOverflow)?;
    let tx_slots_bytes = cfg
        .tx_slot_count
        .checked_mul(cfg.tx_slot_stride)
        .ok_or(ShmError::ArithmeticOverflow)?;
    let tx_end = tx_slots_offset
        .checked_add(tx_slots_bytes)
        .ok_or(ShmError::ArithmeticOverflow)?;

    let rx_ring_offset = align_up_64(tx_end)?;
    let rx_slots_offset = rx_ring_offset
        .checked_add(SPSC_CTRL_LEN)
        .ok_or(ShmError::ArithmeticOverflow)?;
    let rx_slots_bytes = cfg
        .rx_slot_count
        .checked_mul(cfg.rx_slot_stride)
        .ok_or(ShmError::ArithmeticOverflow)?;
    let rx_end = rx_slots_offset
        .checked_add(rx_slots_bytes)
        .ok_or(ShmError::ArithmeticOverflow)?;

    let log_ring_offset = align_up_64(rx_end)?;
    let log_buf_offset = log_ring_offset
        .checked_add(SPSC_CTRL_LEN)
        .ok_or(ShmError::ArithmeticOverflow)?;
    let total_size = log_buf_offset
        .checked_add(cfg.log_ring_capacity)
        .ok_or(ShmError::ArithmeticOverflow)?;

    Ok(ComputedShmLayout {
        header_len,
        tx_ring_offset,
        tx_slots_offset,
        tx_slots_bytes,
        rx_ring_offset,
        rx_slots_offset,
        rx_slots_bytes,
        log_ring_offset,
        log_buf_offset,
        total_size,
    })
}

/// Validates a shared-memory header against `mapped_len`, rejecting invalid magic/version,
/// non-power-of-2 counts, `slot_stride < 26`, unaligned offsets, overflow, or overlapping ranges.
pub fn validate_shm_header(hdr: &DoraRtosShmHeader, mapped_len: usize) -> Result<(), ShmError> {
    if mapped_len < SHM_HEADER_LEN {
        return Err(ShmError::BufferTooSmall);
    }
    if hdr.magic != SHM_MAGIC {
        return Err(ShmError::InvalidMagic(hdr.magic));
    }
    if hdr.version != SHM_VERSION {
        return Err(ShmError::UnsupportedVersion(hdr.version));
    }
    if hdr.region_size < SHM_HEADER_LEN as u32 || (hdr.region_size as usize) > mapped_len {
        return Err(ShmError::InvalidRegionSize);
    }

    validate_ring_params(
        hdr.tx_slot_count,
        hdr.tx_slot_stride,
        hdr.rx_slot_count,
        hdr.rx_slot_stride,
        hdr.log_ring_capacity,
    )?;

    let tx_bytes = hdr
        .tx_slot_count
        .checked_mul(hdr.tx_slot_stride)
        .ok_or(ShmError::ArithmeticOverflow)?;
    let rx_bytes = hdr
        .rx_slot_count
        .checked_mul(hdr.rx_slot_stride)
        .ok_or(ShmError::ArithmeticOverflow)?;

    let tx_span = checked_ring_span(hdr.tx_ring_offset, tx_bytes, hdr.region_size)?;
    let rx_span = checked_ring_span(hdr.rx_ring_offset, rx_bytes, hdr.region_size)?;
    let log_span = checked_ring_span(hdr.log_ring_offset, hdr.log_ring_capacity, hdr.region_size)?;

    if spans_overlap(tx_span, rx_span)
        || spans_overlap(tx_span, log_span)
        || spans_overlap(rx_span, log_span)
    {
        return Err(ShmError::OverlappingRegions);
    }

    Ok(())
}

/// Initializes an SHM region with the cold-boot epoch bump and publish-`magic`-last sequence.
///
/// # Safety
/// - `base` must point to at least `region_len` writable bytes, aligned to `DoraRtosShmHeader`.
/// - No live Rust [`SpscSlotRing`](crate::ring::SpscSlotRing) or [`ByteLogRing`](crate::ring::ByteLogRing)
///   handles (or other Rust `&AtomicU32` references) may concurrently access `base[..region_len]`
///   while `init_shm_region` clears `magic` and zeroes the control blocks with non-atomic volatile
///   writes. In cross-core AMP deployments, only the owning RTOS core calls `init_shm_region` at
///   boot/reboot while the peer obeys the `magic == 0` quiesce protocol.
/// - Any [`SpscSlotRing`](crate::ring::SpscSlotRing) or [`ByteLogRing`](crate::ring::ByteLogRing)
///   handle obtained from an earlier `from_raw` call must be discarded and re-attached from the
///   newly written header after a re-init, because ring offsets, slot counts, strides, and log
///   capacity may have changed.
pub unsafe fn init_shm_region(
    base: *mut u8,
    region_len: usize,
    cfg: &ShmLayoutConfig,
    banner: &[u8],
) -> Result<u32, ShmError> {
    if base.is_null() {
        return Err(ShmError::NullPointer);
    }
    if !(base as usize).is_multiple_of(core::mem::align_of::<DoraRtosShmHeader>()) {
        return Err(ShmError::UnalignedPointer);
    }

    let layout = compute_shm_layout(cfg)?;
    if region_len < layout.total_size as usize {
        return Err(ShmError::BufferTooSmall);
    }

    let hdr_ptr = base.cast::<DoraRtosShmHeader>();
    // SAFETY: `base` is non-null, 8-byte aligned, and spans at least `layout.total_size >= 128`.
    let prev_magic =
        u32::from_le(unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*hdr_ptr).magic)) });
    let prev_epoch = if prev_magic == SHM_MAGIC {
        // SAFETY: `rtos_boot_epoch` lies within the validated 128-byte header.
        u32::from_le(unsafe {
            core::ptr::read_volatile(core::ptr::addr_of!((*hdr_ptr).rtos_boot_epoch))
        })
    } else {
        0
    };
    let next_epoch = if prev_epoch == u32::MAX {
        1
    } else {
        prev_epoch + 1
    };

    // Publish magic=0 first so an observing Linux peer enters PeerRebooting before rings are wiped.
    // SAFETY: `magic` is at offset 0 of the 128-byte header.
    unsafe { core::ptr::write_volatile(core::ptr::addr_of_mut!((*hdr_ptr).magic), 0u32) };
    fence(Ordering::SeqCst);

    // Zero bytes [4..layout.total_size] (header fields, SPSC control blocks, slots, log ring).
    // SAFETY: `region_len >= layout.total_size` and `layout.total_size >= 128`.
    unsafe { shm_zero(base.add(4), (layout.total_size as usize) - 4) };

    let mut banner_buf = [0u8; 40];
    let copy_len = banner.len().min(banner_buf.len() - 1);
    for (dst, &src) in banner_buf[..copy_len].iter_mut().zip(&banner[..copy_len]) {
        if src == 0 {
            break;
        }
        *dst = src;
    }

    let hdr = DoraRtosShmHeader {
        magic: 0,
        version: SHM_VERSION,
        region_size: layout.total_size,
        flags: 0,
        tx_ring_offset: layout.tx_ring_offset,
        tx_slot_count: cfg.tx_slot_count,
        tx_slot_stride: cfg.tx_slot_stride,
        rx_ring_offset: layout.rx_ring_offset,
        rx_slot_count: cfg.rx_slot_count,
        rx_slot_stride: cfg.rx_slot_stride,
        log_ring_offset: layout.log_ring_offset,
        log_ring_capacity: cfg.log_ring_capacity,
        rtos_state: 0,
        rtos_boot_epoch: next_epoch,
        rtos_ticks: 0,
        heartbeat_ts_ns: 0,
        tick_jitter_min_ns: 0,
        tick_jitter_max_ns: 0,
        tick_jitter_last_ns: 0,
        reserved0: 0,
        banner: banner_buf,
    };

    let hdr_bytes = hdr.to_le_bytes();
    // SAFETY: `base.add(4)` starts bytes [4..128] of the SHM header.
    unsafe { shm_copy_to(base.add(4), &hdr_bytes[4..]) };
    fence(Ordering::SeqCst);

    // Publish SHM_MAGIC last so Linux sees complete geometry and updated epoch.
    // SAFETY: `base` is 8-byte aligned (therefore 4-byte aligned) for `magic` write.
    unsafe { core::ptr::write_volatile(base.cast::<u32>(), SHM_MAGIC.to_le()) };
    fence(Ordering::SeqCst);

    Ok(next_epoch)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[repr(C, align(64))]
    struct AlignedRegion<const N: usize>([u8; N]);

    #[test]
    fn shm_header_exact_128_bytes_and_offsets() {
        assert_eq!(core::mem::size_of::<DoraRtosShmHeader>(), 128);
        assert_eq!(
            core::mem::offset_of!(DoraRtosShmHeader, tx_ring_offset),
            0x10
        );
        assert_eq!(
            core::mem::offset_of!(DoraRtosShmHeader, rx_ring_offset),
            0x1C
        );
        assert_eq!(
            core::mem::offset_of!(DoraRtosShmHeader, log_ring_offset),
            0x28
        );
        assert_eq!(core::mem::offset_of!(DoraRtosShmHeader, rtos_state), 0x30);
        assert_eq!(
            core::mem::offset_of!(DoraRtosShmHeader, rtos_boot_epoch),
            0x34
        );
        assert_eq!(core::mem::offset_of!(DoraRtosShmHeader, rtos_ticks), 0x38);
        assert_eq!(
            core::mem::offset_of!(DoraRtosShmHeader, heartbeat_ts_ns),
            0x40
        );
        assert_eq!(core::mem::offset_of!(DoraRtosShmHeader, banner), 0x58);
    }

    #[test]
    fn shm_cold_boot_increments_epoch() {
        let mut region = AlignedRegion([0xFFu8; 128 * 1024]);
        let cfg = ShmLayoutConfig::default();

        let epoch1 = unsafe {
            init_shm_region(
                region.0.as_mut_ptr(),
                region.0.len(),
                &cfg,
                b"FreeRTOS-11.1-test",
            )
        }
        .expect("first cold boot");
        assert_eq!(epoch1, 1);

        let hdr1 = unsafe { &*(region.0.as_ptr() as *const DoraRtosShmHeader) };
        assert_eq!(hdr1.magic, SHM_MAGIC);
        assert_eq!(hdr1.version, SHM_VERSION);
        assert_eq!(hdr1.rtos_boot_epoch, 1);
        assert!(hdr1.banner.starts_with(b"FreeRTOS-11.1-test\0"));
        validate_shm_header(hdr1, region.0.len()).expect("valid initialized header");

        // Header roundtrips identically through to_le_bytes/from_le_bytes
        assert_eq!(DoraRtosShmHeader::from_le_bytes(hdr1.to_le_bytes()), *hdr1);

        // Dirty tx control block before simulated reboot to prove reboot wipes rings
        let tx_ctrl = unsafe {
            &mut *(region.0.as_mut_ptr().add(hdr1.tx_ring_offset as usize) as *mut SpscControlBlock)
        };
        tx_ctrl.head.store(123, Ordering::Relaxed);
        tx_ctrl.drops.store(9, Ordering::Relaxed);

        let epoch2 = unsafe {
            init_shm_region(
                region.0.as_mut_ptr(),
                region.0.len(),
                &cfg,
                b"FreeRTOS-11.1-reboot",
            )
        }
        .expect("second cold boot");
        assert_eq!(epoch2, 2);

        let hdr2 = unsafe { &*(region.0.as_ptr() as *const DoraRtosShmHeader) };
        assert_eq!(hdr2.magic, SHM_MAGIC);
        assert_eq!(hdr2.rtos_boot_epoch, 2);
        assert!(hdr2.banner.starts_with(b"FreeRTOS-11.1-reboot\0"));
        validate_shm_header(hdr2, region.0.len()).expect("valid rebooted header");

        let tx_ctrl_after = unsafe {
            &*(region.0.as_ptr().add(hdr2.tx_ring_offset as usize) as *const SpscControlBlock)
        };
        assert_eq!(tx_ctrl_after.head.load(Ordering::Relaxed), 0);
        assert_eq!(tx_ctrl_after.drops.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn validate_shm_header_rejects_bad_geometry() {
        let mut region = AlignedRegion([0u8; 128 * 1024]);
        let cfg = ShmLayoutConfig::default();
        unsafe { init_shm_region(region.0.as_mut_ptr(), region.0.len(), &cfg, b"test") }
            .expect("init");
        let valid = unsafe { *(region.0.as_ptr() as *const DoraRtosShmHeader) };
        let mapped = region.0.len();

        assert_eq!(
            validate_shm_header(&valid, 64),
            Err(ShmError::BufferTooSmall)
        );

        let mut h = valid;
        h.magic = 0;
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::InvalidMagic(0))
        );

        h = valid;
        h.version = 99;
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::UnsupportedVersion(99))
        );

        h = valid;
        h.tx_slot_count = 3;
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::InvalidSlotCount(3))
        );

        h = valid;
        h.rx_slot_stride = 24;
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::InvalidSlotStride(24))
        );

        h = valid;
        h.tx_slot_stride = 28; // >= 26, but not 8-byte aligned
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::InvalidSlotStride(28))
        );

        h = valid;
        h.log_ring_capacity = 1000;
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::InvalidLogCapacity(1000))
        );

        h = valid;
        h.tx_ring_offset = 132;
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::UnalignedOffset(132))
        );

        h = valid;
        h.tx_ring_offset = 64; // overlaps 128B header
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::OverlappingRegions)
        );

        h = valid;
        h.rx_ring_offset = valid.tx_ring_offset + 64; // overlaps tx slots
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::OverlappingRegions)
        );

        h = valid;
        h.tx_ring_offset = u32::MAX - 63; // overflow on +64 + slots
        assert_eq!(
            validate_shm_header(&h, mapped),
            Err(ShmError::ArithmeticOverflow)
        );

        h = valid;
        assert_eq!(
            validate_shm_header(&h, valid.region_size as usize - 1),
            Err(ShmError::InvalidRegionSize)
        );

        h = valid;
        h.log_ring_offset = valid.region_size; // out of region_size bounds
        assert_eq!(validate_shm_header(&h, mapped), Err(ShmError::OutOfBounds));
    }

    #[test]
    fn shm_layout_aligns_non_64b_slot_totals_and_truncates_long_banner() {
        let cfg = ShmLayoutConfig {
            tx_slot_count: 4,
            tx_slot_stride: 40, // 4 * 40 = 160 (not 64B multiple)
            rx_slot_count: 4,
            rx_slot_stride: 40,
            log_ring_capacity: 64,
        };
        let layout = compute_shm_layout(&cfg).expect("layout");
        assert_eq!(layout.tx_ring_offset % 64, 0);
        assert_eq!(layout.rx_ring_offset % 64, 0);
        assert_eq!(layout.log_ring_offset % 64, 0);

        let mut region = AlignedRegion([0u8; 4096]);
        let long_banner = [b'X'; 50];
        let epoch =
            unsafe { init_shm_region(region.0.as_mut_ptr(), region.0.len(), &cfg, &long_banner) }
                .expect("init");
        assert_eq!(epoch, 1);

        let hdr = unsafe { &*(region.0.as_ptr() as *const DoraRtosShmHeader) };
        assert_eq!(hdr.banner[39], 0);
        assert!(hdr.banner[..39].iter().all(|&b| b == b'X'));
        validate_shm_header(hdr, region.0.len()).expect("valid non-64B-multiple layout");
    }
}
