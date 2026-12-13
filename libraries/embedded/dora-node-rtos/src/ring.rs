//! Lock-free SPSC fixed-slot ring, byte log ring, and aligned volatile SHM copy helpers.

use core::sync::atomic::{AtomicU32, Ordering, fence};

pub use crate::shm::ShmError;

const SLOT_LEN_PREFIX_BYTES: usize = 4;

/// Error returned by [`SpscSlotRing::try_pop`] when a slot cannot be delivered
/// and has been skipped (`tail` advanced) to keep the ring from stalling.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RingPopError {
    /// Slot payload length (`usize`) exceeded the caller's output slice; slot was skipped.
    BufferTooSmall(usize),
    /// Slot payload length (`usize`) exceeded `max_frame_bytes()`; slot was skipped.
    CorruptLength(usize),
}

impl core::fmt::Display for RingPopError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::BufferTooSmall(len) => {
                write!(f, "ring slot length {len} exceeds caller output buffer")
            }
            Self::CorruptLength(len) => {
                write!(f, "ring slot length {len} exceeds slot capacity")
            }
        }
    }
}

impl core::error::Error for RingPopError {}

/// Copies `src` into shared memory `dst` using 4-byte aligned volatile writes
/// with byte-wise prefix/tail handling for odd lengths and unaligned offsets.
///
/// # Safety
/// - `dst` must be valid for writes of `src.len()` bytes within the shared-memory region.
/// - No other handle or reference in the same address space may concurrently read or write
///   any byte in `dst..dst.add(src.len())` while this call runs. Cross-core / cross-process
///   accesses by the remote peer are coordinated by the SPSC/header protocol.
pub unsafe fn shm_copy_to(dst: *mut u8, src: &[u8]) {
    let len = src.len();
    let mut i = 0usize;
    while i < len && !((dst as usize).wrapping_add(i)).is_multiple_of(4) {
        // SAFETY: Caller guarantees `dst` is valid for `src.len()` byte writes and `i < len`.
        unsafe { core::ptr::write_volatile(dst.add(i), src[i]) };
        i += 1;
    }
    while i + 4 <= len {
        let word = u32::from_ne_bytes([src[i], src[i + 1], src[i + 2], src[i + 3]]);
        // SAFETY: `(dst as usize + i)` is 4-byte aligned and `i + 4 <= len`.
        unsafe { core::ptr::write_volatile(dst.add(i).cast::<u32>(), word) };
        i += 4;
    }
    while i < len {
        // SAFETY: `i < len` stays within the valid `src.len()` region at `dst`.
        unsafe { core::ptr::write_volatile(dst.add(i), src[i]) };
        i += 1;
    }
}

/// Copies `dst.len()` bytes from shared memory `src` into `dst` using 4-byte
/// aligned volatile reads with byte-wise prefix/tail handling.
///
/// # Safety
/// - `src` must be valid for reads of `dst.len()` bytes within the shared-memory region.
/// - No other handle or reference in the same address space may concurrently write to any
///   byte in `src..src.add(dst.len())` while this call runs. Cross-core / cross-process
///   accesses by the remote peer are coordinated by the SPSC/header protocol.
pub unsafe fn shm_copy_from(src: *const u8, dst: &mut [u8]) {
    let len = dst.len();
    let mut i = 0usize;
    while i < len && !((src as usize).wrapping_add(i)).is_multiple_of(4) {
        // SAFETY: Caller guarantees `src` is valid for `dst.len()` byte reads and `i < len`.
        dst[i] = unsafe { core::ptr::read_volatile(src.add(i)) };
        i += 1;
    }
    while i + 4 <= len {
        // SAFETY: `(src as usize + i)` is 4-byte aligned and `i + 4 <= len`.
        let word = unsafe { core::ptr::read_volatile(src.add(i).cast::<u32>()) };
        let bytes = word.to_ne_bytes();
        dst[i] = bytes[0];
        dst[i + 1] = bytes[1];
        dst[i + 2] = bytes[2];
        dst[i + 3] = bytes[3];
        i += 4;
    }
    while i < len {
        // SAFETY: `i < len` stays within the valid `dst.len()` region at `src`.
        dst[i] = unsafe { core::ptr::read_volatile(src.add(i)) };
        i += 1;
    }
}

/// Zeroes `len` bytes starting at `dst` using 4-byte aligned volatile writes
/// plus byte-wise prefix/tail handling.
///
/// # Safety
/// `dst` must be valid for writes of `len` bytes.
pub(crate) unsafe fn shm_zero(dst: *mut u8, len: usize) {
    let mut i = 0usize;
    while i < len && !((dst as usize).wrapping_add(i)).is_multiple_of(4) {
        // SAFETY: Caller guarantees `dst` is valid for `len` byte writes and `i < len`.
        unsafe { core::ptr::write_volatile(dst.add(i), 0u8) };
        i += 1;
    }
    while i + 4 <= len {
        // SAFETY: `(dst as usize + i)` is 4-byte aligned and `i + 4 <= len`.
        unsafe { core::ptr::write_volatile(dst.add(i).cast::<u32>(), 0u32) };
        i += 4;
    }
    while i < len {
        // SAFETY: `i < len` stays within the valid `len` region at `dst`.
        unsafe { core::ptr::write_volatile(dst.add(i), 0u8) };
        i += 1;
    }
}

#[repr(C, align(64))]
#[derive(Debug)]
pub struct SpscControlBlock {
    pub head: AtomicU32,
    pub tail: AtomicU32,
    pub drops: AtomicU32,
    pub _reserved: [u32; 13],
}

impl SpscControlBlock {
    pub const fn new() -> Self {
        Self {
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            drops: AtomicU32::new(0),
            _reserved: [0; 13],
        }
    }
}

impl Default for SpscControlBlock {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Copy, Clone)]
struct CtrlHandle {
    base: *const u8,
}

impl CtrlHandle {
    fn from_raw(ctrl: *mut SpscControlBlock) -> Result<Self, ShmError> {
        if ctrl.is_null() {
            return Err(ShmError::NullPointer);
        }
        if !(ctrl as usize).is_multiple_of(core::mem::align_of::<AtomicU32>()) {
            return Err(ShmError::UnalignedPointer);
        }
        const {
            assert!(core::mem::offset_of!(SpscControlBlock, head) == 0);
            assert!(core::mem::offset_of!(SpscControlBlock, tail) == 4);
            assert!(core::mem::offset_of!(SpscControlBlock, drops) == 8);
        }
        Ok(Self {
            base: ctrl.cast::<u8>(),
        })
    }

    #[inline]
    fn head(&self) -> &AtomicU32 {
        // SAFETY: `base` is non-null, 4-byte aligned, and points to a valid control block.
        unsafe { &*self.base.cast::<AtomicU32>() }
    }

    #[inline]
    fn tail(&self) -> &AtomicU32 {
        // SAFETY: `tail` sits at byte offset 4 (4-byte aligned) in SpscControlBlock.
        unsafe { &*self.base.add(4).cast::<AtomicU32>() }
    }

    #[inline]
    fn drops(&self) -> &AtomicU32 {
        // SAFETY: `drops` sits at byte offset 8 (4-byte aligned) in SpscControlBlock.
        unsafe { &*self.base.add(8).cast::<AtomicU32>() }
    }

    #[inline]
    fn record_drop(&self, count: u32) {
        // `drops` is updated solely by the single SPSC producer; use plain single-copy
        // load/store (LDR/STR) rather than RMW fetch_add, which can fault on ARM64
        // Device-nGnRnE / Normal-NC SHM mappings without a global exclusive monitor.
        let drops = self.drops();
        drops.store(
            drops.load(Ordering::Relaxed).wrapping_add(count),
            Ordering::Relaxed,
        );
    }
}

/// Lock-free single-producer/single-consumer fixed-slot ring over shared memory.
///
/// Each slot stores a 4-byte little-endian `u32` frame length followed by the
/// raw frame bytes at offset `+4`.
///
/// `SpscSlotRing` is `Send` (a dedicated handle may be moved to a producer or
/// consumer thread) and intentionally `!Sync`: mutating operations require
/// `&mut self`, preventing a single handle from being shared across multiple
/// threads via `&SpscSlotRing`.
pub struct SpscSlotRing {
    ctrl: CtrlHandle,
    slots_base: *mut u8,
    slot_count: u32,
    slot_stride: u32,
}

// SAFETY: `SpscSlotRing` coordinates producer and consumer via an atomic SPSC
// protocol over shared memory, and mutating methods (`try_push`, `try_pop`)
// require `&mut self`. Moving a handle across threads is sound; `!Sync` is
// preserved intentionally (via raw pointers) so one handle cannot be shared
// concurrently across threads via `&SpscSlotRing`.
unsafe impl Send for SpscSlotRing {}

impl SpscSlotRing {
    /// Attaches to an initialized SPSC fixed-slot ring in shared memory.
    ///
    /// # Safety
    /// - `ctrl` must point to a valid, initialized `SpscControlBlock` and
    ///   `slots_base` must point to at least `slot_count * slot_stride` bytes
    ///   for the lifetime of this handle (remaining valid for concurrent peer
    ///   shared-memory accesses).
    /// - Across all live handles (including external C/RTOS peers) referencing
    ///   the same underlying control block and slot buffer, at most one producer
    ///   (calling `try_push`) and at most one consumer (calling `try_pop`) may
    ///   exist concurrently for the lifetime of the ring.
    pub unsafe fn from_raw(
        ctrl: *mut SpscControlBlock,
        slots_base: *mut u8,
        slot_count: u32,
        slot_stride: u32,
    ) -> Result<Self, ShmError> {
        let ctrl_handle = CtrlHandle::from_raw(ctrl)?;
        if slots_base.is_null() {
            return Err(ShmError::NullPointer);
        }
        if !(slots_base as usize).is_multiple_of(4) {
            return Err(ShmError::UnalignedPointer);
        }
        if slot_count == 0 || !slot_count.is_power_of_two() {
            return Err(ShmError::InvalidSlotCount(slot_count));
        }
        if slot_stride < 8 || !slot_stride.is_multiple_of(4) {
            return Err(ShmError::InvalidSlotStride(slot_stride));
        }
        let total_bytes = (slot_count as usize)
            .checked_mul(slot_stride as usize)
            .ok_or(ShmError::ArithmeticOverflow)?;
        if total_bytes > isize::MAX as usize {
            return Err(ShmError::ArithmeticOverflow);
        }

        Ok(Self {
            ctrl: ctrl_handle,
            slots_base,
            slot_count,
            slot_stride,
        })
    }

    pub fn max_frame_bytes(&self) -> usize {
        (self.slot_stride as usize) - SLOT_LEN_PREFIX_BYTES
    }

    pub fn try_push(&mut self, frame: &[u8]) -> bool {
        let head = self.ctrl.head().load(Ordering::Relaxed);
        let tail = self.ctrl.tail().load(Ordering::Acquire);

        if head.wrapping_sub(tail) >= self.slot_count || frame.len() > self.max_frame_bytes() {
            self.ctrl.record_drop(1);
            return false;
        }

        let slot_idx = (head & (self.slot_count - 1)) as usize;
        // SAFETY: `slot_idx < slot_count` and `slot_count * slot_stride <= isize::MAX`.
        let slot_ptr = unsafe { self.slots_base.add(slot_idx * self.slot_stride as usize) };
        let len_le = (frame.len() as u32).to_le();
        // SAFETY: `slot_ptr` is 4-byte aligned and starts a valid `slot_stride`-byte slot.
        unsafe { core::ptr::write_volatile(slot_ptr.cast::<u32>(), len_le) };
        // SAFETY: `slot_ptr.add(4)` has at least `max_frame_bytes() >= frame.len()` bytes.
        unsafe { shm_copy_to(slot_ptr.add(SLOT_LEN_PREFIX_BYTES), frame) };

        fence(Ordering::SeqCst);
        self.ctrl
            .head()
            .store(head.wrapping_add(1), Ordering::Release);
        true
    }

    pub fn try_pop(&mut self, out: &mut [u8]) -> Result<Option<usize>, RingPopError> {
        let tail = self.ctrl.tail().load(Ordering::Relaxed);
        let head = self.ctrl.head().load(Ordering::Acquire);
        let avail = head.wrapping_sub(tail);
        if avail == 0 {
            return Ok(None);
        }
        if avail > self.slot_count {
            // Corrupted/stale peer indices: resync tail to head rather than reading stale/corrupt slots.
            fence(Ordering::SeqCst);
            self.ctrl.tail().store(head, Ordering::Release);
            return Ok(None);
        }

        fence(Ordering::SeqCst);
        let slot_idx = (tail & (self.slot_count - 1)) as usize;
        // SAFETY: `slot_idx < slot_count` and `slot_count * slot_stride <= isize::MAX`.
        let slot_ptr = unsafe { self.slots_base.add(slot_idx * self.slot_stride as usize) };
        // SAFETY: `slot_ptr` is 4-byte aligned and starts a valid `slot_stride`-byte slot.
        let frame_len =
            u32::from_le(unsafe { core::ptr::read_volatile(slot_ptr.cast::<u32>()) }) as usize;

        if frame_len > self.max_frame_bytes() {
            // Skip corrupted slot length so the ring cannot wedge permanently.
            fence(Ordering::SeqCst);
            self.ctrl
                .tail()
                .store(tail.wrapping_add(1), Ordering::Release);
            return Err(RingPopError::CorruptLength(frame_len));
        }
        if frame_len > out.len() {
            // Skip oversized slot so a smaller output buffer cannot stall the ring forever.
            fence(Ordering::SeqCst);
            self.ctrl
                .tail()
                .store(tail.wrapping_add(1), Ordering::Release);
            return Err(RingPopError::BufferTooSmall(frame_len));
        }

        // SAFETY: `frame_len <= max_frame_bytes()` and `frame_len <= out.len()`.
        unsafe { shm_copy_from(slot_ptr.add(SLOT_LEN_PREFIX_BYTES), &mut out[..frame_len]) };
        fence(Ordering::SeqCst);
        self.ctrl
            .tail()
            .store(tail.wrapping_add(1), Ordering::Release);
        Ok(Some(frame_len))
    }

    pub fn drops(&self) -> u32 {
        self.ctrl.drops().load(Ordering::Relaxed)
    }
}

/// Lock-free single-producer/single-consumer circular byte log ring.
///
/// `ByteLogRing` is `Send` (a dedicated handle may be moved to a writer or
/// drainer thread) and intentionally `!Sync`: mutating operations require
/// `&mut self`, preventing a single handle from being shared across multiple
/// threads via `&ByteLogRing`.
pub struct ByteLogRing {
    ctrl: CtrlHandle,
    buf_base: *mut u8,
    capacity: u32,
}

// SAFETY: `ByteLogRing` coordinates writer and drainer via an atomic SPSC
// protocol over shared memory, and mutating methods (`write`, `drain`) require
// `&mut self`. Moving a handle across threads is sound; `!Sync` is preserved
// intentionally (via raw pointers) so one handle cannot be shared concurrently
// across threads via `&ByteLogRing`.
unsafe impl Send for ByteLogRing {}

impl ByteLogRing {
    /// Attaches to an initialized byte-stream log ring in shared memory.
    ///
    /// # Safety
    /// - `ctrl` must point to a valid, initialized `SpscControlBlock` and
    ///   `buf_base` must point to at least `capacity` bytes for the lifetime of
    ///   this handle (remaining valid for concurrent peer shared-memory accesses).
    /// - Across all live handles (including external C/RTOS peers) referencing
    ///   the same underlying control block and ring buffer, at most one producer
    ///   (calling `write`) and at most one consumer (calling `drain`) may exist
    ///   concurrently for the lifetime of the ring.
    pub unsafe fn from_raw(
        ctrl: *mut SpscControlBlock,
        buf_base: *mut u8,
        capacity: u32,
    ) -> Result<Self, ShmError> {
        let ctrl_handle = CtrlHandle::from_raw(ctrl)?;
        if buf_base.is_null() {
            return Err(ShmError::NullPointer);
        }
        if capacity == 0 || !capacity.is_power_of_two() {
            return Err(ShmError::InvalidLogCapacity(capacity));
        }
        if (capacity as usize) > isize::MAX as usize {
            return Err(ShmError::ArithmeticOverflow);
        }

        Ok(Self {
            ctrl: ctrl_handle,
            buf_base,
            capacity,
        })
    }

    pub fn write(&mut self, msg: &[u8]) -> usize {
        if msg.is_empty() {
            return 0;
        }
        let head = self.ctrl.head().load(Ordering::Relaxed);
        let tail = self.ctrl.tail().load(Ordering::Acquire);
        let used = head.wrapping_sub(tail);
        let free = self.capacity.saturating_sub(used) as usize;
        let to_write = msg.len().min(free);
        let dropped = msg.len() - to_write;

        if to_write > 0 {
            let (start, first, second) = split_ring_chunks(head, self.capacity, to_write);
            // SAFETY: `start + first <= capacity`, `first <= to_write <= msg.len()`.
            unsafe { shm_copy_to(self.buf_base.add(start), &msg[..first]) };
            if second > 0 {
                // SAFETY: `second <= capacity` wraps from index 0.
                unsafe { shm_copy_to(self.buf_base, &msg[first..to_write]) };
            }
            fence(Ordering::SeqCst);
            self.ctrl
                .head()
                .store(head.wrapping_add(to_write as u32), Ordering::Release);
        }

        if dropped > 0 {
            let delta = u32::try_from(dropped).unwrap_or(u32::MAX);
            self.ctrl.record_drop(delta);
        }

        to_write
    }

    pub fn drain(&mut self, out: &mut [u8]) -> usize {
        if out.is_empty() {
            return 0;
        }
        let tail = self.ctrl.tail().load(Ordering::Relaxed);
        let head = self.ctrl.head().load(Ordering::Acquire);
        let raw_avail = head.wrapping_sub(tail);
        if raw_avail > self.capacity {
            // Corrupted index distance: resync tail to head rather than reading out of bounds.
            fence(Ordering::SeqCst);
            self.ctrl.tail().store(head, Ordering::Release);
            return 0;
        }
        let to_read = out.len().min(raw_avail as usize);
        if to_read == 0 {
            return 0;
        }

        fence(Ordering::SeqCst);
        let (start, first, second) = split_ring_chunks(tail, self.capacity, to_read);
        // SAFETY: `start + first <= capacity` and `first <= to_read <= out.len()`.
        unsafe { shm_copy_from(self.buf_base.add(start), &mut out[..first]) };
        if second > 0 {
            // SAFETY: `second <= capacity` wraps from index 0.
            unsafe { shm_copy_from(self.buf_base, &mut out[first..to_read]) };
        }
        fence(Ordering::SeqCst);
        self.ctrl
            .tail()
            .store(tail.wrapping_add(to_read as u32), Ordering::Release);

        to_read
    }

    pub fn drops(&self) -> u32 {
        self.ctrl.drops().load(Ordering::Relaxed)
    }
}

fn split_ring_chunks(index: u32, capacity: u32, count: usize) -> (usize, usize, usize) {
    let start = (index & (capacity - 1)) as usize;
    let to_end = (capacity as usize) - start;
    let first = count.min(to_end);
    let second = count - first;
    (start, first, second)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::sync::atomic::Ordering;
    use std::vec;

    #[repr(C, align(64))]
    struct AlignedBytes<const N: usize>([u8; N]);

    #[test]
    fn ring_types_are_send() {
        // SpscSlotRing and ByteLogRing are intentionally !Sync (via raw pointers)
        // so one handle cannot be shared via &self; separate handles are Send.
        const fn assert_send<T: Send>() {}
        const {
            assert_send::<SpscSlotRing>();
            assert_send::<ByteLogRing>();
        }
    }

    #[test]
    fn spsc_control_block_is_64_bytes() {
        assert_eq!(core::mem::size_of::<SpscControlBlock>(), 64);
        assert_eq!(core::mem::align_of::<SpscControlBlock>(), 64);
    }

    #[test]
    fn shm_copy_odd_lengths_and_unaligned_ptrs() {
        let mut backing = AlignedBytes([0xA5u8; 128]);
        for offset in 0..4usize {
            for len in [0usize, 1, 2, 3, 4, 5, 7, 17, 31, 64] {
                backing.0.fill(0xA5);
                let src: std::vec::Vec<u8> = (0..len)
                    .map(|i| (i as u8).wrapping_mul(7).wrapping_add(3))
                    .collect();
                let start = 16 + offset;
                unsafe { shm_copy_to(backing.0.as_mut_ptr().add(start), &src) };
                // Guard bytes untouched
                assert_eq!(backing.0[start - 1], 0xA5);
                assert_eq!(backing.0[start + len], 0xA5);

                let mut out = vec![0u8; len];
                unsafe { shm_copy_from(backing.0.as_ptr().add(start), &mut out) };
                assert_eq!(out, src);
            }
        }
    }

    #[test]
    fn spsc_ring_wraparound_u32_max_and_odd_lengths() {
        let mut ctrl = SpscControlBlock::new();
        ctrl.head.store(u32::MAX - 2, Ordering::Relaxed);
        ctrl.tail.store(u32::MAX - 2, Ordering::Relaxed);
        let mut slots = AlignedBytes([0u8; 4 * 64]);

        let mut ring = unsafe { SpscSlotRing::from_raw(&mut ctrl, slots.0.as_mut_ptr(), 4, 64) }
            .expect("valid ring");

        let lengths = [1usize, 3, 17, 31, 1, 3, 17, 31, 5, 19];
        let mut out = [0u8; 64];
        for (idx, &len) in lengths.iter().enumerate() {
            let payload: std::vec::Vec<u8> = (0..len)
                .map(|b| (idx as u8).wrapping_add(b as u8))
                .collect();
            assert!(ring.try_push(&payload));
            let n = ring
                .try_pop(&mut out)
                .expect("pop ok")
                .expect("frame should be available");
            assert_eq!(n, len);
            assert_eq!(&out[..n], payload.as_slice());
        }
        assert_eq!(ring.try_pop(&mut out), Ok(None));

        // Fill all 4 slots, 5th push must drop and increment drops()
        for i in 0..4u8 {
            assert!(ring.try_push(&[i; 5]));
        }
        assert!(!ring.try_push(&[0xFF; 5]));
        assert_eq!(ring.drops(), 1);
        for i in 0..4u8 {
            let n = ring.try_pop(&mut out).expect("pop ok").expect("FIFO item");
            assert_eq!(n, 5);
            assert_eq!(&out[..5], &[i; 5]);
        }
    }

    #[test]
    fn spsc_ring_multithreaded_stress() {
        let mut ctrl = SpscControlBlock::new();
        let mut slots = AlignedBytes([0u8; 64 * 64]);
        let ctrl_ptr = core::ptr::addr_of_mut!(ctrl);
        let slots_ptr = slots.0.as_mut_ptr();
        // SAFETY: Separate producer and consumer handles reference the same ring
        // and uphold the SPSC invariant (at most one producer and one consumer).
        let mut producer = unsafe { SpscSlotRing::from_raw(ctrl_ptr, slots_ptr, 64, 64) }
            .expect("valid producer ring");
        let mut consumer = unsafe { SpscSlotRing::from_raw(ctrl_ptr, slots_ptr, 64, 64) }
            .expect("valid consumer ring");

        const COUNT: u32 = 100_000;
        let (retries, drops) = std::thread::scope(|s| {
            let p = s.spawn(move || {
                let mut push_failures = 0u32;
                for seq in 0..COUNT {
                    let len = 4 + (seq as usize % 29);
                    let mut frame = [0u8; 36];
                    frame[..4].copy_from_slice(&seq.to_le_bytes());
                    for (i, b) in frame[4..len].iter_mut().enumerate() {
                        *b = (seq.wrapping_add(i as u32) & 0xFF) as u8;
                    }
                    while !producer.try_push(&frame[..len]) {
                        push_failures += 1;
                        std::hint::spin_loop();
                    }
                }
                push_failures
            });

            let c = s.spawn(move || {
                let mut out = [0u8; 64];
                for seq in 0..COUNT {
                    let n = loop {
                        if let Ok(Some(n)) = consumer.try_pop(&mut out) {
                            break n;
                        }
                        std::hint::spin_loop();
                    };
                    let expected_len = 4 + (seq as usize % 29);
                    assert_eq!(n, expected_len);
                    let got_seq = u32::from_le_bytes([out[0], out[1], out[2], out[3]]);
                    assert_eq!(got_seq, seq);
                    for (i, &b) in out[4..n].iter().enumerate() {
                        assert_eq!(b, (seq.wrapping_add(i as u32) & 0xFF) as u8);
                    }
                }
                consumer
            });

            let retries = p.join().expect("producer thread panicked");
            let consumer = c.join().expect("consumer thread panicked");
            (retries, consumer.drops())
        });
        assert_eq!(drops, retries);
    }

    #[test]
    fn log_ring_wrap_and_overflow_drops() {
        let mut ctrl = SpscControlBlock::new();
        let mut buf = AlignedBytes([0u8; 16]);
        let mut log = unsafe { ByteLogRing::from_raw(&mut ctrl, buf.0.as_mut_ptr(), 16) }
            .expect("valid log ring");

        assert_eq!(log.write(b"0123456789"), 10);
        let mut out = [0u8; 32];
        assert_eq!(log.drain(&mut out[..6]), 6);
        assert_eq!(&out[..6], b"012345");

        // 4 bytes remain ("6789"), 12 bytes free -> write 12 bytes wraps around 16-byte buffer
        assert_eq!(log.write(b"abcdefghijkl"), 12);
        assert_eq!(log.drops(), 0);

        // Overflow while full increments drops()
        assert_eq!(log.write(b"XYZ"), 0);
        assert_eq!(log.drops(), 3);

        assert_eq!(log.drain(&mut out), 16);
        assert_eq!(&out[..16], b"6789abcdefghijkl");
        assert_eq!(log.drain(&mut out), 0);

        // Also test wrap across u32::MAX index boundary
        ctrl.head.store(u32::MAX - 3, Ordering::Relaxed);
        ctrl.tail.store(u32::MAX - 3, Ordering::Relaxed);
        assert_eq!(log.write(b"wrap_u32_boundary"), 16);
        assert_eq!(log.drops(), 4);
        assert_eq!(log.drain(&mut out), 16);
        assert_eq!(&out[..16], b"wrap_u32_boundar");
    }

    #[test]
    fn ring_from_raw_rejects_invalid_inputs() {
        let mut ctrl = SpscControlBlock::new();
        let mut slots = AlignedBytes([0u8; 256]);
        unsafe {
            assert_eq!(
                SpscSlotRing::from_raw(core::ptr::null_mut(), slots.0.as_mut_ptr(), 4, 64).err(),
                Some(ShmError::NullPointer)
            );
            assert_eq!(
                SpscSlotRing::from_raw(&mut ctrl, core::ptr::null_mut(), 4, 64).err(),
                Some(ShmError::NullPointer)
            );
            assert_eq!(
                SpscSlotRing::from_raw(&mut ctrl, slots.0.as_mut_ptr(), 3, 64).err(),
                Some(ShmError::InvalidSlotCount(3))
            );
            assert_eq!(
                SpscSlotRing::from_raw(&mut ctrl, slots.0.as_mut_ptr(), 4, 6).err(),
                Some(ShmError::InvalidSlotStride(6))
            );
            assert_eq!(
                ByteLogRing::from_raw(&mut ctrl, slots.0.as_mut_ptr(), 12).err(),
                Some(ShmError::InvalidLogCapacity(12))
            );
            assert_eq!(
                SpscSlotRing::from_raw(
                    slots.0.as_mut_ptr().add(1).cast::<SpscControlBlock>(),
                    slots.0.as_mut_ptr(),
                    4,
                    64,
                )
                .err(),
                Some(ShmError::UnalignedPointer)
            );
            assert_eq!(
                SpscSlotRing::from_raw(&mut ctrl, slots.0.as_mut_ptr().add(1), 4, 64).err(),
                Some(ShmError::UnalignedPointer)
            );
        }
    }

    #[test]
    fn ring_safety_guards_oversized_and_corrupt_len() {
        let mut ctrl = SpscControlBlock::new();
        let mut slots = AlignedBytes([0u8; 4 * 32]);
        let mut ring = unsafe { SpscSlotRing::from_raw(&mut ctrl, slots.0.as_mut_ptr(), 4, 32) }
            .expect("valid ring");
        assert_eq!(ring.max_frame_bytes(), 28);

        // Oversized push drops without corrupting ring
        assert!(!ring.try_push(&[0u8; 29]));
        assert_eq!(ring.drops(), 1);

        // Output slice too small skips oversized slot and delivers the next valid frame (no stall!)
        assert!(ring.try_push(b"hello_world"));
        assert!(ring.try_push(b"next"));
        let mut tiny = [0u8; 4];
        assert_eq!(
            ring.try_pop(&mut tiny),
            Err(RingPopError::BufferTooSmall(11))
        );
        assert_eq!(ring.try_pop(&mut tiny), Ok(Some(4)));
        assert_eq!(&tiny[..4], b"next");

        // Corrupted frame_len in SHM skips slot without out-of-bounds read, then delivers next valid frame
        let mut ok = [0u8; 32];
        let next_slot_idx = (ctrl.tail.load(Ordering::Relaxed) & 3) as usize;
        unsafe {
            core::ptr::write_volatile(
                slots.0.as_mut_ptr().add(next_slot_idx * 32).cast::<u32>(),
                9999u32.to_le(),
            );
        }
        ctrl.head.store(
            ctrl.tail.load(Ordering::Relaxed).wrapping_add(1),
            Ordering::Release,
        );
        assert!(ring.try_push(b"after_corrupt"));
        assert_eq!(
            ring.try_pop(&mut ok),
            Err(RingPopError::CorruptLength(9999))
        );
        assert_eq!(ring.try_pop(&mut ok), Ok(Some(13)));
        assert_eq!(&ok[..13], b"after_corrupt");
        assert_eq!(
            ctrl.head.load(Ordering::Relaxed),
            ctrl.tail.load(Ordering::Relaxed)
        );

        // Corrupted SpscSlotRing head - tail > slot_count resyncs tail = head and recovers cleanly
        ctrl.head.store(100, Ordering::Relaxed);
        ctrl.tail.store(0, Ordering::Relaxed);
        assert_eq!(ring.try_pop(&mut ok), Ok(None));
        assert_eq!(ctrl.tail.load(Ordering::Relaxed), 100);
        // Also across u32::MAX wraparound (tail = u32::MAX - 1, head = 5 -> diff = 7 > 4)
        ctrl.tail.store(u32::MAX - 1, Ordering::Relaxed);
        ctrl.head.store(5, Ordering::Relaxed);
        assert_eq!(ring.try_pop(&mut ok), Ok(None));
        assert_eq!(ctrl.tail.load(Ordering::Relaxed), 5);
        assert!(ring.try_push(b"resynced"));
        assert_eq!(ring.try_pop(&mut ok), Ok(Some(8)));
        assert_eq!(&ok[..8], b"resynced");

        // Corrupted ByteLogRing head/tail delta > capacity safely resyncs without OOB read
        let mut log_ctrl = SpscControlBlock::new();
        let mut log_buf = AlignedBytes([0u8; 16]);
        let mut log = unsafe { ByteLogRing::from_raw(&mut log_ctrl, log_buf.0.as_mut_ptr(), 16) }
            .expect("valid log ring");
        log_ctrl.head.store(100, Ordering::Relaxed);
        log_ctrl.tail.store(0, Ordering::Relaxed);
        assert_eq!(log.drain(&mut ok), 0);
        assert_eq!(log_ctrl.tail.load(Ordering::Relaxed), 100);

        // Single-producer drops counter wraps cleanly across u32::MAX without panicking
        assert_eq!(log.write(&[b'Z'; 16]), 16);
        log_ctrl.drops.store(u32::MAX - 1, Ordering::Relaxed);
        assert_eq!(log.write(b"overflow"), 0);
        assert_eq!(log.drops(), 6);

        ctrl.drops.store(u32::MAX, Ordering::Relaxed);
        assert!(!ring.try_push(&[0u8; 29]));
        assert_eq!(ring.drops(), 0);
    }
}
