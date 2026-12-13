//! Embedded `#![no_std]` node loop dispatching system control ports and user frames.

use crate::ring::RingPopError;
use crate::watchdog::{DoraRtosStateSnapshot, FrameAction, LinkState, WatchdogConfig, WatchdogFsm};
use crate::wire::{
    FLAG_HAS_CRC, FLAG_SAFE_STOP, FrameHeader, HeartbeatPayload, PORT_HEARTBEAT, PORT_SAFE_STOP,
    PORT_STATE_REQ, PORT_STATE_RSP, PORT_USER_BASE, PORT_WATCHDOG_CFG, WatchdogCfgPayload,
    WireError, decode_frame_checked, encode_frame,
};

/// Transport abstraction consumed by [`DoraRtosNode`].
pub trait RtosLink {
    fn try_recv(&mut self, out: &mut [u8]) -> Option<usize>;

    fn try_recv_checked(&mut self, out: &mut [u8]) -> Result<Option<usize>, RingPopError> {
        match self.try_recv(out) {
            Some(n) if n > out.len() => Err(RingPopError::BufferTooSmall(n)),
            other => Ok(other),
        }
    }

    fn try_send(&mut self, frame: &[u8]) -> bool;

    fn write_log(&mut self, _msg: &[u8]) -> usize {
        0
    }

    fn tx_drops(&self) -> u32 {
        0
    }

    fn rx_drops(&self) -> u32 {
        0
    }
}

/// Metadata for a validated, deliverable user-port input frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct UserInput {
    pub port_id: u16,
    pub seq: u32,
    pub flags: u16,
    pub ts_ns: u64,
    pub payload_len: usize,
}

/// Event produced by [`DoraRtosNode::poll_event`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum NodeEvent {
    UserInput(UserInput),
    SafeStop,
}

/// Autonomous RTOS-side node handling control ports `0..=4` and forwarding user ports `>= 16`.
pub struct DoraRtosNode<L: RtosLink, const MAX_FRAME: usize> {
    link: L,
    watchdog: WatchdogFsm,
    tx_seq: u32,
    use_crc: bool,
    require_crc: bool,
    safe_stop_pending: bool,
    rtos_ticks: u64,
    tick_jitter_max_ns: u32,
    io_buf: [u8; MAX_FRAME],
}

impl<L: RtosLink, const MAX_FRAME: usize> DoraRtosNode<L, MAX_FRAME> {
    pub fn new(link: L, cfg: WatchdogConfig) -> Self {
        Self {
            link,
            watchdog: WatchdogFsm::new(cfg),
            tx_seq: 1,
            use_crc: true,
            require_crc: true,
            safe_stop_pending: false,
            rtos_ticks: 0,
            tick_jitter_max_ns: 0,
            io_buf: [0u8; MAX_FRAME],
        }
    }

    pub fn with_crc(mut self, use_crc: bool) -> Self {
        self.use_crc = use_crc;
        self
    }

    pub fn with_require_crc(mut self, require_crc: bool) -> Self {
        self.require_crc = require_crc;
        self
    }

    pub fn set_require_crc(&mut self, require_crc: bool) {
        self.require_crc = require_crc;
    }

    pub fn with_allow_heartbeat_refresh(mut self, allow: bool) -> Self {
        self.watchdog.set_allow_heartbeat_refresh(allow);
        self
    }

    pub fn set_allow_heartbeat_refresh(&mut self, allow: bool) {
        self.watchdog.set_allow_heartbeat_refresh(allow);
    }

    /// Returns `true` if a safe-stop event (explicit `PORT_SAFE_STOP` or watchdog
    /// timeout trip) occurred since the last check, clearing the pending latch.
    pub fn take_safe_stop_triggered(&mut self) -> bool {
        core::mem::take(&mut self.safe_stop_pending)
    }

    /// Polls pending safe-stop triggers and incoming link frames, surfacing
    /// [`NodeEvent::SafeStop`] immediately when triggered and [`NodeEvent::UserInput`]
    /// for deliverable user-port frames.
    pub fn poll_event(&mut self, now_ns: u64, payload_out: &mut [u8]) -> Option<NodeEvent> {
        if self.safe_stop_pending {
            self.safe_stop_pending = false;
            return Some(NodeEvent::SafeStop);
        }
        self.poll_link_events(now_ns, payload_out, true)
    }

    /// Convenience wrapper around [`Self::poll_event`] that returns only deliverable
    /// [`UserInput`] frames. Any `PORT_SAFE_STOP` received while draining is recorded
    /// for [`Self::take_safe_stop_triggered`] (or the next [`Self::poll_event`] call).
    pub fn poll_input(&mut self, now_ns: u64, payload_out: &mut [u8]) -> Option<UserInput> {
        match self.poll_link_events(now_ns, payload_out, false)? {
            NodeEvent::UserInput(input) => Some(input),
            NodeEvent::SafeStop => None,
        }
    }

    fn poll_link_events(
        &mut self,
        now_ns: u64,
        payload_out: &mut [u8],
        yield_safe_stop: bool,
    ) -> Option<NodeEvent> {
        loop {
            let raw_len = match self.link.try_recv_checked(&mut self.io_buf) {
                Ok(Some(n)) => n,
                Ok(None) => return None,
                Err(_) => {
                    self.watchdog.on_bad_len();
                    continue;
                }
            };
            if raw_len > MAX_FRAME {
                self.watchdog.on_bad_len();
                continue;
            }

            let (hdr, payload) =
                match decode_frame_checked(&self.io_buf[..raw_len], self.require_crc) {
                    Ok(decoded) => decoded,
                    Err(WireError::BadCrc { .. } | WireError::MissingCrc) => {
                        self.watchdog.on_bad_crc();
                        continue;
                    }
                    Err(_) => {
                        self.watchdog.on_bad_len();
                        continue;
                    }
                };

            match hdr.port_id {
                PORT_HEARTBEAT => {
                    let Ok(hb) = HeartbeatPayload::decode(payload) else {
                        self.watchdog.on_bad_len();
                        continue;
                    };
                    self.watchdog.on_valid_frame(&hdr, now_ns);
                    self.watchdog.on_heartbeat(hb.host_ts_ns, now_ns);
                    let reply = HeartbeatPayload {
                        host_ts_ns: hb.host_ts_ns,
                        rtos_ts_ns: now_ns,
                    };
                    let _ = self.send_frame_internal(PORT_HEARTBEAT, &reply.to_le_bytes(), now_ns);
                }
                PORT_WATCHDOG_CFG => {
                    let Ok(cfg) = WatchdogCfgPayload::decode(payload) else {
                        self.watchdog.on_bad_len();
                        continue;
                    };
                    self.watchdog.on_valid_frame(&hdr, now_ns);
                    self.watchdog.apply_watchdog_cfg(&cfg);
                }
                PORT_STATE_REQ => {
                    if !payload.is_empty() {
                        self.watchdog.on_bad_len();
                        continue;
                    }
                    self.watchdog.on_valid_frame(&hdr, now_ns);
                    let snap = self.snapshot();
                    let _ = self.send_frame_internal(PORT_STATE_RSP, &snap.to_le_bytes(), now_ns);
                }
                PORT_SAFE_STOP => {
                    self.watchdog.on_valid_frame(&hdr, now_ns);
                    if yield_safe_stop {
                        self.safe_stop_pending = false;
                        return Some(NodeEvent::SafeStop);
                    }
                    self.safe_stop_pending = true;
                }
                p if p < PORT_USER_BASE => {
                    self.watchdog.on_valid_frame(&hdr, now_ns);
                }
                _ => {
                    let payload_len = payload.len();
                    if payload_len > payload_out.len() {
                        self.watchdog.on_bad_len();
                        continue;
                    }
                    if self.watchdog.on_valid_frame(&hdr, now_ns) == FrameAction::DeliverUser {
                        payload_out[..payload_len].copy_from_slice(payload);
                        return Some(NodeEvent::UserInput(UserInput {
                            port_id: hdr.port_id,
                            seq: hdr.seq,
                            flags: hdr.flags,
                            ts_ns: hdr.ts_ns,
                            payload_len,
                        }));
                    }
                }
            }
        }
    }

    pub fn send_output(&mut self, port_id: u16, payload: &[u8], now_ns: u64) -> bool {
        self.send_frame_internal(port_id, payload, now_ns)
    }

    pub fn tick(&mut self, now_ns: u64) -> bool {
        if self.watchdog.tick(now_ns) {
            self.safe_stop_pending = true;
            true
        } else {
            false
        }
    }

    pub fn log(&mut self, msg: &[u8]) {
        let _ = self.link.write_log(msg);
    }

    pub fn watchdog(&self) -> &WatchdogFsm {
        &self.watchdog
    }

    pub fn watchdog_mut(&mut self) -> &mut WatchdogFsm {
        &mut self.watchdog
    }

    pub fn link(&self) -> &L {
        &self.link
    }

    pub fn link_mut(&mut self) -> &mut L {
        &mut self.link
    }

    pub fn into_link(self) -> L {
        self.link
    }

    pub fn set_rtos_metrics(&mut self, rtos_ticks: u64, tick_jitter_max_ns: u32) {
        self.rtos_ticks = rtos_ticks;
        self.tick_jitter_max_ns = tick_jitter_max_ns;
    }

    pub fn snapshot(&self) -> DoraRtosStateSnapshot {
        self.watchdog.snapshot(
            self.rtos_ticks,
            self.tick_jitter_max_ns,
            self.link.tx_drops(),
            self.link.rx_drops(),
        )
    }

    fn send_frame_internal(&mut self, port_id: u16, payload: &[u8], now_ns: u64) -> bool {
        let mut flags = if self.use_crc { FLAG_HAS_CRC } else { 0 };
        if self.watchdog.state() == LinkState::WatchdogSafeStop {
            flags |= FLAG_SAFE_STOP;
        }
        let hdr = FrameHeader::new(port_id, self.tx_seq, 0, flags, now_ns);
        let Ok(total_len) = encode_frame(&hdr, payload, &mut self.io_buf) else {
            return false;
        };
        if self.link.try_send(&self.io_buf[..total_len]) {
            self.tx_seq = self.tx_seq.wrapping_add(1);
            true
        } else {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::watchdog::LinkState;
    use crate::wire::{
        FLAG_HAS_CRC, FLAG_SAFE_STOP, FrameHeader, HeartbeatPayload, PORT_HEARTBEAT,
        PORT_SAFE_STOP, PORT_STATE_REQ, PORT_STATE_RSP, PORT_USER_BASE, PORT_WATCHDOG_CFG,
        WDG_CFG_CLEAR_SAFE_STOP_LATCH, WatchdogCfgPayload, decode_frame, encode_frame,
    };
    use std::collections::VecDeque;
    use std::vec::Vec;

    const MS: u64 = 1_000_000;

    #[derive(Default)]
    struct MockLink {
        rx_queue: VecDeque<Vec<u8>>,
        tx_queue: VecDeque<Vec<u8>>,
        logs: Vec<u8>,
        tx_drops_count: u32,
        rx_drops_count: u32,
        fail_send: bool,
    }

    impl MockLink {
        fn push_rx(&mut self, port_id: u16, seq: u32, flags: u16, ts_ns: u64, payload: &[u8]) {
            let hdr = FrameHeader::new(port_id, seq, 0, FLAG_HAS_CRC | flags, ts_ns);
            let mut buf = [0u8; 256];
            let n = encode_frame(&hdr, payload, &mut buf).expect("encode");
            self.rx_queue.push_back(buf[..n].to_vec());
        }
    }

    impl RtosLink for MockLink {
        fn try_recv(&mut self, out: &mut [u8]) -> Option<usize> {
            let front = self.rx_queue.pop_front()?;
            let n = front.len().min(out.len());
            out[..n].copy_from_slice(&front[..n]);
            Some(n)
        }

        fn try_send(&mut self, frame: &[u8]) -> bool {
            if self.fail_send {
                return false;
            }
            self.tx_queue.push_back(frame.to_vec());
            true
        }

        fn write_log(&mut self, msg: &[u8]) -> usize {
            self.logs.extend_from_slice(msg);
            msg.len()
        }

        fn tx_drops(&self) -> u32 {
            self.tx_drops_count
        }

        fn rx_drops(&self) -> u32 {
            self.rx_drops_count
        }
    }

    #[test]
    fn node_handles_heartbeat_and_state_req_internally() {
        let mut link = MockLink::default();
        let hb = HeartbeatPayload {
            host_ts_ns: 1_000 * MS,
            rtos_ts_ns: 0,
        };
        link.push_rx(PORT_HEARTBEAT, 1, 0, 1_000 * MS, &hb.to_le_bytes());
        link.push_rx(PORT_STATE_REQ, 2, 0, 1_000 * MS, &[]);

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        node.set_rtos_metrics(77, 1250);
        let mut payload_out = [0u8; 128];
        assert_eq!(node.poll_input(500 * MS, &mut payload_out), None);
        assert_eq!(node.watchdog().state(), LinkState::Init);
        assert_eq!(node.watchdog().clock_offset_ns(), 500 * MS as i64);

        let link = node.link_mut();
        assert_eq!(link.tx_queue.len(), 2);

        let f1 = link.tx_queue.pop_front().expect("hb reply");
        let (h1, p1) = decode_frame(&f1).expect("decode hb reply");
        assert_eq!(h1.port_id, PORT_HEARTBEAT);
        assert_eq!(h1.seq, 1);
        assert_eq!(
            HeartbeatPayload::decode(p1).expect("hb payload"),
            HeartbeatPayload {
                host_ts_ns: 1_000 * MS,
                rtos_ts_ns: 500 * MS,
            }
        );

        let f2 = link.tx_queue.pop_front().expect("state rsp");
        let (h2, p2) = decode_frame(&f2).expect("decode state rsp");
        assert_eq!(h2.port_id, PORT_STATE_RSP);
        assert_eq!(h2.seq, 2);
        let snap = DoraRtosStateSnapshot::decode(p2).expect("snapshot payload");
        assert_eq!(snap.link_state, LinkState::Init as u32);
        assert_eq!(snap.valid_frames, 2);
        assert_eq!(snap.rtos_ticks, 77);
        assert_eq!(snap.tick_jitter_max_ns, 1250);
    }

    #[test]
    fn node_delivers_user_frames_sends_outputs_and_trips_watchdog() {
        let mut link = MockLink {
            tx_drops_count: 3,
            rx_drops_count: 4,
            ..Default::default()
        };
        link.push_rx(PORT_USER_BASE, 1, 0, 10 * MS, &[1, 2, 3, 4, 5]);

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        let mut payload_out = [0u8; 64];
        let input = node
            .poll_input(10 * MS, &mut payload_out)
            .expect("user input");
        assert_eq!(input.port_id, PORT_USER_BASE);
        assert_eq!(input.seq, 1);
        assert_eq!(input.payload_len, 5);
        assert_eq!(&payload_out[..5], &[1, 2, 3, 4, 5]);
        assert_eq!(node.watchdog().state(), LinkState::Online);

        assert!(node.send_output(PORT_USER_BASE + 1, &[9, 8, 7], 15 * MS));
        let tx = node.link_mut().tx_queue.pop_front().expect("tx frame");
        let (tx_hdr, tx_payload) = decode_frame(&tx).expect("valid tx frame");
        assert_eq!(tx_hdr.port_id, PORT_USER_BASE + 1);
        assert_eq!(tx_hdr.seq, 1);
        assert_eq!(tx_hdr.flags, FLAG_HAS_CRC);
        assert_eq!(tx_payload, &[9, 8, 7]);

        // Failed try_send does not advance tx_seq
        node.link_mut().fail_send = true;
        assert!(!node.send_output(PORT_USER_BASE + 1, &[1], 16 * MS));
        node.link_mut().fail_send = false;
        assert!(node.send_output(PORT_USER_BASE + 1, &[2], 17 * MS));
        let tx2 = node.link_mut().tx_queue.pop_front().expect("tx2 frame");
        let (tx2_hdr, _) = decode_frame(&tx2).expect("valid tx2 frame");
        assert_eq!(tx2_hdr.seq, 2);

        assert!(node.tick(111 * MS));
        assert_eq!(node.watchdog().state(), LinkState::WatchdogSafeStop);

        node.link_mut().push_rx(PORT_STATE_REQ, 2, 0, 115 * MS, &[]);
        assert_eq!(node.poll_input(115 * MS, &mut payload_out), None);
        let rsp = node.link_mut().tx_queue.pop_front().expect("state rsp");
        let (rsp_hdr, rsp_payload) = decode_frame(&rsp).expect("valid rsp");
        assert_eq!(rsp_hdr.port_id, PORT_STATE_RSP);
        assert_eq!(rsp_hdr.flags, FLAG_HAS_CRC | FLAG_SAFE_STOP);
        let snap = DoraRtosStateSnapshot::decode(rsp_payload).expect("snapshot");
        assert_eq!(snap.link_state, LinkState::WatchdogSafeStop as u32);
        assert_eq!(snap.watchdog_trips, 1);
        assert_eq!(snap.tx_drops, 3);
        assert_eq!(snap.rx_drops, 4);
    }

    #[test]
    fn node_rejects_bad_crc_and_latches_safe_stop_against_stray_user_frame() {
        let mut link = MockLink::default();
        // Corrupted CRC user frame
        let hdr = FrameHeader::new(PORT_USER_BASE, 1, 0, FLAG_HAS_CRC, 10 * MS);
        let mut bad = [0u8; 64];
        let n = encode_frame(&hdr, &[0xAA, 0xBB], &mut bad).expect("encode");
        bad[n - 1] ^= 0x01;
        link.rx_queue.push_back(bad[..n].to_vec());

        // Valid PORT_SAFE_STOP followed immediately by stray normal user frame
        link.push_rx(PORT_SAFE_STOP, 2, 0, 12 * MS, &[]);
        link.push_rx(PORT_USER_BASE, 3, 0, 13 * MS, &[0x11, 0x22]);

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        let mut payload_out = [0u8; 64];
        assert_eq!(node.poll_input(15 * MS, &mut payload_out), None);
        assert_eq!(node.watchdog().state(), LinkState::WatchdogSafeStop);
        assert!(node.watchdog().is_latched());
        assert_eq!(node.snapshot().bad_crc_frames, 1);

        // Clear latch via PORT_WATCHDOG_CFG then deliver subsequent user frame
        let cfg = WatchdogCfgPayload {
            watchdog_timeout_ms: 100,
            stale_cmd_ms: 0,
            flags: WDG_CFG_CLEAR_SAFE_STOP_LATCH,
            recovery_frames: 1,
        };
        node.link_mut()
            .push_rx(PORT_WATCHDOG_CFG, 4, 0, 20 * MS, &cfg.to_le_bytes());
        node.link_mut()
            .push_rx(PORT_USER_BASE, 5, 0, 21 * MS, &[0x33, 0x44]);

        let input = node
            .poll_input(22 * MS, &mut payload_out)
            .expect("delivered after latch clear");
        assert_eq!(input.port_id, PORT_USER_BASE);
        assert_eq!(&payload_out[..input.payload_len], &[0x33, 0x44]);
        assert_eq!(node.watchdog().state(), LinkState::Online);
        assert!(!node.watchdog().is_latched());
    }

    #[test]
    fn node_logs_and_handles_oversized_payload_without_panic() {
        let mut link = MockLink::default();
        link.push_rx(PORT_USER_BASE, 1, 0, 10 * MS, &[0x55; 32]);
        // Malformed control frames also count as bad_len_frames without crashing or replying
        link.push_rx(PORT_HEARTBEAT, 2, 0, 10 * MS, &[1, 2, 3]);
        link.push_rx(PORT_WATCHDOG_CFG, 3, 0, 10 * MS, &[1, 2]);
        link.push_rx(PORT_STATE_REQ, 4, 0, 10 * MS, &[9]);

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        node.log(b"boot ok");
        assert_eq!(node.link().logs.as_slice(), b"boot ok");

        let mut tiny_out = [0u8; 8];
        assert_eq!(node.poll_input(10 * MS, &mut tiny_out), None);
        assert_eq!(node.watchdog().state(), LinkState::Init);
        assert_eq!(node.watchdog().bad_len_frames(), 4);
        assert!(node.link().tx_queue.is_empty());
    }

    #[test]
    fn node_works_over_real_spsc_and_log_rings() {
        use crate::ring::{ByteLogRing, SpscControlBlock, SpscSlotRing};
        use crate::shm::{DoraRtosShmHeader, ShmLayoutConfig, compute_shm_layout, init_shm_region};

        #[repr(C, align(64))]
        struct AlignedShm([u8; 32 * 1024]);

        struct ShmPairLink {
            rx_from_host: SpscSlotRing,
            tx_to_host: SpscSlotRing,
            log_ring: ByteLogRing,
        }

        impl RtosLink for ShmPairLink {
            fn try_recv(&mut self, out: &mut [u8]) -> Option<usize> {
                self.rx_from_host.try_pop(out).ok().flatten()
            }

            fn try_recv_checked(&mut self, out: &mut [u8]) -> Result<Option<usize>, RingPopError> {
                self.rx_from_host.try_pop(out)
            }

            fn try_send(&mut self, frame: &[u8]) -> bool {
                self.tx_to_host.try_push(frame)
            }

            fn write_log(&mut self, msg: &[u8]) -> usize {
                self.log_ring.write(msg)
            }

            fn tx_drops(&self) -> u32 {
                self.tx_to_host.drops()
            }

            fn rx_drops(&self) -> u32 {
                self.rx_from_host.drops()
            }
        }

        let mut mem = AlignedShm([0u8; 32 * 1024]);
        let cfg = ShmLayoutConfig {
            tx_slot_count: 8,
            tx_slot_stride: 256,
            rx_slot_count: 8,
            rx_slot_stride: 256,
            log_ring_capacity: 512,
        };
        let layout = compute_shm_layout(&cfg).expect("layout");
        let epoch = unsafe { init_shm_region(mem.0.as_mut_ptr(), mem.0.len(), &cfg, b"rtos-test") }
            .expect("init shm");
        assert_eq!(epoch, 1);

        let base = mem.0.as_mut_ptr();
        let hdr = unsafe { &*(base as *const DoraRtosShmHeader) };
        let mut host_tx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.tx_slots_offset as usize),
                hdr.tx_slot_count,
                hdr.tx_slot_stride,
            )
        }
        .expect("host_tx");
        let rtos_rx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.tx_slots_offset as usize),
                hdr.tx_slot_count,
                hdr.tx_slot_stride,
            )
        }
        .expect("rtos_rx");
        let mut host_rx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.rx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.rx_slots_offset as usize),
                hdr.rx_slot_count,
                hdr.rx_slot_stride,
            )
        }
        .expect("host_rx");
        let rtos_tx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.rx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.rx_slots_offset as usize),
                hdr.rx_slot_count,
                hdr.rx_slot_stride,
            )
        }
        .expect("rtos_tx");
        let rtos_log = unsafe {
            ByteLogRing::from_raw(
                base.add(layout.log_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.log_buf_offset as usize),
                hdr.log_ring_capacity,
            )
        }
        .expect("rtos_log");
        let mut host_log = unsafe {
            ByteLogRing::from_raw(
                base.add(layout.log_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.log_buf_offset as usize),
                hdr.log_ring_capacity,
            )
        }
        .expect("host_log");

        let mut node = DoraRtosNode::<ShmPairLink, 252>::new(
            ShmPairLink {
                rx_from_host: rtos_rx,
                tx_to_host: rtos_tx,
                log_ring: rtos_log,
            },
            WatchdogConfig::default(),
        );

        let mut wire_buf = [0u8; 252];
        let hb = HeartbeatPayload {
            host_ts_ns: 200 * MS,
            rtos_ts_ns: 0,
        };
        let n1 = encode_frame(
            &FrameHeader::new(PORT_HEARTBEAT, 1, 0, FLAG_HAS_CRC, 200 * MS),
            &hb.to_le_bytes(),
            &mut wire_buf,
        )
        .expect("encode hb");
        assert!(host_tx.try_push(&wire_buf[..n1]));

        let n2 = encode_frame(
            &FrameHeader::new(PORT_USER_BASE, 2, 0, FLAG_HAS_CRC, 200 * MS),
            b"cmd16",
            &mut wire_buf,
        )
        .expect("encode user");
        assert!(host_tx.try_push(&wire_buf[..n2]));

        let mut payload_out = [0u8; 64];
        let input = node
            .poll_input(50 * MS, &mut payload_out)
            .expect("user frame delivered");
        assert_eq!(input.port_id, PORT_USER_BASE);
        assert_eq!(&payload_out[..input.payload_len], b"cmd16");
        assert_eq!(node.watchdog().state(), LinkState::Online);

        node.log(b"shm_online");
        assert!(node.send_output(PORT_USER_BASE + 1, b"odom17", 51 * MS));

        let n_hb = host_rx
            .try_pop(&mut wire_buf)
            .expect("ring ok")
            .expect("hb echo");
        let (h_hb, _) = decode_frame(&wire_buf[..n_hb]).expect("decode hb echo");
        assert_eq!(h_hb.port_id, PORT_HEARTBEAT);

        let n_odom = host_rx
            .try_pop(&mut wire_buf)
            .expect("ring ok")
            .expect("odom out");
        let (h_odom, p_odom) = decode_frame(&wire_buf[..n_odom]).expect("decode odom");
        assert_eq!(h_odom.port_id, PORT_USER_BASE + 1);
        assert_eq!(p_odom, b"odom17");

        let mut log_out = [0u8; 32];
        let log_n = host_log.drain(&mut log_out);
        assert_eq!(&log_out[..log_n], b"shm_online");
    }

    #[test]
    fn node_uses_single_io_buf_and_reuses_it_for_replies_then_user_frame() {
        assert!(core::mem::size_of::<DoraRtosNode<MockLink, 4096>>() >= 4096);
        assert!(core::mem::size_of::<DoraRtosNode<MockLink, 4096>>() < 4096 + 1024);

        let mut link = MockLink::default();
        let hb = HeartbeatPayload {
            host_ts_ns: 900 * MS,
            rtos_ts_ns: 0,
        };
        link.push_rx(PORT_HEARTBEAT, 1, 0, 900 * MS, &hb.to_le_bytes());
        link.push_rx(PORT_STATE_REQ, 2, 0, 901 * MS, &[]);
        link.push_rx(PORT_USER_BASE, 3, 0, 902 * MS, &[0xDE, 0xAD, 0xBE, 0xEF]);

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        let mut payload_out = [0u8; 32];
        let input = node
            .poll_input(500 * MS, &mut payload_out)
            .expect("user frame after internal replies");
        assert_eq!(input.port_id, PORT_USER_BASE);
        assert_eq!(input.seq, 3);
        assert_eq!(&payload_out[..input.payload_len], &[0xDE, 0xAD, 0xBE, 0xEF]);

        let tx = &node.link_mut().tx_queue;
        assert_eq!(tx.len(), 2);
        let (h1, _) = decode_frame(&tx[0]).expect("hb reply");
        assert_eq!(h1.port_id, PORT_HEARTBEAT);
        let (h2, p2) = decode_frame(&tx[1]).expect("state rsp");
        assert_eq!(h2.port_id, PORT_STATE_RSP);
        let snap = DoraRtosStateSnapshot::decode(p2).expect("snapshot");
        assert_eq!(snap.valid_frames, 2);
    }

    #[test]
    fn node_surfaces_safe_stop_event_immediately_and_via_take_flag() {
        let mut link = MockLink::default();
        link.push_rx(PORT_USER_BASE, 1, 0, 10 * MS, &[1, 2]);
        link.push_rx(PORT_SAFE_STOP, 2, 0, 12 * MS, &[]);
        link.push_rx(PORT_USER_BASE, 3, 0, 13 * MS, &[3, 4]);
        link.push_rx(PORT_STATE_REQ, 4, 0, 14 * MS, &[]);

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        let mut payload_out = [0u8; 64];

        // 1. User input delivered first
        assert_eq!(
            node.poll_event(10 * MS, &mut payload_out),
            Some(NodeEvent::UserInput(UserInput {
                port_id: PORT_USER_BASE,
                seq: 1,
                flags: FLAG_HAS_CRC,
                ts_ns: 10 * MS,
                payload_len: 2,
            }))
        );
        assert_eq!(&payload_out[..2], &[1, 2]);

        // 2. PORT_SAFE_STOP immediately surfaces NodeEvent::SafeStop before later frames
        assert_eq!(
            node.poll_event(15 * MS, &mut payload_out),
            Some(NodeEvent::SafeStop)
        );
        assert!(node.watchdog().is_latched());
        assert_eq!(node.watchdog().state(), LinkState::WatchdogSafeStop);
        assert!(!node.take_safe_stop_triggered());

        // 3. Subsequent poll_event suppresses stray user frame and answers PORT_STATE_REQ
        assert_eq!(node.poll_event(16 * MS, &mut payload_out), None);
        assert_eq!(node.link().tx_queue.len(), 1);

        // 4. poll_input records pending safe-stop for take_safe_stop_triggered()
        node.link_mut().push_rx(PORT_SAFE_STOP, 5, 0, 20 * MS, &[]);
        assert_eq!(node.poll_input(20 * MS, &mut payload_out), None);
        assert!(node.take_safe_stop_triggered());
        assert!(!node.take_safe_stop_triggered());

        // 5. Clear latch, recover Online, then verify tick() timeout sets safe_stop_pending
        let cfg = WatchdogCfgPayload {
            watchdog_timeout_ms: 100,
            stale_cmd_ms: 0,
            flags: WDG_CFG_CLEAR_SAFE_STOP_LATCH,
            recovery_frames: 1,
        };
        node.link_mut()
            .push_rx(PORT_WATCHDOG_CFG, 6, 0, 25 * MS, &cfg.to_le_bytes());
        node.link_mut().push_rx(PORT_USER_BASE, 7, 0, 30 * MS, &[5]);
        assert!(matches!(
            node.poll_event(30 * MS, &mut payload_out),
            Some(NodeEvent::UserInput(_))
        ));
        assert_eq!(node.watchdog().state(), LinkState::Online);

        assert!(node.tick(131 * MS));
        assert_eq!(
            node.poll_event(131 * MS, &mut payload_out),
            Some(NodeEvent::SafeStop)
        );
        assert!(!node.take_safe_stop_triggered());
    }

    #[test]
    fn node_enforces_require_crc_by_default_and_allows_opt_out() {
        let mut link = MockLink::default();
        let no_crc_hdr = FrameHeader::new(PORT_USER_BASE, 1, 0, 0, 10 * MS);
        let mut buf = [0u8; 64];
        let n = encode_frame(&no_crc_hdr, &[0xAB, 0xCD], &mut buf).expect("encode");
        link.rx_queue.push_back(buf[..n].to_vec());

        let mut node = DoraRtosNode::<MockLink, 256>::new(link, WatchdogConfig::default());
        let mut payload_out = [0u8; 64];

        // Missing FLAG_HAS_CRC rejected as CRC error, never refreshing watchdog or delivering input
        assert_eq!(node.poll_event(10 * MS, &mut payload_out), None);
        assert_eq!(node.snapshot().bad_crc_frames, 1);
        assert_eq!(node.snapshot().valid_frames, 0);
        assert_eq!(node.watchdog().state(), LinkState::Init);

        // Opt-out via set_require_crc(false) allows unsigned frames
        node.set_require_crc(false);
        let no_crc_hdr2 = FrameHeader::new(PORT_USER_BASE, 2, 0, 0, 20 * MS);
        let n2 = encode_frame(&no_crc_hdr2, &[0xEF], &mut buf).expect("encode");
        node.link_mut().rx_queue.push_back(buf[..n2].to_vec());
        assert_eq!(
            node.poll_event(20 * MS, &mut payload_out),
            Some(NodeEvent::UserInput(UserInput {
                port_id: PORT_USER_BASE,
                seq: 2,
                flags: 0,
                ts_ns: 20 * MS,
                payload_len: 1,
            }))
        );
        assert_eq!(payload_out[0], 0xEF);
        assert_eq!(node.watchdog().state(), LinkState::Online);
    }

    #[test]
    fn node_skips_oversized_shm_slot_without_stalling() {
        use crate::ring::{SpscControlBlock, SpscSlotRing};
        use crate::shm::{DoraRtosShmHeader, ShmLayoutConfig, compute_shm_layout, init_shm_region};

        struct OversizeShmLink {
            rx_from_host: SpscSlotRing,
            tx_to_host: SpscSlotRing,
        }

        impl RtosLink for OversizeShmLink {
            fn try_recv(&mut self, out: &mut [u8]) -> Option<usize> {
                self.rx_from_host.try_pop(out).ok().flatten()
            }

            fn try_recv_checked(&mut self, out: &mut [u8]) -> Result<Option<usize>, RingPopError> {
                self.rx_from_host.try_pop(out)
            }

            fn try_send(&mut self, frame: &[u8]) -> bool {
                self.tx_to_host.try_push(frame)
            }
        }

        #[repr(C, align(64))]
        struct AlignedShm([u8; 16 * 1024]);

        let mut mem = AlignedShm([0u8; 16 * 1024]);
        let cfg = ShmLayoutConfig {
            tx_slot_count: 8,
            tx_slot_stride: 128, // max_frame_bytes = 124 > MAX_FRAME (64)
            rx_slot_count: 8,
            rx_slot_stride: 128,
            log_ring_capacity: 256,
        };
        let layout = compute_shm_layout(&cfg).expect("layout");
        unsafe { init_shm_region(mem.0.as_mut_ptr(), mem.0.len(), &cfg, b"oversize") }
            .expect("init shm");
        let base = mem.0.as_mut_ptr();
        let hdr = unsafe { &*(base as *const DoraRtosShmHeader) };

        let mut host_tx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.tx_slots_offset as usize),
                hdr.tx_slot_count,
                hdr.tx_slot_stride,
            )
        }
        .expect("host_tx");
        let rtos_rx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.tx_slots_offset as usize),
                hdr.tx_slot_count,
                hdr.tx_slot_stride,
            )
        }
        .expect("rtos_rx");
        let rtos_tx = unsafe {
            SpscSlotRing::from_raw(
                base.add(layout.rx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(layout.rx_slots_offset as usize),
                hdr.rx_slot_count,
                hdr.rx_slot_stride,
            )
        }
        .expect("rtos_tx");

        // Push a valid 80-byte frame (exceeds node MAX_FRAME=64) followed by a 30-byte frame
        let mut big_wire = [0u8; 120];
        let n_big = encode_frame(
            &FrameHeader::new(PORT_USER_BASE, 1, 0, FLAG_HAS_CRC, 10 * MS),
            &[0x77u8; 54],
            &mut big_wire,
        )
        .expect("encode big");
        assert_eq!(n_big, 80);
        assert!(host_tx.try_push(&big_wire[..n_big]));

        let mut small_wire = [0u8; 64];
        let n_small = encode_frame(
            &FrameHeader::new(PORT_USER_BASE, 2, 0, FLAG_HAS_CRC, 11 * MS),
            b"ok!!",
            &mut small_wire,
        )
        .expect("encode small");
        assert!(host_tx.try_push(&small_wire[..n_small]));

        let mut node = DoraRtosNode::<OversizeShmLink, 64>::new(
            OversizeShmLink {
                rx_from_host: rtos_rx,
                tx_to_host: rtos_tx,
            },
            WatchdogConfig::default(),
        );
        let mut payload_out = [0u8; 32];
        let input = node
            .poll_input(12 * MS, &mut payload_out)
            .expect("oversized slot skipped without stalling next valid frame");
        assert_eq!(input.seq, 2);
        assert_eq!(&payload_out[..input.payload_len], b"ok!!");
        assert_eq!(node.watchdog().bad_len_frames(), 1);
    }
}
