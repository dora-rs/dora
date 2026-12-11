//! Canonical little-endian wire frame format and CRC-16/CCITT-FALSE codec.

pub const FRAME_MAGIC: u32 = 0x4452_5431;
pub const PROTO_VERSION: u16 = 1;
pub const FRAME_HEADER_LEN: usize = 24;
pub const CRC_LEN: usize = 2;

pub const PORT_HEARTBEAT: u16 = 0;
pub const PORT_WATCHDOG_CFG: u16 = 1;
pub const PORT_STATE_REQ: u16 = 2;
pub const PORT_STATE_RSP: u16 = 3;
pub const PORT_SAFE_STOP: u16 = 4;
pub const PORT_USER_BASE: u16 = 16;

pub const FLAG_HAS_CRC: u16 = 1 << 0;
pub const FLAG_RESET_SEQ: u16 = 1 << 1;
pub const FLAG_SAFE_STOP: u16 = 1 << 2;

pub const WDG_CFG_RESET_STATS: u32 = 1 << 0;
pub const WDG_CFG_CLEAR_SAFE_STOP_LATCH: u32 = 1 << 1;
pub const WDG_CFG_HEARTBEAT_REFRESHES: u32 = 1 << 2;

#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FrameHeader {
    pub magic: u32,
    pub version: u16,
    pub port_id: u16,
    pub seq: u32,
    pub payload_len: u16,
    pub flags: u16,
    pub ts_ns: u64,
}

impl FrameHeader {
    /// Creates a frame header with canonical [`FRAME_MAGIC`] and [`PROTO_VERSION`].
    pub const fn new(port_id: u16, seq: u32, payload_len: u16, flags: u16, ts_ns: u64) -> Self {
        Self {
            magic: FRAME_MAGIC,
            version: PROTO_VERSION,
            port_id,
            seq,
            payload_len,
            flags,
            ts_ns,
        }
    }

    pub fn to_le_bytes(&self) -> [u8; FRAME_HEADER_LEN] {
        let mut out = [0u8; FRAME_HEADER_LEN];
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..6].copy_from_slice(&self.version.to_le_bytes());
        out[6..8].copy_from_slice(&self.port_id.to_le_bytes());
        out[8..12].copy_from_slice(&self.seq.to_le_bytes());
        out[12..14].copy_from_slice(&self.payload_len.to_le_bytes());
        out[14..16].copy_from_slice(&self.flags.to_le_bytes());
        out[16..24].copy_from_slice(&self.ts_ns.to_le_bytes());
        out
    }

    pub fn from_le_bytes(bytes: [u8; FRAME_HEADER_LEN]) -> Self {
        Self {
            magic: u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
            version: u16::from_le_bytes([bytes[4], bytes[5]]),
            port_id: u16::from_le_bytes([bytes[6], bytes[7]]),
            seq: u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]),
            payload_len: u16::from_le_bytes([bytes[12], bytes[13]]),
            flags: u16::from_le_bytes([bytes[14], bytes[15]]),
            ts_ns: u64::from_le_bytes([
                bytes[16], bytes[17], bytes[18], bytes[19], bytes[20], bytes[21], bytes[22],
                bytes[23],
            ]),
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum WireError {
    BufferTooSmall,
    BadMagic(u32),
    UnsupportedVersion(u16),
    Truncated,
    /// Frame is missing [`FLAG_HAS_CRC`] when strict CRC checking is enabled.
    MissingCrc,
    /// CRC mismatch: `expected` is computed from header+payload; `actual` was read from trailer.
    BadCrc {
        expected: u16,
        actual: u16,
    },
    PayloadTooLarge,
}

impl core::fmt::Display for WireError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::BufferTooSmall => write!(f, "output buffer too small"),
            Self::BadMagic(m) => write!(f, "bad frame magic: 0x{m:08x}"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported protocol version: {v}"),
            Self::Truncated => write!(f, "truncated frame"),
            Self::MissingCrc => write!(f, "frame missing required CRC flag"),
            Self::BadCrc { expected, actual } => {
                write!(
                    f,
                    "CRC mismatch: expected 0x{expected:04x}, got 0x{actual:04x}"
                )
            }
            Self::PayloadTooLarge => write!(f, "payload exceeds u16::MAX"),
        }
    }
}

impl core::error::Error for WireError {}

#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
pub struct HeartbeatPayload {
    pub host_ts_ns: u64,
    pub rtos_ts_ns: u64,
}

impl HeartbeatPayload {
    pub const LEN: usize = 16;

    pub fn to_le_bytes(&self) -> [u8; Self::LEN] {
        let mut out = [0u8; Self::LEN];
        out[0..8].copy_from_slice(&self.host_ts_ns.to_le_bytes());
        out[8..16].copy_from_slice(&self.rtos_ts_ns.to_le_bytes());
        out
    }

    pub fn from_le_bytes(bytes: [u8; Self::LEN]) -> Self {
        Self {
            host_ts_ns: u64::from_le_bytes([
                bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
            ]),
            rtos_ts_ns: u64::from_le_bytes([
                bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14],
                bytes[15],
            ]),
        }
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, WireError> {
        let arr = decode_exact_array::<{ Self::LEN }>(bytes)?;
        Ok(Self::from_le_bytes(arr))
    }
}

#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
pub struct WatchdogCfgPayload {
    pub watchdog_timeout_ms: u32,
    pub stale_cmd_ms: u32,
    pub flags: u32,
    pub recovery_frames: u32,
}

impl WatchdogCfgPayload {
    pub const LEN: usize = 16;

    pub fn to_le_bytes(&self) -> [u8; Self::LEN] {
        let mut out = [0u8; Self::LEN];
        out[0..4].copy_from_slice(&self.watchdog_timeout_ms.to_le_bytes());
        out[4..8].copy_from_slice(&self.stale_cmd_ms.to_le_bytes());
        out[8..12].copy_from_slice(&self.flags.to_le_bytes());
        out[12..16].copy_from_slice(&self.recovery_frames.to_le_bytes());
        out
    }

    pub fn from_le_bytes(bytes: [u8; Self::LEN]) -> Self {
        Self {
            watchdog_timeout_ms: u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
            stale_cmd_ms: u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
            flags: u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]),
            recovery_frames: u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]),
        }
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, WireError> {
        let arr = decode_exact_array::<{ Self::LEN }>(bytes)?;
        Ok(Self::from_le_bytes(arr))
    }
}

fn decode_exact_array<const N: usize>(bytes: &[u8]) -> Result<[u8; N], WireError> {
    if bytes.len() < N {
        return Err(WireError::Truncated);
    }
    if bytes.len() > N {
        return Err(WireError::PayloadTooLarge);
    }
    bytes.try_into().map_err(|_| WireError::Truncated)
}

/// Computes CRC-16/CCITT-FALSE (`poly = 0x1021`, `init = 0xFFFF`).
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Returns the encoded wire byte length for `payload_len` and optional CRC trailer.
pub fn frame_wire_len(payload_len: usize, has_crc: bool) -> Option<usize> {
    FRAME_HEADER_LEN
        .checked_add(payload_len)?
        .checked_add(if has_crc { CRC_LEN } else { 0 })
}

/// Encodes a header, payload, and optional CRC-16/CCITT-FALSE trailer into `out`.
pub fn encode_frame(hdr: &FrameHeader, payload: &[u8], out: &mut [u8]) -> Result<usize, WireError> {
    let payload_len = u16::try_from(payload.len()).map_err(|_| WireError::PayloadTooLarge)?;
    let has_crc = (hdr.flags & FLAG_HAS_CRC) != 0;
    let frame_without_crc = FRAME_HEADER_LEN
        .checked_add(payload.len())
        .ok_or(WireError::PayloadTooLarge)?;
    let total_len = frame_without_crc
        .checked_add(if has_crc { CRC_LEN } else { 0 })
        .ok_or(WireError::PayloadTooLarge)?;

    if out.len() < total_len {
        return Err(WireError::BufferTooSmall);
    }

    let mut encoded_hdr = *hdr;
    encoded_hdr.payload_len = payload_len;
    out[..FRAME_HEADER_LEN].copy_from_slice(&encoded_hdr.to_le_bytes());
    out[FRAME_HEADER_LEN..frame_without_crc].copy_from_slice(payload);

    if has_crc {
        let crc = crc16_ccitt(&out[..frame_without_crc]);
        out[frame_without_crc..total_len].copy_from_slice(&crc.to_le_bytes());
    }

    Ok(total_len)
}

/// Decodes and validates a wire frame from `buf`, optionally requiring [`FLAG_HAS_CRC`].
pub fn decode_frame_checked(
    buf: &[u8],
    require_crc: bool,
) -> Result<(FrameHeader, &[u8]), WireError> {
    if buf.len() < FRAME_HEADER_LEN {
        return Err(WireError::Truncated);
    }

    let hdr_bytes: [u8; FRAME_HEADER_LEN] = buf[..FRAME_HEADER_LEN]
        .try_into()
        .map_err(|_| WireError::Truncated)?;
    let hdr = FrameHeader::from_le_bytes(hdr_bytes);

    if hdr.magic != FRAME_MAGIC {
        return Err(WireError::BadMagic(hdr.magic));
    }
    if hdr.version != PROTO_VERSION {
        return Err(WireError::UnsupportedVersion(hdr.version));
    }

    let payload_len = usize::from(hdr.payload_len);
    let has_crc = (hdr.flags & FLAG_HAS_CRC) != 0;
    let frame_without_crc = FRAME_HEADER_LEN
        .checked_add(payload_len)
        .ok_or(WireError::Truncated)?;
    let expected_len = frame_without_crc
        .checked_add(if has_crc { CRC_LEN } else { 0 })
        .ok_or(WireError::Truncated)?;

    if buf.len() < expected_len {
        return Err(WireError::Truncated);
    }

    if require_crc && !has_crc {
        return Err(WireError::MissingCrc);
    }

    if has_crc {
        let actual = u16::from_le_bytes([buf[frame_without_crc], buf[frame_without_crc + 1]]);
        let expected = crc16_ccitt(&buf[..frame_without_crc]);
        if actual != expected {
            return Err(WireError::BadCrc { expected, actual });
        }
    }

    Ok((hdr, &buf[FRAME_HEADER_LEN..frame_without_crc]))
}

/// Decodes and validates a wire frame from `buf`, returning `(header, payload_slice)`.
pub fn decode_frame(buf: &[u8]) -> Result<(FrameHeader, &[u8]), WireError> {
    decode_frame_checked(buf, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_standard_vector() {
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt(b""), 0xFFFF);
    }

    #[test]
    fn frame_roundtrip_and_odd_length_and_bitflip() {
        assert_eq!(core::mem::size_of::<FrameHeader>(), 24);
        let payload = [0x11u8, 0x22, 0x33, 0x44, 0x55]; // odd 5B payload -> 31B wire frame
        let hdr = FrameHeader {
            magic: FRAME_MAGIC,
            version: PROTO_VERSION,
            port_id: PORT_USER_BASE,
            seq: 42,
            payload_len: payload.len() as u16,
            flags: FLAG_HAS_CRC,
            ts_ns: 0x0102_0304_0506_0708,
        };
        let mut buf = [0u8; 64];
        let total = encode_frame(&hdr, &payload, &mut buf).expect("encode should succeed");
        assert_eq!(total, 31);

        let (decoded_hdr, decoded_payload) =
            decode_frame(&buf[..total]).expect("decode should succeed");
        assert_eq!(decoded_hdr, hdr);
        assert_eq!(decoded_payload, &payload);

        // Flip 1 bit in payload -> Err(WireError::BadCrc { .. })
        let mut bad_payload = buf;
        bad_payload[FRAME_HEADER_LEN + 2] ^= 0x01;
        assert!(matches!(
            decode_frame(&bad_payload[..total]),
            Err(WireError::BadCrc { .. })
        ));

        // Flip 1 bit in header.seq -> Err(WireError::BadCrc { .. })
        let mut bad_seq = buf;
        bad_seq[8] ^= 0x80;
        assert!(matches!(
            decode_frame(&bad_seq[..total]),
            Err(WireError::BadCrc { .. })
        ));
    }

    #[test]
    fn frame_without_crc_and_error_cases() {
        let hdr = FrameHeader {
            magic: FRAME_MAGIC,
            version: PROTO_VERSION,
            port_id: PORT_STATE_REQ,
            seq: 7,
            payload_len: 0,
            flags: 0,
            ts_ns: 99,
        };
        let mut tiny = [0u8; 23];
        assert_eq!(
            encode_frame(&hdr, &[], &mut tiny),
            Err(WireError::BufferTooSmall)
        );

        let mut buf = [0u8; 24];
        let total = encode_frame(&hdr, &[], &mut buf).expect("encode without CRC");
        assert_eq!(total, 24);
        let (dec, payload) = decode_frame(&buf[..total]).expect("decode without CRC");
        assert_eq!(dec, hdr);
        assert!(payload.is_empty());
        assert_eq!(
            decode_frame_checked(&buf[..total], true),
            Err(WireError::MissingCrc)
        );
        assert_eq!(
            decode_frame_checked(&buf[..total], false),
            Ok((dec, payload))
        );

        // Truncated header
        assert_eq!(decode_frame(&buf[..10]), Err(WireError::Truncated));

        // Bad magic
        let mut bad_magic = buf;
        bad_magic[0] ^= 0x01;
        assert!(matches!(
            decode_frame(&bad_magic),
            Err(WireError::BadMagic(_))
        ));

        // Unsupported version
        let mut bad_ver = buf;
        bad_ver[4] = 2;
        assert_eq!(
            decode_frame(&bad_ver),
            Err(WireError::UnsupportedVersion(2))
        );

        // Truncated payload / CRC
        let mut buf_crc = [0u8; 32];
        let hdr_crc = FrameHeader {
            flags: FLAG_HAS_CRC,
            payload_len: 3,
            ..hdr
        };
        let n = encode_frame(&hdr_crc, &[1, 2, 3], &mut buf_crc).expect("encode with CRC");
        assert_eq!(n, 29);
        assert_eq!(decode_frame(&buf_crc[..n - 1]), Err(WireError::Truncated));
        assert_eq!(
            decode_frame_checked(&buf_crc[..n - 1], true),
            Err(WireError::Truncated)
        );
        assert_eq!(
            decode_frame_checked(&buf_crc[..n], true),
            Ok((hdr_crc, &[1, 2, 3][..]))
        );
    }

    #[test]
    fn control_payloads_le_roundtrip() {
        assert_eq!(core::mem::size_of::<HeartbeatPayload>(), 16);
        assert_eq!(core::mem::size_of::<WatchdogCfgPayload>(), 16);

        let hb = HeartbeatPayload {
            host_ts_ns: 0x1122_3344_5566_7788,
            rtos_ts_ns: 0x99AA_BBCC_DDEE_FF00,
        };
        let hb_bytes = hb.to_le_bytes();
        assert_eq!(HeartbeatPayload::from_le_bytes(hb_bytes), hb);
        assert_eq!(HeartbeatPayload::decode(&hb_bytes), Ok(hb));
        assert_eq!(
            HeartbeatPayload::decode(&hb_bytes[..15]),
            Err(WireError::Truncated)
        );

        let wdg = WatchdogCfgPayload {
            watchdog_timeout_ms: 100,
            stale_cmd_ms: 25,
            flags: WDG_CFG_RESET_STATS | WDG_CFG_CLEAR_SAFE_STOP_LATCH,
            recovery_frames: 3,
        };
        let wdg_bytes = wdg.to_le_bytes();
        assert_eq!(WatchdogCfgPayload::from_le_bytes(wdg_bytes), wdg);
        assert_eq!(WatchdogCfgPayload::decode(&wdg_bytes), Ok(wdg));
        assert_eq!(
            WatchdogCfgPayload::decode(&wdg_bytes[..8]),
            Err(WireError::Truncated)
        );
        assert_eq!(
            WatchdogCfgPayload::decode(&[0u8; 17]),
            Err(WireError::PayloadTooLarge)
        );
    }

    #[test]
    fn encode_rejects_oversized_payload() {
        let hdr = FrameHeader::new(PORT_USER_BASE, 1, 0, FLAG_HAS_CRC, 0);
        let big = std::vec![0u8; (u16::MAX as usize) + 1];
        let mut out = std::vec![0u8; big.len() + FRAME_HEADER_LEN + CRC_LEN];
        assert_eq!(
            encode_frame(&hdr, &big, &mut out),
            Err(WireError::PayloadTooLarge)
        );
    }
}
