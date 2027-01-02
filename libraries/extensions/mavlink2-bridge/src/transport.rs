//! Open MAVLink 2 transports from a `url::Url`.
//!
//! Supported URL schemes (this PR's scope, **not** a fully general
//! "open MAVLink transport from URL" surface):
//!
//! | URL form                           | mavlink address                 | Mode   |
//! |------------------------------------|---------------------------------|--------|
//! | `tcp://host:port`                  | `tcpout:<ip>:port`, per address | client |
//! | `udp://host:port`                  | `udpin:host:port`               | server |
//! | `serial:///dev/path?baud=N` (Unix) | `serial:/dev/path:N`            | n/a    |
//! | `serial://COM1?baud=N` (Windows)   | `serial:COM1:N`                 | n/a    |
//!
//! A `tcp://` host name is resolved here, and each address it resolves to
//! is dialled in turn until one connects: mavlink itself would dial only the
//! first.
//!
//! An optional `?proto=` query selects the MAVLink protocol version and is
//! honored uniformly across every scheme: absent defaults to
//! [`MAVLINK_VERSION`](crate::MAVLINK_VERSION) (V2), `v1`/`v2` (and the
//! `1`/`2`/`1.0`/`2.0` spellings) select that version, and any other value is
//! a hard error.
//!
//! ## Known limitations (intentional, not bugs)
//!
//! * **`tcp://` is always `tcpout:` (client mode).** There is no way
//!   to bind a TCP server with this builder; the autopilot must be
//!   the listener. Callers needing `tcpin:` (acting as a TCP server)
//!   must drop down to `mavlink::connect` directly.
//! * **`udp://` is always `udpin:` (server mode — bind + listen).**
//!   The typical use case is receiving Pixhawk telemetry on a fixed
//!   local port, so we hard-wire that. `udpout:` (client) and
//!   `udpbcast:` (broadcast) are out of scope; callers needing them
//!   must drop down to `mavlink::connect` directly. The shutdown
//!   wake-up logic in the bridge node assumes server mode (it sends
//!   a self-loopback HEARTBEAT to the bound port), so flipping this
//!   would require revisiting that path too.
//! * **Serial** baud defaults to `115_200` when `?baud=` is omitted.
//! * **Serial** device names are percent-decoded, as any URL component is:
//!   write a space as `%20` (or literally), and a literal `%` or `#` as
//!   `%25` / `%23`. A name that decodes to invalid UTF-8 or contains a NUL
//!   byte is a config error.
//!
//! Every transport is opened from mavlink's typed config (`TcpConfig`,
//! `UdpConfig`, `SerialConfig`) rather than a `mavlink::connect` address
//! string: mavlink splits `serial:<port>:<baud>` at the first `:` after the
//! scheme, so a device path containing `:` (common under
//! `/dev/serial/by-path/`) would be cut short and the rest misread as the
//! baud rate.

use crate::{BridgeError, BridgeResult};
use mavlink::{
    Connectable, ConnectionAddress, MavConnection, MavlinkVersion, SerialConfig, TcpConfig,
    TcpMode, UdpConfig, UdpMode, dialects::common::MavMessage,
};
use std::net::{SocketAddr, ToSocketAddrs};
use url::Url;

/// Default MAVLink TCP port used when the URL omits one.
pub const DEFAULT_TCP_PORT: u16 = 5760;
/// Default MAVLink UDP port used when the URL omits one.
pub const DEFAULT_UDP_PORT: u16 = 14550;
/// Default serial baud rate used when the `?baud=` query is missing.
pub const DEFAULT_SERIAL_BAUD: u32 = 115_200;

/// Open a MAVLink transport described by `url`.
///
/// The returned connection speaks MAVLink V2 unless the URL's `?proto=`
/// query selects V1 (see the module docs). It is `Send + Sync`, so
/// reader and writer threads may share an `Arc<_>` without an extra mutex.
pub fn connect(url: &Url) -> BridgeResult<Box<dyn MavConnection<MavMessage> + Send + Sync>> {
    match resolve(url)? {
        (Endpoint::Tcp(host_port), version) => {
            let addrs = host_port.to_socket_addrs().map_err(|e| {
                BridgeError::Config(format!("failed to resolve TCP endpoint '{host_port}': {e}"))
            })?;
            connect_tcp_any(&host_port, addrs, version)
        }
        (Endpoint::Other(address), version) => open_mavlink_versioned(&address, version),
    }
}

/// Dial each of `addrs` in turn and return the first connection that opens.
///
/// mavlink's `tcpout` dials only the *first* address a host name resolves to,
/// so `tcp://localhost:5760` against a peer listening on IPv4 only (SITL's
/// default) failed every attempt whenever `localhost` resolved to `::1`
/// first, as it does on most Linux hosts. Handing mavlink one IP literal at
/// a time gives every resolved address its turn, as `TcpStream::connect`
/// itself would.
///
/// mavlink dials with no timeout, so an address that drops SYNs (rather
/// than refusing) still holds its turn for the OS connect timeout; a caller
/// that needs a deadline bounds the whole call, as the bridge node does.
fn connect_tcp_any(
    host_port: &str,
    addrs: impl IntoIterator<Item = SocketAddr>,
    version: MavlinkVersion,
) -> BridgeResult<Box<dyn MavConnection<MavMessage> + Send + Sync>> {
    let mut last_err = None;
    for addr in addrs {
        match open_mavlink_versioned(&TcpConfig::new(addr.to_string(), TcpMode::TcpOut), version) {
            Ok(conn) => return Ok(conn),
            Err(e) => last_err = Some(e),
        }
    }
    Err(last_err.unwrap_or_else(|| {
        BridgeError::Config(format!("TCP endpoint '{host_port}' resolved to no address"))
    }))
}

/// Check that `url` names a well-formed endpoint without opening it.
///
/// Fails on exactly the errors [`connect`] reports before it tries to open
/// the transport: an unsupported scheme, a missing host or device, or an
/// invalid `?proto=` / `?baud=` value. These never go away by retrying, so a
/// caller that retries [`connect`] while the peer comes up should validate
/// first and give up at once on an error here.
///
/// ```
/// use dora_mavlink2_bridge::transport;
/// use url::Url;
///
/// # fn main() -> Result<(), url::ParseError> {
/// assert!(transport::validate(&Url::parse("tcp://127.0.0.1:5760")?).is_ok());
/// assert!(transport::validate(&Url::parse("tcp://127.0.0.1:5760?proto=v3")?).is_err());
/// assert!(transport::validate(&Url::parse("udpx://127.0.0.1:14550")?).is_err());
/// # Ok(())
/// # }
/// ```
pub fn validate(url: &Url) -> BridgeResult<()> {
    resolve(url).map(drop)
}

/// What [`connect`] opens. A TCP endpoint stays a `host:port` string so
/// [`connect`] can dial each address it resolves to (see [`connect_tcp_any`]).
enum Endpoint {
    Tcp(String),
    Other(ConnectionAddress),
}

/// Parse `url` into the transport to open and its protocol version, doing
/// no I/O. Shared by [`connect`] and [`validate`] so the two can never
/// disagree on what a well-formed endpoint is.
fn resolve(url: &Url) -> BridgeResult<(Endpoint, MavlinkVersion)> {
    let endpoint = match url.scheme() {
        "tcp" => Endpoint::Tcp(host_port(url, DEFAULT_TCP_PORT)?),
        "udp" => Endpoint::Other(
            UdpConfig::new(host_port(url, DEFAULT_UDP_PORT)?, UdpMode::Udpin).into(),
        ),
        "serial" => {
            Endpoint::Other(SerialConfig::new(serial_device(url)?, parse_baud(url)?).into())
        }
        scheme => {
            return Err(BridgeError::Config(format!(
                "unsupported transport scheme '{scheme}' (supported: tcp, udp, serial)"
            )));
        }
    };
    Ok((endpoint, parse_proto_query(url)?))
}

/// The `host:port` of a network endpoint, with `default_port` if omitted.
fn host_port(url: &Url, default_port: u16) -> BridgeResult<String> {
    let host = url
        .host_str()
        .ok_or_else(|| BridgeError::Config(format!("missing host in '{url}'")))?;
    Ok(format!("{host}:{}", url.port().unwrap_or(default_port)))
}

/// Extract the serial device name from a `serial:` URL.
fn serial_device(url: &Url) -> BridgeResult<String> {
    // Windows form `serial://COM1?...` puts the device in `host_str()`;
    // Unix form `serial:///dev/tty.usbmodem1?...` puts it in `path()`
    // (with its leading slash). Both come back percent-encoded (a space is
    // `%20`, a literal `%` or `#` is written `%25`/`%23`), so decode before
    // the name reaches the OS.
    let raw = match url.host_str() {
        Some(host) if !host.is_empty() => host,
        _ => url.path(),
    };
    let device = percent_encoding::percent_decode_str(raw)
        .decode_utf8()
        .map_err(|_| {
            BridgeError::Config(format!(
                "serial device path in '{url}' is not valid UTF-8 once percent-decoded"
            ))
        })?
        .into_owned();
    // No OS can open a path with an interior NUL; reject it here so
    // `validate` reports it once instead of `connect` failing on every retry.
    if device.contains('\0') {
        return Err(BridgeError::Config(format!(
            "serial device path in '{url}' contains a NUL byte"
        )));
    }
    if device.is_empty() {
        return Err(BridgeError::Config(format!(
            "missing device path in '{url}'"
        )));
    }
    Ok(device)
}

/// Resolve the serial baud rate from an optional `?baud=` query parameter.
///
/// - absent → the [`DEFAULT_SERIAL_BAUD`] default;
/// - a positive integer → that rate;
/// - anything else (unparseable, or `0`) → a [`BridgeError::Config`].
///
/// The explicit error on an invalid value is deliberate and mirrors
/// [`parse_proto_query`]: a typo such as `?baud=57600x` (or a stray `?baud=0`)
/// previously fell back to `115_200` silently, so a misconfigured endpoint
/// connected at the wrong baud with no diagnostic — producing a garbled or
/// dead serial link. An absent parameter is distinct from an invalid one and
/// still defaults quietly.
fn parse_baud(url: &Url) -> BridgeResult<u32> {
    match url.query_pairs().find(|(k, _)| k == "baud") {
        None => Ok(DEFAULT_SERIAL_BAUD),
        Some((_, v)) => v
            .parse::<u32>()
            .ok()
            .filter(|&baud| baud > 0)
            .ok_or_else(|| {
                BridgeError::Config(format!(
                    "invalid serial baud '{v}' in '{url}' (expected a positive integer)"
                ))
            }),
    }
}

fn open_mavlink_versioned(
    addr: &impl Connectable,
    version: MavlinkVersion,
) -> BridgeResult<Box<dyn MavConnection<MavMessage> + Send + Sync>> {
    let mut conn = addr
        .connect::<MavMessage>()
        .map_err(|e| BridgeError::Config(format!("failed to connect mavlink to '{addr}': {e}")))?;
    conn.set_protocol_version(version);
    Ok(Box::new(conn))
}

/// Resolve the MAVLink protocol version from an optional `?proto=` query
/// parameter.
///
/// - absent → the [`MAVLINK_VERSION`](crate::MAVLINK_VERSION) default (V2);
/// - `v1`/`1`/`1.0` or `v2`/`2`/`2.0` (case-insensitive) → that version;
/// - anything else → a [`BridgeError::Config`].
///
/// The explicit error on an unrecognized value is deliberate: a typo such as
/// `?proto=v3` previously fell back to V2 silently, so a misconfigured
/// endpoint connected on the wrong protocol with no diagnostic. An absent
/// parameter is distinct from an invalid one and still defaults quietly.
fn parse_proto_query(url: &Url) -> BridgeResult<MavlinkVersion> {
    match url.query_pairs().find(|(k, _)| k == "proto") {
        None => Ok(crate::MAVLINK_VERSION),
        Some((_, v)) => match v.to_ascii_lowercase().as_str() {
            "v1" | "1" | "1.0" => Ok(MavlinkVersion::V1),
            "v2" | "2" | "2.0" => Ok(MavlinkVersion::V2),
            other => Err(BridgeError::Config(format!(
                "unsupported mavlink protocol '{other}' in '{url}' (supported: v1, v2)"
            ))),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A resolved address that refuses the connection must not end the
    /// attempt: the next address is tried, as for `localhost` resolving to
    /// `::1` ahead of the `127.0.0.1` the peer listens on.
    #[test]
    fn tcp_connect_falls_through_to_a_later_resolved_address() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let open = listener.local_addr().unwrap();
        // Bind then drop, so nothing listens on this port any more.
        let closed = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap();
        assert!(
            connect_tcp_any("test", [closed], MavlinkVersion::V2).is_err(),
            "nothing listens on {closed}"
        );
        assert!(
            connect_tcp_any("test", [closed, open], MavlinkVersion::V2).is_ok(),
            "the listening {open} must be tried after {closed} refuses"
        );
    }

    #[test]
    fn tcp_connect_reports_a_host_with_no_address() {
        let err = connect_tcp_any("nowhere:1", [], MavlinkVersion::V2).err();
        assert!(matches!(err, Some(BridgeError::Config(m)) if m.contains("nowhere:1")));
    }

    #[test]
    fn parses_baud_query() {
        let url = Url::parse("serial:///dev/tty.usbmodem1?baud=57600").unwrap();
        assert_eq!(parse_baud(&url).unwrap(), 57600);
    }

    #[test]
    fn parses_baud_missing() {
        // An absent `?baud=` defaults quietly — omission is not a misconfiguration.
        let url = Url::parse("serial:///dev/tty.usbmodem1").unwrap();
        assert_eq!(parse_baud(&url).unwrap(), DEFAULT_SERIAL_BAUD);
    }

    #[test]
    fn rejects_baud_garbage() {
        // A present-but-invalid `?baud=` is a hard error, not a silent fallback
        // to 115200 (which would connect at the wrong baud with no diagnostic).
        let url = Url::parse("serial:///dev/tty.usbmodem1?baud=fast").unwrap();
        let err = parse_baud(&url).unwrap_err();
        assert!(
            matches!(err, BridgeError::Config(_)),
            "expected a Config error, got: {err:?}"
        );
    }

    #[test]
    fn rejects_baud_zero() {
        // `?baud=0` parses as a u32 but is not a usable rate; reject it rather
        // than handing `serial:/dev/...:0` to the mavlink layer.
        let url = Url::parse("serial:///dev/tty.usbmodem1?baud=0").unwrap();
        assert!(parse_baud(&url).is_err());
    }

    #[test]
    fn serial_device_keeps_colons_in_path() {
        let url = Url::parse(
            "serial:///dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0?baud=57600",
        )
        .unwrap();
        assert_eq!(
            serial_device(&url).unwrap(),
            "/dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0"
        );
    }

    #[test]
    fn serial_device_is_percent_decoded() {
        // The URL parser percent-encodes a space, and `%25` is how a literal
        // `%` must be written; the device name must reach the OS decoded.
        let url = Url::parse("serial:///tmp/my dev?baud=57600").unwrap();
        assert_eq!(serial_device(&url).unwrap(), "/tmp/my dev");
        let url = Url::parse("serial:///tmp/a%25b%23c").unwrap();
        assert_eq!(serial_device(&url).unwrap(), "/tmp/a%b#c");
        // The Windows host form as well.
        let url = Url::parse("serial://COM%31?baud=57600").unwrap();
        assert_eq!(serial_device(&url).unwrap(), "COM1");
        // A name that does not decode to UTF-8 is a config error, not a
        // lossy guess at the device.
        let url = Url::parse("serial:///dev/tty%FF").unwrap();
        assert!(matches!(serial_device(&url), Err(BridgeError::Config(_))));
        let url = Url::parse("serial:///dev/ttyUSB0%00x").unwrap();
        assert!(matches!(serial_device(&url), Err(BridgeError::Config(_))));
    }

    #[test]
    fn serial_device_with_colon_reaches_the_port_open() {
        // Regression: the device used to be passed to mavlink as
        // `serial:<device>:<baud>`, which mavlink splits at the first `:`
        // after the scheme, so this path failed with "Invalid baud rate"
        // before any port was opened. It must now fail only because the
        // device does not exist.
        let url = Url::parse("serial:///nonexistent/dora-test:00:14.0-port0?baud=57600").unwrap();
        let err = match connect(&url) {
            Ok(_) => panic!("opening a nonexistent serial device must fail"),
            Err(err) => err.to_string(),
        };
        assert!(
            err.contains("/nonexistent/dora-test:00:14.0-port0"),
            "error should name the full device path: {err}"
        );
        assert!(
            !err.to_lowercase().contains("invalid baud"),
            "device path must not be split into the baud rate: {err}"
        );
    }

    #[test]
    fn proto_absent_defaults_to_v2() {
        let url = Url::parse("tcp://127.0.0.1:5760").unwrap();
        assert!(matches!(parse_proto_query(&url), Ok(MavlinkVersion::V2)));
    }

    #[test]
    fn proto_recognized_values() {
        for (q, expected) in [
            ("v1", MavlinkVersion::V1),
            ("1", MavlinkVersion::V1),
            ("1.0", MavlinkVersion::V1),
            ("v2", MavlinkVersion::V2),
            ("2", MavlinkVersion::V2),
            ("2.0", MavlinkVersion::V2),
            ("V2", MavlinkVersion::V2), // case-insensitive
        ] {
            let url = Url::parse(&format!("tcp://host:5760?proto={q}")).unwrap();
            let got = parse_proto_query(&url).unwrap();
            assert_eq!(
                std::mem::discriminant(&got),
                std::mem::discriminant(&expected),
                "proto={q} should parse to {expected:?}"
            );
        }
    }

    #[test]
    fn proto_unrecognized_is_rejected() {
        // Regression: a typo like `?proto=v3` must surface a config error
        // instead of silently falling back to V2.
        for q in ["v3", "3", "typo", ""] {
            let url = Url::parse(&format!("udp://host:14550?proto={q}")).unwrap();
            let err = parse_proto_query(&url).unwrap_err();
            assert!(
                matches!(err, BridgeError::Config(_)),
                "proto={q:?} should be a Config error, got {err:?}"
            );
        }
    }

    #[test]
    fn proto_query_is_scheme_agnostic_for_serial() {
        // `connect_serial` also routes through `parse_proto_query`, so a serial
        // URL must honor a valid `?proto=` and reject an unrecognized one, just
        // like tcp/udp — no silent V2 fallback that ignores the request.
        let honored = Url::parse("serial:///dev/ttyUSB0?baud=57600&proto=v1").unwrap();
        assert!(matches!(
            parse_proto_query(&honored),
            Ok(MavlinkVersion::V1)
        ));
        let rejected = Url::parse("serial:///dev/ttyUSB0?proto=v3").unwrap();
        assert!(matches!(
            parse_proto_query(&rejected),
            Err(BridgeError::Config(_))
        ));
    }
}
