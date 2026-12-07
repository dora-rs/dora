//! Adapter for the existing `ros2-client`/RustDDS implementation.

use std::{
    collections::HashMap,
    path::Path,
    sync::{Arc, Mutex},
    time::Duration,
};

use dora_ros2_bridge_msg_gen::type_description::InterfaceKind;

use super::{
    Durability, History, Liveliness, Reliability, Ros2Qos, TransportError,
    diagnostics::DdsDiagnostics,
    interfaces::{self, INTERFACES_ENV},
    zenoh::compatibility::{TypeDescriptionResolver, rihs01},
};
use crate::rustdds;

/// Pick the DDS service mapping matching the user's ROS2 middleware.
///
/// `RMW_IMPLEMENTATION` is primary and `ROS_DISTRO` is the compatibility
/// fallback. Unknown values preserve the historical enhanced mapping.
pub fn detect_service_mapping() -> ros2_client::ServiceMapping {
    match std::env::var("RMW_IMPLEMENTATION").ok().as_deref() {
        Some("rmw_fastrtps_cpp") => return ros2_client::ServiceMapping::Enhanced,
        Some("rmw_cyclonedds_cpp") => return ros2_client::ServiceMapping::Cyclone,
        Some(other) => {
            tracing::warn!(
                "unknown RMW_IMPLEMENTATION `{other}`, falling back to \
                 ServiceMapping::Enhanced (see dora-rs/dora#449)"
            );
            return ros2_client::ServiceMapping::Enhanced;
        }
        None => {}
    }
    match std::env::var("ROS_DISTRO").ok().as_deref() {
        Some("humble" | "iron" | "jazzy" | "kilted" | "rolling") => {
            ros2_client::ServiceMapping::Enhanced
        }
        Some("galactic") => ros2_client::ServiceMapping::Cyclone,
        Some(other) => {
            tracing::warn!(
                "unknown ROS_DISTRO `{other}`, falling back to \
                 ServiceMapping::Enhanced (see dora-rs/dora#449)"
            );
            ros2_client::ServiceMapping::Enhanced
        }
        None => ros2_client::ServiceMapping::Enhanced,
    }
}

/// How long a DDS client waits for its server before its first request: up
/// to [`SERVER_WAIT_TRIES`] periods of [`SERVER_WAIT_PERIOD`], logging each
/// retry.
pub const SERVER_WAIT_TRIES: u32 = 10;
/// See [`SERVER_WAIT_TRIES`].
pub const SERVER_WAIT_PERIOD: Duration = Duration::from_secs(2);

/// Waits up to `tries` periods of `period` for `ready()` to resolve, building
/// a fresh future for each try. Returns whether it resolved.
pub async fn wait_until_ready<F: std::future::Future<Output = ()>>(
    tries: u32,
    period: Duration,
    mut ready: impl FnMut() -> F,
) -> bool {
    for attempt in 1..=tries {
        let wait = ready();
        futures::pin_mut!(wait);
        let timeout = futures_timer::Delay::new(period);
        if let futures::future::Either::Left(_) = futures::future::select(wait, timeout).await {
            return true;
        }
        tracing::info!("still waiting for the ROS 2 server ({attempt}/{tries})");
    }
    false
}

/// Existing DDS ROS2 context.
/// The REP-2016 type hashes that the DDS endpoints of dora's nodes announce.
///
/// From Iron on, rmw puts `typehash=RIHS01_<hash>;` in the USER_DATA of every
/// DDS reader and writer, with the hash of the type on its DDS topic. The
/// hashes come from the type descriptions that ROS 2 installs
/// (`share/<package>/<msg|srv|action>/<Name>.json`). Humble installs none, so
/// on Humble no endpoint announces a hash, as rmw does there.
pub(crate) struct TypeHashes {
    resolver: TypeDescriptionResolver,
    resolved: Mutex<HashMap<String, Option<String>>>,
}

impl TypeHashes {
    pub(crate) fn new(resolver: TypeDescriptionResolver) -> Self {
        Self {
            resolver,
            resolved: Mutex::new(HashMap::new()),
        }
    }

    /// The hash (`RIHS01_…`) of the DDS type `dds_type_name`
    /// (`<package>::<msg|srv|action>::dds_::<Name>_`), or `None` if it has no
    /// type description.
    pub(crate) fn get(&self, dds_type_name: &str) -> Option<String> {
        let mut resolved = self.resolved.lock().unwrap_or_else(|e| e.into_inner());
        resolved
            .entry(dds_type_name.to_owned())
            .or_insert_with(|| {
                let (package, kind, name) = ros_type(dds_type_name)?;
                match self.resolver.resolve(package, kind, name) {
                    Ok(description) => Some(rihs01(&description.hash)),
                    Err(error) => {
                        tracing::debug!(
                            "no REP-2016 type hash for DDS type `{dds_type_name}`: {error}"
                        );
                        None
                    }
                }
            })
            .clone()
    }
}

/// The ROS 2 type of the DDS type `<package>::<msg|srv|action>::dds_::<Name>_`.
fn ros_type(dds_type_name: &str) -> Option<(&str, InterfaceKind, &str)> {
    let mut parts = dds_type_name.split("::");
    let (Some(package), Some(kind), Some("dds_"), Some(name), None) = (
        parts.next(),
        parts.next(),
        parts.next(),
        parts.next(),
        parts.next(),
    ) else {
        return None;
    };
    let kind = match kind {
        "msg" => InterfaceKind::Message,
        "srv" => InterfaceKind::Service,
        "action" => InterfaceKind::Action,
        _ => return None,
    };
    let name = name.strip_suffix('_').filter(|name| !name.is_empty())?;
    Some((package, kind, name))
}

pub struct Context {
    inner: ros2_client::Context,
    diagnostics: Arc<DdsDiagnostics>,
    type_hashes: Arc<TypeHashes>,
}

impl Context {
    /// Open a DDS ROS2 context in the requested ROS domain, advertising only
    /// the addresses in [`INTERFACES_ENV`] when it is set.
    pub fn new(domain_id: u16) -> Result<Self, TransportError> {
        Self::new_with_security(domain_id, None)
    }

    /// Open a DDS ROS2 context with optional DDS security configuration.
    pub fn new_with_security(
        domain_id: u16,
        security_dir: Option<&Path>,
    ) -> Result<Self, TransportError> {
        let interfaces = match std::env::var(INTERFACES_ENV) {
            Ok(value) => Some(value),
            Err(std::env::VarError::NotPresent) => None,
            Err(std::env::VarError::NotUnicode(_)) => {
                return Err(TransportError::DdsContext {
                    message: format!("{INTERFACES_ENV} is not valid UTF-8"),
                });
            }
        };
        Self::with_interfaces_and_security(domain_id, interfaces.as_deref(), security_dir)
    }

    /// [`Context::new`] with the value of [`INTERFACES_ENV`] passed in: only
    /// those local addresses are advertised and used, or all when `None`.
    #[allow(dead_code)]
    pub(crate) fn with_interfaces(
        domain_id: u16,
        value: Option<&str>,
    ) -> Result<Self, TransportError> {
        Self::with_interfaces_and_security(domain_id, value, None)
    }

    pub(crate) fn with_interfaces_and_security(
        domain_id: u16,
        value: Option<&str>,
        security_dir: Option<&Path>,
    ) -> Result<Self, TransportError> {
        super::diagnostics::report_ros_distro();
        let requested =
            interfaces::parse(value).map_err(|message| TransportError::DdsContext { message })?;
        // What `ros2_client::Context::with_options` does, plus the network
        // filter, which its `ContextOptions` does not expose.
        let mut builder = rustdds::DomainParticipantBuilder::new(domain_id);
        let local = interfaces::local_addrs();
        let unrestricted = if let Some(requested) = &requested {
            interfaces::check(requested, &local)
                .map_err(|message| TransportError::DdsContext { message })?;
            interfaces::report_once(requested, &local);
            builder = builder.with_only_networks(requested.iter().copied());
            None
        } else {
            interfaces::Unrestricted::new(&local)
        };

        let builder = if let Some(sec_dir) = security_dir {
            Self::apply_security(builder, sec_dir)?
        } else {
            builder
        };

        fn context_error(error: impl std::fmt::Debug) -> TransportError {
            TransportError::DdsContext {
                message: format!("{error:?}"),
            }
        }
        let participant = builder.build().map_err(context_error)?;
        let inner =
            ros2_client::Context::from_domain_participant(participant).map_err(context_error)?;
        let diagnostics = Arc::new(DdsDiagnostics::start(
            inner.domain_participant(),
            detect_service_mapping(),
            unrestricted,
        ));
        Ok(Self {
            inner,
            diagnostics,
            type_hashes: Arc::new(TypeHashes::new(
                TypeDescriptionResolver::from_ament_prefix_path(),
            )),
        })
    }

    /// Validate that a DDS security directory exists and contains the required
    /// ROS 2 SROS2 credentials.
    pub fn validate_security_dir(sec_dir: &Path) -> Result<(), TransportError> {
        if !sec_dir.is_dir() {
            return Err(TransportError::DdsContext {
                message: format!(
                    "DDS Security directory does not exist or is not a directory: {}",
                    sec_dir.display()
                ),
            });
        }

        let required_files = [
            "identity_ca.cert.pem",
            "cert.pem",
            "key.pem",
            "permissions_ca.cert.pem",
            "governance.p7s",
            "permissions.p7s",
        ];

        let mut missing = Vec::new();
        for file in required_files {
            if !sec_dir.join(file).is_file() {
                missing.push(file);
            }
        }

        if !missing.is_empty() {
            return Err(TransportError::DdsContext {
                message: format!(
                    "DDS Security credential directory `{}` is missing required file(s): {}",
                    sec_dir.display(),
                    missing.join(", ")
                ),
            });
        }

        Ok(())
    }

    #[cfg(feature = "security")]
    fn apply_security(
        builder: rustdds::DomainParticipantBuilder,
        sec_dir: &Path,
    ) -> Result<rustdds::DomainParticipantBuilder, TransportError> {
        Self::validate_security_dir(sec_dir)?;
        let configs = rustdds::DomainParticipantSecurityConfigFiles::with_ros_default_names(
            sec_dir,
            String::new(),
        );
        Ok(builder.builtin_security(configs))
    }

    #[cfg(not(feature = "security"))]
    fn apply_security(
        _builder: rustdds::DomainParticipantBuilder,
        sec_dir: &Path,
    ) -> Result<rustdds::DomainParticipantBuilder, TransportError> {
        Self::validate_security_dir(sec_dir)?;
        Err(TransportError::DdsContext {
            message: format!(
                "DDS Security was requested with credentials at `{}`, but this build of \
                 dora-ros2-bridge was compiled without the 'security' feature",
                sec_dir.display()
            ),
        })
    }

    /// Create an existing DDS ROS2 node.
    pub fn new_node(
        &self,
        node_name: ros2_client::NodeName,
        options: ros2_client::NodeOptions,
    ) -> Result<Node, TransportError> {
        let type_hashes = self.type_hashes.clone();
        let options =
            options.type_hash_resolver(move |dds_type_name| type_hashes.get(dds_type_name));
        self.inner
            .new_node(node_name.clone(), options)
            .map(|inner| Node {
                inner,
                name: node_name,
                diagnostics: self.diagnostics.clone(),
            })
            .map_err(|error| TransportError::DdsNode {
                message: format!("{error:?}"),
            })
    }

    /// Borrow the concrete context for legacy DDS-only call sites.
    pub fn as_inner(&self) -> &ros2_client::Context {
        &self.inner
    }

    /// The watcher for QoS and RMW-mapping mismatches with ROS 2 peers, for
    /// endpoints created on the concrete context.
    pub fn diagnostics(&self) -> &Arc<DdsDiagnostics> {
        &self.diagnostics
    }

    /// Consume the adapter and return the concrete context.
    pub fn into_inner(self) -> ros2_client::Context {
        self.inner
    }
}

/// Existing DDS ROS2 node.
pub struct Node {
    inner: ros2_client::Node,
    name: ros2_client::NodeName,
    diagnostics: Arc<DdsDiagnostics>,
}

impl Node {
    /// Consume the adapter and return the legacy DDS node.
    pub fn into_inner(self) -> ros2_client::Node {
        self.inner
    }

    /// Borrow the concrete node for legacy DDS-only call sites.
    pub fn as_inner(&self) -> &ros2_client::Node {
        &self.inner
    }

    /// The node's name, which places its relative service and action names.
    pub fn name(&self) -> &ros2_client::NodeName {
        &self.name
    }

    /// The context's watcher for QoS and RMW-mapping mismatches: register each
    /// endpoint created on the concrete node.
    pub fn diagnostics(&self) -> &DdsDiagnostics {
        &self.diagnostics
    }

    /// Mutably borrow the concrete node for legacy DDS-only call sites.
    pub fn as_inner_mut(&mut self) -> &mut ros2_client::Node {
        &mut self.inner
    }
}

/// Durations this long or longer mean "infinite". An RTPS duration holds its
/// seconds in an `i32`, and RustDDS converts into it with a wrapping cast, so
/// a longer blocking time or lease must not reach it as a finite value.
const INFINITE: Duration = Duration::from_secs(i32::MAX as u64);

fn finite(duration: Duration) -> Option<Duration> {
    (duration < INFINITE).then_some(duration)
}

/// A QoS duration given as f64 seconds, as the Python and C++ QoS types take
/// it: infinite or too long means "infinite" (blocking / never expiring), and
/// negative or NaN means zero.
pub fn duration_from_secs_f64(secs: f64) -> Duration {
    Duration::try_from_secs_f64(secs.max(0.0)).unwrap_or(Duration::MAX)
}

/// The DDS durability sent for the TRANSIENT/PERSISTENT kinds that the Python
/// and C++ QoS types expose but ROS 2 lacks: TRANSIENT_LOCAL, the closest kind
/// that still serves late joiners. Warns once per process.
pub fn transient_local_for_unsupported_durability() -> ros2_client::qos::Durability {
    static WARN: std::sync::Once = std::sync::Once::new();
    WARN.call_once(|| {
        tracing::warn!(
            "QoS durability `transient`/`persistent` is not supported on the DDS transport \
             (ROS 2 has no such kind); using `transient_local`"
        );
    });
    ros2_client::qos::Durability::TransientLocal
}

/// Convert backend-neutral policies into the `ros2-client` DDS QoS profile.
///
/// The profile has no MANUAL_BY_PARTICIPANT liveliness (ROS 2 deprecated the
/// equivalent MANUAL_BY_NODE and rclcpp rejects it), so that kind is sent as
/// AUTOMATIC with the same lease, and a warning is logged once.
pub fn to_qos_profile(qos: &Ros2Qos) -> ros2_client::QosProfile {
    use ros2_client::qos;

    let reliability = match qos.reliability {
        Reliability::BestEffort => qos::Reliability::BestEffort,
        // On DDS `when_full` only sets the RTPS `max_blocking_time`, so
        // `Wait(d)` is exactly the previous `max_blocking_time: d`.
        Reliability::Reliable { max_blocking_time } => qos::Reliability::Reliable {
            when_full: finite(max_blocking_time).map_or(qos::WhenFull::Block, qos::WhenFull::Wait),
        },
    };
    let durability = match qos.durability {
        Durability::Volatile => qos::Durability::Volatile,
        Durability::TransientLocal => qos::Durability::TransientLocal,
    };
    let history = match qos.history {
        // A depth below 1 would retain nothing.
        History::KeepLast { depth } => qos::History::KeepLast {
            depth: usize::try_from(depth.max(1)).unwrap_or(1),
        },
        History::KeepAll => qos::History::KeepAll,
    };
    let (liveliness, lease) = match qos.liveliness {
        Liveliness::Automatic { lease_duration } => (qos::Liveliness::Automatic, lease_duration),
        Liveliness::ManualByTopic { lease_duration } => {
            (qos::Liveliness::ManualByTopic, lease_duration)
        }
        Liveliness::ManualByParticipant { lease_duration } => {
            static WARN: std::sync::Once = std::sync::Once::new();
            WARN.call_once(|| {
                tracing::warn!(
                    "QoS liveliness `manual_by_participant` is not supported on the DDS \
                     transport (ROS 2 has no such kind); using `automatic`"
                );
            });
            (qos::Liveliness::Automatic, lease_duration)
        }
    };

    ros2_client::QosProfile {
        reliability,
        durability,
        history,
        deadline: None,
        lifespan: None,
        liveliness,
        liveliness_lease: lease.and_then(finite),
    }
}

/// Convert a `ros2-client` DDS QoS profile back to neutral policies.
pub fn from_qos_profile(profile: &ros2_client::QosProfile) -> Ros2Qos {
    use ros2_client::qos;

    let reliability = match profile.reliability {
        qos::Reliability::BestEffort => Reliability::BestEffort,
        qos::Reliability::Reliable { when_full } => Reliability::Reliable {
            max_blocking_time: match when_full {
                qos::WhenFull::Fail => Duration::ZERO,
                qos::WhenFull::Wait(d) => d,
                qos::WhenFull::Block => INFINITE,
            },
        },
    };
    let durability = match profile.durability {
        qos::Durability::Volatile => Durability::Volatile,
        qos::Durability::TransientLocal => Durability::TransientLocal,
    };
    let history = match profile.history {
        qos::History::KeepLast { depth } => History::KeepLast {
            depth: i32::try_from(depth).unwrap_or(i32::MAX),
        },
        qos::History::KeepAll => History::KeepAll,
    };
    let lease_duration = profile.liveliness_lease;
    let liveliness = match profile.liveliness {
        qos::Liveliness::Automatic => Liveliness::Automatic { lease_duration },
        qos::Liveliness::ManualByTopic => Liveliness::ManualByTopic { lease_duration },
    };

    Ros2Qos {
        reliability,
        durability,
        history,
        liveliness,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        net::{IpAddr, Ipv4Addr, SocketAddr},
        time::Instant,
    };

    /// A domain no other test in this crate uses.
    const DOMAIN_ID: u16 = 89;

    fn fixture_type_hashes() -> TypeHashes {
        TypeHashes::new(TypeDescriptionResolver::from_prefixes([
            std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("msg-gen/test_type_descriptions"),
        ]))
    }

    /// Each DDS endpoint carries the hash of the type on its DDS topic, as
    /// rmw announces it: a service request endpoint the hash of the request,
    /// an action feedback endpoint the hash of the feedback message.
    #[test]
    fn a_dds_type_name_resolves_to_the_hash_of_its_ros_type() {
        let hashes = fixture_type_hashes();
        for (dds_type_name, hash) in [
            (
                "std_msgs::msg::dds_::String_",
                "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
            ),
            (
                "example_interfaces::srv::dds_::AddTwoInts_Request_",
                "RIHS01_000c5fd92d6b2e1a05949348f584d6d652adea1e92d691792011ac2273508302",
            ),
            (
                "example_interfaces::srv::dds_::AddTwoInts_Response_",
                "RIHS01_de5c030d4af33cba2749310b249737b631594703f9300495f48bffb2b44dcc2f",
            ),
            (
                "example_interfaces::action::dds_::Fibonacci_SendGoal_Request_",
                "RIHS01_3d088942b413247db536576f0286768c6be8fcd5d0c9a5d544f359fba090a238",
            ),
            (
                "example_interfaces::action::dds_::Fibonacci_FeedbackMessage_",
                "RIHS01_c1de71afd52e49a89c53d8262366884185bc0a02f78ce051c4e46b0a7fe59bb2",
            ),
            (
                "action_msgs::srv::dds_::CancelGoal_Request_",
                "RIHS01_3d3c84653c1f96918086887e1dcb236faec88b81a5b14fd4cf4840065bcdf8af",
            ),
            (
                "action_msgs::msg::dds_::GoalStatusArray_",
                "RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e",
            ),
        ] {
            assert_eq!(
                hashes.get(dds_type_name).as_deref(),
                Some(hash),
                "{dds_type_name}"
            );
        }
    }

    /// Without a type description (as on Humble, which has none) an endpoint
    /// announces no hash.
    #[test]
    fn a_type_without_description_has_no_hash() {
        let hashes = fixture_type_hashes();
        assert_eq!(hashes.get("missing_pkg::msg::dds_::Missing_"), None);
        assert_eq!(hashes.get("std_msgs::msg::String"), None);
        assert_eq!(hashes.get("rmw_dds_common::msg::dds_::"), None);
    }

    #[derive(serde::Deserialize)]
    struct Probe {}

    #[test]
    fn an_address_this_host_lacks_fails_naming_the_variable() {
        let Err(TransportError::DdsContext { message }) =
            Context::with_interfaces(DOMAIN_ID, Some("192.0.2.1"))
        else {
            panic!("expected a DdsContext error");
        };
        assert!(message.contains(INTERFACES_ENV), "{message}");
        assert!(message.contains("192.0.2.1"), "{message}");
    }

    #[test]
    fn a_restricted_context_advertises_only_the_given_address() {
        let restricted = Context::with_interfaces(DOMAIN_ID, Some("127.0.0.1")).unwrap();
        let mut node = restricted
            .new_node(
                ros2_client::NodeName::new("/", "restricted").unwrap(),
                ros2_client::NodeOptions::new(),
            )
            .unwrap();
        let topic = node
            .as_inner_mut()
            .create_topic(
                &ros2_client::Name::new("/", "interfaces_probe").unwrap(),
                ros2_client::MessageTypeName::new("std_msgs", "Empty"),
                &ros2_client::QosProfile::subscription_default(),
            )
            .unwrap();
        let _reader = node
            .as_inner_mut()
            .create_subscription::<Probe>(&topic, None)
            .unwrap();

        let observer = Context::with_interfaces(DOMAIN_ID, None).unwrap();
        let deadline = Instant::now() + Duration::from_secs(20);
        let locators = loop {
            let found = observer
                .as_inner()
                .domain_participant()
                .discovered_readers()
                .into_iter()
                .find(|r| {
                    r.subscription_topic_data
                        .topic_name()
                        .ends_with("interfaces_probe")
                });
            if let Some(reader) = found {
                break reader.reader_proxy.unicast_locator_list;
            }
            assert!(
                Instant::now() < deadline,
                "the restricted reader was never discovered"
            );
            std::thread::sleep(Duration::from_millis(100));
        };
        let ips: Vec<IpAddr> = locators
            .into_iter()
            .map(|l| SocketAddr::from(l).ip())
            .collect();
        assert!(!ips.is_empty());
        assert!(
            ips.iter().all(|ip| *ip == IpAddr::V4(Ipv4Addr::LOCALHOST)),
            "{ips:?}"
        );
    }

    #[test]
    fn a_ready_server_needs_no_retry() {
        let mut tries = 0;
        let ready =
            futures::executor::block_on(wait_until_ready(3, Duration::from_millis(10), || {
                tries += 1;
                std::future::ready(())
            }));
        assert!(ready);
        assert_eq!(tries, 1);
    }

    #[test]
    fn an_absent_server_is_given_up_after_the_tries() {
        let mut tries = 0;
        let ready =
            futures::executor::block_on(wait_until_ready(2, Duration::from_millis(10), || {
                tries += 1;
                std::future::pending::<()>()
            }));
        assert!(!ready);
        assert_eq!(tries, 2);
    }

    #[test]
    fn security_dir_must_exist() {
        let nonexistent = Path::new("/nonexistent/security/dir");
        let err = Context::validate_security_dir(nonexistent).unwrap_err();
        let TransportError::DdsContext { message } = err else {
            panic!("expected DdsContext error, got {err:?}");
        };
        assert!(message.contains("does not exist"), "{message}");
    }

    #[test]
    fn security_dir_missing_files_are_reported() {
        let temp =
            std::env::temp_dir().join(format!("test_dds_sec_missing_{}", std::process::id()));
        std::fs::create_dir_all(&temp).unwrap();
        // create only one file
        std::fs::write(temp.join("cert.pem"), b"dummy").unwrap();

        let err = Context::validate_security_dir(&temp).unwrap_err();
        let TransportError::DdsContext { message } = err else {
            panic!("expected DdsContext error, got {err:?}");
        };
        assert!(message.contains("missing required file(s)"), "{message}");
        assert!(message.contains("identity_ca.cert.pem"), "{message}");
        assert!(message.contains("governance.p7s"), "{message}");

        let _ = std::fs::remove_dir_all(&temp);
    }

    #[test]
    fn security_validation_passes_when_all_files_present() {
        let temp = std::env::temp_dir().join(format!("test_dds_sec_valid_{}", std::process::id()));
        std::fs::create_dir_all(&temp).unwrap();
        for file in [
            "identity_ca.cert.pem",
            "cert.pem",
            "key.pem",
            "permissions_ca.cert.pem",
            "governance.p7s",
            "permissions.p7s",
        ] {
            std::fs::write(temp.join(file), b"dummy").unwrap();
        }

        assert!(Context::validate_security_dir(&temp).is_ok());

        #[cfg(not(feature = "security"))]
        {
            let Err(err) = Context::new_with_security(DOMAIN_ID, Some(&temp)) else {
                panic!("expected new_with_security to fail without the 'security' feature");
            };
            let TransportError::DdsContext { message } = err else {
                panic!("expected DdsContext error, got {err:?}");
            };
            assert!(
                message.contains("without the 'security' feature"),
                "{message}"
            );
        }

        let _ = std::fs::remove_dir_all(&temp);
    }

    #[cfg(feature = "security")]
    fn setup_test_security_enclave() -> (std::path::PathBuf, impl Drop) {
        struct Cleaner(std::path::PathBuf);
        impl Drop for Cleaner {
            fn drop(&mut self) {
                let _ = std::fs::remove_dir_all(&self.0);
            }
        }

        let temp = std::env::temp_dir().join(format!(
            "test_sros2_enclave_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&temp).unwrap();

        // Generate a throwaway Identity CA, participant certificate, and key at test time
        // so no private keys exist in the repository (avoids false-positive secret scanner alerts).
        let (ca_pem, cert_pem, key_pem) = {
            use rcgen::{
                BasicConstraints, CertificateParams, DnType, IsCa, Issuer, KeyPair,
                PKCS_ECDSA_P256_SHA256,
            };

            let ca_key = KeyPair::generate_for(&PKCS_ECDSA_P256_SHA256).unwrap();
            let mut ca_params = CertificateParams::default();
            ca_params.is_ca = IsCa::Ca(BasicConstraints::Unconstrained);
            ca_params.distinguished_name = rcgen::DistinguishedName::new();
            ca_params
                .distinguished_name
                .push(DnType::OrganizationName, "Dora");
            ca_params
                .distinguished_name
                .push(DnType::CommonName, "DoraTestIdCA");
            let ca_cert = ca_params.self_signed(&ca_key).unwrap();

            let part_key = KeyPair::generate_for(&PKCS_ECDSA_P256_SHA256).unwrap();
            let mut part_params = CertificateParams::default();
            part_params.is_ca = IsCa::NoCa;
            // Clear the default CommonName entry so OrganizationName is first in the DER
            // RDNSequence and CommonName is second, matching `CN=dora_test_node,O=Dora`
            // parsed by x509-cert from the permissions document.
            part_params.distinguished_name = rcgen::DistinguishedName::new();
            part_params
                .distinguished_name
                .push(DnType::OrganizationName, "Dora");
            part_params
                .distinguished_name
                .push(DnType::CommonName, "dora_test_node");
            let issuer = Issuer::from_params(&ca_params, &ca_key);
            let part_cert = part_params.signed_by(&part_key, &issuer).unwrap();

            (ca_cert.pem(), part_cert.pem(), part_key.serialize_pem())
        };

        std::fs::write(temp.join("identity_ca.cert.pem"), ca_pem.as_bytes()).unwrap();
        std::fs::write(temp.join("cert.pem"), cert_pem.as_bytes()).unwrap();
        std::fs::write(temp.join("key.pem"), key_pem.as_bytes()).unwrap();
        std::fs::write(
            temp.join("permissions_ca.cert.pem"),
            include_bytes!("../../fixtures/security/permissions_ca.cert.pem.template"),
        )
        .unwrap();
        std::fs::write(
            temp.join("governance.p7s"),
            include_bytes!("../../fixtures/security/governance.p7s"),
        )
        .unwrap();
        std::fs::write(
            temp.join("permissions.p7s"),
            include_bytes!("../../fixtures/security/permissions.p7s"),
        )
        .unwrap();

        let cleaner = Cleaner(temp.clone());
        (temp, cleaner)
    }

    #[test]
    #[cfg(feature = "security")]
    fn secure_context_new_with_security_succeeds() {
        let (fixture_dir, _cleaner) = setup_test_security_enclave();

        let ctx = Context::new_with_security(DOMAIN_ID, Some(&fixture_dir));
        assert!(
            ctx.is_ok(),
            "Context::new_with_security failed: {:?}",
            ctx.err()
        );
    }

    #[test]
    #[cfg(feature = "security")]
    fn secure_context_fails_on_non_existent_directory() {
        let missing =
            std::env::temp_dir().join(format!("non_existent_security_dir_{}", std::process::id()));
        let err = Context::new_with_security(DOMAIN_ID, Some(&missing));
        assert!(err.is_err(), "non-existent security directory must fail");
    }

    #[test]
    #[cfg(feature = "security")]
    fn secure_context_fails_on_untrusted_ca() {
        let (fixture_dir, _cleaner) = setup_test_security_enclave();

        // Replace identity_ca.cert.pem with an unrelated self-signed CA so the
        // participant certificate is not signed by the configured Identity CA.
        let other_ca_key = rcgen::KeyPair::generate_for(&rcgen::PKCS_ECDSA_P256_SHA256).unwrap();
        let mut other_ca_params = rcgen::CertificateParams::default();
        other_ca_params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
        let other_ca_cert = other_ca_params.self_signed(&other_ca_key).unwrap();
        std::fs::write(
            fixture_dir.join("identity_ca.cert.pem"),
            other_ca_cert.pem().as_bytes(),
        )
        .unwrap();

        let err = Context::new_with_security(DOMAIN_ID, Some(&fixture_dir));
        assert!(
            err.is_err(),
            "Context::new_with_security must fail when certificate is not signed by identity_ca"
        );
    }
}
