//! Adapter for the existing `ros2-client`/RustDDS implementation.

use std::{
    collections::HashMap,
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
        let interfaces = match std::env::var(INTERFACES_ENV) {
            Ok(value) => Some(value),
            Err(std::env::VarError::NotPresent) => None,
            Err(std::env::VarError::NotUnicode(_)) => {
                return Err(TransportError::DdsContext {
                    message: format!("{INTERFACES_ENV} is not valid UTF-8"),
                });
            }
        };
        Self::with_interfaces(domain_id, interfaces.as_deref())
    }

    /// [`Context::new`] with the value of [`INTERFACES_ENV`] passed in: only
    /// those local addresses are advertised and used, or all when `None`.
    pub(crate) fn with_interfaces(
        domain_id: u16,
        value: Option<&str>,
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

/// Error returned by [`PendingDdsRequests::try_push`] when the pending table is
/// already at capacity. Refusing the new request avoids silently evicting an
/// in-flight call whose caller is still waiting for its reply.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PendingDdsRequestsFull {
    /// Maximum number of concurrent pending requests allowed.
    pub max_pending: usize,
}

impl std::fmt::Display for PendingDdsRequestsFull {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "pending DDS request table is full (max {})",
            self.max_pending
        )
    }
}

impl std::error::Error for PendingDdsRequestsFull {}

/// Bounded tracker of in-flight DDS requests paired with their send timestamps.
///
/// Used by generated DDS service and action clients whose response pump
/// demultiplexes replies by `RmwRequestId`. Unlike an unbounded `Vec`, this
/// refuses new requests once `max_pending` are in flight (matching Zenoh's
/// backpressure instead of silently evicting live callers) and lets the
/// response pump drain expired entries so callers receive explicit timeout
/// errors rather than hanging forever.
pub struct PendingDdsRequests<T> {
    entries: std::collections::VecDeque<(T, std::time::Instant)>,
    max_pending: usize,
    timeout: Option<Duration>,
}

impl<T> PendingDdsRequests<T> {
    /// Create a tracker holding at most `max_pending` items, optionally
    /// expiring entries whose age reaches `timeout` when drained.
    pub fn new(max_pending: usize, timeout: Option<Duration>) -> Self {
        Self {
            entries: std::collections::VecDeque::new(),
            max_pending,
            timeout,
        }
    }

    /// Number of currently tracked pending requests.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether there are no currently tracked pending requests.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Whether the tracker has reached its `max_pending` limit.
    pub fn is_full(&self) -> bool {
        self.entries.len() >= self.max_pending
    }

    /// Record a new pending request at the current instant. Returns
    /// `Err(PendingDdsRequestsFull)` without evicting any in-flight request
    /// if the table is already full.
    pub fn try_push(&mut self, item: T) -> Result<(), PendingDdsRequestsFull> {
        self.try_push_at(item, std::time::Instant::now())
    }

    /// Record a new pending request stamped with `now`. Returns
    /// `Err(PendingDdsRequestsFull)` without evicting any in-flight request
    /// if the table is already full.
    pub fn try_push_at(
        &mut self,
        item: T,
        now: std::time::Instant,
    ) -> Result<(), PendingDdsRequestsFull> {
        if self.is_full() {
            return Err(PendingDdsRequestsFull {
                max_pending: self.max_pending,
            });
        }
        self.entries.push_back((item, now));
        Ok(())
    }

    /// Remove and return the first tracked entry matching `predicate`.
    ///
    /// Does not silently prune expired entries; callers should drain expired
    /// entries via [`Self::drain_expired`] so every expired request is reported
    /// back to the caller as a timeout error.
    pub fn take_matching<F>(&mut self, mut predicate: F) -> Option<T>
    where
        F: FnMut(&T) -> bool,
    {
        let pos = self.entries.iter().position(|(item, _)| predicate(item))?;
        self.entries.remove(pos).map(|(item, _)| item)
    }

    /// Remove and return all entries whose age at the current instant has
    /// reached `timeout`.
    pub fn drain_expired(&mut self) -> Vec<T> {
        self.drain_expired_at(std::time::Instant::now())
    }

    /// Remove and return all entries whose age at `now` has reached `timeout`.
    pub fn drain_expired_at(&mut self, now: std::time::Instant) -> Vec<T> {
        let Some(timeout) = self.timeout else {
            return Vec::new();
        };
        let mut expired = Vec::new();
        let mut i = 0;
        while i < self.entries.len() {
            if now.saturating_duration_since(self.entries[i].1) >= timeout {
                if let Some((item, _)) = self.entries.remove(i) {
                    expired.push(item);
                }
            } else {
                i += 1;
            }
        }
        expired
    }
}

/// Outcome of one iteration of [`pump_dds_service_response_step`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DdsServicePumpStep {
    /// Delivered a response or timeout error (caller can poll again immediately).
    Progress,
    /// No response was available and no entry expired (caller should sleep briefly).
    Idle,
    /// The caller dropped the response receiver; the pump thread should exit.
    Disconnected,
}

/// Run one poll pass of a generated DDS service client response pump.
///
/// Matches incoming responses against `pending` first so a reply already ready
/// at the timeout boundary is delivered, then drains expired entries at `now`
/// and sends an explicit timeout error on `response_tx` for each expired
/// request so the caller never hangs waiting for a dropped server reply.
pub fn pump_dds_service_response_step<Id, Res, E>(
    pending: &std::sync::Mutex<PendingDdsRequests<Id>>,
    response_tx: &flume::Sender<eyre::Result<Res>>,
    service_name: &str,
    timeout: Duration,
    now: std::time::Instant,
    recv: Result<Option<(Id, Res)>, E>,
) -> DdsServicePumpStep
where
    Id: PartialEq,
    E: std::fmt::Debug,
{
    if response_tx.is_disconnected() {
        return DdsServicePumpStep::Disconnected;
    }
    let mut step = DdsServicePumpStep::Idle;
    match recv {
        Ok(Some((req_id, response))) => {
            let is_ours = match pending.lock() {
                Ok(mut guard) => guard.take_matching(|pid| *pid == req_id).is_some(),
                Err(_) => false,
            };
            if is_ours {
                if response_tx.send(Ok(response)).is_err() {
                    return DdsServicePumpStep::Disconnected;
                }
                step = DdsServicePumpStep::Progress;
            }
        }
        Ok(None) => {}
        Err(e) => {
            if response_tx
                .send(Err(eyre::eyre!(
                    "failed to receive service response: {e:?}"
                )))
                .is_err()
            {
                return DdsServicePumpStep::Disconnected;
            }
        }
    }

    let expired = match pending.lock() {
        Ok(mut guard) => guard.drain_expired_at(now).len(),
        Err(_) => 0,
    };
    for _ in 0..expired {
        if response_tx
            .send(Err(eyre::eyre!(
                "{service_name} service request timed out after {timeout:?}"
            )))
            .is_err()
        {
            return DdsServicePumpStep::Disconnected;
        }
        step = DdsServicePumpStep::Progress;
    }
    step
}

#[cfg(test)]
mod pending_requests_tests {
    use super::{
        DdsServicePumpStep, PendingDdsRequests, PendingDdsRequestsFull,
        pump_dds_service_response_step,
    };
    use std::{
        sync::Mutex,
        time::{Duration, Instant},
    };

    #[test]
    fn refuses_new_request_when_full_without_evicting_live_callers() {
        let mut pending = PendingDdsRequests::new(2, None);
        let t0 = Instant::now();
        assert_eq!(pending.try_push_at((1u64, "goal-1"), t0), Ok(()));
        assert_eq!(pending.try_push_at((2u64, "goal-2"), t0), Ok(()));
        assert!(pending.is_full());

        // The 3rd concurrent goal is refused instead of silently evicting goal-1.
        assert_eq!(
            pending.try_push_at((3u64, "goal-3"), t0),
            Err(PendingDdsRequestsFull { max_pending: 2 })
        );
        assert_eq!(pending.len(), 2);

        // Without a timeout, long-running goals never expire.
        assert!(
            pending
                .drain_expired_at(t0 + Duration::from_secs(3600))
                .is_empty()
        );
        assert_eq!(
            pending.take_matching(|(id, _)| *id == 1),
            Some((1, "goal-1"))
        );
        assert!(!pending.is_full());

        // Once a slot frees up, a new request is accepted.
        assert_eq!(pending.try_push_at((3u64, "goal-3"), t0), Ok(()));
        assert_eq!(
            pending.take_matching(|(id, _)| *id == 2),
            Some((2, "goal-2"))
        );
        assert_eq!(
            pending.take_matching(|(id, _)| *id == 3),
            Some((3, "goal-3"))
        );
        assert!(pending.is_empty());
    }

    #[test]
    fn service_pump_notifies_caller_on_timeout_and_drops_late_reply() {
        let timeout = Duration::from_secs(30);
        let pending = Mutex::new(PendingDdsRequests::new(4, Some(timeout)));
        let (tx, rx) = flume::bounded::<eyre::Result<i64>>(4);
        let t0 = Instant::now();

        pending.lock().unwrap().try_push_at(10u64, t0).unwrap();
        pending
            .lock()
            .unwrap()
            .try_push_at(20u64, t0 + Duration::from_secs(20))
            .unwrap();

        // At t0 + 31s, request 10 has timed out while request 20 (11s old) is still live.
        let t1 = t0 + Duration::from_secs(31);
        let step = pump_dds_service_response_step::<u64, i64, &str>(
            &pending,
            &tx,
            "AddTwoInts",
            timeout,
            t1,
            Ok(None),
        );
        assert_eq!(step, DdsServicePumpStep::Progress);
        let err = rx
            .try_recv()
            .expect("caller must receive timeout event")
            .expect_err("timeout event must be Err");
        assert!(
            err.to_string()
                .contains("AddTwoInts service request timed out"),
            "unexpected error: {err}"
        );
        assert_eq!(pending.lock().unwrap().len(), 1);

        // A late reply for expired request 10 is ignored; request 20's reply is delivered.
        let late = pump_dds_service_response_step::<u64, i64, &str>(
            &pending,
            &tx,
            "AddTwoInts",
            timeout,
            t1 + Duration::from_secs(1),
            Ok(Some((10u64, 999))),
        );
        assert_eq!(late, DdsServicePumpStep::Idle);
        assert!(rx.try_recv().is_err());

        let live = pump_dds_service_response_step::<u64, i64, &str>(
            &pending,
            &tx,
            "AddTwoInts",
            timeout,
            t1 + Duration::from_secs(1),
            Ok(Some((20u64, 42))),
        );
        assert_eq!(live, DdsServicePumpStep::Progress);
        assert_eq!(rx.try_recv().unwrap().unwrap(), 42);
        assert!(pending.lock().unwrap().is_empty());
    }

    #[test]
    fn service_pump_delivers_ready_reply_before_expiring_at_boundary() {
        let timeout = Duration::from_secs(30);
        let pending = Mutex::new(PendingDdsRequests::new(4, Some(timeout)));
        let (tx, rx) = flume::bounded::<eyre::Result<i64>>(4);
        let t0 = Instant::now();

        pending.lock().unwrap().try_push_at(1u64, t0).unwrap();

        let step = pump_dds_service_response_step::<u64, i64, &str>(
            &pending,
            &tx,
            "AddTwoInts",
            timeout,
            t0 + timeout,
            Ok(Some((1u64, 7))),
        );
        assert_eq!(step, DdsServicePumpStep::Progress);
        assert_eq!(rx.try_recv().unwrap().unwrap(), 7);
        assert!(rx.try_recv().is_err());
        assert!(pending.lock().unwrap().is_empty());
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
}
