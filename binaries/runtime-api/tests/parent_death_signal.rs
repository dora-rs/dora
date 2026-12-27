//! `runtime-api::main` must clear the daemon's parent-death signal on the thread
//! that calls it (dora-rs/dora#4703).
//!
//! Built with `harness = false`: libtest runs tests on spawned threads, and
//! this is about the process's main thread.

#[cfg(target_os = "linux")]
fn main() {
    use dora_message::{
        descriptor::OperatorDefinition,
        node_config::{NodeConfigV2, RuntimeConfigV2},
    };
    use dora_runtime_api::{OperatorRunner, RunnerGuard, RuntimeHandle};

    fn pdeathsig() -> libc::c_int {
        let mut signal: libc::c_int = -1;
        // SAFETY: `PR_GET_PDEATHSIG` writes one `c_int` through a valid pointer;
        // trailing zeros satisfy the 5-argument `prctl(2)` ABI.
        let ret = unsafe {
            libc::prctl(
                libc::PR_GET_PDEATHSIG,
                &mut signal as *mut libc::c_int,
                0 as libc::c_ulong,
                0 as libc::c_ulong,
                0 as libc::c_ulong,
            )
        };
        assert_eq!(ret, 0, "PR_GET_PDEATHSIG failed");
        signal
    }

    /// Stops `main` as soon as it has looked, so no daemon is needed.
    struct Probe;

    impl OperatorRunner for Probe {
        fn run_operator(
            &self,
            _: &dora_message::id::NodeId,
            _: OperatorDefinition,
            _: flume::Receiver<dora_node_api::Event>,
            _: RuntimeHandle,
            _: tokio::sync::oneshot::Sender<eyre::Result<()>>,
            _: &dora_core::descriptor::Descriptor,
        ) -> eyre::Result<RunnerGuard> {
            eyre::bail!("pdeathsig={}", pdeathsig())
        }
    }

    let node = NodeConfigV2::new(
        Default::default(),
        "runtime".to_owned().into(),
        serde_yaml::from_str("{}").unwrap(),
        None,
        serde_yaml::from_str("nodes: []").unwrap(),
        false,
    );
    let operator: OperatorDefinition =
        serde_yaml::from_str("id: probe\nshared-library: probe").unwrap();
    let config = serde_yaml::to_string(&RuntimeConfigV2::new(node, vec![operator])).unwrap();

    // SAFETY: nothing else is running yet, so no thread reads the environment
    // concurrently; `prctl` only changes this thread's parent-death signal.
    unsafe {
        std::env::set_var("DORA_RUNTIME_CONFIG", config);
        std::env::set_var("DORA_RUN_PARENT_PID", libc::getppid().to_string());
        let ret = libc::prctl(
            libc::PR_SET_PDEATHSIG,
            libc::SIGKILL as libc::c_ulong,
            0 as libc::c_ulong,
            0 as libc::c_ulong,
            0 as libc::c_ulong,
        );
        assert_eq!(ret, 0, "PR_SET_PDEATHSIG failed");
    }
    assert_eq!(pdeathsig(), libc::SIGKILL);

    let error = dora_runtime_api::main(Probe).expect_err("the probe always fails");
    let report = format!("{error:?}");
    assert!(
        report.contains("pdeathsig=0"),
        "main thread still has the parent-death signal: {report}"
    );
}

#[cfg(not(target_os = "linux"))]
fn main() {}
