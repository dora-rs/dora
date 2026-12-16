//! The locks and atomics that the Shuttle tests swap for Shuttle's own.
//!
//! [Shuttle](https://docs.rs/shuttle) can only switch threads, and so only
//! find a bad interleaving, at an operation on one of its own primitives. The
//! modules it tests import their locks and atomics from here: the real `std`
//! types in every build, except the crate's unit tests compiled with
//! `--cfg dora_shuttle` (`make qa-shuttle`), which get Shuttle's. Every other
//! test panics in that build, because Shuttle's primitives only work inside a
//! Shuttle run, so `make qa-shuttle` runs only the `shuttle_` tests.
//!
//! Shuttle runs every atomic operation as `SeqCst`, so it cannot find a bug
//! that needs a weaker ordering. It also never switches threads inside
//! `Arc` and `Weak` (`Arc` drops, `Weak::upgrade`, `strong_count`), which
//! stay `std` because Shuttle has no versions of them.

#[cfg(not(all(test, dora_shuttle)))]
pub(crate) use std::sync::{
    Mutex, MutexGuard,
    atomic::{AtomicBool, AtomicU64},
};

#[cfg(all(test, dora_shuttle))]
pub(crate) use shuttle::sync::{
    Mutex, MutexGuard,
    atomic::{AtomicBool, AtomicU64},
};

/// Runs `test` under Shuttle's random scheduler and then under PCT, which
/// finds bugs that need a few specific thread switches more reliably.
#[cfg(all(test, dora_shuttle))]
pub(crate) fn check(test: impl Fn() + Send + Sync + 'static) {
    const ITERATIONS: usize = 2_000;
    let test = std::sync::Arc::new(test);
    let random = test.clone();
    shuttle::check_random(move || random(), ITERATIONS);
    shuttle::check_pct(move || test(), ITERATIONS, 3);
}
