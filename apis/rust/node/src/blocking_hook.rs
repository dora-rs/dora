//! Lets a caller run the node's blocking waits on the daemon its own way.
//!
//! A node writes each request to its daemon over a blocking socket. The write
//! returns at once while the daemon reads it, but it blocks once the daemon
//! stops reading and the socket buffers are full. A caller that holds a lock of
//! its own while it calls the node, such as the Python GIL, should not keep
//! that lock while it waits: every other thread that needs it would stop too
//! (dora-rs/dora#4378).
//!
//! [`with_hook`] installs a hook for the current thread. When a daemon write
//! would block, the node passes the blocking rest of the write to the hook,
//! which runs it, for example after releasing its lock. A write that does not
//! block never calls the hook.
//!
//! With a hook installed, each daemon write first tries to write without
//! blocking, which switches the socket to non-blocking mode and back: two
//! extra system calls per write. They took about 0.25 µs together on Linux
//! and the whole write about 0.5 µs longer on macOS, against about 75 µs for
//! a Python `send_output`. Without a hook, nothing changes.
//!
//! This exists for the dora Python bindings. It is `#[doc(hidden)]` and not
//! part of the 1.x API guarantee, so it may change in a minor release.

use std::cell::Cell;

/// The signature of a hook for [`with_hook`].
///
/// The node calls the hook with the blocking rest of a daemon write, and the
/// hook must call it, for example after releasing a lock of its own. This
/// type cannot enforce that: [`run_blocking`] panics if the hook returns
/// without calling it, and ignores any call after the first.
///
/// # Safety
///
/// A hook is `unsafe` to call because it may rely on what it is given: the
/// caller promises that the closure only waits on the daemon connection and
/// does not call back into code that needs what a hook releases (the Python
/// bindings' hook releases the GIL, so the closure must not call into
/// Python). [`run_blocking`] passes that promise on to its own caller.
pub type Hook = unsafe fn(&mut dyn FnMut());

thread_local! {
    static HOOK: Cell<Option<Hook>> = const { Cell::new(None) };
}

/// Runs `f` with `hook` installed for the current thread, then restores the
/// hook that was installed before, also when `f` panics.
///
/// The standard library has no scoped thread-local: no `LocalKey` method
/// sets a value for the length of a closure. So this is `LocalKey::replace`
/// with a guard that puts the old value back.
///
/// # Safety
///
/// Calling `hook` must be sound whenever the caller of [`run_blocking`] keeps
/// the [`Hook`] contract, on this thread, at any point while `f` runs.
pub unsafe fn with_hook<R>(hook: Hook, f: impl FnOnce() -> R) -> R {
    // TODO: once the MSRV reaches 1.100, replace `Restore` with
    // `std::mem::DropGuard::new(HOOK.replace(Some(hook)), |old| HOOK.set(old))`.
    struct Restore(Option<Hook>);
    impl Drop for Restore {
        fn drop(&mut self) {
            HOOK.set(self.0);
        }
    }
    let _restore = Restore(HOOK.replace(Some(hook)));
    f()
}

/// Whether a hook is installed for the current thread.
pub(crate) fn installed() -> bool {
    HOOK.get().is_some()
}

/// Runs `blocking` through the current thread's hook, or directly when none
/// is installed.
///
/// The node calls this for a daemon write that would block. It is public so
/// that a caller can test its hook with a write that blocks on purpose.
///
/// # Safety
///
/// `blocking` must only wait on I/O, such as the daemon connection, and must
/// not call into Python or other code whose locks a [`Hook`] may release
/// while it runs.
pub unsafe fn run_blocking(mut blocking: impl FnMut()) {
    match HOOK.get() {
        Some(hook) => {
            let mut ran = false;
            let mut once = || {
                if !ran {
                    ran = true;
                    blocking();
                }
            };
            // SAFETY: `once` only runs `blocking`, which keeps the promise
            // `Hook` asks for (this function's own contract).
            unsafe { hook(&mut once) };
            assert!(
                ran,
                "a blocking hook must run the blocking part it is given"
            );
        }
        None => blocking(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    static CALLS: AtomicUsize = AtomicUsize::new(0);

    fn counting_hook(blocking: &mut dyn FnMut()) {
        CALLS.fetch_add(1, Ordering::SeqCst);
        blocking();
    }

    #[test]
    fn the_hook_runs_the_blocking_part_and_is_removed_afterwards() {
        CALLS.store(0, Ordering::SeqCst);
        let mut ran = 0;
        // SAFETY: the closure only counts.
        // SAFETY: `counting_hook` has no requirements beyond the `Hook`
        // contract, and the closure only counts.
        unsafe { with_hook(counting_hook, || run_blocking(|| ran += 1)) };
        assert_eq!((ran, CALLS.load(Ordering::SeqCst)), (1, 1));

        assert!(!installed());
        // SAFETY: the closure only counts.
        unsafe { run_blocking(|| ran += 1) };
        assert_eq!((ran, CALLS.load(Ordering::SeqCst)), (2, 1));
    }

    #[test]
    fn the_previous_hook_is_restored_after_a_panic() {
        // SAFETY: `counting_hook` has no requirements beyond the `Hook`
        // contract.
        let result =
            std::panic::catch_unwind(|| unsafe { with_hook(counting_hook, || panic!("in f")) });
        assert!(result.is_err());
        assert!(!installed());
    }
}
