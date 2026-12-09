//! Ending the processes a node leaves running when its own process exits.
//!
//! Nodes are spawned as process-group leaders (`ProcessGroup::leader()`), so
//! everything a node starts lands in a group whose id is the node's pid. The
//! stop ladder and the destroy reaper already signal that whole group, but a
//! node that exits by itself used to leave its descendants running: a
//! background helper, a `sh -c 'server &'` child, a worker pool that outlived
//! its parent. Those kept holding ports, devices and shared memory, kept the
//! node's stdout and stderr open (so the daemon's log readers, and with them
//! the node's `NodeProcessFinished`, waited for them), and overlapped with the
//! next incarnation after a restart.
//!
//! Once the node's own process has exited and been reaped, the wait task calls
//! [`end_leftover_group`]: `SIGTERM` to the group, a short grace period for the
//! leftovers to exit, then `SIGKILL` for whatever is still there. It runs
//! before the node is reported finished, so restarts and dataflow completion
//! only proceed once the old process tree is gone.
//!
//! # What this does not reach
//!
//! A descendant that left the group, by calling `setsid` or `setpgid` (as
//! daemonizing tools and some process supervisors do), is not signalled.
//!
//! # Pid reuse
//!
//! The node's pid has already been reaped when this runs. While the group has
//! any member, the kernel does not hand that number out again (POSIX forbids
//! reusing a pid that is still a process-group id), so a signal can only reach
//! our group. Every signal is preceded by an existence probe, and the loop
//! stops as soon as the group is empty. What remains is the window between a
//! probe that found members and the signal right after it: if the last member
//! exits there, *and* the freed number is handed to a new process that makes
//! itself the leader of a group with that id, the signal would reach it. Pids
//! are allocated sequentially, so that needs the pid space to wrap within that
//! window.

use dora_message::common::LogLevel;
use std::time::Duration;

/// How long leftovers get to exit after `SIGTERM` before they are killed.
pub(crate) const LEFTOVER_TERM_GRACE: Duration = Duration::from_secs(2);

/// How often the group is re-checked during the grace period.
const POLL_INTERVAL: Duration = Duration::from_millis(50);

/// What [`end_leftover_group`] had to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LeftoverOutcome {
    /// The group was already empty; nothing was signalled.
    None,
    /// The leftovers exited after `SIGTERM`.
    Terminated,
    /// Some leftovers outlived the grace period and were sent `SIGKILL`.
    Killed,
    /// The group has members this process may not signal (`EPERM`), for
    /// example a setuid helper.
    NotPermitted,
}

impl LeftoverOutcome {
    /// What to tell the node's log about the leftovers, if there were any.
    pub(crate) fn report(self) -> Option<(LogLevel, &'static str)> {
        match self {
            Self::None => None,
            Self::Terminated => Some((LogLevel::Info, "they were ended with SIGTERM")),
            Self::Killed => Some((
                LogLevel::Warn,
                "they ignored SIGTERM and were killed with SIGKILL",
            )),
            Self::NotPermitted => Some((
                LogLevel::Warn,
                "the daemon may not signal them, so they keep running",
            )),
        }
    }
}

/// Ends every process still in the process group `pgid` after the node that
/// led it has exited, giving them [`LEFTOVER_TERM_GRACE`] between `SIGTERM`
/// and `SIGKILL`. See the module docs.
///
/// `pgid` is the node's pid. Values that do not name a single process group
/// (0, 1, or anything above `i32::MAX`) are refused, since `killpg` would
/// read them as "our own group" or worse.
pub(crate) async fn end_leftover_group(pgid: u32) -> LeftoverOutcome {
    let Some(pgid) = i32::try_from(pgid).ok().filter(|&pgid| pgid > 1) else {
        return LeftoverOutcome::None;
    };

    match probe(pgid) {
        Probe::Empty => return LeftoverOutcome::None,
        Probe::NotPermitted => return LeftoverOutcome::NotPermitted,
        Probe::Members => {}
    }
    if !signal(pgid, libc::SIGTERM) {
        // The group emptied between the probe and the signal.
        return LeftoverOutcome::None;
    }

    let deadline = tokio::time::Instant::now() + LEFTOVER_TERM_GRACE;
    loop {
        tokio::time::sleep(POLL_INTERVAL).await;
        match probe(pgid) {
            Probe::Empty => return LeftoverOutcome::Terminated,
            Probe::NotPermitted => return LeftoverOutcome::NotPermitted,
            Probe::Members if tokio::time::Instant::now() >= deadline => break,
            Probe::Members => {}
        }
    }

    if signal(pgid, libc::SIGKILL) {
        LeftoverOutcome::Killed
    } else {
        LeftoverOutcome::Terminated
    }
}

enum Probe {
    Members,
    Empty,
    NotPermitted,
}

/// Whether any process is still running in group `pgid`.
///
/// Signal 0 runs the existence and permission checks without delivering
/// anything. It also counts zombies: a leftover that died but that its new
/// parent has not reaped. That happens whenever the leftover was reparented to
/// a pid 1 that does not reap, as in a container started without an init. On
/// Linux such a group is checked once more in `/proc`, so a group of only
/// zombies counts as empty instead of holding the grace period open and being
/// reported as killed.
fn probe(pgid: i32) -> Probe {
    // SAFETY: `kill` has no memory-safety preconditions, and signal 0
    // delivers nothing.
    if unsafe { libc::kill(-pgid, 0) } == 0 {
        #[cfg(target_os = "linux")]
        if !has_live_member(pgid) {
            return Probe::Empty;
        }
        return Probe::Members;
    }
    match std::io::Error::last_os_error().raw_os_error() {
        Some(libc::EPERM) => Probe::NotPermitted,
        _ => Probe::Empty,
    }
}

/// Whether `/proc` lists a process in group `pgid` that is not a zombie.
///
/// Answers `true` when `/proc` cannot be read, so the caller falls back to
/// what `kill` reported.
#[cfg(target_os = "linux")]
fn has_live_member(pgid: i32) -> bool {
    let Ok(entries) = std::fs::read_dir("/proc") else {
        return true;
    };
    entries.flatten().any(|entry| {
        let is_pid = entry
            .file_name()
            .to_str()
            .is_some_and(|name| name.bytes().all(|b| b.is_ascii_digit()));
        is_pid
            && std::fs::read_to_string(entry.path().join("stat"))
                .ok()
                .and_then(|stat| parse_stat(&stat))
                .is_some_and(|(state, group)| group == pgid && state != 'Z')
    })
}

/// The state and process group from a `/proc/<pid>/stat` line.
///
/// The command name is in parentheses and may itself contain spaces and
/// parentheses, so the fields are read after its last `)`: state, ppid, pgrp.
#[cfg(target_os = "linux")]
fn parse_stat(stat: &str) -> Option<(char, i32)> {
    let (_, rest) = stat.rsplit_once(')')?;
    let mut fields = rest.split_whitespace();
    let state = fields.next()?.chars().next()?;
    // Skip ppid.
    let group = fields.nth(1)?.parse().ok()?;
    Some((state, group))
}

/// Sends `sig` to group `pgid`; `false` if no member received it.
fn signal(pgid: i32, sig: libc::c_int) -> bool {
    // SAFETY: `killpg` has no memory-safety preconditions. `pgid` is a group
    // the daemon created for a node, checked to be > 1 by the caller; see the
    // module docs on pid reuse.
    unsafe { libc::killpg(pgid, sig) == 0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::process::CommandExt;

    /// 0 and 1 would make `killpg` signal the daemon's own group or init's,
    /// so they must be refused before anything is sent.
    #[tokio::test]
    async fn refuses_group_ids_that_are_not_a_node_group() {
        for pgid in [0, 1, u32::MAX] {
            assert_eq!(end_leftover_group(pgid).await, LeftoverOutcome::None);
        }
    }

    /// A group whose only member, the leader, has exited and been reaped is
    /// left alone and costs no grace period.
    #[tokio::test]
    async fn an_empty_group_is_not_signalled() {
        let mut leader = std::process::Command::new("true")
            .process_group(0)
            .spawn()
            .expect("spawn true");
        let pgid = leader.id();
        leader.wait().expect("wait for true");

        let started = std::time::Instant::now();
        assert_eq!(end_leftover_group(pgid).await, LeftoverOutcome::None);
        assert!(started.elapsed() < LEFTOVER_TERM_GRACE);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn parses_state_and_group_after_the_command_name() {
        assert_eq!(
            parse_stat("4242 (sh) S 1 4240 4240 0 -1 4194560"),
            Some(('S', 4240))
        );
        // A command name may contain spaces and parentheses.
        assert_eq!(parse_stat("4242 (a ) b (c)) Z 1 77 77 0"), Some(('Z', 77)));
        assert_eq!(parse_stat("4242 (sh"), None);
    }
}
