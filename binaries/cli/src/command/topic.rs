use crate::command::{
    Executable,
    topic::{echo::Echo, hz::Hz, info::Info, list::List, pub_::Pub},
};

mod echo;
mod hz;
mod info;
mod list;
mod pub_;
pub(crate) mod selector;

/// Manage and inspect dataflow topics.
#[derive(Debug, clap::Subcommand)]
pub enum Topic {
    List(List),
    Echo(Echo),
    Hz(Hz),
    Info(Info),
    Pub(Pub),
}

impl Executable for Topic {
    fn execute(self) -> eyre::Result<()> {
        match self {
            Topic::List(cmd) => cmd.execute(),
            Topic::Echo(cmd) => cmd.execute(),
            Topic::Hz(cmd) => cmd.execute(),
            Topic::Info(cmd) => cmd.execute(),
            Topic::Pub(cmd) => cmd.execute(),
        }
    }
}

/// Tell the user, on stderr, why a subscription may have received nothing:
/// debug inspection is off, or, on the direct zenoh path (a nil
/// `subscription_id`), the daemons' zenoh `namespace` or access control shuts
/// the CLI out, which `DORA_TOPIC_DIRECT=off` gets around.
fn print_no_data_hint(subscription_id: uuid::Uuid) {
    use colored::Colorize;
    eprintln!(
        "{}: no topic data received during the wait window. Ensure `debug.enable_debug_inspection: true` is enabled on the dataflow.",
        "hint".yellow().bold(),
    );
    if subscription_id.is_nil() {
        eprintln!(
            "{}: if it is, set `DORA_TOPIC_DIRECT=off` to read the topic through the coordinator instead.",
            "hint".yellow().bold(),
        );
    }
}

/// [`print_no_data_hint`], if no frame reached the subscription's receiver.
fn hint_if_no_data(frames: &crate::ws_client::DroppedFrames, subscription_id: uuid::Uuid) {
    if frames.delivered() == 0 {
        print_no_data_hint(subscription_id);
    }
}

/// Run `f`, turning a panic inside arrow into the error `"{what}: {reason}"`.
fn catch_arrow_panic<T>(what: &str, f: impl FnOnce() -> eyre::Result<T>) -> eyre::Result<T> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).unwrap_or_else(|panic| {
        let reason = panic
            .downcast_ref::<&str>()
            .copied()
            .or_else(|| panic.downcast_ref::<String>().map(String::as_str))
            .unwrap_or("unknown reason");
        Err(eyre::eyre!("{what}: {reason}"))
    })
}
