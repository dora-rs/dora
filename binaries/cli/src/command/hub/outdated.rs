//! `dora hub outdated` (spec §9): compare a dataflow's locked hub pins against
//! the latest non-yanked version available in the index.

use std::path::PathBuf;

use dora_hub_client::{index::IndexCatalog, semver::Version};

use super::common::{HubContext, sanitize};
use crate::command::{Executable, build::lockfile::BuildLockfile};

/// Show hub packages whose lockfile pin is behind the index.
#[derive(Debug, clap::Args)]
pub struct Outdated {
    /// Dataflow whose lockfile to check.
    #[clap(value_name = "DATAFLOW")]
    dataflow: PathBuf,
    /// Do not refresh the index over the network; use only the cached copy.
    #[clap(long, action)]
    offline: bool,
}

impl Executable for Outdated {
    fn execute(self) -> eyre::Result<()> {
        let lockfile_path = BuildLockfile::path_for_dataflow(&self.dataflow, None);
        if !lockfile_path.exists() {
            eyre::bail!(
                "no lockfile at `{}` — run `dora build --write-lockfile {}` first",
                lockfile_path.display(),
                self.dataflow.display()
            );
        }
        let lockfile = BuildLockfile::read_from(&lockfile_path)?;
        let mut ctx = HubContext::load(self.offline)?;

        let mut checked = 0usize;
        let mut outdated = 0usize;
        let mut errored = 0usize;
        // both git-sourced and binary-sourced hub nodes carry the same hub
        // provenance (name + version), so the upgrade check is identical.
        let entries = lockfile
            .git_sources
            .iter()
            .filter_map(|(id, s)| s.hub.as_ref().map(|h| (id, h)))
            .chain(lockfile.binary_sources.iter().map(|(id, p)| (id, &p.hub)));
        for (node_id, hub) in entries {
            checked += 1;
            // The node id, hub name, and version all come from the lockfile,
            // and resolve errors embed the lockfile-derived package key — none
            // are charset-validated, so sanitize every one before echoing (a
            // hostile entry could otherwise inject terminal escapes). Treat a
            // malformed pin as "can't check".
            let node = sanitize(node_id.as_ref());
            let Some((namespace, name)) = hub.name.split_once('/') else {
                println!("{node}: malformed hub name `{}`", sanitize(&hub.name));
                errored += 1;
                continue;
            };
            let pinned = match hub.version.parse::<dora_hub_client::semver::Version>() {
                Ok(v) => v,
                Err(_) => {
                    println!(
                        "{node}: malformed pinned version `{}`",
                        sanitize(&hub.version)
                    );
                    errored += 1;
                    continue;
                }
            };

            let catalog = match ctx.catalog_for_namespace(namespace) {
                Ok(catalog) => catalog,
                Err(err) => {
                    println!(
                        "{node}: {}/{} — could not read index ({})",
                        sanitize(namespace),
                        sanitize(name),
                        sanitize(&format!("{err:#}"))
                    );
                    errored += 1;
                    continue;
                }
            };
            match newer_version(&catalog, namespace, name, &pinned) {
                Ok(Some(latest)) => {
                    outdated += 1;
                    println!(
                        "{node}: {}/{} {pinned} -> {latest} (newer available)",
                        sanitize(namespace),
                        sanitize(name),
                    );
                }
                Ok(None) => {} // up to date
                Err(err) => {
                    println!(
                        "{node}: {}/{} {pinned} — {}",
                        sanitize(namespace),
                        sanitize(name),
                        sanitize(&format!("{err:#}"))
                    );
                    errored += 1;
                }
            }
        }
        ctx.drain_warnings();

        if checked == 0 {
            println!("No hub packages pinned in {}.", lockfile_path.display());
        } else if outdated > 0 {
            println!(
                "{outdated} of {checked} hub package(s) are outdated — \
                 update the `hub:` range and rebuild to upgrade."
            );
        } else if errored == 0 {
            println!("All {checked} hub package(s) are up to date.");
        }
        // A check that couldn't complete must not read as "up to date": report
        // it and exit non-zero so a human or CI can tell the report is partial.
        if errored > 0 {
            eyre::bail!("{errored} of {checked} hub package(s) could not be checked (see above)");
        }
        Ok(())
    }
}

/// The highest non-yanked version of `namespace/name` that is newer than
/// `pinned`, or `None` when the pin is already the latest.
///
/// The dataflow's own range is ignored, so a major bump still shows as an
/// upgrade. A stable pin is only offered stable versions, as `*` would. A
/// pre-release pin is offered any newer version, pre-releases of a later
/// `major.minor.patch` included (`0.2.0-beta.1` -> `0.3.0-beta.1`), which no
/// semver requirement can express, so the versions are walked directly
/// rather than through `IndexCatalog::resolve`. As there, an unreadable
/// entry is skipped with a warning. A yanked pin with nothing newer is up to
/// date; a package the index does not hold is an error.
fn newer_version(
    catalog: &IndexCatalog,
    namespace: &str,
    name: &str,
    pinned: &Version,
) -> eyre::Result<Option<Version>> {
    let versions = catalog.versions(namespace, name)?;
    if versions.is_empty() {
        eyre::bail!("package `{namespace}/{name}` not found in the index");
    }
    // `versions()` is ascending, so walk highest-first.
    for version in versions.into_iter().rev() {
        if version <= *pinned {
            break;
        }
        if !version.pre.is_empty() && pinned.pre.is_empty() {
            continue;
        }
        match catalog.entry(namespace, name, &version) {
            Ok(entry) if !entry.yanked => return Ok(Some(version)),
            Ok(_) => {}
            Err(err) => tracing::warn!(
                "skipping unreadable index entry for `{namespace}/{name}` {version}: {err:#}"
            ),
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A catalog holding `acme/foo` at the given `(version, yanked)` pairs.
    fn catalog(versions: &[(&str, bool)]) -> (tempfile::TempDir, IndexCatalog) {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("acme/foo");
        std::fs::create_dir_all(&dir).unwrap();
        for (version, yanked) in versions {
            let yaml = format!(
                "manifest:\n  apiVersion: 1\n  name: foo\n  namespace: acme\n  \
                 runtime: python\n  entrypoint: foo\nsource:\n  \
                 git: https://github.com/acme/foo\n  \
                 rev: aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\nyanked: {yanked}\n"
            );
            std::fs::write(dir.join(format!("{version}.yml")), yaml).unwrap();
        }
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        (tmp, catalog)
    }

    fn newer(catalog: &IndexCatalog, pinned: &str) -> Option<String> {
        newer_version(catalog, "acme", "foo", &pinned.parse().unwrap())
            .unwrap()
            .map(|v| v.to_string())
    }

    #[test]
    fn stable_pin_sees_newer_stable_and_ignores_prereleases_and_yanked() {
        let (_tmp, c) = catalog(&[
            ("0.5.1", false),
            ("0.5.2", false),
            ("0.6.0", true),
            ("0.7.0-beta.1", false),
        ]);
        assert_eq!(newer(&c, "0.5.1").as_deref(), Some("0.5.2"));
        assert_eq!(newer(&c, "0.5.2"), None);
    }

    // Before the fix, `*` matched no version at all here, so the check failed
    // with "no version satisfies `*`" and the command exited non-zero.
    #[test]
    fn prerelease_only_package_reports_newer_prerelease() {
        let (_tmp, c) = catalog(&[("0.2.0-beta.1", false), ("0.2.0-beta.2", false)]);
        assert_eq!(newer(&c, "0.2.0-beta.1").as_deref(), Some("0.2.0-beta.2"));
        assert_eq!(newer(&c, "0.2.0-beta.2"), None);
    }

    // Before the fix, `*` resolved to the older stable 0.9.0, which is below
    // the pin, so the pin read as up to date and rc.2 was missed.
    #[test]
    fn prerelease_pin_sees_later_prerelease_and_later_stable() {
        let (_tmp, c) = catalog(&[
            ("0.9.0", false),
            ("1.0.0-rc.1", false),
            ("1.0.0-rc.2", false),
        ]);
        assert_eq!(newer(&c, "1.0.0-rc.1").as_deref(), Some("1.0.0-rc.2"));

        let (_tmp, c) = catalog(&[("1.0.0-rc.1", false), ("1.0.0", false), ("1.1.0", false)]);
        assert_eq!(newer(&c, "1.0.0-rc.1").as_deref(), Some("1.1.0"));
    }

    // A yanked pin with nothing newer must read as up to date, not as
    // "could not be checked".
    #[test]
    fn yanked_prerelease_pin_with_nothing_newer_is_up_to_date() {
        let (_tmp, c) = catalog(&[("0.9.0", false), ("1.0.0-rc.1", true)]);
        assert_eq!(newer(&c, "1.0.0-rc.1"), None);
    }

    // The same for a package that has only pre-releases, where `*` matches
    // nothing at all.
    #[test]
    fn yanked_pin_of_prerelease_only_package_is_up_to_date() {
        let (_tmp, c) = catalog(&[("0.2.0-beta.0", false), ("0.2.0-beta.1", true)]);
        assert_eq!(newer(&c, "0.2.0-beta.1"), None);
    }

    // Same for a stable pin with no other live stable version.
    #[test]
    fn lone_yanked_stable_pin_is_up_to_date() {
        let (_tmp, c) = catalog(&[("0.1.0", true), ("0.2.0-beta.1", false)]);
        assert_eq!(newer(&c, "0.1.0"), None);
    }

    // A pre-release-only package usually moves on by bumping the version
    // core; `>=0.2.0-beta.1` would only see pre-releases of 0.2.0.
    #[test]
    fn prerelease_pin_sees_prerelease_of_a_later_core() {
        let (_tmp, c) = catalog(&[("0.2.0-beta.1", false), ("0.3.0-beta.1", false)]);
        assert_eq!(newer(&c, "0.2.0-beta.1").as_deref(), Some("0.3.0-beta.1"));
    }

    #[test]
    fn unreadable_newer_entry_is_skipped() {
        let (tmp, c) = catalog(&[("0.5.1", false), ("0.5.2", false)]);
        std::fs::write(tmp.path().join("acme/foo/0.6.0.yml"), "not: [valid").unwrap();
        assert_eq!(newer(&c, "0.5.1").as_deref(), Some("0.5.2"));
    }

    // A package the index does not hold at all is reported as an error.
    #[test]
    fn missing_package_is_an_error() {
        let (_tmp, c) = catalog(&[("0.2.0-beta.0", false)]);
        assert!(newer_version(&c, "acme", "bar", &"0.2.0-beta.1".parse().unwrap()).is_err());
    }
}
