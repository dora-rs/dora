//! Parsing of `hub:` package references (spec §7.2):
//! `[<namespace>/]<name>@<semver-req>`.

use semver::VersionReq;

use crate::OFFICIAL_NAMESPACE;

/// A parsed `hub:` reference. Bare names are official-namespace shorthand:
/// `dora-yolo@^0.5` means exactly `dora-rs/dora-yolo@^0.5`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackageRef {
    /// Index namespace (`dora-rs` when the reference was written bare),
    /// lowercased by [`PackageRef::parse`].
    pub namespace: String,
    /// Package name within the namespace, lowercased by [`PackageRef::parse`].
    pub name: String,
    /// Requested version range.
    pub requirement: VersionReq,
}

impl PackageRef {
    /// Parse a reference like `dora-yolo@^0.5` or `acme/lidar-fusion@2.1`.
    ///
    /// A bare name (no `namespace/` prefix) is shorthand for the official
    /// [`OFFICIAL_NAMESPACE`](crate::OFFICIAL_NAMESPACE), and an omitted
    /// `@version-req` means "any version" ([`VersionReq::STAR`]). Namespaces
    /// and package names are lowercase, so both are ASCII-lowercased:
    /// `ACME/Lidar` is `acme/lidar`, and resolves against the index `acme` is
    /// bound to.
    ///
    /// # Examples
    ///
    /// ```
    /// use dora_hub_client::reference::PackageRef;
    /// use dora_hub_client::semver::VersionReq;
    ///
    /// // Bare name → official-namespace shorthand.
    /// let bare = PackageRef::parse("dora-yolo@^0.5")?;
    /// assert_eq!(bare.namespace, "dora-rs");
    /// assert_eq!(bare.name, "dora-yolo");
    /// assert_eq!(bare.key(), "dora-rs/dora-yolo");
    ///
    /// // Explicit namespace is kept; namespace and name are lowercased.
    /// let namespaced = PackageRef::parse("acme/lidar-fusion@2.1")?;
    /// assert_eq!(namespaced.key(), "acme/lidar-fusion");
    /// assert_eq!(PackageRef::parse("ACME/Lidar-Fusion@2.1")?, namespaced);
    ///
    /// // No `@version-req` means any version.
    /// assert_eq!(PackageRef::parse("dora-yolo")?.requirement, VersionReq::STAR);
    /// # Ok::<(), eyre::Report>(())
    /// ```
    pub fn parse(reference: &str) -> eyre::Result<Self> {
        let (path, requirement) = match reference.split_once('@') {
            Some((path, req)) => {
                let requirement = VersionReq::parse(req.trim()).map_err(|e| {
                    eyre::eyre!("invalid version requirement `{}`: {e}", req.trim())
                })?;
                (path.trim(), requirement)
            }
            // a bare `hub: dora-yolo` means any version
            None => (reference.trim(), VersionReq::STAR),
        };
        if path.is_empty() {
            eyre::bail!("empty package reference");
        }
        let (namespace, name) = match path.split_once('/') {
            Some((namespace, name)) => {
                if name.contains('/') {
                    eyre::bail!(
                        "invalid package reference `{reference}`: \
                         expected `[namespace/]name@version-req`"
                    );
                }
                (namespace, name)
            }
            None => (OFFICIAL_NAMESPACE, path),
        };
        if namespace.is_empty() || name.is_empty() {
            eyre::bail!("invalid package reference `{reference}`: empty namespace or name");
        }
        // Namespaces are lowercase (`hub.toml` bindings and published
        // manifests are checked for it). Kept as written, `ACME` would miss an
        // `acme` binding and resolve against the official index, where a
        // case-insensitive filesystem (macOS, Windows) opens the public
        // `acme/<name>` entry for the catalog path `ACME/<name>`.
        let namespace = namespace.to_ascii_lowercase();
        // Package names are lowercase too (enforced at publish). Kept as
        // written, `Lidar` would resolve on case-insensitive filesystems but
        // fail on Linux, and `key()` would diverge from the on-disk entry,
        // breaking provenance, lockfile and `--hub-override` lookups.
        let name = name.to_ascii_lowercase();
        // Lowercasing is not the only alias a filesystem allows: Windows drops
        // a trailing `.` from a path component, so `acme.` would also miss the
        // `acme` binding, resolve against the official index, and open the
        // public `acme/<name>` entry there. Accept only what a published
        // package can be named: lowercase, with no leading or trailing
        // punctuation, so neither kind of alias can parse.
        if let Some(problem) = dora_core::manifest::validate::check_namespace(&namespace) {
            eyre::bail!("invalid package reference `{reference}`: namespace {problem}");
        }
        if let Some(problem) = dora_core::manifest::validate::check_package_name(&name) {
            eyre::bail!("invalid package reference `{reference}`: package name {problem}");
        }
        Ok(Self {
            namespace,
            name,
            requirement,
        })
    }

    /// The index key `namespace/name`.
    pub fn key(&self) -> String {
        format!("{}/{}", self.namespace, self.name)
    }
}

impl std::fmt::Display for PackageRef {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}/{}@{}", self.namespace, self.name, self.requirement)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bare_name_is_official_shorthand() {
        let r = PackageRef::parse("dora-yolo@^0.5").unwrap();
        assert_eq!(r.namespace, "dora-rs");
        assert_eq!(r.name, "dora-yolo");
        assert_eq!(r.requirement, VersionReq::parse("^0.5").unwrap());
    }

    #[test]
    fn namespaced_reference() {
        let r = PackageRef::parse("acme/lidar-fusion@2.1").unwrap();
        assert_eq!(r.namespace, "acme");
        assert_eq!(r.name, "lidar-fusion");
        assert_eq!(r.key(), "acme/lidar-fusion");
    }

    #[test]
    fn missing_requirement_means_any() {
        let r = PackageRef::parse("dora-yolo").unwrap();
        assert_eq!(r.requirement, VersionReq::STAR);
    }

    #[test]
    fn full_semver_req_syntax() {
        for req in [">=0.5, <0.7", "=1.2.3", "~0.4", "*"] {
            PackageRef::parse(&format!("x@{req}")).unwrap_or_else(|e| panic!("{req}: {e}"));
        }
    }

    #[test]
    fn namespace_and_name_are_lowercased() {
        let r = PackageRef::parse("ACME/Lidar@1").unwrap();
        assert_eq!(r.namespace, "acme");
        assert_eq!(r.name, "lidar");
        assert_eq!(r.key(), "acme/lidar");
        assert_eq!(r, PackageRef::parse("acme/lidar@1").unwrap());
        assert_eq!(r.to_string(), "acme/lidar@^1");
        assert_eq!(PackageRef::parse(&r.to_string()).unwrap(), r);
    }

    #[test]
    fn rejects_malformed() {
        for bad in ["", "@1.0", "a/b/c@1", "a/@1", "/b@1", "x@not-a-req"] {
            assert!(PackageRef::parse(bad).is_err(), "{bad:?} should fail");
        }
    }

    /// A namespace or name a filesystem reads as another one must not parse:
    /// Windows strips a trailing `.`, so `acme./lidar` would skip the `acme`
    /// binding and open the official index's public `acme/lidar` entry.
    #[test]
    fn rejects_filesystem_aliases() {
        for bad in [
            "acme./lidar@1",
            "acme/lidar.@1",
            "acme_/lidar@1",
            "ac.me/lidar@1",
            "-acme/lidar@1",
            "acme/-lidar@1",
            "acme /lidar@1",
            "lidar.",
        ] {
            let err = PackageRef::parse(bad).expect_err(bad).to_string();
            assert!(err.contains("invalid package reference"), "{bad:?}: {err}");
        }
        // Real names keep parsing, including `_` and `.` inside a name.
        let r = PackageRef::parse("acme-labs/lidar_fusion.v2@1").unwrap();
        assert_eq!(r.key(), "acme-labs/lidar_fusion.v2");
    }
}
