//! Client for the Dora Hub package index (docs/plan-node-hub.md §7).
//!
//! The index is a git-hosted catalog mapping `namespace/name@version` to a
//! node manifest plus a source pointer. This crate provides:
//!
//! - [`reference`]: parsing `[<namespace>/]<name>@<semver-req>` references,
//! - [`index`]: the on-disk catalog format and semver/yank resolution,
//! - [`config`]: `hub.toml` multi-index configuration with namespace binding,
//! - [`transport`]: sparse-clone fetch and refresh of remote indexes.
//!
//! Everything network-facing lives in [`transport`]; the rest are pure
//! functions over parsed data, usable against fixture directories in tests.

pub mod config;
pub mod index;
pub mod reference;
pub mod transport;

// re-exported so consumers can name version types without a separate dep
pub use semver;

/// Strip control and bidirectional/format characters from untrusted text
/// (index content, a remote's git output) before it reaches a terminal.
/// Newlines are dropped too; see [`sanitize_lines`] for multi-line text.
///
/// The filter itself is [`dora_core::sanitize_for_terminal`], so the hub
/// client, the manifest validator and the build helpers in `dora-core` can
/// never disagree on what is stripped.
pub fn sanitize(s: &str) -> String {
    dora_core::sanitize_for_terminal(s)
}

/// [`sanitize`] each line of `s`, keeping the line breaks (normalized to `\n`).
pub fn sanitize_lines(s: &str) -> String {
    s.lines().map(sanitize).collect::<Vec<_>>().join("\n")
}

/// The namespace bare package names resolve to (spec §7.2).
pub const OFFICIAL_NAMESPACE: &str = "dora-rs";

/// True for a local-filesystem repository path (as opposed to a remote
/// transport URL): a Unix absolute path (`/repo`) or a Windows drive-letter
/// absolute path (`C:\repo` / `C:/repo`). UNC paths (`\\host\share`) are
/// deliberately excluded — they are remote SMB locations, not vetted local
/// repos. Windows reads any two leading separators as a UNC prefix, so the
/// forward-slash (`//host/share`) and mixed (`/\host\share`) spellings are
/// excluded too. This only classifies bare paths: an explicit `file://` URL
/// is a scheme the caller chose (`validate_git_url` accepts it, and the
/// untrusted validator gates it as local), so a `file://host/share` URL is
/// not rejected here. Used by both validators so the trusted/untrusted "is this
/// local?" decisions can never disagree (a Windows path the trusted validator
/// accepts must also trip the untrusted local-source gate).
fn is_local_path(url: &str) -> bool {
    if let Some(rest) = url.strip_prefix('/') {
        return !rest.starts_with(['/', '\\']);
    }
    let b = url.as_bytes();
    b.len() >= 3 && b[0].is_ascii_alphabetic() && b[1] == b':' && (b[2] == b'/' || b[2] == b'\\')
}

/// Rewrite a local-filesystem repo path into its `file://` URL, or `None` for
/// anything that is not a local path (a remote/scp URL, a relative path).
///
/// `git` accepts a bare path directly, but consumers that parse the source with
/// `url::Url` (the CLI build's `GitManager`) read `C:\repo` as a `c:` URL and
/// reject `/repo` outright. Sharing this with [`is_local_path`] keeps the set of
/// paths the validators accept and the set the build can normalize identical.
pub fn local_path_to_file_url(url: &str) -> Option<String> {
    if !is_local_path(url) {
        return None;
    }
    // `\` is the Windows separator (becomes `/`); the remaining bytes are
    // percent-encoded so a URL delimiter inside a legitimate path (`/tmp/a#b`,
    // `C:\a?b`) cannot become a fragment/query and truncate the path when the
    // build re-parses it with `url::Url` — two distinct repos would otherwise
    // collapse to the same clone dir.
    let encoded = percent_encode_path(&url.replace('\\', "/"));
    // Unix `/srv/repo` -> `file:///srv/repo`; Windows `C:/repo` -> `file:///C:/repo`.
    Some(if encoded.starts_with('/') {
        format!("file://{encoded}")
    } else {
        format!("file:///{encoded}")
    })
}

/// Percent-encode every byte of a path that is not an RFC 3986 `pchar` or the
/// `/` separator, yielding a well-formed URL path. Non-ASCII bytes (UTF-8) are
/// encoded byte-by-byte, as URLs require.
fn percent_encode_path(path: &str) -> String {
    let mut out = String::with_capacity(path.len());
    for &b in path.as_bytes() {
        let keep = b.is_ascii_alphanumeric()
            || matches!(
                b,
                // unreserved
                b'-' | b'.' | b'_' | b'~'
                // sub-delims
                | b'!' | b'$' | b'&' | b'\'' | b'(' | b')' | b'*' | b'+' | b',' | b';' | b'='
                // pchar extras + path separator
                | b':' | b'@' | b'/'
            );
        if keep {
            out.push(b as char);
        } else {
            // table index is a nibble (0..=15), so this never panics
            const HEX: &[u8; 16] = b"0123456789ABCDEF";
            out.push('%');
            out.push(HEX[(b >> 4) as usize] as char);
            out.push(HEX[(b & 0x0f) as usize] as char);
        }
    }
    out
}

/// Validate a git URL before it is ever passed to a `git` subprocess.
///
/// URLs come from untrusted places (a public index entry's `source.git`, a
/// user-edited `hub.toml`). Restricting to known-remote schemes rejects both
/// argument injection (`--upload-pack=…` parsed as a flag) and command-running
/// transports (`ext::sh -c …`).
pub fn validate_git_url(url: &str) -> eyre::Result<()> {
    // cleartext transports (http://, git://) are deliberately absent: the
    // index is a supply-chain trust root and its fast-forward protection is
    // meaningless against a MITM-controlled remote
    const SCHEMES: &[&str] = &["https://", "ssh://", "file://", "git@"];
    // absolute paths are accepted for local repositories (tests, mirrors) —
    // both Unix (`/repo`) and Windows (`C:\repo`) forms
    let valid = SCHEMES.iter().any(|s| url.starts_with(s)) || is_local_path(url);
    // a URL carrying anything `sanitize` would strip (controls, bidi
    // overrides) is rejected outright: no git URL needs them, and an
    // accepted one is echoed raw later (`dora hub fetch`, #4370 review)
    if !valid || sanitize(url) != url {
        eyre::bail!(
            "invalid git URL `{}`: expected a https/ssh/file URL or absolute path",
            sanitize(url)
        );
    }
    // Defense-in-depth: reject a leading '-' in the host component.
    // ssh://-oProxyCommand=... or git@-... passes the scheme check above but
    // would look like an option flag to a bare `git` subprocess. All current
    // callers use libgit2 or a `--` separator, but the validator is documented
    // as the single pre-subprocess chokepoint (CVE-2017-1000117 shape).
    let host = if let Some(rest) = url
        .strip_prefix("https://")
        .or_else(|| url.strip_prefix("ssh://"))
        .or_else(|| url.strip_prefix("file://"))
    {
        // authority = everything before the first '/'; strip optional userinfo
        let authority = rest.split('/').next().unwrap_or(rest);
        let after_at = authority.rsplit('@').next().unwrap_or(authority);
        after_at.split(':').next().unwrap_or(after_at)
    } else if let Some(rest) = url.strip_prefix("git@") {
        rest.split(':').next().unwrap_or(rest)
    } else {
        ""
    };
    if host.starts_with('-') {
        eyre::bail!(
            "invalid git URL `{}`: host component starts with '-' (option injection risk)",
            sanitize(url)
        );
    }
    Ok(())
}

/// Validate the `source.git` of an *untrusted* index entry — stricter than
/// [`validate_git_url`].
///
/// `file://` URLs and absolute paths are a supply-chain risk in a public index
/// (a hostile entry would clone victim-local content into the build), so they
/// are rejected for index entries unless `DORA_HUB_ALLOW_LOCAL_SOURCES` opts in
/// (hermetic tests, air-gapped mirrors). `hub.toml` index *locations* stay on
/// the permissive [`validate_git_url`] — that is the user's own trusted config.
pub fn validate_git_url_untrusted(url: &str) -> eyre::Result<()> {
    validate_git_url(url)?;
    let is_local = url.starts_with("file://") || is_local_path(url);
    if is_local && std::env::var_os("DORA_HUB_ALLOW_LOCAL_SOURCES").is_none() {
        eyre::bail!(
            "index entry source `{}` is a local path; a public index must use an \
             https/ssh remote (set DORA_HUB_ALLOW_LOCAL_SOURCES=1 to allow local \
             sources for testing or mirrors)",
            sanitize(url)
        );
    }
    Ok(())
}

/// The official index location (spec §7.3).
pub const OFFICIAL_INDEX_GIT: &str = "https://github.com/dora-rs/dora-hub";
/// Catalog directory inside the official index repository.
pub const OFFICIAL_INDEX_PATH: &str = "node-index";
/// Alias of the implicit official index entry.
pub const OFFICIAL_INDEX_ALIAS: &str = "official";

#[cfg(test)]
mod tests {
    use super::{local_path_to_file_url, validate_git_url, validate_git_url_untrusted};

    /// An index entry's `source.git` is echoed when rejected: bidi overrides
    /// must be stripped along with controls (#4370 review).
    #[test]
    fn rejected_git_urls_are_sanitized() {
        for result in [
            validate_git_url("\u{202E}https://evil\x1b[2J"),
            validate_git_url_untrusted("\u{202E}https://evil\x1b[2J"),
        ] {
            let msg = result.unwrap_err().to_string();
            assert!(msg.contains("https://evil[2J"), "{msg:?}");
            assert!(
                !msg.contains('\u{202E}') && !msg.contains('\x1b'),
                "{msg:?}"
            );
        }
    }

    /// An otherwise valid URL with a bidi override is rejected, not
    /// accepted and echoed later.
    #[test]
    fn git_urls_with_bidi_overrides_are_rejected() {
        let url = "https://github.com/acme/\u{202E}oloy";
        assert!(validate_git_url(url).is_err());
        assert!(validate_git_url_untrusted(url).is_err());
        assert!(validate_git_url("https://github.com/acme/yolo").is_ok());
    }

    #[test]
    fn sanitize_lines_keeps_line_breaks_only() {
        use super::sanitize_lines;
        assert_eq!(
            sanitize_lines("a\x1b[31mb\r\nc\u{202E}d\n\te"),
            "a[31mb\ncd\ne"
        );
        assert_eq!(sanitize_lines("one line"), "one line");
    }

    #[test]
    fn untrusted_index_sources_reject_local_paths() {
        // remote transports are fine
        assert!(validate_git_url_untrusted("https://github.com/o/r.git").is_ok());
        assert!(validate_git_url_untrusted("ssh://git@host/o/r").is_ok());
        assert!(validate_git_url_untrusted("git@github.com:o/r.git").is_ok());
        // local sources would clone victim-local content into the build —
        // rejected for untrusted index entries (no opt-in env in this test)
        assert!(validate_git_url_untrusted("file:///tmp/repo").is_err());
        assert!(validate_git_url_untrusted("/srv/repo").is_err());
        // a Windows local path is just as much a local source: it must trip the
        // same gate, not slip through because the check only looked for `/`
        assert!(validate_git_url_untrusted("C:\\Users\\victim\\repo").is_err());
        assert!(validate_git_url_untrusted("c:/repo").is_err());
        // cleartext still rejected by the underlying validator
        assert!(validate_git_url_untrusted("http://github.com/o/r").is_err());
    }

    #[test]
    fn local_paths_rewrite_to_file_urls() {
        assert_eq!(
            local_path_to_file_url("/srv/repo").as_deref(),
            Some("file:///srv/repo")
        );
        assert_eq!(
            local_path_to_file_url("C:\\repo").as_deref(),
            Some("file:///C:/repo")
        );
        assert_eq!(
            local_path_to_file_url("C:/repo").as_deref(),
            Some("file:///C:/repo")
        );
        // URL delimiters in a legitimate path are percent-encoded so the path
        // survives a later `url::Url` re-parse intact (no fragment/query split)
        assert_eq!(
            local_path_to_file_url("/tmp/a#b").as_deref(),
            Some("file:///tmp/a%23b")
        );
        assert_eq!(
            local_path_to_file_url("C:\\a?b").as_deref(),
            Some("file:///C:/a%3Fb")
        );
        assert_eq!(
            local_path_to_file_url("/tmp/a b").as_deref(),
            Some("file:///tmp/a%20b")
        );
        // an existing `%` is itself escaped, so the literal path round-trips
        assert_eq!(
            local_path_to_file_url("/tmp/a%20b").as_deref(),
            Some("file:///tmp/a%2520b")
        );
        // remote/scp/relative are not local paths — left for the caller to pass through
        assert_eq!(local_path_to_file_url("https://h/o/r"), None);
        assert_eq!(local_path_to_file_url("git@h:o/r"), None);
        assert_eq!(local_path_to_file_url("repo"), None);
    }

    #[test]
    fn accepts_windows_absolute_paths() {
        // local repos/mirrors are part of the contract on every platform
        assert!(validate_git_url("C:\\repo").is_ok());
        assert!(validate_git_url("C:/repo").is_ok());
        assert!(validate_git_url("/srv/repo").is_ok());
        // not absolute: a relative path or a drive-relative `C:repo` (no
        // separator) is rejected, as is a UNC path (remote SMB, not a local repo)
        assert!(validate_git_url("repo").is_err());
        assert!(validate_git_url("C:repo").is_err());
        assert!(validate_git_url("\\\\host\\share\\repo").is_err());
    }

    #[test]
    fn rejects_unc_paths_spelled_with_forward_slashes() {
        // Windows treats `//host/share` and `/\host\share` as UNC paths, the
        // same remote SMB location as `\\host\share`, so neither is a local repo.
        for unc in ["//host/share/repo", "/\\host\\share\\repo"] {
            assert!(validate_git_url(unc).is_err(), "{unc} must be rejected");
            assert_eq!(local_path_to_file_url(unc), None, "{unc}");
        }
    }

    #[test]
    fn rejects_leading_dash_in_host() {
        // ssh://-oProxyCommand=... / git@-... are the classic option-injection
        // shapes (CVE-2017-1000117); they pass the scheme check but have a
        // leading '-' in the host component.
        assert!(validate_git_url("ssh://-oProxyCommand=touch /tmp/x/path").is_err());
        assert!(validate_git_url("https://-evil.example.com/r").is_err());
        assert!(validate_git_url("git@-evil.example.com:o/r.git").is_err());
        // normal URLs are unaffected
        assert!(validate_git_url("ssh://git@github.com/o/r").is_ok());
        assert!(validate_git_url("https://github.com/o/r.git").is_ok());
        assert!(validate_git_url("git@github.com:o/r.git").is_ok());
    }
}
