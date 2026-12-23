//! **Internal to dora — not a public API.**
//!
//! This crate is published to crates.io only because cargo requires every
//! dependency of a published crate to be published; `dora-cli`,
//! `dora-daemon` and `dora-runtime-shared-lib` depend on it. It is not covered
//! by dora's 1.0 stability guarantee and may change in any release, including
//! a patch.
//!
//! Depend on it directly at your own risk. See the "Stability scope at 1.0"
//! section of `docs/api-rust.md`.
//!
use eyre::{Context, ContextCompat};
use sha2::{Digest, Sha256};
#[cfg(unix)]
use std::os::unix::prelude::PermissionsExt;
use std::path::{Path, PathBuf};
use std::time::Duration;
use tokio::io::AsyncWriteExt;

/// Time allowed to establish the TCP/TLS connection to the download host.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(30);
/// Maximum idle time waiting for the next chunk of the response body. This is a
/// per-read timeout (it resets on every chunk), not a total-download deadline,
/// so it does not penalize a legitimately large (multi-GB) but
/// steadily-progressing artifact. reqwest's defaults already set TCP keepalive
/// and `tcp_user_timeout`, so a peer whose connection *dies* is already caught;
/// the failure this adds cover for is a live peer that keeps the socket open but
/// stops sending — a slow-loris mirror or a stalled CDN edge — which no default
/// catches. It does not defend against an adversary that dribbles bytes just
/// under the interval; a total deadline can't do that either without capping
/// legitimate large transfers, so it is deliberately left out.
const READ_TIMEOUT: Duration = Duration::from_secs(60);

/// Build an HTTP client with the given connect and read timeouts.
///
/// A client is built per download rather than shared in a `static`: the only
/// benefit of reuse — a warm connection pool — is worthless on this
/// once-per-artifact path, and `runtime-python` / `runtime-shared-lib` each
/// spin up and tear down a `current_thread` runtime per operator download, so a
/// pooled client outliving the runtime that created its connections is a known
/// reqwest footgun. Building fresh (as the previous `reqwest::get` did) keeps
/// each client bound to the runtime that uses it.
fn build_client(
    connect_timeout: Duration,
    read_timeout: Duration,
) -> eyre::Result<reqwest::Client> {
    reqwest::Client::builder()
        .connect_timeout(connect_timeout)
        .read_timeout(read_timeout)
        .redirect(redirect_policy())
        .build()
        .wrap_err("failed to build HTTP client")
}

/// reqwest's default redirect policy (at most 10 hops), except that a chain
/// which has been on `https` may not continue over plain `http`.
///
/// reqwest follows such a downgrade by default. What this crate downloads is
/// code, often without a `sha256` pin, so the cleartext leg could swap it. A
/// plain `http://` URL the user gave is still accepted as is.
fn redirect_policy() -> reqwest::redirect::Policy {
    reqwest::redirect::Policy::custom(|attempt| {
        if is_scheme_downgrade(attempt.previous(), attempt.url()) {
            let to = redact_url(attempt.url().as_str());
            attempt.error(format!("refusing to follow a redirect from https to {to}"))
        } else {
            reqwest::redirect::Policy::default().redirect(attempt)
        }
    })
}

/// Whether following a redirect to `next` would leave `https` after an
/// earlier hop of the chain (`previous`, starting with the requested URL)
/// used it.
fn is_scheme_downgrade(previous: &[reqwest::Url], next: &reqwest::Url) -> bool {
    next.scheme() != "https" && previous.iter().any(|url| url.scheme() == "https")
}

/// Extract the `filename` parameter from a `Content-Disposition` header value.
///
/// Handles headers that carry additional parameters after the filename, e.g.
/// `attachment; filename="model.bin"; size=1000`, and both quoted and unquoted
/// forms. Per RFC 6266 / RFC 2616 the parameter name is case-insensitive, so
/// `Filename`, `FILENAME`, etc. are matched too. Returns `None` when no
/// non-empty `filename` value is present.
///
/// The `filename` parameter is matched on a real parameter boundary — the
/// name before its `=`, compared case-insensitively to exactly `filename` —
/// not by a substring search. That distinguishes it from the RFC 5987 extended
/// `filename*=` form (which this does not decode) and from an unrelated longer
/// token such as `xfilename=` that merely ends in `filename`.
fn parse_content_disposition_filename(header: &str) -> Option<String> {
    split_disposition_params(header).find_map(|param| {
        let (name, value) = param.split_once('=')?;
        // RFC 6266: parameter names are case-insensitive. `filename*` (extended
        // form) and tokens like `xfilename` do not compare equal to `filename`.
        if !name.trim().eq_ignore_ascii_case("filename") {
            return None;
        }
        let value = value.trim();
        let name = if let Some(after_quote) = value.strip_prefix('"') {
            // Quoted form: the value runs up to the first quote that is not a
            // `\"` escape.
            unquote_disposition_value(after_quote)
        } else {
            value.to_string()
        };
        (!name.is_empty()).then_some(name)
    })
}

/// Decode a `Content-Disposition` quoted-string body (the text after the
/// opening `"`): return everything up to the first *unescaped* closing quote,
/// with a `\"` escape collapsed to a literal `"`. Without honoring the escape,
/// a header like `filename="my \"weird\" name.bin"` is truncated at the first
/// inner `\"` to `my \` instead of `my "weird" name.bin`.
///
/// Only `\"` is treated as an escape. A backslash that is *not* followed by a
/// quote is kept verbatim, because real-world (non-RFC-compliant) servers
/// routinely send unescaped Windows paths such as
/// `filename="C:\dir\file.bin"`, and decoding those backslashes as quoted-pairs
/// would silently corrupt the name. If no closing quote is present the whole
/// remainder is returned (best-effort).
fn unquote_disposition_value(body: &str) -> String {
    let mut out = String::with_capacity(body.len());
    let mut chars = body.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            // `\"` -> literal `"`. Any other backslash stays literal.
            '\\' if chars.peek() == Some(&'"') => {
                out.push('"');
                chars.next();
            }
            '"' => break,
            _ => out.push(c),
        }
    }
    out
}

/// Split a `Content-Disposition` header value into its `;`-separated
/// parameters, treating a `;` inside a double-quoted value as literal so that
/// `filename="a;b.bin"` stays a single parameter.
///
/// An escaped quote (`\"`) does not open or close a quoted value, so the split
/// agrees with [`unquote_disposition_value`] on where a value ends. Without
/// this, an escaped quote in one parameter would flip the quote state and merge
/// the following `;`-separated parameter (e.g. the real `filename=`) into it.
///
/// The escape policy is deliberately identical to [`unquote_disposition_value`]:
/// *only* `\"` is an escape — any other backslash is literal (so unescaped
/// Windows paths survive). Keeping the two in lockstep is what prevents the
/// splitter and the decoder from disagreeing on where a value ends.
fn split_disposition_params(header: &str) -> impl Iterator<Item = &str> {
    let mut params = Vec::new();
    let mut start = 0;
    let mut in_quotes = false;
    let mut chars = header.char_indices().peekable();
    while let Some((i, c)) = chars.next() {
        match c {
            // `\"` inside a quoted value is an escaped quote: consume the `"` so
            // it does not close the value. Any other backslash is literal.
            '\\' if in_quotes && chars.peek().is_some_and(|&(_, c)| c == '"') => {
                chars.next();
            }
            '"' => in_quotes = !in_quotes,
            ';' if !in_quotes => {
                params.push(&header[start..i]);
                start = i + 1;
            }
            _ => {}
        }
    }
    params.push(&header[start..]);
    params.into_iter()
}

/// Derive a candidate filename from the *last path segment* of a URL.
///
/// Uses the parsed URL structure rather than the serialized string, so the
/// query string and fragment (e.g. the long presigned-URL parameters that S3
/// and GitHub-release redirects append) never leak into the name. Returns
/// `None` when the URL has no non-empty path segment.
///
/// `Url::path_segments` yields segments in their percent-*encoded* form, so the
/// chosen segment is decoded before use: a download from `.../my%20model.bin`
/// must land on disk as `my model.bin`, not the literal `my%20model.bin`. Bytes
/// that do not form valid UTF-8 after decoding become the Unicode replacement
/// character (`decode_utf8_lossy`) rather than dropping the name; the result is
/// still vetted by `sanitize_filename`.
fn filename_from_url(url: &reqwest::Url) -> Option<String> {
    let segment = url.path_segments()?.rfind(|segment| !segment.is_empty())?;
    Some(
        percent_encoding::percent_decode_str(segment)
            .decode_utf8_lossy()
            .into_owned(),
    )
}

/// Sanitize a candidate filename: strip path components to prevent traversal,
/// reject null bytes and overly long names, replace the characters Windows
/// forbids in a file name with `_`, trim trailing dots/spaces, and
/// reject Windows reserved device names. Returns `None` when nothing usable
/// survives — e.g. `".."` or `"."` (which `Path::file_name` maps to `None`),
/// a name over 255 bytes / containing a NUL, a name that is only dots and
/// spaces, a dotfile name such as `.bashrc`, or a reserved device name such
/// as `NUL`. (A trailing slash such as `"dir/"` keeps its last component:
/// `Path::file_name` returns `"dir"`.)
///
/// The `Content-Disposition` header is attacker-influenced, so the returned
/// name is a name a hostile server could pick. The Windows hardening steps below
/// are applied on **every** platform — not gated to Windows — both so the
/// returned name always matches the file that is actually created and so the
/// checks are exercised by the Linux PR gate. Rejecting a download literally
/// named `NUL`/`CON`/… is acceptable: such names are exceedingly rare as real
/// artifact filenames.
fn sanitize_filename(name: &str) -> Option<String> {
    let sanitized = Path::new(name)
        .file_name()
        .and_then(|n| n.to_str())
        .map(|s| s.to_string())?;
    if sanitized.contains('\0') || sanitized.len() > 255 {
        return None;
    }
    // Windows refuses `< > : " | ? *` and control characters in a file name
    // (`:` is NTFS's alternate-data-stream separator), so the final rename onto
    // such a name fails and the download is lost. Replace each with `_`: the
    // name stays recognisable and its extension survives. Each replaced
    // character is one byte, so the length checked above is unchanged.
    let sanitized = sanitized.replace(
        |c: char| matches!(c, '<' | '>' | ':' | '"' | '|' | '?' | '*') || c.is_ascii_control(),
        "_",
    );
    // Windows silently strips trailing dots and spaces when creating a file, so
    // a name like `evil.` would land at a different path than the one returned.
    // Trim them and reject a name that trims away to nothing.
    let sanitized = sanitized.trim_end_matches(['.', ' ']);
    if sanitized.is_empty() {
        return None;
    }
    // The CLI downloads a dataflow URL into the current directory, often
    // `$HOME`, and the file is renamed over any existing one and made
    // executable. Neither source is trusted — the header is the server's, and
    // so is the final URL after a redirect — so refuse a dotfile name: a
    // hostile server must not be able to replace `~/.bashrc` or `~/.profile`.
    if sanitized.starts_with('.') {
        return None;
    }
    // `tokio::fs::File::create(dir/NUL)` opens the *null device* on Windows
    // rather than a file: the write and `sync_all` both "succeed" and the
    // caller goes on to spawn/`dlopen` something with no content. Reject the
    // reserved device names so a hostile header cannot redirect the download.
    if is_windows_reserved_name(sanitized) {
        return None;
    }
    Some(sanitized.to_string())
}

/// Whether `name` is a Windows reserved device name (`CON`, `PRN`, `AUX`,
/// `NUL`, `COM0`–`COM9`, `LPT0`–`LPT9`, and the superscript-digit forms
/// `COM¹`–`COM³` / `LPT¹`–`LPT³`), compared case-insensitively and
/// ignoring any extension — `NUL`, `NUL.bin`, and `NUL.tar.gz` are all
/// reserved. Windows also ignores trailing spaces in the device stem, so
/// `NUL .txt` is matched too.
fn is_windows_reserved_name(name: &str) -> bool {
    // The reserved status is decided by the stem before the first `.`.
    let stem = name.split('.').next().unwrap_or(name).trim_end_matches(' ');
    let upper = stem.to_ascii_uppercase();
    if matches!(upper.as_str(), "CON" | "PRN" | "AUX" | "NUL") {
        return true;
    }
    // `COM0`–`COM9` and `LPT0`–`LPT9`. Windows also reserves the ISO 8859-1
    // superscript digits `¹²³` in that position, and a name can carry them now
    // that a raw UTF-8 `Content-Disposition` header is honored.
    let Some(rest) = upper
        .strip_prefix("COM")
        .or_else(|| upper.strip_prefix("LPT"))
    else {
        return false;
    };
    let mut chars = rest.chars();
    matches!(
        (chars.next(), chars.next()),
        (Some('0'..='9' | '¹' | '²' | '³'), None)
    )
}

/// Pick a sanitized filename from the `Content-Disposition` header (if any),
/// falling back to the URL's last path segment.
///
/// Each source is sanitized *independently* and then chained: a
/// `Content-Disposition` filename that sanitizes away (e.g. a
/// hostile/degenerate `filename=".."`, which `Path::file_name` maps to `None`)
/// must not suppress the URL fallback that would otherwise name the download
/// fine.
fn resolve_filename(content_disposition: Option<&str>, url: &reqwest::Url) -> Option<String> {
    content_disposition
        .and_then(parse_content_disposition_filename)
        .and_then(|name| sanitize_filename(&name))
        .or_else(|| filename_from_url(url).and_then(|name| sanitize_filename(&name)))
}

fn get_filename(response: &reqwest::Response) -> Option<String> {
    // `HeaderValue::to_str` accepts visible ASCII only, so a server that sends
    // the name as raw UTF-8 (`filename="modèle.bin"`, common in practice even
    // though RFC 6266 wants `filename*=` for it) would have its header dropped
    // and the download named after the URL instead — `download?id=42` becomes
    // `download`, losing the extension the runtime relies on. Decode the bytes
    // as UTF-8; the result still goes through `sanitize_filename`.
    let content_disposition = response
        .headers()
        .get("content-disposition")
        .and_then(|value| std::str::from_utf8(value.as_bytes()).ok());
    resolve_filename(content_disposition, response.url())
}

/// Download a file from a URL into `target_dir`.
///
/// If `expected_sha256` is provided, the downloaded content is verified
/// against the hex-encoded SHA-256 digest. Returns an error if the digest
/// does not match (prevents MITM or corrupted downloads).
pub async fn download_file<T>(
    url: T,
    target_dir: &Path,
    expected_sha256: Option<&str>,
) -> Result<PathBuf, eyre::ErrReport>
where
    T: reqwest::IntoUrl + std::fmt::Display + Copy,
{
    // A client with connect + read timeouts. `reqwest::get` uses reqwest's
    // default configuration, which sets no read timeout, so a peer that accepts
    // the connection and then goes silent mid-body (a slow-loris mirror or a
    // stalled CDN edge) would wedge the caller with no diagnostic. This runs on
    // the node/daemon path that fetches operator artifacts, so one silent host
    // must not stall node startup.
    let client = build_client(CONNECT_TIMEOUT, READ_TIMEOUT)?;
    download_with(&client, url, target_dir, expected_sha256).await
}

/// `url` without the parts that conventionally carry credentials, for logs
/// and error messages.
///
/// A source URL may authenticate in-band: `https://user:TOKEN@host/op.so`, or
/// a presigned object-store URL whose query (`?X-Amz-Signature=...`) is the
/// credential. Those messages reach the daemon and node logs and the log
/// pipeline, so drop the userinfo, the query (replaced by `?<redacted>` so the
/// reader can still tell there was one), and the fragment. The path is kept,
/// since it is what tells the reader which artifact failed; a token embedded
/// in a path segment is not recognized. A string that doesn't parse as a URL
/// is not echoed back at all.
fn redact_url(url: &str) -> String {
    let Ok(mut url) = reqwest::Url::parse(url) else {
        return "<invalid URL>".to_owned();
    };
    // Both fail only for a URL that cannot carry userinfo in the first place.
    let _ = url.set_username("");
    let _ = url.set_password(None);
    let had_query = url.query().is_some();
    url.set_query(None);
    url.set_fragment(None);
    let mut shown = String::from(url);
    if had_query {
        shown.push_str("?<redacted>");
    }
    shown
}

/// Download `url` into `target_dir` using an already-built `client`, so the
/// timeout behavior can be exercised in tests with a short read timeout.
async fn download_with<T>(
    client: &reqwest::Client,
    url: T,
    target_dir: &Path,
    expected_sha256: Option<&str>,
) -> Result<PathBuf, eyre::ErrReport>
where
    T: reqwest::IntoUrl + std::fmt::Display + Copy,
{
    // Every message below names the URL through this redacted copy, and each
    // `reqwest::Error` drops its own copy (`without_url`), which would
    // otherwise print the full URL, credentials included, in the error chain.
    let shown_url = redact_url(&url.to_string());

    tokio::fs::create_dir_all(&target_dir)
        .await
        .wrap_err("failed to create parent folder")?;

    let response = client
        .get(url)
        .send()
        .await
        .map_err(reqwest::Error::without_url)
        .wrap_err_with(|| format!("failed to request operator from `{shown_url}`"))?;

    // Reject 4xx/5xx before reading the body: otherwise the error page is
    // written out as if it were the requested artifact.
    let response = response
        .error_for_status()
        .map_err(reqwest::Error::without_url)
        .wrap_err_with(|| format!("server returned an error status for `{shown_url}`"))?;

    let filename = get_filename(&response).context("Could not find a filename")?;
    let path = target_dir.join(&filename);

    // Stream the body to a temp file while hashing it incrementally, so peak
    // memory stays O(chunk) rather than O(file size). Model artifacts
    // (safetensors/weights) are routinely multiple GB, and buffering the whole
    // body in RAM first (the previous `response.bytes()`) risked OOM-ing the
    // process on a large download. The bytes land on a temp sibling and are
    // only renamed onto `path` once the digest has been verified, so a
    // mismatched or interrupted download never leaves a usable file at the
    // target path.
    //
    // The temp name is unique (pid + process-wide counter) and independent of
    // `filename`'s length: two concurrent downloads into the same dir — the
    // daemon can spawn nodes sharing one content-addressed hub artifact — must
    // not race on a single `.partial` file, and a `.{filename}.partial` scheme
    // would also push an already-max-length filename past the 255-byte
    // component limit.
    static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let tmp_path = target_dir.join(format!(
        ".dora-download-{}-{}.partial",
        std::process::id(),
        COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
    ));
    // The guard removes the temp file on every exit except a successful
    // rename, including the future being dropped mid-download (task aborted,
    // runtime shut down on Ctrl-C). The file is created synchronously so the
    // guard cannot race tokio's blocking-pool `File::create`.
    let file = std::fs::File::create(&tmp_path).wrap_err("failed to create target file")?;
    let mut tmp_guard = RemoveOnDrop(Some(tmp_path.clone()));
    let mut hasher = Sha256::new();
    let mut response = response;
    let stream_to_tmp = async {
        let mut file = tokio::fs::File::from_std(file);
        while let Some(chunk) = response
            .chunk()
            .await
            .map_err(reqwest::Error::without_url)
            .wrap_err_with(|| format!("failed to download from `{shown_url}`"))?
        {
            hasher.update(&chunk);
            file.write_all(&chunk)
                .await
                .wrap_err("failed to write downloaded operator to file")?;
        }
        // tokio's `write_all` returns once the chunk is handed to the
        // blocking pool, so a failed write (disk full, quota, I/O error)
        // surfaces only on the next write or flush — and `sync_all` drops it.
        // Without this flush a failure on the last chunk left a short file
        // that the digest check, which hashes the bytes received, passed.
        file.flush()
            .await
            .wrap_err("failed to write downloaded operator to file")?;
        file.sync_all().await.wrap_err("failed to `sync_all`")?;
        Ok::<(), eyre::ErrReport>(())
    };
    stream_to_tmp.await?;

    // Verify integrity if a digest was provided.
    // Without a digest, the download is vulnerable to MITM or CDN compromise
    // since the downloaded binary may be executed or dlopen-ed.
    let actual_hash: String = hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    if let Some(expected) = expected_sha256 {
        // `actual_hash` is lowercase hex; a digest from an index/lockfile may be
        // uppercase, so compare case-insensitively rather than rejecting it.
        if !expected.eq_ignore_ascii_case(&actual_hash) {
            eyre::bail!(
                "SHA-256 mismatch for `{shown_url}`: expected {expected}, got {actual_hash}"
            );
        }
    } else {
        tracing::warn!(
            url = %shown_url,
            sha256 = %actual_hash,
            "downloading without integrity verification — \
             consider adding sha256 to the source definition"
        );
    }

    #[cfg(unix)]
    tokio::fs::set_permissions(&tmp_path, std::fs::Permissions::from_mode(0o700))
        .await
        .wrap_err("failed to make downloaded file executable")?;

    tokio::fs::rename(&tmp_path, &path)
        .await
        .wrap_err("failed to move downloaded file into place")?;
    // Renamed into place: nothing left to clean up.
    tmp_guard.0 = None;

    Ok(path.to_path_buf())
}

/// Deletes the file at the held path when dropped, unless the path was taken
/// out first. A synchronous `remove_file` is used because `Drop` cannot await;
/// it is a single unlink, and failure (already gone) is ignored.
struct RemoveOnDrop(Option<PathBuf>);

impl Drop for RemoveOnDrop {
    fn drop(&mut self) {
        if let Some(path) = self.0.take() {
            let _ = std::fs::remove_file(path);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{filename_from_url, parse_content_disposition_filename, sanitize_filename};

    fn name_from(url: &str) -> Option<String> {
        filename_from_url(&reqwest::Url::parse(url).unwrap())
    }

    #[test]
    fn url_filename_ignores_query_string() {
        // Regression: presigned S3/GitHub-release redirects carry a long query
        // string but no Content-Disposition header. The query must not leak into
        // the filename (and must not push the name over the 255-char limit).
        assert_eq!(
            name_from("https://example.com/path/model.bin?X-Amz-Signature=deadbeef&expires=123"),
            Some("model.bin".to_string())
        );
    }

    #[test]
    fn url_filename_ignores_fragment() {
        assert_eq!(
            name_from("https://example.com/path/model.bin#section"),
            Some("model.bin".to_string())
        );
    }

    #[test]
    fn url_filename_normalises_traversal() {
        // The URL parser resolves `..` segments before we ever see them, so a
        // traversal attempt cannot escape via the fallback path.
        assert_eq!(
            name_from("https://example.com/a/../../etc/passwd"),
            Some("passwd".to_string())
        );
    }

    #[test]
    fn url_filename_plain() {
        assert_eq!(
            name_from("https://example.com/a/b/weights.safetensors"),
            Some("weights.safetensors".to_string())
        );
    }

    #[test]
    fn url_filename_percent_decoded() {
        // Regression: `Url::path_segments` returns percent-encoded segments, so
        // a URL ending in `my%20model.bin` must be decoded to `my model.bin`
        // rather than saved as the literal `my%20model.bin`.
        assert_eq!(
            name_from("https://example.com/models/my%20model.bin"),
            Some("my model.bin".to_string())
        );
    }

    #[test]
    fn url_filename_skips_empty_trailing_segment() {
        // A trailing slash yields an empty last segment, which is skipped in
        // favor of the last non-empty one (matching the previous
        // `Path::file_name` behavior). A bare root has no non-empty segment.
        assert_eq!(
            name_from("https://example.com/dir/"),
            Some("dir".to_string())
        );
        assert_eq!(name_from("https://example.com/"), None);
    }

    #[test]
    fn quoted_filename_without_extra_params() {
        assert_eq!(
            parse_content_disposition_filename("attachment; filename=\"model.bin\""),
            Some("model.bin".to_string())
        );
    }

    #[test]
    fn quoted_filename_with_trailing_params() {
        // Regression: the trailing `; size=1000` must not leak into the name.
        assert_eq!(
            parse_content_disposition_filename("attachment; filename=\"model.bin\"; size=1000"),
            Some("model.bin".to_string())
        );
    }

    #[test]
    fn unquoted_filename_with_trailing_params() {
        assert_eq!(
            parse_content_disposition_filename("attachment; filename=model.bin; size=1000"),
            Some("model.bin".to_string())
        );
    }

    #[test]
    fn semicolon_inside_quotes_is_preserved() {
        assert_eq!(
            parse_content_disposition_filename("attachment; filename=\"a;b.bin\""),
            Some("a;b.bin".to_string())
        );
    }

    #[test]
    fn escaped_quotes_inside_quoted_filename_are_unescaped() {
        // RFC 6266 / RFC 2616 quoted-pairs: an escaped `\"` inside the value is
        // literal, not the terminator. A substring split on the first `"` would
        // truncate this to `my \`.
        assert_eq!(
            parse_content_disposition_filename(
                "attachment; filename=\"my \\\"weird\\\" name.bin\""
            ),
            Some("my \"weird\" name.bin".to_string())
        );
    }

    #[test]
    fn escaped_quote_before_trailing_param_ends_the_value() {
        // The escaped `\"` is not the terminator; the value ends at the real
        // closing quote and the trailing `; size=...` parameter is ignored.
        assert_eq!(
            parse_content_disposition_filename(
                "attachment; filename=\"a \\\"b\\\".bin\"; size=1000"
            ),
            Some("a \"b\".bin".to_string())
        );
    }

    #[test]
    fn escaped_quote_in_earlier_param_does_not_swallow_filename() {
        // An escaped quote in a *preceding* parameter must not desync the
        // splitter from the value decoder and hide the real filename: the `;`
        // after the earlier value is still a parameter boundary.
        assert_eq!(
            parse_content_disposition_filename(
                "attachment; title=\"a \\\"b\"; filename=\"doc.bin\""
            ),
            Some("doc.bin".to_string())
        );
    }

    #[test]
    fn unescaped_backslashes_are_kept_verbatim() {
        // Real-world (non-RFC-compliant) servers send unescaped Windows paths;
        // a `\` that does not escape a quote must be preserved, not dropped.
        assert_eq!(
            parse_content_disposition_filename("attachment; filename=\"C:\\Users\\file.bin\""),
            Some("C:\\Users\\file.bin".to_string())
        );
    }

    #[test]
    fn filename_parameter_name_is_case_insensitive() {
        // RFC 6266: `Content-Disposition` parameter names are case-insensitive,
        // so a spec-compliant server sending a non-lowercase `filename` must not
        // have its filename silently dropped.
        for header in [
            "attachment; Filename=\"model.bin\"",
            "attachment; FILENAME=\"model.bin\"",
            "attachment; FileName=model.bin",
        ] {
            assert_eq!(
                parse_content_disposition_filename(header),
                Some("model.bin".to_string()),
                "header {header:?} should parse case-insensitively"
            );
        }
    }

    #[test]
    fn extended_form_before_plain_filename_is_skipped() {
        // A header may carry both the RFC 5987 extended form and a plain one;
        // the plain `filename=` value must still be found (and the `filename*=`
        // form skipped, not mistaken for it).
        assert_eq!(
            parse_content_disposition_filename(
                "attachment; filename*=UTF-8''extended.bin; filename=\"plain.bin\""
            ),
            Some("plain.bin".to_string())
        );
    }

    #[test]
    fn longer_token_ending_in_filename_is_not_matched() {
        // Regression: a substring search for `filename=` would false-match the
        // `xfilename=` parameter and return `evil`. The real `filename`
        // parameter must be the one that is used.
        assert_eq!(
            parse_content_disposition_filename(
                "attachment; xfilename=\"evil\"; filename=\"good.bin\""
            ),
            Some("good.bin".to_string())
        );
        // With no genuine `filename` parameter, a look-alike token yields None.
        assert_eq!(
            parse_content_disposition_filename("attachment; xfilename=\"evil\""),
            None
        );
    }

    #[test]
    fn empty_or_missing_filename_returns_none() {
        assert_eq!(
            parse_content_disposition_filename("attachment; filename=\"\""),
            None
        );
        assert_eq!(parse_content_disposition_filename("inline"), None);
        // RFC 5987 extended form is not decoded here; it falls through to None.
        assert_eq!(
            parse_content_disposition_filename("attachment; filename*=UTF-8''model.bin"),
            None
        );
    }

    // --- resolve_filename (Content-Disposition + URL fallback) ---

    fn resolve(cd: Option<&str>, url: &str) -> Option<String> {
        super::resolve_filename(cd, &reqwest::Url::parse(url).unwrap())
    }

    #[test]
    fn resolve_prefers_content_disposition() {
        assert_eq!(
            resolve(
                Some("attachment; filename=\"model.bin\""),
                "https://example.com/other.bin"
            ),
            Some("model.bin".to_string())
        );
    }

    #[test]
    fn resolve_falls_back_to_url_when_no_header() {
        assert_eq!(
            resolve(None, "https://example.com/dir/weights.safetensors"),
            Some("weights.safetensors".to_string())
        );
    }

    #[test]
    fn resolve_falls_back_to_url_when_header_sanitizes_away() {
        // Regression: a degenerate/hostile `Content-Disposition` filename that
        // `Path::file_name` maps to `None` (`..`, `.`, a trailing slash) must
        // not suppress the perfectly good URL fallback — previously
        // `get_filename` returned `None` and aborted the download.
        for cd in ["attachment; filename=\"..\"", "attachment; filename=\".\""] {
            assert_eq!(
                resolve(Some(cd), "https://example.com/model.bin"),
                Some("model.bin".to_string()),
                "header {cd:?} should fall back to the URL name"
            );
        }
    }

    #[test]
    fn resolve_returns_none_when_both_sources_are_unusable() {
        assert_eq!(
            resolve(Some("attachment; filename=\"..\""), "https://example.com/"),
            None
        );
    }

    // --- sanitize_filename (traversal, NUL, length, reserved names, dots) ---

    #[test]
    fn sanitize_strips_path_components_and_rejects_degenerate() {
        // Traversal is defeated by `Path::file_name`, which keeps only the last
        // component and maps `.`/`..` to `None`.
        assert_eq!(
            sanitize_filename("../../etc/passwd"),
            Some("passwd".to_string())
        );
        assert_eq!(sanitize_filename("/etc/passwd"), Some("passwd".to_string()));
        assert_eq!(sanitize_filename(".."), None);
        assert_eq!(sanitize_filename("."), None);
        // An embedded NUL and an over-long (256-byte) name are rejected; a
        // 255-byte name is the largest that is kept.
        assert_eq!(sanitize_filename("a\0b"), None);
        assert_eq!(sanitize_filename(&"a".repeat(256)), None);
        assert_eq!(sanitize_filename(&"a".repeat(255)), Some("a".repeat(255)));
    }

    #[test]
    fn sanitize_rejects_windows_reserved_names() {
        // Case-insensitive, with or without an extension, and ignoring a
        // trailing space in the stem — all forms open a device on Windows.
        for name in [
            "NUL",
            "nul",
            "CON",
            "aux",
            "PRN",
            "COM0",
            "COM1",
            "com9",
            "LPT1",
            "lpt9",
            "NUL.bin",
            "con.txt",
            "COM1.tar.gz",
            "NUL.",
            "nul ",
            "NUL .txt",
            "COM\u{b9}",
            "com\u{b2}.bin",
            "LPT\u{b3}",
        ] {
            assert_eq!(
                sanitize_filename(name),
                None,
                "reserved name {name:?} must be rejected"
            );
        }
        // Names that merely start like a device but are not one stay valid.
        for name in [
            "NULls",
            "console.log",
            "COM10",
            "LPT",
            "com.bin",
            // Only `¹²³` are reserved; other superscripts and a digit pair are not.
            "COM\u{2074}",
            "COM1\u{b9}",
        ] {
            assert_eq!(
                sanitize_filename(name),
                Some(name.to_string()),
                "non-reserved name {name:?} must be kept"
            );
        }
    }

    #[test]
    fn sanitize_trims_trailing_dots_and_spaces() {
        // Windows strips these on create, so the returned name must match the
        // file that actually lands on disk.
        assert_eq!(sanitize_filename("evil."), Some("evil".to_string()));
        assert_eq!(
            sanitize_filename("model.bin "),
            Some("model.bin".to_string())
        );
        assert_eq!(sanitize_filename("data.. "), Some("data".to_string()));
        // A name that is nothing but dots/spaces trims to empty and is rejected.
        assert_eq!(sanitize_filename("..."), None);
        assert_eq!(sanitize_filename("   "), None);
    }

    #[test]
    fn sanitize_replaces_characters_windows_forbids() {
        for (name, expected) in [
            ("what?.bin", "what_.bin"),
            ("model:v2.bin", "model_v2.bin"),
            ("my \"weird\" name.bin", "my _weird_ name.bin"),
            ("a|b<c>d*e.so", "a_b_c_d_e.so"),
            ("tab\there\u{1f}.bin", "tab_here_.bin"),
            ("del\u{7f}.bin", "del_.bin"),
            // Non-ASCII characters are not touched.
            ("modèle.bin", "modèle.bin"),
        ] {
            assert_eq!(
                sanitize_filename(name),
                Some(expected.to_string()),
                "{name:?}"
            );
        }
    }

    #[test]
    fn resolve_keeps_header_name_with_forbidden_characters_usable() {
        assert_eq!(
            resolve(
                Some("attachment; filename=\"what?.bin\""),
                "https://example.com/download"
            ),
            Some("what_.bin".to_string())
        );
        // The URL fallback is percent-decoded, so `%3F` reaches the same path.
        assert_eq!(
            resolve(None, "https://example.com/what%3F.bin"),
            Some("what_.bin".to_string())
        );
    }

    #[test]
    fn sanitize_rejects_dotfile_names() {
        for name in [".bashrc", ".profile", "../.ssh/.config", ".hidden.bin"] {
            assert_eq!(
                sanitize_filename(name),
                None,
                "dotfile name {name:?} must be rejected"
            );
        }
        // A dot elsewhere in the name is fine.
        assert_eq!(
            sanitize_filename("flow.v1.yml"),
            Some("flow.v1.yml".to_string())
        );
    }

    #[test]
    fn resolve_falls_back_to_url_when_header_names_a_dotfile() {
        assert_eq!(
            resolve(
                Some("attachment; filename=\".bashrc\""),
                "https://example.com/flow.yml"
            ),
            Some("flow.yml".to_string())
        );
        // A redirect is followed before the URL is read, so a dotfile URL
        // segment is server-controlled too.
        assert_eq!(resolve(None, "https://example.com/.bashrc"), None);
    }

    // --- Content-Disposition over HTTP ---

    /// Answer one request on a loopback port with the raw `response` bytes,
    /// and return the port's address.
    async fn serve(response: impl Into<Vec<u8>>) -> std::net::SocketAddr {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        let response = response.into();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 1024];
            let _ = socket.read(&mut buf).await;
            socket.write_all(&response).await.unwrap();
            socket.flush().await.unwrap();
        });
        addr
    }

    /// Serve one response with `headers` and a short body on a loopback port,
    /// and return the URL to fetch.
    async fn serve_once(headers: &'static [u8], path: &str) -> String {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 1024];
            let _ = socket.read(&mut buf).await;
            socket
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n")
                .await
                .unwrap();
            socket.write_all(headers).await.unwrap();
            socket.write_all(b"\r\nok").await.unwrap();
            socket.flush().await.unwrap();
        });
        format!("http://{addr}{path}")
    }

    #[tokio::test]
    async fn utf8_content_disposition_filename_is_used() {
        let url = serve_once(
            "Content-Disposition: attachment; filename=\"mod\u{e8}le.bin\"\r\n".as_bytes(),
            "/download?id=42",
        )
        .await;
        let target_dir =
            std::env::temp_dir().join(format!("dora-download-utf8-{}", std::process::id()));
        let client = reqwest::Client::builder().no_proxy().build().unwrap();

        let result = super::download_with(&client, url.as_str(), &target_dir, None).await;
        let _ = std::fs::remove_dir_all(&target_dir);
        let path = result.unwrap();
        assert_eq!(
            path.file_name().and_then(|n| n.to_str()),
            Some("mod\u{e8}le.bin"),
            "a raw UTF-8 Content-Disposition filename must not fall back to the URL name"
        );
    }

    // --- Redirect policy ---

    #[test]
    fn redirect_from_https_to_http_is_a_downgrade() {
        use super::is_scheme_downgrade;
        let url = |s: &str| reqwest::Url::parse(s).unwrap();
        let https = url("https://example.com/op.so");
        let http = url("http://cdn.example.com/op.so");

        assert!(is_scheme_downgrade(std::slice::from_ref(&https), &http));
        // Once any hop was https, a later http hop is still a downgrade.
        assert!(is_scheme_downgrade(
            &[url("http://example.com/a"), https.clone()],
            &http
        ));
        // Staying on https, upgrading, or never leaving http is fine.
        assert!(!is_scheme_downgrade(std::slice::from_ref(&https), &https));
        assert!(!is_scheme_downgrade(std::slice::from_ref(&http), &https));
        assert!(!is_scheme_downgrade(std::slice::from_ref(&http), &http));
    }

    /// The redirect policy still follows a redirect that stays on plain http,
    /// so the downgrade check does not break ordinary redirects.
    #[tokio::test]
    async fn redirect_policy_follows_a_same_scheme_redirect() {
        let target = serve_once(b"", "/flow.yml").await;
        let addr = serve(format!(
            "HTTP/1.1 302 Found\r\nLocation: {target}\r\nContent-Length: 0\r\n\r\n"
        ))
        .await;

        let client = reqwest::Client::builder()
            .no_proxy()
            .redirect(super::redirect_policy())
            .build()
            .unwrap();
        let response = client
            .get(format!("http://{addr}/start"))
            .send()
            .await
            .unwrap();
        assert_eq!(response.status(), reqwest::StatusCode::OK);
        assert!(response.url().path().ends_with("/flow.yml"));
    }

    // --- URL redaction ---

    #[test]
    fn redact_url_drops_userinfo_query_and_fragment() {
        use super::redact_url;
        assert_eq!(
            redact_url("https://user:TOKEN@example.com/op.so"),
            "https://example.com/op.so"
        );
        assert_eq!(
            redact_url("https://TOKEN@example.com/op.so"),
            "https://example.com/op.so"
        );
        assert_eq!(
            redact_url("https://bucket.s3.example.com/m.bin?X-Amz-Signature=abc#frag"),
            "https://bucket.s3.example.com/m.bin?<redacted>"
        );
        // A URL without credentials is shown as is.
        assert_eq!(
            redact_url("http://127.0.0.1:8080/flow.yml"),
            "http://127.0.0.1:8080/flow.yml"
        );
        // Garbage is not echoed back: it could be a credential pasted by mistake.
        assert_eq!(redact_url("not a url SECRET"), "<invalid URL>");
    }

    /// An error status and a digest mismatch both name the URL; neither may
    /// carry its credentials, including through the wrapped `reqwest::Error`.
    #[tokio::test]
    async fn download_errors_do_not_leak_url_credentials() {
        let client = reqwest::Client::builder().no_proxy().build().unwrap();
        let target_dir =
            std::env::temp_dir().join(format!("dora-download-redact-{}", std::process::id()));

        let addr = serve(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n").await;
        let url = format!("http://user:PASSWORD@{addr}/op.so?sig=QUERYSECRET");
        let status_err = super::download_with(&client, url.as_str(), &target_dir, None)
            .await
            .unwrap_err();

        let addr = serve(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\nok").await;
        let url = format!("http://user:PASSWORD@{addr}/op.so?sig=QUERYSECRET");
        let digest_err =
            super::download_with(&client, url.as_str(), &target_dir, Some(&"0".repeat(64)))
                .await
                .unwrap_err();
        let _ = std::fs::remove_dir_all(&target_dir);

        for (what, err) in [("status", status_err), ("digest", digest_err)] {
            let shown = format!("{err:?}");
            assert!(
                shown.contains("/op.so?<redacted>"),
                "{what} error must still name the redacted URL; got: {shown}"
            );
            for secret in ["PASSWORD", "QUERYSECRET"] {
                assert!(
                    !shown.contains(secret),
                    "{what} error leaks `{secret}`: {shown}"
                );
            }
        }
    }

    // --- failed write of the last chunk ---

    /// Set in the child that [`failed_last_write_is_an_error_not_a_short_file`]
    /// re-runs under a file-size limit; names the directory to download into.
    #[cfg(target_os = "linux")]
    const SHORT_WRITE_CHILD_ENV: &str = "DORA_DOWNLOAD_TEST_SHORT_WRITE_DIR";

    /// A write that fails on the body's last chunk (disk full, quota, I/O
    /// error) must fail the download. `tokio::fs::File::write_all` returns
    /// before the bytes reach the disk and `sync_all` drops a failed
    /// in-flight write, so without a `flush` the short file was renamed into
    /// place — and passed the SHA-256 check, which hashes the bytes received
    /// rather than the bytes written.
    ///
    /// The failure is provoked with a file-size limit (`RLIMIT_FSIZE`), so the
    /// download runs in a child process where that limit is set and `SIGXFSZ`
    /// ignored, making an over-limit write return `EFBIG` instead of killing
    /// the process.
    #[cfg(target_os = "linux")]
    #[test]
    fn failed_last_write_is_an_error_not_a_short_file() {
        // Small enough to arrive as one chunk, so the write that crosses the
        // limit is the last one: a failure on an earlier chunk was already
        // reported by the next `write_all`.
        const BODY_LEN: usize = 4096;
        // `ulimit -f` counts 512-byte blocks in POSIX `sh`, 1024-byte ones in
        // bash: either way the limit lands inside the body.
        const LIMIT_BLOCKS: usize = 1;

        if let Some(dir) = std::env::var_os(SHORT_WRITE_CHILD_ENV) {
            let dir = std::path::PathBuf::from(dir);
            use sha2::{Digest, Sha256};

            let body = vec![7u8; BODY_LEN];
            let digest: String = Sha256::digest(&body)
                .iter()
                .map(|b| format!("{b:02x}"))
                .collect();
            let mut response =
                format!("HTTP/1.1 200 OK\r\nContent-Length: {BODY_LEN}\r\n\r\n").into_bytes();
            response.extend_from_slice(&body);
            let runtime = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            let result = runtime.block_on(async {
                let addr = serve(response).await;
                let client = reqwest::Client::builder().no_proxy().build().unwrap();
                let url = format!("http://{addr}/artifact.bin");
                super::download_with(&client, url.as_str(), &dir, Some(&digest)).await
            });
            match result {
                Ok(path) => panic!(
                    "download reported success with a file of {} of {BODY_LEN} bytes",
                    std::fs::metadata(path).map(|m| m.len()).unwrap_or(0)
                ),
                Err(err) => assert!(
                    format!("{err:?}").contains("failed to write downloaded operator"),
                    "expected a write error, got: {err:?}"
                ),
            }
            return;
        }

        let dir =
            std::env::temp_dir().join(format!("dora-download-short-write-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let exe = std::env::current_exe().unwrap();
        // The child's output goes to pipes, never inherited: under the size
        // limit, a write to a stdout that is a regular file (`cargo test >
        // log`) would itself fail with `EFBIG` and fail the child.
        let output = std::process::Command::new("sh")
            .arg("-c")
            .arg(format!(
                "trap '' XFSZ; ulimit -f {LIMIT_BLOCKS} && exec \"$0\" --exact --test-threads=1 \
                 tests::failed_last_write_is_an_error_not_a_short_file"
            ))
            .arg(&exe)
            .env(SHORT_WRITE_CHILD_ENV, &dir)
            .stdin(std::process::Stdio::null())
            .output()
            .unwrap();
        let leftovers: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name())
            .collect();
        let _ = std::fs::remove_dir_all(&dir);
        assert!(
            output.status.success(),
            "child test failed: {}\n--- stdout ---\n{}\n--- stderr ---\n{}",
            output.status,
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr),
        );
        assert!(
            leftovers.is_empty(),
            "a failed download must leave nothing behind, found {leftovers:?}"
        );
    }

    // --- read timeout (stalled body) ---

    #[tokio::test]
    async fn read_timeout_aborts_a_stalled_body_and_cleans_up() {
        use std::time::Duration;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        // A server that sends the response headers plus a few body bytes and
        // then stalls forever, holding the connection open without sending the
        // rest of the body it promised via Content-Length. This is the "live
        // peer that stops sending" case that no TCP-level keepalive catches.
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            // Drain the request so the client's `send()` completes.
            let mut buf = [0u8; 1024];
            let _ = socket.read(&mut buf).await;
            socket
                .write_all(
                    b"HTTP/1.1 200 OK\r\n\
                      Content-Length: 1048576\r\n\
                      \r\n\
                      partial",
                )
                .await
                .unwrap();
            socket.flush().await.unwrap();
            // Stall: keep the socket open but never send the remaining bytes.
            std::future::pending::<()>().await;
        });

        let target_dir = std::env::temp_dir().join(format!(
            "dora-download-timeout-{}-{}",
            std::process::id(),
            addr.port()
        ));

        // A short read timeout and `no_proxy()` so the loopback request is not
        // routed through any ambient HTTP proxy.
        let client = reqwest::Client::builder()
            .read_timeout(Duration::from_millis(200))
            .no_proxy()
            .build()
            .unwrap();
        let url = format!("http://{addr}/model.bin");

        // The outer timeout is a backstop: it must NOT fire, because the read
        // timeout is what makes the download fail. On `main` (no read timeout)
        // this download hangs and the outer timeout is what would trip.
        let result = tokio::time::timeout(
            Duration::from_secs(10),
            super::download_with(&client, url.as_str(), &target_dir, None),
        )
        .await
        .expect("download hung — the read timeout did not fire");
        assert!(
            result.is_err(),
            "a stalled download should return an error, got {result:?}"
        );

        // The interrupted download must not leave a `.dora-download-*.partial`
        // (or any other) file behind.
        let mut leftovers = Vec::new();
        let mut entries = tokio::fs::read_dir(&target_dir).await.unwrap();
        while let Some(entry) = entries.next_entry().await.unwrap() {
            leftovers.push(entry.file_name().to_string_lossy().into_owned());
        }
        assert!(
            leftovers.is_empty(),
            "stalled download left files behind: {leftovers:?}"
        );

        server.abort();
        let _ = tokio::fs::remove_dir_all(&target_dir).await;
    }

    /// A download whose future is dropped part-way (a spawn task aborted, the
    /// runtime shut down on Ctrl-C) must not leave its
    /// `.dora-download-*.partial` behind.
    #[tokio::test]
    async fn cancelled_download_removes_its_partial_file() {
        use std::time::Duration;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        // Headers plus a few body bytes, then a stall: the client has created
        // the temp file and is waiting for more of the body.
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (body_sent_tx, body_sent_rx) = tokio::sync::oneshot::channel();
        let server = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 1024];
            let _ = socket.read(&mut buf).await;
            socket
                .write_all(
                    b"HTTP/1.1 200 OK\r\n\
                      Content-Length: 1048576\r\n\
                      \r\n\
                      partial",
                )
                .await
                .unwrap();
            socket.flush().await.unwrap();
            let _ = body_sent_tx.send(());
            std::future::pending::<()>().await;
        });

        let target_dir = std::env::temp_dir().join(format!(
            "dora-download-cancel-{}-{}",
            std::process::id(),
            addr.port()
        ));
        // No read timeout: only dropping the future can end this download.
        let client = reqwest::Client::builder().no_proxy().build().unwrap();
        let url = format!("http://{addr}/model.bin");

        // Boxed rather than `tokio::pin!`ed so `drop` below drops the future
        // itself, not just a pinned reference to it.
        let mut download = Box::pin(super::download_with(
            &client,
            url.as_str(),
            &target_dir,
            None,
        ));
        let partials = |dir: &std::path::Path| -> Vec<String> {
            std::fs::read_dir(dir)
                .map(|entries| {
                    entries
                        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
                        .collect()
                })
                .unwrap_or_default()
        };
        // Drive the download until the server has sent the first body bytes
        // and the client has created its temp file (polled, not a fixed
        // sleep, so a slow runner cannot make this flaky).
        tokio::select! {
            result = &mut download => panic!("download finished early: {result:?}"),
            _ = async {
                body_sent_rx.await.unwrap();
                while partials(&target_dir).is_empty() {
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            } => {}
        }
        assert_eq!(
            partials(&target_dir).len(),
            1,
            "expected exactly the in-progress temp file before cancelling"
        );

        // Cancel by dropping the in-flight future.
        drop(download);

        assert!(
            partials(&target_dir).is_empty(),
            "a cancelled download left files behind: {:?}",
            partials(&target_dir)
        );

        server.abort();
        let _ = tokio::fs::remove_dir_all(&target_dir).await;
    }
}
