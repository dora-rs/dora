#!/usr/bin/env python3
"""Compare every surface frozen by the dora 1.0 guarantee against a baseline.

`docs/api-rust.md` ("Stability scope at 1.0") lists what 1.x freezes. Three
mechanisms back it today -- exact version pins, feature gates, and the
publish-graph gate -- and all three are about *cargo*. They say nothing about
the surfaces users actually touch: the C header, the cxx bridge, the dataflow
YAML schema, the `dora` command, and the postcard wire format. Those could all
break with nothing failing until someone's deployment desynchronized.

This script closes that gap without compiling anything: every surface here is
extracted from source text (or a checked-in snapshot) on both sides, so the
whole gate runs in seconds and can sit in PR CI. The compile-dependent halves
live elsewhere and are wired up by `scripts/qa/breaking-changes.sh`:
`cargo-semver-checks` for the Rust API, and the snapshot-freshness tests that
keep the checked-in inputs here honest.

Exit codes: 0 clean, 1 breaking changes found, 2 the gate could not run.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

# --------------------------------------------------------------------------
# Findings
# --------------------------------------------------------------------------

BREAK = "BREAK"  # incompatible in at least one direction -- fails the gate
WARN = "WARN"  # worth a human look, does not fail the gate
ACCEPTED = "ACCEPTED"  # a BREAK listed in ACCEPTED_FINDINGS -- does not fail the gate


@dataclass
class Finding:
    level: str
    detail: str
    reason: str = ""  # why an ACCEPTED finding was accepted


@dataclass
class SurfaceResult:
    name: str
    findings: list[Finding] = field(default_factory=list)
    skipped: str | None = None
    summary: str = ""

    def breaks(self) -> list[Finding]:
        return [f for f in self.findings if f.level == BREAK]

    def warns(self) -> list[Finding]:
        return [f for f in self.findings if f.level == WARN]

    def accepted(self) -> list[Finding]:
        return [f for f in self.findings if f.level == ACCEPTED]


# --------------------------------------------------------------------------
# Baseline access
# --------------------------------------------------------------------------


class Baseline:
    """Read-only view of the tree at the baseline ref."""

    def __init__(self, root: Path, ref: str, fallback: str | None = None):
        self.root = root
        self.ref = ref
        self.fallback = fallback

    def read_at(self, ref: str, rel: str) -> str | None:
        proc = subprocess.run(
            ["git", "-C", str(self.root), "show", f"{ref}:{rel}"],
            capture_output=True,
            text=True,
        )
        return proc.stdout if proc.returncode == 0 else None

    def read(self, rel: str) -> str | None:
        """File contents at the baseline ref, or None if it did not exist."""
        return self.read_at(self.ref, rel)

    def read_or_fallback(self, rel: str) -> tuple[str | None, str | None]:
        """As `read`, falling back to a second ref for files the release
        predates.

        A surface file added after the last release has nothing to compare
        against, so its check would sit skipped until the *next* release --
        a window in which that surface is unguarded. CI passes the PR's base
        commit as the fallback, which keeps the check live in the meantime by
        asking a narrower question: did this branch remove anything?
        """
        text = self.read(rel)
        if text is not None:
            return text, self.ref
        if self.fallback:
            text = self.read_at(self.fallback, rel)
            if text is not None:
                return text, self.fallback
        return None, None

    def read_many(self, rels: list[str]) -> dict[str, str]:
        """Contents of each of `rels` at the baseline ref, in one git call;
        a path the ref lacks is left out."""
        if not rels:
            return {}
        proc = subprocess.run(
            ["git", "-C", str(self.root), "cat-file", "--batch"],
            input="".join(f"{self.ref}:{rel}\n" for rel in rels).encode(),
            capture_output=True,
            check=True,
        )
        out, pos, files = proc.stdout, 0, {}
        for rel in rels:
            header_end = out.index(b"\n", pos)
            header = out[pos:header_end].split()
            pos = header_end + 1
            if header[-1] == b"missing":
                continue
            size = int(header[2])
            files[rel] = out[pos : pos + size].decode("utf-8", errors="replace")
            pos += size + 1  # the contents are followed by a newline
        return files

    def list_dir(self, rel: str) -> list[str]:
        """Paths under `rel` at the baseline ref (recursive, repo-relative)."""
        proc = subprocess.run(
            ["git", "-C", str(self.root), "ls-tree", "-r", "--name-only", self.ref, rel],
            capture_output=True,
            text=True,
        )
        if proc.returncode != 0:
            return []
        return [line for line in proc.stdout.splitlines() if line]


def tag_sort_key(tag: str) -> tuple:
    """Semver ordering for a `vX.Y.Z[-pre]` tag.

    Not `git tag --sort=-v:refname`: git sorts a prerelease suffix *after* the
    release it precedes unless `versionsort.prereleaseSuffix` is configured, so
    it would call `v1.0.0-rc.5` newer than `v1.0.0` and pick an rc as the
    baseline for the release that superseded it.
    """
    match = re.fullmatch(r"v(\d+)\.(\d+)\.(\d+)(?:-(.+))?", tag)
    if not match:
        return ()
    major, minor, patch, pre = match.groups()
    # A prerelease sorts below the same version's final release.
    return (int(major), int(minor), int(patch), 0 if pre else 1, pre or "")


def grep_tracked(root: Path, ref: str | None, pattern: str) -> dict[str, str]:
    """Matching lines from tracked `Cargo.toml` files, keyed by path.

    `ref` reads the tree at that revision; None reads the working tree.
    """
    command = ["git", "-C", str(root), "grep", pattern]
    if ref:
        command.append(ref)
    command += ["--", "*Cargo.toml"]
    output = subprocess.run(command, capture_output=True, text=True).stdout
    hits: dict[str, str] = {}
    for line in output.splitlines():
        if ref and line.startswith(f"{ref}:"):
            line = line[len(ref) + 1 :]
        path, _, content = line.partition(":")
        if path:
            hits[path] = hits.get(path, "") + content + "\n"
    return hits


def resolve_baseline(root: Path) -> str:
    """The newest released tag -- what deployed users are actually running."""
    proc = subprocess.run(
        ["git", "-C", str(root), "tag", "--list", "v*"],
        capture_output=True,
        text=True,
        check=True,
    )
    tags = [t for t in proc.stdout.splitlines() if t and tag_sort_key(t)]
    if not tags:
        raise SystemExit(
            "error: no release tags found. A shallow checkout has none — CI "
            "uses `fetch-depth: 0` for this reason; locally, `git fetch "
            "--tags`. Or name one with --baseline <ref>."
        )
    return max(tags, key=tag_sort_key)


def baseline_ref(root: Path, explicit: str | None = None) -> str:
    """The ref every half of the gate compares against: `--baseline`, then
    `BREAKING_BASELINE`, then the newest release tag."""
    return explicit or os.environ.get("BREAKING_BASELINE") or resolve_baseline(root)


# --------------------------------------------------------------------------
# Shared text helpers
# --------------------------------------------------------------------------


def strip_c_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def strip_rust_comments(text: str) -> str:
    """Drop `//` line comments (doc comments included).

    Block comments are left alone: they are rare in the files parsed here and
    stripping them naively would corrupt any `*/` inside a string literal.
    """
    return re.sub(r"//[^\n]*", "", text)


def collapse_ws(text: str) -> str:
    return re.sub(r"\s+", " ", text).strip()


def balanced_block(
    text: str, open_idx: int, open_ch: str = "{", close_ch: str = "}"
) -> tuple[str, int]:
    """Body of the bracketed group starting at `open_idx`, and the index after."""
    depth = 0
    for i in range(open_idx, len(text)):
        if text[i] == open_ch:
            depth += 1
        elif text[i] == close_ch:
            depth -= 1
            if depth == 0:
                return text[open_idx + 1 : i], i + 1
    raise ValueError(f"unbalanced {open_ch}{close_ch}")


@dataclass
class RustSource:
    """A Rust file with its comments blanked out, plus a second copy in which
    the contents of string and char literals are blanked as well.

    Both keep every character's offset (and every newline), so a position
    found in `masked` -- where a brace or a `fn` inside a string can no longer
    mislead a bracket count or a regex -- indexes `code` and the original
    file alike. `strings` holds each string literal as `(start, end,
    contents)`, `start..end` covering the quotes too.
    """

    code: str
    masked: str
    strings: list[tuple[int, int, str]]

    def line_of(self, pos: int) -> int:
        return self.code.count("\n", 0, pos) + 1


LEX_TOKEN_RE = re.compile(r"""//|/\*|\b[bc]?r(#*)"|"|'""")
BLOCK_COMMENT_RE = re.compile(r"/\*|\*/")


def lex_rust(text: str) -> RustSource:
    """Blank comments (nested block comments included) and literal contents.

    A small lexer rather than regexes, because the two go wrong in each
    other's company: `"http://..."` looks like a comment and `'{'` like an
    opening brace.
    """
    code, masked = list(text), list(text)
    strings: list[tuple[int, int, str]] = []
    n, i = len(text), 0

    def blank(start: int, end: int, *, keep_code: bool) -> None:
        piece = re.sub(r"[^\n]", " ", text[start:end])
        masked[start:end] = piece
        if not keep_code:
            code[start:end] = piece

    while (token := LEX_TOKEN_RE.search(text, i)) is not None:
        i, kind = token.start(), token.group(0)
        if kind == "//":
            end = text.find("\n", i)
            end = n if end == -1 else end
            blank(i, end, keep_code=False)
            i = end
        elif kind == "/*":
            depth, j = 1, i + 2
            while depth and (m := BLOCK_COMMENT_RE.search(text, j)):
                depth += 1 if m.group(0) == "/*" else -1
                j = m.end()
            j = j if not depth else n
            blank(i, j, keep_code=False)
            i = j
        elif kind.endswith('"') and kind != '"':  # a raw string, r#"..."#
            hashes = token.group(1)
            close = text.find('"' + hashes, token.end())
            end = n if close == -1 else close
            strings.append((i, min(n, end + 1 + len(hashes)), text[token.end() : end]))
            blank(token.end(), end, keep_code=True)
            i = min(n, end + 1 + len(hashes))
        elif kind == '"':
            j = i + 1
            while j < n and text[j] != '"':
                j += 2 if text[j] == "\\" else 1
            end = min(j, n)
            strings.append((i, min(n, end + 1), text[i + 1 : end]))
            blank(i + 1, end, keep_code=True)
            i = end + 1
        else:
            # A char literal ('x', '\n', '\u{7b}'), not a lifetime ('a).
            if text[i + 1 : i + 2] == "\\":
                close = text.find("'", i + 3)
            elif text[i + 2 : i + 3] == "'":
                close = i + 2
            else:
                close = -1
            if close == -1:
                i += 1
            else:
                blank(i + 1, close, keep_code=True)
                i = close + 1
    return RustSource("".join(code), "".join(masked), strings)


def test_code_spans(src: RustSource) -> tuple[list[tuple[int, int]], list[str]]:
    """Spans of `#[cfg(test)] mod name { ... }` blocks, and the names of
    `#[cfg(test)] mod name;` declarations, whose bodies live in other files."""
    spans, external = [], []
    for match in re.finditer(
        r"#\[cfg\(\s*(?:test|all\((?![^\]]*\b(?:not|any)\s*\()[^\]]*\btest\b[^\]]*\))\s*\)\]\s*(?:#\[[^\]]*\]\s*)*"
        r"(?:pub(?:\([^)]*\))?\s+)?mod\s+(\w+)\s*([{;])",
        src.masked,
    ):
        if match.group(2) == ";":
            external.append(match.group(1))
        else:
            _, end = balanced_block(src.masked, match.end() - 1)
            spans.append((match.start(), end))
    return spans, external


def split_top_level(text: str, sep: str = ",") -> list[str]:
    """Split on `sep`, ignoring separators nested in (), [], <> or {}."""
    parts, depth, current = [], 0, []
    for ch in text:
        if ch in "([{<":
            depth += 1
        elif ch in ")]}>":
            depth -= 1
        if ch == sep and depth == 0:
            parts.append("".join(current))
            current = []
        else:
            current.append(ch)
    parts.append("".join(current))
    return [p.strip() for p in parts if p.strip()]


def compare_ordered(
    kind: str,
    owner: str,
    old: list[str],
    new: list[str],
    *,
    added_level: str,
    reorder_note: str,
) -> list[Finding]:
    """Compare two ordered member lists where position is part of the contract.

    Used for anything whose encoding is positional: C enum constants (ordinals),
    postcard struct fields and enum discriminants. Removal, rename and reorder
    are all breaking; whether an *addition* breaks depends on the encoding, so
    the caller passes its severity.
    """
    findings = []
    removed = [m for m in old if m not in new]
    added = [m for m in new if m not in old]
    for m in removed:
        findings.append(Finding(BREAK, f"{owner}: {kind} `{m}` removed"))
    for m in added:
        findings.append(Finding(added_level, f"{owner}: {kind} `{m}` added"))
    # Reorder: compare the members present on both sides in their two orders.
    kept_old = [m for m in old if m in new]
    kept_new = [m for m in new if m in old]
    if kept_old != kept_new and not removed:
        findings.append(
            Finding(BREAK, f"{owner}: {kind} order changed ({reorder_note})")
        )
    # An addition anywhere but the end shifts every later member's position.
    # Nothing was removed and the shared members kept their order, so `old` is
    # a subsequence of `new`: appending is exactly `new` starting with `old`.
    if added and not removed and kept_old == kept_new and new[: len(old)] != old:
        findings.append(
            Finding(
                BREAK,
                f"{owner}: {kind} inserted before the end, shifting later "
                f"{kind}s ({reorder_note})",
            )
        )
    return findings


VARIANT_BODY_RE = re.compile(r"^(\w+)\s*\{(.*)\}\s*$", re.DOTALL)


def split_json_variant_bodies(
    owner: str, old: list[str], new: list[str]
) -> tuple[list[Finding], list[str], list[str]]:
    """Diff struct-variant *bodies* of a JSON-framed enum, by field name.

    Returns the body findings plus both member lists rewritten to bare variant
    names, so the caller's ordinary variant comparison still sees additions,
    removals and reorderings -- it just no longer mistakes a field appended
    inside a body for the variant being replaced.

    Only for `NON_POSTCARD_MODULES`. Under postcard a struct-variant's fields
    are as positional as a struct's, so the strict string match is correct there
    and this must not be applied.

    A variant whose rendering carries a ` [serde: ..]` suffix (a wire-affecting
    attribute on the variant itself) does not match the body pattern and keeps
    the strict match -- the conservative direction. Field attributes render
    inside the braces (see `normalize_member`), so they don't.
    """

    def parse(members: list[str]) -> list[tuple[str, list[str] | None]]:
        # (variant name, its fields) -- fields is None for a unit/tuple variant.
        return [
            (m.group(1), split_top_level(m.group(2))) if (m := VARIANT_BODY_RE.match(s)) else (s, None)
            for s in members
        ]

    old_parsed, new_parsed = parse(old), parse(new)
    new_by_variant = dict(new_parsed)
    findings: list[Finding] = []
    for variant, old_fields in old_parsed:
        if variant not in new_by_variant:
            continue  # the caller's variant diff reports the removal
        new_fields = new_by_variant[variant]
        if (old_fields is None) != (new_fields is None):
            # `"Hello"` and `{"Hello":{..}}` are different JSON shapes; neither
            # side decodes the other's.
            findings.append(
                Finding(
                    BREAK,
                    f"{owner} variant `{variant}` changed between unit and struct form",
                )
            )
            continue
        if old_fields is None:
            continue
        # Deliberately not `compare_ordered`: position carries no meaning in
        # named JSON framing, so neither a reorder nor an insert before the end
        # is a break here. Only losing or retyping a field is.
        for field in old_fields:
            if field not in new_fields:
                findings.append(
                    Finding(
                        BREAK, f"{owner} variant `{variant}`: field `{field}` removed"
                    )
                )
        for field in new_fields:
            if field not in old_fields:
                findings.append(
                    Finding(
                        WARN, f"{owner} variant `{variant}`: field `{field}` added"
                    )
                )
    return findings, [n for n, _ in old_parsed], [n for n, _ in new_parsed]


def compare_signature_maps(
    noun: str,
    old: dict[str, str],
    new: dict[str, str],
    *,
    added_level: str = WARN,
) -> list[Finding]:
    """Compare `name -> signature` maps: the C functions and the cxx fns."""
    findings = []
    for name, signature in old.items():
        if name not in new:
            findings.append(Finding(BREAK, f"{noun} `{name}` removed"))
        elif new[name] != signature:
            findings.append(
                Finding(
                    BREAK,
                    f"{noun} `{name}` signature changed: "
                    f"`{signature}` -> `{new[name]}`",
                )
            )
    for name in new:
        if name not in old:
            findings.append(Finding(added_level, f"{noun} `{name}` added"))
    return findings


def compare_member_maps(
    noun: str,
    member_kind: str,
    old: dict[str, list[str]],
    new: dict[str, list[str]],
    *,
    added_level: str,
    reorder_note: str,
) -> list[Finding]:
    """Compare `name -> ordered members` maps: C enums, cxx structs and enums."""
    findings = []
    for name, members in old.items():
        if name not in new:
            findings.append(Finding(BREAK, f"{noun} `{name}` removed"))
            continue
        findings.extend(
            compare_ordered(
                member_kind,
                f"{noun} `{name}`",
                members,
                new[name],
                added_level=added_level,
                reorder_note=reorder_note,
            )
        )
    return findings


# --------------------------------------------------------------------------
# Surface 1: the C node API header
# --------------------------------------------------------------------------

C_HEADER = "apis/c/node/node_api.h"


def parse_c_header(text: str) -> dict:
    """Functions (name -> type signature) and enums (name -> ordered constants).

    Parameter *names* are dropped: renaming one is not a break in C, and keeping
    them would report every doc-driven rename as a signature change.
    """
    text = strip_c_comments(text)

    enums: dict[str, list[str]] = {}
    for match in re.finditer(r"\benum\s+(\w+)\s*\{([^}]*)\}", text):
        constants = []
        for entry in split_top_level(match.group(2)):
            name = entry.split("=")[0].strip()
            if name:
                constants.append(name)
        enums[match.group(1)] = constants
    # Remove the enum bodies so the function scan below cannot see into them.
    text = re.sub(r"\benum\s+\w+\s*\{[^}]*\}", " ", text)

    functions: dict[str, str] = {}
    for match in re.finditer(r"([\w\s*]+?)\s*\b(\w+)\s*\(([^)]*)\)\s*;", text):
        ret, name, params = match.group(1), match.group(2), match.group(3)
        functions[name] = f"{normalize_c_type(ret)} ({normalize_c_params(params)})"

    return {"functions": functions, "enums": enums}


C_TYPE_KEYWORDS = {
    "void", "char", "short", "int", "long", "float", "double", "signed",
    "unsigned", "size_t", "const", "enum", "struct", "union", "_Bool",
}


def normalize_c_type(text: str) -> str:
    return collapse_ws(text.replace("*", " * "))


def normalize_c_params(params: str) -> str:
    out = []
    for param in split_top_level(params):
        tokens = normalize_c_type(param).split()
        # Drop a trailing parameter name, but never the type itself.
        if len(tokens) > 1 and re.fullmatch(r"[A-Za-z_]\w*", tokens[-1]):
            if tokens[-1] not in C_TYPE_KEYWORDS:
                tokens = tokens[:-1]
        out.append(" ".join(tokens))
    return ", ".join(out)


def check_c_header(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name=f"C node API ({C_HEADER})")
    old_text = baseline.read(C_HEADER)
    if old_text is None:
        result.skipped = "not present in the baseline"
        return result
    old = parse_c_header(old_text)
    new = parse_c_header((root / C_HEADER).read_text())

    result.findings += compare_signature_maps(
        "function", old["functions"], new["functions"]
    )
    # C enum constants are ABI: their ordinals are compiled into every node
    # built against the old header.
    result.findings += compare_member_maps(
        "enum",
        "constant",
        old["enums"],
        new["enums"],
        added_level=WARN,
        reorder_note="ordinals are compiled into existing nodes",
    )

    result.summary = (
        f"{len(new['functions'])} functions, {len(new['enums'])} enums"
    )
    return result


# --------------------------------------------------------------------------
# Surface 2: the C++ node API (cxx bridge)
# --------------------------------------------------------------------------

CXX_BRIDGE = "apis/c++/node/src/lib.rs"


def parse_cxx_bridge(text: str) -> dict:
    """Items declared in `#[cxx::bridge] mod ffi { ... }`.

    That block *is* the C++ API: cxx generates the header from it, so every
    struct field, enum variant and fn signature here is user-visible.
    """
    text = strip_rust_comments(text)
    match = re.search(r"#\[cxx::bridge\][\s\S]*?\bmod\s+\w+\s*\{", text)
    if not match:
        raise ValueError("no #[cxx::bridge] module found")
    body, _ = balanced_block(text, match.end() - 1)

    structs: dict[str, list[str]] = {}
    enums: dict[str, list[str]] = {}
    functions: dict[str, str] = {}

    for m in re.finditer(r"\b(?:pub\s+)?(struct|enum)\s+(\w+)\s*\{", body):
        block, _ = balanced_block(body, m.end() - 1)
        members = []
        for entry in split_top_level(block):
            entry = re.sub(r"#\[[^\]]*\]", " ", entry).strip()
            if not entry:
                continue
            if m.group(1) == "struct":
                members.append(collapse_ws(entry))
            else:
                members.append(entry.split("=")[0].split("(")[0].strip())
        if m.group(1) == "struct":
            structs[m.group(2)] = members
        else:
            enums[m.group(2)] = members

    for m in re.finditer(r"\b(?:unsafe\s+)?extern\s+\"[^\"]+\"\s*\{", body):
        block, _ = balanced_block(body, m.end() - 1)
        # Strip out any nested attribute noise, then take `;`-terminated decls.
        block = re.sub(r"#\[[^\]]*\]", " ", block)
        for decl in block.split(";"):
            decl = collapse_ws(decl)
            fn = re.match(r"(?:pub\s+)?(?:unsafe\s+)?fn\s+(\w+)\s*(.*)", decl)
            if fn:
                name, sig = fn.group(1), collapse_ws(fn.group(2))
                # `fn next` is declared once per receiver type, so the receiver
                # is part of the identity -- keyed by name alone, dropping one
                # of them would look like no change at all.
                receiver = re.search(r"\bself\s*:\s*&(?:mut\s+)?(\w+)", sig)
                key = f"{receiver.group(1)}::{name}" if receiver else name
                functions[key] = sig

    return {"structs": structs, "enums": enums, "functions": functions}


def check_cxx_bridge(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name="C++ node API (cxx bridge)")
    old_text = baseline.read(CXX_BRIDGE)
    if old_text is None:
        result.skipped = "not present in the baseline"
        return result
    old = parse_cxx_bridge(old_text)
    new = parse_cxx_bridge((root / CXX_BRIDGE).read_text())

    result.findings += compare_member_maps(
        "struct",
        "field",
        old["structs"],
        new["structs"],
        # A new field changes the generated C++ struct layout.
        added_level=BREAK,
        reorder_note="the generated C++ struct layout changes",
    )
    result.findings += compare_member_maps(
        "enum",
        "variant",
        old["enums"],
        new["enums"],
        added_level=WARN,
        reorder_note="discriminants are compiled into existing nodes",
    )
    result.findings += compare_signature_maps(
        "fn", old["functions"], new["functions"]
    )

    result.summary = (
        f"{len(new['structs'])} structs, {len(new['enums'])} enums, "
        f"{len(new['functions'])} fns"
    )
    return result


# --------------------------------------------------------------------------
# Surface 3: the dataflow YAML schema
# --------------------------------------------------------------------------

# `libraries/core/dora-schema.json` is deliberately absent: it is a byte-for-byte
# copy of the root file (the generator writes both), so diffing it would report
# every schema finding twice. The freshness check in breaking-changes.sh still
# covers it -- there the point is that the copies stay in step.
SCHEMAS = ["dora-schema.json", "libraries/core/dora-node-schema.json"]


UNION_KEYS = ("oneOf", "anyOf", "allOf")


def subschema_key(node) -> str:
    """Stable identity for one alternative of a `oneOf` / `anyOf` list.

    Not its index. schemars emits one alternative per enum variant, so an
    added variant shifts every later index and an index-keyed diff then
    compares unrelated alternatives -- reporting a pile of breaks for a purely
    additive change. Keyed by content, an insertion is just an insertion.
    """
    if isinstance(node, dict):
        if "$ref" in node:
            return str(node["$ref"]).rsplit("/", 1)[-1]
        if "const" in node:
            return f"const={json.dumps(node['const'], sort_keys=True)}"
        if isinstance(node.get("enum"), list):
            return "enum=" + ",".join(sorted(json.dumps(v) for v in node["enum"]))
        if isinstance(node.get("properties"), dict):
            return "object{" + ",".join(sorted(node["properties"])) + "}"
        if "type" in node:
            t = node["type"]
            return t if isinstance(t, str) else "|".join(sorted(t))
    digest = hashlib.sha256(json.dumps(node, sort_keys=True).encode()).hexdigest()
    return f"sha:{digest[:12]}"


def union_member_keys(members: list) -> list[str]:
    """`subschema_key` per member, disambiguated if two collide."""
    keys, seen = [], {}
    for member in members:
        key = subschema_key(member)
        seen[key] = seen.get(key, 0) + 1
        keys.append(key if seen[key] == 1 else f"{key}#{seen[key]}")
    return keys


def flatten_schema(node, path: str = "#", out: dict | None = None) -> dict:
    """Map every schema location to the parts of it a dataflow can depend on.

    Keyed by JSON pointer, so `$defs` entries line up across versions even when
    the file is reordered. `$ref` is not followed -- each definition is visited
    once, where it is defined.
    """
    if out is None:
        out = {}
    if isinstance(node, dict):
        entry = {}
        if isinstance(node.get("properties"), dict):
            entry["properties"] = sorted(node["properties"])
        if isinstance(node.get("required"), list):
            entry["required"] = sorted(str(r) for r in node["required"])
        if isinstance(node.get("enum"), list):
            entry["enum"] = sorted(json.dumps(v, sort_keys=True) for v in node["enum"])
        if "type" in node:
            t = node["type"]
            entry["type"] = sorted(t) if isinstance(t, list) else [t]
        if isinstance(node.get("additionalProperties"), bool):
            entry["additionalProperties"] = node["additionalProperties"]
        unions = {}
        for key in UNION_KEYS:
            if isinstance(node.get(key), list):
                unions[key] = union_member_keys(node[key])
        if unions:
            entry["unions"] = unions
        if entry:
            out[path] = entry
        for key, value in node.items():
            if key in UNION_KEYS and isinstance(value, list):
                for member_key, member in zip(unions[key], value):
                    flatten_schema(member, f"{path}/{key}/{member_key}", out)
            else:
                flatten_schema(value, f"{path}/{key}", out)
    elif isinstance(node, list):
        for i, value in enumerate(node):
            flatten_schema(value, f"{path}/{i}", out)
    return out


def diff_schema(old: dict, new: dict) -> list[Finding]:
    findings = []
    reported_gone: list[str] = []
    for path, old_entry in old.items():
        if path not in new:
            # Only report the outermost removal: every child of a removed
            # definition is also missing, and listing them all buries it.
            if any(path.startswith(p + "/") for p in reported_gone):
                continue
            reported_gone.append(path)
            # A removed property or union alternative is already reported
            # against its parent, in the parent's own terms. Reporting the
            # vanished path too says the same thing twice, less clearly.
            parent, _, _ = path.rpartition("/")
            covered_by_parent = parent.endswith("/properties") or parent.endswith(
                UNION_KEYS
            )
            if covered_by_parent and parent.rpartition("/")[0] in new:
                continue
            findings.append(Finding(BREAK, f"{path}: removed from the schema"))
            continue
        new_entry = new[path]
        for prop in old_entry.get("properties", []):
            if prop not in new_entry.get("properties", []):
                findings.append(Finding(BREAK, f"{path}: property `{prop}` removed"))
        for req in new_entry.get("required", []):
            if req not in old_entry.get("required", []):
                findings.append(
                    Finding(
                        BREAK,
                        f"{path}: `{req}` is now required, so dataflows that "
                        "omit it stop validating",
                    )
                )
        for value in old_entry.get("enum", []):
            if value not in new_entry.get("enum", []):
                findings.append(Finding(BREAK, f"{path}: enum value {value} removed"))
        for t in old_entry.get("type", []):
            if t not in new_entry.get("type", []):
                findings.append(Finding(BREAK, f"{path}: no longer accepts type `{t}`"))
        for key, members in old_entry.get("unions", {}).items():
            now = new_entry.get("unions", {}).get(key, [])
            for member in members:
                if member not in now:
                    findings.append(
                        Finding(BREAK, f"{path}: {key} no longer accepts `{member}`")
                    )
        if new_entry.get("additionalProperties") is False and old_entry.get(
            "additionalProperties"
        ) is not False:
            findings.append(
                Finding(BREAK, f"{path}: additional properties are now rejected")
            )
    return findings


SCHEMA_SURFACE = "Dataflow YAML schema"


def check_schema(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name=SCHEMA_SURFACE)
    checked = 0
    for rel in SCHEMAS:
        old_text = baseline.read(rel)
        if old_text is None:
            continue
        current = root / rel
        if not current.exists():
            result.findings.append(Finding(BREAK, f"{rel}: schema file removed"))
            continue
        old = flatten_schema(json.loads(old_text))
        new = flatten_schema(json.loads(current.read_text()))
        for finding in diff_schema(old, new):
            result.findings.append(Finding(finding.level, f"{rel} {finding.detail}"))
        checked += 1
    if checked == 0:
        result.skipped = "no schema files in the baseline"
        return result
    result.summary = f"{checked} schema files"
    return result


# --------------------------------------------------------------------------
# Surface 4: the postcard wire format (dora-message)
# --------------------------------------------------------------------------

WIRE_DIR = "libraries/message/src"

# Modules in `dora-message` that are framed as JSON or YAML, not positional
# postcard binary:
# - `descriptor` is dataflow YAML/JSON descriptors (governed by Surface 3:
#   Dataflow YAML schema, and made #[non_exhaustive] in #3387).
# - WebSocket protocol modules (*_to_*.rs, ws_protocol.rs) use serde_json framing
#   with named keys, so additive fields are backward- and forward-compatible.
NON_POSTCARD_MODULES = {
    "dynamic_node",  # additive JSON bootstrap envelope; ordinary node IPC stays postcard
    # NodeConfigV2/RuntimeConfigV2: YAML in DORA_NODE_CONFIG/DORA_RUNTIME_CONFIG,
    # JSON inside dynamic_node::DynamicNodeConfigReplyV2; never postcard.
    "node_config",
    "descriptor",
    "daemon_to_coordinator",
    "coordinator_to_daemon",
    "cli_to_coordinator",
    "coordinator_to_cli",
    "ws_protocol",
}

# Types whose readers and writers are built separately, so a newer reader
# must decode what an older writer sends and the other way round: a node built
# against a newer `dora-node-api` is spawned by an older daemon, and a node
# built against an older one by a newer daemon. So every field must stay
# optional on decode once it was (`#[serde(default)]`, or an `Option` without
# a custom deserializer), a new field must be optional, and a new enum variant
# breaks the older reader. A writer may only leave out (`skip_serializing_if`)
# a field the older reader can do without. Elsewhere in the JSON modules an
# added named field stays a note. Types nested in these (e.g.
# `DynamicNodePeering`) are checked by their own module's rules only.
DEFAULT_REQUIRED_MODULES = {"node_config"}
# The same rule for single types elsewhere; for an enum it applies to the
# fields of its struct variants.
DEFAULT_REQUIRED_TYPES = {"dynamic_node::DynamicNodeConfigReplyV2"}

# A type that replaced an older type with the same serialized shape. Until a
# release carries the new type, the baseline only has its predecessor, which
# older peers still send and read, so the new type is checked against it.
WIRE_PREDECESSORS = {
    "node_config::NodeConfigV2": "daemon_to_node::NodeConfig",
    "node_config::RuntimeConfigV2": "daemon_to_node::RuntimeConfig",
    "dynamic_node::DynamicNodeConfigReplyV2": "dynamic_node::DynamicNodeConfigReply",
}
# Inside a substituted type, other replacement types are spelled by their
# predecessors' names, so `node: NodeConfigV2` matches `node: NodeConfig`.
PREDECESSOR_NAMES = {
    name.split("::")[-1]: predecessor.split("::")[-1]
    for name, predecessor in WIRE_PREDECESSORS.items()
}
PREDECESSOR_NAME_RE = re.compile(r"\b(" + "|".join(map(re.escape, PREDECESSOR_NAMES)) + r")\b")


def requires_defaults(name: str) -> bool:
    return name.split("::")[0] in DEFAULT_REQUIRED_MODULES or name in DEFAULT_REQUIRED_TYPES


def field_names(members: list[str]) -> list[str]:
    return [m.partition(":")[0].strip() for m in members]


def variant_name(member: str) -> str:
    return re.match(r"\w*", member).group(0)


def variant_bodies(members: list[str]) -> dict[str, list[str]]:
    """`variant -> its fields` for the struct variants among `members`."""
    return {
        m.group(1): [f for f in split_top_level(m.group(2)) if f.strip()]
        for member in members
        if (m := VARIANT_BODY_RE.match(member))
    }


def diff_optional_fields(owner: str, old: dict, new: dict) -> list[Finding]:
    """Fields one side may leave out while the other side requires them.

    `old` and `new` hold `fields` (rendered members), `optional` (names a
    reader lets be missing) and `omittable` (names a writer may leave out,
    through `skip_serializing_if` and friends).
    """
    findings = []
    old_names = field_names(old["fields"])

    def report(name: str, problem: str) -> None:
        findings.append(Finding(BREAK, f"{owner} field `{name}` {problem}"))

    for name in field_names(new["fields"]):
        if name not in new["optional"]:
            if name not in old_names:
                report(
                    name,
                    "was added without #[serde(default)] (and is not a plain Option), "
                    "so a newer reader rejects what an older writer sends",
                )
                continue
            if name in old["optional"] or name in old["omittable"]:
                report(
                    name,
                    "is no longer optional on decode, but an older writer may "
                    "leave it out",
                )
        if name in old_names and name in new["omittable"] and name not in old["optional"]:
            report(
                name,
                "may now be left out by the writer, but an older reader requires it",
            )
    return findings


def diff_required_defaults(
    name: str, old_type: dict, new_type: dict, owner: str | None = None
) -> list[Finding]:
    """The `DEFAULT_REQUIRED_MODULES` / `_TYPES` rule for one type."""
    owner = owner or f"`{name}`"

    def side(type_: dict, fields: list[str], variant: str | None = None) -> dict:
        def names(key: str) -> list[str]:
            if variant is None:
                return type_.get(key, [])
            prefix = f"{variant}."
            return [n[len(prefix) :] for n in type_.get(key, []) if n.startswith(prefix)]

        return {"fields": fields, "optional": names("optional"), "omittable": names("omittable")}

    if old_type["kind"] == "struct":
        return diff_optional_fields(
            owner, side(old_type, old_type["members"]), side(new_type, new_type["members"])
        )
    findings = []
    old_variants = {variant_name(m) for m in old_type["members"]}
    for member in new_type["members"]:
        if variant_name(member) not in old_variants:
            findings.append(
                Finding(
                    BREAK,
                    f"{owner} variant `{variant_name(member)}` was added, which an "
                    "older reader cannot decode",
                )
            )
    old_bodies = variant_bodies(old_type["members"])
    for variant, fields in variant_bodies(new_type["members"]).items():
        if variant in old_bodies:
            findings.extend(
                diff_optional_fields(
                    f"{owner} variant `{variant}`",
                    side(old_type, old_bodies[variant], variant),
                    side(new_type, fields, variant),
                )
            )
    return findings


SERDE_WIRE_KEYS = (
    "rename",
    "rename_all",
    "rename_all_fields",
    "flatten",
    "skip",
    "tag",
    "untagged",
    "content",
    "with",
    "serialize_with",
    "deserialize_with",
    "skip_deserializing",
    "deny_unknown_fields",
    "transparent",
    "from",
    "try_from",
    "into",
)


def collect_attribute_run(text: str, i: int) -> tuple[list[str], int]:
    """The run of `#[...]` attributes starting at `i`, and the index after it."""
    attrs = []
    while True:
        while i < len(text) and text[i].isspace():
            i += 1
        if not text.startswith("#[", i):
            return attrs, i
        depth, start = 0, i
        while i < len(text):
            if text[i] == "[":
                depth += 1
            elif text[i] == "]":
                depth -= 1
                if depth == 0:
                    i += 1
                    break
            i += 1
        attrs.append(text[start:i])


# Keys that only move bytes under positional postcard: there a skipped field
# shifts every later one. In the named-field modules leaving out a field the
# reader has a default for is compatible; for the node config types the
# `DEFAULT_REQUIRED_*` rule checks that the reader has one.
POSTCARD_WIRE_KEYS = ("skip_serializing", "skip_serializing_if")


def serde_wire_attrs(attrs: str, postcard: bool = False) -> list[str]:
    """The serde keys in `attrs` that change what goes on the wire.

    `default`, `alias` and friends only widen decoding, so they are dropped:
    treating them as changes would fail the gate on a strictly compatible edit.
    """
    keys = SERDE_WIRE_KEYS + (POSTCARD_WIRE_KEYS if postcard else ())
    return sorted(collapse_ws(part) for key, part in serde_parts(attrs) if key in keys)


def serde_parts(attrs: str) -> list[tuple[str, str]]:
    """`(key, part)` for each item of the `#[serde(...)]` attributes in `attrs`."""
    return [
        (re.match(r"\s*(\w*)", part).group(1), part)
        for attr in re.findall(r"#\[serde\(([^\]]*)\)\]", attrs)
        for part in split_top_level(attr)
    ]


def has_serde_default(attrs: str) -> bool:
    """Whether `attrs` hold a serde `default` (bare or `default = "path"`)."""
    return any(key == "default" for key, _ in serde_parts(attrs))


def decode_rules(entries: list[str], container_default: bool) -> tuple[list[str], list[str]]:
    """Names of the struct fields that a reader lets be missing, and of those
    that a writer may leave out."""
    optional, omittable = [], []
    for entry in entries:
        name, _, ty = normalize_member(entry).partition(":")
        keys = {key for key, _ in serde_parts(entry)}
        # serde treats a missing `Option` as `None` only without a custom
        # deserializer.
        plain_option = ty.strip().startswith("Option<") and not keys & {"with", "deserialize_with"}
        if container_default or "default" in keys or plain_option:
            optional.append(name.strip())
        if keys & {"skip", "skip_serializing", "skip_serializing_if"}:
            omittable.append(name.strip())
    return optional, omittable


def normalize_member(entry: str, postcard: bool = False) -> str:
    """A member as the wire sees it: name, type, and the serde keys that move
    bytes."""
    attrs, after = collect_attribute_run(entry, 0)
    if variant := VARIANT_BODY_RE.match(entry[after:].strip()):
        # A struct variant: each field keeps its own serde keys, so the
        # variant's body can still be split into fields.
        fields = [
            normalize_member(f, postcard) for f in split_top_level(variant.group(2)) if f.strip()
        ]
        kept = serde_wire_attrs(" ".join(attrs), postcard)
        suffix = f" [serde: {', '.join(kept)}]" if kept else ""
        return f"{variant.group(1)} {{ {', '.join(fields)} }}{suffix}"
    kept = serde_wire_attrs(entry, postcard)
    entry = collapse_ws(re.sub(r"#\[[^\]]*\]", " ", entry))
    entry = re.sub(r"^pub(\([^)]*\))?\s+", "", entry)
    # A trailing comma inside a braced variant payload is rustfmt's choice, not
    # a wire change -- normalize it away so reformatting cannot fail the gate.
    entry = re.sub(r",\s*(?=[}\)])", " ", entry)
    entry = collapse_ws(entry)
    suffix = f" [serde: {', '.join(kept)}]" if kept else ""
    return entry + suffix


def blank_spans(src: RustSource, spans: list[tuple[int, int]]) -> RustSource:
    """`src` with `spans` blanked in both copies, offsets unchanged."""
    code, masked = list(src.code), list(src.masked)
    for start, end in spans:
        for j in range(start, end):
            if code[j] != "\n":
                code[j] = masked[j] = " "
    kept = [s for s in src.strings if not any(a <= s[0] < b for a, b in spans)]
    return RustSource("".join(code), "".join(masked), kept)


def strip_cfg_test_modules(src: RustSource) -> RustSource:
    """Blank `#[cfg(test)] mod ... { ... }` blocks.

    Test modules define serde types of their own -- `bulk_bytes.rs` has six --
    and they are not the wire protocol. Left in, deleting a test fixture would
    be reported as a protocol break.
    """
    return blank_spans(src, test_code_spans(src)[0])


def _body_start(masked: str, i: int) -> int | None:
    """Index of the `{` that opens the item whose header starts at `i`, or
    None if a `;` ends it first. Brackets are skipped, so the `;` of an array
    type (`fn f(x: [u8; 4])`) does not end the header; a bracket closed that
    was not opened here means `i` was not an item header at all."""
    depth = 0
    for j in range(i, len(masked)):
        ch = masked[j]
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth -= 1
            if depth < 0:
                return None
        elif depth == 0 and ch == "{":
            return j
        elif depth == 0 and ch == ";":
            return None
    return None


def cfg_suffix(attrs: list[str]) -> str:
    """The item's `#[cfg(..)]` attributes, without any whitespace, so the
    text does not depend on how rustfmt lays them out."""
    return " ".join(re.sub(r"\s+", "", a) for a in attrs if a.startswith("#[cfg("))


def add_unique(
    table: dict, cfgs: dict, key: str, attrs: list[str], value, in_fn: bool = False
) -> None:
    """Put `value` in `table` under `key`, or -- for two items of one name
    compiled under different `#[cfg]`s -- under `key` plus each item's cfg.
    `attrs` holds the cfgs of the enclosing `fn`s, `impl`s and `mod`s too, so
    a `#[cfg(unix)]` / `#[cfg(windows)]` pair of functions that each declare
    one type splits the same way. Both get the suffix, so the keys do not
    depend on which comes first.

    Inside a function (`in_fn`), two items that still clash sit in sibling
    blocks (`if .. { struct P } else { struct P }`); the later ones get a
    position, `#2`, `#3`, in source order. Anywhere else they cannot be told
    apart, so that is an error rather than a silent overwrite."""
    if key in table or f"{key} " in cfgs:
        cfgs[f"{key} "] = ""  # marks `key` as split: later ones get a suffix too
        if key in table:
            first = table.pop(key)
            first_key = f"{key} {cfgs[key]}".rstrip()
            if first_key in table:
                raise ValueError(f"two items are both named `{first_key}`")
            table[first_key] = first
        key = f"{key} {cfg_suffix(attrs)}".rstrip()
        if key in table:
            if not in_fn:
                raise ValueError(f"two items are both named `{key}`")
            n = 2
            while f"{key} #{n}" in table:
                n += 1
            key = f"{key} #{n}"
    else:
        cfgs[key] = cfg_suffix(attrs)
    table[key] = value


def strip_generics(text: str) -> str:
    """`text` without its `<...>` groups, however deeply nested."""
    text = text.replace("->", "  ")
    out, depth = [], 0
    for ch in text:
        if ch == "<":
            depth += 1
        elif ch == ">":
            depth = max(0, depth - 1)
        elif depth == 0:
            out.append(ch)
    return "".join(out)


def _type_name(text: str) -> str | None:
    """The last path segment of the type at the start of `text`, past any
    `&`, lifetime, `mut`, `dyn` or opening bracket."""
    match = re.match(r"(?:\s|[&(\[*]|'\w+|\b(?:mut|dyn|const)\b)*([\w:]+)", text)
    return match.group(1).split("::")[-1] if match else None


def _skip_angles(text: str, i: int) -> int:
    """Index after the `<...>` group opening at `i`."""
    depth = 0
    for j in range(i, len(text)):
        depth += {"<": 1, ">": -1}.get(text[j], 0)
        if depth == 0:
            return j + 1
    return len(text)


def _impl_type(text: str) -> str | None:
    """A type as an impl header spells it, path prefixes and references
    dropped and generic arguments kept: `&'a std::sync::Arc<T>` -> `Arc<T>`."""
    text = re.sub(r"^(?:\s|&|\*|'\w+|\b(?:mut|dyn|const)\b)*", "", text)
    text = re.sub(r"\b(?:\w+\s*::\s*)+(?=\w)", "", collapse_ws(text))
    return re.sub(r",(?=[>)])", "", text.replace(" ", "")) or None


def impl_name(header: str) -> str | None:
    """`Foo<T>` for `impl<T> Foo<T> where ..`, `Foo as From<A>` for `impl
    From<A> for Foo`: the impl's own parameter list and `where` clause are
    dropped, the self type's and trait's arguments are kept, so the two
    impls of `Deserialize for Wrapper<u8>` and `for Wrapper<u16>` differ."""
    header = header.replace("->", "  ")
    stripped = header.lstrip()
    if stripped.startswith("<"):
        stripped = stripped[_skip_angles(stripped, 0) :]
    depth, cut, split = 0, len(stripped), None
    for i, ch in enumerate(stripped):
        depth += {"<": 1, ">": -1}.get(ch, 0)
        if depth == 0 and re.match(r"\bwhere\b", stripped[i:]) and (i == 0 or not stripped[i - 1].isalnum()):
            cut = i
            break
        if depth == 0 and split is None and re.match(r"\sfor\s", stripped[i:]):
            split = i
    stripped = stripped[:cut]
    if split is None or split >= cut:
        return _impl_type(stripped)
    trait, self_type = _impl_type(stripped[:split]), _impl_type(stripped[split + 4 :])
    return f"{self_type or '_'} as {trait or '_'}"


# What may come right before an item: nothing, the end of another item, a
# block opening, or an attribute. This keeps out an `impl` that only begins
# a line inside a signature (`-> (u16,\n impl Stream)`).
ITEM_START_CHARS = ("", ";", "{", "}", "]")


# Qualifiers that may stand between an item's attributes and its `fn`.
FN_QUALIFIERS_RE = re.compile(
    r"(?:\bpub(?:\s*\([^)]*\))?|\b(?:async|const|unsafe|default)\b|\bextern\s*(?:\"[^\"]*\")?|\s)*$"
)
ATTR_RUN_END_RE = re.compile(r"(?:#\[[^\]]*\]\s*)+$")


def preceding_cfgs(code: str, pos: int) -> list[str]:
    """The `#[cfg(..)]` attributes of the item whose keyword is at `pos`."""
    head = code[max(0, pos - 600) : pos]
    head = head[: FN_QUALIFIERS_RE.search(head).start()]
    run = ATTR_RUN_END_RE.search(head)
    if not run:
        return []
    attrs, _ = collect_attribute_run(run.group(0), 0)
    return [a for a in attrs if a.startswith("#[cfg(")]


def item_scopes(masked: str, code: str | None = None) -> list[tuple[int, int, str, str, list[str]]]:
    """`(start, end, name, kind, cfgs)` of every `fn` body, `impl` block and
    inline `mod`, nested ones included. An `impl` is named after its self type
    and trait, so `fn deserialize` in two impls of one module differ. `cfgs`
    are the scope's own `#[cfg]` attributes, read from `code` (the unmasked
    text, so `feature = ".."` values survive)."""
    code = masked if code is None else code
    scopes = []
    item_re = (
        r"\bfn\s+(\w+)"
        r"|^[ \t]*(?:pub(?:\([^)]*\))?\s+)?mod\s+(\w+)\s*(?=\{)"
        r"|^[ \t]*(?:unsafe\s+)?(impl)\b"
    )
    for match in re.finditer(item_re, masked, flags=re.MULTILINE):
        if not match.group(1) and masked[: match.start()].rstrip()[-1:] not in ITEM_START_CHARS:
            continue
        brace = _body_start(masked, match.end())
        if brace is None:
            continue  # a declaration without a body (trait method, extern fn)
        name = match.group(1) or match.group(2) or impl_name(masked[match.end() : brace])
        if not name:
            continue
        kind = "fn" if match.group(1) else "mod" if match.group(2) else "impl"
        _, end = balanced_block(masked, brace)
        scopes.append((brace, end, name, kind, preceding_cfgs(code, match.start())))
    return scopes


def enclosing_scopes(scopes: list[tuple[int, int, str, str, list[str]]], pos: int) -> list[str]:
    """Names of the `impl`s, `fn`s and `mod`s around `pos`, outermost first."""
    return [name for start, end, name, *_ in scopes if start < pos < end]


def enclosing_cfgs(scopes: list[tuple[int, int, str, str, list[str]]], pos: int) -> list[str]:
    """The `#[cfg]`s of the scopes around `pos`, outermost first."""
    return [cfg for start, end, *_, cfgs in scopes if start < pos < end for cfg in cfgs]


def in_fn(scopes: list[tuple[int, int, str, str, list[str]]], pos: int) -> bool:
    """Whether the innermost scope around `pos` is a function body."""
    around = [(start, kind) for start, end, _, kind, _ in scopes if start < pos < end]
    return bool(around) and max(around)[1] == "fn"


ITEM_RE = re.compile(
    r"(?:pub(?:\([^)]*\))?\s+)?(struct|enum)\s+(\w+)\s*(?:<[^>]*>)?\s*"
)


def parse_wire_types(files: dict[str, str]) -> dict[str, dict]:
    """Serde-derived types in `dora-message`, with members in declaration order.

    postcard is positional and carries no field names or type descriptors, so
    the *order* of a struct's fields and of an enum's variants is the wire
    format. `versions_compatible` is semver-caret, so a 1.0 node and a 1.5
    daemon are waved through the handshake and will then simply misparse each
    other if this drifts.

    Newtypes count: `DataId(String)` becoming `DataId(u64)` changes the bytes
    of every message carrying one. So do container attributes: `#[serde(
    untagged)]` decides whether a variant tag is written at all, and it can sit
    on either side of the derive -- which is why whole attribute *runs* are
    collected rather than scanned forward from the derive.
    """
    types: dict[str, dict] = {}
    cfgs: dict[str, str] = {}
    for rel, text in sorted(files.items()):
        src = strip_cfg_test_modules(lex_rust(text))
        text, scopes = src.code, item_scopes(src.masked, src.code)
        # Full relative path, not just the stem: two `mod.rs`-style files in
        # different subdirectories would otherwise collide and one would
        # silently overwrite the other, shrinking the checked set on both
        # sides at once so the gate still reported "ok".
        module = "::".join(Path(rel).with_suffix("").parts)
        postcard = module.split("::")[0] not in NON_POSTCARD_MODULES
        i = 0
        while True:
            at = text.find("#[", i)
            if at == -1:
                break
            attrs, after = collect_attribute_run(text, at)
            i = after
            joined = " ".join(attrs)
            derives = " ".join(re.findall(r"#\[derive\(([^)]*)\)\]", joined))
            if "Serialize" not in derives and "Deserialize" not in derives:
                continue
            item = ITEM_RE.match(text, after)
            if not item:
                continue
            kind, name = item.group(1), item.group(2)
            rest = item.end()
            optional: list[str] = []
            omittable: list[str] = []
            if rest < len(text) and text[rest] == "{":
                body, i = balanced_block(text, rest)
                entries = [e for e in split_top_level(body) if e.strip()]
                members = [normalize_member(e, postcard) for e in entries]
                if kind == "struct":
                    optional, omittable = decode_rules(entries, has_serde_default(joined))
                else:
                    for entry in entries:
                        bare = entry[collect_attribute_run(entry, 0)[1] :].strip()
                        if m := VARIANT_BODY_RE.match(bare):
                            fields = [f for f in split_top_level(m.group(2)) if f.strip()]
                            opt, omit = decode_rules(fields, False)
                            optional += [f"{m.group(1)}.{name}" for name in opt]
                            omittable += [f"{m.group(1)}.{name}" for name in omit]
            elif rest < len(text) and text[rest] == "(":
                body, i = balanced_block(text, rest, "(", ")")
                members = [
                    f"{idx}: {normalize_member(f, postcard)}"
                    for idx, f in enumerate(split_top_level(body))
                ]
            else:
                members = []
                i = rest
            # A type declared inside a function -- an overlay that reads one
            # key out of a message, a shadow struct that writes one beside it
            # -- is named after the impls and functions around it: two
            # functions in one module may each declare a `BuildOverlay`, and
            # under the bare name the second would silently replace the first.
            # `diff_wire_types` still pairs it with its old self when it moves
            # (see `pair_moved_types`).
            key = "::".join([module, *enclosing_scopes(scopes, item.start()), name])
            # A `#[cfg(unix)]` / `#[cfg(windows)]` pair of one type gets
            # one key per cfg (see `add_unique`).
            at_item = item.start()
            add_unique(types, cfgs, key, [*enclosing_cfgs(scopes, at_item), *attrs], {
                "kind": kind,
                "members": members,
                "container": serde_wire_attrs(joined),
                "optional": optional,
                "omittable": omittable,
            }, in_fn(scopes, at_item))
    return types


def check_wire_format(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name="Wire format (dora-message)")
    old_files = {
        rel[len(WIRE_DIR) + 1 :]: baseline.read(rel) or ""
        for rel in baseline.list_dir(WIRE_DIR)
        if rel.endswith(".rs")
    }
    if not old_files:
        result.skipped = "no dora-message sources in the baseline"
        return result
    old = parse_wire_types(old_files)
    new = parse_wire_types(read_wire_sources(root))
    result.findings = diff_wire_types(old, new)
    result.summary = f"{len(new)} serde types"
    return result


def read_wire_sources(root: Path) -> dict[str, str]:
    """`dora-message` sources keyed by path relative to `WIRE_DIR`, the shape
    `parse_wire_types` takes."""
    base = root / WIRE_DIR
    return {str(p.relative_to(base)): p.read_text() for p in base.rglob("*.rs")}


def pair_moved_types(old: dict[str, dict], new: dict[str, dict]) -> dict[str, dict]:
    """`new`, with a type that only changed scope renamed back to its old key.

    A type declared in a function is keyed by that function's name, so
    hoisting it to module level, or renaming the function, would otherwise
    read as one type removed and another added -- and the type would not be
    compared with its old self. A gone key is paired with a new one of the
    same module and type name when exactly one candidate on each side fits.
    """

    def bare(name: str) -> tuple[str, str]:
        parts = name.split("::")
        return parts[0], parts[-1]

    gone = [name for name in old if name not in new]
    added = [name for name in new if name not in old]
    renamed = {}
    for name in gone:
        fits = [a for a in added if bare(a) == bare(name)]
        rivals = [g for g in gone if bare(g) == bare(name)]
        if len(fits) == 1 and len(rivals) == 1:
            renamed[fits[0]] = name
    return {renamed.get(name, name): value for name, value in new.items()}


def diff_wire_types(old: dict[str, dict], new: dict[str, dict]) -> list[Finding]:
    """Findings between two `parse_wire_types` results."""
    findings: list[Finding] = []
    # A replacement type the baseline doesn't have yet is checked in full
    # against the type it replaces (see WIRE_PREDECESSORS).
    substituted = {
        name: predecessor
        for name, predecessor in WIRE_PREDECESSORS.items()
        if name in new and name not in old and predecessor in old
    }

    def respell(member: str) -> str:
        return PREDECESSOR_NAME_RE.sub(lambda m: PREDECESSOR_NAMES[m.group(1)], member)

    new = pair_moved_types(old, new)
    old = {**old, **{name: old[pred] for name, pred in substituted.items()}}
    new = {
        **new,
        **{
            name: {**new[name], "members": [respell(m) for m in new[name]["members"]]}
            for name in substituted
        },
    }
    for name, old_type in old.items():
        if name not in new:
            findings.append(Finding(BREAK, f"`{name}` removed from the wire protocol"))
            continue
        new_type = new[name]
        if new_type.get("container") != old_type.get("container"):
            # `untagged`, `tag`, `from`/`into`: these decide the framing of the
            # whole type, so a change reshapes every message carrying it.
            findings.append(
                Finding(
                    BREAK,
                    f"`{name}`: serde container attributes changed "
                    f"({old_type.get('container') or 'none'} -> "
                    f"{new_type.get('container') or 'none'})",
                )
            )
        if new_type["kind"] != old_type["kind"]:
            findings.append(
                Finding(
                    BREAK,
                    f"`{name}` changed from {old_type['kind']} to {new_type['kind']}",
                )
            )
            continue
        is_postcard = name.split("::")[0] not in NON_POSTCARD_MODULES
        if old_type["kind"] == "struct":
            if is_postcard:
                # Every field is length-free and positional: adding one makes new
                # messages undecodable by old peers *and* old messages undecodable
                # by new ones, so additions break both directions.
                added_level = BREAK
                note = "postcard encodes fields positionally"
            else:
                # JSON/YAML protocols serialize fields by name, so adding a field
                # (especially with #[serde(default)]) is non-breaking.
                added_level = WARN
                note = "named fields in self-describing framing (JSON/YAML)"
        else:
            # A new variant only breaks new -> old (an old peer cannot decode a
            # discriminant it has never heard of). Old messages still decode,
            # so this is reported rather than blocked -- it is how the protocol
            # is meant to grow.
            added_level = WARN
            note = "postcard encodes the variant index" if is_postcard else "enum variant"
        old_members, new_members = old_type["members"], new_type["members"]
        if old_type["kind"] == "enum" and not is_postcard:
            # A struct-variant's fields are part of its rendered member string,
            # so under the strict match an appended field would read as the
            # variant being replaced -- a BREAK -- while the struct rule above
            # calls the same addition in the same module a WARN. Diff the
            # bodies by field name instead, under that rule.
            extra, old_members, new_members = split_json_variant_bodies(
                f"`{name}`", old_members, new_members
            )
            findings.extend(extra)
        findings.extend(
            compare_ordered(
                "field" if old_type["kind"] == "struct" else "variant",
                f"`{name}`",
                old_members,
                new_members,
                added_level=added_level,
                reorder_note=note,
            )
        )
        if requires_defaults(name):
            findings.extend(diff_required_defaults(name, old_type, new_type))
    # The predecessors stay frozen and describe what every older 1.x peer
    # reads and writes. Comparing a V2 type only with the last release would
    # let a field become optional in one release and be left out by writers in
    # the next, which the oldest readers still reject. So also compare it with
    # the released predecessor. Such a break is permanent, so it is reported
    # against every later baseline too.
    reported = {f.detail for f in findings}
    for name, predecessor in WIRE_PREDECESSORS.items():
        # A substituted type was already compared with its predecessor above.
        if name not in new or predecessor not in old or name in substituted:
            continue
        owner = f"`{name}` (vs. the frozen `{predecessor}` of older peers)"
        for finding in diff_required_defaults(name, old[predecessor], new[name], owner):
            # Skip what the comparison with the last release already reported.
            if finding.detail.replace(owner, f"`{name}`", 1) not in reported:
                findings.append(finding)
        if predecessor in new and any(
            old[predecessor].get(key) != new[predecessor].get(key)
            for key in ("optional", "omittable")
        ):
            findings.append(
                Finding(
                    BREAK,
                    f"`{predecessor}` changed which fields are optional; it is the "
                    f"frozen reference for `{name}` and must stay as released",
                )
            )
    return findings


# --------------------------------------------------------------------------
# Surface 4b: string constants of dora-message
# --------------------------------------------------------------------------

# `pub const NAME: &str = "..."` in `dora-message` names things on the wire:
# metadata parameter keys (`request_id`, `goal_status`, `_framing`) and their
# values, the dropped-log-lines field. A node of one release reads what a
# node of another wrote, and `cargo-semver-checks` sees a removed constant
# but not a changed value.
LOCAL_STR_CONST_RE = re.compile(r"\bconst\s+([A-Z][A-Z0-9_]*)\s*:\s*&\s*(?:'static\s+)?str\s*=\s*$")
PUB_STR_CONST_RE = re.compile(
    r"((?:#\[[^\]]*\]\s*)*)\bpub\s+const\s+(\w+)\s*:\s*&\s*(?:'static\s+)?str\s*=\s*$"
)
# `pub const OLD: &str = NEW;`: a deprecated alias keeps the old name alive.
PUB_STR_ALIAS_RE = re.compile(
    r"\bpub\s+const\s+(\w+)\s*:\s*&\s*(?:'static\s+)?str\s*=\s*((?:\w+\s*::\s*)*(\w+))\s*;"
)


RUST_ESCAPE_RE = re.compile(r"\\(?:\n[ \t\n\r]*|x([0-9a-fA-F]{2})|u\{([0-9a-fA-F_]+)\}|(.))", re.DOTALL)
RUST_SIMPLE_ESCAPES = {"n": "\n", "r": "\r", "t": "\t", "0": "\0", "\\": "\\", "'": "'", '"': '"'}


def unescape_rust(body: str) -> str:
    """The value of a non-raw string literal with body `body`: escapes
    decoded, and a `\\` at a line end dropped together with the line break
    and the next line's leading whitespace, as rustc does."""

    def one(m: re.Match) -> str:
        if m.group(1):
            return chr(int(m.group(1), 16))
        if m.group(2):
            return chr(int(m.group(2).replace("_", ""), 16))
        if m.group(3) is not None:
            return RUST_SIMPLE_ESCAPES.get(m.group(3), m.group(0))
        return ""

    return RUST_ESCAPE_RE.sub(one, body)


def parse_str_consts(files: dict[str, str]) -> dict[str, str]:
    """`module::[scope::]NAME -> value` for every `pub const NAME: &str`
    that is a literal or names another constant, named after the impls,
    functions and inline modules around it.

    An alias (`pub const OLD: &str = NEW;`) takes NEW's value: a bare or
    `Self::` NEW from a constant of the same file, a path-qualified one from
    the `pub` constant at that module path. Aliases are keyed with their
    cfgs like literal constants (see `add_unique`). One that resolves to
    nothing or to more than one value is an error: left out, it would go
    unchecked on both sides of the diff."""
    consts: dict[str, str] = {}
    cfgs: dict[str, str] = {}
    local: dict[str, dict[str, set[str]]] = {}
    aliases = []
    for rel, text in sorted(files.items()):
        src = strip_cfg_test_modules(lex_rust(text))
        module = "::".join(Path(rel).with_suffix("").parts)
        scopes = item_scopes(src.masked, src.code)
        here = local.setdefault(module, {})
        for start, end, value in src.strings:
            if not src.masked[end : end + 8].lstrip().startswith(";"):
                continue
            # Compare what the program sees, not how the source spells it.
            if src.code[start] == '"':
                value = unescape_rust(value)
            if any_const := LOCAL_STR_CONST_RE.search(src.masked[max(0, start - 120) : start]):
                here.setdefault(any_const.group(1), set()).add(value)
            if match := PUB_STR_CONST_RE.search(src.code[max(0, start - 300) : start]):
                name = "::".join([module, *enclosing_scopes(scopes, start), match.group(2)])
                attrs, _ = collect_attribute_run(match.group(1), 0)
                scope_cfgs = enclosing_cfgs(scopes, start)
                add_unique(consts, cfgs, name, [*scope_cfgs, *attrs], value, in_fn(scopes, start))
        for match in PUB_STR_ALIAS_RE.finditer(src.masked):
            scope = enclosing_scopes(scopes, match.start())
            path = re.findall(r"\w+", match.group(2))
            alias_cfgs = [*enclosing_cfgs(scopes, match.start()), *preceding_cfgs(src.code, match.start())]
            key = "::".join([module, *scope, match.group(1)])
            aliases.append((module, key, match.group(1), path, alias_cfgs, in_fn(scopes, match.start())))

    def resolve(module: str, path: list[str]) -> set[str]:
        *prefix, name = path
        prefix = [p for p in prefix if p not in ("Self", "self", "crate", "super", "dora_message")]
        if not prefix:
            return local.get(module, {}).get(name, set())
        want = "::".join([*prefix, name])
        return {
            value
            for key, value in consts.items()
            if (bare := key.split(" ")[0]) == want or bare.endswith(f"::{want}")
        }

    pending = aliases
    while pending:  # an alias may name another alias
        left = []
        for alias in pending:
            module, key, bare, path, alias_cfgs, alias_in_fn = alias
            values = resolve(module, path)
            if len(values) == 1:
                add_unique(consts, cfgs, key, alias_cfgs, next(iter(values)), alias_in_fn)
                local.setdefault(module, {}).setdefault(bare, set()).update(values)
            else:
                left.append(alias)
        if len(left) == len(pending):
            # Left out, it would be unchecked on both sides of the diff.
            raise ValueError(
                "cannot resolve the value of "
                + ", ".join(f"`{alias[1]}`" for alias in left)
                + " (it names no constant, or one with more than one value)"
            )
        pending = left
    return consts


def check_str_consts(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name="String constants (dora-message)")
    old_paths = [rel for rel in baseline.list_dir(WIRE_DIR) if rel.endswith(".rs")]
    if not old_paths:
        result.skipped = "no dora-message sources in the baseline"
        return result
    old = parse_str_consts(
        {rel[len(WIRE_DIR) + 1 :]: text for rel, text in baseline.read_many(old_paths).items()}
    )
    new = parse_str_consts(read_wire_sources(root))
    result.findings = diff_str_consts(old, new)
    result.summary = f"{len(new)} constants"
    return result


def diff_str_consts(old: dict[str, str], new: dict[str, str]) -> list[Finding]:
    """A removed or changed value breaks. A constant that only moved -- gone
    from one path, and the same name and value added at exactly one other --
    is a note: the value on the wire is the same."""
    findings = []
    gone = {name: value for name, value in old.items() if name not in new}
    added = {name: value for name, value in new.items() if name not in old}

    def bare(name: str) -> str:
        return name.rsplit("::", 1)[-1]

    for name, value in sorted(gone.items()):
        moved = [n for n, v in added.items() if bare(n) == bare(name) and v == value]
        if len(moved) == 1:
            findings.append(Finding(WARN, f"`{name}` (\"{value}\") moved to `{moved[0]}`"))
            del added[moved[0]]
        else:
            findings.append(Finding(BREAK, f"`{name}` (\"{value}\") removed"))
    for name, value in sorted(old.items()):
        if name in new and new[name] != value:
            findings.append(
                Finding(BREAK, f"`{name}` changed from \"{value}\" to \"{new[name]}\"")
            )
    for name in sorted(added):
        findings.append(Finding(WARN, f"`{name}` = \"{added[name]}\" added"))
    return findings


# --------------------------------------------------------------------------
# Surface 5: the `dora` command
# --------------------------------------------------------------------------

CLI_SURFACE = "binaries/cli/cli-surface.txt"


def parse_cli_surface(text: str) -> dict[str, set[str]]:
    """`command -> {items}` from the checked-in snapshot.

    The snapshot is generated from clap by `dora-cli`'s `cli_surface` test, so
    comparing two snapshots needs no build on either side -- which is the only
    reason the `dora` command can be checked in a compile-free gate at all.
    """
    surface: dict[str, set[str]] = {}
    for line in text.splitlines():
        line = line.split("#")[0].strip()
        if not line:
            continue
        command, _, item = line.partition("|")
        surface.setdefault(command.strip(), set())
        if item.strip():
            surface[command.strip()].add(item.strip())
    return surface


def check_cli(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name="`dora` command surface")
    current = root / CLI_SURFACE
    old_text, used_ref = baseline.read_or_fallback(CLI_SURFACE)
    if not current.exists():
        # Deleting the snapshot must not be the way to silence this check.
        if old_text is not None:
            result.findings.append(
                Finding(BREAK, f"{CLI_SURFACE} was deleted, so the surface is unchecked")
            )
            return result
        result.skipped = f"{CLI_SURFACE} has not been generated"
        return result
    if old_text is None:
        result.skipped = (
            "no baseline snapshot (the first release carrying one becomes the "
            "baseline for every release after it)"
        )
        return result
    old = parse_cli_surface(old_text)
    new = parse_cli_surface(current.read_text())

    for command, items in old.items():
        if command not in new:
            result.findings.append(Finding(BREAK, f"`{command}` removed"))
            continue
        for item in sorted(items - new[command]):
            result.findings.append(Finding(BREAK, f"`{command}`: {item} removed"))
        for item in sorted(new[command] - items):
            result.findings.append(Finding(WARN, f"`{command}`: {item} added"))
    result.summary = f"{len(new)} commands"
    if used_ref != baseline.ref:
        result.summary += f", vs {used_ref[:12]} ({baseline.ref} predates the snapshot)"
    return result


# --------------------------------------------------------------------------
# Surface 6: the Python support floor
# --------------------------------------------------------------------------

# The two published wheels. `scripts/release/verify-release.py` keeps the same
# pair as PYPI_MANIFESTS -- a third wheel has to be added in both places.
PYPROJECTS = ["apis/python/node/pyproject.toml", "apis/python/cli/pyproject.toml"]


def python_floor(text: str) -> str | None:
    match = re.search(r"""requires-python\s*=\s*["']([^"']+)["']""", text)
    return match.group(1) if match else None


def abi3_floor(text: str) -> tuple[int, int] | None:
    """The lowest `abi3-pyXY` tag in `text`, as (major, minor).

    Parsed digit by digit rather than through `version_tuple`, which reads the
    `3` in "abi3" and returns the same answer for every tag.
    """
    tags = [
        (int(m.group(1)), int(m.group(2)))
        for m in re.finditer(r"abi3-py(\d)(\d+)", text)
    ]
    return min(tags) if tags else None


def version_tuple(spec: str) -> tuple[int, ...]:
    match = re.search(r"(\d+)(?:\.(\d+))?", spec)
    if not match:
        return ()
    return tuple(int(g) for g in match.groups() if g is not None)


def check_python_floor(root: Path, baseline: Baseline) -> SurfaceResult:
    result = SurfaceResult(name="Python support floor")
    checked = []
    for rel in PYPROJECTS:
        old_text = baseline.read(rel)
        current = root / rel
        if old_text is None or not current.exists():
            continue
        old_spec = python_floor(old_text)
        new_spec = python_floor(current.read_text())
        if old_spec is None or new_spec is None:
            continue
        checked.append(new_spec)
        if version_tuple(new_spec) > version_tuple(old_spec):
            result.findings.append(
                Finding(
                    BREAK,
                    f"{rel}: requires-python raised {old_spec} -> {new_spec}; "
                    "pip refuses to install on interpreters dora used to support",
                )
            )

    # The abi3 tag is set on the workspace `pyo3` dependency and repeated in
    # the crates that name pyo3 directly, so scan every manifest rather than
    # guessing which one holds it -- the two wheel crates inherit it and
    # mention it only in comments. Compared per manifest, not as one lowest
    # floor across all of them: a raise in the workspace dependency is what
    # actually moves the wheels, and a single unraised crate elsewhere would
    # otherwise hide it.
    old_abi3 = grep_tracked(root, baseline.ref, "abi3-py")
    new_abi3 = grep_tracked(root, None, "abi3-py")
    floors = []
    for rel, old_line in sorted(old_abi3.items()):
        old_floor = abi3_floor(old_line)
        new_floor = abi3_floor(new_abi3.get(rel, ""))
        if not old_floor:
            continue
        if not new_floor:
            if rel in new_abi3 or (root / rel).exists():
                result.findings.append(
                    Finding(
                        WARN,
                        f"{rel}: the abi3 feature is gone, so its wheel is no "
                        "longer built for a stable ABI",
                    )
                )
            continue
        floors.append(new_floor)
        if new_floor > old_floor:
            result.findings.append(
                Finding(
                    BREAK,
                    f"{rel}: abi3 floor raised py{old_floor[0]}{old_floor[1]} -> "
                    f"py{new_floor[0]}{new_floor[1]}; wheels stop loading on "
                    "interpreters dora used to support",
                )
            )
    if floors:
        checked.append("abi3-py%d%d" % min(floors))

    if not checked:
        result.skipped = "no Python manifests in the baseline"
        return result
    result.summary = ", ".join(sorted(set(checked)))
    return result


# --------------------------------------------------------------------------
# The version guard
# --------------------------------------------------------------------------


def workspace_version(text: str) -> str | None:
    match = re.search(r"^version\s*=\s*\"([^\"]+)\"", text, flags=re.M)
    return match.group(1) if match else None


def check_version_guard(root: Path, baseline: Baseline) -> SurfaceResult:
    """Stop at a major version bump, which is the one thing this cannot judge.

    Every check here asks "does this still honour what the last release
    promised". A 2.0 changes the question: the promises are being withdrawn on
    purpose, so a report of breaking changes is the expected answer rather than
    a problem, and a gate that just went green or red would be misleading
    either way. The bump therefore has to be stated (`ALLOW_MAJOR_BUMP=1`),
    which puts a human on the decision.

    Related but separate: `cargo-semver-checks` would *also* fall silent on a
    major bump, concluding breakage is permitted. `semver.sh` passes
    `--release-type minor` so it does not. This guard is not a workaround for
    that -- do not remove either one on the strength of the other.
    """
    result = SurfaceResult(name="Workspace version")
    old_text = baseline.read("Cargo.toml")
    if old_text is None:
        result.skipped = "no baseline Cargo.toml"
        return result
    old = workspace_version(old_text)
    new = workspace_version((root / "Cargo.toml").read_text())
    if not old or not new:
        result.skipped = "could not read a workspace version"
        return result
    old_major = version_tuple(old)[:1]
    new_major = version_tuple(new)[:1]
    if os.environ.get("ALLOW_MAJOR_BUMP"):
        result.summary = f"{old} -> {new} (major bump allowed)"
        return result
    if new_major > old_major and old_major >= (1,):
        result.findings.append(
            Finding(
                BREAK,
                f"major version bump {old} -> {new}: a 2.0 withdraws the "
                "promises every other check here is measuring against, so "
                "they can no longer answer anything useful. Set "
                "ALLOW_MAJOR_BUMP=1 (in the job or the shell) to say the bump "
                "is deliberate.",
            )
        )
    result.summary = f"{old} -> {new}"
    return result


# --------------------------------------------------------------------------
# Accepted findings
# --------------------------------------------------------------------------

# BREAK findings a maintainer has reviewed and accepted, keyed by the baseline
# they were reported against: (surface name, exact finding text, reason).
#
# Only for a finding that cannot affect anything that works today -- no
# dataflow that loads, no peer that connects, no user code that builds. A
# finding that might is a 2.0 question, not an entry here.
#
# Keyed by baseline so an entry expires on its own: once the change ships in a
# release, that release becomes the baseline and the finding is gone. A
# baseline given as a commit hash matches no key, so nothing is accepted.
# Entries that match nothing are printed, so a stale one stays visible.
_INPUT_MAPPING_STRING_ONLY = (
    "InputMapping's Deserialize is string-only since 1.0, so these object "
    "forms never loaded"
)
ACCEPTED_FINDINGS: dict[str, list[tuple[str, str, str]]] = {
    "v1.1.0": [
        # #3707: the schema describes InputMapping as the string it is.
        (SCHEMA_SURFACE, detail, _INPUT_MAPPING_STRING_ONLY)
        for detail in [
            "dora-schema.json #/$defs/InputMapping: oneOf no longer accepts `object{Timer}`",
            "dora-schema.json #/$defs/InputMapping: oneOf no longer accepts `object{Logs}`",
            "dora-schema.json #/$defs/InputMapping: oneOf no longer accepts `object{User}`",
            "dora-schema.json #/$defs/Duration: removed from the schema",
            "dora-schema.json #/$defs/LogSubscriptionFilter: removed from the schema",
            "dora-schema.json #/$defs/UserInputMapping: removed from the schema",
        ]
    ],
}


def accept_findings(
    results: list[SurfaceResult],
    ref: str,
    table: dict[str, list[tuple[str, str, str]]] = ACCEPTED_FINDINGS,
) -> list[tuple[str, str, str]]:
    """Downgrade the BREAKs `table` accepts for `ref` to ACCEPTED, in place.

    Matched on the surface name and the whole finding text, never a
    substring, so an entry cannot wave through a second finding that happens
    to mention the same path. Returns the entries that matched nothing.
    """
    entries = table.get(ref, [])
    reasons = {(surface, detail): reason for surface, detail, reason in entries}
    used = set()
    for result in results:
        for finding in result.findings:
            key = (result.name, finding.detail)
            if finding.level == BREAK and key in reasons:
                finding.level, finding.reason = ACCEPTED, reasons[key]
                used.add(key)
    return [e for e in entries if (e[0], e[1]) not in used]


# --------------------------------------------------------------------------
# Driver
# --------------------------------------------------------------------------

CHECKS = [
    check_version_guard,
    check_c_header,
    check_cxx_bridge,
    check_schema,
    check_wire_format,
    check_str_consts,
    check_cli,
    check_python_floor,
]


def run(
    root: Path, ref: str, fallback: str | None = None
) -> tuple[list[SurfaceResult], int, list[tuple[str, str, str]]]:
    baseline = Baseline(root, ref, fallback)
    results = []
    for check in CHECKS:
        try:
            results.append(check(root, baseline))
        except Exception as error:  # noqa: BLE001 - see below
            # A surface that cannot be parsed is unchecked, and an unchecked
            # frozen surface is a failure, not a traceback that also takes the
            # remaining checks down with it. Deleting the C header or renaming
            # the cxx bridge module both land here.
            results.append(
                SurfaceResult(
                    name=check.__name__.removeprefix("check_").replace("_", " "),
                    findings=[
                        Finding(
                            BREAK,
                            f"could not be checked ({type(error).__name__}: {error}); "
                            "treated as a failure because an unchecked surface "
                            "is an unguarded one",
                        )
                    ],
                )
            )
    unused = accept_findings(results, ref)
    return results, sum(len(r.breaks()) for r in results), unused


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--baseline",
        help="git ref to compare against (default: the latest release tag)",
    )
    parser.add_argument("--root", default=".", help="repository root")
    parser.add_argument(
        "--fallback-baseline",
        help="ref to compare surfaces the baseline predates against "
        "(CI passes the PR base commit)",
    )
    parser.add_argument(
        "--print-baseline",
        action="store_true",
        help="print the resolved baseline ref and exit (used by the shell driver)",
    )
    parser.add_argument(
        "--json", action="store_true", help="emit findings as JSON instead of text"
    )
    args = parser.parse_args()

    root = Path(args.root).resolve()
    ref = baseline_ref(root, args.baseline)
    if args.print_baseline:
        print(ref)
        return 0
    check = subprocess.run(
        ["git", "-C", str(root), "rev-parse", "--verify", f"{ref}^{{commit}}"],
        capture_output=True,
        text=True,
    )
    if check.returncode != 0:
        print(
            f"error: baseline ref `{ref}` not found. In CI this usually means "
            "tags were not fetched (actions/checkout needs fetch-depth: 0).",
            file=sys.stderr,
        )
        return 2

    results, break_count, unused = run(
        root, ref, args.fallback_baseline or os.environ.get("BREAKING_FALLBACK_BASELINE")
    )

    if args.json:
        print(
            json.dumps(
                {
                    "baseline": ref,
                    "surfaces": [
                        {
                            "name": r.name,
                            "skipped": r.skipped,
                            "findings": [
                                {"level": f.level, "detail": f.detail}
                                | ({"reason": f.reason} if f.reason else {})
                                for f in r.findings
                            ],
                        }
                        for r in results
                    ],
                    "unused_accepted": [
                        {"surface": s, "detail": d, "reason": why} for s, d, why in unused
                    ],
                },
                indent=2,
            )
        )
        return 1 if break_count else 0

    print(f"Breaking-change gate -- baseline {ref}\n")
    for result in results:
        if result.skipped:
            status = f"skipped ({result.skipped})"
        elif result.breaks():
            status = f"BREAKING ({len(result.breaks())})"
        else:
            status = "ok"
            if result.warns():
                status += f", {len(result.warns())} additions"
            if result.accepted():
                status += f", {len(result.accepted())} accepted"
        detail = f" [{result.summary}]" if result.summary and not result.skipped else ""
        print(f"  {result.name:.<46} {status}{detail}")
        for finding in result.breaks():
            print(f"      BREAK  {finding.detail}")
        for finding in result.accepted():
            print(f"      accept {finding.detail}")
            print(f"             ({finding.reason})")
        for finding in result.warns():
            print(f"      note   {finding.detail}")

    if unused:
        print()
        print(f"  Accepted findings for {ref} that matched nothing (not a failure):")
        for surface, detail, _ in unused:
            print(f"      unused {surface}: {detail}")

    print()
    if break_count:
        print(f"{break_count} breaking change(s) against {ref}.")
        print(
            "dora 1.x freezes these surfaces (docs/api-rust.md, "
            "'Stability scope at 1.0'). Either keep the old surface working "
            "alongside the new one, or take the change to a 2.0 discussion."
        )
        return 1
    print(f"No breaking changes against {ref}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
