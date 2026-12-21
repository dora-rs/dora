#!/usr/bin/env python3
"""Tests for the breaking-change differ.

A gate that only ever reports "clean" is indistinguishable from a gate that
does not work -- and this one is text-driven, so a refactor upstream (a header
reformat, a serde attribute, a schema key rename) could quietly turn any
extractor into a no-op. Every check below feeds a *known* break through the
real differ and asserts it is caught.

Run: python3 -m unittest discover -s scripts/qa/tests
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from breaking_changes import (  # noqa: E402
    ACCEPTED,
    ACCEPTED_FINDINGS,
    BREAK,
    NON_POSTCARD_MODULES,
    WARN,
    Finding,
    SurfaceResult,
    abi3_floor,
    accept_findings,
    compare_ordered,
    diff_schema,
    diff_str_consts,
    diff_wire_types,
    flatten_schema,
    lex_rust,
    parse_c_header,
    parse_cli_surface,
    parse_cxx_bridge,
    parse_str_consts,
    parse_wire_types,
    python_floor,
    read_wire_sources,
    split_json_variant_bodies,
    tag_sort_key,
    version_tuple,
)

C_HEADER = """
#include <stddef.h>

/* a comment mentioning free_dora_context(void *x); */
void *init_dora_context_from_env();
void free_dora_context(void *dora_context);
int dora_send_output(void *ctx, const char *id, size_t id_len);

enum DoraEventType
{
    DoraEventType_Stop,
    DoraEventType_Input,
};
enum DoraEventType read_dora_event_type(void *dora_event);
"""

CXX_BRIDGE = """
#[cxx::bridge]
mod ffi {
    struct DoraNode {
        events: Box<Events>,
    }

    pub enum DoraEventType {
        Stop,
        Input,
    }

    extern "Rust" {
        type Events;
        fn init_dora_node() -> Result<DoraNode>;
        fn next(self: &mut Events) -> Box<DoraEvent>;
        fn next(self: &mut CombinedEvents) -> CombinedEvent;
    }
}
"""

WIRE = {
    "daemon_to_node.rs": """
#[derive(Debug, Serialize, Deserialize)]
pub enum NodeEvent {
    Stop,
    Input { id: DataId, data: Vec<u8> },
}

#[derive(Debug, Serialize, Deserialize)]
pub struct Metadata {
    pub metadata_version: u16,
    pub timestamp: Timestamp,
}

#[derive(Debug, Serialize)]
pub struct DataId(String);
""",
}


def find(findings, needle, level=BREAK):
    return [f for f in findings if f.level == level and needle in f.detail]


class CHeaderTest(unittest.TestCase):
    def setUp(self):
        self.parsed = parse_c_header(C_HEADER)

    def test_extracts_every_declaration(self):
        self.assertEqual(
            sorted(self.parsed["functions"]),
            [
                "dora_send_output",
                "free_dora_context",
                "init_dora_context_from_env",
                "read_dora_event_type",
            ],
        )
        self.assertEqual(
            self.parsed["enums"]["DoraEventType"],
            ["DoraEventType_Stop", "DoraEventType_Input"],
        )

    def test_comments_are_not_declarations(self):
        # The comment above mentions a call that must not be parsed as one.
        self.assertEqual(len(self.parsed["functions"]), 4)

    def test_parameter_rename_is_not_a_signature_change(self):
        renamed = C_HEADER.replace("void *dora_context", "void *context")
        self.assertEqual(
            parse_c_header(renamed)["functions"]["free_dora_context"],
            self.parsed["functions"]["free_dora_context"],
        )

    def test_parameter_type_change_is_a_signature_change(self):
        retyped = C_HEADER.replace("size_t id_len", "int id_len")
        self.assertNotEqual(
            parse_c_header(retyped)["functions"]["dora_send_output"],
            self.parsed["functions"]["dora_send_output"],
        )


class CxxBridgeTest(unittest.TestCase):
    def setUp(self):
        self.parsed = parse_cxx_bridge(CXX_BRIDGE)

    def test_extracts_items(self):
        self.assertEqual(self.parsed["structs"]["DoraNode"], ["events: Box<Events>"])
        self.assertEqual(self.parsed["enums"]["DoraEventType"], ["Stop", "Input"])

    def test_same_named_fns_are_kept_apart_by_receiver(self):
        self.assertIn("Events::next", self.parsed["functions"])
        self.assertIn("CombinedEvents::next", self.parsed["functions"])


class WireFormatTest(unittest.TestCase):
    def setUp(self):
        self.parsed = parse_wire_types(WIRE)

    def test_extracts_braced_and_tuple_types(self):
        self.assertEqual(
            self.parsed["daemon_to_node::NodeEvent"]["members"],
            ["Stop", "Input { id: DataId, data: Vec<u8> }"],
        )
        self.assertEqual(
            self.parsed["daemon_to_node::DataId"]["members"], ["0: String"]
        )

    def test_serde_rename_is_part_of_the_member(self):
        renamed = {
            "m.rs": '#[derive(Serialize)]\npub struct S {\n'
            '    #[serde(rename = "ts")]\n    pub timestamp: u64,\n}\n'
        }
        self.assertEqual(
            parse_wire_types(renamed)["m::S"]["members"],
            ['timestamp: u64 [serde: rename = "ts"]'],
        )

    def test_default_attribute_is_not_part_of_the_member(self):
        # `#[serde(default)]` only widens decoding; treating it as a change
        # would fail the gate on a strictly compatible edit.
        widened = {
            "m.rs": "#[derive(Serialize)]\npub struct S {\n"
            "    #[serde(default)]\n    pub timestamp: u64,\n}\n"
        }
        self.assertEqual(
            parse_wire_types(widened)["m::S"]["members"], ["timestamp: u64"]
        )

    def test_cfg_test_fixtures_are_not_the_wire_protocol(self):
        # bulk_bytes.rs defines six serde types inside `#[cfg(test)]`. Counting
        # them would report deleting a test fixture as a protocol break.
        source = {
            "m.rs": "#[derive(Serialize)]\npub struct Real { pub a: u8 }\n"
            "#[cfg(test)]\nmod tests {\n"
            "    #[derive(Serialize)]\n    pub struct Fixture { pub b: u8 }\n}\n"
        }
        parsed = parse_wire_types(source)
        self.assertIn("m::Real", parsed)
        self.assertNotIn("m::Fixture", parsed)

    def test_container_attributes_are_part_of_the_type(self):
        # `untagged` decides whether a variant tag is written at all, and it
        # can sit either side of the derive.
        before = parse_wire_types(
            {"m.rs": "#[derive(Serialize)]\npub enum E { A(u8), B(u16) }\n"}
        )
        after = parse_wire_types(
            {
                "m.rs": "#[serde(untagged)]\n#[derive(Serialize)]\n"
                "pub enum E { A(u8), B(u16) }\n"
            }
        )
        self.assertEqual(before["m::E"]["container"], [])
        self.assertEqual(after["m::E"]["container"], ["untagged"])

    def test_non_serde_types_are_ignored(self):
        self.assertNotIn("m::S", parse_wire_types({"m.rs": "pub struct S { a: u8 }"}))

    def test_types_inside_functions_are_named_after_them(self):
        # coordinator_to_daemon.rs declares a `BuildOverlay` in each of two
        # functions. Under the bare name the second replaced the first, so a
        # field dropped from the first went unseen.
        source = {
            "m.rs": "fn first() {\n"
            "    #[derive(Deserialize)]\n    struct Overlay { a: u8 }\n}\n"
            "fn second() {\n"
            "    #[derive(Deserialize)]\n    struct Overlay { b: u8 }\n}\n"
        }
        parsed = parse_wire_types(source)
        self.assertEqual(parsed["m::first::Overlay"]["members"], ["a: u8"])
        self.assertEqual(parsed["m::second::Overlay"]["members"], ["b: u8"])

    def test_types_in_impls_are_named_after_the_impl(self):
        source = {
            "m.rs": "impl Deserialize for A {\n    fn deserialize() {\n"
            "        #[derive(Deserialize)]\n        struct Raw { a: u8 }\n    }\n}\n"
            "impl<'de> Deserialize<'de> for B {\n    fn deserialize() -> [u8; 4] {\n"
            "        #[derive(Deserialize)]\n        struct Raw { b: u8 }\n    }\n}\n"
        }
        parsed = parse_wire_types(source)
        self.assertEqual(parsed["m::A as Deserialize::deserialize::Raw"]["members"], ["a: u8"])
        self.assertEqual(parsed["m::B as Deserialize<'de>::deserialize::Raw"]["members"], ["b: u8"])

    def test_scope_names_survive_where_clauses_and_signatures(self):
        source = {
            "m.rs": "impl<T> Foo<T>\nwhere\n    T: for<'de> Deserialize<'de>,\n{\n"
            "    fn f() {\n        #[derive(Serialize)]\n        struct A { a: u8 }\n    }\n}\n"
            "fn g() -> Result<(\n    u16,\n    impl Stream<Item = u8>,\n)> {\n"
            "    #[derive(Serialize)]\n    struct B { b: u8 }\n}\n"
            "pub mod legacy {\n    #[derive(Serialize)]\n    pub struct A { c: u8 }\n}\n"
        }
        self.assertEqual(
            sorted(parse_wire_types(source)), ["m::Foo<T>::f::A", "m::g::B", "m::legacy::A"]
        )

    def test_cfg_pairs_and_generic_impls_are_kept_apart(self):
        source = {
            "m.rs": "#[cfg(unix)]\n#[derive(Serialize)]\npub struct E { a: u8 }\n"
            "#[cfg(not(unix))]\n#[derive(Serialize)]\npub struct E { b: u8 }\n"
            "impl<'de> Deserialize<'de> for W<u8> {\n    fn deserialize() {\n"
            "        #[derive(Deserialize)]\n        struct Raw { a: u8 }\n    }\n}\n"
            "impl<'de> Deserialize<'de> for W<u16> {\n    fn deserialize() {\n"
            "        #[derive(Deserialize)]\n        struct Raw { b: u16 }\n    }\n}\n"
        }
        self.assertEqual(
            sorted(parse_wire_types(source)),
            [
                "m::E #[cfg(not(unix))]",
                "m::E #[cfg(unix)]",
                "m::W<u16> as Deserialize<'de>::deserialize::Raw",
                "m::W<u8> as Deserialize<'de>::deserialize::Raw",
            ],
        )

    def test_the_order_of_a_cfg_pair_does_not_matter(self):
        unix = "#[cfg(unix)]\n#[derive(Serialize)]\npub struct E { a: u8 }\n"
        windows = "#[cfg(\n    windows\n)]\n#[derive(Serialize)]\npub struct E { b: u8 }\n"
        old = parse_wire_types({"m.rs": unix + windows})
        new = parse_wire_types({"m.rs": windows + unix})
        self.assertEqual(diff_wire_types(old, new), [])

    def test_two_types_with_one_name_fail_loudly(self):
        source = {
            "m.rs": "mod n { #[derive(Serialize)] struct S { a: u8 } }\n"
            "mod n { #[derive(Serialize)] struct S { b: u8 } }\n"
        }
        with self.assertRaises(ValueError):
            parse_wire_types(source)

    def test_types_in_cfg_split_functions_are_told_apart(self):
        def source(first, second):
            return {
                "m.rs": f"#[cfg({first})]\npub fn read() {{ #[derive(Deserialize)] struct Raw {{ a: u8 }} }}\n"
                f"#[cfg({second})]\npub fn read() {{ #[derive(Deserialize)] struct Raw {{ b: u8 }} }}\n"
            }

        types = parse_wire_types(source("unix", "windows"))
        self.assertEqual(types["m::read::Raw #[cfg(unix)]"]["members"], ["a: u8"])
        self.assertEqual(types["m::read::Raw #[cfg(windows)]"]["members"], ["b: u8"])
        # The keys do not depend on the order of the pair.
        swapped = parse_wire_types(source("windows", "unix"))
        self.assertEqual(sorted(types), sorted(swapped))

    def test_types_in_sibling_blocks_of_one_function_get_a_position(self):
        source = {
            "m.rs": "fn f(v: u8) {\n    if v == 1 { #[derive(Deserialize)] struct P { a: u8 } }\n"
            "    else { #[derive(Deserialize)] struct P { b: u8 } }\n}\n"
        }
        types = parse_wire_types(source)
        self.assertEqual(types["m::f::P"]["members"], ["a: u8"])
        self.assertEqual(types["m::f::P #2"]["members"], ["b: u8"])

    def test_a_type_moved_out_of_its_function_is_compared_with_itself(self):
        old = parse_wire_types(
            {"m.rs": "fn f() {\n    #[derive(Serialize)]\n    struct S { a: u8 }\n}\n"}
        )
        new = parse_wire_types({"m.rs": "#[derive(Serialize)]\nstruct S { a: u16 }\n"})
        findings = diff_wire_types(old, new)
        self.assertFalse(find(findings, "removed from the wire protocol"))
        self.assertTrue(find(findings, "a: u8"))

    def test_braces_in_literals_do_not_end_a_test_module(self):
        # A `"{"` inside a test module used to unbalance the brace count, and
        # the whole file then failed to parse.
        source = {
            "m.rs": "#[cfg(test)]\nmod tests {\n    const A: &str = \"{\";\n}\n"
            "#[derive(Serialize)]\npub struct Real { pub a: u8 }\n"
        }
        self.assertIn("m::Real", parse_wire_types(source))

    def test_double_slash_in_a_string_is_not_a_comment(self):
        # A `//` inside a string literal (a URL, say) used to cut the rest of
        # the line off as a comment.
        source = {
            "m.rs": "#[derive(Serialize)]\npub struct Real {\n"
            '    #[serde(rename = "a//b")]\n    pub a: u8,\n    pub b: u16,\n}\n'
        }
        members = parse_wire_types(source)["m::Real"]["members"]
        self.assertEqual(len(members), 2)
        self.assertTrue(members[0].startswith("a: u8"))
        self.assertEqual(members[1], "b: u16")


class RustLexerTest(unittest.TestCase):
    def test_literals_and_comments_are_masked(self):
        src = lex_rust(
            'let a = "x//y{"; // c {\n'
            "/* a /* nested */ { */ let c = '{'; let l: &'a str = r#\"q\"z{\"#;"
        )
        self.assertNotIn("{", src.masked)
        self.assertNotIn("//", src.masked)
        self.assertIn("&'a str", src.masked)  # a lifetime is not a char literal
        self.assertEqual([s[2] for s in src.strings], ["x//y{", 'q"z{'])
        self.assertEqual(len(src.masked), len(src.code))
        self.assertIn('"x//y{"', src.code)
        self.assertNotIn("nested", src.code)


class StrConstTest(unittest.TestCase):
    OLD = {"metadata.rs": 'pub const REQUEST_ID: &str = "request_id";\npub const SEQ: &str = "seq";\n'}

    def test_cfg_split_aliases_are_each_gated(self):
        consts = parse_str_consts({
            "m.rs": 'const U: &str = "u";\nconst W: &str = "w";\n'
            "#[cfg(unix)]\npub const A: &str = U;\n#[cfg(windows)]\npub const A: &str = W;\n"
            '#[cfg(unix)]\npub const B: &str = "b";\n#[cfg(windows)]\npub const B: &str = W;\n'
        })
        self.assertEqual(consts["m::A #[cfg(unix)]"], "u")
        self.assertEqual(consts["m::A #[cfg(windows)]"], "w")
        self.assertEqual(consts["m::B #[cfg(unix)]"], "b")
        self.assertEqual(consts["m::B #[cfg(windows)]"], "w")

    def test_an_unresolvable_alias_fails_loudly(self):
        for source in [
            "pub const A: &str = other_crate::B;\n",
            '#[cfg(unix)]\nconst S: &str = "/";\n#[cfg(windows)]\nconst S: &str = "\\\\";\n'
            "pub const SEP: &str = S;\n",
        ]:
            with self.assertRaises(ValueError):
                parse_str_consts({"m.rs": source})

    def test_values_are_compared_as_the_program_sees_them(self):
        def value(literal):
            return parse_str_consts({"a.rs": f"pub const A: &str = {literal};\n"})["a::A"]

        self.assertEqual(value('"\\x5fa"'), "_a")
        self.assertEqual(value('"\\u{5f}a"'), "_a")
        self.assertEqual(value('"a\\\\b"'), value('r"a\\b"'))
        self.assertEqual(value('"a\\\n    b"'), "ab")
        # rustc skips only ASCII whitespace after a line continuation.
        self.assertEqual(value('"a\\\n\u3000b"'), "a\u3000b")
        self.assertEqual(value('"tab\\t\\"q\\""'), 'tab\t"q"')

    def test_cfg_attr_is_not_part_of_a_split_key(self):
        old = parse_str_consts({
            "a.rs": '#[cfg(unix)]\npub const A: &str = "u";\n'
            '#[cfg(windows)]\npub const A: &str = "w";\n'
        })
        new = parse_str_consts({
            "a.rs": '#[cfg(unix)]\npub const A: &str = "u";\n'
            '#[cfg(windows)]\n#[cfg_attr(docsrs, doc(cfg(windows)))]\npub const A: &str = "w";\n'
        })
        self.assertEqual(old, new)

    def test_consts_in_cfg_split_modules_and_impls_are_told_apart(self):
        consts = parse_str_consts({
            "a.rs": '#[cfg(unix)]\npub mod imp { pub const SEP: &str = "/"; }\n'
            '#[cfg(windows)]\npub mod imp { pub const SEP: &str = "\\\\"; }\n'
            'pub struct Foo;\n'
            '#[cfg(unix)]\nimpl Foo { pub const K: &str = "u"; }\n'
            '#[cfg(not(unix))]\nimpl Foo { pub const K: &str = "w"; }\n'
        })
        self.assertEqual(consts["a::imp::SEP #[cfg(unix)]"], "/")
        self.assertEqual(consts["a::imp::SEP #[cfg(windows)]"], "\\")
        self.assertEqual(consts["a::Foo::K #[cfg(unix)]"], "u")
        self.assertEqual(consts["a::Foo::K #[cfg(not(unix))]"], "w")

    def test_value_change_and_removal_break(self):
        new = {"metadata.rs": 'pub const REQUEST_ID: &str = "req_id";\nconst SEQ: &str = "seq";\n'}
        findings = diff_str_consts(parse_str_consts(self.OLD), parse_str_consts(new))
        self.assertTrue(find(findings, 'changed from "request_id" to "req_id"'))
        self.assertTrue(find(findings, "`metadata::SEQ`"))

    def test_a_move_is_a_note(self):
        new = {
            "metadata.rs": 'pub const SEQ: &str = "seq";\n'
            'pub mod keys { pub const REQUEST_ID: &str = "request_id"; }\n'
        }
        findings = diff_str_consts(parse_str_consts(self.OLD), parse_str_consts(new))
        self.assertEqual([f.level for f in findings], [WARN])
        self.assertTrue(find(findings, "moved to `metadata::keys::REQUEST_ID`", WARN))

    def test_constants_of_two_impls_are_kept_apart(self):
        consts = parse_str_consts(
            {"m.rs": 'impl A { pub const KIND: &str = "a"; }\nimpl B { pub const KIND: &str = "b"; }\n'}
        )
        self.assertEqual(consts, {"m::A::KIND": "a", "m::B::KIND": "b"})

    def test_a_deprecated_alias_keeps_the_old_name(self):
        new = {
            "metadata.rs": 'pub const SERVICE_REQUEST_ID: &str = "request_id";\n'
            "#[deprecated]\npub const REQUEST_ID: &str = SERVICE_REQUEST_ID;\n"
            'pub const SEQ: &str = "seq";\n'
        }
        findings = diff_str_consts(parse_str_consts(self.OLD), parse_str_consts(new))
        self.assertEqual([f.level for f in findings], [WARN])

    def test_an_alias_takes_its_own_files_value(self):
        old = {
            "a.rs": 'pub const LOG_FIELD: &str = "dropped";\n',
            "b.rs": 'pub const FIELD: &str = "dropped";\n',
        }
        new = {
            "a.rs": 'const FIELD: &str = "dropped_lines";\n'
            "#[deprecated]\npub const LOG_FIELD: &str = FIELD;\n",
            "b.rs": old["b.rs"],
        }
        findings = diff_str_consts(parse_str_consts(old), parse_str_consts(new))
        self.assertTrue(find(findings, 'changed from "dropped" to "dropped_lines"'))

    def test_chained_and_qualified_aliases_resolve(self):
        consts = parse_str_consts(
            {
                "keys.rs": 'pub const NEW: &str = "v";\n',
                "m.rs": "pub const MID: &str = crate::keys::NEW;\npub const OLD: &str = MID;\n",
            }
        )
        self.assertEqual(consts, {"keys::NEW": "v", "m::MID": "v", "m::OLD": "v"})

    def test_cfg_paired_constants_are_kept_apart(self):
        consts = parse_str_consts(
            {"m.rs": '#[cfg(unix)]\npub const S: &str = "/tmp/s";\n'
             '#[cfg(windows)]\npub const S: &str = "s";\n'}
        )
        self.assertEqual(sorted(consts.values()), ["/tmp/s", "s"])

    def test_an_addition_is_a_note(self):
        new = {"metadata.rs": self.OLD["metadata.rs"] + 'pub const FIN: &str = "fin";\n'}
        findings = diff_str_consts(parse_str_consts(self.OLD), parse_str_consts(new))
        self.assertEqual([f.level for f in findings], [WARN])

class JsonVariantBodyTest(unittest.TestCase):
    """Struct-variant bodies in the JSON-framed control-plane modules.

    A variant's fields are part of its rendered member string, so appending one
    looks like "variant removed, variant added" -- a break -- while the same
    addition to a plain struct in the same module is a warning. These pin the
    reconciliation, and pin that it stops at the postcard boundary.
    """

    OLD = ["Hello { version: u16 }", "Stop"]
    NEW = ["Hello { version: u16, mode: Mode }", "Stop"]

    def test_appending_a_field_is_additive_not_a_break(self):
        findings, old, new = split_json_variant_bodies("`E`", self.OLD, self.NEW)
        self.assertEqual([f.level for f in findings], [WARN])
        self.assertIn("field `mode: Mode` added", findings[0].detail)
        # Bodies stripped, so the caller's variant diff sees no churn.
        self.assertEqual((old, new), (["Hello", "Stop"], ["Hello", "Stop"]))

    def test_removing_a_field_is_still_a_break(self):
        findings, _, _ = split_json_variant_bodies("`E`", self.NEW, self.OLD)
        self.assertEqual([f.level for f in findings], [BREAK])
        self.assertIn("field `mode: Mode` removed", findings[0].detail)

    def test_fields_split_on_top_level_commas_only(self):
        # Field types nest commas (`Vec<(NodeId, DataId)>`): a naive split
        # would report `DataId)>` removed when the tuple changes.
        findings, _, _ = split_json_variant_bodies(
            "`E`",
            ["Sub { topics: Vec<(NodeId, DataId)>, v: u16 }"],
            ["Sub { topics: Vec<(NodeId, Uuid)>, v: u16 }"],
        )
        self.assertEqual(
            [(f.level, f.detail) for f in findings],
            [
                (BREAK, "`E` variant `Sub`: field `topics: Vec<(NodeId, DataId)>` removed"),
                (WARN, "`E` variant `Sub`: field `topics: Vec<(NodeId, Uuid)>` added"),
            ],
        )

    def test_inserting_a_field_before_the_end_is_additive(self):
        # Position carries no meaning in JSON framing, unlike postcard, so an
        # insert in the middle is as safe as an append.
        findings, _, _ = split_json_variant_bodies(
            "`E`", self.OLD, ["Hello { mode: Mode, version: u16 }", "Stop"]
        )
        self.assertEqual([f.level for f in findings], [WARN])

    def test_unit_to_struct_form_is_a_break(self):
        # Both directions: the JSON shape changes from a string to a map, so
        # neither peer decodes the other's, and the bare names alone would
        # hide it from the caller.
        for old, new in [(["Stop"], ["Stop { force: bool }"]), (["Stop { force: bool }"], ["Stop"])]:
            findings, old_names, new_names = split_json_variant_bodies("`E`", old, new)
            self.assertEqual([f.level for f in findings], [BREAK], (old, new))
            self.assertIn("changed between unit and struct form", findings[0].detail)
            self.assertEqual((old_names, new_names), (["Stop"], ["Stop"]))

    def test_variant_removal_still_surfaces_to_the_caller(self):
        _, old, new = split_json_variant_bodies("`E`", self.OLD, ["Stop"])
        findings = compare_ordered(
            "variant", "`E`", old, new, added_level=WARN, reorder_note="x"
        )
        self.assertEqual(findings[0].level, BREAK)

    def test_node_config_is_named_on_the_wire(self):
        # NodeConfigV2 travels as YAML/JSON, so appending a field that may be
        # missing only warns, while the same addition in the postcard
        # `daemon_to_node` breaks.
        struct = "#[derive(Serialize)] pub struct NodeConfigV2 {{ a: u8{extra} }}"
        added = ", #[serde(default)] b: u8"
        for module, level in [("node_config.rs", WARN), ("daemon_to_node.rs", BREAK)]:
            findings = diff_wire_types(
                parse_wire_types({module: struct.format(extra="")}),
                parse_wire_types({module: struct.format(extra=added)}),
            )
            levels = {f.level for f in findings}
            self.assertIn(level, levels, (module, findings))
            self.assertEqual(BREAK in levels, level == BREAK, (module, findings))

    def test_node_config_field_must_be_optional_on_decode(self):
        # A newer node decodes an older daemon's config, so a node_config
        # field without a default breaks; serde(default), default = "path",
        # a container default, or an Option do not.
        struct = "#[derive(Deserialize)]{container} pub struct NodeConfigV2 {{ a: u8{extra} }}"
        for container, extra, breaks in [
            ("", ", b: u8", True),
            ("", ", #[serde(default)] b: u8", False),
            ("", ', #[serde(default = "two")] b: u8', False),
            ("", ", #[serde(rename = \"c\")] b: u8", True),
            ("", ", b: Option<u8>", False),
            (" #[serde(default)]", ", b: u8", False),
        ]:
            findings = diff_wire_types(
                parse_wire_types({"node_config.rs": struct.format(container=container, extra="")}),
                parse_wire_types({"node_config.rs": struct.format(container=container, extra=extra)}),
            )
            self.assertEqual(
                any(f.level == BREAK for f in findings), breaks, (container, extra, findings)
            )

    def test_new_v2_type_is_checked_against_its_predecessor(self):
        # Before a release carries NodeConfigV2, the baseline only has the
        # legacy NodeConfig, which older daemons still send.
        old = parse_wire_types(
            {"daemon_to_node.rs": "#[derive(Serialize)] pub struct NodeConfig { a: u8 }"}
        )
        v2 = "#[derive(Serialize)] #[non_exhaustive] pub struct NodeConfigV2 {{ {fields} }}"
        for fields, breaks in [
            ("a: u8", False),
            ("a: u8, #[serde(default)] b: u8", False),
            ("a: u8, b: Option<u8>", False),
            ("a: u8, b: u8", True),
            ("#[serde(default)] b: u8", True),
            ("a: String", True),
            ('#[serde(rename = "c")] a: u8', True),
        ]:
            new = parse_wire_types(
                {
                    "daemon_to_node.rs": "#[derive(Serialize)] pub struct NodeConfig { a: u8 }",
                    "node_config.rs": v2.format(fields=fields),
                }
            )
            findings = diff_wire_types(old, new)
            self.assertEqual(any(f.level == BREAK for f in findings), breaks, (fields, findings))

    def test_new_v2_container_matches_its_predecessor(self):
        # RuntimeConfigV2 holds a NodeConfigV2 where RuntimeConfig holds a
        # NodeConfig: same shape, so no finding.
        legacy = (
            "#[derive(Serialize)] pub struct NodeConfig { a: u8 }"
            " #[derive(Serialize)] pub struct RuntimeConfig { node: NodeConfig }"
        )
        v2 = (
            "#[derive(Serialize)] pub struct NodeConfigV2 { a: u8 }"
            " #[derive(Serialize)] pub struct RuntimeConfigV2 { node: NodeConfigV2 }"
        )
        findings = diff_wire_types(
            parse_wire_types({"daemon_to_node.rs": legacy}),
            parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": v2}),
        )
        self.assertEqual(findings, [])

    def test_new_v2_reply_is_checked_against_its_predecessor(self):
        legacy = (
            "#[derive(Serialize)] pub enum DynamicNodeConfigReply"
            " { NodeConfig { result: Result<NodeConfig, String> } }"
        )
        v2 = (
            "#[derive(Serialize)] #[non_exhaustive] pub enum DynamicNodeConfigReplyV2"
            " {{ #[non_exhaustive] NodeConfig {{ {attr} result: Result<NodeConfigV2, String> }} }}"
        )
        for attr, breaks in [("", False), ('#[serde(rename = "res")]', True)]:
            findings = diff_wire_types(
                parse_wire_types({"dynamic_node.rs": legacy}),
                parse_wire_types({"dynamic_node.rs": legacy + " " + v2.format(attr=attr)}),
            )
            self.assertEqual(any(f.level == BREAK for f in findings), breaks, (attr, findings))

    def test_v2_reply_variant_field_must_be_optional_on_decode(self):
        legacy = (
            "#[derive(Serialize)] pub enum DynamicNodeConfigReply"
            " { NodeConfig { result: Result<NodeConfig, String> } }"
        )
        v2 = (
            "#[derive(Serialize)] #[non_exhaustive] pub enum DynamicNodeConfigReplyV2"
            " {{ #[non_exhaustive] NodeConfig {{ result: Result<NodeConfigV2, String>{extra} }} }}"
        )
        for extra, breaks in [
            (", #[serde(default, skip_serializing_if = \"Option::is_none\")] zenoh: Option<u8>", False),
            (", zenoh: Option<u8>", False),
            (", #[serde(default)] extra: u8", False),
            (", extra: u8", True),
        ]:
            findings = diff_wire_types(
                parse_wire_types({"dynamic_node.rs": legacy}),
                parse_wire_types({"dynamic_node.rs": legacy + " " + v2.format(extra=extra)}),
            )
            self.assertEqual(any(f.level == BREAK for f in findings), breaks, (extra, findings))

    def test_node_config_decode_rules(self):
        # Edits to a node_config struct that a separately built peer cannot
        # decode, and compatible ones.
        base = "#[derive(Deserialize)]{container} pub struct NodeConfigV2 {{ {fields} }}"
        old_fields = "a: u8, #[serde(default)] b: u8"
        for container, fields, breaks in [
            ("", old_fields, False),
            (" #[serde(deny_unknown_fields)]", old_fields, True),
            ("", '#[serde(skip_serializing_if = "is_zero")] a: u8, #[serde(default)] b: u8', True),
            ("", "#[serde(skip_serializing)] a: u8, #[serde(default)] b: u8", True),
            ("", '#[serde(deserialize_with = "de")] a: u8, #[serde(default)] b: u8', True),
            # `default` removed from an existing field
            ("", "a: u8, b: u8", True),
            ("", old_fields + ", c: Option<u8>", False),
            ("", old_fields + ', #[serde(deserialize_with = "de")] c: Option<u8>', True),
            ("", old_fields + ', #[serde(default, with = "w")] c: Option<u8>', False),
            # leaving out a field the older reader has a default for is fine
            ("", 'a: u8, #[serde(default, skip_serializing_if = "is_zero")] b: u8', False),
            ("", 'a: u8, #[serde(rename(serialize = "c"), default)] b: u8', True),
            (' #[serde(rename_all = "camelCase")]', old_fields, True),
        ]:
            findings = diff_wire_types(
                parse_wire_types({"node_config.rs": base.format(container="", fields=old_fields)}),
                parse_wire_types(
                    {"node_config.rs": base.format(container=container, fields=fields)}
                ),
            )
            self.assertEqual(
                any(f.level == BREAK for f in findings), breaks, (container, fields, findings)
            )

    def test_v2_reply_decode_rules(self):
        reply = (
            "#[derive(Serialize)] #[non_exhaustive] pub enum DynamicNodeConfigReplyV2"
            " {{ #[non_exhaustive] NodeConfig {{ result: u8, #[serde(default)] z: u8{extra} }}{more} }}"
        )
        for extra, more, breaks in [
            (', #[serde(default, with = "w")] d: u8', "", False),
            (', #[serde(rename = "e")] d: Option<u8>', "", False),
            ("", ", Other { x: u8 }", True),
            ("", ", Unit", True),
        ]:
            findings = diff_wire_types(
                parse_wire_types({"dynamic_node.rs": reply.format(extra="", more="")}),
                parse_wire_types({"dynamic_node.rs": reply.format(extra=extra, more=more)}),
            )
            self.assertEqual(
                any(f.level == BREAK for f in findings), breaks, (extra, more, findings)
            )
        # `default` removed from an existing variant field
        findings = diff_wire_types(
            parse_wire_types({"dynamic_node.rs": reply.format(extra="", more="")}),
            parse_wire_types(
                {"dynamic_node.rs": reply.format(extra="", more="").replace("#[serde(default)] z", "z")}
            ),
        )
        self.assertTrue(any(f.level == BREAK for f in findings), findings)

    def test_skip_serializing_if_on_an_optional_field_is_compatible(self):
        # A common touch-up in the descriptor: no finding at all.
        old = "#[derive(Serialize)] pub struct D { #[serde(default)] a: Option<u8> }"
        new = (
            "#[derive(Serialize)] pub struct D { #[serde(default)]"
            ' #[serde(skip_serializing_if = "Option::is_none")] a: Option<u8> }'
        )
        findings = diff_wire_types(
            parse_wire_types({"descriptor.rs": old}), parse_wire_types({"descriptor.rs": new})
        )
        self.assertEqual(findings, [])

    def test_skip_serializing_if_breaks_postcard(self):
        # A skipped field shifts every later byte of a positional message.
        old = "#[derive(Serialize)] pub struct R { a: u16, b: u8 }"
        new = '#[derive(Serialize)] pub struct R { #[serde(skip_serializing_if = "z")] a: u16, b: u8 }'
        findings = diff_wire_types(
            parse_wire_types({"node_to_daemon.rs": old}),
            parse_wire_types({"node_to_daemon.rs": new}),
        )
        self.assertTrue(any(f.level == BREAK for f in findings), findings)

    def test_serde_key_with_nested_arguments(self):
        # `rename(serialize = ..)` and `rename_all_fields` move bytes.
        enum = "#[derive(Serialize)]{attr} pub enum E {{ V {{ a: u8 }} }}"
        for attr in [' #[serde(rename_all_fields = "camelCase")]', ' #[serde(rename(serialize = "F"))]']:
            findings = diff_wire_types(
                parse_wire_types({"dynamic_node.rs": enum.format(attr="")}),
                parse_wire_types({"dynamic_node.rs": enum.format(attr=attr)}),
            )
            self.assertTrue(any(f.level == BREAK for f in findings), (attr, findings))

    def test_v2_is_also_checked_against_its_frozen_predecessor(self):
        # 1.3 made `a` optional (fine against 1.2); 1.4 lets writers leave it
        # out, which is fine against 1.3 but not for the 1.0-1.2 readers that
        # the frozen NodeConfig still describes.
        legacy = "#[derive(Serialize)] pub struct NodeConfig { a: u8 }"
        v13 = "#[derive(Serialize)] #[non_exhaustive] pub struct NodeConfigV2 { #[serde(default)] a: u8 }"
        v14 = (
            "#[derive(Serialize)] #[non_exhaustive] pub struct NodeConfigV2"
            ' { #[serde(default, skip_serializing_if = "z")] a: u8 }'
        )
        findings = diff_wire_types(
            parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": v13}),
            parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": v14}),
        )
        self.assertTrue(any(f.level == BREAK for f in findings), findings)
        # Loosening the frozen predecessor doesn't hide it.
        loosened = legacy.replace("{ a", "{ #[serde(default)] a")
        findings = diff_wire_types(
            parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": v13}),
            parse_wire_types({"daemon_to_node.rs": loosened, "node_config.rs": v14}),
        )
        self.assertGreaterEqual(sum(f.level == BREAK for f in findings), 2, findings)
        # A required field added to V2 is reported once, not once per reference.
        findings = diff_wire_types(
            parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": v13}),
            parse_wire_types(
                {"daemon_to_node.rs": legacy, "node_config.rs": v13.replace("u8 }", "u8, b: u8 }")}
            ),
        )
        self.assertEqual(sum(f.level == BREAK for f in findings), 1, findings)
        # Unchanged trees stay clean, and a new defaulted field is only a note.
        for new in [v13, v13.replace("u8 }", "u8, #[serde(default)] b: u8 }")]:
            findings = diff_wire_types(
                parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": v13}),
                parse_wire_types({"daemon_to_node.rs": legacy, "node_config.rs": new}),
            )
            self.assertFalse(any(f.level == BREAK for f in findings), findings)

    def test_v2_reply_is_also_checked_against_its_frozen_predecessor(self):
        legacy = "#[derive(Serialize)] pub enum DynamicNodeConfigReply { NodeConfig { r: u8 } }"
        v2 = (
            "#[derive(Serialize)] #[non_exhaustive] pub enum DynamicNodeConfigReplyV2"
            " {{ #[non_exhaustive] NodeConfig {{ {attr} r: u8 }} }}"
        )
        findings = diff_wire_types(
            parse_wire_types({"dynamic_node.rs": legacy + " " + v2.format(attr="#[serde(default)]")}),
            parse_wire_types(
                {
                    "dynamic_node.rs": legacy
                    + " "
                    + v2.format(attr='#[serde(default, skip_serializing_if = "z")]')
                }
            ),
        )
        self.assertTrue(any(f.level == BREAK for f in findings), findings)

    def test_dispatch_is_keyed_on_the_module(self):
        # Through the real differ: the same struct-variant field addition is
        # a WARN in a JSON-framed module and a BREAK in a postcard one.
        enum = "#[derive(Serialize)] pub enum E {{ V {{ a: u8{extra} }} }}"
        old, new = enum.format(extra=""), enum.format(extra=", b: u8")
        self.assertIn("cli_to_coordinator", NON_POSTCARD_MODULES)
        self.assertNotIn("daemon_to_node", NON_POSTCARD_MODULES)
        for module, level in [("cli_to_coordinator", WARN), ("daemon_to_node", BREAK)]:
            findings = diff_wire_types(
                parse_wire_types({f"{module}.rs": old}),
                parse_wire_types({f"{module}.rs": new}),
            )
            levels = {f.level for f in findings}
            self.assertIn(level, levels, (module, findings))
            self.assertEqual(BREAK in levels, level == BREAK, (module, findings))


class SchemaTest(unittest.TestCase):
    BASE = {
        "$defs": {
            "Node": {
                "type": "object",
                "properties": {"id": {"type": "string"}, "env": {"type": "object"}},
                "required": ["id"],
            },
            "Level": {"enum": ["debug", "info"]},
        }
    }

    def diff(self, new):
        return diff_schema(flatten_schema(self.BASE), flatten_schema(new))

    def test_clean(self):
        self.assertEqual(self.diff(self.BASE), [])

    def test_a_removed_property_is_reported_once(self):
        new = {"$defs": {"Node": {"type": "object", "properties": {"id": {}}}}}
        base = {
            "$defs": {"Node": {"type": "object", "properties": {"id": {}, "env": {}}}}
        }
        findings = diff_schema(flatten_schema(base), flatten_schema(new))
        self.assertEqual(len(findings), 1, [f.detail for f in findings])

    def test_removed_property(self):
        new = {"$defs": {**self.BASE["$defs"]}}
        new["$defs"]["Node"] = {
            "type": "object",
            "properties": {"id": {"type": "string"}},
            "required": ["id"],
        }
        self.assertTrue(find(self.diff(new), "property `env` removed"))

    def test_newly_required_property(self):
        new = {"$defs": {**self.BASE["$defs"]}}
        new["$defs"]["Node"] = {**self.BASE["$defs"]["Node"], "required": ["id", "env"]}
        self.assertTrue(find(self.diff(new), "`env` is now required"))

    def test_removed_enum_value(self):
        new = {"$defs": {**self.BASE["$defs"], "Level": {"enum": ["info"]}}}
        self.assertTrue(find(self.diff(new), "enum value"))

    def test_added_property_is_not_a_break(self):
        new = {"$defs": {**self.BASE["$defs"]}}
        new["$defs"]["Node"] = {
            "type": "object",
            "properties": {
                "id": {"type": "string"},
                "env": {"type": "object"},
                "cpu": {"type": "string"},
            },
            "required": ["id"],
        }
        self.assertEqual(self.diff(new), [])

    def test_closing_additional_properties(self):
        new = {"$defs": {**self.BASE["$defs"]}}
        new["$defs"]["Node"] = {
            **self.BASE["$defs"]["Node"],
            "additionalProperties": False,
        }
        self.assertTrue(find(self.diff(new), "additional properties are now rejected"))


class OrderedComparisonTest(unittest.TestCase):
    """Positional encodings: what counts as a break is about *position*."""

    def compare(self, old, new, added_level=BREAK):
        return compare_ordered(
            "field", "T", old, new, added_level=added_level, reorder_note="n"
        )

    def test_append_is_allowed_when_additions_are_allowed(self):
        # An enum variant appended at the end only breaks new -> old, which is
        # how the protocol is meant to grow; a struct field passes BREAK here.
        findings = self.compare(["a", "b"], ["a", "b", "c"], WARN)
        self.assertEqual([f.level for f in findings], [WARN])

    def test_insert_in_the_middle_shifts_later_members(self):
        levels = self.compare(["a", "b"], ["a", "c", "b"], WARN)
        self.assertTrue(find(levels, "inserted before the end"))

    def test_reorder_is_a_break(self):
        self.assertTrue(find(self.compare(["a", "b"], ["b", "a"]), "order changed"))

    def test_removal_is_a_break(self):
        self.assertTrue(find(self.compare(["a", "b"], ["a"]), "`b` removed"))

    def test_identical_is_clean(self):
        self.assertEqual(self.compare(["a", "b"], ["a", "b"]), [])


class BaselineTagTest(unittest.TestCase):
    def test_a_prerelease_sorts_below_its_release(self):
        # git's own version sort gets this backwards without configuration,
        # which would pick an rc as the baseline for the release after it.
        tags = ["v1.0.0", "v1.0.0-rc.5", "v0.5.0", "v1.0.1"]
        self.assertEqual(max(tags, key=tag_sort_key), "v1.0.1")
        self.assertLess(tag_sort_key("v1.0.0-rc.5"), tag_sort_key("v1.0.0"))

    def test_non_version_tags_are_rejected(self):
        self.assertFalse(tag_sort_key("v0.x-final"))


class SchemaUnionTest(unittest.TestCase):
    """`oneOf` / `anyOf` alternatives are identified by content, not index."""

    BASE = {
        "$defs": {
            "Source": {
                "oneOf": [
                    {"$ref": "#/$defs/Git"},
                    {"$ref": "#/$defs/Path"},
                    {"$ref": "#/$defs/Url"},
                ]
            }
        }
    }

    def diff(self, new):
        return diff_schema(flatten_schema(self.BASE), flatten_schema(new))

    def test_inserting_an_alternative_is_not_a_break(self):
        # Index-keyed, this shifts Path and Url and reports them as changed.
        new = {"$defs": {"Source": {"oneOf": [{"$ref": "#/$defs/Hub"}] +
                                    self.BASE["$defs"]["Source"]["oneOf"]}}}
        self.assertEqual(self.diff(new), [])

    def test_removing_an_alternative_is_a_break(self):
        new = {
            "$defs": {"Source": {"oneOf": self.BASE["$defs"]["Source"]["oneOf"][:2]}}
        }
        self.assertTrue(find(self.diff(new), "no longer accepts `Url`"))


class AcceptedFindingsTest(unittest.TestCase):
    GONE = "dora-schema.json #/$defs/Old: removed from the schema"
    TABLE = {"v1.1.0": [("schema", GONE, "never loaded")]}

    def results(self, *details):
        return [SurfaceResult("schema", [Finding(BREAK, d) for d in details])]

    def test_listed_finding_is_accepted_and_does_not_fail(self):
        results = self.results(self.GONE)
        unused = accept_findings(results, "v1.1.0", self.TABLE)
        self.assertEqual(unused, [])
        self.assertEqual(results[0].breaks(), [])
        [accepted] = results[0].accepted()
        self.assertEqual((accepted.level, accepted.reason), (ACCEPTED, "never loaded"))

    def test_other_breaks_still_fail(self):
        # Including one that merely contains the accepted text.
        results = self.results(self.GONE + " and more", "#/$defs/Node: property `path` removed")
        accept_findings(results, "v1.1.0", self.TABLE)
        self.assertEqual(len(results[0].breaks()), 2)

    def test_same_text_on_another_surface_still_fails(self):
        results = [SurfaceResult("C node API", [Finding(BREAK, self.GONE)])]
        accept_findings(results, "v1.1.0", self.TABLE)
        self.assertEqual(len(results[0].breaks()), 1)

    def test_entries_for_another_baseline_are_ignored(self):
        for ref in ("v1.2.0", "668e59f2bbae38378f7e3d06226881ff37caabf6"):
            results = self.results(self.GONE)
            self.assertEqual(accept_findings(results, ref, self.TABLE), [])
            self.assertEqual(len(results[0].breaks()), 1)

    def test_unused_entry_is_reported(self):
        results = self.results()
        self.assertEqual(
            accept_findings(results, "v1.1.0", self.TABLE), self.TABLE["v1.1.0"]
        )

    def test_every_entry_gives_a_reason(self):
        for ref, entries in ACCEPTED_FINDINGS.items():
            for surface, detail, reason in entries:
                self.assertTrue(reason.strip(), f"{ref} {surface}: {detail}")


class Abi3Test(unittest.TestCase):
    def test_parses_the_interpreter_version_not_the_3_in_abi3(self):
        self.assertEqual(abi3_floor('features = ["abi3-py311"]'), (3, 11))
        self.assertEqual(abi3_floor('features = ["abi3-py38"]'), (3, 8))
        self.assertLess(abi3_floor("abi3-py38"), abi3_floor("abi3-py311"))
        self.assertIsNone(abi3_floor("no tag here"))

    def test_lowest_tag_in_a_manifest_wins(self):
        self.assertEqual(abi3_floor("abi3-py312 abi3-py311"), (3, 11))


class CliSurfaceTest(unittest.TestCase):
    SNAPSHOT = """
# comment
dora build | --uv
dora build | <dataflow>
dora start
"""

    def test_parse(self):
        parsed = parse_cli_surface(self.SNAPSHOT)
        self.assertEqual(parsed["dora build"], {"--uv", "<dataflow>"})
        self.assertEqual(parsed["dora start"], set())


class PythonFloorTest(unittest.TestCase):
    def test_floor_ordering(self):
        self.assertGreater(version_tuple(">=3.12"), version_tuple(">=3.11"))
        self.assertEqual(version_tuple(">=3.11"), version_tuple(">= 3.11"))
        self.assertEqual(python_floor('requires-python = ">=3.11"'), ">=3.11")


ROOT = Path(__file__).resolve().parents[3]


class RealRepoCoverageTest(unittest.TestCase):
    """Floors on what each extractor finds in the real tree.

    Every test above runs on inline fixtures, which cannot see the failure that
    matters most: an extractor that quietly stops matching. A narrowed regex or
    a colliding key shrinks the checked set on *both* sides at once, so every
    surface keeps reporting "ok" while guarding nothing. The floors are set far
    below today's counts -- they exist to catch collapse, not to be updated
    whenever the API grows. `cli_surface.rs` makes the same bargain for the
    snapshot it generates.
    """

    def test_c_header(self):
        parsed = parse_c_header((ROOT / "apis/c/node/node_api.h").read_text())
        self.assertGreaterEqual(len(parsed["functions"]), 8)
        self.assertGreaterEqual(len(parsed["enums"]), 1)

    def test_cxx_bridge(self):
        parsed = parse_cxx_bridge((ROOT / "apis/c++/node/src/lib.rs").read_text())
        self.assertGreaterEqual(len(parsed["structs"]), 8)
        self.assertGreaterEqual(len(parsed["enums"]), 3)
        self.assertGreaterEqual(len(parsed["functions"]), 40)

    def test_wire_types(self):
        parsed = parse_wire_types(read_wire_sources(ROOT))
        self.assertGreaterEqual(len(parsed), 80)
        # Every type must have been read past its opening brace.
        empty = [name for name, t in parsed.items() if not t["members"]]
        self.assertLessEqual(len(empty), 5, f"suspiciously many empty types: {empty}")

    def test_dataflow_schema(self):
        import json

        flat = flatten_schema(json.loads((ROOT / "dora-schema.json").read_text()))
        self.assertGreaterEqual(len(flat), 100)
        self.assertIn("#/$defs/Node", flat)

    def test_str_consts(self):
        consts = parse_str_consts(read_wire_sources(ROOT))
        self.assertGreaterEqual(len(consts), 20)
        self.assertEqual(consts.get("metadata::REQUEST_ID"), "request_id")

    def test_cli_snapshot(self):
        parsed = parse_cli_surface((ROOT / "binaries/cli/cli-surface.txt").read_text())
        self.assertGreaterEqual(len(parsed), 50)
        self.assertIn("dora build", parsed)


if __name__ == "__main__":
    unittest.main()
