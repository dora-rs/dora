use std::convert::TryFrom;

use nom::{
    IResult, Parser,
    branch::alt,
    bytes::complete::{is_not, tag, tag_no_case, take_while1},
    character::complete::{char, digit1, hex_digit1, none_of, oct_digit1, one_of, space0},
    combinator::{eof, map, map_res, opt, recognize, rest, success, value, verify},
    multi::{many0, separated_list1},
    number::complete::recognize_float,
    sequence::{delimited, pair},
};

use crate::types::primitives::{BasicType, GenericString};

pub fn usize_literal(s: &str) -> IResult<&str, usize> {
    map_res(dec_literal, usize::try_from).parse(s)
}

fn validate_integer_literal<T>(s: &str) -> IResult<&str, String>
where
    T: TryFrom<i128> + ToString,
{
    map_res(integer_literal, |v| T::try_from(v).map(|v| v.to_string())).parse(s)
}

fn validate_floating_point_literal(s: &str) -> IResult<&str, String> {
    map(recognize_float, |v: &str| v.to_string()).parse(s)
}

fn validate_boolean_literal(s: &str) -> IResult<&str, String> {
    map(bool_literal, |v| v.to_string()).parse(s)
}

pub fn get_basic_type_literal_parser(basic_type: BasicType) -> fn(&str) -> IResult<&str, String> {
    match basic_type {
        BasicType::U8 | BasicType::Char | BasicType::Byte => validate_integer_literal::<u8>,
        BasicType::U16 => validate_integer_literal::<u16>,
        BasicType::U32 => validate_integer_literal::<u32>,
        BasicType::U64 => validate_integer_literal::<u64>,
        BasicType::I8 => validate_integer_literal::<i8>,
        BasicType::I16 => validate_integer_literal::<i16>,
        BasicType::I32 => validate_integer_literal::<i32>,
        BasicType::I64 => validate_integer_literal::<i64>,
        BasicType::F32 | BasicType::F64 => validate_floating_point_literal,
        BasicType::Bool => validate_boolean_literal,
    }
}

pub fn basic_type_sequence(basic_type: BasicType, s: &str) -> IResult<&str, Vec<String>> {
    delimited(
        pair(char('['), space0),
        // `[]` is a valid (empty) default for `T[]` / `T[<=N]`; the caller
        // rejects it for fixed-size `T[N]` through its length check.
        alt((
            separated_list1(
                char(','),
                delimited(space0, get_basic_type_literal_parser(basic_type), space0),
            ),
            success(Vec::new()),
        )),
        pair(space0, char(']')),
    )
    .parse(s)
}

#[inline]
fn flag_if_exist(s: &str) -> IResult<&str, char> {
    map(opt(one_of("+-")), |flag| flag.unwrap_or('+')).parse(s)
}

fn dec_literal(s: &str) -> IResult<&str, i128> {
    map_res(
        (flag_if_exist, separated_list1(char('_'), digit1)),
        |(flag, digits)| format!("{}{}", flag, digits.join("")).parse::<i128>(),
    )
    .parse(s)
}

fn integer_literal(s: &str) -> IResult<&str, i128> {
    alt((
        map_res(
            (
                flag_if_exist,
                tag_no_case("0b"),
                opt(char('_')),
                separated_list1(char('_'), take_while1(|c| c == '0' || c == '1')),
            ),
            |(flag, _, _, digits)| i128::from_str_radix(&format!("{}{}", flag, digits.join("")), 2),
        ),
        map_res(
            (
                flag_if_exist,
                tag_no_case("0o"),
                separated_list1(char('_'), oct_digit1),
            ),
            |(flag, _, digits)| i128::from_str_radix(&format!("{}{}", flag, digits.join("")), 8),
        ),
        map_res(
            (
                flag_if_exist,
                tag_no_case("0x"),
                separated_list1(char('_'), hex_digit1),
            ),
            |(flag, _, digits)| i128::from_str_radix(&format!("{}{}", flag, digits.join("")), 16),
        ),
        dec_literal,
    ))
    .parse(s)
}

fn bool_literal(s: &str) -> IResult<&str, bool> {
    alt((
        value(true, alt((tag("true"), tag("1"), tag("True")))),
        value(false, alt((tag("false"), tag("0"), tag("False")))),
    ))
    .parse(s)
}

#[allow(clippy::type_complexity)]
pub fn get_string_literal_parser(
    string_type: GenericString,
) -> Box<dyn FnMut(&str) -> IResult<&str, String>> {
    match string_type {
        GenericString::String | GenericString::WString => Box::new(string_literal),
        // ROS 2 spec: string<=N bound is in UTF-8 bytes; wstring<=N bound is in UTF-16 code units.
        // Keep these separate so the parser metric matches the codegen validator in value_tokens().
        GenericString::BoundedString(max_size) => {
            Box::new(move |s| verify(string_literal, move |s: &str| s.len() <= max_size).parse(s))
        }
        GenericString::BoundedWString(max_size) => Box::new(move |s| {
            verify(string_literal, move |s: &str| {
                s.encode_utf16().count() <= max_size
            })
            .parse(s)
        }),
    }
}

/// A string constant or default, read the way rosidl's
/// `parse_primitive_value_string` reads it: if the value starts and ends with
/// the same quote, the quotes are removed, an unescaped inner quote of that
/// kind is an error, and `\<quote>` becomes `<quote>`. Any other value is
/// kept as written.
fn string_literal(s: &str) -> IResult<&str, String> {
    let v = s.trim();
    for quote in ['"', '\''] {
        if v.starts_with(quote) && v.ends_with(quote) {
            let inner = v.get(1..v.len() - 1).unwrap_or("");
            let mut prev = None;
            for c in inner.chars() {
                if c == quote && prev != Some('\\') {
                    return Err(nom::Err::Error(nom::error::Error::new(
                        s,
                        nom::error::ErrorKind::Verify,
                    )));
                }
                prev = Some(c);
            }
            return Ok(("", inner.replace(&format!("\\{quote}"), &quote.to_string())));
        }
    }
    Ok(("", v.to_string()))
}

pub fn string_literal_sequence(s: &str) -> IResult<&str, Vec<String>> {
    verify(rest, |v: &str| v.starts_with('[') && v.ends_with(']')).parse(s)?;

    // `[]` (optionally with inner whitespace) is a valid empty default for
    // `string[]` / `string[<=N]`; fixed-size arrays reject it by length.
    let empty: IResult<&str, _> = (char('['), space0, char(']'), eof).parse(s);
    if let Ok((rest, _)) = empty {
        return Ok((rest, Vec::new()));
    }

    delimited(
        space0,
        separated_list1(
            char(','),
            delimited(
                space0,
                alt((
                    delimited(
                        char('"'),
                        map(
                            many0(alt((
                                value(r#"""#, tag(r#"\""#)),
                                tag(r#"\"#),
                                recognize(is_not(r#"\""#)),
                            ))),
                            |v| v.join(""),
                        ),
                        char('"'),
                    ),
                    delimited(
                        char('\''),
                        map(
                            many0(alt((
                                value("'", tag(r#"\'"#)),
                                tag(r#"\"#),
                                recognize(is_not(r#"\'"#)),
                            ))),
                            |v| v.join(""),
                        ),
                        char('\''),
                    ),
                    map(
                        recognize(pair(none_of("\"',"), opt(is_not(",")))),
                        |s: &str| s.trim().to_string(),
                    ),
                )),
                space0,
            ),
        ),
        (opt(char(',')), space0, eof),
    )
    .parse(s.strip_prefix('[').unwrap().strip_suffix(']').unwrap())
}

#[cfg(test)]
mod test {
    use anyhow::Result;

    use super::*;

    #[test]
    fn parse_integer_literal() -> Result<()> {
        assert_eq!(integer_literal("101_010")?.1, 101010);
        Ok(())
    }

    #[test]
    fn parse_bin_literal() -> Result<()> {
        assert_eq!(integer_literal("0b101_010")?.1, 0b101010);
        assert_eq!(integer_literal("+0b101_010")?.1, 0b101010);
        assert_eq!(integer_literal("-0b101_010")?.1, -0b101010);
        Ok(())
    }

    #[test]
    fn parse_oct_literal() -> Result<()> {
        assert_eq!(integer_literal("0o12_345_670")?.1, 0o12345670);
        assert_eq!(integer_literal("+0o12_345_670")?.1, 0o12345670);
        assert_eq!(integer_literal("-0o12_345_670")?.1, -0o12345670);
        Ok(())
    }

    #[test]
    fn parse_dec_literal() -> Result<()> {
        assert_eq!(integer_literal("123_456_789")?.1, 123456789);
        assert_eq!(integer_literal("+123_456_789")?.1, 123456789);
        assert_eq!(integer_literal("-123_456_789")?.1, -123456789);
        Ok(())
    }

    #[test]
    fn parse_hex_literal() -> Result<()> {
        assert_eq!(integer_literal("0x789_aBc")?.1, 0x789abc);
        assert_eq!(integer_literal("+0x789_aBc")?.1, 0x789abc);
        assert_eq!(integer_literal("-0x789_aBc")?.1, -0x789abc);
        Ok(())
    }

    #[test]
    fn parse_bool_literal() -> Result<()> {
        assert!(bool_literal("true")?.1);
        assert!(!bool_literal("false")?.1);
        assert!(bool_literal("1")?.1);
        assert!(!bool_literal("0")?.1);
        Ok(())
    }

    #[test]
    fn parse_integer_sequence() -> Result<()> {
        assert_eq!(
            basic_type_sequence(BasicType::I8, "[-1, 0x10, 0o10, -0b10]")?.1,
            vec!["-1", "16", "8", "-2"]
        );
        Ok(())
    }

    #[test]
    fn parse_string() -> Result<()> {
        assert_eq!(string_literal(r#""aaa\"aaa" "#)?.1, r#"aaa"aaa"#);
        assert_eq!(string_literal(r#"'aaa\'aaa' "#)?.1, "aaa'aaa");
        Ok(())
    }

    // Same rules as rosidl's `parse_primitive_value_string`.
    #[test]
    fn parse_string_like_rosidl() -> Result<()> {
        // outer quotes are stripped only when the value starts and ends with one
        assert_eq!(string_literal(r#""a"#)?.1, r#""a"#);
        assert_eq!(string_literal(r#"a""#)?.1, r#"a""#);
        assert_eq!(string_literal("plain text")?.1, "plain text");
        // a lone quote both starts and ends with a quote
        assert_eq!(string_literal(r#"""#)?.1, "");
        assert_eq!(string_literal(r#""""#)?.1, "");
        // a backslash before the closing quote does not escape it
        assert_eq!(string_literal(r#""a\""#)?.1, r"a\");
        // other backslashes are kept
        assert_eq!(string_literal(r#""a\b""#)?.1, r"a\b");
        // only the matching quote char is unescaped
        assert_eq!(string_literal(r#""a\'b""#)?.1, r"a\'b");
        // an unescaped inner quote is an error
        assert!(string_literal(r#""a"b""#).is_err());
        assert!(string_literal("'a'b'").is_err());
        Ok(())
    }

    #[test]
    fn bounded_string_enforces_byte_limit_per_ros2_spec() {
        use crate::types::primitives::GenericString;
        // ROS 2 spec: string<=N is a byte limit, not a character limit.
        // "hi" is 2 bytes, accepted under bound 4.
        let mut p = get_string_literal_parser(GenericString::BoundedString(4));
        assert!(
            p("hi").is_ok(),
            "2-byte string should be accepted by byte bound of 4"
        );
        // "hello" is 5 bytes, rejected under bound 4.
        assert!(
            p("hello").is_err(),
            "5-byte string should be rejected by byte bound of 4"
        );
        // "€€€" is 9 UTF-8 bytes (3 chars), rejected under bound 4.
        assert!(
            p("€€€").is_err(),
            "9-byte string should be rejected by byte bound of 4"
        );
    }

    #[test]
    fn bounded_wstring_enforces_utf16_code_unit_limit_per_ros2_spec() {
        use crate::types::primitives::GenericString;
        // ROS 2 spec: wstring<=N is a UTF-16 code-unit limit.
        // "hi" is 2 UTF-16 code units, accepted under bound 4.
        let mut p = get_string_literal_parser(GenericString::BoundedWString(4));
        assert!(
            p("hi").is_ok(),
            "2-code-unit string should be accepted by UTF-16 bound of 4"
        );
        // "hello" is 5 UTF-16 code units, rejected under bound 4.
        assert!(
            p("hello").is_err(),
            "5-code-unit string should be rejected by UTF-16 bound of 4"
        );
        // "€€€" is 3 UTF-16 code units (U+20AC × 3, all in BMP), accepted under bound 4.
        assert!(
            p("€€€").is_ok(),
            "3-code-unit string should be accepted by UTF-16 bound of 4"
        );
        // An astral character like 😀 (U+1F600) takes 2 UTF-16 code units.
        // "😀😀😀" = 6 code units, rejected under bound 4.
        assert!(
            p("😀😀😀").is_err(),
            "6-code-unit astral string should be rejected by UTF-16 bound of 4"
        );
    }

    #[test]
    fn parse_string_sequence() -> Result<()> {
        assert_eq!(
            string_literal_sequence(r#"[aaa, "bbb", 'ccc']"#)?.1,
            vec!["aaa", "bbb", "ccc"]
        );
        assert_eq!(
            string_literal_sequence(r#"[aaa, "bbb", 'ccc',]"#)?.1,
            vec!["aaa", "bbb", "ccc"]
        );
        assert_eq!(
            string_literal_sequence(r#"["aaa, \"bbb", 'ccc']"#)?.1,
            vec![r#"aaa, "bbb"#, "ccc"]
        );
        assert_eq!(
            string_literal_sequence(r#"[ aaa , "bbb"  , 'ccc' ]"#)?.1,
            vec!["aaa", "bbb", "ccc"]
        );
        Ok(())
    }
    #[test]
    fn parse_empty_sequences() -> Result<()> {
        // An empty list is a valid default for unbounded/bounded sequences (#4163).
        assert!(basic_type_sequence(BasicType::I32, "[]")?.1.is_empty());
        assert!(basic_type_sequence(BasicType::I32, "[ ]")?.1.is_empty());
        assert!(string_literal_sequence("[]")?.1.is_empty());
        assert!(string_literal_sequence("[ ]")?.1.is_empty());
        // A lone separator is still not a list.
        assert!(basic_type_sequence(BasicType::I32, "[,]").is_err());
        assert!(string_literal_sequence("[,]").is_err());
        Ok(())
    }
    #[test]
    fn test_binary_integer_literal_underscores() {
        // Valid binary literals (including a single underscore after the 0b prefix, per rosidl)
        assert_eq!(integer_literal("0b0").unwrap(), ("", 0));
        assert_eq!(integer_literal("0b1010").unwrap(), ("", 0b1010));
        assert_eq!(integer_literal("0b1010_0101").unwrap(), ("", 0b1010_0101));
        assert_eq!(integer_literal("0B10_11").unwrap(), ("", 0b1011));
        assert_eq!(integer_literal("-0b1_0").unwrap(), ("", -2));
        assert_eq!(integer_literal("0b_1").unwrap(), ("", 1));

        // Malformed underscores must leave unparsed input behind
        assert_eq!(integer_literal("0b1_").unwrap(), ("_", 1));
        assert_eq!(integer_literal("0b1__0").unwrap(), ("__0", 1));
        assert_eq!(integer_literal("0b__1").unwrap(), ("b__1", 0));
        assert_eq!(integer_literal("0b_").unwrap(), ("b_", 0));
    }
}
