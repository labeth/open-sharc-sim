// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Minimal JSON value, parser and writer for the debug adapter (RFC 8259 subset: no surrogate
//! pair decoding beyond the basic plane escapes the protocol uses).

use std::collections::BTreeMap;
use std::fmt::Write;

#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(BTreeMap<String, Json>),
}

impl Json {
    pub fn get(&self, k: &str) -> &Json {
        static NULL: Json = Json::Null;
        match self {
            Json::Obj(m) => m.get(k).unwrap_or(&NULL),
            _ => &NULL,
        }
    }
    pub fn str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn num(&self) -> Option<f64> {
        match self {
            Json::Num(n) => Some(*n),
            _ => None,
        }
    }
    pub fn bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }
    pub fn arr(&self) -> &[Json] {
        match self {
            Json::Arr(v) => v,
            _ => &[],
        }
    }
    pub fn obj(pairs: Vec<(&str, Json)>) -> Json {
        Json::Obj(pairs.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
    }

    pub fn parse(s: &str) -> Result<Json, String> {
        let b = s.as_bytes();
        let mut i = 0;
        let v = parse_value(b, &mut i)?;
        skip_ws(b, &mut i);
        if i != b.len() {
            return Err(format!("trailing data at {i}"));
        }
        Ok(v)
    }

    pub fn dump(&self) -> String {
        let mut s = String::new();
        self.write(&mut s);
        s
    }

    fn write(&self, s: &mut String) {
        match self {
            Json::Null => s.push_str("null"),
            Json::Bool(b) => s.push_str(if *b { "true" } else { "false" }),
            Json::Num(n) => write_num(s, *n),
            Json::Str(t) => write_str(s, t),
            Json::Arr(v) => write_arr(s, v),
            Json::Obj(m) => write_obj(s, m),
        }
    }
}

/// A number: integral values below 1e15 without a fraction.
fn write_num(s: &mut String, n: f64) {
    if n.fract() == 0.0 && n.abs() < 1e15 {
        let _ = write!(s, "{}", n as i64);
    } else {
        let _ = write!(s, "{n}");
    }
}

/// A string with its escapes.
fn write_str(s: &mut String, t: &str) {
    s.push('"');
    for c in t.chars() {
        match escape(c) {
            Some(e) => s.push_str(e),
            None if (c as u32) < 0x20 => {
                let _ = write!(s, "\\u{:04x}", c as u32);
            }
            None => s.push(c),
        }
    }
    s.push('"');
}

/// The short escape of a character, if it has one.
fn escape(c: char) -> Option<&'static str> {
    match c {
        '"' => Some("\\\""),
        '\\' => Some("\\\\"),
        '\n' => Some("\\n"),
        '\r' => Some("\\r"),
        '\t' => Some("\\t"),
        _ => None,
    }
}

/// An array.
fn write_arr(s: &mut String, v: &[Json]) {
    s.push('[');
    for (k, x) in v.iter().enumerate() {
        if k > 0 {
            s.push(',');
        }
        x.write(s);
    }
    s.push(']');
}

/// An object, keys in order.
fn write_obj(s: &mut String, m: &BTreeMap<String, Json>) {
    s.push('{');
    for (k, (key, x)) in m.iter().enumerate() {
        if k > 0 {
            s.push(',');
        }
        write_str(s, key);
        s.push(':');
        x.write(s);
    }
    s.push('}');
}

impl From<&str> for Json {
    fn from(s: &str) -> Json {
        Json::Str(s.into())
    }
}
impl From<String> for Json {
    fn from(s: String) -> Json {
        Json::Str(s)
    }
}
impl From<bool> for Json {
    fn from(b: bool) -> Json {
        Json::Bool(b)
    }
}
impl From<u64> for Json {
    fn from(n: u64) -> Json {
        Json::Num(n as f64)
    }
}
impl From<u32> for Json {
    fn from(n: u32) -> Json {
        Json::Num(n as f64)
    }
}
impl From<i64> for Json {
    fn from(n: i64) -> Json {
        Json::Num(n as f64)
    }
}

fn skip_ws(b: &[u8], i: &mut usize) {
    while *i < b.len() && b[*i].is_ascii_whitespace() {
        *i += 1;
    }
}

fn parse_value(b: &[u8], i: &mut usize) -> Result<Json, String> {
    skip_ws(b, i);
    let c = *b.get(*i).ok_or("unexpected end")?;
    match c {
        b'{' => parse_object(b, i),
        b'[' => parse_array(b, i),
        b'"' => parse_string(b, i),
        _ => parse_literal(b, i).unwrap_or_else(|| parse_number(b, i)),
    }
}

/// An object; `b[*i]` is its `{`.
fn parse_object(b: &[u8], i: &mut usize) -> Result<Json, String> {
    *i += 1;
    let mut m = BTreeMap::new();
    skip_ws(b, i);
    if b.get(*i) == Some(&b'}') {
        *i += 1;
        return Ok(Json::Obj(m));
    }
    loop {
        let (k, v) = parse_member(b, i)?;
        m.insert(k, v);
        if list_end(b, i, b'}')? {
            return Ok(Json::Obj(m));
        }
    }
}

/// `"key": value` of an object.
fn parse_member(b: &[u8], i: &mut usize) -> Result<(String, Json), String> {
    skip_ws(b, i);
    let Json::Str(k) = parse_value(b, i)? else {
        return Err("object key".into());
    };
    skip_ws(b, i);
    if b.get(*i) != Some(&b':') {
        return Err(format!("expected ':' at {i}"));
    }
    *i += 1;
    Ok((k, parse_value(b, i)?))
}

/// After an element: `,` (more follow, false) or the closing `close` (true).
fn list_end(b: &[u8], i: &mut usize, close: u8) -> Result<bool, String> {
    skip_ws(b, i);
    match b.get(*i) {
        Some(b',') => {
            *i += 1;
            Ok(false)
        }
        Some(&c) if c == close => {
            *i += 1;
            Ok(true)
        }
        _ => Err(format!("expected ',' or '{}' at {i}", close as char)),
    }
}

/// An array; `b[*i]` is its `[`.
fn parse_array(b: &[u8], i: &mut usize) -> Result<Json, String> {
    *i += 1;
    let mut v = vec![];
    skip_ws(b, i);
    if b.get(*i) == Some(&b']') {
        *i += 1;
        return Ok(Json::Arr(v));
    }
    loop {
        v.push(parse_value(b, i)?);
        if list_end(b, i, b']')? {
            return Ok(Json::Arr(v));
        }
    }
}

/// A string; `b[*i]` is its opening quote.
fn parse_string(b: &[u8], i: &mut usize) -> Result<Json, String> {
    *i += 1;
    let mut s = String::new();
    loop {
        let c = *b.get(*i).ok_or("unterminated string")?;
        *i += 1;
        match c {
            b'"' => return Ok(Json::Str(s)),
            b'\\' => parse_escape(b, i, &mut s)?,
            _ => copy_utf8(b, i, &mut s),
        }
    }
}

/// The escape after a backslash.
fn parse_escape(b: &[u8], i: &mut usize, s: &mut String) -> Result<(), String> {
    let e = *b.get(*i).ok_or("bad escape")?;
    *i += 1;
    match e {
        b'n' => s.push('\n'),
        b't' => s.push('\t'),
        b'r' => s.push('\r'),
        b'b' => s.push('\u{8}'),
        b'f' => s.push('\u{c}'),
        b'u' => {
            let h = std::str::from_utf8(b.get(*i..*i + 4).ok_or("bad \\u")?)
                .map_err(|e| e.to_string())?;
            let cp = u32::from_str_radix(h, 16).map_err(|e| e.to_string())?;
            s.push(char::from_u32(cp).unwrap_or('\u{fffd}'));
            *i += 4;
        }
        o => s.push(o as char),
    }
    Ok(())
}

/// Copy the UTF-8 sequence that starts at `b[*i - 1]`.
fn copy_utf8(b: &[u8], i: &mut usize, s: &mut String) {
    let start = *i - 1;
    let len = match b[start] {
        0..=0x7F => 1,
        0xC0..=0xDF => 2,
        0xE0..=0xEF => 3,
        _ => 4,
    };
    let end = (start + len).min(b.len());
    s.push_str(std::str::from_utf8(&b[start..end]).unwrap_or("\u{fffd}"));
    *i = end;
}

/// `true`, `false` or `null` at `b[*i]`, if it is one.
fn parse_literal(b: &[u8], i: &mut usize) -> Option<Result<Json, String>> {
    let rest = &b[*i..];
    let (v, n) = if rest.starts_with(b"true") {
        (Json::Bool(true), 4)
    } else if rest.starts_with(b"false") {
        (Json::Bool(false), 5)
    } else if rest.starts_with(b"null") {
        (Json::Null, 4)
    } else {
        return None;
    };
    *i += n;
    Some(Ok(v))
}

/// A number.
fn parse_number(b: &[u8], i: &mut usize) -> Result<Json, String> {
    let start = *i;
    while *i < b.len() && matches!(b[*i], b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9') {
        *i += 1;
    }
    std::str::from_utf8(&b[start..*i])
        .ok()
        .and_then(|t| t.parse::<f64>().ok())
        .map(Json::Num)
        .ok_or_else(|| format!("bad value at {start}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn round_trip() {
        let t = r#"{"a":[1,2.5,-3],"b":{"c":"x\"y\n"},"d":true,"e":null}"#;
        let j = Json::parse(t).unwrap();
        assert_eq!(j.get("a").arr()[1].num(), Some(2.5));
        assert_eq!(j.get("b").get("c").str(), Some("x\"y\n"));
        assert_eq!(Json::parse(&j.dump()).unwrap(), j);
    }
}
