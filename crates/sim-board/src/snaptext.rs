// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! A state as text (feature `snapshot`): what a snapshot file has, one line per value with the
//! names of the fields that lead to it, so that the first difference between two states has a
//! name. Equal states give equal text.
//!
//! ```text
//! host.chip.p.wwdt.tc=255
//! host.mem.sram0[0x40..0x60]=0 1f 3 ...    # numbers of a list, hexadecimal, 32 in a line
//! host.mem.sram0[0x60..0x20000]=all 0      # a longer stretch of one value
//! ```

use serde::ser::{self, Serialize};
use std::fmt::{self, Write};

/// Numbers in a line of a list.
const ROW: usize = 32;

/// Why a state cannot be written.
#[derive(Debug)]
pub struct Error(String);

impl fmt::Display for Error {
    // TRLC-LINKS: REQ-SIM-020
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for Error {}
impl ser::Error for Error {
    // TRLC-LINKS: REQ-SIM-020
    fn custom<T: fmt::Display>(m: T) -> Self {
        Error(m.to_string())
    }
}

type R = Result<(), Error>;

// TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
/// The lines of `t`, whose name is `name`.
pub fn text<T: Serialize + ?Sized>(name: &str, t: &T) -> Result<String, Error> {
    let mut w = Lines {
        out: String::new(),
        path: name.into(),
        element: None,
        number: None,
    };
    t.serialize(&mut w)?;
    Ok(w.out)
}

struct Lines {
    out: String,
    path: String,
    /// The next value is this element of a list, whose index is not in `path` yet.
    element: Option<usize>,
    /// That element, if it was a number.
    number: Option<i128>,
}

impl Lines {
    // TRLC-LINKS: REQ-SIM-020
    /// The value is not a number of a list: its name is needed.
    fn name_it(&mut self) {
        if let Some(i) = self.element.take() {
            let _ = write!(self.path, "[{i:#x}]");
        }
    }
    // TRLC-LINKS: REQ-SIM-020
    fn line(&mut self, v: fmt::Arguments<'_>) -> R {
        self.name_it();
        let _ = writeln!(self.out, "{}={v}", self.path);
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    fn num(&mut self, v: i128) -> R {
        if self.element.take().is_some() {
            self.number = Some(v);
            return Ok(());
        }
        self.line(format_args!("{v}"))
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Write `t` as the part `part` of the value of now.
    fn part<T: Serialize + ?Sized>(&mut self, part: fmt::Arguments<'_>, t: &T) -> R {
        let n = self.path.len();
        let _ = write!(self.path, "{part}");
        t.serialize(&mut *self)?;
        self.path.truncate(n);
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Go into a value with parts, called `more` in addition; the length of the name before.
    fn enter(&mut self, more: &str) -> Parts<'_> {
        let n = self.path.len();
        self.name_it();
        self.path.push_str(more);
        Parts {
            back: n,
            w: self,
            key: String::new(),
            is_empty: true,
        }
    }
    // TRLC-LINKS: REQ-SIM-020
    fn list(&mut self, more: &str) -> List<'_> {
        let n = self.path.len();
        self.name_it();
        self.path.push_str(more);
        List {
            back: n,
            w: self,
            next: 0,
            row: Vec::with_capacity(ROW),
            same: None,
        }
    }
}

/// A struct or a map being written.
struct Parts<'a> {
    w: &'a mut Lines,
    back: usize,
    key: String,
    is_empty: bool,
}

impl Parts<'_> {
    // TRLC-LINKS: REQ-SIM-020
    fn done(self) -> R {
        if self.is_empty {
            self.w.line(format_args!("{{}}"))?;
        }
        self.w.path.truncate(self.back);
        Ok(())
    }
}

/// A list being written.
struct List<'a> {
    w: &'a mut Lines,
    back: usize,
    /// Elements so far.
    next: usize,
    /// Numbers not written yet.
    row: Vec<i128>,
    /// A stretch of one value before them: its start and the value.
    same: Option<(usize, i128)>,
}

impl List<'_> {
    // TRLC-LINKS: REQ-SIM-020
    fn put<T: Serialize + ?Sized>(&mut self, t: &T) -> R {
        let n = self.w.path.len();
        self.w.element = Some(self.next);
        t.serialize(&mut *self.w)?;
        self.w.element = None;
        self.w.path.truncate(n);
        match self.w.number.take() {
            Some(v) => self.row.push(v),
            None => self.flush(self.next),
        }
        self.next += 1;
        if self.row.len() == ROW {
            self.full_row();
        }
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    fn full_row(&mut self) {
        let (first, start) = (self.row[0], self.next - ROW);
        if self.row.iter().any(|&v| v != first) {
            return self.flush(self.next);
        }
        if self.same.is_none_or(|s| s.1 != first) {
            self.flush_same(start);
            self.same = Some((start, first));
        }
        self.row.clear();
    }
    // TRLC-LINKS: REQ-SIM-020
    fn flush_same(&mut self, end: usize) {
        if let Some((a, v)) = self.same.take() {
            let _ = writeln!(self.w.out, "{}[{a:#x}..{end:#x}]=all {v:x}", self.w.path);
        }
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Write the numbers up to the element `end`.
    fn flush(&mut self, end: usize) {
        let start = end - self.row.len();
        self.flush_same(start);
        if self.row.is_empty() {
            return;
        }
        let _ = write!(self.w.out, "{}[{start:#x}..{end:#x}]=", self.w.path);
        for (i, v) in self.row.iter().enumerate() {
            let gap = if i == 0 { "" } else { " " };
            let _ = write!(self.w.out, "{gap}{v:x}");
        }
        self.w.out.push('\n');
        self.row.clear();
    }
    // TRLC-LINKS: REQ-SIM-020
    fn done(mut self) -> R {
        self.flush(self.next);
        if self.next == 0 {
            self.w.line(format_args!("[]"))?;
        }
        self.w.path.truncate(self.back);
        Ok(())
    }
}

macro_rules! numbers {
    ($($f:ident $t:ty),*) => {$(
        fn $f(self, v: $t) -> R {
            self.num(i128::from(v))
        }
    )*};
}

impl<'a> ser::Serializer for &'a mut Lines {
    type Ok = ();
    type Error = Error;
    type SerializeSeq = List<'a>;
    type SerializeTuple = List<'a>;
    type SerializeTupleStruct = List<'a>;
    type SerializeTupleVariant = List<'a>;
    type SerializeMap = Parts<'a>;
    type SerializeStruct = Parts<'a>;
    type SerializeStructVariant = Parts<'a>;

    numbers!(serialize_i8 i8, serialize_i16 i16, serialize_i32 i32, serialize_i64 i64,
        serialize_u8 u8, serialize_u16 u16, serialize_u32 u32, serialize_u64 u64,
        serialize_i128 i128, serialize_bool bool);

    // TRLC-LINKS: REQ-SIM-020
    /// As in a snapshot file.
    fn is_human_readable(&self) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_u128(self, v: u128) -> R {
        self.line(format_args!("{v}"))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_f32(self, v: f32) -> R {
        self.line(format_args!("{v:?} ({:#x})", v.to_bits()))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_f64(self, v: f64) -> R {
        self.line(format_args!("{v:?} ({:#x})", v.to_bits()))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_char(self, v: char) -> R {
        self.line(format_args!("{v:?}"))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_str(self, v: &str) -> R {
        self.line(format_args!("{v:?}"))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_bytes(self, v: &[u8]) -> R {
        self.collect_seq(v)
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_none(self) -> R {
        self.line(format_args!("none"))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_some<T: Serialize + ?Sized>(self, v: &T) -> R {
        v.serialize(self)
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_unit(self) -> R {
        self.line(format_args!("()"))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_unit_struct(self, _: &'static str) -> R {
        self.serialize_unit()
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_unit_variant(self, _: &'static str, _: u32, v: &'static str) -> R {
        self.line(format_args!("{v}"))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_newtype_struct<T: Serialize + ?Sized>(self, _: &'static str, v: &T) -> R {
        v.serialize(self)
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_newtype_variant<T: Serialize + ?Sized>(
        self,
        _: &'static str,
        _: u32,
        name: &'static str,
        v: &T,
    ) -> R {
        let n = self.path.len();
        self.name_it();
        self.part(format_args!(":{name}"), v)?;
        self.path.truncate(n);
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_seq(self, _: Option<usize>) -> Result<List<'a>, Error> {
        Ok(self.list(""))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_tuple(self, _: usize) -> Result<List<'a>, Error> {
        Ok(self.list(""))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_tuple_struct(self, _: &'static str, _: usize) -> Result<List<'a>, Error> {
        Ok(self.list(""))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_tuple_variant(
        self,
        _: &'static str,
        _: u32,
        v: &'static str,
        _: usize,
    ) -> Result<List<'a>, Error> {
        Ok(self.list(&format!(":{v}")))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_map(self, _: Option<usize>) -> Result<Parts<'a>, Error> {
        Ok(self.enter(""))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_struct(self, _: &'static str, _: usize) -> Result<Parts<'a>, Error> {
        Ok(self.enter(""))
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_struct_variant(
        self,
        _: &'static str,
        _: u32,
        v: &'static str,
        _: usize,
    ) -> Result<Parts<'a>, Error> {
        Ok(self.enter(&format!(":{v}")))
    }
}

macro_rules! lists {
    ($($t:ident $f:ident),*) => {$(
        impl ser::$t for List<'_> {
            type Ok = ();
            type Error = Error;
            fn $f<T: Serialize + ?Sized>(&mut self, v: &T) -> R {
                self.put(v)
            }
            fn end(self) -> R {
                self.done()
            }
        }
    )*};
}
lists!(SerializeSeq serialize_element, SerializeTuple serialize_element,
    SerializeTupleStruct serialize_field, SerializeTupleVariant serialize_field);

macro_rules! structs {
    ($($t:ident),*) => {$(
        impl ser::$t for Parts<'_> {
            type Ok = ();
            type Error = Error;
            fn serialize_field<T: Serialize + ?Sized>(&mut self, k: &'static str, v: &T) -> R {
                self.is_empty = false;
                self.w.part(format_args!(".{k}"), v)
            }
            fn end(self) -> R {
                self.done()
            }
        }
    )*};
}
structs!(SerializeStruct, SerializeStructVariant);

impl ser::SerializeMap for Parts<'_> {
    type Ok = ();
    type Error = Error;
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_key<T: Serialize + ?Sized>(&mut self, k: &T) -> R {
        let k = text("", k)?;
        self.key = k.trim_end().trim_start_matches('=').replace('\n', ",");
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-020
    fn serialize_value<T: Serialize + ?Sized>(&mut self, v: &T) -> R {
        self.is_empty = false;
        let k = std::mem::take(&mut self.key);
        self.w.part(format_args!("{{{k}}}"), v)
    }
    // TRLC-LINKS: REQ-SIM-020
    fn end(self) -> R {
        self.done()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(serde::Serialize)]
    enum E {
        Unit,
        One(u8),
        Two(u8, bool),
        Named { x: Option<u8> },
    }

    #[derive(serde::Serialize)]
    struct S {
        n: i32,
        long: Vec<u8>,
        empty: Vec<u8>,
        none: Option<u8>,
        some: Option<(u8, String)>,
        e: Vec<E>,
        mixed: Vec<Option<u32>>,
        map: std::collections::BTreeMap<u32, f32>,
        nested: [[u16; 2]; 2],
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    #[test]
    fn every_value_has_a_line_with_its_name() {
        let mut long = vec![0; 100];
        long[40] = 0xAB;
        let s = S {
            n: -5,
            long,
            empty: vec![],
            none: None,
            some: Some((1, "a\nb".into())),
            e: vec![E::Unit, E::One(3), E::Two(4, true), E::Named { x: None }],
            mixed: vec![Some(16), None, Some(17), Some(18)],
            map: [(7, 0.5)].into(),
            nested: [[1, 2], [3, 4]],
        };
        let row = |at| {
            let v: Vec<_> = (0..32).map(|i| if i == at { "ab" } else { "0" }).collect();
            v.join(" ")
        };
        let want = format!(
            "s.n=-5\n\
             s.long[0x0..0x20]=all 0\n\
             s.long[0x20..0x40]={}\n\
             s.long[0x40..0x60]=all 0\n\
             s.long[0x60..0x64]=0 0 0 0\n\
             s.empty=[]\n\
             s.none=none\n\
             s.some[0x1]=\"a\\nb\"\n\
             s.some[0x0..0x1]=1\n\
             s.e[0x0]=Unit\n\
             s.e[0x1]:One=3\n\
             s.e[0x2]:Two[0x0..0x2]=4 1\n\
             s.e[0x3]:Named.x=none\n\
             s.mixed[0x1]=none\n\
             s.mixed[0x0..0x1]=10\n\
             s.mixed[0x2..0x4]=11 12\n\
             s.map{{7}}=0.5 (0x3f000000)\n\
             s.nested[0x0][0x0..0x2]=1 2\n\
             s.nested[0x1][0x0..0x2]=3 4\n",
            row(8)
        );
        assert_eq!(text("s", &s).unwrap(), want);
    }
}
