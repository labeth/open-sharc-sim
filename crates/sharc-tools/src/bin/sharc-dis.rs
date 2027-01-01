// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! sharc-dis: disassembler for ADSP-2146x (SHARC) and ADSP-2156x (SHARC+) code.
//!
//! ```text
//! sharc-dis [-mcpu=CPU] [-f hex|be48|le32p|le16] [-v] [-a ADDR] [-s SKIP] [-n COUNT] [-r] [FILE]
//!   -mcpu=CPU adsp-2146x (default), adsp-2137x or adsp-2156x: the instruction set
//!   -f hex    text: 48-bit hex words (ISA) or 16-bit hex parcels (with -v); "addr:" tokens ignored
//!   -f be48   binary, 6 bytes per instruction, MSB first
//!   -f le32p  binary 32-bit LE words in the 3x32 -> 2x48 packing (HWR 24-17)
//!   -f le16   binary 16-bit LE parcels (VISA)
//!   -v        decode as VISA (short-word space)
//!   -a ADDR   address of the first instruction (hex)
//!   -s SKIP   skip SKIP bytes of input
//!   -n COUNT  stop after COUNT instructions
//!   -r        print raw opcodes
//! ```
//!
//! The input is raw code; `sharc-objdump -d` of the toolchain disassembles ELF files.
use sharc_chip::Chip;
use sharc_isa::target::{decode, Cpu};
use sharc_isa::Space;
use sharc_tools::{isa_cpu, mchip, unpack_be48, unpack_le16, unpack_le32p};
use std::io::Read;

// TRLC-LINKS: REQ-SIM-090
fn usage() -> ! {
    eprintln!(
        "usage: sharc-dis [-mcpu=adsp-21371|adsp-21469|adsp-21489|adsp-21569] [-f hex|be48|le32p|le16] [-v] [-a addr] [-s skip] [-n count] [-r] [file]"
    );
    std::process::exit(2)
}

/// Command-line options.
struct Opts {
    chip: Chip,
    cpu: Cpu,
    fmt: String,
    visa: bool,
    raw: bool,
    addr: u32,
    skip: usize,
    count: usize,
    file: Option<String>,
}

impl Opts {
    // TRLC-LINKS: REQ-SIM-090
    // ENGMODEL-LINKS: IF-TOOLS-CLI
    /// Parse the command line (usage and exit on an error).
    fn parse() -> Opts {
        let mut o = Opts {
            chip: Chip::default(),
            cpu: Cpu::default(),
            fmt: "hex".to_string(),
            visa: false,
            raw: false,
            addr: 0,
            skip: 0,
            count: usize::MAX,
            file: None,
        };
        let mut args = std::env::args().skip(1);
        while let Some(a) = args.next() {
            let mut val = || args.next().unwrap_or_else(|| usage());
            match a.as_str() {
                "-v" => o.visa = true,
                "-r" => o.raw = true,
                s if s.starts_with('-') && s.len() > 1 => o.set(s, &mut val),
                s => o.file = Some(s.to_string()),
            }
        }
        o
    }

    // TRLC-LINKS: REQ-SIM-090
    // ENGMODEL-LINKS: IF-TOOLS-CLI
    /// Set the option `opt` that takes a value (usage for an unknown option).
    fn set(&mut self, opt: &str, val: &mut dyn FnMut() -> String) {
        match opt {
            "-f" => self.fmt = val(),
            "-a" => {
                self.addr = u32::from_str_radix(val().trim_start_matches("0x"), 16)
                    .unwrap_or_else(|_| usage())
            }
            "-s" => self.skip = val().parse().unwrap_or_else(|_| usage()),
            "-n" => self.count = val().parse().unwrap_or_else(|_| usage()),
            _ => match mchip(opt) {
                Some(Ok(c)) => {
                    self.chip = c;
                    self.cpu = isa_cpu(c);
                }
                Some(Err(e)) => {
                    eprintln!("sharc-dis: {e}");
                    std::process::exit(2)
                }
                None => usage(),
            },
        }
    }
}

// TRLC-LINKS: REQ-SIM-090
/// The input bytes (the file or stdin) after the first `skip`.
fn read_input(file: &Option<String>, skip: usize) -> Vec<u8> {
    let mut bytes = Vec::new();
    match file {
        Some(p) => bytes = std::fs::read(p).unwrap_or_else(|e| panic!("{p}: {e}")),
        None => {
            std::io::stdin().read_to_end(&mut bytes).unwrap();
        }
    }
    bytes.split_off(skip.min(bytes.len()))
}

// TRLC-LINKS: REQ-SIM-090
/// The hex numbers of a text input (separated by blanks, commas or semicolons; "addr:"
/// tokens and non-numbers ignored).
fn hex_tokens(bytes: &[u8]) -> Vec<u64> {
    String::from_utf8_lossy(bytes)
        .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
        .filter(|t| !t.is_empty() && !t.ends_with(':'))
        .filter_map(|t| u64::from_str_radix(t.trim_start_matches("0x"), 16).ok())
        .collect()
}

// TRLC-LINKS: REQ-SIM-090
/// The input as 48-bit words or 16-bit parcels, by format.
fn unpack(fmt: &str, bytes: &[u8], visa: bool) -> (Vec<u64>, Vec<u16>) {
    match fmt {
        "hex" if visa => (
            vec![],
            hex_tokens(bytes).iter().map(|&v| v as u16).collect(),
        ),
        "hex" => (hex_tokens(bytes), vec![]),
        "be48" => (unpack_be48(bytes), vec![]),
        "le32p" => (unpack_le32p(bytes), vec![]),
        "le16" => (vec![], unpack_le16(bytes)),
        _ => usage(),
    }
}

// TRLC-LINKS: REQ-SIM-090
/// The parcels to decode as VISA: the given ones, or the words split into parcels.
fn visa_parcels(words: &[u64], parcels: Vec<u16>) -> Vec<u16> {
    if words.is_empty() {
        return parcels;
    }
    words
        .iter()
        .flat_map(|w| [(w >> 32) as u16, (w >> 16) as u16, *w as u16])
        .collect()
}

// TRLC-LINKS: REQ-SIM-090
/// One VISA listing line for the parcels `w` (left-aligned 48 bits) and the parcels used.
fn visa_line(w: u64, pc: u32, o: &Opts) -> (String, usize) {
    let (text, size) = match decode(w, Space::Visa, o.cpu) {
        Ok(i) => (i.to_string(), i.size() as usize),
        Err(_) => (format!(".PARCEL {:#06X}", w >> 32), 1),
    };
    if !o.raw {
        return (format!("{pc:06X}  {text};"), size);
    }
    let r = match size {
        3 => format!("{w:012X}"),
        2 => format!("{:08X}    ", w >> 16),
        _ => format!("{:04X}        ", w >> 32),
    };
    (format!("{pc:06X}  {r}  {text};"), size)
}

// TRLC-LINKS: REQ-SIM-090
/// Disassemble parcels as VISA.
fn print_visa(parcels: &[u16], o: &Opts) {
    let mut k = 0usize;
    let mut n = 0;
    while k < parcels.len() && n < o.count {
        let w = (0..3).fold(0u64, |a, j| {
            a << 16 | *parcels.get(k + j).unwrap_or(&0) as u64
        });
        let (line, size) = visa_line(w, o.addr.wrapping_add(k as u32), o);
        println!("{line}");
        k += size;
        n += 1;
    }
}

// TRLC-LINKS: REQ-SIM-090
/// The ISA text of word `w` of `cpu` at `pc`, with the target of a relative branch or DO loop.
fn isa_text(w: u64, pc: u32, cpu: Cpu) -> String {
    let Ok(i) = decode(w, Space::Isa, cpu) else {
        return format!(".WORD {w:#014X};");
    };
    let kind = i.insn.kind;
    let relative = matches!(kind, sharc_isa::Kind::Do { .. })
        || matches!(
            kind,
            sharc_isa::Kind::Branch {
                target: sharc_isa::Target::Rel(_),
                ..
            }
        );
    match i.insn.branch_target(pc) {
        Some(t) if relative => format!("{i};  /* -> {t:#X} */"),
        _ => format!("{i};"),
    }
}

// TRLC-LINKS: REQ-SIM-090
/// Disassemble 48-bit words as ISA instructions.
fn print_isa(words: &[u64], o: &Opts) {
    for (k, &w) in words.iter().take(o.count).enumerate() {
        let pc = o.addr.wrapping_add(k as u32);
        let text = isa_text(w, pc, o.cpu);
        if o.raw {
            println!("{pc:06X}  {w:012X}  {text}");
        } else {
            println!("{pc:06X}  {text}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-090
// ENGMODEL-LINKS: IF-TOOLS-CLI
fn main() {
    let o = Opts::parse();
    if o.visa && !o.chip.spec().isa.has_visa {
        eprintln!("sharc-dis: {} does not support VISA", o.chip);
        std::process::exit(2);
    }
    let bytes = read_input(&o.file, o.skip);
    let (words, parcels) = unpack(&o.fmt, &bytes, o.visa);
    if o.visa {
        print_visa(&visa_parcels(&words, parcels), &o);
    } else {
        print_isa(&words, &o);
    }
}
