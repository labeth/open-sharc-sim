// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Loading linked executables (ELF from the open toolchain, `sharc-obj`) straight into memory,
//! without a boot stream, plus their debug information (symbols, DWARF line table).
//!
//! Section widths map to the address views of the internal memory (DS table 3): 16-bit
//! sections at short-word addresses, 32-bit at normal-word, 40/48-bit at normal-word addresses
//! through the 48-bit view, 64-bit at long-word addresses. External addresses go to the
//! installed external memory device. NOBITS sections are cleared.

use crate::exec::Sharc;
use crate::mem::{self, Space, Width};
use crate::regs::sysctl;
use sharc_isa::target::Cpu;
pub use sharc_obj::debug::DebugInfo;
use sharc_obj::Object;

pub mod dxe;

// TRLC-LINKS: REQ-SIM-030
/// Place every allocated section of `o` in memory. Returns the number of words written.
pub fn load_object(sim: &mut Sharc, o: &Object) -> Result<u64, String> {
    let mut n = 0u64;
    for sec in &o.sections {
        n += load_section(sim, sec)?;
    }
    Ok(n)
}

// TRLC-LINKS: REQ-SIM-030
/// The memory width of a section's words; None for sections that are not part of the memory
/// image (8-bit debug sections, never allocated).
fn section_width(w: sharc_obj::Width) -> Option<Width> {
    match w {
        sharc_obj::Width::W8 => None,
        sharc_obj::Width::W16 => Some(Width::W16),
        sharc_obj::Width::W32 => Some(Width::W32),
        sharc_obj::Width::W40 | sharc_obj::Width::W48 => Some(Width::W48),
        sharc_obj::Width::W64 => Some(Width::W64),
    }
}

// TRLC-LINKS: REQ-SIM-030
/// Place one section; the number of words written. Sections not allocated (DWARF, the
/// toolchain's .wcet.loops, ...) are not part of the memory image: their addresses are 0,
/// which would be IOP space.
fn load_section(sim: &mut Sharc, sec: &sharc_obj::Section) -> Result<u64, String> {
    if !sec.flags.alloc {
        return Ok(0);
    }
    let Some(w) = section_width(sec.width) else {
        return Ok(0);
    };
    for k in 0..sec.size {
        let v = if sec.flags.nobits {
            0
        } else {
            *sec.data.get(k as usize).unwrap_or(&0)
        };
        let a = sec.addr + k;
        if !write_word(sim, (a, w), v) {
            return Err(format!(
                "section {}: cannot write {:?} word at {a:#x}",
                sec.name, w
            ));
        }
    }
    Ok(u64::from(sec.size))
}

// TRLC-LINKS: REQ-SIM-030
/// Write one word of width `w` at `a`: external addresses to the installed external memory.
fn write_word(sim: &mut Sharc, (a, w): (u32, Width), v: u64) -> bool {
    if mem::space(a) == Space::Ext {
        sim.side.dma_write(a, w, v)
    } else {
        sim.side.mem.write(a, w, v).is_ok()
    }
}

// TRLC-LINKS: REQ-SIM-030
/// Load an executable: place its sections, select the internal-RAM IVT (SYSCTL.IIVT, PGR
/// 7-27; PRM table 30-8) and start at the entry point. Returns its debug information.
pub fn load_elf(sim: &mut Sharc, bytes: &[u8]) -> Result<DebugInfo, String> {
    if bytes.get(18..20) == Some(&[0x85, 0]) {
        return dxe::load(sim, bytes, &dxe::Options::default());
    }
    load_parsed(sim, &parse(bytes)?)
}

// TRLC-LINKS: REQ-SIM-030
/// Parse an executable.
pub fn parse(bytes: &[u8]) -> Result<Object, String> {
    if bytes.get(18..20) == Some(&[0x85, 0]) {
        return dxe::parse(bytes, &dxe::Options::default());
    }
    Object::parse(bytes).map_err(|e| format!("{e:?}"))
}

// TRLC-LINKS: REQ-SIM-030
/// The chip an executable was linked for (the processor family in the ELF `e_flags`); `None`
/// when it names none this simulator supports.
pub fn chip_of(o: &Object) -> Option<sharc_chip::Chip> {
    sharc_chip::Chip::from_elf_flags(o.flags)
}

// TRLC-LINKS: REQ-SIM-030
/// The processor an executable was linked for (the processor family in the ELF `e_flags`, which
/// `-mcpu=` of the toolchain sets); `None` when it names none this simulator has.
pub fn cpu_of(o: &Object) -> Option<Cpu> {
    Cpu::from_elf_flags(o.flags)
}

// TRLC-LINKS: REQ-SIM-030
/// [`load_elf`] of a parsed executable. The core is used as it is: an error names the two
/// processors when `o` was linked for another one (`debug::Debugger::load_program` chooses the
/// core from the executable).
pub fn load_parsed(sim: &mut Sharc, o: &Object) -> Result<DebugInfo, String> {
    load_object(sim, o).map_err(|e| match chip_of(o) {
        Some(c) if c != sim.chip() => {
            format!("{e} (linked for {c}, loaded on an {} core)", sim.chip())
        }
        _ => e,
    })?;
    start(sim, o);
    DebugInfo::from_object(o)
}

// TRLC-LINKS: REQ-SIM-030
/// Set the core up to run `o` from its entry point.
pub fn start(sim: &mut Sharc, o: &Object) {
    sim.core.sysctl |= sysctl::IIVT;
    sim.side.sysctl = sim.core.sysctl;
    sim.core.pc = o.entry;
}

#[cfg(test)]
mod tests {
    use super::*;
    use sharc_obj::{Object, SecFlags, Section};

    // TRLC-LINKS: REQ-SIM-030
    #[test]
    fn non_allocated_sections_are_not_loaded() {
        // a non-allocated 32-bit section at address 0 (like .wcet.loops) next to real data
        let mut meta = Section::new(".wcet.loops", sharc_obj::Width::W32, SecFlags::default());
        meta.data = vec![0xDEAD_BEEF; 4];
        meta.size = 4;
        let alloc = SecFlags {
            alloc: true,
            write: true,
            ..SecFlags::default()
        };
        let mut data = Section::new(".data", sharc_obj::Width::W32, alloc);
        data.addr = 0xB_8000;
        data.data = vec![7, 8];
        data.size = 2;
        let o = Object {
            sections: vec![meta, data],
            ..Object::default()
        };
        let mut s = Sharc::new(450_000_000);
        let iop_before: Vec<u32> = s.core.iop_core.to_vec();
        assert_eq!(load_object(&mut s, &o), Ok(2));
        assert_eq!(s.side.mem.read(0xB_8000, Width::W32), Ok(7));
        assert_eq!(s.core.iop_core.to_vec(), iop_before, "IOP space touched");
    }
}
