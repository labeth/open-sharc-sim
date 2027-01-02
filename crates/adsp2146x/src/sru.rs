// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! DAI signal routing unit (SRU), DPI SRU2, DAI/DPI pin buffers and FLAG pins.
//! Routing tables: HWR A-124..A-154 (DAI groups A-F), A-209..A-221 (DPI groups A-C).
//! Default routing: the register reset values of HWR app. B (they encode figs. 10-13..10-15).
//!
//! Signal model (HWR 10-25 "Rules for SRU Connections"): every destination field selects one
//! source. A pin buffer DAI_PBnn drives the pin with DAI_PBnn_I while DAI_PBENnn_I = 1; the
//! pin's level is fed back as DAI_PBnn_O. Undriven pins read the board's level (default high:
//! DAI_PIN_STAT/DPI_PIN_STAT reset to all ones; DS: internal pull-ups).
//! Slow signals (GPIO, flags, timers, interrupts through the MISC buffers) are evaluated as
//! levels and changes are propagated to consumers. Bit and frame clocks of the audio blocks are
//! not toggled here: those blocks use [`Adsp2146x::sru_trace`] to find what drives their
//! clock, frame sync and data.

use crate::regs::{Blk, RO, STUB};
use crate::{Adsp2146x, CoreLink, Output, Port};

/// Source signals (`xxx_O`), shared numbering of both units.
#[allow(missing_docs)]
pub mod sig {
    pub const LOW: u16 = 0;
    pub const HIGH: u16 = 1;
    /// DAI_PB01_O .. DAI_PB20_O
    pub const DAI_PB1: u16 = 2;
    /// DPI_PB01_O .. DPI_PB14_O
    pub const DPI_PB1: u16 = DAI_PB1 + 20;
    /// SPORTn_CLK_O, n = 0..7
    pub const SP_CLK: u16 = DPI_PB1 + 14;
    pub const SP_FS: u16 = SP_CLK + 8;
    pub const SP_DA: u16 = SP_FS + 8;
    pub const SP_DB: u16 = SP_DA + 8;
    pub const SP_TDV: u16 = SP_DB + 8;
    pub const SP_CLK_PBEN: u16 = SP_TDV + 8;
    pub const SP_FS_PBEN: u16 = SP_CLK_PBEN + 8;
    pub const SP_DA_PBEN: u16 = SP_FS_PBEN + 8;
    pub const SP_DB_PBEN: u16 = SP_DA_PBEN + 8;
    pub const SP_TDV_PBEN: u16 = SP_DB_PBEN + 8;
    pub const DIR_CLK: u16 = SP_TDV_PBEN + 8;
    pub const DIR_TDMCLK: u16 = DIR_CLK + 1;
    pub const DIR_DAT: u16 = DIR_CLK + 2;
    pub const DIR_FS: u16 = DIR_CLK + 3;
    pub const DIT: u16 = DIR_CLK + 4;
    pub const DIT_BLKSTART: u16 = DIR_CLK + 5;
    pub const PDAP_STRB: u16 = DIR_CLK + 6;
    /// PCG_CLKA_O .. D
    pub const PCG_CLK: u16 = PDAP_STRB + 1;
    pub const PCG_FS: u16 = PCG_CLK + 4;
    pub const SRC_DAT_OP: u16 = PCG_FS + 4;
    pub const SRC_TDM_IP: u16 = SRC_DAT_OP + 4;
    /// MISCA0_O .. 5
    pub const MISCA: u16 = SRC_TDM_IP + 4;
    pub const TIMER0: u16 = MISCA + 6;
    pub const TIMER1: u16 = TIMER0 + 1;
    pub const UART0_TX: u16 = TIMER0 + 2;
    pub const SPI_MISO: u16 = TIMER0 + 3;
    pub const SPI_MOSI: u16 = SPI_MISO + 1;
    pub const SPI_CLK: u16 = SPI_MISO + 2;
    /// SPI_FLG0_O .. 3
    pub const SPI_FLG: u16 = SPI_MISO + 3;
    pub const SPIB_MISO: u16 = SPI_FLG + 4;
    pub const SPIB_MOSI: u16 = SPIB_MISO + 1;
    pub const SPIB_CLK: u16 = SPIB_MISO + 2;
    pub const SPIB_FLG: u16 = SPIB_MISO + 3;
    /// FLAG4_O .. FLAG15_O (index flag - 4)
    pub const FLAG_O: u16 = SPIB_FLG + 4;
    /// MISCB0_O .. 8
    pub const MISCB: u16 = FLAG_O + 12;
    pub const TIMER0_PBEN: u16 = MISCB + 9;
    pub const TIMER1_PBEN: u16 = TIMER0_PBEN + 1;
    pub const UART0_TX_PBEN: u16 = TIMER0_PBEN + 2;
    pub const SPI_MISO_PBEN: u16 = TIMER0_PBEN + 3;
    pub const SPI_MOSI_PBEN: u16 = SPI_MISO_PBEN + 1;
    pub const SPI_CLK_PBEN: u16 = SPI_MISO_PBEN + 2;
    pub const SPI_FLG_PBEN: u16 = SPI_MISO_PBEN + 3;
    pub const SPIB_MISO_PBEN: u16 = SPI_FLG_PBEN + 4;
    pub const SPIB_MOSI_PBEN: u16 = SPIB_MISO_PBEN + 1;
    pub const SPIB_CLK_PBEN: u16 = SPIB_MISO_PBEN + 2;
    pub const SPIB_FLG_PBEN: u16 = SPIB_MISO_PBEN + 3;
    pub const FLAG_PBEN: u16 = SPIB_FLG_PBEN + 4;
    pub const TWI_DATA_PBEN: u16 = FLAG_PBEN + 12;
    pub const TWI_CLK_PBEN: u16 = TWI_DATA_PBEN + 1;
    pub const N: u16 = TWI_CLK_PBEN + 1;
    /// reserved selection code
    pub const RSVD: u16 = u16::MAX;
}

/// Destination signals (`xxx_I`).
#[allow(missing_docs)]
pub mod dest {
    /// SPORTn_CLK_I
    pub const SP_CLK: u16 = 0;
    pub const SP_FS: u16 = SP_CLK + 8;
    pub const SP_DA: u16 = SP_FS + 8;
    pub const SP_DB: u16 = SP_DA + 8;
    pub const SRC_CLK_IP: u16 = SP_DB + 8;
    pub const SRC_CLK_OP: u16 = SRC_CLK_IP + 4;
    pub const SRC_FS_IP: u16 = SRC_CLK_OP + 4;
    pub const SRC_FS_OP: u16 = SRC_FS_IP + 4;
    pub const SRC_DAT_IP: u16 = SRC_FS_OP + 4;
    pub const SRC_TDM_OP: u16 = SRC_DAT_IP + 4;
    pub const IDP_CLK: u16 = SRC_TDM_OP + 4;
    pub const IDP_FS: u16 = IDP_CLK + 8;
    pub const IDP_DAT: u16 = IDP_FS + 8;
    pub const DIT_CLK: u16 = IDP_DAT + 8;
    pub const DIT_HFCLK: u16 = DIT_CLK + 1;
    pub const DIT_FS: u16 = DIT_CLK + 2;
    pub const DIT_DAT: u16 = DIT_CLK + 3;
    pub const DIT_EXT_SYNC: u16 = DIT_CLK + 4;
    pub const DIR: u16 = DIT_CLK + 5;
    pub const PCG_EXT: u16 = DIR + 1;
    pub const PCG_SYNC: u16 = PCG_EXT + 4;
    /// DAI_PB01_I ..
    pub const DAI_PB: u16 = PCG_SYNC + 4;
    pub const DAI_PBEN: u16 = DAI_PB + 20;
    /// MISCA0..5_I (0-3 are also DAI_INT_28..31)
    pub const MISCA: u16 = DAI_PBEN + 20;
    /// DAI_INT_22_I .. 27
    pub const DAI_INT22: u16 = MISCA + 6;
    pub const SPI_MOSI: u16 = DAI_INT22 + 6;
    pub const SPI_MISO: u16 = SPI_MOSI + 1;
    pub const SPI_DS: u16 = SPI_MOSI + 2;
    pub const SPI_CLK: u16 = SPI_MOSI + 3;
    pub const SPIB_MOSI: u16 = SPI_MOSI + 4;
    pub const SPIB_MISO: u16 = SPI_MOSI + 5;
    pub const SPIB_DS: u16 = SPI_MOSI + 6;
    pub const SPIB_CLK: u16 = SPI_MOSI + 7;
    pub const UART0_RX: u16 = SPI_MOSI + 8;
    pub const TWI_DATA: u16 = SPI_MOSI + 9;
    pub const TWI_CLK: u16 = SPI_MOSI + 10;
    pub const TIMER0: u16 = SPI_MOSI + 11;
    pub const TIMER1: u16 = SPI_MOSI + 12;
    /// FLAG4_I .. FLAG15_I
    pub const FLAG_I: u16 = TIMER1 + 1;
    /// MISCB0..8_I (also DPI_INT_05..13)
    pub const MISCB: u16 = FLAG_I + 12;
    pub const DPI_PB: u16 = MISCB + 9;
    pub const DPI_PBEN: u16 = DPI_PB + 14;
    /// reserved fields, kept as storage
    pub const RSVD: u16 = DPI_PBEN + 14;
    pub const N: u16 = RSVD + 1;
}

use dest as d;
use sig as s;

const PB: fn(u16) -> u16 = |n| s::DAI_PB1 + n - 1;
const DPB: fn(u16) -> u16 = |n| s::DPI_PB1 + n - 1;

/// Source tables per group: index = selection code.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Tables {
    ga: Vec<u16>,
    gb: Vec<u16>,
    gc: Vec<u16>,
    gd: Vec<u16>,
    ge: Vec<u16>,
    gf: Vec<u16>,
    pa: Vec<u16>,
    pb: Vec<u16>,
    pc: Vec<u16>,
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum G {
    A,
    B,
    C,
    D,
    E,
    F,
    PA,
    PB,
    PC,
}

// TRLC-LINKS: REQ-SIM-008
fn tables() -> Tables {
    let pins20: Vec<u16> = (1..=20).map(PB).collect();
    let pa = table_pa();
    Tables {
        ga: table_a(&pins20),
        gb: table_b(&pins20),
        gc: table_c(&pins20),
        gd: table_d(&pins20),
        ge: table_e(&pins20),
        gf: table_f(),
        pb: table_pb(&pa),
        pa,
        pc: table_pc(),
    }
}

// TRLC-LINKS: REQ-SIM-008
fn table_a(pins20: &[u16]) -> Vec<u16> {
    // table A-76
    let mut ga = pins20.to_vec();
    ga.extend((0..6).map(|n| s::SP_CLK + n));
    ga.extend([
        s::DIR_CLK,
        s::DIR_TDMCLK,
        s::PCG_CLK,
        s::PCG_CLK + 1,
        s::LOW,
        s::HIGH,
    ]);
    ga
}

// TRLC-LINKS: REQ-SIM-008
fn table_b(pins20: &[u16]) -> Vec<u16> {
    // table A-77
    let mut gb = pins20.to_vec();
    for n in 0..6 {
        gb.extend([s::SP_DA + n, s::SP_DB + n]);
    }
    gb.extend((0..4).map(|n| s::SRC_DAT_OP + n));
    gb.extend((0..4).map(|n| s::SRC_TDM_IP + n));
    gb.extend([s::DIR_DAT, s::RSVD, s::RSVD, s::RSVD]);
    gb.extend([
        s::SP_DA + 6,
        s::SP_DB + 6,
        s::SP_DA + 7,
        s::SP_DB + 7,
        s::DIT,
    ]);
    gb.resize(62, s::RSVD);
    gb.extend([s::LOW, s::HIGH]);
    gb
}

// TRLC-LINKS: REQ-SIM-008
fn table_c(pins20: &[u16]) -> Vec<u16> {
    // table A-78
    let mut gc = pins20.to_vec();
    gc.extend((0..6).map(|n| s::SP_FS + n));
    gc.extend([
        s::DIR_FS,
        s::RSVD,
        s::PCG_FS,
        s::PCG_FS + 1,
        s::LOW,
        s::HIGH,
    ]);
    gc
}

// TRLC-LINKS: REQ-SIM-008
/// Table A-79, the DAI pins and SPORT signals; the rest in [`table_d_rest`].
fn table_d(pins20: &[u16]) -> Vec<u16> {
    // table A-79 (0x51 printed as 1011001b, a typo: open question 14)
    let mut gd = vec![s::RSVD; 128];
    gd[..20].copy_from_slice(pins20);
    for n in 0..6u16 {
        gd[0x14 + 2 * n as usize] = s::SP_DA + n;
        gd[0x15 + 2 * n as usize] = s::SP_DB + n;
        gd[0x20 + n as usize] = s::SP_CLK + n;
        gd[0x26 + n as usize] = s::SP_FS + n;
    }
    table_d_rest(&mut gd);
    gd
}

// TRLC-LINKS: REQ-SIM-008
fn table_d_rest(gd: &mut [u16]) {
    gd[0x2C] = s::SP_DA + 6;
    gd[0x2D] = s::SP_DB + 6;
    gd[0x2E] = s::SP_DA + 7;
    gd[0x2F] = s::SP_DB + 7;
    gd[0x30] = s::PDAP_STRB;
    gd[0x31] = s::DIT_BLKSTART;
    gd[0x34] = s::SP_CLK + 6;
    gd[0x35] = s::SP_CLK + 7;
    gd[0x36] = s::SP_FS + 6;
    gd[0x37] = s::SP_FS + 7;
    gd[0x38] = s::PCG_CLK;
    gd[0x39] = s::PCG_CLK + 1;
    gd[0x3A] = s::PCG_FS;
    gd[0x3B] = s::PCG_FS + 1;
    for n in 0..4 {
        gd[0x3D + n as usize] = s::SRC_DAT_OP + n;
    }
    gd[0x41] = s::DIR_DAT;
    gd[0x42] = s::DIR_FS;
    gd[0x43] = s::DIR_CLK;
    gd[0x44] = s::DIR_TDMCLK;
    gd[0x45] = s::DIT;
    for n in 0..8 {
        gd[0x46 + n as usize] = s::SP_TDV + n;
    }
    gd[0x50] = s::PCG_CLK + 2;
    gd[0x51] = s::PCG_CLK + 3;
    gd[0x52] = s::PCG_FS + 2;
    gd[0x53] = s::PCG_FS + 3;
    gd[0x7E] = s::LOW;
    gd[0x7F] = s::HIGH;
}

// TRLC-LINKS: REQ-SIM-008
fn table_e(pins20: &[u16]) -> Vec<u16> {
    // table A-80
    let mut ge = pins20.to_vec();
    ge.extend((0..6).map(|n| s::SP_FS + n));
    ge.extend([
        s::DIT_BLKSTART,
        s::PCG_FS,
        s::PCG_CLK + 1,
        s::PCG_FS + 1,
        s::LOW,
        s::HIGH,
    ]);
    ge
}

// TRLC-LINKS: REQ-SIM-008
fn table_f() -> Vec<u16> {
    // table A-81
    let mut gf = vec![s::RSVD; 64];
    gf[0] = s::LOW;
    gf[1] = s::HIGH;
    for n in 0..6 {
        gf[2 + n as usize] = s::MISCA + n;
    }
    for n in 0..8u16 {
        let k = n as usize;
        gf[0x08 + 4 * k] = s::SP_CLK_PBEN + n;
        gf[0x09 + 4 * k] = s::SP_FS_PBEN + n;
        gf[0x0A + 4 * k] = s::SP_DA_PBEN + n;
        gf[0x0B + 4 * k] = s::SP_DB_PBEN + n;
        gf[0x28 + k] = s::SP_TDV_PBEN + n;
    }
    gf
}

// TRLC-LINKS: REQ-SIM-008
fn table_pa() -> Vec<u16> {
    // DPI table A-112
    let mut pa = vec![s::RSVD; 32];
    pa[0] = s::LOW;
    pa[1] = s::HIGH;
    for n in 1..=14 {
        pa[1 + n as usize] = DPB(n);
    }
    pa[0x10] = s::TIMER0;
    pa[0x11] = s::TIMER1;
    pa[0x13] = s::UART0_TX;
    pa
}

// TRLC-LINKS: REQ-SIM-008
fn table_pb(pa: &[u16]) -> Vec<u16> {
    // table A-113
    let mut pb = vec![s::RSVD; 64];
    pb[..0x14].copy_from_slice(&pa[..0x14]);
    pb[0x15] = s::SPI_MISO;
    pb[0x16] = s::SPI_MOSI;
    pb[0x17] = s::SPI_CLK;
    for n in 0..4 {
        pb[0x18 + n as usize] = s::SPI_FLG + n;
    }
    pb[0x1C] = s::SPIB_MISO;
    pb[0x1D] = s::SPIB_MOSI;
    pb[0x1E] = s::SPIB_CLK;
    for n in 0..4 {
        pb[0x1F + n as usize] = s::SPIB_FLG + n;
    }
    for n in 0..12 {
        pb[0x23 + n as usize] = s::FLAG_O + n;
    }
    pb[0x2F] = s::PCG_CLK + 2;
    pb[0x30] = s::PCG_CLK + 3;
    pb[0x31] = s::PCG_FS + 2;
    pb[0x32] = s::PCG_FS + 3;
    pb
}

// TRLC-LINKS: REQ-SIM-008
fn table_pc() -> Vec<u16> {
    // table A-114
    let mut pc = vec![s::RSVD; 64];
    pc[0] = s::LOW;
    pc[1] = s::HIGH;
    pc[2] = s::MISCB;
    pc[3] = s::MISCB + 1;
    pc[4] = s::MISCB + 2;
    pc[5] = s::TIMER0_PBEN;
    pc[6] = s::TIMER1_PBEN;
    pc[8] = s::UART0_TX_PBEN;
    pc[0xA] = s::SPI_MISO_PBEN;
    pc[0xB] = s::SPI_MOSI_PBEN;
    pc[0xC] = s::SPI_CLK_PBEN;
    for n in 0..4 {
        pc[0xD + n as usize] = s::SPI_FLG_PBEN + n;
    }
    pc[0x11] = s::SPIB_MISO_PBEN;
    pc[0x12] = s::SPIB_MOSI_PBEN;
    pc[0x13] = s::SPIB_CLK_PBEN;
    for n in 0..4 {
        pc[0x14 + n as usize] = s::SPIB_FLG_PBEN + n;
    }
    for n in 0..12 {
        pc[0x18 + n as usize] = s::FLAG_PBEN + n;
    }
    pc[0x24] = s::TWI_DATA_PBEN;
    pc[0x25] = s::TWI_CLK_PBEN;
    for n in 3..=8u16 {
        pc[0x26 + (n - 3) as usize] = s::MISCB + n;
    }
    pc
}

// register ids
const CLK0: u16 = 0;
const DAT0: u16 = 6;
const FS0: u16 = 13;
const PIN0: u16 = 18;
const MISCA_R: u16 = 23;
const MISCB_R: u16 = 24;
const PBEN0: u16 = 25;
const CLK_SHREG: u16 = 29;
const DAT_SHREG: u16 = 30;
const DAI_PIN_STAT: u16 = 31;
const IN2_0: u16 = 32;
const PIN2_0: u16 = 38;
const PBEN2_0: u16 = 41;
const DPI_PIN_STAT: u16 = 44;
const DAI_PIN_PULLUP: u16 = 45;
const NREG: usize = 46;

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Field {
    reg: u16,
    shift: u8,
    width: u8,
    g: G,
    dest: u16,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SruState {
    reg: Vec<usize>,
    fields: Vec<Field>,
    dest_field: Vec<i16>,
    tab: Option<Box<Tables>>,
    lvl: Vec<bool>,
    ext_dai: [Option<bool>; 21],
    ext_dpi: [bool; 15],
    pin_dai: [bool; 21],
    pin_dpi: [bool; 15],
    drv_dai: [bool; 21],
    drv_dpi: [bool; 15],
    /// last level delivered to consumers (None = never)
    dlast: Vec<Option<bool>>,
    watched: Vec<bool>,
    in_update: bool,
    /// FLAG pins: None = input, else driven level (from the core)
    flag_out: [Option<bool>; 16],
    flag_ext: [bool; 16],
    flag_pin: [bool; 16],
    flag_rep: [Option<bool>; 16],
    irq_pin: [bool; 3],
    /// Pins driven so far: FLAG0-3, then DAI 1-20 from [`DRIVEN_DAI`] and DPI 1-14 from
    /// [`DRIVEN_DPI`].
    driven: sim_board::driven::FirstTimes,
}

const DRIVEN_DAI: usize = 4;
const DRIVEN_DPI: usize = DRIVEN_DAI + 21;

impl SruState {
    // TRLC-LINKS: REQ-SIM-008
    fn table(&self, g: G) -> &[u16] {
        let t = self.tab.as_ref().unwrap();
        // in the order of G
        [
            &t.ga, &t.gb, &t.gc, &t.gd, &t.ge, &t.gf, &t.pa, &t.pb, &t.pc,
        ][g as usize]
    }
}

// TRLC-LINKS: REQ-SIM-008
fn build_fields() -> Vec<Field> {
    let mut f = Vec::new();
    add_rows(&mut f, (CLK0, 5, G::A), &CLK_ROWS);
    add_rows(&mut f, (DAT0, 6, G::B), &DAT_ROWS);
    add_rows(&mut f, (FS0, 5, G::C), &FS_ROWS);
    fields_dai_pins(&mut f);
    add_rows(&mut f, (IN2_0, 5, G::PA), &INPUT2_ROWS);
    fields_dpi_pins(&mut f);
    f
}

// TRLC-LINKS: REQ-SIM-008
/// A field of `width` bits at `shift` in register `reg`: destination `dest` selects from
/// group `g`.
fn add(f: &mut Vec<Field>, (reg, shift, width): (u16, u8, u8), (g, dest): (G, u16)) {
    f.push(Field {
        reg,
        shift,
        width,
        g,
        dest,
    })
}

/// Marks an unused slot of a row.
const NONE: u16 = u16::MAX;

/// Group A (5-bit): SRU_CLK0..5, figs A-61..A-66. SRU_CLK4 bits 14-10: no signal named (open
/// question 13): reserved, stored.
const CLK_ROWS: [[u16; 6]; 6] = [
    [
        d::SP_CLK,
        d::SP_CLK + 1,
        d::SP_CLK + 2,
        d::SP_CLK + 3,
        d::SP_CLK + 4,
        d::SP_CLK + 5,
    ],
    [
        d::SRC_CLK_IP,
        d::SRC_CLK_OP,
        d::SRC_CLK_IP + 1,
        d::SRC_CLK_OP + 1,
        d::SRC_CLK_IP + 2,
        d::SRC_CLK_OP + 2,
    ],
    [
        d::SRC_CLK_IP + 3,
        d::SRC_CLK_OP + 3,
        d::DIT_CLK,
        d::IDP_CLK,
        d::IDP_CLK + 1,
        d::IDP_CLK + 2,
    ],
    [
        d::IDP_CLK + 3,
        d::IDP_CLK + 4,
        d::IDP_CLK + 5,
        d::IDP_CLK + 6,
        d::IDP_CLK + 7,
        d::DIT_HFCLK,
    ],
    [
        d::PCG_EXT,
        d::PCG_EXT + 1,
        d::RSVD,
        d::DIT_EXT_SYNC,
        d::PCG_SYNC,
        d::PCG_SYNC + 1,
    ],
    [
        d::SP_CLK + 6,
        d::SP_CLK + 7,
        d::PCG_SYNC + 2,
        d::PCG_SYNC + 3,
        d::PCG_EXT + 2,
        d::PCG_EXT + 3,
    ],
];

/// Group B (6-bit): SRU_DAT0..6, figs A-67..A-73.
const DAT_ROWS: [[u16; 5]; 7] = [
    [d::SP_DA, d::SP_DB, d::SP_DA + 1, d::SP_DB + 1, d::SP_DA + 2],
    [
        d::SP_DB + 2,
        d::SP_DA + 3,
        d::SP_DB + 3,
        d::SP_DA + 4,
        d::SP_DB + 4,
    ],
    [
        d::SP_DA + 5,
        d::SP_DB + 5,
        d::SRC_DAT_IP,
        d::SRC_DAT_IP + 1,
        d::SRC_DAT_IP + 2,
    ],
    [
        d::SRC_DAT_IP + 3,
        d::SRC_TDM_OP,
        d::SRC_TDM_OP + 1,
        d::SRC_TDM_OP + 2,
        d::SRC_TDM_OP + 3,
    ],
    [
        d::DIT_DAT,
        d::IDP_DAT,
        d::IDP_DAT + 1,
        d::IDP_DAT + 2,
        d::IDP_DAT + 3,
    ],
    [
        d::IDP_DAT + 4,
        d::IDP_DAT + 5,
        d::IDP_DAT + 6,
        d::IDP_DAT + 7,
        d::DIR,
    ],
    [d::SP_DA + 6, d::SP_DB + 6, d::SP_DA + 7, d::SP_DB + 7, NONE],
];

/// Group C (5-bit): SRU_FS0..4, figs A-74..A-78.
const FS_ROWS: [[u16; 6]; 5] = [
    [
        d::SP_FS,
        d::SP_FS + 1,
        d::SP_FS + 2,
        d::SP_FS + 3,
        d::SP_FS + 4,
        d::SP_FS + 5,
    ],
    [
        d::SRC_FS_IP,
        d::SRC_FS_OP,
        d::SRC_FS_IP + 1,
        d::SRC_FS_OP + 1,
        d::SRC_FS_IP + 2,
        d::SRC_FS_OP + 2,
    ],
    [
        d::SRC_FS_IP + 3,
        d::SRC_FS_OP + 3,
        d::DIT_FS,
        d::IDP_FS,
        d::IDP_FS + 1,
        d::IDP_FS + 2,
    ],
    [
        d::IDP_FS + 3,
        d::IDP_FS + 4,
        d::IDP_FS + 5,
        d::IDP_FS + 6,
        d::IDP_FS + 7,
        NONE,
    ],
    [d::SP_FS + 6, d::SP_FS + 7, NONE, NONE, NONE, NONE],
];

/// DPI group A (5-bit): SRU2_INPUT0..5, figs A-119..A-124 (open question 12).
const INPUT2_ROWS: [[u16; 6]; 6] = [
    [
        d::SPI_MOSI,
        d::SPI_MISO,
        d::SPI_DS,
        d::SPI_CLK,
        d::SPIB_MOSI,
        d::SPIB_MISO,
    ],
    [
        d::SPIB_DS,
        d::SPIB_CLK,
        d::UART0_RX,
        d::RSVD,
        d::TWI_DATA,
        d::TWI_CLK,
    ],
    [
        d::TIMER0,
        d::TIMER1,
        d::RSVD,
        d::FLAG_I,
        d::FLAG_I + 1,
        d::FLAG_I + 2,
    ],
    [
        d::FLAG_I + 3,
        d::FLAG_I + 4,
        d::FLAG_I + 5,
        d::FLAG_I + 6,
        d::FLAG_I + 7,
        d::FLAG_I + 8,
    ],
    [
        d::FLAG_I + 9,
        d::FLAG_I + 10,
        d::FLAG_I + 11,
        d::MISCB,
        d::MISCB + 1,
        d::MISCB + 2,
    ],
    [
        d::MISCB + 3,
        d::MISCB + 4,
        d::MISCB + 5,
        d::MISCB + 6,
        d::MISCB + 7,
        d::MISCB + 8,
    ],
];

// TRLC-LINKS: REQ-SIM-008
/// The fields of consecutive registers from `reg0`, one row per register: slot k of a row
/// is `width` bits at `k x width`.
fn add_rows<const N: usize>(f: &mut Vec<Field>, (reg0, width, g): (u16, u8, G), rows: &[[u16; N]]) {
    for (r, row) in rows.iter().enumerate() {
        for (k, &de) in row.iter().enumerate().filter(|e| *e.1 != NONE) {
            add(f, (reg0 + r as u16, width * k as u8, width), (g, de));
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
fn fields_dai_pins(f: &mut Vec<Field>) {
    // group D (7-bit): SRU_PIN0..4, figs A-79..A-83
    for p in 0..20u16 {
        add(
            f,
            (PIN0 + p / 4, 7 * (p % 4) as u8, 7),
            (G::D, d::DAI_PB + p),
        );
    }
    // group E (5-bit): SRU_EXT_MISCA/B, figs A-84, A-85
    for n in 0..6u16 {
        add(f, (MISCA_R, 5 * n as u8, 5), (G::E, d::MISCA + n));
    }
    for n in 0..6u16 {
        add(f, (MISCB_R, 5 * n as u8, 5), (G::E, d::DAI_INT22 + n));
    }
    // group F (6-bit): SRU_PBEN0..3, figs A-86..A-89
    for p in 0..20u16 {
        add(
            f,
            (PBEN0 + p / 5, 6 * (p % 5) as u8, 6),
            (G::F, d::DAI_PBEN + p),
        );
    }
}

// TRLC-LINKS: REQ-SIM-008
fn fields_dpi_pins(f: &mut Vec<Field>) {
    // DPI group B (6-bit): SRU2_PIN0..2; group C: SRU2_PBEN0..2
    for p in 0..14u16 {
        add(
            f,
            (PIN2_0 + p / 5, 6 * (p % 5) as u8, 6),
            (G::PB, d::DPI_PB + p),
        );
    }
    for p in 0..14u16 {
        add(
            f,
            (PBEN2_0 + p / 5, 6 * (p % 5) as u8, 6),
            (G::PC, d::DPI_PBEN + p),
        );
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The bits of register `reg` that select a source.
fn field_mask(fields: &[Field], reg: u16) -> u32 {
    fields
        .iter()
        .filter(|f| f.reg == reg)
        .fold(0, |m, f| m | (((1u32 << f.width) - 1) << f.shift))
}

/// A register: id, address, name, reset value, write mask beyond its fields, flags.
type RegSpec = (u16, u32, String, u32, u32, u8);

// TRLC-LINKS: REQ-SIM-008
/// Registers `id0..` at `addr0..` named `prefix0..` with reset values `rsts`.
fn reg_bank(v: &mut Vec<RegSpec>, (id0, addr0, prefix): (u16, u32, &str), rsts: &[u32]) {
    for (i, &rst) in rsts.iter().enumerate() {
        v.push((
            id0 + i as u16,
            addr0 + i as u32,
            format!("{prefix}{i}"),
            rst,
            0,
            0,
        ));
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The registers in creation order; reset values: HWR app. B.
fn sru_reg_specs() -> Vec<RegSpec> {
    let mut v = Vec::new();
    let clk = [
        0x252630C2, 0x3DEF7BDE, 0x3DEF7BDE, 0x3DEF7BDE, 0x3DEF7BDE, 0x3DEF7BDE,
    ];
    reg_bank(&mut v, (CLK0, 0x2430, "SRU_CLK"), &clk);
    let dat = [0x08144040, 0x0F38B289, 0x00000450, 0, 0, 0, 0x00FBEFBE];
    reg_bank(&mut v, (DAT0, 0x2440, "SRU_DAT"), &dat);
    let fs = [0x2736B4E3, 0x3DEF7BDE, 0x3DEF7BDE, 0x01EF7BDE, 0x000003DE];
    reg_bank(&mut v, (FS0, 0x2450, "SRU_FS"), &fs);
    let pin = [0x04C80A94, 0x04E84B96, 0x03668C98, 0x03A714A3, 0x05694F9E];
    reg_bank(&mut v, (PIN0, 0x2460, "SRU_PIN"), &pin);
    // SRU_PIN4 bits 29/28: DAI_PB20/PB19 inversion (HWR 10-30)
    v.last_mut().unwrap().4 = 0x3000_0000;
    // SRU_EXT_MISCA bits 31/30: INV_MISCA5/4 (HWR 10-31)
    let misca = 0x3DEF7BDE;
    v.push((
        MISCA_R,
        0x2470,
        "SRU_EXT_MISCA".into(),
        misca,
        0xC000_0000,
        0,
    ));
    v.push((MISCB_R, 0x2471, "SRU_EXT_MISCB".into(), 0x3DEF7BDE, 0, 0));
    let pben = [0x0E2482CA, 0x1348D30F, 0x1A5545D6, 0x1D71F79B];
    reg_bank(&mut v, (PBEN0, 0x2478, "SRU_PBEN"), &pben);
    sru_dpi_reg_specs(&mut v);
    v
}

// TRLC-LINKS: REQ-SIM-008
/// The rest: the shift register and pin status registers and SRU2 (DPI).
fn sru_dpi_reg_specs(v: &mut Vec<RegSpec>) {
    // groups H and I (shift register) exist on ADSP-2147x only (HWR A-151): storage
    v.push((
        CLK_SHREG,
        0x24F1,
        "SRU_CLK_SHREG".into(),
        0x272,
        0x3FF,
        STUB,
    ));
    v.push((DAT_SHREG, 0x24F2, "SRU_DAT_SHREG".into(), 0x12, 0x1F, STUB));
    v.push((
        DAI_PIN_STAT,
        0x24B9,
        "DAI_PIN_STAT".into(),
        0x000F_FFFF,
        0,
        RO,
    ));
    reg_bank(
        v,
        (IN2_0, 0x1C00, "SRU2_INPUT"),
        &[0x00021462, 0x1AC02C00, 0, 0, 0, 0],
    );
    reg_bank(
        v,
        (PIN2_0, 0x1C10, "SRU2_PIN"),
        &[0x18017556, 0x004DB699, 0x00450000],
    );
    reg_bank(
        v,
        (PBEN2_0, 0x1C20, "SRU2_PBEN"),
        &[0x0D00C28B, 0x002103CE, 0x00185964],
    );
    v.push((DPI_PIN_STAT, 0x1C31, "DPI_PIN_STAT".into(), 0x3FFF, 0, RO));
}

/// Destinations with a polarity bit (destination, register, bit): SRU_PIN4 bits 28/29 invert
/// the pin buffers DAI_PB19_I/PB20_I (HWR 10-30); INV_MISCA4/5: SRU_EXT_MISCA bits 30/31 (HWR
/// 10-31).
const INVERSIONS: [(u16, u16, u32); 4] = [
    (d::DAI_PB + 18, PIN0 + 4, 28),
    (d::DAI_PB + 19, PIN0 + 4, 29),
    (d::MISCA + 4, MISCA_R, 30),
    (d::MISCA + 5, MISCA_R, 31),
];

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sru_init(&mut self) {
        let fields = build_fields();
        let mut dest_field = vec![-1i16; d::N as usize];
        for (i, f) in fields.iter().enumerate() {
            if f.dest != d::RSVD {
                dest_field[f.dest as usize] = i as i16;
            }
        }
        let mut reg = vec![0usize; NREG];
        if self.spec().periph.has_dai_pin_pullup {
            reg[DAI_PIN_PULLUP as usize] = self.r.add(
                (0x247d, "DAI_PIN_PULLUP"),
                (0xfffff, 0xfffff, 0, 0),
                (Blk::Sru, DAI_PIN_PULLUP, 0),
            );
        }
        for (id, addr, name, rst, wm, fl) in sru_reg_specs() {
            let wm = field_mask(&fields, id) | wm;
            reg[id as usize] = self
                .r
                .add((addr, name), (rst, wm, 0, fl), (Blk::Sru, id, 0));
        }
        let st = &mut self.sru;
        st.reg = reg;
        st.fields = fields;
        st.dest_field = dest_field;
        st.tab = Some(Box::new(tables()));
        self.sru_init_levels();
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sru_init_levels(&mut self) {
        let st = &mut self.sru;
        st.lvl = vec![false; s::N as usize];
        st.dlast = vec![Some(false); d::N as usize];
        st.watched = vec![false; d::N as usize];
        for x in [d::SPI_DS, d::SPIB_DS] {
            st.watched[x as usize] = true;
        }
        for x in (d::MISCA..d::DAI_INT22 + 6).chain(d::FLAG_I..d::MISCB + 9) {
            st.watched[x as usize] = true;
        }
        st.ext_dai = [None; 21];
        st.ext_dpi = [true; 15];
        st.pin_dai = [true; 21];
        st.pin_dpi = [true; 15];
        st.flag_ext = [true; 16];
        st.flag_pin = [true; 16];
        st.irq_pin = [true; 3];
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Marks a destination as consumed by a block (change notifications).
    pub(crate) fn sru_watch(&mut self, de: u16) {
        self.sru.watched[de as usize] = true;
        self.sru.dlast[de as usize] = None;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sru_reg(&self, id: u16) -> u32 {
        self.r.v(self.sru.reg[id as usize])
    }

    // TRLC-LINKS: REQ-SIM-008
    fn field_val(&self, fi: usize) -> usize {
        let f = self.sru.fields[fi];
        ((self.sru_reg(f.reg) >> f.shift) & ((1 << f.width) - 1)) as usize
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The source a destination field selects (reserved codes read as LOW, open question 15).
    pub fn sru_dest_source(&self, de: u16) -> u16 {
        let fi = self.sru.dest_field[de as usize];
        if fi < 0 {
            return s::LOW;
        }
        let f = self.sru.fields[fi as usize];
        let sg = self.sru.table(f.g)[self.field_val(fi as usize)];
        if sg == s::RSVD {
            s::LOW
        } else {
            sg
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dest_level_d(&self, de: u16, depth: u32) -> bool {
        let l = self.sig_level_d(self.sru_dest_source(de), depth + 1);
        let inverted = INVERSIONS
            .iter()
            .any(|&(x, r, b)| x == de && self.sru_reg(r) >> b & 1 != 0);
        l != inverted
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pin_level_d(&self, port: Port, pin: u16, depth: u32) -> bool {
        let (en, pb) = match port {
            Port::Dai => (d::DAI_PBEN + pin - 1, d::DAI_PB + pin - 1),
            Port::Dpi => (d::DPI_PBEN + pin - 1, d::DPI_PB + pin - 1),
        };
        if depth < 16 && self.dest_level_d(en, depth) {
            return self.dest_level_d(pb, depth);
        }
        match port {
            // 2137x HWR appendix A: an external driver overrides the pull-up.
            // Treat an undriven pin with no pull-up as low.
            Port::Dai => self.sru.ext_dai[pin as usize].unwrap_or_else(|| {
                !self.spec().periph.has_dai_pin_pullup
                    || self.r.v(self.sru.reg[DAI_PIN_PULLUP as usize]) & (1 << (pin - 1)) != 0
            }),
            Port::Dpi => self.sru.ext_dpi[pin as usize],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sig_level_d(&self, sg: u16, depth: u32) -> bool {
        match sg {
            s::LOW => false,
            s::HIGH => true,
            _ if depth > 16 => false,
            _ => self.routed_level_d(sg, depth),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A pin, or a MISCA/MISCB buffer, followed to its driver; other signals' own level.
    fn routed_level_d(&self, sg: u16, depth: u32) -> bool {
        if (s::DAI_PB1..s::DAI_PB1 + 20).contains(&sg) {
            return self.pin_level_d(Port::Dai, sg - s::DAI_PB1 + 1, depth);
        }
        if (s::DPI_PB1..s::DPI_PB1 + 14).contains(&sg) {
            return self.pin_level_d(Port::Dpi, sg - s::DPI_PB1 + 1, depth);
        }
        if (s::MISCA..s::MISCA + 6).contains(&sg) {
            return self.dest_level_d(d::MISCA + sg - s::MISCA, depth);
        }
        if (s::MISCB..s::MISCB + 9).contains(&sg) {
            return self.dest_level_d(d::MISCB + sg - s::MISCB, depth);
        }
        self.sru.lvl[sg as usize]
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn sru_sig_level(&self, sg: u16) -> bool {
        self.sig_level_d(sg, 0)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn sru_dest_level(&self, de: u16) -> bool {
        self.dest_level_d(de, 0)
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Pin buffer enabled.
    pub fn sru_pin_driven(&self, port: Port, pin: u16) -> bool {
        let base = if port == Port::Dai {
            d::DAI_PBEN
        } else {
            d::DPI_PBEN
        };
        self.dest_level_d(base + pin - 1, 0)
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Internal signal driving a pin now, or None if the buffer is off.
    pub fn sru_pin_source(&self, port: Port, pin: u16) -> Option<u16> {
        if !self.sru_pin_driven(port, pin) {
            return None;
        }
        let base = if port == Port::Dai {
            d::DAI_PB
        } else {
            d::DPI_PB
        };
        Some(self.sru_dest_source(base + pin - 1))
    }

    // TRLC-LINKS: REQ-SIM-041
    /// Follows pin buffers and MISCA buffers to the signal that drives a destination: an
    /// internal source, or `DAI_PB1+n` / `DPI_PB1+n` if the pin is driven from outside.
    pub fn sru_trace(&self, de: u16) -> u16 {
        let mut sg = self.sru_dest_source(de);
        for _ in 0..16 {
            let (port, pin) = if (s::DAI_PB1..s::DAI_PB1 + 20).contains(&sg) {
                (Port::Dai, sg - s::DAI_PB1 + 1)
            } else if (s::DPI_PB1..s::DPI_PB1 + 14).contains(&sg) {
                (Port::Dpi, sg - s::DPI_PB1 + 1)
            } else if (s::MISCA..s::MISCA + 6).contains(&sg) {
                sg = self.sru_dest_source(d::MISCA + sg - s::MISCA);
                continue;
            } else {
                return sg;
            };
            match self.sru_pin_source(port, pin) {
                None => return sg,
                Some(x) => sg = x,
            }
        }
        sg
    }

    // ---- change propagation ----

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sru_update(&mut self, link: &mut dyn CoreLink) {
        if self.sru.in_update {
            return;
        }
        self.sru.in_update = true;
        for _pass in 0..4 {
            let dests = self.sru_dests_update(link);
            let pins = self.sru_pins_update();
            self.flags_update(link);
            if !dests && !pins {
                break;
            }
        }
        self.sru.in_update = false;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Consumed destinations that changed level are delivered; true if any did.
    fn sru_dests_update(&mut self, link: &mut dyn CoreLink) -> bool {
        let mut changed = false;
        for de in 0..d::N {
            if !self.sru.watched[de as usize] {
                continue;
            }
            let l = self.dest_level_d(de, 0);
            if Some(l) == self.sru.dlast[de as usize] {
                continue;
            }
            self.sru.dlast[de as usize] = Some(l);
            changed = true;
            self.sru_dest_changed(de, l, link);
        }
        changed
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Pin levels and drive: changes are output; true if a level changed.
    fn sru_pins_update(&mut self) -> bool {
        let mut changed = false;
        for (port, n) in [(Port::Dai, 20u16), (Port::Dpi, 14)] {
            for p in 1..=n {
                changed |= self.sru_pin_update(port, p);
            }
        }
        changed
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sru_pin_update(&mut self, port: Port, p: u16) -> bool {
        let l = self.pin_level_d(port, p, 0);
        let drv = self.sru_pin_driven(port, p);
        let (pl, pd) = match port {
            Port::Dai => (
                &mut self.sru.pin_dai[p as usize],
                &mut self.sru.drv_dai[p as usize],
            ),
            Port::Dpi => (
                &mut self.sru.pin_dpi[p as usize],
                &mut self.sru.drv_dpi[p as usize],
            ),
        };
        let level_changed = *pl != l;
        let drv_changed = *pd != drv;
        if drv {
            let base = match port {
                Port::Dai => DRIVEN_DAI,
                Port::Dpi => DRIVEN_DPI,
            };
            self.sru.driven.note(base + p as usize, self.now, 0);
        }
        *pl = l;
        *pd = drv;
        if (level_changed && drv) || drv_changed {
            let at = self.now;
            self.out.push(Output::Pin {
                at,
                port,
                pin: p as u8,
                level: drv.then_some(l),
            });
        }
        level_changed
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A consumed destination changed level.
    fn sru_dest_changed(&mut self, de: u16, l: bool, link: &mut dyn CoreLink) {
        match de {
            d::SPI_DS => self.spi_ds_change(0, l, link),
            d::SPIB_DS => self.spi_ds_change(1, l, link),
            d::TIMER0 => self.tmr_input(0, l, link),
            d::TIMER1 => self.tmr_input(1, l, link),
            _ => self.sru_irq_dest_changed(de, l, link),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAI interrupts: MISCA0-3_I = DAI_INT_28..31, DAI_INT_22..27 (HWR A-146); DPI misc
    /// interrupts: MISCB0-8_I = DPI_INT_05..13 (HWR 10-28, table 2-2).
    fn sru_irq_dest_changed(&mut self, de: u16, l: bool, link: &mut dyn CoreLink) {
        if (d::MISCA..d::MISCA + 4).contains(&de) {
            self.dai_irq_event(28 + (de - d::MISCA) as u32, l, link)
        } else if (d::DAI_INT22..d::DAI_INT22 + 6).contains(&de) {
            self.dai_irq_event(22 + (de - d::DAI_INT22) as u32, l, link)
        } else if (d::MISCB..d::MISCB + 9).contains(&de) {
            self.dpi_irq_event(5 + (de - d::MISCB) as u32, l, link)
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// An internal source changed level.
    pub(crate) fn sru_set(&mut self, sg: u16, level: bool, link: &mut dyn CoreLink) {
        if self.sru.lvl[sg as usize] == level {
            return;
        }
        self.sru.lvl[sg as usize] = level;
        self.sru_update(link);
    }

    // ---- FLAG pins (FLAG0-3 dedicated; FLAG4-15 through SRU2, DS pin list) ----

    // TRLC-LINKS: REQ-SIM-008
    fn flag_level(&self, n: usize) -> bool {
        if n < 4 {
            return self.sru.flag_out[n].unwrap_or(self.sru.flag_ext[n]);
        }
        self.dest_level_d(d::FLAG_I + n as u16 - 4, 0)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn flags_update(&mut self, link: &mut dyn CoreLink) {
        let mut core_view = 0u16;
        for n in 0..16 {
            let l = if n < 4 {
                self.flag_level(n)
            } else {
                self.sru.flag_out[n].unwrap_or(self.flag_level(n))
            };
            self.sru.flag_pin[n] = l;
            core_view |= (l as u16) << n;
            self.flag_report(n);
        }
        // the core reads input pins through FLAGS (PGR table A-5)
        link.flag_pins(core_view);
        self.irq_pins_update(link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Observers see FLAG output changes only.
    fn flag_report(&mut self, n: usize) {
        let rep = self.sru.flag_out[n];
        if rep == self.sru.flag_rep[n] {
            return;
        }
        self.sru.flag_rep[n] = rep;
        if let Some(level) = rep {
            let at = self.now;
            if n < 4 {
                self.sru.driven.note(n, at, 0);
            }
            self.out.push(Output::Flag {
                at,
                n: n as u8,
                level,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IRQ2-0 on FLAG2-0 when SYSCTL.IRQxEN (HWR A-6 bits 16-18).
    fn irq_pins_update(&mut self, link: &mut dyn CoreLink) {
        let sc = link.sysctl();
        for n in (0..3).filter(|n| sc >> (16 + n) & 1 != 0) {
            let l = self.sru.flag_ext[n];
            if l != self.sru.irq_pin[n] {
                self.sru.irq_pin[n] = l;
                link.irq_pin(n as u8, l);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The core drives FLAGn (`None`: FLGnO = 0, input).
    pub fn flag_out(&mut self, n: u8, level: Option<bool>, link: &mut dyn CoreLink) {
        let n = n as usize & 15;
        self.now = link.now();
        self.sru.flag_out[n] = level;
        if n >= 4 {
            // the FLAGn_O / FLAGn_PBEN_O sources of SRU2 groups B/C
            self.sru.lvl[(s::FLAG_O + n as u16 - 4) as usize] = level == Some(true);
            self.sru.lvl[(s::FLAG_PBEN + n as u16 - 4) as usize] = level.is_some();
        }
        self.sru_update(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FLAGn pin level as the core's FLAGS register reads it.
    pub fn flag_in(&self, n: u8) -> bool {
        self.flag_level(n as usize & 15)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// External drive of a dedicated FLAG0-3 pin (FLAG4-15 are not pins: drive the DPI pin).
    pub fn set_flag_pin(&mut self, n: u8, level: bool, link: &mut dyn CoreLink) {
        self.now = link.now();
        if n < 4 {
            self.sru.flag_ext[n as usize] = level;
        } else {
            self.info(format!(
                "FLAG{n} is not a pin (route it through SRU2 to a DPI pin)"
            ));
        }
        self.sru_update(link);
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The FLAG, DAI and DPI pins the chip has driven so far. FLAG4-15 have no pins of their own:
    /// they show as the DPI pin they are routed to.
    pub fn driven_pins(&self) -> Vec<sim_board::driven::DrivenPin> {
        let flags = (0..4).map(|n| (n, format!("FLAG{n}"), "core flag"));
        let dai = (1..=20).map(|n| (DRIVEN_DAI + n, format!("DAI{n}"), "signal routing unit"));
        let dpi = (1..=14).map(|n| (DRIVEN_DPI + n, format!("DPI{n}"), "signal routing unit"));
        flags
            .chain(dai)
            .chain(dpi)
            .filter_map(|(k, pin, by)| {
                Some(sim_board::driven::DrivenPin {
                    pin,
                    at: self.sru.driven.get(k)?.0,
                    by: by.to_string(),
                    fight: None,
                })
            })
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Current FLAG pin level.
    pub fn flag_pin(&self, n: u8) -> bool {
        self.sru.flag_pin[n as usize & 15]
    }

    // TRLC-LINKS: REQ-SIM-008
    /// External drive of a DAI (1..=20) or DPI (1..=14) pin.
    pub fn set_pin(&mut self, (port, pin): (Port, u8), level: bool, link: &mut dyn CoreLink) {
        self.now = link.now();
        match port {
            Port::Dai if (1..=20).contains(&pin) => self.sru.ext_dai[pin as usize] = Some(level),
            Port::Dpi if (1..=14).contains(&pin) => self.sru.ext_dpi[pin as usize] = level,
            _ => return,
        }
        self.sru_update(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Current level of a DAI/DPI pin.
    pub fn pin(&self, port: Port, pin: u8) -> bool {
        let max = if port == Port::Dai { 20 } else { 14 };
        (1..=max).contains(&pin) && self.pin_level_d(port, pin as u16, 0)
    }

    // ---- registers ----

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sru_read(&mut self, i: usize) -> Option<u32> {
        match self.r.regs[i].id {
            // HWR A-154: bit n = DAI_PB(n+1)
            DAI_PIN_STAT => Some((1..=20).fold(0, |v, p| {
                v | (self.pin_level_d(Port::Dai, p, 0) as u32) << (p - 1)
            })),
            // HWR A-221
            DPI_PIN_STAT => Some((1..=14).fold(0, |v, p| {
                v | (self.pin_level_d(Port::Dpi, p, 0) as u32) << (p - 1)
            })),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sru_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        if self.r.regs[i].flags & RO != 0 {
            return false;
        }
        self.r.store(i, v);
        let id = self.r.regs[i].id;
        let mut bad = Vec::new();
        for (fi, f) in self.sru.fields.iter().enumerate() {
            if f.reg == id && self.sru.table(f.g)[self.field_val(fi)] == s::RSVD {
                bad.push((f.shift, self.field_val(fi)));
            }
        }
        for (sh, val) in bad {
            let m = format!(
                "{} field at bit {sh} = {val:#x} is a reserved source code (reads as LOW)",
                self.r.regs[i].name
            );
            self.unimpl(m);
        }
        self.sru_update(link);
        // routing decides which clocks the audio blocks follow
        self.clock_tree_changed(link);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sru_reset(&mut self, link: &mut dyn CoreLink) {
        self.sru.lvl.iter_mut().for_each(|l| *l = false);
        for de in 0..d::N as usize {
            self.sru.dlast[de] = if self.sru.watched[de] {
                None
            } else {
                Some(false)
            };
        }
        self.sru.flag_out = [None; 16];
        self.sru.flag_rep = [None; 16];
        self.sru_update(link);
    }
}
