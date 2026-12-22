// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ system hooks of [`Sharc`] (a child module of `exec`): the system MMRs of SEC0 and
//! DMC0 (byte addresses, HWR tables A-85 and A-56), the SECI request of the SEC to the core
//! (PRM 4-75 "Core Interface to SEC"), and the ILAD interrupt (PRM table 6-12). Called only on
//! a SHARC+ core. Also the core MMR CMMR_SYSCTL (PRM table 30-8).

use super::*;
use crate::plus::dmc::DMC0_REGS;
use crate::plus::sec::SEC0_REGS;
use crate::regs::sysctl_plus;

/// Bytes of each modelled register block.
const BLOCK: u32 = 0x1000;

impl Sharc {
    // TRLC-LINKS: REQ-SIM-105
    // ENGMODEL-LINKS: EVT-SEC-SOURCE
    /// A system event source asserts its SEC input (a peripheral interrupt of the board, HWR
    /// table 6-5 source IDs): it becomes pending when SEC_SCTL[sid].SEN enables it. No effect on
    /// an ADSP-2146x core.
    pub fn sec_assert(&mut self, sid: usize) {
        if let Some(ps) = self.plus.as_mut() {
            ps.sec.assert_source(sid, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The SEC's request reaches the core: SECI is latched while the request is asserted and
    /// SECI is neither latched nor in service ("SECI is not stored in IRPTL if already in an
    /// SEC ISR", PRM table 4-48 note 1; self-nesting, MODE2.SNEN, is not modelled).
    pub(super) fn plus_sec_input(&mut self) {
        let req = self.plus.as_ref().is_some_and(|ps| ps.sec.request);
        let c = &mut self.core;
        if req && !c.latched(ivt::SECI) && !c.in_service(ivt::SECI) {
            c.raise(ivt::SECI);
        }
    }

    // TRLC-LINKS: REQ-SIM-106
    /// Raise the illegal address space interrupt ILADI (PRM table 4-46 number 8, table 6-12).
    pub(super) fn raise_ilad(&mut self) {
        self.core.raise(ivt::ILADI);
    }

    // TRLC-LINKS: REQ-SIM-105
    /// SHDBG_SECI_ID (PRM table 32-34): the SID of the current SEC interrupt; a write is the
    /// acknowledge.
    pub(super) fn seci_id(&mut self, write: bool) -> u32 {
        let Some(ps) = self.plus.as_mut() else {
            return 0;
        };
        if write {
            ps.sec.acknowledge();
        }
        ps.sec.csid()
    }

    // TRLC-LINKS: REQ-SIM-104, REQ-SIM-105
    /// A 32-bit read of system MMR byte address `a`: SEC0 and DMC0 registers; others read 0
    /// (reported). Waits `mmr_read` cycles.
    pub(super) fn smmr_read(&mut self, a: u32) -> u32 {
        self.charge_mmr(false);
        let ps = self.plus.as_ref();
        let v = match (a.wrapping_sub(SEC0_REGS), a.wrapping_sub(DMC0_REGS)) {
            (o, _) if o < BLOCK => ps.and_then(|p| p.sec.read(o)),
            (_, o) if o < BLOCK => ps.and_then(|p| p.dmc.read(o)),
            _ => None,
        };
        v.unwrap_or_else(|| {
            self.side
                .report(format!("system MMR read at {a:#x}: not modelled (reads 0)"));
            0
        })
    }

    // TRLC-LINKS: REQ-SIM-104, REQ-SIM-105
    /// A 32-bit write of system MMR byte address `a` (others ignored, reported). Waits
    /// `mmr_write` cycles (posted).
    pub(super) fn smmr_write(&mut self, a: u32, v: u32) {
        self.charge_mmr(true);
        let now = self.side.now();
        let done = self.plus.as_mut().is_some_and(|ps| {
            match (a.wrapping_sub(SEC0_REGS), a.wrapping_sub(DMC0_REGS)) {
                (o, _) if o < BLOCK => ps.sec.write(o, v),
                (_, o) if o < BLOCK => ps.dmc.write(o, v, now),
                _ => false,
            }
        });
        if !done {
            self.side.report(format!(
                "system MMR write at {a:#x}: not modelled (ignored)"
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
    /// A move to or from CMMR_SYSCTL (PRM table 30-8), whose address and post-modify are `at`:
    /// 32 bits of the explicit register. A read returns the last value written.
    pub(super) fn sysctl_move(
        &mut self,
        pm: &PlusMove,
        at: (u32, Option<(usize, u32)>),
        out: &mut MoveOut,
    ) {
        if pm.ex {
            if pm.mv.write {
                let v = self.store32(pm.mv.reg);
                self.write_sysctl(v);
            } else if let MoveReg::Reg(u) = pm.mv.reg {
                let v = u64::from(self.core.sysctl);
                out.regw.push_load(self.load_value(u, Width::W32, v));
            }
        }
        if let Some((i, m)) = at.1.filter(|_| pm.ex || (pm.simd && pm.ey)) {
            out.dag_upd.push((i, self.core.dag_update(i, m, false)));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
    /// CMMR_SYSCTL takes `v`. The data width bits act from the second instruction after the
    /// write ("NOP; effect latency", PRM 6-21), which table 4-42 row "SREG or SYSCTL update to
    /// N+2 instruction" delays: charged to the write, as for MODE1. Reserved bits read 0.
    fn write_sysctl(&mut self, v: u32) {
        self.side.mem_writes += 1;
        self.core
            .set_sysctl(v & sysctl_plus::DEFINED, &mut self.side);
        self.cost.mode += self.machine().extra(Extra::ModeWrite);
        self.report_sysctl(v);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Report what a CMMR_SYSCTL value asks for that the model leaves out.
    fn report_sysctl(&mut self, v: u32) {
        for (bit, name, what) in sysctl_plus::UNMODELLED {
            if v >> bit & 1 != 0 {
                self.side.report(format!(
                    "CMMR_SYSCTL.{name} set: {what} not modelled (PRM table 30-8)"
                ));
            }
        }
        let reserved = v & !sysctl_plus::DEFINED;
        if reserved != 0 {
            self.side.report(format!(
                "CMMR_SYSCTL reserved bits {reserved:#x} set (PRM table 30-8): ignored, read 0"
            ));
        }
        if v & (SC::IIVT | sysctl_plus::EIVT) == 0 {
            self.side.report(
                "CMMR_SYSCTL written with IIVT and EIVT clear: vector table in the L2 boot ROM \
                 (PRM table 4-47) not modelled, the L1 table is used"
                    .into(),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-107
    fn charge_mmr(&mut self, write: bool) {
        let Some(t) = self.plus.as_ref().map(|ps| ps.mem_timing) else {
            return;
        };
        let n = if write { t.mmr_write } else { t.mmr_read };
        self.side.ext_ps += self.side.clock.cycles_to_ps(n as u64);
    }
}
