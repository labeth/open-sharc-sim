// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SEC0, the system event controller of the ADSP-2156x, as seen by its one SHARC+ core
//! (HWR chapter 6; register list table A-85: SEC0_GCTL at
//! 0x31089000; SHARC+ PRM 4-75 "Core Interface to SEC"). Interrupt part only:
//!
//! - Source interface (SSI): SEC_SCTL[n] (table 6-29: IEN 0, SEN 2, PRIO 15:8, GRP 19:16,
//!   CTG 27:24) and SEC_SSTAT[n] (table 6-30: PND 8, ACT 9, W1C). A source asserts (a board
//!   peripheral through [`Sec::assert_source`], or software through SEC_RAISE, HWR 6-16) and
//!   becomes pending; asserting a pending source is a source-overflow error (ERR, ERRC 0).
//! - Core interface (SCI 0): SEC_CCTL0.EN, SEC_CPLVL0 (the priority MSBs compared), SEC_CPMSK0
//!   (sources of a lower priority than the mask are blocked), SEC_CGMSK0 (masked groups),
//!   SEC_CPND0, SEC_CACT0, SEC_CSID0, SEC_CSTAT0.
//! - Flow (HWR 6-14..6-15): with SEC_GCTL.EN and SEC_CCTL0.EN, the highest-priority pending
//!   source (lowest PRIO, then lowest SID) of core target 1 with IEN is forwarded when it is of
//!   a higher priority than the highest active source: SEC_CSID takes its SID and the SECI
//!   request is asserted. The core's acknowledge (a write of SEC_CSID or of the core register
//!   SHDBG_SECI_ID) deasserts the request and moves the source from pending to active (a
//!   stack of active sources, "pushes the current SEC_CSID value to an internal stack"
//!   6-18); a write of its SID to SEC_END ends it (an end of a source that is not active is an
//!   end error, ERRC 2) and arbitration runs again.
//!
//! The SCI's state (behavior machine SM-SIM-SHARC-SEC): idle (nothing forwarded), requesting
//! (SECI asserted, not yet acknowledged). Not modelled (reported where reachable): the fault
//! interface (SEC_F*), global and register locks, CHID, the NMI and wait-for-idle options of
//! SEC_CCTL, source edge/level sensitivity (every assertion latches).

/// First byte of the SEC0 registers.
pub const SEC0_REGS: u32 = 0x3108_9000;
/// Number of SEC sources of the ADSP-2156x (HWR table 6-5: IDs 0-192).
pub const SOURCES: usize = 193;
/// The SHARC+ core's core target select value (table 6-29: 1 = CORE1 SHARC0).
const CTG_SHARC0: u32 = 1;

const GCTL: u32 = 0x000;
const GSTAT: u32 = 0x004;
const RAISE: u32 = 0x008;
const END: u32 = 0x00C;
const CCTL: u32 = 0x400;
const CSTAT: u32 = 0x404;
const CPND: u32 = 0x408;
const CACT: u32 = 0x40C;
const CPMSK: u32 = 0x410;
const CGMSK: u32 = 0x414;
const CPLVL: u32 = 0x418;
const CSID: u32 = 0x41C;
const SCTL0: u32 = 0x800;

/// SEC_SCTL fields (table 6-29).
const IEN: u32 = 1 << 0;
const SEN: u32 = 1 << 2;
/// SEC_SSTAT fields (table 6-30).
const ERR: u32 = 1 << 1;
const ERRC_END: u32 = 2 << 4;
const PND: u32 = 1 << 8;
const ACT: u32 = 1 << 9;
/// SEC_GCTL/SEC_CCTL.EN and RESET (tables 6-26, 6-8).
const EN: u32 = 1 << 0;
const RESET: u32 = 1 << 1;
/// SEC_CSTAT fields (table 6-14): PNDV 8, ACTV 9, SIDV 10.
const PNDV: u32 = 1 << 8;
const ACTV: u32 = 1 << 9;
const SIDV: u32 = 1 << 10;

/// One SEC0 with its core interface 0.
#[derive(Clone, Debug)]
pub struct Sec {
    gctl: u32,
    cctl: u32,
    cpmsk: u32,
    cgmsk: u32,
    cplvl: u32,
    csid: u32,
    sctl: Vec<u32>,
    sstat: Vec<u32>,
    /// Acknowledged sources not yet ended, oldest first.
    active: Vec<u8>,
    /// The SECI request to the core (asserted with `csid` until acknowledged).
    pub request: bool,
}

impl Default for Sec {
    // TRLC-LINKS: REQ-SIM-105
    // ENGMODEL-LINKS: STATE-SEC-IDLE
    /// Reset values (HWR table A-85: SEC0_CPMSK 0xFF, SEC0_CPLVL 7, others 0).
    fn default() -> Self {
        Sec {
            gctl: 0,
            cctl: 0,
            cpmsk: 0xFF,
            cgmsk: 0,
            cplvl: 7,
            csid: 0,
            sctl: vec![0; SOURCES],
            sstat: vec![0; SOURCES],
            active: Vec::new(),
            request: false,
        }
    }
}

/// A pending source as the prioritiser sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Cand {
    prio: u32,
    sid: usize,
}

impl Sec {
    // TRLC-LINKS: REQ-SIM-105
    fn prio(&self, sid: usize) -> u32 {
        self.sctl[sid] >> 8 & 0xFF
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The priority bits SEC_CPLVL selects (PLVL + 1 MSBs of the 8-bit priority).
    fn level(&self, prio: u32) -> u32 {
        prio >> (7 - (self.cplvl & 7))
    }

    // TRLC-LINKS: REQ-SIM-105
    /// Whether pending source `sid` takes part in the arbitration of the core interface.
    fn eligible(&self, sid: usize) -> bool {
        let c = self.sctl[sid];
        let to_core = c >> 24 & 0xF == CTG_SHARC0 && c & IEN != 0;
        let unmasked = self.prio(sid) <= self.cpmsk & 0xFF && (c >> 16 & 0xF) & self.cgmsk == 0;
        self.sstat[sid] & PND != 0 && to_core && unmasked
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The highest-priority eligible pending source (lowest PRIO, then lowest SID; HWR 6-15).
    fn best_pending(&self) -> Option<Cand> {
        (0..SOURCES)
            .filter(|&s| self.eligible(s))
            .map(|sid| Cand {
                prio: self.prio(sid),
                sid,
            })
            .min_by_key(|c| (c.prio, c.sid))
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The highest-priority active source.
    fn best_active(&self) -> Option<Cand> {
        self.active
            .iter()
            .map(|&s| Cand {
                prio: self.prio(s as usize),
                sid: s as usize,
            })
            .min_by_key(|c| (c.prio, c.sid))
    }

    // TRLC-LINKS: REQ-SIM-105
    // ENGMODEL-LINKS: TR-SEC-FORWARD, TR-SEC-END-FORWARD
    /// Arbitration (HWR 6-14): forward the best pending source if it beats every active one.
    fn arbitrate(&mut self) {
        let on = self.gctl & EN != 0 && self.cctl & EN != 0;
        if self.request || !on {
            return;
        }
        let Some(p) = self.best_pending() else {
            return;
        };
        let beats = self
            .best_active()
            .is_none_or(|a| self.level(p.prio) < self.level(a.prio));
        if beats {
            self.csid = p.sid as u32;
            self.request = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-105
    // ENGMODEL-LINKS: TR-SEC-FORWARD, TR-SEC-WAIT, TR-SEC-QUEUE
    /// A source asserts (peripheral input with SEC_SCTL.SEN, or SEC_RAISE): it becomes
    /// pending; already pending, the source-overflow error is recorded instead.
    pub fn assert_source(&mut self, sid: usize, software: bool) {
        if sid >= SOURCES || !(software || self.sctl[sid] & SEN != 0) {
            return;
        }
        let st = &mut self.sstat[sid];
        if *st & PND != 0 {
            if *st & ERR == 0 {
                *st |= ERR; // ERRC 0: source overflow
            }
        } else {
            *st |= PND;
        }
        self.arbitrate();
    }

    // TRLC-LINKS: REQ-SIM-105
    // ENGMODEL-LINKS: EVT-SEC-ACK, STATE-SEC-REQUESTING, TR-SEC-ACK, TR-SEC-ACK-NEXT
    /// The core's acknowledge: the forwarded source goes from pending to active.
    pub fn acknowledge(&mut self) {
        if !self.request {
            return;
        }
        self.request = false;
        let sid = self.csid as usize;
        self.sstat[sid] = (self.sstat[sid] & !PND) | ACT;
        self.active.push(sid as u8);
        self.arbitrate();
    }

    // TRLC-LINKS: REQ-SIM-105
    // ENGMODEL-LINKS: EVT-SEC-END, TR-SEC-END, TR-SEC-END-REQUESTING, TR-SEC-END-FORWARD
    /// SEC_END: end active source `sid` (an end error when it is not active).
    fn end(&mut self, sid: usize) {
        if sid >= SOURCES {
            return;
        }
        match self.active.iter().position(|&s| s as usize == sid) {
            Some(k) => {
                self.active.remove(k);
                self.sstat[sid] &= !ACT;
            }
            None if self.sstat[sid] & ERR == 0 => self.sstat[sid] |= ERR | ERRC_END,
            None => {}
        }
        self.arbitrate();
    }

    // TRLC-LINKS: REQ-SIM-105
    /// SEC_GCTL.RESET: every source and the core interface back to idle.
    fn reset(&mut self) {
        *self = Sec {
            sctl: std::mem::take(&mut self.sctl),
            ..Sec::default()
        };
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The SID of the current SEC interrupt (SEC_CSID0, SHDBG_SECI_ID).
    pub fn csid(&self) -> u32 {
        self.csid
    }

    // TRLC-LINKS: REQ-SIM-105
    /// Register read at byte offset `off` from [`SEC0_REGS`]; `None` for an offset the model
    /// does not have.
    pub fn read(&self, off: u32) -> Option<u32> {
        let pack = |c: Option<Cand>| c.map_or(0, |c| c.prio << 8 | c.sid as u32);
        let regs = [
            (GCTL, self.gctl),
            (CCTL, self.cctl),
            (CPMSK, self.cpmsk),
            (CGMSK, self.cgmsk),
            (CPLVL, self.cplvl),
            (CSID, self.csid),
            (CSTAT, self.cstat()),
            (CPND, pack(self.best_pending())),
            (CACT, pack(self.best_active())),
            (GSTAT, 0),
            (RAISE, 0),
            (END, 0),
        ];
        match regs.iter().find(|r| r.0 == off) {
            Some(r) => Some(r.1),
            None => self.source_reg(off),
        }
    }

    // TRLC-LINKS: REQ-SIM-105
    fn cstat(&self) -> u32 {
        let flag = |on: bool, b: u32| if on { b } else { 0 };
        flag(self.best_pending().is_some(), PNDV)
            | flag(!self.active.is_empty(), ACTV)
            | flag(self.request, SIDV)
    }

    // TRLC-LINKS: REQ-SIM-105
    /// SEC_SCTL[n] / SEC_SSTAT[n] at 0x800 + 8n / 0x804 + 8n.
    fn source_reg(&self, off: u32) -> Option<u32> {
        let (sid, stat) = Self::source_of(off)?;
        Some(if stat {
            self.sstat[sid]
        } else {
            self.sctl[sid]
        })
    }

    // TRLC-LINKS: REQ-SIM-105
    fn source_of(off: u32) -> Option<(usize, bool)> {
        let k = off.checked_sub(SCTL0)?;
        let sid = (k / 8) as usize;
        (sid < SOURCES && k % 4 == 0).then_some((sid, k % 8 == 4))
    }

    // TRLC-LINKS: REQ-SIM-105
    /// Register write; returns whether the offset is a register.
    pub fn write(&mut self, off: u32, v: u32) -> bool {
        let done = self.command(off, v) || self.set_control(off, v) || self.write_source(off, v);
        self.arbitrate();
        done
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The registers whose write is a command: GCTL (RESET), RAISE, END, CSID (acknowledge).
    fn command(&mut self, off: u32, v: u32) -> bool {
        match off {
            GCTL => self.write_gctl(v),
            RAISE => self.assert_source((v & 0xFF) as usize, true),
            END => self.end((v & 0xFF) as usize),
            CSID => self.acknowledge(),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-105
    /// The control registers of the core interface (read-only status registers ignore writes).
    fn set_control(&mut self, off: u32, v: u32) -> bool {
        let (r, mask) = match off {
            CCTL => (&mut self.cctl, EN),
            CPMSK => (&mut self.cpmsk, 0xFF),
            CGMSK => (&mut self.cgmsk, u32::MAX),
            CPLVL => (&mut self.cplvl, 7),
            GSTAT | CSTAT | CPND | CACT => return true,
            _ => return false,
        };
        *r = v & mask;
        true
    }

    // TRLC-LINKS: REQ-SIM-105
    fn write_gctl(&mut self, v: u32) {
        if v & RESET != 0 {
            self.reset();
        }
        self.gctl = v & EN;
    }

    // TRLC-LINKS: REQ-SIM-105
    /// SEC_SCTL[n] write, or a W1C of SEC_SSTAT[n] (PND, ACT, ERR).
    fn write_source(&mut self, off: u32, v: u32) -> bool {
        let Some((sid, stat)) = Self::source_of(off) else {
            return false;
        };
        if stat {
            let clear = v & (PND | ACT | ERR);
            self.sstat[sid] &= !(clear | if v & ERR != 0 { 3 << 4 } else { 0 });
            if clear & ACT != 0 {
                self.active.retain(|&s| s as usize != sid);
            }
        } else {
            self.sctl[sid] = v;
        }
        self.arbitrate();
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SEC enabled, sources 3 and 7 enabled for the SHARC core at priorities 5 and 1.
    fn enabled() -> Sec {
        let mut s = Sec::default();
        s.write(GCTL, EN);
        s.write(CCTL, EN);
        for (sid, prio) in [(3u32, 5u32), (7, 1)] {
            s.write(SCTL0 + 8 * sid, CTG_SHARC0 << 24 | prio << 8 | SEN | IEN);
        }
        s
    }

    // TRLC-LINKS: REQ-SIM-105
    /// HWR 6-14: a raised source is forwarded (CSID, request), the acknowledge makes it
    /// active, SEC_END ends it.
    #[test]
    fn single_interrupt_flow() {
        let mut s = enabled();
        s.write(RAISE, 3);
        assert!(s.request && s.csid() == 3);
        s.acknowledge();
        let st = s.read(SCTL0 + 8 * 3 + 4).unwrap();
        assert_eq!((s.request, st & (PND | ACT)), (false, ACT));
        s.write(END, 3);
        assert_eq!(s.read(SCTL0 + 8 * 3 + 4), Some(0));
    }

    // TRLC-LINKS: REQ-SIM-105
    /// HWR 6-15 nesting: with source 3 active, source 7 of a higher priority is forwarded;
    /// a lower-priority one waits for the end of the active source.
    #[test]
    fn nesting_by_priority() {
        let mut s = enabled();
        s.write(RAISE, 3);
        s.acknowledge();
        s.write(RAISE, 7);
        assert!(s.request && s.csid() == 7);
        s.acknowledge();
        s.write(SCTL0 + 8 * 9, CTG_SHARC0 << 24 | 9 << 8 | IEN);
        s.write(RAISE, 9);
        assert!(!s.request);
        s.write(END, 7);
        s.write(END, 3);
        assert!(s.request && s.csid() == 9);
    }

    // TRLC-LINKS: REQ-SIM-105
    /// Errors (table 6-30): a second assertion of a pending source, an end of an idle one.
    #[test]
    fn source_errors() {
        let mut s = enabled();
        s.write(GCTL, 0); // not forwarded: stays pending
        s.write(RAISE, 3);
        s.write(RAISE, 3);
        s.write(END, 7);
        let st = |s: &Sec, sid: u32| s.read(SCTL0 + 8 * sid + 4).unwrap();
        assert_eq!(st(&s, 3), PND | ERR);
        assert_eq!(st(&s, 7), ERR | ERRC_END);
    }
}
