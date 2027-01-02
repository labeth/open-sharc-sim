// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! SD/MMC bus at command/block level (JEDEC eMMC 5.0, SD Physical Layer simplified spec):
//! the host controller drives commands and data blocks, the card answers.

use sim_core::Ps;

/// Response of an SD/MMC card to one command (JEDEC eMMC 5.0 §6.12 response formats).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum SdResponse {
    /// No response: the host sees a response time-out (RTO).
    None,
    /// 48-bit response (R1, R1b, R3, R4, R5): the 32-bit payload (card status, OCR, ...).
    R48(u32),
    /// 136-bit response (R2: CID or CSD): `w[0]` = bits 31..0 of the 128-bit register with the
    /// CRC7/end bit field in bits 7..0, as the DesignWare host stores it in RESP0..RESP3.
    R136([u32; 4]),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SdCmdResult {
    pub resp: SdResponse,
    /// Busy signalling on DAT0 after an R1b response (0 if none).
    pub busy_ps: Ps,
    /// false = the card returned a response with a bad CRC (for fault injection).
    pub crc_ok: bool,
}

impl SdCmdResult {
    // TRLC-LINKS: REQ-SIM-018
    pub fn none() -> Self {
        SdCmdResult {
            resp: SdResponse::None,
            busy_ps: 0,
            crc_ok: true,
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn r48(v: u32) -> Self {
        SdCmdResult {
            resp: SdResponse::R48(v),
            busy_ps: 0,
            crc_ok: true,
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    pub fn r136(w: [u32; 4]) -> Self {
        SdCmdResult {
            resp: SdResponse::R136(w),
            busy_ps: 0,
            crc_ok: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum SdDataError {
    /// The card sends no data (no start bit): host data read time-out (DRTO).
    Timeout,
    /// Data CRC error (DCRC).
    Crc,
    /// The card refuses the data (e.g. write protected, out of range): reported in the next
    /// status, the transfer itself ends normally (no CRC status token for writes -> DCRC).
    Refused,
}

/// Busy time of a card that never ends its busy state: longer than any run (28 hours), small
/// enough to add to a time.
pub const BUSY_FOREVER: Ps = 100_000 * sim_core::PS_PER_S;

/// A card on the SD/MMC bus. Data commands (CMD8 EXT_CSD read, CMD17/18/24/25, ...) open a
/// data phase in `command`; the host then moves the blocks with `read_data`/`write_data`, one
/// call per block of the size the card was told (CMD16 / 512 by default).
pub trait SdCard {
    fn command(&mut self, at: Ps, index: u8, arg: u32) -> SdCmdResult;
    /// Next block of an open read (fills `buf`).
    fn read_data(&mut self, at: Ps, buf: &mut [u8]) -> Result<(), SdDataError>;
    /// Next block of an open write. Returns the programming (busy) time after the block.
    fn write_data(&mut self, at: Ps, data: &[u8]) -> Result<Ps, SdDataError>;
    // TRLC-LINKS: REQ-SIM-018
    /// Time from the end of a read command (or of the previous block) until the card sends the
    /// start bit of the next data block (NAC). Default: no delay.
    fn read_access_ps(&self) -> Ps {
        0
    }
    // TRLC-LINKS: REQ-SIM-018, REQ-SIM-042
    /// The bus did not carry a block, for a reason of the controller: `data`, which it sent and
    /// the card was not given, or (None) the block that the card has just sent.
    fn block_lost(&mut self, _at: Ps, _data: Option<&[u8]>) {}
    // TRLC-LINKS: REQ-SIM-018
    /// The number of data lines the card uses now; data gets through only when the controller
    /// uses as many. None: any width will do.
    fn data_lines(&self) -> Option<u32> {
        None
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Card presence (the CD pin / socket); an eMMC is always present.
    fn present(&self) -> bool {
        true
    }
}
