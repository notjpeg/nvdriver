//! GP100 FBPA ECC fault-address FIFOs and the `0xc0e10103`/`0104` reply state.
//!
//! 580.178.04 `_nv044644rm` @ 0x478280 walks the two subpartitions of each active FBPA
//! partition (`_nv044642rm` @ 0x4791a0) and updates two 20-entry FIFOs per subpartition:
//! SBE at record `+0x2c` with count `+0xcc`, DBE at record `+0x7c` with count `+0xd0`.
//! `_nv045111rm` @ 0x47f510 and `_nv044836rm` @ 0x47f5b0 return those FIFOs through
//! `0xc0e10103`/`0xc0e10104` (count clamped to 16, at most 16 u32 entries).
//!
//! The per-partition FBPA window is `0x0090_0000 + partition*0x4000` (`_nv045584rm`
//! @ 0x4f8ea0, `edx=1`), with subpartition stride 4 and:
//! - `+0x478 + 4*s`: status; bit 1 SBE path, bit 2 DBE path, bits 17/18 overflow.
//! - `+0x480 + 4*s`: SEC/SBE count; `+0x488 + 4*s`: DED/DBE count.
//! - `+0x490 + 4*s`: event type; bit 0 is 0 for SBE and 1 for DBE (`_nv044584rm`).
//! - `+0x4a0 + 4*s`: candidate fault-address word (re-read for stability before append).
//! - `+0x4a8 + 4*s`: second/aux word; stock only logs its low byte and bits 30/31, so it
//!   is kept raw and not named a syndrome.
//!
//! Stock clears status bits through its own locking; this driver never writes them (SD-120),
//! so the poll only reads and validates PRI/bar0 words. A status bit that remains set is
//! matched against the count delta since the previous sample, so a stale bit alone cannot
//! append entries.
//!
//! The latest-address ring (`OBJFB+0x1940..`, `0xc0e10106`) holds 32 slots of 48 bytes
//! (`_nv044624rm` @ 0x485290). `+0x00` is the u64 key from `_nv045624rm`/`_nv043251rm`, which
//! for GP100 type 0 is the closed-form PMASK/C0EFF transform of `+0x4a0` and `+0x4a8` in the
//! report's `3.3` formula; `+0x20` on the SBE/alternate path is the low 5 bits of the combined
//! address/aux field. The ring is only written when every strap precondition below holds;
//! otherwise the ring is marked invalid and no key is fabricated, while the 0103/0104 FIFOs
//! stay independent.
//!
//! The ring event flag approximates `_nv044644rm`'s local dedupe byte: an SBE status path
//! always records a new ring event, while a consecutive DBE event with the same raw
//! `+0x4a0`/`+0x4a8` pair is treated as the duplicate-key case and leaves the flag clear.
//! Normal (DBE) slots write `+0x00..+0x1f` and leave `+0x20..+0x2f` stale; alternate (SBE)
//! slots also write `+0x20` (`d`), `+0x24` (`0`) and `+0x28` (the full `+0x490` word) and leave
//! `+0x2c` stale, matching the stock slot ordering and counters (`total`, `next`, `stored`).

use crate::gpu::bar0_poll::is_pri_fault_word;
use crate::gpu::hbm_clock::{
    FBPA_ECC_BASE, FBPA_ECC_DED_COUNT_OFF, FBPA_ECC_SEC_COUNT_OFF, FBPA_ECC_STATUS_OFF,
    FBPA_ECC_STRIDE, FBPA_ECC_SUBPARTITIONS, FBPA_ECC_SUBP_STRIDE,
};
use crate::gpu::registers::RegisterIo;
use crate::le;

/// FBPA ECC event-type, fault-address and aux register offsets [D].
pub const FBPA_ECC_EVENT_OFF: u32 = 0x0490;
pub const FBPA_ECC_ADDR_OFF: u32 = 0x04a0;
pub const FBPA_ECC_AUX_OFF: u32 = 0x04a8;
/// Status bits 1 (SBE path) and 2 (DBE path), and overflow bits 17/18 [D].
pub const FBPA_ECC_STATUS_SBE: u32 = 1 << 1;
pub const FBPA_ECC_STATUS_DBE: u32 = 1 << 2;
pub const FBPA_ECC_STATUS_SEC_OVERFLOW: u32 = 1 << 17;
pub const FBPA_ECC_STATUS_DED_OVERFLOW: u32 = 1 << 18;
/// Stock FIFO depth (20 u32 entries) and `0xc0e10103`/`0104` reply capacity (16 entries).
pub const FBPA_ECC_FIFO_CAP: usize = 20;
pub const FBPA_ECC_REPLY_CAP: usize = 16;
/// Stock latest-address ring geometry: 32 slots of 48 bytes (`OBJFB+0x1950..`).
pub const FBPA_ECC_RING_SLOTS: usize = 32;
pub const FBPA_RING_SLOT_BYTES: usize = 0x30;
pub const FBPA_RING_BYTES: usize = FBPA_ECC_RING_SLOTS * FBPA_RING_SLOT_BYTES;
pub const FBPA_ECC_PARTITIONS: usize = 16;
pub const FBPA_ECC_SUBP: usize = 2;
/// Strap registers the stock fault state reads through `nv+0x4120` (`3.2` of the report).
pub const FBPA_STRAP_LTC_REG: u32 = 0x0012_006c;
pub const FBPA_STRAP_M2245C_REG: u32 = 0x0002_245c;
pub const FBPA_STRAP_M22458_REG: u32 = 0x0002_2458;
pub const FBPA_STRAP_DRAM_CONFIG1_REG: u32 = 0x009a_0204;
pub const FBPA_STRAP_ECC_GEOMETRY_REG: u32 = 0x009a_038c;

const SAMPLE_VALID: u8 = 1 << 0;
const SAMPLE_STABLE: u8 = 1 << 1;
const SAMPLE_SBE_STATUS: u8 = 1 << 2;
const SAMPLE_DBE_STATUS: u8 = 1 << 3;
const SAMPLE_EVENT_DBE: u8 = 1 << 4;
const SAMPLE_SBE_OVERFLOW: u8 = 1 << 5;
const SAMPLE_DBE_OVERFLOW: u8 = 1 << 6;

/// FBPA BAR0 address of `offset` for physical partition/subpartition, as `_nv045584rm`
/// (`edx=1`) computes `((partition + 0x240) << 14) + (offset & 0x3fff)`, plus `4*s`.
#[inline]
pub const fn fbpa_fault_register(partition: u32, subpartition: u32, offset: u32) -> u32 {
    FBPA_ECC_BASE
        + partition * FBPA_ECC_STRIDE
        + (offset & 0x3fff)
        + subpartition * FBPA_ECC_SUBP_STRIDE
}

/// Decoded GP100 fault-state strap fields needed by the latest-address `+0x00`/`+0x20`
/// key formula (`3.2`/`3.3` of the REA report). `from_registers` applies the stock decoding
/// from the five strap registers; `is_supported` is the fail-closed precondition gate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbpaRingStrap {
    /// `S+0x28`: `RD32(0x12006c) & 0x1f` (LTC count; 16 selects `_nv001917rm`).
    pub ltc_count: u8,
    /// `S+0x2c`: `RD32(0x2245c) & 0x1f` (must be 2 for the type-0 key path).
    pub m2245c: u8,
    /// `S+0x40`: `RD32(0x22458) & 0x1f > 1`.
    pub m22458_gt1: bool,
    /// `S+0x30`: decoded memtype (`0 -> 4`, `1 -> 8`, `2 -> 0x10`, else 0).
    pub memtype: u8,
    /// `S+0x54`: decoded rows (9 or 10, else 0).
    pub rows: u8,
    /// `S+0x5c`: decoded width (16 when `0x9a038c` bit 1 is set, else 8).
    pub width: u8,
    /// `S+0x60`: `0x9a038c` bit 0.
    pub flag: u8,
    /// `S+0x3c`: descriptor field (1 on GP100, where the stock table never selects 0xf).
    pub state_3c: u8,
    /// `S+0x44`: state field (0x800 when `1 <= LTC <= 16`).
    pub state_44: u32,
}

impl FbpaRingStrap {
    /// Decodes the five strap registers exactly as the report's `3.2` state fields do.
    pub fn from_registers(
        ltc_reg: u32,
        m2245c_reg: u32,
        m22458_reg: u32,
        dram_config1: u32,
        ecc_geometry: u32,
    ) -> Self {
        let ltc_count = (ltc_reg & 0x1f) as u8;
        let memtype = match (dram_config1 >> 24) & 3 {
            0 => 4,
            1 => 8,
            2 => 0x10,
            _ => 0,
        };
        let rows = match (dram_config1 >> 12) & 0xf {
            9 => 9,
            10 => 10,
            _ => 0,
        };
        Self {
            ltc_count,
            m2245c: (m2245c_reg & 0x1f) as u8,
            m22458_gt1: (m22458_reg & 0x1f) > 1,
            memtype,
            rows,
            width: if (ecc_geometry & 2) != 0 { 16 } else { 8 },
            flag: (ecc_geometry & 1) as u8,
            // GP100's descriptor table never selects 0xf, so `desc+0x20` is 1.
            state_3c: 1,
            // Stock sets `S+0x44 = 0x800` whenever `1 <= LTC <= 16`.
            state_44: if (1..=16).contains(&ltc_count) {
                0x800
            } else {
                0
            },
        }
    }

    /// Every strap precondition required by the GP100 type-0 key formula.
    pub fn is_supported(&self) -> bool {
        self.ltc_count == 16
            && self.m2245c == 2
            && self.m22458_gt1
            && self.memtype == 0x10
            && (self.rows == 9 || self.rows == 10)
            && self.width == 16
            && self.flag == 1
            && self.state_3c == 1
            && self.state_44 == 0x800
    }
}

/// Explicit latest-address ring key refusal state. The ring stays fail-closed unless a
/// validated strap capture satisfies every precondition in [`FbpaRingStrap::is_supported`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FbpaRingStrapState {
    /// No readable/validated strap capture is available (for example a register read failed
    /// or returned a PRI/bar0 fault word). No ring key is emitted.
    Unavailable,
    /// Strap registers were captured but at least one key precondition differs.
    Refused(FbpaRingStrap),
    /// Every precondition holds and the stock GP100 type-0 key formula is valid.
    Valid(FbpaRingStrap),
}

impl FbpaRingStrapState {
    pub const EMPTY: Self = Self::Unavailable;

    pub fn from_capture(strap: FbpaRingStrap) -> Self {
        if strap.is_supported() {
            Self::Valid(strap)
        } else {
            Self::Refused(strap)
        }
    }

    pub fn is_valid(self) -> bool {
        match self {
            Self::Valid(_) => true,
            Self::Unavailable | Self::Refused(_) => false,
        }
    }
}

/// Reads and validates the five GP100 strap registers through the same `RegisterIo` and
/// PRI/bar0 word check as the FBPA poll. Any unreadable or fault word yields `Unavailable`;
/// mismatched strap values yield `Refused`, keeping the ring fail-closed.
pub fn capture_gp100_fbpa_ring_strap(io: &mut impl RegisterIo) -> FbpaRingStrapState {
    let Ok(ltc) = io.read32(FBPA_STRAP_LTC_REG) else {
        return FbpaRingStrapState::Unavailable;
    };
    if is_pri_fault_word(ltc) {
        return FbpaRingStrapState::Unavailable;
    }
    let Ok(m2245c) = io.read32(FBPA_STRAP_M2245C_REG) else {
        return FbpaRingStrapState::Unavailable;
    };
    if is_pri_fault_word(m2245c) {
        return FbpaRingStrapState::Unavailable;
    }
    let Ok(m22458) = io.read32(FBPA_STRAP_M22458_REG) else {
        return FbpaRingStrapState::Unavailable;
    };
    if is_pri_fault_word(m22458) {
        return FbpaRingStrapState::Unavailable;
    }
    let Ok(dram_config1) = io.read32(FBPA_STRAP_DRAM_CONFIG1_REG) else {
        return FbpaRingStrapState::Unavailable;
    };
    if is_pri_fault_word(dram_config1) {
        return FbpaRingStrapState::Unavailable;
    }
    let Ok(ecc_geometry) = io.read32(FBPA_STRAP_ECC_GEOMETRY_REG) else {
        return FbpaRingStrapState::Unavailable;
    };
    if is_pri_fault_word(ecc_geometry) {
        return FbpaRingStrapState::Unavailable;
    }
    FbpaRingStrapState::from_capture(FbpaRingStrap::from_registers(
        ltc,
        m2245c,
        m22458,
        dram_config1,
        ecc_geometry,
    ))
}

/// PMASK table for `rows=9` (`S+0x54=9`) from `3.3` of the REA report; lower addr bits
/// contribute zero, as listed.
const FBPA_PMASK_ROWS9: [u32; 32] = [
    0, 0, 0, 0, 0, 0, 0, 0x1, 0x2, 0x4, 0x8, 0x280, 0x460, 0x890, 0x1030, 0x20b0, 0x40d0, 0x8090,
    0x10030, 0x20020, 0x400e0, 0x800b0, 0x1000a0, 0x200060, 0x400080, 0x800010, 0x1000020,
    0x2000060, 0x50, 0x80, 0x10, 0x20,
];

/// PMASK table for `rows=10` (`S+0x54=10`) from `3.3` of the REA report.
const FBPA_PMASK_ROWS10: [u32; 32] = [
    0, 0, 0, 0, 0, 0, 0x1, 0x2, 0x4, 0x8, 0x280, 0x460, 0x890, 0x1030, 0x20b0, 0x40d0, 0x8090,
    0x10030, 0x20020, 0x400e0, 0x800b0, 0x1000a0, 0x200060, 0x400080, 0x800010, 0x1000020,
    0x2000060, 0x40000a0, 0x50, 0x80, 0x10, 0x20,
];

/// C0EFF coefficients used by `_nv001917rm` for the GP100 16-LTC type-0 key transform.
const FBPA_C0EFF: [u8; 30] = [
    0x11, 0x1a, 0x0d, 0x0f, 0x12, 0x03, 0x16, 0x13, 0x0d, 0x02, 0x17, 0x05, 0x1b, 0x11, 0x13, 0x06,
    0x03, 0x19, 0x17, 0x1e, 0x11, 0x1b, 0x0d, 0x03, 0x05, 0x0a, 0x19, 0x1b, 0x15, 0x07,
];

#[inline]
const fn bit_u64(value: u64, bit: u32) -> u8 {
    ((value >> bit) & 1) as u8
}

/// Combined address/aux value used by both the `+0x00` key and the alternate `+0x20` `d`.
fn fbpa_combined(addr: u32, aux: u32, rows: u8) -> u32 {
    let cl = if rows == 9 { 3 } else { 4 };
    ((addr & 0x7ff) << cl) | (aux & ((1u32 << cl) - 1))
}

/// Alternate-path `+0x20` dword (`C+0x12c`): low 5 bits of the combined field (`4` of report).
pub fn gp100_fbpa_ring_d(addr: u32, aux: u32, rows: u8) -> u32 {
    fbpa_combined(addr, aux, rows) & 0x1f
}

/// Stock GP100 `+0x00` u64 key (`_nv045624rm`/`_nv043251rm` type-0 path) for the expected
/// `LTC=16`, `memtype=0x10`, `width=16`, `flag=1` straps. Returns `None` for rows other than
/// 9 or 10, whose tables are not decoded.
pub fn gp100_fbpa_ring_key(
    addr: u32,
    aux: u32,
    subpartition: u32,
    partition_flag: u32,
    rows: u8,
) -> Option<u64> {
    let pmask = match rows {
        9 => &FBPA_PMASK_ROWS9,
        10 => &FBPA_PMASK_ROWS10,
        _ => return None,
    };
    let combined = fbpa_combined(addr, aux, rows);
    let mut p = 0u32;
    let mut b = 0u32;
    while b < 32 {
        if (addr & (1u32 << b)) != 0 {
            p ^= pmask[b as usize];
        }
        b += 1;
    }
    if (aux >> 31) != 0 {
        p ^= 0x100;
    }
    let c88 = combined >> 5;
    let low = ((subpartition & 1) << 9)
        | (((c88 >> 3) & 3) << 5)
        | ((c88 & 7) << 2)
        | ((p & 3) << 7)
        | (((p >> 2) & 1) << 10);
    let c18 = ((16u64 * u64::from(p >> 3) + u64::from(partition_flag)) << 11) | u64::from(low);
    let mut parity30 = 0u8;
    let mut i = 0usize;
    while i < 30 {
        if ((c18 >> (18 + i)) & 1) != 0 {
            parity30 ^= FBPA_C0EFF[i];
        }
        i += 1;
    }
    let parity = u64::from(parity30);
    let mut key = c18 & 0xff;
    key |= u64::from(bit_u64(parity, 0) ^ bit_u64(c18, 9) ^ bit_u64(c18, 10)) << 8;
    key |= u64::from(bit_u64(c18, 8)) << 9;
    key |= u64::from(bit_u64(c18, 11) ^ bit_u64(c18, 14) ^ bit_u64(parity, 4) ^ bit_u64(parity, 1))
        << 10;
    key |= u64::from(bit_u64(c18, 16) ^ bit_u64(c18, 12) ^ bit_u64(parity, 2)) << 11;
    key |= u64::from(bit_u64(c18, 13) ^ bit_u64(parity, 3)) << 12;
    key |= u64::from(bit_u64(c18, 14) ^ bit_u64(parity, 4)) << 13;
    key |= u64::from(bit_u64(c18, 10)) << 14;
    key |= c18 & !0x7fff;
    Some(key)
}

/// One 48-byte latest-address ring slot (`OBJFB+0x1950 + slot*0x30`), stored as its exact
/// stock fields. `+0x2c` is never written by either path and stays stale (zero on a fresh
/// slot).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbpaRingSlot {
    pub key: u64,
    pub addr: u32,
    pub aux: u32,
    pub zero: u32,
    pub partition: u32,
    pub subpartition: u32,
    /// 1 for the DBE/status-bit-2 normal path, 0 for the SBE/status-bit-1 alternate path.
    pub normal: u32,
    pub alt20: u32,
    pub alt24: u32,
    pub alt28: u32,
    pub pad2c: u32,
}

impl FbpaRingSlot {
    pub const EMPTY: Self = Self {
        key: 0,
        addr: 0,
        aux: 0,
        zero: 0,
        partition: 0,
        subpartition: 0,
        normal: 0,
        alt20: 0,
        alt24: 0,
        alt28: 0,
        pad2c: 0,
    };
}

/// Raw per-subpartition fault registers read by one poll. Kept compact so the kernel poll
/// frame stays small; the persistent FIFOs and ring live in [`FbpaFaultState`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbpaFaultSample {
    flags: [[u8; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    sec: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    ded: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    addr: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    aux: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    event: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    /// Strap capture for the latest-address ring key; `Unavailable`/`Refused` keeps the
    /// ring invalid and fail-closed without affecting the 0103/0104 FIFOs.
    pub ring_strap: FbpaRingStrapState,
    /// Bit `2 * partition + subpartition`: every register read and validated cleanly.
    pub valid_subp_mask: u32,
    /// Bit `2 * partition + subpartition`: status-path address re-read matched (or no status).
    pub stable_subp_mask: u32,
}

impl FbpaFaultSample {
    /// Clears every field with scalar stores (no memset lowering in the kernel object).
    #[inline(never)]
    pub fn clear(&mut self) {
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u8 = core::hint::black_box(0u8);
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u32 = core::hint::black_box(0u32);
        let mut p = 0usize;
        while p < FBPA_ECC_PARTITIONS {
            let mut s = 0usize;
            while s < FBPA_ECC_SUBP {
                self.flags[p][s] = zero_u8;
                self.sec[p][s] = zero_u32;
                self.ded[p][s] = zero_u32;
                self.addr[p][s] = zero_u32;
                self.aux[p][s] = zero_u32;
                self.event[p][s] = zero_u32;
                s += 1;
            }
            p += 1;
        }
        self.ring_strap = FbpaRingStrapState::Unavailable;
        self.valid_subp_mask = 0;
        self.stable_subp_mask = 0;
    }

    pub fn zero() -> Self {
        Self {
            // hygiene-allow: black_box (prevent LLVM memset lowering in forbid(unsafe_code) core)
            flags: [[core::hint::black_box(0u8); FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
            // hygiene-allow: black_box (prevent LLVM memset lowering in forbid(unsafe_code) core)
            sec: [[core::hint::black_box(0u32); FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
            // hygiene-allow: black_box (prevent LLVM memset lowering in forbid(unsafe_code) core)
            ded: [[core::hint::black_box(0u32); FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
            // hygiene-allow: black_box (prevent LLVM memset lowering in forbid(unsafe_code) core)
            addr: [[core::hint::black_box(0u32); FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
            // hygiene-allow: black_box (prevent LLVM memset lowering in forbid(unsafe_code) core)
            aux: [[core::hint::black_box(0u32); FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
            // hygiene-allow: black_box (prevent LLVM memset lowering in forbid(unsafe_code) core)
            event: [[core::hint::black_box(0u32); FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
            ring_strap: FbpaRingStrapState::Unavailable,
            valid_subp_mask: 0,
            stable_subp_mask: 0,
        }
    }
}

/// Polls the FBPA ECC fault registers for the physical partitions in `partition_mask` and
/// both subpartitions, writing into `sample` in place to keep the kernel poll frame small.
/// A read error, PRI/bar0 fault word, or failed address stability re-read leaves that
/// subpartition out of `valid_subp_mask`; a changed second `+0x4a0` read leaves it valid but
/// out of `stable_subp_mask` so the FIFO update skips it.
pub fn poll_gp100_fbpa_ecc_faults_into(
    io: &mut impl RegisterIo,
    partition_mask: u16,
    sample: &mut FbpaFaultSample,
) {
    sample.clear();
    sample.ring_strap = capture_gp100_fbpa_ring_strap(io);
    let mut p = 0usize;
    while p < FBPA_ECC_PARTITIONS {
        if (partition_mask & (1u16 << p)) == 0 {
            p += 1;
            continue;
        }
        let mut s = 0usize;
        while s < FBPA_ECC_SUBPARTITIONS as usize {
            let bit = 1u32 << (p * FBPA_ECC_SUBP + s);
            let base = fbpa_fault_register(p as u32, s as u32, 0);
            let Ok(status) = io.read32(base + FBPA_ECC_STATUS_OFF) else {
                s += 1;
                continue;
            };
            if is_pri_fault_word(status) {
                s += 1;
                continue;
            }
            let Ok(sec) = io.read32(base + FBPA_ECC_SEC_COUNT_OFF) else {
                s += 1;
                continue;
            };
            if is_pri_fault_word(sec) {
                s += 1;
                continue;
            }
            let Ok(ded) = io.read32(base + FBPA_ECC_DED_COUNT_OFF) else {
                s += 1;
                continue;
            };
            if is_pri_fault_word(ded) {
                s += 1;
                continue;
            }
            let Ok(event) = io.read32(base + FBPA_ECC_EVENT_OFF) else {
                s += 1;
                continue;
            };
            if is_pri_fault_word(event) {
                s += 1;
                continue;
            }
            let addr_offset = base + FBPA_ECC_ADDR_OFF;
            let Ok(addr) = io.read32(addr_offset) else {
                s += 1;
                continue;
            };
            if is_pri_fault_word(addr) {
                s += 1;
                continue;
            }
            let Ok(aux) = io.read32(base + FBPA_ECC_AUX_OFF) else {
                s += 1;
                continue;
            };
            if is_pri_fault_word(aux) {
                s += 1;
                continue;
            }
            let mut flags = SAMPLE_VALID | SAMPLE_STABLE;
            if (status & FBPA_ECC_STATUS_SBE) != 0 {
                flags |= SAMPLE_SBE_STATUS;
            }
            if (status & FBPA_ECC_STATUS_DBE) != 0 {
                flags |= SAMPLE_DBE_STATUS;
            }
            if (status & FBPA_ECC_STATUS_SEC_OVERFLOW) != 0 {
                flags |= SAMPLE_SBE_OVERFLOW;
            }
            if (status & FBPA_ECC_STATUS_DED_OVERFLOW) != 0 {
                flags |= SAMPLE_DBE_OVERFLOW;
            }
            if (event & 1) != 0 {
                flags |= SAMPLE_EVENT_DBE;
            }
            if (status & (FBPA_ECC_STATUS_SBE | FBPA_ECC_STATUS_DBE)) != 0 {
                match io.read32(addr_offset) {
                    Ok(again) if !is_pri_fault_word(again) => {
                        if again != addr {
                            flags &= !SAMPLE_STABLE;
                        }
                    }
                    _ => flags &= !(SAMPLE_VALID | SAMPLE_STABLE),
                }
            }
            sample.flags[p][s] = flags;
            sample.sec[p][s] = sec;
            sample.ded[p][s] = ded;
            sample.addr[p][s] = addr;
            sample.aux[p][s] = aux;
            sample.event[p][s] = event;
            if (flags & SAMPLE_VALID) != 0 {
                sample.valid_subp_mask |= bit;
                if (flags & SAMPLE_STABLE) != 0 {
                    sample.stable_subp_mask |= bit;
                }
            }
            s += 1;
        }
        p += 1;
    }
}

/// Returning wrapper for host tests; the kernel uses [`poll_gp100_fbpa_ecc_faults_into`].
#[cfg(test)]
pub fn poll_gp100_fbpa_ecc_faults(
    io: &mut impl RegisterIo,
    partition_mask: u16,
) -> FbpaFaultSample {
    let mut sample = FbpaFaultSample::zero();
    poll_gp100_fbpa_ecc_faults_into(io, partition_mask, &mut sample);
    sample
}

/// Persistent per-GPU GP100 FBPA fault-address FIFOs and latest-address ring.
///
/// Non-`Copy` on purpose: the FIFOs and 32-slot ring are about 7 KiB and must stay out of the
/// by-value `FbpaEccSnapshot`/`LiveEccState` copies on the kernel stack. The kernel keeps one
/// per live-ECC slot under its leaf lock and publishes only small by-value
/// [`FbpaFaultFifo`] views and a caller-buffer ring copy through [`FbpaFaultProvider`], so
/// neither `GpuFacts` nor `GpuTable` carries the payload.
pub struct FbpaFaultState {
    pub valid: bool,
    pub valid_subp_mask: u32,
    pub sbe_fifo: [[[u32; FBPA_ECC_FIFO_CAP]; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    pub sbe_count: [[u8; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    pub sbe_dropped: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    pub dbe_fifo: [[[u32; FBPA_ECC_FIFO_CAP]; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    pub dbe_count: [[u8; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    pub dbe_dropped: [[u32; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    last_sbe: [[u64; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    last_dbe: [[u64; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
    /// Latest-address ring (`OBJFB+0x1950..`): 32 exact 48-byte slots.
    pub ring_slots: [FbpaRingSlot; FBPA_ECC_RING_SLOTS],
    /// Total ring events ever recorded (`OBJFB+0x1940`), wrapping at 32 bits like stock.
    pub ring_total: u32,
    /// Next slot to overwrite (`OBJFB+0x1944`), 0..31.
    pub ring_next: u8,
    /// `min(total, 32)` (`OBJFB+0x1948`), clamped and never decremented.
    pub ring_stored: u8,
    /// Strap capture gating the `+0x00` key; `Unavailable`/`Refused` keeps the ring invalid.
    pub ring_strap: FbpaRingStrapState,
    last_event_valid: bool,
    last_event_dbe: bool,
    last_event_partition: u8,
    last_event_subpartition: u8,
    last_event_addr: u32,
    last_event_aux: u32,
}

impl FbpaFaultState {
    pub const EMPTY: Self = Self {
        valid: false,
        valid_subp_mask: 0,
        sbe_fifo: [[[0; FBPA_ECC_FIFO_CAP]; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        sbe_count: [[0; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        sbe_dropped: [[0; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        dbe_fifo: [[[0; FBPA_ECC_FIFO_CAP]; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        dbe_count: [[0; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        dbe_dropped: [[0; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        last_sbe: [[0; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        last_dbe: [[0; FBPA_ECC_SUBP]; FBPA_ECC_PARTITIONS],
        ring_slots: [FbpaRingSlot::EMPTY; FBPA_ECC_RING_SLOTS],
        ring_total: 0,
        ring_next: 0,
        ring_stored: 0,
        ring_strap: FbpaRingStrapState::Unavailable,
        last_event_valid: false,
        last_event_dbe: false,
        last_event_partition: 0,
        last_event_subpartition: 0,
        last_event_addr: 0,
        last_event_aux: 0,
    };

    /// Clears FIFOs, baselines, ring slots/counters and the strap capture on teardown or
    /// generation advance.
    #[inline(never)]
    pub fn clear(&mut self) {
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u32 = core::hint::black_box(0u32);
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u64 = core::hint::black_box(0u64);
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u8 = core::hint::black_box(0u8);
        let mut p = 0usize;
        while p < FBPA_ECC_PARTITIONS {
            let mut s = 0usize;
            while s < FBPA_ECC_SUBP {
                self.sbe_count[p][s] = zero_u8;
                self.sbe_dropped[p][s] = zero_u32;
                self.dbe_count[p][s] = zero_u8;
                self.dbe_dropped[p][s] = zero_u32;
                self.last_sbe[p][s] = zero_u64;
                self.last_dbe[p][s] = zero_u64;
                let mut i = 0usize;
                while i < FBPA_ECC_FIFO_CAP {
                    self.sbe_fifo[p][s][i] = zero_u32;
                    self.dbe_fifo[p][s][i] = zero_u32;
                    i += 1;
                }
                s += 1;
            }
            p += 1;
        }
        let mut i = 0usize;
        while i < FBPA_ECC_RING_SLOTS {
            let slot = &mut self.ring_slots[i];
            slot.key = zero_u64;
            slot.addr = zero_u32;
            slot.aux = zero_u32;
            slot.zero = zero_u32;
            slot.partition = zero_u32;
            slot.subpartition = zero_u32;
            slot.normal = zero_u32;
            slot.alt20 = zero_u32;
            slot.alt24 = zero_u32;
            slot.alt28 = zero_u32;
            slot.pad2c = zero_u32;
            i += 1;
        }
        self.valid_subp_mask = 0;
        self.valid = false;
        self.ring_total = 0;
        self.ring_next = 0;
        self.ring_stored = 0;
        self.ring_strap = FbpaRingStrapState::Unavailable;
        self.last_event_valid = false;
        self.last_event_dbe = false;
        self.last_event_partition = 0;
        self.last_event_subpartition = 0;
        self.last_event_addr = 0;
        self.last_event_aux = 0;
    }

    /// Installs an explicit captured strap state (provider hook for a future validated
    /// capture path; `Unavailable`/`Refused` keeps the ring fail-closed).
    pub fn set_ring_strap(&mut self, strap: FbpaRingStrapState) {
        self.ring_strap = strap;
    }

    fn normalize_expected(expected_subp_mask: u32) -> u32 {
        if expected_subp_mask == 0 {
            u32::MAX
        } else {
            expected_subp_mask
        }
    }

    fn has_all_expected(expected_subp_mask: u32, effective_valid: u32) -> bool {
        let expected = Self::normalize_expected(expected_subp_mask);
        effective_valid != 0 && (expected & !effective_valid) == 0
    }

    /// Prunes FIFOs/baselines outside `expected_subp_mask` when the active partition mask
    /// narrows, and recomputes `valid`.
    #[inline(never)]
    pub fn reconcile_expected_mask(&mut self, expected_subp_mask: u32) {
        if expected_subp_mask == 0 {
            return;
        }
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u32 = core::hint::black_box(0u32);
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u64 = core::hint::black_box(0u64);
        // hygiene-allow: black_box prevents LLVM from lowering this zero loop to memset
        let zero_u8 = core::hint::black_box(0u8);
        let mut p = 0usize;
        while p < FBPA_ECC_PARTITIONS {
            let mut s = 0usize;
            while s < FBPA_ECC_SUBP {
                let bit = 1u32 << (p * FBPA_ECC_SUBP + s);
                if (expected_subp_mask & bit) == 0 {
                    self.sbe_count[p][s] = zero_u8;
                    self.sbe_dropped[p][s] = zero_u32;
                    self.dbe_count[p][s] = zero_u8;
                    self.dbe_dropped[p][s] = zero_u32;
                    self.last_sbe[p][s] = zero_u64;
                    self.last_dbe[p][s] = zero_u64;
                    let mut i = 0usize;
                    while i < FBPA_ECC_FIFO_CAP {
                        self.sbe_fifo[p][s][i] = zero_u32;
                        self.dbe_fifo[p][s][i] = zero_u32;
                        i += 1;
                    }
                }
                s += 1;
            }
            p += 1;
        }
        self.valid_subp_mask &= expected_subp_mask;
        self.valid = Self::has_all_expected(expected_subp_mask, self.valid_subp_mask);
    }

    fn is_duplicate_dbe_event(&self, p: usize, s: usize, addr: u32, aux: u32) -> bool {
        self.last_event_valid
            && self.last_event_dbe
            && usize::from(self.last_event_partition) == p
            && usize::from(self.last_event_subpartition) == s
            && self.last_event_addr == addr
            && self.last_event_aux == aux
    }

    fn note_last_event(&mut self, p: usize, s: usize, event_dbe: bool, addr: u32, aux: u32) {
        self.last_event_valid = true;
        self.last_event_dbe = event_dbe;
        self.last_event_partition = p as u8;
        self.last_event_subpartition = s as u8;
        self.last_event_addr = addr;
        self.last_event_aux = aux;
    }

    /// Writes one stock 48-byte ring slot and updates `total`/`next`/`stored` only when the
    /// strap preconditions are valid. A key helper failure analog (unavailable/refused strap
    /// or unsupported rows) leaves the slot and counters untouched rather than fabricating a
    /// key, matching `_nv044624rm`'s no-write/no-counter error path. The alternate (SBE) path
    /// writes `+0x20` (`d`), `+0x24` (`0`) and `+0x28` (full `+0x490` word); the normal (DBE)
    /// path writes `+0x00..+0x1f` only and leaves `+0x20..+0x2f` stale.
    fn record_ring_entry(
        &mut self,
        p: usize,
        s: usize,
        event_dbe: bool,
        event: u32,
        addr: u32,
        aux: u32,
        strap_state: FbpaRingStrapState,
    ) {
        let FbpaRingStrapState::Valid(strap) = strap_state else {
            return;
        };
        let subpartition = s as u32;
        let partition_flag = if p == 0 { 0 } else { 4 };
        let Some(key) = gp100_fbpa_ring_key(addr, aux, subpartition, partition_flag, strap.rows)
        else {
            return;
        };
        let slot_idx = usize::from(self.ring_next) & (FBPA_ECC_RING_SLOTS - 1);
        let slot = &mut self.ring_slots[slot_idx];
        slot.key = key;
        slot.addr = addr;
        slot.aux = aux;
        slot.zero = 0;
        slot.partition = p as u32;
        slot.subpartition = subpartition;
        slot.normal = if event_dbe { 1 } else { 0 };
        if !event_dbe {
            slot.alt20 = gp100_fbpa_ring_d(addr, aux, strap.rows);
            slot.alt24 = 0;
            slot.alt28 = event;
        }
        // `+0x2c` is never written by either stock path.
        self.ring_total = self.ring_total.wrapping_add(1);
        self.ring_next = if self.ring_next == (FBPA_ECC_RING_SLOTS as u8 - 1) {
            0
        } else {
            self.ring_next + 1
        };
        if usize::from(self.ring_stored) < FBPA_ECC_RING_SLOTS {
            self.ring_stored += 1;
        }
    }

    fn append_fifo(
        fifo: &mut [u32; FBPA_ECC_FIFO_CAP],
        count: &mut u8,
        dropped: &mut u32,
        candidate: u32,
        new_ring_event: bool,
    ) {
        let len = usize::from(*count).min(FBPA_ECC_FIFO_CAP);
        let mut duplicate = false;
        let mut i = 0usize;
        while i < len {
            if fifo[i] == candidate {
                duplicate = true;
                break;
            }
            i += 1;
        }
        if duplicate && !new_ring_event {
            return;
        }
        if len >= FBPA_ECC_FIFO_CAP {
            *dropped = dropped.saturating_add(1);
            return;
        }
        fifo[len] = candidate;
        *count = (len + 1) as u8;
    }

    /// Applies one poll sample. Readable expected subpartitions update their count baselines
    /// and, when the status path matches event type and count delta, append to the FIFO.
    /// An unstable `+0x4a0` re-read skips that subpartition's update and leaves its baseline
    /// so the next stable poll can record the delta. `valid` requires every expected active
    /// subpartition to have read cleanly.
    pub fn update_from_sample(&mut self, sample: &FbpaFaultSample, expected_subp_mask: u32) {
        self.reconcile_expected_mask(expected_subp_mask);
        self.ring_strap = sample.ring_strap;
        let active = Self::normalize_expected(expected_subp_mask);
        let effective_valid = sample.valid_subp_mask & active;
        let mut p = 0usize;
        while p < FBPA_ECC_PARTITIONS {
            let mut s = 0usize;
            while s < FBPA_ECC_SUBP {
                let bit = 1u32 << (p * FBPA_ECC_SUBP + s);
                if (effective_valid & bit) != 0 {
                    let flags = sample.flags[p][s];
                    let sbe = u64::from(sample.sec[p][s])
                        + if (flags & SAMPLE_SBE_OVERFLOW) != 0 {
                            1u64 << 32
                        } else {
                            0
                        };
                    let dbe = u64::from(sample.ded[p][s])
                        + if (flags & SAMPLE_DBE_OVERFLOW) != 0 {
                            1u64 << 32
                        } else {
                            0
                        };
                    if (sample.stable_subp_mask & bit) != 0 {
                        let sbe_delta = sbe.saturating_sub(self.last_sbe[p][s]);
                        let dbe_delta = dbe.saturating_sub(self.last_dbe[p][s]);
                        self.last_sbe[p][s] = sbe;
                        self.last_dbe[p][s] = dbe;
                        let event_dbe = (flags & SAMPLE_EVENT_DBE) != 0;
                        if (flags & SAMPLE_SBE_STATUS) != 0 && !event_dbe && sbe_delta != 0 {
                            self.record_ring_entry(
                                p,
                                s,
                                false,
                                sample.event[p][s],
                                sample.addr[p][s],
                                sample.aux[p][s],
                                sample.ring_strap,
                            );
                            self.note_last_event(p, s, false, sample.addr[p][s], sample.aux[p][s]);
                            Self::append_fifo(
                                &mut self.sbe_fifo[p][s],
                                &mut self.sbe_count[p][s],
                                &mut self.sbe_dropped[p][s],
                                sample.addr[p][s],
                                true,
                            );
                        }
                        if (flags & SAMPLE_DBE_STATUS) != 0 && event_dbe && dbe_delta != 0 {
                            let duplicate = self.is_duplicate_dbe_event(
                                p,
                                s,
                                sample.addr[p][s],
                                sample.aux[p][s],
                            );
                            if !duplicate {
                                self.record_ring_entry(
                                    p,
                                    s,
                                    true,
                                    sample.event[p][s],
                                    sample.addr[p][s],
                                    sample.aux[p][s],
                                    sample.ring_strap,
                                );
                            }
                            self.note_last_event(p, s, true, sample.addr[p][s], sample.aux[p][s]);
                            Self::append_fifo(
                                &mut self.dbe_fifo[p][s],
                                &mut self.dbe_count[p][s],
                                &mut self.dbe_dropped[p][s],
                                sample.addr[p][s],
                                !duplicate,
                            );
                        }
                    }
                }
                s += 1;
            }
            p += 1;
        }
        self.valid_subp_mask = effective_valid;
        self.valid = Self::has_all_expected(expected_subp_mask, effective_valid);
    }

    /// SBE FIFO entries for a physical partition/subpartition (oldest first).
    pub fn sbe_entries(&self, phys: usize, subp: usize) -> &[u32] {
        let count = usize::from(self.sbe_count[phys][subp]).min(FBPA_ECC_FIFO_CAP);
        &self.sbe_fifo[phys][subp][..count]
    }

    /// DBE FIFO entries for a physical partition/subpartition (oldest first).
    pub fn dbe_entries(&self, phys: usize, subp: usize) -> &[u32] {
        let count = usize::from(self.dbe_count[phys][subp]).min(FBPA_ECC_FIFO_CAP);
        &self.dbe_fifo[phys][subp][..count]
    }

    /// Whether any latest-address ring event was recorded.
    pub fn has_ring_events(&self) -> bool {
        self.ring_total != 0
    }

    /// Small by-value view of one subpartition's FIFO for the `0xc0e10103`/`0104` reply.
    pub fn fifo_view(&self, phys: usize, subp: usize, dbe: bool) -> FbpaFaultFifo {
        let mut view = FbpaFaultFifo::EMPTY;
        view.valid = self.valid;
        if phys >= FBPA_ECC_PARTITIONS || subp >= FBPA_ECC_SUBP {
            return view;
        }
        let (count, entries) = if dbe {
            (self.dbe_count[phys][subp], &self.dbe_fifo[phys][subp])
        } else {
            (self.sbe_count[phys][subp], &self.sbe_fifo[phys][subp])
        };
        view.count = count.min(FBPA_ECC_FIFO_CAP as u8);
        let mut i = 0usize;
        while i < FBPA_ECC_REPLY_CAP && i < usize::from(view.count) {
            view.entries[i] = entries[i];
            i += 1;
        }
        view
    }

    /// Small by-value header of the latest-address ring for `0xc0e10106`. `valid` requires
    /// both a valid fault sample and a valid strap capture so a refused key never reaches the
    /// reply.
    pub fn ring_header(&self) -> FbpaFaultRing {
        FbpaFaultRing {
            valid: self.valid && self.ring_strap.is_valid(),
            total: self.ring_total,
            next: self.ring_next & (FBPA_ECC_RING_SLOTS as u8 - 1),
            stored: self.ring_stored.min(FBPA_ECC_RING_SLOTS as u8),
        }
    }

    /// Writes the `0xc0e10106` ring payload into `out` (the caller's `params+8` slice,
    /// `FBPA_RING_BYTES` bytes): zeroes the payload, then copies the `min(stored, 32)` slots
    /// oldest-to-newest starting at `(stored > 31) ? next : 0`, all accepted (the GP100
    /// `OBJFB+0xe58` filter always returns 1). When the ring is invalid, `out` is untouched
    /// and the returned header has `valid == false`.
    pub fn write_ring_reply(&self, out: &mut [u8]) -> FbpaFaultRing {
        let header = self.ring_header();
        if !header.valid || out.len() < FBPA_RING_BYTES {
            return FbpaFaultRing {
                valid: false,
                total: header.total,
                next: header.next,
                stored: header.stored,
            };
        }
        le::idx::zero(&mut out[..FBPA_RING_BYTES]);
        let limit = usize::from(header.stored).min(FBPA_ECC_RING_SLOTS);
        let start = if header.stored > (FBPA_ECC_RING_SLOTS as u8 - 1) {
            usize::from(header.next)
        } else {
            0
        };
        let mut i = 0usize;
        while i < limit {
            let slot = &self.ring_slots[(start + i) & (FBPA_ECC_RING_SLOTS - 1)];
            let off = i * FBPA_RING_SLOT_BYTES;
            le::idx::put_u64(out, off, slot.key);
            le::idx::put_u32(out, off + 0x08, slot.addr);
            le::idx::put_u32(out, off + 0x0c, slot.aux);
            le::idx::put_u32(out, off + 0x10, slot.zero);
            le::idx::put_u32(out, off + 0x14, slot.partition);
            le::idx::put_u32(out, off + 0x18, slot.subpartition);
            le::idx::put_u32(out, off + 0x1c, slot.normal);
            le::idx::put_u32(out, off + 0x20, slot.alt20);
            le::idx::put_u32(out, off + 0x24, slot.alt24);
            le::idx::put_u32(out, off + 0x28, slot.alt28);
            le::idx::put_u32(out, off + 0x2c, slot.pad2c);
            i += 1;
        }
        FbpaFaultRing {
            valid: true,
            total: header.total,
            next: header.next,
            stored: header.stored,
        }
    }
}

/// Small by-value FIFO view returned by [`FbpaFaultProvider`] to the RM reply (no persistent
/// FIFO reference escapes the provider's lock).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbpaFaultFifo {
    pub valid: bool,
    pub count: u8,
    pub entries: [u32; FBPA_ECC_REPLY_CAP],
}

impl FbpaFaultFifo {
    pub const EMPTY: Self = Self {
        valid: false,
        count: 0,
        entries: [0; FBPA_ECC_REPLY_CAP],
    };
}

/// Small by-value latest-address ring header for `0xc0e10106`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbpaFaultRing {
    pub valid: bool,
    pub total: u32,
    pub next: u8,
    pub stored: u8,
}

impl FbpaFaultRing {
    pub const EMPTY: Self = Self {
        valid: false,
        total: 0,
        next: 0,
        stored: 0,
    };
}

/// Per-GPU provider of the live GP100 FBPA fault state. The kernel implements it over the
/// leaf-lock-protected `LIVE_FBPA_FAULTS` slots; host tests can supply a small state-backed
/// provider without growing `GpuFacts` or `GpuTable`.
pub trait FbpaFaultProvider: Sync {
    fn fbpa_fault_fifo(
        &self,
        _gpu_id: u32,
        _phys: usize,
        _subp: usize,
        _dbe: bool,
    ) -> Option<FbpaFaultFifo> {
        None
    }

    /// Copies the latest-address ring reply payload into `out` (the caller's `params+8`
    /// slice, at least [`FBPA_RING_BYTES`] bytes) and returns its header. When `valid` is
    /// true the provider has zeroed `out[..FBPA_RING_BYTES]` and copied every accepted slot
    /// oldest-to-newest; when `valid` is false `out` is untouched.
    fn fbpa_fault_ring_into(&self, _gpu_id: u32, _out: &mut [u8]) -> Option<FbpaFaultRing> {
        None
    }
}

impl FbpaFaultProvider for FbpaFaultState {
    fn fbpa_fault_fifo(
        &self,
        _gpu_id: u32,
        phys: usize,
        subp: usize,
        dbe: bool,
    ) -> Option<FbpaFaultFifo> {
        Some(self.fifo_view(phys, subp, dbe))
    }

    fn fbpa_fault_ring_into(&self, _gpu_id: u32, out: &mut [u8]) -> Option<FbpaFaultRing> {
        Some(self.write_ring_reply(out))
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::gpu::registers::RegisterIo;
    use nv_rs_abi::NvStatus;
    use std::vec::Vec;

    struct FakeFbpaIo {
        words: Vec<(u32, u32)>,
        reads: Vec<u32>,
        fail_read: Option<u32>,
        second_read: Option<(u32, u32)>,
    }

    impl FakeFbpaIo {
        fn new() -> Self {
            Self {
                words: Vec::new(),
                reads: Vec::new(),
                fail_read: None,
                second_read: None,
            }
        }

        fn with_word(mut self, addr: u32, value: u32) -> Self {
            self.words.push((addr, value));
            self
        }

        fn with_strap(mut self) -> Self {
            self.words.push((FBPA_STRAP_LTC_REG, 0x10));
            self.words.push((FBPA_STRAP_M2245C_REG, 0x2));
            self.words.push((FBPA_STRAP_M22458_REG, 0x2));
            self.words.push((FBPA_STRAP_DRAM_CONFIG1_REG, 0x0200_9000));
            self.words.push((FBPA_STRAP_ECC_GEOMETRY_REG, 3));
            self
        }

        fn word(&self, addr: u32) -> u32 {
            self.words
                .iter()
                .rev()
                .find(|(at, _)| *at == addr)
                .map_or(0, |(_, value)| *value)
        }
    }

    impl RegisterIo for FakeFbpaIo {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            if self.fail_read == Some(offset) {
                return Err(NvStatus(0x51));
            }
            let prior = self.reads.iter().filter(|&&at| at == offset).count();
            self.reads.push(offset);
            if let Some((at, value)) = self.second_read
                && at == offset
                && prior >= 1
            {
                return Ok(value);
            }
            Ok(self.word(offset))
        }

        fn write32(&mut self, _offset: u32, _value: u32) -> Result<(), NvStatus> {
            Ok(())
        }
    }

    fn valid_strap() -> FbpaRingStrap {
        FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0200_9000, 3)
    }

    fn make_sample(
        entries: &[(usize, usize, u32, u32, u32, u32, u32, u32, bool)],
    ) -> FbpaFaultSample {
        let mut sample = FbpaFaultSample::zero();
        sample.ring_strap = FbpaRingStrapState::from_capture(valid_strap());
        for &(p, s, status, event, sec, ded, addr, aux, stable) in entries {
            let bit = 1u32 << (p * FBPA_ECC_SUBP + s);
            let mut flags = SAMPLE_VALID;
            if (status & FBPA_ECC_STATUS_SBE) != 0 {
                flags |= SAMPLE_SBE_STATUS;
            }
            if (status & FBPA_ECC_STATUS_DBE) != 0 {
                flags |= SAMPLE_DBE_STATUS;
            }
            if (status & FBPA_ECC_STATUS_SEC_OVERFLOW) != 0 {
                flags |= SAMPLE_SBE_OVERFLOW;
            }
            if (status & FBPA_ECC_STATUS_DED_OVERFLOW) != 0 {
                flags |= SAMPLE_DBE_OVERFLOW;
            }
            if (event & 1) != 0 {
                flags |= SAMPLE_EVENT_DBE;
            }
            if stable {
                flags |= SAMPLE_STABLE;
                sample.stable_subp_mask |= bit;
            }
            sample.flags[p][s] = flags;
            sample.sec[p][s] = sec;
            sample.ded[p][s] = ded;
            sample.addr[p][s] = addr;
            sample.aux[p][s] = aux;
            sample.event[p][s] = event;
            sample.valid_subp_mask |= bit;
        }
        sample
    }

    fn reg(p: u32, s: u32, off: u32) -> u32 {
        fbpa_fault_register(p, s, off)
    }

    #[test]
    fn fault_register_uses_partition_stride_offset_mask_and_subpartition_stride() {
        assert_eq!(reg(0, 0, FBPA_ECC_STATUS_OFF), 0x0090_0478);
        assert_eq!(
            reg(3, 1, FBPA_ECC_ADDR_OFF),
            0x0090_0000 + 3 * 0x4000 + 0x4a0 + 4
        );
        assert_eq!(
            reg(15, 1, FBPA_ECC_AUX_OFF),
            ((15 + 0x240) << 14) + 0x4a8 + 4
        );
        // `_nv045584rm` masks the offset to 14 bits.
        assert_eq!(reg(1, 0, 0x1234_04a0), reg(1, 0, 0x04a0));
    }

    #[test]
    fn poll_reads_all_subpartition_registers_and_rechecks_address_on_status() {
        let mut io = FakeFbpaIo::new()
            .with_word(reg(0, 0, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_SBE)
            .with_word(reg(0, 0, FBPA_ECC_SEC_COUNT_OFF), 5)
            .with_word(reg(0, 0, FBPA_ECC_DED_COUNT_OFF), 0)
            .with_word(reg(0, 0, FBPA_ECC_EVENT_OFF), 0)
            .with_word(reg(0, 0, FBPA_ECC_ADDR_OFF), 0x1234_5678)
            .with_word(reg(0, 0, FBPA_ECC_AUX_OFF), 0xabcd_0001)
            .with_word(reg(0, 1, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_DBE)
            .with_word(reg(0, 1, FBPA_ECC_SEC_COUNT_OFF), 0)
            .with_word(reg(0, 1, FBPA_ECC_DED_COUNT_OFF), 2)
            .with_word(reg(0, 1, FBPA_ECC_EVENT_OFF), 1)
            .with_word(reg(0, 1, FBPA_ECC_ADDR_OFF), 0x8765_4321)
            .with_word(reg(0, 1, FBPA_ECC_AUX_OFF), 0x0000_00ff);
        let snap = poll_gp100_fbpa_ecc_faults(&mut io, 0b1);
        assert_eq!(snap.valid_subp_mask, 0x3);
        assert_eq!(snap.stable_subp_mask, 0x3);
        assert_ne!(snap.flags[0][0] & SAMPLE_SBE_STATUS, 0);
        assert_eq!(snap.flags[0][0] & SAMPLE_EVENT_DBE, 0);
        assert_eq!(snap.sec[0][0], 5);
        assert_eq!(snap.ded[0][0], 0);
        assert_eq!(snap.addr[0][0], 0x1234_5678);
        assert_eq!(snap.aux[0][0], 0xabcd_0001);
        assert_ne!(snap.flags[0][1] & SAMPLE_DBE_STATUS, 0);
        assert_ne!(snap.flags[0][1] & SAMPLE_EVENT_DBE, 0);
        assert_eq!(snap.sec[0][1], 0);
        assert_eq!(snap.ded[0][1], 2);
        assert_eq!(snap.addr[0][1], 0x8765_4321);
        assert_eq!(snap.aux[0][1], 0x0000_00ff);
        // Both status bits trigger the `+0x4a0` stability re-read.
        assert_eq!(
            io.reads
                .iter()
                .filter(|&&at| at == reg(0, 0, FBPA_ECC_ADDR_OFF))
                .count(),
            2
        );
        assert_eq!(
            io.reads
                .iter()
                .filter(|&&at| at == reg(0, 1, FBPA_ECC_ADDR_OFF))
                .count(),
            2
        );
    }

    #[test]
    fn poll_fails_closed_on_pri_fault_read_error_and_incomplete_mask() {
        let mut io = FakeFbpaIo::new()
            .with_word(reg(0, 0, FBPA_ECC_STATUS_OFF), 0xbad0_0001)
            .with_word(reg(0, 1, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_SBE)
            .with_word(reg(0, 1, FBPA_ECC_ADDR_OFF), 0xffff_ffff);
        let snap = poll_gp100_fbpa_ecc_faults(&mut io, 0b1);
        assert_eq!(snap.valid_subp_mask, 0);

        let mut io = FakeFbpaIo::new()
            .with_word(reg(1, 0, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_SBE)
            .with_word(reg(1, 0, FBPA_ECC_ADDR_OFF), 0x1111_2222)
            .with_word(reg(1, 1, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_DBE)
            .with_word(reg(1, 1, FBPA_ECC_ADDR_OFF), 0x3333_4444);
        io.fail_read = Some(reg(1, 1, FBPA_ECC_DED_COUNT_OFF));
        let snap = poll_gp100_fbpa_ecc_faults(&mut io, 0b10);
        assert_eq!(snap.valid_subp_mask, 1 << 2);
        assert_eq!(snap.stable_subp_mask, 1 << 2);

        let mut io = FakeFbpaIo::new()
            .with_word(reg(2, 0, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_SBE)
            .with_word(reg(2, 0, FBPA_ECC_ADDR_OFF), 0x5555_6666);
        let snap = poll_gp100_fbpa_ecc_faults(&mut io, 0b100);
        assert_eq!(snap.valid_subp_mask, (1 << 4) | (1 << 5));
        assert_eq!(snap.stable_subp_mask, (1 << 4) | (1 << 5));
    }

    #[test]
    fn poll_stability_mismatch_skips_append_and_retries_next_stable_sample() {
        let mut io = FakeFbpaIo::new()
            .with_strap()
            .with_word(reg(0, 0, FBPA_ECC_STATUS_OFF), FBPA_ECC_STATUS_SBE)
            .with_word(reg(0, 0, FBPA_ECC_SEC_COUNT_OFF), 1)
            .with_word(reg(0, 0, FBPA_ECC_ADDR_OFF), 0x1000)
            .with_word(reg(0, 0, FBPA_ECC_AUX_OFF), 0x20)
            .with_word(reg(0, 1, FBPA_ECC_STATUS_OFF), 0);
        io.second_read = Some((reg(0, 0, FBPA_ECC_ADDR_OFF), 0x2000));
        let mut state = FbpaFaultState::EMPTY;
        let mut snap = FbpaFaultSample::zero();
        poll_gp100_fbpa_ecc_faults_into(&mut io, 0b1, &mut snap);
        assert_eq!(snap.valid_subp_mask, 0x3);
        assert_eq!(snap.stable_subp_mask & 1, 0);
        state.update_from_sample(&snap, 0x3);
        assert!(state.valid);
        assert_eq!(state.sbe_entries(0, 0).len(), 0);
        assert_eq!(state.ring_total, 0);

        io.second_read = None;
        poll_gp100_fbpa_ecc_faults_into(&mut io, 0b1, &mut snap);
        assert_eq!(snap.stable_subp_mask, 0x3);
        state.update_from_sample(&snap, 0x3);
        assert_eq!(state.sbe_entries(0, 0), &[0x1000]);
        assert_eq!(state.ring_total, 1);
    }

    #[test]
    fn sbe_dbe_matching_count_delta_and_mismatched_event() {
        let mut state = FbpaFaultState::EMPTY;
        let mut sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 5, 0, 0xaaaa_0001, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        assert!(state.valid);
        assert_eq!(state.sbe_entries(0, 0), &[0xaaaa_0001]);
        assert!(state.dbe_entries(0, 0).is_empty());
        assert_eq!(state.ring_total, 1);

        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_DBE, 1, 5, 2, 0xbbbb_0002, 1, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        assert_eq!(state.sbe_entries(0, 0), &[0xaaaa_0001]);
        assert_eq!(state.dbe_entries(0, 0), &[0xbbbb_0002]);
        assert_eq!(state.ring_total, 2);

        // SBE status with DBE event type is a mismatch: count delta is not appended.
        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 1, 6, 2, 0xcccc_0003, 2, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        assert_eq!(state.sbe_entries(0, 0), &[0xaaaa_0001]);
        assert_eq!(state.ring_total, 2);

        // A matching event later sees only the new delta.
        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 7, 2, 0xdddd_0004, 3, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        assert_eq!(state.sbe_entries(0, 0), &[0xaaaa_0001, 0xdddd_0004]);
        assert_eq!(state.ring_total, 3);
    }

    #[test]
    fn dedupe_uses_ring_event_flag_for_sbe_duplicates_and_dbe_duplicate_key() {
        let mut sbe = FbpaFaultState::EMPTY;
        let mut sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 1, 0, 0x1111, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        sbe.update_from_sample(&sample, 0x3);
        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 2, 0, 0x1111, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        sbe.update_from_sample(&sample, 0x3);
        // SBE always records a new ring event, so the matching address is appended again.
        assert_eq!(sbe.sbe_entries(0, 0), &[0x1111, 0x1111]);
        assert_eq!(sbe.ring_total, 2);

        let mut dbe = FbpaFaultState::EMPTY;
        let mut sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_DBE, 1, 0, 1, 0x2222, 0xaa, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        dbe.update_from_sample(&sample, 0x3);
        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_DBE, 1, 0, 2, 0x2222, 0xaa, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        dbe.update_from_sample(&sample, 0x3);
        // A consecutive DBE event with the same raw key is the duplicate-key case: the ring
        // event flag stays clear and the existing FIFO entry is deduped.
        assert_eq!(dbe.dbe_entries(0, 0), &[0x2222]);
        assert_eq!(dbe.ring_total, 1);
        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_DBE, 1, 0, 3, 0x3333, 0xaa, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        dbe.update_from_sample(&sample, 0x3);
        assert_eq!(dbe.dbe_entries(0, 0), &[0x2222, 0x3333]);
        assert_eq!(dbe.ring_total, 2);
    }

    #[test]
    fn count_delta_zero_does_not_append_and_cap_drops_the_21st_entry() {
        let mut state = FbpaFaultState::EMPTY;
        let mut sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 5, 0, 0x1000, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 5, 0, 0x1000, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        assert_eq!(state.sbe_entries(0, 0), &[0x1000]);
        assert_eq!(state.ring_total, 1);

        let mut state = FbpaFaultState::EMPTY;
        let mut i = 0u32;
        while i < 21 {
            let sample = make_sample(&[
                (0, 0, FBPA_ECC_STATUS_SBE, 0, i + 1, 0, 0x1000 + i, 0, true),
                (0, 1, 0, 0, 0, 0, 0, 0, true),
            ]);
            state.update_from_sample(&sample, 0x3);
            i += 1;
        }
        assert_eq!(state.sbe_entries(0, 0).len(), FBPA_ECC_FIFO_CAP);
        assert_eq!(state.sbe_entries(0, 0)[0], 0x1000);
        assert_eq!(state.sbe_entries(0, 0)[19], 0x1013);
        assert_eq!(state.sbe_dropped[0][0], 1);
    }

    #[test]
    fn incomplete_mask_fails_closed_while_preserving_recorded_entries() {
        let mut state = FbpaFaultState::EMPTY;
        let sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 1, 0, 0x1111, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0x3);
        assert!(state.valid);
        assert_eq!(state.sbe_entries(0, 0), &[0x1111]);

        let partial = make_sample(&[(0, 0, FBPA_ECC_STATUS_SBE, 0, 2, 0, 0x2222, 0, true)]);
        state.update_from_sample(&partial, 0x3);
        assert!(!state.valid);
        assert_eq!(state.valid_subp_mask, 1);
        assert_eq!(state.sbe_entries(0, 0), &[0x1111, 0x2222]);

        let invalid = FbpaFaultSample::zero();
        state.update_from_sample(&invalid, 0x3);
        assert!(!state.valid);
        assert_eq!(state.valid_subp_mask, 0);
        assert_eq!(state.sbe_entries(0, 0), &[0x1111, 0x2222]);

        // An unknown expected mask (0) requires all 32 subpartitions, so a partial sample fails closed.
        state.update_from_sample(&partial, 0);
        assert!(!state.valid);
    }

    #[test]
    fn clear_and_reconcile_filter_expected_mask() {
        let mut state = FbpaFaultState::EMPTY;
        let sample = make_sample(&[
            (0, 0, FBPA_ECC_STATUS_SBE, 0, 1, 0, 0x1111, 0, true),
            (0, 1, 0, 0, 0, 0, 0, 0, true),
            (1, 0, FBPA_ECC_STATUS_DBE, 1, 0, 1, 0x2222, 0, true),
            (1, 1, 0, 0, 0, 0, 0, 0, true),
        ]);
        state.update_from_sample(&sample, 0xf);
        assert!(state.valid);
        assert_eq!(state.sbe_entries(0, 0), &[0x1111]);
        assert_eq!(state.dbe_entries(1, 0), &[0x2222]);
        assert!(state.has_ring_events());

        state.reconcile_expected_mask(0x3);
        assert!(state.valid);
        assert!(state.dbe_entries(1, 0).is_empty());
        assert_eq!(state.sbe_entries(0, 0), &[0x1111]);

        state.clear();
        assert!(!state.valid);
        assert_eq!(state.valid_subp_mask, 0);
        assert!(state.sbe_entries(0, 0).is_empty());
        assert!(state.dbe_entries(1, 0).is_empty());
        assert!(!state.has_ring_events());
        assert_eq!(state.ring_next, 0);
        assert_eq!(state.ring_stored, 0);
        assert_eq!(state.ring_strap, FbpaRingStrapState::Unavailable);
        assert_eq!(state.ring_slots[0], FbpaRingSlot::EMPTY);
    }

    #[test]
    fn ring_key_and_d_match_stock_vectors_rows_9_and_10() {
        // Exact emulation vectors from `3.4` of the REA report (rows=9, expected straps).
        let rows9 = [
            (
                0x0000_0000u32,
                0x0000_0000u32,
                0u32,
                0u32,
                0x0000_0000_0000_0000u64,
                0u32,
            ),
            (0x1234_5678, 0x0000_0000, 0, 0, 0x0000_0008_d147_ec78, 0),
            (0x1234_5678, 0x0000_0000, 1, 4, 0x0000_0008_d147_fd78, 0),
            (0xdead_b000, 0x8000_0001, 0, 0, 0x0000_003a_b6d6_0c00, 1),
            (0xdead_b000, 0x8000_0001, 1, 4, 0x0000_003a_b6d6_1d00, 1),
            (0xffff_ffff, 0xffff_ffff, 1, 4, 0x0000_003f_fff0_dffc, 0x1f),
        ];
        for (addr, aux, sub, pf, key, d) in rows9 {
            assert_eq!(
                gp100_fbpa_ring_key(addr, aux, sub, pf, 9),
                Some(key),
                "rows=9 addr={addr:#x} aux={aux:#x} sub={sub} pf={pf}"
            );
            assert_eq!(gp100_fbpa_ring_d(addr, aux, 9), d);
        }
        // rows=10 uses the shifted PMASK and cl=4 combined field (`3.3`/`4` of the report).
        let rows10 = [
            (
                0x0000_0000u32,
                0x0000_0000u32,
                0u32,
                0u32,
                0x0000_0000_0000_0000u64,
                0u32,
            ),
            (0x1234_5678, 0x0000_0000, 0, 0, 0x0000_0011_a2ae_88f0, 0),
            (0x1234_5678, 0x0000_0000, 1, 4, 0x0000_0011_a2ae_99f0, 0),
            (0xdead_b000, 0x8000_0001, 0, 0, 0x0000_0075_6d98_3100, 1),
            (0xdead_b000, 0x8000_0001, 1, 4, 0x0000_0075_6d98_2000, 1),
            (0xffff_ffff, 0xffff_ffff, 1, 4, 0x0000_007f_fffa_cafc, 0x1f),
        ];
        for (addr, aux, sub, pf, key, d) in rows10 {
            assert_eq!(
                gp100_fbpa_ring_key(addr, aux, sub, pf, 10),
                Some(key),
                "rows=10 addr={addr:#x} aux={aux:#x} sub={sub} pf={pf}"
            );
            assert_eq!(gp100_fbpa_ring_d(addr, aux, 10), d);
        }
        // Undecoded rows tables fail closed instead of reusing rows=9/10 masks.
        assert_eq!(gp100_fbpa_ring_key(0x1234, 0, 0, 0, 8), None);
        assert_eq!(gp100_fbpa_ring_key(0x1234, 0, 0, 0, 11), None);
    }

    #[test]
    fn ring_strap_preconditions_refuse_each_mismatch() {
        let base = valid_strap();
        assert!(base.is_supported());
        assert_eq!(
            FbpaRingStrapState::from_capture(base),
            FbpaRingStrapState::Valid(base)
        );
        let cases = [
            FbpaRingStrap {
                ltc_count: 15,
                ..base
            },
            FbpaRingStrap {
                ltc_count: 17,
                ..base
            },
            FbpaRingStrap { m2245c: 1, ..base },
            FbpaRingStrap { m2245c: 4, ..base },
            FbpaRingStrap {
                m22458_gt1: false,
                ..base
            },
            FbpaRingStrap { memtype: 8, ..base },
            FbpaRingStrap { memtype: 4, ..base },
            FbpaRingStrap { rows: 8, ..base },
            FbpaRingStrap { rows: 11, ..base },
            FbpaRingStrap { width: 8, ..base },
            FbpaRingStrap { flag: 0, ..base },
            FbpaRingStrap {
                state_3c: 2,
                ..base
            },
            FbpaRingStrap {
                state_44: 0x400,
                ..base
            },
        ];
        for strap in cases {
            assert!(!strap.is_supported(), "{strap:?}");
            assert!(
                matches!(
                    FbpaRingStrapState::from_capture(strap),
                    FbpaRingStrapState::Refused(_)
                ),
                "{strap:?}"
            );
        }
        assert!(!FbpaRingStrapState::Unavailable.is_valid());
        assert!(FbpaRingStrapState::Valid(base).is_valid());
    }

    #[test]
    fn ring_strap_decodes_registers_and_capture_refuses_unreadable_or_pri_words() {
        let strap = FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0200_9000, 3);
        assert_eq!(strap.ltc_count, 16);
        assert_eq!(strap.m2245c, 2);
        assert!(strap.m22458_gt1);
        assert_eq!(strap.memtype, 0x10);
        assert_eq!(strap.rows, 9);
        assert_eq!(strap.width, 16);
        assert_eq!(strap.flag, 1);
        assert_eq!(strap.state_3c, 1);
        assert_eq!(strap.state_44, 0x800);
        assert!(strap.is_supported());

        let rows10 = FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0200_a000, 3);
        assert_eq!(rows10.rows, 10);
        assert!(rows10.is_supported());
        assert_eq!(
            FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0100_9000, 3).memtype,
            8
        );
        assert_eq!(
            FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0000_9000, 3).memtype,
            4
        );
        assert_eq!(
            FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0300_9000, 3).memtype,
            0
        );
        assert_eq!(
            FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0200_9000, 1).width,
            8
        );
        assert_eq!(
            FbpaRingStrap::from_registers(0x10, 0x2, 0x2, 0x0200_9000, 2).flag,
            0
        );
        // LTC outside 1..=16 loses S+0x44=0x800 and fails the gate.
        assert_eq!(
            FbpaRingStrap::from_registers(0x11, 0x2, 0x2, 0x0200_9000, 3).state_44,
            0
        );
        assert_eq!(
            FbpaRingStrap::from_registers(0x0, 0x2, 0x2, 0x0200_9000, 3).state_44,
            0
        );

        let mut io = FakeFbpaIo::new().with_strap();
        assert!(matches!(
            capture_gp100_fbpa_ring_strap(&mut io),
            FbpaRingStrapState::Valid(_)
        ));
        let mut io = FakeFbpaIo::new();
        assert!(matches!(
            capture_gp100_fbpa_ring_strap(&mut io),
            FbpaRingStrapState::Refused(_)
        ));
        let mut io = FakeFbpaIo::new().with_strap();
        io.fail_read = Some(FBPA_STRAP_M2245C_REG);
        assert_eq!(
            capture_gp100_fbpa_ring_strap(&mut io),
            FbpaRingStrapState::Unavailable
        );
        let mut io = FakeFbpaIo::new()
            .with_strap()
            .with_word(FBPA_STRAP_LTC_REG, 0xbad0_0001);
        assert_eq!(
            capture_gp100_fbpa_ring_strap(&mut io),
            FbpaRingStrapState::Unavailable
        );
        let mut io = FakeFbpaIo::new()
            .with_strap()
            .with_word(FBPA_STRAP_LTC_REG, 8);
        assert!(matches!(
            capture_gp100_fbpa_ring_strap(&mut io),
            FbpaRingStrapState::Refused(_)
        ));
    }

    fn ring_event_sample(
        p: usize,
        s: usize,
        status: u32,
        event: u32,
        sec: u32,
        ded: u32,
        addr: u32,
        aux: u32,
    ) -> FbpaFaultSample {
        make_sample(&[(p, s, status, event, sec, ded, addr, aux, true)])
    }

    #[test]
    fn ring_slots_follow_stock_layout_wrap_order_and_counters() {
        let mut state = FbpaFaultState::EMPTY;
        let mut i = 0u32;
        while i < 33 {
            let addr = 0x1000 + i;
            let aux = i & 7;
            // SBE alternate path requires event bit 0 clear (`SAMPLE_EVENT_DBE == 0`).
            let event = 0x40 + i * 2;
            let sample = ring_event_sample(0, 0, FBPA_ECC_STATUS_SBE, event, i + 1, 0, addr, aux);
            state.update_from_sample(&sample, 1);
            if i < 31 {
                assert_eq!(state.ring_total, i + 1);
                assert_eq!(state.ring_stored, (i + 1) as u8);
                assert_eq!(state.ring_next, (i + 1) as u8);
            }
            i += 1;
        }
        // 33 events: slot 0 was overwritten by event 32, next=1, stored clamps at 32, total=33.
        assert_eq!(state.ring_total, 33);
        assert_eq!(state.ring_stored, 32);
        assert_eq!(state.ring_next, 1);
        let slot0 = state.ring_slots[0];
        assert_eq!(slot0.addr, 0x1000 + 32);
        assert_eq!(slot0.aux, 32 & 7);
        assert_eq!(slot0.zero, 0);
        assert_eq!(slot0.partition, 0);
        assert_eq!(slot0.subpartition, 0);
        assert_eq!(slot0.normal, 0); // SBE alternate path
        assert_eq!(slot0.alt20, gp100_fbpa_ring_d(slot0.addr, slot0.aux, 9));
        assert_eq!(slot0.alt24, 0);
        assert_eq!(slot0.alt28, 0x40 + 32 * 2);
        assert_eq!(slot0.pad2c, 0);
        assert_eq!(
            slot0.key,
            gp100_fbpa_ring_key(slot0.addr, slot0.aux, 0, 0, 9).unwrap()
        );

        // Oldest-to-newest reply: slot 1..31 then slot 0 (start = next when stored == 32).
        let mut out = [0xa5u8; FBPA_RING_BYTES];
        let header = state.write_ring_reply(&mut out);
        assert!(header.valid);
        assert_eq!(header.total, 33);
        assert_eq!(header.stored, 32);
        assert_eq!(header.next, 1);
        let mut i = 0usize;
        while i < 32 {
            let event = i as u32 + 1; // events 1..32, oldest first
            let off = i * FBPA_RING_SLOT_BYTES;
            assert_eq!(le::idx::u32(&out, off + 0x08), 0x1000 + event);
            assert_eq!(le::idx::u32(&out, off + 0x28), 0x40 + event * 2);
            assert_eq!(
                le::idx::u64(&out, off),
                gp100_fbpa_ring_key(0x1000 + event, event & 7, 0, 0, 9).unwrap()
            );
            i += 1;
        }
    }

    #[test]
    fn ring_normal_path_leaves_alternate_fields_stale_and_alternate_leaves_pad_stale() {
        let mut state = FbpaFaultState::EMPTY;
        // Alternate (SBE) event writes +0x20/+0x24/+0x28 into slot 0.
        let sample = ring_event_sample(
            0,
            0,
            FBPA_ECC_STATUS_SBE,
            0x76,
            1,
            0,
            0xdead_b000,
            0x8000_0001,
        );
        state.update_from_sample(&sample, 1);
        let alt = state.ring_slots[0];
        assert_eq!(alt.normal, 0);
        assert_eq!(alt.alt20, 1);
        assert_eq!(alt.alt24, 0);
        assert_eq!(alt.alt28, 0x76);
        assert_eq!(alt.pad2c, 0);

        // Reuse slot 0 with a normal (DBE) event: only +0x00..+0x1f change, alt fields stay stale.
        state.ring_next = 0;
        let sample = ring_event_sample(0, 0, FBPA_ECC_STATUS_DBE, 0x89, 1, 1, 0x1234_5678, 0);
        state.update_from_sample(&sample, 1);
        let normal = state.ring_slots[0];
        assert_eq!(normal.normal, 1);
        assert_eq!(normal.addr, 0x1234_5678);
        assert_eq!(normal.aux, 0);
        assert_eq!(normal.alt20, 1); // stale from the alternate entry
        assert_eq!(normal.alt24, 0);
        assert_eq!(normal.alt28, 0x76); // stale from the alternate entry
        assert_eq!(normal.pad2c, 0);

        // Alternate path never writes +0x2c, so a non-zero stale pad remains untouched.
        state.ring_slots[0].pad2c = 0xdead_beef;
        state.ring_next = 0;
        let sample = ring_event_sample(0, 0, FBPA_ECC_STATUS_SBE, 0x98, 2, 1, 0x1234_5678, 0);
        state.update_from_sample(&sample, 1);
        let alt2 = state.ring_slots[0];
        assert_eq!(alt2.normal, 0);
        assert_eq!(alt2.alt28, 0x98);
        assert_eq!(alt2.pad2c, 0xdead_beef);
    }

    #[test]
    fn ring_helper_failure_refuses_key_and_keeps_fifo_independent() {
        let mut state = FbpaFaultState::EMPTY;
        let mut sample = ring_event_sample(0, 0, FBPA_ECC_STATUS_SBE, 0x10, 1, 0, 0x1234_5678, 0);
        state.update_from_sample(&sample, 1);
        let before = state.ring_slots[0];
        assert_eq!(state.ring_total, 1);

        // Refused strap: no key, no slot write, no counter update, but the SBE FIFO still appends.
        sample = ring_event_sample(
            0,
            0,
            FBPA_ECC_STATUS_SBE,
            0x20,
            2,
            0,
            0xdead_b000,
            0x8000_0001,
        );
        sample.ring_strap = FbpaRingStrapState::Refused(FbpaRingStrap {
            rows: 8,
            ..valid_strap()
        });
        state.update_from_sample(&sample, 1);
        assert_eq!(state.ring_total, 1);
        assert_eq!(state.ring_next, 1);
        assert_eq!(state.ring_stored, 1);
        assert_eq!(state.ring_slots[0], before);
        assert_eq!(state.ring_slots[1], FbpaRingSlot::EMPTY);
        assert_eq!(state.sbe_entries(0, 0), &[0x1234_5678, 0xdead_b000]);
        assert!(!state.ring_header().valid);

        // Unavailable strap (unreadable/PRI register) is also refused.
        sample.ring_strap = FbpaRingStrapState::Unavailable;
        state.update_from_sample(&sample, 1);
        assert_eq!(state.ring_total, 1);
        assert!(!state.ring_header().valid);
    }

    #[test]
    fn ring_reply_leaves_buffer_untouched_when_invalid_and_zeroes_empty_valid() {
        let mut state = FbpaFaultState::EMPTY;
        let sample = ring_event_sample(0, 0, FBPA_ECC_STATUS_SBE, 0, 1, 0, 0x10, 0);
        state.update_from_sample(&sample, 1);
        // Ring header needs both valid sample state and valid strap capture.
        let mut out = [0xa5u8; FBPA_RING_BYTES];
        state.ring_strap = FbpaRingStrapState::Unavailable;
        let header = state.write_ring_reply(&mut out);
        assert!(!header.valid);
        assert!(out.iter().all(|&b| b == 0xa5));

        // Empty but valid ring zeroes the payload and reports zero stored.
        state.ring_slots = [FbpaRingSlot::EMPTY; FBPA_ECC_RING_SLOTS];
        state.ring_total = 0;
        state.ring_next = 0;
        state.ring_stored = 0;
        state.ring_strap = FbpaRingStrapState::Valid(valid_strap());
        out.fill(0xa5);
        let header = state.write_ring_reply(&mut out);
        assert!(header.valid);
        assert_eq!(header.total, 0);
        assert_eq!(header.stored, 0);
        assert!(out.iter().all(|&b| b == 0));
    }
}
