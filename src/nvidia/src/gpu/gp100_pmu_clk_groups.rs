//! Tesla P100 (GP100) CLK PMU board-object group byte encoders: pure,
//! caller-free serializers for the CLK classes `0x01..0x06` `CMD_SET`
//! windows, gated on
//! [`validate_p100_pmu_clock_tables`](super::gp100_pmu_volt_therm_clk::validate_p100_pmu_clock_tables)
//! shapes and on an explicit [`LayoutProvenance`] token.
//!
//! Scope: no register or PMU transport access. Every emitter validates first
//! and writes nothing on refusal (validate-then-write); there is no partial
//! write. [`LayoutProvenance::TEMPLATE`] refuses every header and entry with
//! [`Refusal::UnprovenEncoder`]; [`LayoutProvenance::p100`] is the production
//! token for the two supported P100 VBIOS shapes (86.00.41.00.06 with
//! 34-byte frequency controllers and a 0x10 base-clock header, and
//! 86.00.4D.00.01 with 42-byte controllers and a 0x12 header) and refuses any
//! other shape or a parsed shape value that differs from the captured layout.
//! The whole-family refusal hook in
//! [`gp100_pmu_volt_therm_clk`](super::gp100_pmu_volt_therm_clk) remains
//! refusal-only for THERM/CLK, and this module's window emitters are the
//! production CLK API.
//!
//! Evidence (tags per the P100 CLK layout analysis):
//! - `[A]` Group geometry (header/entry/region/slots: domain
//!   0x70/0x190/0x3270, program 0x30/0xb0/0xaf80, ADC/VIN 0x30/0x40/0x830,
//!   NAFLL 0x30/0x40/0x830, VF point 0x110/0x20/0x10110, frequency control
//!   0x20/0xe0/0x1c20, 32/255/32/32/2048/32 slots) comes from the stock
//!   580.178.04 constructor registrations, cross-checked against
//!   [`CLK_GROUPS`](super::gp100_pmu_volt_therm_clk::CLK_GROUPS).
//! - `[A]` The common header prefix follows the proven E32 writer
//!   ([`write_boardobjgrp_e32_header`](super::pmu_pmgr::write_boardobjgrp_e32_header)):
//!   bytes `[0x01, tag]`, class, slot span at +0x04, zero flags at +0x06 and
//!   the occupancy mask at +0x08, extended one byte per eight slots for
//!   counts above 32. The per-class kind/tag bytes and header extensions are
//!   the stock P100 writer values captured below.
//! - `[O]` The P100 stock super-surface capture (`86.00.4D.00.01`, stable
//!   across two runs and identical to the parsed 4D radio tables inside the
//!   captured fields) fixes every class:
//!   - DOMAIN `0x70`: kind/tag `1/0xff`, span 10, mask `0x3ff`,
//!     programmable mask `0x137` at +0x0c, sampling 1000 ms at +0x14,
//!     `0xffff` at +0x1a, fixed bytes `0x31/1/1/2` at
//!     +0x1c/+0x1f/+0x20/+0x24 and the `[0, 3, 0xff x14]` tail at
//!     +0x50..+0x60. Each entry uses the captured HAL-1 identity/mask table
//!     (`whichId` at +0x04, `apiMask` at +0x08), type `{3,5,6}` for
//!     fixed/master/slave, the FLL-carrying domain mask for the NAFLL flag
//!     at +0x0c and mode at +0x0d (`1` NAFLL, `0` index 2, else `2`), `3`
//!     at +0x18, program range at +0x1c..+0x1e, ordering nibble at
//!     +0x54/+0x55 (high nibble only when the domain carries an FLL, else
//!     `0xff`), slave mask at +0x5c (master) or master domain at +0x59
//!     (slave). Fixed entries write their fixed MHz at +0x14 and leave
//!     +0x0c zero on P100.
//!   - PROG `0x30`: kind/tag `2/0xff`, span 30, mask `0x3fffffff`,
//!     `0x28` = four slaves and `0x29` = two VF entries. Non-slave entries
//!     write kind `{3,4,1}` at +0x00, source at +0x06, max MHz at +0x08,
//!     param0 at +0x0a when source is 0, OVOC at +0x0d, VF equation 0 at
//!     +0x0e, `0x8e` at +0x0f, the two VF slot ranges at
//!     +0x10/+0x12 and +0x16/+0x18, VF equation 1 at +0x14 and `0xff` at
//!     +0x15. Slaves stop after max MHz. The FLL master-ratio program copies
//!     its eight VBIOS reserved bytes to +0x50..+0x58 and writes `0x70` at
//!     +0x58. Slave records use the captured pad bytes
//!     `[0x60, 0x89, 0x60, 0x89]` at +0x5f/+0x63/+0x67/+0x6b for
//!     master-table programs, and the two-byte slave records at +0x5d+2n
//!     for master-ratio programs.
//!   - ADC/VIN `0x30`: kind/tag `1/3`, span 8, mask `0xff`, version 1 at
//!     +0x0c, `flags0` bit 3 at +0x0d and the count mask at +0x10. Entries
//!     write type 1 at +0x00, device ID at +0x04, VBIOS volt domain at
//!     +0x05, `1` at +0x07, the shared FLL device-bit mask at +0x08 (both
//!     the logic and SRAM VIN references contribute) and the two captured
//!     calibration words at +0x18/+0x1c.
//!   - NAFLL `0x30`: kind/tag `1/1`, span 9, mask `0x1ff`, primary mask
//!     `0x1ff` at +0x0c, LUT step 10000 µV at +0x10, LUT minimum 450000 µV
//!     at +0x14, 80 GPC points at +0x18, parsed FLL max-min frequency at
//!     +0x1a, full mask at +0x1c and non-GPC mask (`full ^ domain-0 FLL
//!     bits`) at +0x20. Entries write type 1, device ID, `fll_params & 0x1f`
//!     at +0x05, logic/SRAM VIN indices at +0x06/+0x07, the domain-0 flag
//!     at +0x08, reference frequency at +0x0a, `1` at +0x0c, the domain
//!     API mask at +0x10, LUT low bits at +0x14, `(lut_params >> 2) & 0xf`
//!     at +0x16, `1` at +0x1c, cutoff at +0x1e, minimum-frequency VFE index
//!     at +0x20, controller index at +0x22, `fll_params` bit 5 at +0x23,
//!     `1` at +0x24 and broadcast `1 << index` at +0x28.
//!   - VF_POINT `0x110`: kind/tag `5/0xff`, span 168, 21 occupancy bytes.
//!     Slots 0..159 are two blocks of 80 type-3 points
//!     `450000 + 10000 * i`; slots 160..167 are type-2 points carrying the
//!     max MHz of the four master-table programs (two VF entries each).
//!   - FREQ_CONTROL `0x20`: kind/tag `1/0xff`, span 9, mask `0x1ff`,
//!     controller sampling 100 ms at +0x0c and zero +0x11. Entries write
//!     type 1, ID at +0x05, mode at +0x06, domain API mask at +0x08,
//!     parameters 5/6 at +0x0c/+0x10, parameters 0..5 at
//!     +0x24..+0x38, slowdown/poison at +0x38/+0x39 and the 42-byte extra
//!     bytes at +0x3a/+0x3c..+0x3e/+0x3e/+0x40..+0x42 (all zero for the
//!     34-byte shape).
//! - `[U]` The two VIN calibration words (`+0x18/+0x1c`) are per-card fuse
//!   calibration, not present in the VBIOS tables, so they are an explicit
//!   caller input ([`AdcCalibration`]); [`LayoutProvenance::p100`] never
//!   invents them. The captured `0x8e`, `0x70`, `[0x60, 0x89]` pad bytes
//!   and the fixed DOMAIN tail words are observed layout constants with
//!   shape gating; their stock semantics remain `[U]`. The 34-byte
//!   controller shape has no separate silicon capture, so its extra-tail
//!   bytes are encoded as zero and the shape is structurally validated only.
//!
//! The env-gated oracle test (`NV_RS_P100_PM_CAPTURE_DIR`, legacy
//! `P100_PM_CAPTURE_DIR`) loads the captured full super-surface or the
//! individual class windows, asserts the exact lengths
//! 0x3270/0xaf80/0x830/0x830/0x10110/0x1c20 and compares the complete
//! encoded windows byte-for-byte on the 42-byte P100 shape; it fails closed
//! (skips cleanly) when the capture is absent. The oracle fixture is built
//! from parsed table fields, not from captured bytes.

use super::gp100_clock_tables::{
    ClockDomain, ClockProgram, FIXED, MASTER, MASTER_RATIO, MASTER_TABLE, PROGRAM_SLAVE, SLAVE,
    SOURCE_FLL,
};
use super::gp100_pmu_volt_groups::P100Shape;
use super::gp100_pmu_volt_therm_clk::{
    validate_p100_pmu_clock_tables, Refusal, ValidatedP100, UNIT_CLK,
};
use super::gp100_vbios_tables::Gp100TableSource;
use crate::le;

pub const CLK_DOMAIN_HEADER_BYTES: usize = 0x70;
pub const CLK_DOMAIN_ENTRY_BYTES: usize = 0x190;
pub const CLK_DOMAIN_REGION_BYTES: usize = 0x3270;
pub const CLK_PROG_HEADER_BYTES: usize = 0x30;
pub const CLK_PROG_ENTRY_BYTES: usize = 0xb0;
pub const CLK_PROG_REGION_BYTES: usize = 0xaf80;
pub const CLK_ADC_VIN_HEADER_BYTES: usize = 0x30;
pub const CLK_ADC_VIN_ENTRY_BYTES: usize = 0x40;
pub const CLK_ADC_VIN_REGION_BYTES: usize = 0x830;
pub const CLK_NAFLL_HEADER_BYTES: usize = 0x30;
pub const CLK_NAFLL_ENTRY_BYTES: usize = 0x40;
pub const CLK_NAFLL_REGION_BYTES: usize = 0x830;
pub const CLK_VF_POINT_HEADER_BYTES: usize = 0x110;
pub const CLK_VF_POINT_ENTRY_BYTES: usize = 0x20;
pub const CLK_VF_POINT_REGION_BYTES: usize = 0x1_0110;
pub const CLK_FREQ_CONTROL_HEADER_BYTES: usize = 0x20;
pub const CLK_FREQ_CONTROL_ENTRY_BYTES: usize = 0xe0;
pub const CLK_FREQ_CONTROL_REGION_BYTES: usize = 0x1c20;

/// Class bytes for the CLK groups (stock constructor registrations `[A]`).
pub const CLASS_CLK_DOMAIN: u8 = 0x01;
pub const CLASS_CLK_PROG: u8 = 0x02;
pub const CLASS_CLK_ADC_VIN: u8 = 0x03;
pub const CLASS_CLK_NAFLL: u8 = 0x04;
pub const CLASS_CLK_VF_POINT: u8 = 0x05;
pub const CLASS_CLK_FREQ_CONTROL: u8 = 0x06;

/// Number of P100 VIN calibration entries (`[A]`/`[O]`).
pub const CLK_ADC_VIN_COUNT: usize = 8;
const _: () =
    assert!(CLK_ADC_VIN_COUNT == super::gp100_pmu_volt_therm_clk::P100_VIN_COUNT as usize);

/// Captured P100 HAL-1 domain identity table `(whichId, apiMask)` indexed by
/// the ten domain slots `[A]/[O]`. The `whichId` words are the static
/// internal domain IDs; the `apiMask` bits are fixed by the P100 capture.
const DOMAIN_IDENTITIES: [(u32, u32); 10] = [
    (0x0d, 0x0000_1000),
    (0x0e, 0x0000_4000),
    (0x15, 0x0000_2000),
    (0x05, 0x0000_0010),
    (0x0f, 0x0000_8000),
    (0x10, 0x0001_0000),
    (0x14, 0x0010_0000),
    (0x13, 0x0008_0000),
    (0x07, 0x0000_0040),
    (0x1a, 0x0020_0000),
];

/// Fixed P100 header words observed in the stock capture `[O]`.
const DOMAIN_HEADER_TAIL: [u8; 16] = [
    0x00, 0x03, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
];
const PROG_SLAVE_COUNT: u8 = 4;
const PROG_VF_COUNT: u8 = 2;
const PROG_MASTER_RATIO_PAD: u8 = 0x8e;
const PROG_SECOND_VF_PAD: u8 = 0xff;
const PROG_FLL_TAIL_WORD: u32 = 0x70;
const PROG_SLAVE_PAD: [u8; 4] = [0x60, 0x89, 0x60, 0x89];
const NAFLL_LUT_STEP_UV: u32 = 10_000;
const NAFLL_LUT_MIN_UV: u32 = 450_000;
const NAFLL_GPC_POINTS: u16 = 80;
const VF_POINT_GPC_POINTS: usize = NAFLL_GPC_POINTS as usize;
const VF_POINT_LUT_MIN_UV: u32 = NAFLL_LUT_MIN_UV;
const VF_POINT_LUT_STEP_UV: u32 = NAFLL_LUT_STEP_UV;
const VF_POINT_LUT_ENTRIES: usize = 2;
const VF_POINT_TYPE_LUT: u8 = 3;
const VF_POINT_TYPE_FIXED: u8 = 2;

/// Fixed shape values the captured P100 CLK layout proves, checked against
/// the parsed tables before a production token is minted or used.
const PROVEN_DOMAIN_MASK: u32 = 0x3ff;
const PROVEN_MASTER_MASK: u32 = 0x101;
const PROVEN_SLAVE_MASK: u32 = 0x36;
const PROVEN_FIXED_MASK: u32 = 0x2c8;
const PROVEN_PROGRAMMABLE_MASK: u32 = 0x137;
const PROVEN_PROGRAM_COUNT: u8 = 30;
const PROVEN_FLL_MASK: u32 = 0x1ff;
const PROVEN_FLL_DOMAIN_MASK: u32 = 0x17;
const PROVEN_VIN_MASK: u32 = 0xff;
const PROVEN_CONTROLLER_MASK: u32 = 0x1ff;
const PROVEN_DOMAIN_SAMPLING_MS: u16 = 1000;
const PROVEN_CONTROLLER_SAMPLING_MS: u16 = 100;
const PROVEN_MASTER_TABLE_PROGRAMS: usize = 4;
const PROVEN_LUT_PROGRAMS: usize = 1;
const PROVEN_TABLE_GAIN_EQUATION: u8 = u8::MAX;
const PROVEN_FLL_GAIN_EQUATION: u8 = 0x4d;

/// Provenance a caller asserts for the P100 CLK byte layout.
///
/// [`LayoutProvenance::TEMPLATE`] refuses every header, entry and window
/// with [`Refusal::UnprovenEncoder`]. [`LayoutProvenance::p100`] is the
/// production token for the two supported P100 VBIOS shapes; it validates
/// the parsed tables against every shape value the captured layout fixes and
/// refuses any other shape or mismatch. Emitters re-check the tables against
/// the token's shape before writing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayoutProvenance {
    shape: Option<P100Shape>,
}

impl LayoutProvenance {
    /// Public token: refuses every P100 CLK encoder.
    pub const TEMPLATE: Self = Self { shape: None };

    /// Production token for either supported P100 VBIOS shape. Validates the
    /// parsed tables against the two captured shapes and the fixed shape
    /// values the capture proves; any mismatch refuses.
    pub fn p100<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<Self, Refusal> {
        Ok(Self {
            shape: Some(proven_shape(tables)?),
        })
    }

    /// The P100 shape this token asserts, or `None` for `TEMPLATE`.
    pub const fn shape(self) -> Option<P100Shape> {
        self.shape
    }
}

/// Captured P100 VIN calibration words for one VIN device ID.
///
/// `word_18` is written at entry `+0x18` and `word_1c` at `+0x1c`. Their
/// source and format are per-card fuse calibration absent from the VBIOS
/// `[U]`, so the caller supplies them; [`LayoutProvenance::p100`] never
/// fabricates them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdcCalibration {
    pub device_id: u8,
    pub word_18: u32,
    pub word_1c: u32,
}

/// VF point placement derived from the parsed clock programs `[O]`.
#[derive(Clone, Copy, Debug)]
struct VfPlan {
    lut_program: u8,
    table_programs: [u8; PROVEN_MASTER_TABLE_PROGRAMS],
    table_count: usize,
    lut_slots: usize,
    vf_count: usize,
}

impl VfPlan {
    fn from_tables<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<Self, Refusal> {
        let programs = tables.clocks().programs.programs();
        let mut table_programs = [0u8; PROVEN_MASTER_TABLE_PROGRAMS];
        let mut table_count = 0;
        let mut lut_count = 0usize;
        let mut lut_program = None;
        for program in programs {
            if program.kind == MASTER_TABLE {
                if table_count >= PROVEN_MASTER_TABLE_PROGRAMS {
                    return Err(Refusal::ClkShapeMismatch);
                }
                if program.vf.iter().any(|vf| {
                    vf.vfe_equation == u8::MAX || vf.gain_equation != PROVEN_TABLE_GAIN_EQUATION
                }) {
                    return Err(Refusal::ClkShapeMismatch);
                }
                table_programs[table_count] = program.index;
                table_count += 1;
            } else if program.kind == MASTER_RATIO && program.source == SOURCE_FLL {
                if lut_program.is_some()
                    || program.vf.iter().any(|vf| {
                        vf.vfe_equation == u8::MAX || vf.gain_equation != PROVEN_FLL_GAIN_EQUATION
                    })
                {
                    return Err(Refusal::ClkShapeMismatch);
                }
                lut_program = Some(program.index);
                lut_count += 1;
            }
        }
        let Some(lut_program) = lut_program else {
            return Err(Refusal::ClkShapeMismatch);
        };
        if table_count != PROVEN_MASTER_TABLE_PROGRAMS || lut_count != PROVEN_LUT_PROGRAMS {
            return Err(Refusal::ClkShapeMismatch);
        }
        let lut_slots = VF_POINT_LUT_ENTRIES * VF_POINT_GPC_POINTS;
        let vf_count = lut_slots + table_count * 2;
        Ok(Self {
            lut_program,
            table_programs,
            table_count,
            lut_slots,
            vf_count,
        })
    }

    fn table_slot(&self, position: usize, vf: usize) -> u16 {
        (self.lut_slots + position * 2 + vf) as u16
    }

    fn vf_range(&self, program: u8, vf: usize) -> Option<(u16, u16)> {
        if program == self.lut_program {
            let first = vf * VF_POINT_GPC_POINTS;
            return Some((first as u16, (first + VF_POINT_GPC_POINTS - 1) as u16));
        }
        let position = self.table_programs[..self.table_count]
            .iter()
            .position(|&index| index == program)?;
        let slot = self.table_slot(position, vf);
        Some((slot, slot))
    }
}

fn validate<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<ValidatedP100, Refusal> {
    validate_p100_pmu_clock_tables(tables)
}

/// Validate the parsed tables against one of the two supported P100 shapes
/// and the fixed shape values the captured CLK layout proves.
fn proven_shape<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<P100Shape, Refusal> {
    let validated = validate(tables)?;
    let clocks = tables.clocks();
    let Some(shape) = P100Shape::from_tables(tables) else {
        return Err(Refusal::UnprovenVbiosShape {
            stride: clocks.controllers.stride,
            base_header: tables.base_clocks().header_size,
        });
    };
    let _plan = VfPlan::from_tables(tables)?;
    let matches = validated.clk.domain_mask == PROVEN_DOMAIN_MASK
        && validated.clk.master_mask == PROVEN_MASTER_MASK
        && validated.clk.slave_mask == PROVEN_SLAVE_MASK
        && validated.clk.fixed_mask == PROVEN_FIXED_MASK
        && validated.clk.programmable_mask == PROVEN_PROGRAMMABLE_MASK
        && validated.clk.program_count == PROVEN_PROGRAM_COUNT
        && validated.clk.fll_mask == PROVEN_FLL_MASK
        && validated.clk.fll_domain_mask == PROVEN_FLL_DOMAIN_MASK
        && validated.clk.vin_mask == PROVEN_VIN_MASK
        && validated.clk.controller_mask == PROVEN_CONTROLLER_MASK
        && clocks.domains.sampling_period_ms == PROVEN_DOMAIN_SAMPLING_MS
        && clocks.controllers.sampling_period_ms == PROVEN_CONTROLLER_SAMPLING_MS;
    if !matches {
        return Err(Refusal::ClkShapeMismatch);
    }
    for controller in clocks.controllers.controllers() {
        if controller.extra[3] != 0 || controller.extra[7] != 0 {
            return Err(Refusal::ClkControllerExtra);
        }
    }
    Ok(shape)
}

fn refuse_template<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    class: u8,
    provenance: LayoutProvenance,
) -> Result<(), Refusal> {
    let Some(asserted) = provenance.shape else {
        return Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class,
        });
    };
    if proven_shape(tables)? != asserted {
        return Err(Refusal::ClkShapeMismatch);
    }
    Ok(())
}

fn check_window_len(expected: usize, got: usize) -> Result<(), Refusal> {
    if got == expected {
        Ok(())
    } else {
        Err(Refusal::BufferLength {
            expected: expected as u32,
            got: got as u32,
        })
    }
}

/// Write the common E32 CLK header prefix plus the per-class kind/tag and
/// extended occupancy bytes for counts above 32 `[A]/[O]`.
fn clk_header(out: &mut [u8], class: u8, kind: u8, tag: u8, count: u8) -> u32 {
    le::idx::zero(out);
    let mask = u32::MAX >> (32 - u32::from(count.min(32)));
    super::pmu_pmgr::write_boardobjgrp_e32_header(out, class, count, mask);
    out[0] = kind;
    out[1] = tag;
    for offset in (32..usize::from(count)).step_by(8) {
        out[8 + offset / 8] = u8::MAX >> (8 - (usize::from(count) - offset).min(8));
    }
    mask
}

/// Serializes the CLK_DOMAIN group header (0x70 bytes): the captured E32
/// prefix and DOMAIN extension words `[O]`.
pub fn clk_domain_header_into<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_DOMAIN_HEADER_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_DOMAIN_HEADER_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_DOMAIN, provenance)?;
    let slots = (32 - validated.clk.domain_mask.leading_zeros()) as u8;
    clk_header(out, CLASS_CLK_DOMAIN, 1, 0xff, slots);
    le::idx::put_u32(out, 0x0c, validated.clk.programmable_mask);
    le::idx::put_u16(out, 0x14, tables.clocks().domains.sampling_period_ms);
    le::idx::put_u16(out, 0x1a, 0xffff);
    out[0x1c] = 0x31;
    out[0x1f] = 1;
    out[0x20] = 1;
    out[0x24] = 2;
    le::idx::copy(&mut out[0x50..0x60], &DOMAIN_HEADER_TAIL);
    Ok(())
}

#[cfg(test)]
pub fn clk_domain_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; CLK_DOMAIN_HEADER_BYTES], Refusal> {
    let mut out = [0u8; CLK_DOMAIN_HEADER_BYTES];
    clk_domain_header_into(tables, provenance, &mut out)?;
    Ok(out)
}

/// Serializes one CLK_DOMAIN entry (0x190 bytes) from the parsed domain
/// `[O]`.
///
/// Only a validated production [`LayoutProvenance::p100`] token emits; a
/// caller-built domain or shape mismatch refuses without writing.
pub fn clk_domain_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    domain: &ClockDomain,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_DOMAIN_ENTRY_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_DOMAIN_ENTRY_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_DOMAIN, provenance)?;
    let clocks = tables.clocks();
    let parsed = clocks
        .domains
        .get(domain.index)
        .ok_or(Refusal::ClkShapeMismatch)?;
    if *parsed != *domain {
        return Err(Refusal::ClkShapeMismatch);
    }
    let (which, api) = *DOMAIN_IDENTITIES
        .get(usize::from(domain.index))
        .ok_or(Refusal::ClkShapeMismatch)?;
    let usage_type = match domain.usage {
        FIXED => 3u8,
        MASTER => 5u8,
        SLAVE => 6u8,
        _ => return Err(Refusal::ClkShapeMismatch),
    };
    // Validate every branch before zeroing or writing `out`.
    let mut slave_mask = 0u32;
    if domain.usage == MASTER {
        for other in clocks.domains.domains() {
            if other.usage == SLAVE && other.master == Some(domain.index) {
                let bit = 1u32
                    .checked_shl(u32::from(other.index))
                    .ok_or(Refusal::ClkShapeMismatch)?;
                slave_mask |= bit;
            }
        }
    }
    let fixed_mhz = match domain.usage {
        FIXED => Some(domain.fixed_mhz.ok_or(Refusal::ClkShapeMismatch)?),
        _ => {
            let _ = domain.programs.ok_or(Refusal::ClkShapeMismatch)?;
            if domain.usage == SLAVE {
                let _ = domain.master.ok_or(Refusal::ClkShapeMismatch)?;
            }
            None
        }
    };
    le::idx::zero(out);
    out[0] = usage_type;
    le::idx::put_u32(out, 4, which);
    le::idx::put_u32(out, 8, api);
    if let Some(mhz) = fixed_mhz {
        le::idx::put_u16(out, 0x14, mhz);
        return Ok(());
    }
    let nafll = validated.clk.fll_domain_mask & (1u32 << domain.index) != 0;
    out[0x0c] = u8::from(nafll);
    out[0x0d] = if nafll {
        1
    } else if domain.index == 2 {
        0
    } else {
        2
    };
    out[0x18] = 3;
    let (first, last) = domain.programs.ok_or(Refusal::ClkShapeMismatch)?;
    out[0x1c] = first;
    out[0x1d] = last;
    out[0x54] = domain.ordering & 0x0f;
    out[0x55] = if nafll { domain.ordering >> 4 } else { 0xff };
    match domain.usage {
        MASTER => le::idx::put_u32(out, 0x5c, slave_mask),
        SLAVE => {
            out[0x59] = domain.master.ok_or(Refusal::ClkShapeMismatch)?;
        }
        _ => return Err(Refusal::ClkShapeMismatch),
    }
    Ok(())
}

/// Serializes the complete CLK_DOMAIN `CMD_SET` window (0x3270 bytes).
///
/// Validates the tables, token and every entry before writing; on refusal
/// `out` is left untouched.
pub fn emit_clk_domain_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(CLK_DOMAIN_REGION_BYTES, out.len())?;
    clk_domain_header_into(tables, provenance, &mut out[..CLK_DOMAIN_HEADER_BYTES])?;
    le::idx::zero(&mut out[CLK_DOMAIN_HEADER_BYTES..]);
    for domain in tables.clocks().domains.domains() {
        let at = CLK_DOMAIN_HEADER_BYTES + usize::from(domain.index) * CLK_DOMAIN_ENTRY_BYTES;
        clk_domain_entry(
            tables,
            domain,
            provenance,
            &mut out[at..at + CLK_DOMAIN_ENTRY_BYTES],
        )?;
    }
    Ok(())
}

/// Serializes the CLK_PROG group header (0x30 bytes) `[O]`.
pub fn clk_prog_header_into<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_PROG_HEADER_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_PROG_HEADER_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_PROG, provenance)?;
    clk_header(out, CLASS_CLK_PROG, 2, 0xff, validated.clk.program_count);
    out[0x28] = PROG_SLAVE_COUNT;
    out[0x29] = PROG_VF_COUNT;
    Ok(())
}

#[cfg(test)]
pub fn clk_prog_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; CLK_PROG_HEADER_BYTES], Refusal> {
    let mut out = [0u8; CLK_PROG_HEADER_BYTES];
    clk_prog_header_into(tables, provenance, &mut out)?;
    Ok(out)
}

/// Serializes one CLK_PROG entry (0xb0 bytes) from the parsed program `[O]`.
pub fn clk_prog_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    program: &ClockProgram,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_PROG_ENTRY_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_PROG_ENTRY_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let _validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_PROG, provenance)?;
    let parsed = tables
        .clocks()
        .programs
        .programs()
        .get(usize::from(program.index))
        .ok_or(Refusal::ClkShapeMismatch)?;
    if parsed != program {
        return Err(Refusal::ClkShapeMismatch);
    }
    let plan = VfPlan::from_tables(tables)?;
    let entry_type = match program.kind {
        MASTER_RATIO => 3u8,
        MASTER_TABLE => 4u8,
        PROGRAM_SLAVE => 1u8,
        _ => return Err(Refusal::ClkShapeMismatch),
    };
    if program.kind != PROGRAM_SLAVE
        && program.reserved != [0; 8]
        && program.index != plan.lut_program
    {
        return Err(Refusal::ClkShapeMismatch);
    }
    le::idx::zero(out);
    out[0] = entry_type;
    out[6] = program.source;
    le::idx::put_u16(out, 8, program.max_mhz);
    if program.source == 0 {
        out[0x0a] = program.param0;
    }
    if program.kind == PROGRAM_SLAVE {
        return Ok(());
    }
    out[0x0d] = u8::from(program.ovoc);
    out[0x0e] = program.vf[0].vfe_equation;
    out[0x0f] = PROG_MASTER_RATIO_PAD;
    for (vf, (first_at, last_at)) in [(0, (0x10, 0x12)), (1, (0x16, 0x18))] {
        let (first, last) = plan.vf_range(program.index, vf).unwrap_or((0xffff, 0xffff));
        le::idx::put_u16(out, first_at, first);
        le::idx::put_u16(out, last_at, last);
    }
    out[0x14] = program.vf[1].vfe_equation;
    out[0x15] = PROG_SECOND_VF_PAD;
    if program.index == plan.lut_program {
        le::idx::copy(&mut out[0x50..0x58], &program.reserved);
        le::idx::put_u32(out, 0x58, PROG_FLL_TAIL_WORD);
    }
    for (slave, entry) in program.slaves.iter().enumerate() {
        if program.kind == MASTER_RATIO {
            let offset = 0x5d + slave * 2;
            out[offset] = entry.domain;
            out[offset + 1] = entry.param as u8;
        } else {
            let offset = 0x5e + slave * 4;
            out[offset] = entry.domain;
            out[offset + 1] = PROG_SLAVE_PAD[slave];
            le::idx::put_u16(out, offset + 2, entry.param & 0x3fff);
        }
    }
    Ok(())
}

/// Serializes the complete CLK_PROG `CMD_SET` window (0xaf80 bytes).
///
/// Validates the tables, token and every entry before writing; on refusal
/// `out` is left untouched.
pub fn emit_clk_prog_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(CLK_PROG_REGION_BYTES, out.len())?;
    clk_prog_header_into(tables, provenance, &mut out[..CLK_PROG_HEADER_BYTES])?;
    le::idx::zero(&mut out[CLK_PROG_HEADER_BYTES..]);
    for program in tables.clocks().programs.programs() {
        let at = CLK_PROG_HEADER_BYTES + usize::from(program.index) * CLK_PROG_ENTRY_BYTES;
        clk_prog_entry(
            tables,
            program,
            provenance,
            &mut out[at..at + CLK_PROG_ENTRY_BYTES],
        )?;
    }
    Ok(())
}

/// Serializes the CLK_ADC_VIN group header (0x30 bytes) `[O]`.
pub fn clk_adc_vin_header_into<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_ADC_VIN_HEADER_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_ADC_VIN_HEADER_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_ADC_VIN, provenance)?;
    let mask = clk_header(out, CLASS_CLK_ADC_VIN, 1, 3, validated.clk.vin_count);
    out[0x0c] = 1;
    out[0x0d] = (tables.clocks().vins.flags0 >> 3) & 1;
    le::idx::put_u32(out, 0x10, mask);
    Ok(())
}

#[cfg(test)]
pub fn clk_adc_vin_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; CLK_ADC_VIN_HEADER_BYTES], Refusal> {
    let mut out = [0u8; CLK_ADC_VIN_HEADER_BYTES];
    clk_adc_vin_header_into(tables, provenance, &mut out)?;
    Ok(out)
}

/// Serializes one CLK_ADC_VIN entry (0x40 bytes) `[O]`, using the caller's
/// captured calibration words for the VIN's device ID.
pub fn clk_adc_vin_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    vin: &super::gp100_clock_tables::Vin,
    calibration: &AdcCalibration,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_ADC_VIN_ENTRY_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_ADC_VIN_ENTRY_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let _validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_ADC_VIN, provenance)?;
    let parsed = tables
        .clocks()
        .vins
        .get(vin.index)
        .ok_or(Refusal::ClkShapeMismatch)?;
    if parsed != vin {
        return Err(Refusal::ClkShapeMismatch);
    }
    if calibration.device_id != vin.device_id {
        return Err(Refusal::ClkAdcCalibration);
    }
    let mut shared = 0u32;
    for fll in tables.clocks().flls.flls() {
        if fll.vin_logic == vin.index || fll.vin_sram == vin.index {
            let bit = 1u32
                .checked_shl(u32::from(fll.device_id))
                .ok_or(Refusal::ClkShapeMismatch)?;
            shared |= bit;
        }
    }
    le::idx::zero(out);
    out[0] = 1;
    out[4] = vin.device_id;
    out[5] = vin.volt_domain;
    out[7] = 1;
    le::idx::put_u32(out, 8, shared);
    le::idx::put_u32(out, 0x18, calibration.word_18);
    le::idx::put_u32(out, 0x1c, calibration.word_1c);
    Ok(())
}

/// Serializes the complete CLK_ADC_VIN `CMD_SET` window (0x830 bytes).
///
/// `calibration` must cover each parsed P100 VIN device ID exactly once;
/// any missing, duplicate or unknown ID refuses [`Refusal::ClkAdcCalibration`]
/// without writing. On any refusal `out` is left untouched.
pub fn emit_clk_adc_vin_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    calibration: &[AdcCalibration; CLK_ADC_VIN_COUNT],
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(CLK_ADC_VIN_REGION_BYTES, out.len())?;
    if usize::from(tables.clocks().vins.count()) != CLK_ADC_VIN_COUNT {
        return Err(Refusal::ClkShapeMismatch);
    }
    for vin in tables.clocks().vins.vins() {
        if calibration
            .iter()
            .filter(|entry| entry.device_id == vin.device_id)
            .count()
            != 1
        {
            return Err(Refusal::ClkAdcCalibration);
        }
    }
    clk_adc_vin_header_into(tables, provenance, &mut out[..CLK_ADC_VIN_HEADER_BYTES])?;
    le::idx::zero(&mut out[CLK_ADC_VIN_HEADER_BYTES..]);
    for vin in tables.clocks().vins.vins() {
        let entry = calibration
            .iter()
            .find(|entry| entry.device_id == vin.device_id)
            .ok_or(Refusal::ClkAdcCalibration)?;
        let at = CLK_ADC_VIN_HEADER_BYTES + usize::from(vin.index) * CLK_ADC_VIN_ENTRY_BYTES;
        clk_adc_vin_entry(
            tables,
            vin,
            entry,
            provenance,
            &mut out[at..at + CLK_ADC_VIN_ENTRY_BYTES],
        )?;
    }
    Ok(())
}

/// Serializes the CLK_NAFLL group header (0x30 bytes) `[O]`.
pub fn clk_nafll_header_into<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_NAFLL_HEADER_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_NAFLL_HEADER_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_NAFLL, provenance)?;
    let clocks = tables.clocks();
    let mask = clk_header(out, CLASS_CLK_NAFLL, 1, 1, validated.clk.fll_count);
    let mut gpc_mask = 0u32;
    for fll in clocks.flls.flls() {
        if fll.domain == 0 {
            gpc_mask |= 1u32
                .checked_shl(u32::from(fll.index))
                .ok_or(Refusal::ClkShapeMismatch)?;
        }
    }
    le::idx::put_u32(out, 0x0c, mask);
    le::idx::put_u32(out, 0x10, NAFLL_LUT_STEP_UV);
    le::idx::put_u32(out, 0x14, NAFLL_LUT_MIN_UV);
    le::idx::put_u16(out, 0x18, NAFLL_GPC_POINTS);
    le::idx::put_u16(out, 0x1a, clocks.flls.max_min_freq_mhz);
    le::idx::put_u32(out, 0x1c, mask);
    le::idx::put_u32(out, 0x20, mask ^ gpc_mask);
    Ok(())
}

#[cfg(test)]
pub fn clk_nafll_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; CLK_NAFLL_HEADER_BYTES], Refusal> {
    let mut out = [0u8; CLK_NAFLL_HEADER_BYTES];
    clk_nafll_header_into(tables, provenance, &mut out)?;
    Ok(out)
}

/// Serializes one CLK_NAFLL entry (0x40 bytes) from the parsed FLL `[O]`.
pub fn clk_nafll_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    fll: &super::gp100_clock_tables::Fll,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_NAFLL_ENTRY_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_NAFLL_ENTRY_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let _validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_NAFLL, provenance)?;
    let parsed = tables
        .clocks()
        .flls
        .flls()
        .find(|parsed| parsed.index == fll.index)
        .ok_or(Refusal::ClkShapeMismatch)?;
    if parsed != fll {
        return Err(Refusal::ClkShapeMismatch);
    }
    let (_, api) = *DOMAIN_IDENTITIES
        .get(usize::from(fll.domain))
        .ok_or(Refusal::ClkShapeMismatch)?;
    let broadcast = 1u32
        .checked_shl(u32::from(fll.index))
        .ok_or(Refusal::ClkShapeMismatch)?;
    let fll_params_lo = fll.fll_params as u8;
    le::idx::zero(out);
    out[0] = 1;
    out[4] = fll.device_id;
    out[5] = fll_params_lo & 0x1f;
    out[6] = fll.vin_logic;
    out[7] = fll.vin_sram;
    out[8] = u8::from(fll.domain == 0);
    le::idx::put_u16(out, 0x0a, fll.ref_freq_mhz);
    le::idx::put_u16(out, 0x0c, 1);
    le::idx::put_u32(out, 0x10, api);
    out[0x14] = fll.lut_params as u8 & 3;
    le::idx::put_u16(out, 0x16, (fll.lut_params >> 2) & 0xf);
    out[0x1c] = 1;
    le::idx::put_u16(out, 0x1e, fll.ffr_cutoff_mhz);
    le::idx::put_u16(
        out,
        0x20,
        if fll.min_freq_vfe_equation == 0xff {
            0xffff
        } else {
            u16::from(fll.min_freq_vfe_equation)
        },
    );
    out[0x22] = fll.freq_controller;
    out[0x23] = (fll_params_lo >> 5) & 1;
    out[0x24] = 1;
    le::idx::put_u32(out, 0x28, broadcast);
    Ok(())
}

/// Serializes the complete CLK_NAFLL `CMD_SET` window (0x830 bytes).
///
/// Validates the tables, token and every entry before writing; on refusal
/// `out` is left untouched.
pub fn emit_clk_nafll_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(CLK_NAFLL_REGION_BYTES, out.len())?;
    clk_nafll_header_into(tables, provenance, &mut out[..CLK_NAFLL_HEADER_BYTES])?;
    le::idx::zero(&mut out[CLK_NAFLL_HEADER_BYTES..]);
    for fll in tables.clocks().flls.flls() {
        let at = CLK_NAFLL_HEADER_BYTES + usize::from(fll.index) * CLK_NAFLL_ENTRY_BYTES;
        clk_nafll_entry(
            tables,
            fll,
            provenance,
            &mut out[at..at + CLK_NAFLL_ENTRY_BYTES],
        )?;
    }
    Ok(())
}

/// Serializes the CLK_VF_POINT group header (0x110 bytes) `[O]`.
pub fn clk_vf_point_header_into<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_VF_POINT_HEADER_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_VF_POINT_HEADER_BYTES as u32,
            got: out.len() as u32,
        });
    }
    validate(tables)?;
    refuse_template(tables, CLASS_CLK_VF_POINT, provenance)?;
    let plan = VfPlan::from_tables(tables)?;
    let count = u8::try_from(plan.vf_count).map_err(|_| Refusal::ClkShapeMismatch)?;
    clk_header(out, CLASS_CLK_VF_POINT, 5, 0xff, count);
    Ok(())
}

#[cfg(test)]
pub fn clk_vf_point_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; CLK_VF_POINT_HEADER_BYTES], Refusal> {
    let mut out = [0u8; CLK_VF_POINT_HEADER_BYTES];
    clk_vf_point_header_into(tables, provenance, &mut out)?;
    Ok(out)
}

/// Serializes the complete CLK_VF_POINT `CMD_SET` window (0x10110 bytes):
/// two 80-point type-3 LUT blocks followed by the eight type-2 fixed points
/// for the four master-table programs `[O]`.
///
/// Validates the tables and token before writing; on refusal `out` is left
/// untouched.
pub fn emit_clk_vf_point_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(CLK_VF_POINT_REGION_BYTES, out.len())?;
    clk_vf_point_header_into(tables, provenance, &mut out[..CLK_VF_POINT_HEADER_BYTES])?;
    let plan = VfPlan::from_tables(tables)?;
    let programs = tables.clocks().programs.programs();
    for &index in &plan.table_programs[..plan.table_count] {
        let _ = programs
            .get(usize::from(index))
            .ok_or(Refusal::ClkShapeMismatch)?;
    }
    if VF_POINT_LUT_ENTRIES * VF_POINT_GPC_POINTS + plan.table_count * 2 != plan.vf_count {
        return Err(Refusal::ClkShapeMismatch);
    }
    le::idx::zero(&mut out[CLK_VF_POINT_HEADER_BYTES..]);
    let mut slot = 0usize;
    for _ in 0..VF_POINT_LUT_ENTRIES {
        for point in 0..VF_POINT_GPC_POINTS {
            let at = CLK_VF_POINT_HEADER_BYTES + slot * CLK_VF_POINT_ENTRY_BYTES;
            let entry = &mut out[at..at + CLK_VF_POINT_ENTRY_BYTES];
            entry[0] = VF_POINT_TYPE_LUT;
            le::idx::put_u32(
                entry,
                8,
                VF_POINT_LUT_MIN_UV + point as u32 * VF_POINT_LUT_STEP_UV,
            );
            slot += 1;
        }
    }
    for &index in &plan.table_programs[..plan.table_count] {
        let program = programs
            .get(usize::from(index))
            .ok_or(Refusal::ClkShapeMismatch)?;
        for _ in 0..2 {
            let at = CLK_VF_POINT_HEADER_BYTES + slot * CLK_VF_POINT_ENTRY_BYTES;
            let entry = &mut out[at..at + CLK_VF_POINT_ENTRY_BYTES];
            entry[0] = VF_POINT_TYPE_FIXED;
            le::idx::put_u16(entry, 6, program.max_mhz);
            slot += 1;
        }
    }
    Ok(())
}

/// Serializes the CLK_FREQ_CONTROL group header (0x20 bytes) `[O]`.
pub fn clk_freq_control_header_into<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_FREQ_CONTROL_HEADER_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_FREQ_CONTROL_HEADER_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_FREQ_CONTROL, provenance)?;
    clk_header(
        out,
        CLASS_CLK_FREQ_CONTROL,
        1,
        0xff,
        validated.clk.controller_count,
    );
    le::idx::put_u32(
        out,
        0x0c,
        u32::from(tables.clocks().controllers.sampling_period_ms),
    );
    Ok(())
}

#[cfg(test)]
pub fn clk_freq_control_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; CLK_FREQ_CONTROL_HEADER_BYTES], Refusal> {
    let mut out = [0u8; CLK_FREQ_CONTROL_HEADER_BYTES];
    clk_freq_control_header_into(tables, provenance, &mut out)?;
    Ok(out)
}

/// Serializes one CLK_FREQ_CONTROL entry (0xe0 bytes) from the parsed
/// frequency controller `[O]`.
pub fn clk_freq_control_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    controller: &super::gp100_clock_tables::FreqController,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    if out.len() != CLK_FREQ_CONTROL_ENTRY_BYTES {
        return Err(Refusal::BufferLength {
            expected: CLK_FREQ_CONTROL_ENTRY_BYTES as u32,
            got: out.len() as u32,
        });
    }
    let _validated = validate(tables)?;
    refuse_template(tables, CLASS_CLK_FREQ_CONTROL, provenance)?;
    let parsed = tables
        .clocks()
        .controllers
        .get(controller.index)
        .ok_or(Refusal::ClkShapeMismatch)?;
    let mut differs = parsed.index != controller.index
        || parsed.domain != controller.domain
        || parsed.id != controller.id
        || parsed.freq_mode != controller.freq_mode
        || parsed.slowdown_pct_min != controller.slowdown_pct_min
        || parsed.poison != controller.poison;
    for n in 0..7 {
        differs |= parsed.params[n] != controller.params[n];
    }
    for n in 0..8 {
        differs |= parsed.extra[n] != controller.extra[n];
    }
    if differs {
        return Err(Refusal::ClkShapeMismatch);
    }
    if controller.extra[3] != 0 || controller.extra[7] != 0 {
        return Err(Refusal::ClkControllerExtra);
    }
    let (_, api) = *DOMAIN_IDENTITIES
        .get(usize::from(controller.domain))
        .ok_or(Refusal::ClkShapeMismatch)?;
    le::idx::zero(out);
    out[0] = 1;
    out[5] = controller.id;
    out[6] = controller.freq_mode;
    le::idx::put_u32(out, 8, api);
    le::idx::put_u32(out, 0x0c, controller.params[5]);
    le::idx::put_u32(out, 0x10, controller.params[6]);
    for (n, &param) in controller.params[..5].iter().enumerate() {
        le::idx::put_u32(out, 0x24 + 4 * n, param);
    }
    out[0x38] = controller.slowdown_pct_min;
    out[0x39] = controller.poison;
    out[0x3a] = controller.extra[4];
    out[0x3c] = controller.extra[5];
    out[0x3d] = controller.extra[6];
    out[0x3e] = controller.extra[0];
    out[0x40] = controller.extra[1];
    out[0x41] = controller.extra[2];
    Ok(())
}

/// Serializes the complete CLK_FREQ_CONTROL `CMD_SET` window (0x1c20 bytes).
///
/// Validates the tables, token and every entry before writing; on refusal
/// `out` is left untouched.
pub fn emit_clk_freq_control_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(CLK_FREQ_CONTROL_REGION_BYTES, out.len())?;
    clk_freq_control_header_into(
        tables,
        provenance,
        &mut out[..CLK_FREQ_CONTROL_HEADER_BYTES],
    )?;
    le::idx::zero(&mut out[CLK_FREQ_CONTROL_HEADER_BYTES..]);
    for controller in tables.clocks().controllers.controllers() {
        let at = CLK_FREQ_CONTROL_HEADER_BYTES
            + usize::from(controller.index) * CLK_FREQ_CONTROL_ENTRY_BYTES;
        clk_freq_control_entry(
            tables,
            controller,
            provenance,
            &mut out[at..at + CLK_FREQ_CONTROL_ENTRY_BYTES],
        )?;
    }
    Ok(())
}

#[cfg(test)]
#[path = "gp100_pmu_clk_groups_tests.rs"]
pub(super) mod tests;
