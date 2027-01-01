//! Pure decode and checked read-only provider for the P100 VFE fuse variables.
//!
//! The VFE 3.x table names `VAR_SENSED_FUSE` variables by VFIELD field ids. A
//! live fuse value can only be read safely when the field mapping is proven:
//! this module maps each variable's value field id and companion version field
//! id to the proven GP100 fuse field/register/word descriptors in
//! `gp100_pmu_tables::fuse_field`, and requires the parsed VFE VFIELD
//! table to agree with that map. An unmapped, ambiguous, conflicting or
//! reserved descriptor refuses the whole decode rather than falling back to a
//! VBIOS default.
//!
//! The provider reads only the value field register through a caller-supplied
//! `read32` closure. It never writes a register, sends a PMU request, uses a
//! transport or reads a BAR0 range: the caller owns the bounded read-only
//! register source. Every read word is checked for a PRI fault or all-ones
//! value before any field extraction, and a read error refuses immediately.
//! Each distinct register is read once per call. The result is
//! [`FusePolicy::Raw`] for every `VAR_SENSED_FUSE` variable in the table;
//! [`FusePolicy::Defaults`] is never returned for live use.
//!
//! Field extraction right-aligns the descriptor's width at its shift and
//! widens the value to 32 bits using the VFE record's signed flag (bit 1 of
//! record byte 12), so `gp100_vfe::FuseInput::Raw`'s `raw as i32` recovers
//! the signed value. The record's 20.12 scale and offset remain in
//! `gp100_vfe`; this module only supplies the raw field value. The record's
//! use-default flag (bit 0 of byte 12) is not honoured: a live read is always
//! required and its raw value is returned, never the VBIOS default. The exact
//! use-default and version-match semantics remain unproven, so the companion
//! version field descriptor is proven and validated but not read.
//!
//! Kernel integration point: the enabled `gp100_plan` runtime
//! (`src/nvidia/kernel/gp100_plan.rs`) reads the live fuses with
//! [`read_live_fuses_into`] over a bounded read-only BAR0 source and validates
//! with `gp100_rail_target::validate_point_raw`, so no decoded table, policy or
//! limit table is passed or returned by value on the kernel path. [`decode_fuses`],
//! [`read_live_fuses`] and [`DecodedFuses`] stay the host-test and checked-live
//! curve token forms of the same decode; no live source, plan field or caller is
//! added here, so the default-off plan keeps its current behavior.
//!
//! Evidence:
//! - `[A]` the seven field ids, bitfield words and registers come from the
//!   GP100 fuse map (`gp100_pmu_tables::FUSE`); the five ids the reference
//!   P100 VBIOS uses (0x07..0x0b) match its VFIELD tables with the inclusive
//!   `stop - start + 1` width stock `_nv000354rm` extracts. The 0x0e/0x0f
//!   entries are the GV100 map values, kept fail-closed against any ROM
//!   VFIELD descriptor that disagrees.
//! - `[A]` VFE 3.x fuse variables carry two VFIELD ids: the value field at
//!   record byte 9 and the companion version field at byte 10, with the
//!   signed flag in byte 12 bit 1; the VBIOS default raw word is not a live
//!   value.
//! - `[U]` live per-card fuse values, the VBIOS use-default flag semantics and
//!   the version-match rule are not established by local static evidence; this
//!   module therefore never substitutes a default and never guesses the
//!   version check.

use super::bar0_poll::is_pri_fault_word;
use super::gp100_perf_tables::{Vfe, MAX_VARIABLES, VAR_SENSED_FUSE};
use super::gp100_pmu_tables::fuse_field;
use super::gp100_rail_target::FusePolicy;
use nv_rs_abi::NvStatus;

/// Proven GP100 fuse registers live in this BAR0 range.
const FUSE_REGISTER_RANGE: core::ops::Range<u32> = 0x2_1000..0x2_2000;

/// A fuse field descriptor: VFIELD id, bitfield word and BAR0 register.
///
/// `word` is the existing GP100 map representation `width << 8 | shift`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FuseField {
    pub id: u8,
    pub word: u32,
    pub register: u32,
}

impl FuseField {
    /// Validate `id`, `word` and `register` as a usable fuse field descriptor.
    ///
    /// Refuses reserved word bits, a zero or over-wide width, a shift outside
    /// 0..32, a field crossing bit 32, and a register that is zero, unaligned,
    /// outside the fuse range or above the BAR0 bound the VFE parser accepts.
    pub fn checked(id: u8, word: u32, register: u32) -> Result<Self, Refusal> {
        let shift = word & 0xff;
        let width = (word >> 8) & 0xff;
        if word >> 16 != 0
            || width == 0
            || width > 32
            || shift >= 32
            || shift + width > 32
            || register == 0
            || register & 3 != 0
            || register >= 0x0100_0000
            || !FUSE_REGISTER_RANGE.contains(&register)
        {
            return Err(Refusal::InvalidField { field: id });
        }
        Ok(Self { id, word, register })
    }

    pub const fn shift(self) -> u8 {
        (self.word & 0xff) as u8
    }

    pub const fn width(self) -> u8 {
        ((self.word >> 8) & 0xff) as u8
    }

    /// Extract this field from a 32-bit register `word`.
    ///
    /// When `signed` is true the field's sign bit is extended to bit 31 so the
    /// result matches what `gp100_vfe` consumes as `raw as i32`.
    pub fn extract(self, word: u32, signed: bool) -> Result<u32, Refusal> {
        let shift = self.shift();
        let width = self.width();
        if self.word >> 16 != 0
            || width == 0
            || width > 32
            || shift >= 32
            || u32::from(shift) + u32::from(width) > 32
        {
            return Err(Refusal::InvalidField { field: self.id });
        }
        let mask = if width == 32 {
            u32::MAX
        } else {
            (1u32 << width) - 1
        };
        let raw = (word >> shift) & mask;
        if signed && width < 32 && raw & (1 << (width - 1)) != 0 {
            Ok(raw | !mask)
        } else {
            Ok(raw)
        }
    }
}

/// One decoded VFE fuse variable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FuseVariable {
    /// VFE variable index.
    pub index: u8,
    /// Value field descriptor (record byte 9).
    pub value: FuseField,
    /// Companion version field descriptor (record byte 10); validated but not
    /// read because the version-match semantics are unproven.
    pub version: FuseField,
    /// VFE record signed flag (byte 12 bit 1).
    pub signed: bool,
}

/// Every `VAR_SENSED_FUSE` variable in one parsed VFE table, decoded to proven
/// descriptors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DecodedFuses {
    vars: [Option<FuseVariable>; MAX_VARIABLES],
    count: u8,
}

impl DecodedFuses {
    pub fn count(&self) -> usize {
        usize::from(self.count)
    }

    pub fn variable(&self, index: u8) -> Option<&FuseVariable> {
        self.vars.get(usize::from(index))?.as_ref()
    }

    pub fn iter(&self) -> impl Iterator<Item = &FuseVariable> {
        self.vars.iter().flatten()
    }

    /// Read every decoded value field through `read32` and return
    /// [`FusePolicy::Raw`].
    ///
    /// A read error or a PRI-fault/all-ones word refuses immediately. Each
    /// distinct register is read once and shared by variables that name it.
    pub fn read_policy(
        &self,
        mut read32: impl FnMut(u32) -> Result<u32, NvStatus>,
    ) -> Result<FusePolicy, Refusal> {
        let mut raw = [None; MAX_VARIABLES];
        let mut cache: [(u32, u32); MAX_VARIABLES] = [(0, 0); MAX_VARIABLES];
        let mut cached = 0usize;
        for variable in self.iter() {
            let register = variable.value.register;
            // Re-validate: `FuseField`'s fields are public, so a descriptor
            // built by hand must not bypass the checked constructor.
            FuseField::checked(variable.value.id, variable.value.word, register)?;
            let word = if let Some(&(_, word)) = cache[..cached]
                .iter()
                .find(|&&(cached_register, _)| cached_register == register)
            {
                word
            } else {
                let word = read32(register).map_err(|status| Refusal::Read { register, status })?;
                if is_pri_fault_word(word) {
                    return Err(Refusal::PriFault { register, word });
                }
                cache[cached] = (register, word);
                cached += 1;
                word
            };
            raw[usize::from(variable.index)] = Some(variable.value.extract(word, variable.signed)?);
        }
        Ok(FusePolicy::Raw(raw))
    }
}

/// Why the fuse table could not be decoded or read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// A `VAR_SENSED_FUSE` variable names a field id that is not in the
    /// proven GP100 fuse map (or is a reserved id), so no live value is
    /// trusted for that variable.
    MissingFuse(u8),
    /// The parsed VFE VFIELD descriptor disagrees with the proven map, or a
    /// variable names the same value and version field id.
    UnprovenFuse { variable: u8, field: u8 },
    /// A VFE fuse variable carries a reserved flag bit.
    ReservedFlag { variable: u8 },
    /// A field descriptor has a reserved word bit, an invalid width/shift or
    /// an invalid register.
    InvalidField { field: u8 },
    /// A fuse register read returned an error.
    Read { register: u32, status: NvStatus },
    /// A fuse register read returned a PRI-fault or all-ones word.
    PriFault { register: u32, word: u32 },
}

fn proven_field(vfe: &Vfe<'_>, variable: u8, id: u8) -> Result<FuseField, Refusal> {
    if id == 0 || id == u8::MAX {
        return Err(Refusal::MissingFuse(variable));
    }
    let (word, register) = fuse_field(id).ok_or(Refusal::MissingFuse(variable))?;
    let field = FuseField::checked(id, word, register)?;
    let (register_index, lo, hi) = vfe.field(id).ok_or(Refusal::MissingFuse(variable))?;
    let width = u32::from(hi)
        .checked_sub(u32::from(lo))
        .and_then(|span| span.checked_add(1))
        .ok_or(Refusal::InvalidField { field: id })?;
    let parsed_word = (width << 8) | u32::from(lo);
    let parsed_register = vfe
        .field_register(register_index)
        .ok_or(Refusal::MissingFuse(variable))?;
    if parsed_word != field.word || parsed_register != field.register {
        return Err(Refusal::UnprovenFuse {
            variable,
            field: id,
        });
    }
    Ok(field)
}

/// Decode every `VAR_SENSED_FUSE` variable in `vfe` to proven descriptors.
///
/// The whole table is refused if any fuse variable is unmapped, ambiguous,
/// conflicts with the parsed VFIELD table or has reserved flags.
pub fn decode_fuses(vfe: &Vfe<'_>) -> Result<DecodedFuses, Refusal> {
    let mut out = DecodedFuses {
        vars: [None; MAX_VARIABLES],
        count: 0,
    };
    for index in 0..vfe.variable_count() as u8 {
        let Some(record) = vfe.variable(index) else {
            continue;
        };
        if record[0] != VAR_SENSED_FUSE {
            continue;
        }
        let flags = record[12];
        if flags & !0x03 != 0 {
            return Err(Refusal::ReservedFlag { variable: index });
        }
        let value_id = record[9];
        let version_id = record[10];
        if value_id == version_id {
            return Err(Refusal::UnprovenFuse {
                variable: index,
                field: value_id,
            });
        }
        let value = proven_field(vfe, index, value_id)?;
        let version = proven_field(vfe, index, version_id)?;
        out.vars[usize::from(index)] = Some(FuseVariable {
            index,
            value,
            version,
            signed: flags & 2 != 0,
        });
        out.count += 1;
    }
    Ok(out)
}

/// Decode every VFE fuse variable and read its live value through `read32`,
/// returning [`FusePolicy::Raw`].
///
/// This never returns [`FusePolicy::Defaults`] and performs no write, PMU or
/// transport call; `read32` is the caller's bounded read-only register source.
pub fn read_live_fuses(
    vfe: &Vfe<'_>,
    read32: impl FnMut(u32) -> Result<u32, NvStatus>,
) -> Result<FusePolicy, Refusal> {
    decode_fuses(vfe)?.read_policy(read32)
}

/// Read every `VAR_SENSED_FUSE` variable in `vfe` into `out` in place.
///
/// The refusals, the decode-before-read order and the read-once rule are
/// [`read_live_fuses`]'s, but neither a decoded table nor a [`FusePolicy`] is
/// materialised: the kernel module reads fuses through this so no large
/// by-value copy is emitted. The table is decoded in full before any register
/// is read, and a variable the table does not name is left as `out` had it.
pub fn read_live_fuses_into(
    vfe: &Vfe<'_>,
    mut read32: impl FnMut(u32) -> Result<u32, NvStatus>,
    out: &mut [Option<u32>; MAX_VARIABLES],
) -> Result<(), Refusal> {
    // First pass: refuse the whole table before a register is read.
    for index in 0..vfe.variable_count() as u8 {
        let Some(record) = vfe.variable(index) else {
            continue;
        };
        if record[0] != VAR_SENSED_FUSE {
            continue;
        }
        let flags = record[12];
        if flags & !0x03 != 0 {
            return Err(Refusal::ReservedFlag { variable: index });
        }
        let value_id = record[9];
        let version_id = record[10];
        if value_id == version_id {
            return Err(Refusal::UnprovenFuse {
                variable: index,
                field: value_id,
            });
        }
        proven_field(vfe, index, value_id)?;
        proven_field(vfe, index, version_id)?;
    }
    // Second pass: read each distinct value register once and store the field.
    let mut words = [0u32; MAX_VARIABLES];
    let mut registers = [0u32; MAX_VARIABLES];
    let mut cached = 0usize;
    for index in 0..vfe.variable_count() as u8 {
        let Some(record) = vfe.variable(index) else {
            continue;
        };
        if record[0] != VAR_SENSED_FUSE {
            continue;
        }
        let field = proven_field(vfe, index, record[9])?;
        let register = field.register;
        let mut slot = 0usize;
        while slot < cached && registers[slot] != register {
            slot += 1;
        }
        let word = if slot < cached {
            words[slot]
        } else {
            let word = read32(register).map_err(|status| Refusal::Read { register, status })?;
            if is_pri_fault_word(word) {
                return Err(Refusal::PriFault { register, word });
            }
            registers[cached] = register;
            words[cached] = word;
            cached += 1;
            word
        };
        out[usize::from(index)] = Some(field.extract(word, record[12] & 2 != 0)?);
    }
    Ok(())
}

#[cfg(test)]
#[path = "gp100_vfe_fuses_tests.rs"]
mod tests;
