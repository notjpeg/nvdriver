//! Tesla P100 (GP100) VOLT PMU board-object group byte encoders: pure,
//! caller-free serializers for the VOLT_DEVICE / VOLT_RAIL / VOLT_POLICY
//! `CMD_SET` windows, gated on
//! [`validate_p100_pmu_clock_tables`](super::gp100_pmu_volt_therm_clk::validate_p100_pmu_clock_tables)
//! shapes and on an explicit `LayoutProvenance` token.
//!
//! Scope: no register or PMU transport access, no live caller. Every
//! emitter validates first and writes nothing on refusal
//! (validate-then-write); there is no partial write. The refusal-only
//! `emit` in
//! [`gp100_pmu_volt_therm_clk`](super::gp100_pmu_volt_therm_clk) stays the
//! gate for the whole VOLT/THERM/CLK family; this module only adds
//! proven-offset entry/header bytes behind the provenance token.
//!
//! Evidence (tags per the P100 VOLT layout analysis):
//! - `[A]` Group geometry (header/entry/region/slots: device 0x10/0x40/0x810,
//!   rail 0x20/0x50/0xa20, policy 0x10/0x20/0x410, 32 slots each) comes from
//!   the stock 580.178.04 constructor registrations, cross-checked against
//!   [`VOLT_GROUPS`](super::gp100_pmu_volt_therm_clk::VOLT_GROUPS).
//! - `[A]` The 12-byte E32 header prefix (bytes `[0x01, 0xff]`, class,
//!   slot-span at +0x04, zero flags at +0x06, occupancy mask at +0x08) is
//!   the proven E32 writer form
//!   ([`write_boardobjgrp_e32_header`](super::pmu_pmgr::write_boardobjgrp_e32_header)).
//!   The +0x06 flags word is `[U]` for P100 (no capture): predicted 0 `[I]`,
//!   which is the value that writer emits.
//! - `[A]` GV100-proven entry cores: the VOLT_DEVICE PWM tail at
//!   +0x1c/+0x20/+0x24/+0x2c/+0x34/+0x38 and the VOLT_RAIL core at
//!   +0x00..+0x4c (five u16 VFE equations, leakage/default/IPC-Vmin/dynamic
//!   bytes, masks, bootVoltageUV at +0x38, domain/devIdx bytes, 3X masks,
//!   adcDevIdx) are the GV100-proven writers in
//!   [`pmu_volt`](super::pmu_volt) (`write_volt_device_pwm_entry`,
//!   `write_volt_rail_logic_entry`, `write_volt_rail_grp_hdr`), applied to
//!   P100 inputs behind `LayoutProvenance`: the proven offsets emit behind
//!   `TEMPLATE`, while the P100-unproven words listed below stay zero under
//!   `TEMPLATE` and only the private `PROVEN` token writes them.
//! - `[I]` P100 application: the SRAM PSV device uses the PWM tail (period
//!   108 MHz / frequency, from
//!   [`VoltageDevice::pwm_period`](super::gp100_voltage::VoltageDevice::pwm_period));
//!   the rail header carries the split-rail HAL byte (1) at +0x0c and the
//!   repeated mask at +0x10. The P100 rail domain numbering (VBIOS LOGIC 0 /
//!   SRAM 1) is mapped explicitly here, never copied from a GV100 byte. The
//!   P100 PWM source maps to THERM_VID_PWM_1 (register pair
//!   0x20348/0x2034c) `[I]`, but its source-code value stays `[U]`.
//! - `[U]` P100-unproven words stay zero under `LayoutProvenance::TEMPLATE`
//!   and are written only behind the private `LayoutProvenance::PROVEN`: the
//!   PSV device type code at +0x00, source at +0x28 and hiOffset at +0x30,
//!   the SRAM rail entry (caller mask, domain/devIdx, 3X masks and
//!   adcDevIdx words) and the VOLT_RAIL header extension (+0x0c/+0x10).
//!   Under `TEMPLATE` the SRAM rail entry and the rail header refuse as
//!   [`Refusal::UnprovenEncoder`].
//! - `[U]` Refused as [`Refusal::UnprovenEncoder`] regardless of
//!   provenance: the LOGIC GPIO-VID device tail (its field assignment is
//!   unproven), the split-rail multi-step policy entry and its header
//!   +0x0c word, and every CLK entry payload. `PROVEN` is a private token
//!   no in-tree caller can mint today; the public
//!   `LayoutProvenance::TEMPLATE` path refuses what it cannot prove.
//!
//! Missing evidence that would lift the `[U]` refusals: one stock
//! VOLT_DEVICE SET window (0x810), one VOLT_RAIL SET window (0xa20) and one
//! VOLT_POLICY SET window (0x410) per P100 image, plus PMU-side type
//! acceptance evidence. The env-gated oracle test (`NV_RS_P100_PM_CAPTURE_DIR`,
//! legacy `P100_PM_CAPTURE_DIR`) loads those windows, asserts the exact
//! lengths 0x810/0xa20/0x410 and diffs the device header, the proven rail
//! header, the PSV device entry and the LOGIC rail entry on both controller
//! strides (34 and 42); it fails closed (skips cleanly) when the directory is
//! absent. A byte-exact capture is still required before any `[U]` word
//! becomes `TEMPLATE` output.

use super::gp100_pmu_volt_therm_clk::{
    group, validate_p100_pmu_clock_tables, Refusal, ValidatedP100, UNIT_CLK, UNIT_VOLT,
};
use super::gp100_vbios_tables::Gp100Tables;
use super::gp100_voltage::{
    VoltageDevice, VoltagePolicy, VoltageRail, DEVICE_PSV, DEVICE_TYPE_1, DOMAIN_HAL_SPLIT_RAIL,
    DOMAIN_LOGIC, DOMAIN_SRAM,
};
use super::gv100_pmu_tables::volt_pwm_step_uv;
use crate::le;

pub const VOLT_DEVICE_HEADER_BYTES: usize = 0x10;
pub const VOLT_DEVICE_ENTRY_BYTES: usize = 0x40;
pub const VOLT_DEVICE_REGION_BYTES: usize = 0x810;
pub const VOLT_RAIL_HEADER_BYTES: usize = 0x20;
pub const VOLT_RAIL_ENTRY_BYTES: usize = 0x50;
pub const VOLT_RAIL_REGION_BYTES: usize = 0xa20;
pub const VOLT_POLICY_HEADER_BYTES: usize = 0x10;
pub const VOLT_POLICY_ENTRY_BYTES: usize = 0x20;
pub const VOLT_POLICY_REGION_BYTES: usize = 0x410;

/// Class bytes for the VOLT groups (stock constructor registrations `[A]`).
pub const CLASS_VOLT_DEVICE: u8 = 0x13;
pub const CLASS_VOLT_RAIL: u8 = 0x12;
pub const CLASS_VOLT_POLICY: u8 = 0x14;

/// Provenance a caller asserts for GV100-proven offsets applied to P100.
///
/// `LayoutProvenance::TEMPLATE` is the only token a caller can construct
/// today: it may use bytes proven for the neighbouring GV100 writers
/// (device PWM tail, rail entry core) but never the P100-unproven header
/// extensions. The proven token is a private associated constant with no
/// public constructor, so the default path is a refusal, not a silent
/// emit, until a zero-diff P100 oracle exists.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayoutProvenance {
    kind: LayoutProvenanceKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LayoutProvenanceKind {
    Template,
    Proven,
}

impl LayoutProvenance {
    /// GV100-proven offsets applied to P100 inputs `[A]`/`[I]`; P100-only
    /// words stay zero (PSV type/source/hiOffset) or refuse (rail header
    /// +0x0c/+0x10, SRAM rail entry, policy header +0x0c).
    pub const TEMPLATE: Self = Self {
        kind: LayoutProvenanceKind::Template,
    };

    /// Byte-exact P100 layout proven by a zero-diff oracle on both images.
    /// Private: constructible only inside this module (and its tests)
    /// until that oracle exists.
    #[allow(dead_code)]
    const PROVEN: Self = Self {
        kind: LayoutProvenanceKind::Proven,
    };

    fn is_proven(self) -> bool {
        self.kind == LayoutProvenanceKind::Proven
    }
}

/// PMU rail domain byte in GV100 numbering (LOGIC = 1).
///
/// The VBIOS domain (LOGIC 0 / SRAM 1) maps explicitly; an unmapped VBIOS
/// domain is refused rather than copied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoltDomain {
    Logic,
    Sram,
}

impl VoltDomain {
    /// Map a VBIOS domain (LOGIC 0 / SRAM 1) to the PMU domain byte.
    /// GV100 numbering: LOGIC = 1 `[A]`; SRAM = 2 by the proven neighbour
    /// `(HAL, idx)` mapping `[A]`. Any other VBIOS domain refuses.
    pub fn from_vbios(domain: u8) -> Result<Self, Refusal> {
        match domain {
            DOMAIN_LOGIC => Ok(Self::Logic),
            DOMAIN_SRAM => Ok(Self::Sram),
            other => Err(Refusal::VoltDeviceDomain(other)),
        }
    }

    /// PMU domain byte written at rail entry +0x3c.
    pub fn pmu_byte(self) -> u8 {
        match self {
            Self::Logic => 0x01,
            Self::Sram => 0x02,
        }
    }
}

fn e32_prefix(buf: &mut [u8], class: u8, slots: u16, mask: u32) {
    // Proven E32 header prefix [A]: reused from the proven writer so the
    // prefix cannot drift from the GV100 form.
    le::idx::zero(buf);
    super::pmu_pmgr::write_boardobjgrp_e32_header(buf, class, slots as u8, mask);
}

fn validate(tables: &Gp100Tables<'_>) -> Result<ValidatedP100, Refusal> {
    validate_p100_pmu_clock_tables(tables)
}

/// Serializes the VOLT_DEVICE group header (0x10 bytes): E32 prefix `[A]`
/// with the validated device mask/slot span. No VOLT_DEVICE extension word
/// is proven, so no provenance token is needed. The +0x06 flags word is
/// `[U]` for P100 (no capture), predicted 0 `[I]` and emitted as the E32
/// writer's zero.
pub fn volt_device_header(
    tables: &Gp100Tables<'_>,
) -> Result<[u8; VOLT_DEVICE_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    let mut out = [0u8; VOLT_DEVICE_HEADER_BYTES];
    e32_prefix(
        &mut out,
        CLASS_VOLT_DEVICE,
        validated.volt.device_slots,
        validated.volt.device_mask,
    );
    Ok(out)
}

/// Serializes the VOLT_RAIL group header (0x20 bytes): E32 prefix `[A]`
/// plus the split-rail HAL byte at +0x0c and the repeated mask at +0x10.
///
/// Those two extension words are GV100-proven `[A]` but only `[I]` for
/// P100, so they are emitted only behind the private proven token.
/// That token is unmintable in-tree today;
/// `LayoutProvenance::TEMPLATE` (and any re-validation
/// failure) refuses and returns no buffer.
pub fn volt_rail_header(
    tables: &Gp100Tables<'_>,
    provenance: LayoutProvenance,
) -> Result<[u8; VOLT_RAIL_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    if validated.volt.domain_hal != DOMAIN_HAL_SPLIT_RAIL {
        return Err(Refusal::VoltHal(validated.volt.domain_hal));
    }
    if !provenance.is_proven() {
        return Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_RAIL,
        });
    }
    // Unreachable today: the proven token cannot be constructed outside
    // this module. Kept so the GV100-proven extension bytes have one
    // obvious home.
    let mut out = [0u8; VOLT_RAIL_HEADER_BYTES];
    let slots = (32 - validated.volt.rail_mask.leading_zeros()) as u16;
    e32_prefix(&mut out, CLASS_VOLT_RAIL, slots, validated.volt.rail_mask);
    out[0x0c] = validated.volt.domain_hal;
    le::idx::put_u32(&mut out, 0x10, validated.volt.rail_mask);
    Ok(out)
}

/// Serializes the VOLT_POLICY group header (0x10 bytes) up to the proven
/// E32 prefix. The +0x0c PERF-core VF-seq policy index is `[U]` for P100
/// (stock value unknown), so this builder refuses until that word is
/// proven; it never zeroes-and-emits it.
pub fn volt_policy_header(
    tables: &Gp100Tables<'_>,
) -> Result<[u8; VOLT_POLICY_HEADER_BYTES], Refusal> {
    let _validated = validate(tables)?;
    Err(Refusal::UnprovenEncoder {
        unit: UNIT_VOLT,
        class: CLASS_VOLT_POLICY,
    })
}

fn refuse_psv_shape(device: &VoltageDevice) -> Result<(), Refusal> {
    // PSV tail preconditions [A]/[I]: the SRAM slot-1 device, a non-zero
    // settle, positive scale (the P100 PSV slope), representable period,
    // and the base voltage inside [min, max].
    let kind = Refusal::VoltDeviceKind {
        domain: device.volt_domain,
        kind: device.kind,
    };
    if device.kind != DEVICE_PSV {
        return Err(kind);
    }
    if device.volt_domain != DOMAIN_SRAM {
        return Err(Refusal::VoltDeviceDomain(device.volt_domain));
    }
    if device.index != 1 || device.settle_time_us == 0 {
        return Err(kind);
    }
    if device.scale_uv <= 0 {
        return Err(kind);
    }
    if device.pwm_period().is_none()
        || device.base_uv < device.min_uv
        || device.base_uv > device.max_uv
    {
        return Err(kind);
    }
    Ok(())
}

/// Serializes the SRAM PSV VOLT_DEVICE entry (0x40 bytes) with the
/// GV100-proven PWM tail `[A]`, applied to P100 inputs `[I]`.
///
/// Writes: switchDelayUs = the device settle at +0x08 (128 µs on P100
/// `[I]`); voltageMin/Max from the device at +0x0c/+0x10; voltStepUV at
/// +0x14 is the sweep-derived PSV step (`volt_pwm_step_uv`, 6250 µV on the
/// fixture `[A]`), never a copied constant or the raw scale; rawPeriod at
/// +0x1c from the 108 MHz source; base/scale at +0x20/+0x24; gpioPin 0xff
/// at +0x2c; sourceLo 0 at +0x34; bTrigger 0 at +0x38.
///
/// Under [`LayoutProvenance::TEMPLATE`] the P100-unproven words stay zero:
/// super.type at +0x00, source at +0x28 (THERM_VID_PWM_1 by the `[I]`
/// domain mapping) and hiOffset at +0x30. The private proven token writes
/// the GV100-proven writer values: type 3 `[A]`, source 5 `[I]` (VID PWM
/// selectors 0x5d->4 / 0x57->5 in the proven resolver) and hiOffset
/// 0xffffffff `[A]`. The switch-delay source word at +0x04 and the
/// type-echo byte at +0x01 are `[U]` for P100 and stay zero under both
/// tokens.
///
/// Only the PSV kind is emitted. The type-1 GPIO-VID device refuses with
/// [`Refusal::UnprovenEncoder`] (see [`emit_volt_device_entry`]), as does
/// any non-PSV, wrong-slot, zero-settle, negative-scale or out-of-bounds
/// input. Nothing is written on refusal.
pub fn emit_psv_device_entry(
    tables: &Gp100Tables<'_>,
    device: &VoltageDevice,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_DEVICE_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    refuse_psv_shape(device)?;
    let bad_kind = Refusal::VoltDeviceKind {
        domain: device.volt_domain,
        kind: device.kind,
    };
    let period = device.pwm_period().ok_or(bad_kind)?;
    let base_uv = i32::try_from(device.base_uv).map_err(|_| bad_kind)?;
    // voltStepUV is sweep-derived from the device's own base/scale/bounds
    // by the proven GV100 helper `[A]`; on the P100 fixture it is
    // 6250 µV, not the 1_000_000 µV raw scale.
    let step_uv = volt_pwm_step_uv(
        period,
        base_uv,
        device.scale_uv,
        device.min_uv,
        device.max_uv,
        device.steps,
        false,
    )
    .ok_or(bad_kind)?;
    let mut buf = [0u8; VOLT_DEVICE_ENTRY_BYTES];
    le::idx::put_u32(&mut buf, 0x08, u32::from(device.settle_time_us));
    le::idx::put_u32(&mut buf, 0x0c, device.min_uv);
    le::idx::put_u32(&mut buf, 0x10, device.max_uv);
    le::idx::put_u32(&mut buf, 0x14, step_uv);
    le::idx::put_u32(&mut buf, 0x1c, period);
    le::idx::put_u32(&mut buf, 0x20, device.base_uv);
    le::idx::put_u32(&mut buf, 0x24, device.scale_uv as u32);
    buf[0x2c] = 0xff; // gpioPin = INVALID [A]
    if provenance.is_proven() {
        // P100 device type code, PWM source and hiOffset are [U] in the
        // layout analysis; only the private proven token writes the
        // GV100-proven writer values.
        buf[0x00] = 0x03; // super.type = VOLT_DEVICE_TYPE_PWM [A]
        buf[0x28] = 0x05; // source = THERM_VID_PWM_1 [I]
        le::idx::put_u32(&mut buf, 0x30, 0xffff_ffff); // hiOffset = INVALID [A]
    }
    // +0x34 sourceLo = 0, +0x38 bTrigger = 0 (already zero).
    out.copy_from_slice(&buf);
    Ok(())
}

/// Serializes one VOLT_DEVICE entry by device kind.
///
/// - PSV (SRAM, P100 slot 1): [`emit_psv_device_entry`] behind TEMPLATE
///   with the P100-unproven words zeroed; the private proven token fills
///   them.
/// - Type-1 GPIO-VID (LOGIC, P100 slot 0): refused
///   [`Refusal::UnprovenEncoder`] under both tokens; its tail field
///   assignment (VID mask / min/max VID / GPIO-line table at
///   +0x14..+0x30) is `[U]` and must not be emitted. The DCB GPIO shape in
///   the parsed tables is re-checked by the validator before this refusal
///   so a mismatched fixture reports the shape error, not the encoder gap.
/// - Any other kind: [`Refusal::VoltDeviceKind`].
///
/// Nothing is written on refusal (validate-then-write).
pub fn emit_volt_device_entry(
    tables: &Gp100Tables<'_>,
    device: &VoltageDevice,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_DEVICE_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    // The validator already re-checked the DCB GPIO shape (VID mask and
    // line count) against the parsed tables before any dispatch below.
    match device.kind {
        DEVICE_PSV => emit_psv_device_entry(tables, device, provenance, out),
        DEVICE_TYPE_1 => {
            // GPIO-VID tail [U]: refuse, write nothing.
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_DEVICE,
            })
        }
        kind => Err(Refusal::VoltDeviceKind {
            domain: device.volt_domain,
            kind,
        }),
    }
}

/// Equation byte -> u16 word: 0xff (none) maps to 0xffff `[A]`.
fn equation_word(index: u8) -> u16 {
    if index == u8::MAX {
        0xffff
    } else {
        u16::from(index)
    }
}

/// Serializes one VOLT_RAIL entry (0x50 bytes) with the GV100-proven rail
/// core `[A]`, applied to P100 inputs `[I]`.
///
/// Writes: super.type 2 at +0x00; the five VFE equations at
/// +0x06..+0x0e (0xff -> 0xffff); leakage power index at +0x10; default
/// volt-device index 0 at +0x11; IPC-Vmin 0xff at +0x12; dynamic power
/// index at +0x13 (0xff = none; the 11-byte P100 rail record names no
/// dynamic equation, so the proven none sentinel is written); clkDomainsProgMask 0 at +0x14;
/// `dev_mask` at +0x18; clkDomainsMask 0 at +0x1c; voltDeltaUV[6] = 0 at
/// +0x20..+0x38; bootVoltageUV at +0x38 (800000 on both P100 rails);
/// PMU domain byte at +0x3c from the explicit
/// [`VoltDomain::from_vbios`] mapping (never a copied GV100 byte);
/// voltDevIdx = the rail's default device index at +0x3d (0 proven);
/// 3X masks 0 at +0x44/+0x48; adcDevIdx 0xffff at +0x4c.
///
/// VFE equations: `[reliability, alt_reliability, over_voltage, boot,
/// vmin, margin]`. The validator checks all six, including boot at eq[3]
/// (enabled on both P100 rails). The GV100-proven rail core has no
/// boot-equation word (only the five at +0x06..+0x0e plus bootVoltageUV at
/// +0x38), so eq[3] is validated and dropped until a P100 VOLT_RAIL
/// capture shows where stock consumes it.
///
/// The LOGIC rail (index 0) is the only proven rail entry: `dev_mask` is
/// caller-supplied (bit 0 is the proven bit). The SRAM rail (index 1)
/// carries `[U]` words (its `voltDevMask` bits, domain/devIdx, 3X masks
/// and adcDevIdx), so under [`LayoutProvenance::TEMPLATE`] it refuses with
/// [`Refusal::UnprovenEncoder`] and writes nothing; only the private
/// proven token emits it. Any other rail index refuses with
/// [`Refusal::VoltRailIndex`]. Nothing is written on refusal.
#[allow(clippy::too_many_arguments)]
pub fn emit_volt_rail_entry(
    tables: &Gp100Tables<'_>,
    rail: &VoltageRail,
    dev_mask: u32,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_RAIL_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let validated = validate(tables)?;
    if dev_mask == 0 || dev_mask & !validated.volt.device_mask != 0 {
        return Err(Refusal::VoltRailDevMask(dev_mask));
    }
    let domain = rail_domain_of(tables, rail)?;
    if domain == VoltDomain::Sram && !provenance.is_proven() {
        return Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_RAIL,
        });
    }
    // VFE equation order in VoltageRail::vfe_equations:
    // [reliability, alt_reliability, over_voltage, boot, vmin, margin].
    // The PMU core has no boot-equation slot; boot voltage is the +0x38
    // word. The proven core carries minimum (+0x0c) and margin (+0x0e).
    let eq = rail.vfe_equations;
    let mut buf = [0u8; VOLT_RAIL_ENTRY_BYTES];
    buf[0x00] = 0x02; // super.type = VOLT_RAIL [A]
    le::idx::put_u16(&mut buf, 0x06, equation_word(eq[0])); // reliability
    le::idx::put_u16(&mut buf, 0x08, equation_word(eq[1])); // alt reliability
    le::idx::put_u16(&mut buf, 0x0a, equation_word(eq[2])); // over-voltage
    le::idx::put_u16(&mut buf, 0x0c, equation_word(eq[4])); // minimum (vmin)
    le::idx::put_u16(&mut buf, 0x0e, equation_word(eq[5])); // margin
    buf[0x10] = rail.power_equation; // leakage power-equation index
    buf[0x11] = 0x00; // voltDevIdxDefault = 0 [A]
    buf[0x12] = 0xff; // voltDevIdxIpcVmin = INVALID [A]
    buf[0x13] = 0xff; // dynamic = none [A] (no slot in the P100 rail record)
    le::idx::put_u32(&mut buf, 0x18, dev_mask); // voltDevMask (caller-supplied)
    le::idx::put_u32(&mut buf, 0x38, rail.boot_uv); // bootVoltageUV (800000) [A]
    buf[0x3c] = domain.pmu_byte(); // voltDomain (explicit mapping, never copied)
    buf[0x3d] = 0x00; // voltDevIdx = 0 [A]
    le::idx::put_u16(&mut buf, 0x4c, 0xffff); // adcDevIdx = INVALID [A]
    out.copy_from_slice(&buf);
    Ok(())
}

/// The domain a rail index drives on the P100 split-rail HAL `[A]`: rail 0
/// = VBIOS LOGIC 0, rail 1 = VBIOS SRAM 1; any other rail index refuses
/// with [`Refusal::VoltRailIndex`] rather than a device-domain error.
fn rail_domain_of(_tables: &Gp100Tables<'_>, rail: &VoltageRail) -> Result<VoltDomain, Refusal> {
    match rail.index {
        0 => VoltDomain::from_vbios(DOMAIN_LOGIC),
        1 => VoltDomain::from_vbios(DOMAIN_SRAM),
        other => Err(Refusal::VoltRailIndex(other)),
    }
}

/// Serializes the split-rail multi-step VOLT_POLICY entry (0x20 bytes).
///
/// The wider multi-step variant (master/slave bytes at +0x06/+0x07, delta
/// u16s at +0x08/+0x0a, settle/intermediate u32s at +0x0c/+0x10) is `[I]`
/// in shape but `[U]` in exact field order, type code and settle encoding,
/// so this emitter always refuses with
/// [`Refusal::UnprovenEncoder`] after re-validating the policy shape
/// (kind 2, LOGIC master / SRAM slave, delta equations present — the same
/// checks [`validate_p100_pmu_clock_tables`] enforces). Nothing is written.
pub fn emit_volt_policy_entry(
    tables: &Gp100Tables<'_>,
    policy: &VoltagePolicy,
    _provenance: LayoutProvenance,
    out: &mut [u8; VOLT_POLICY_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    // Mirror the validator's policy refusals for a caller-built policy
    // that disagrees with the parsed tables (defense in depth).
    let parsed = &tables.voltage.policy;
    if policy.kind != parsed.kind {
        return Err(Refusal::VoltPolicyKind(policy.kind));
    }
    if policy.master_domain != DOMAIN_LOGIC || policy.slave_domain != DOMAIN_SRAM {
        return Err(Refusal::VoltPolicyDomains {
            master: policy.master_domain,
            slave: policy.slave_domain,
        });
    }
    if policy.delta_min_equation == u8::MAX || policy.delta_max_equation == u8::MAX {
        return Err(Refusal::VoltPolicyDelta);
    }
    let _ = out;
    Err(Refusal::UnprovenEncoder {
        unit: UNIT_VOLT,
        class: CLASS_VOLT_POLICY,
    })
}

/// CLK geometry-only check: every CLK entry payload refuses as
/// [`Refusal::UnprovenEncoder`]. Included so the VOLT-encoder module does
/// not silently grow a CLK writer: the GV100 CLK encoders are templates
/// only for P100 (HAL-1 domain identities, two-VF-entry programs, VIN
/// calibration and 34-byte controllers are `[U]`). Geometry (header/entry/
/// region arithmetic) is proven in
/// [`gp100_pmu_volt_therm_clk`](super::gp100_pmu_volt_therm_clk) and is not
/// re-emitted here. Nothing is written.
pub fn emit_clk_entry_refused(
    tables: &Gp100Tables<'_>,
    class: u8,
    _provenance: LayoutProvenance,
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    let _desc = group(UNIT_CLK, class).ok_or(Refusal::UnknownGroup {
        unit: UNIT_CLK,
        class,
    })?;
    Err(Refusal::UnprovenEncoder {
        unit: UNIT_CLK,
        class,
    })
}

#[cfg(test)]
#[path = "gp100_pmu_volt_groups_tests.rs"]
mod tests;
