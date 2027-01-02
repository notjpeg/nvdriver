//! Tesla P100 (GP100) VOLT PMU board-object group byte encoders: pure,
//! caller-free serializers for the VOLT_DEVICE / VOLT_RAIL / VOLT_POLICY
//! `CMD_SET` windows, gated on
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
//! production VOLT API.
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
//! - `[O]` Two stock super-surface captures from two P100 cards (both VBIOS
//!   86.00.4D.00.01) are byte-identical and fix the previously `[U]` words on
//!   all three VOLT groups:
//!   - VOLT_DEVICE header extension +0x0c..+0x0f is zero. Slot 0 (type-1
//!     GPIO-VID) writes the VBIOS device fields, the unsigned step magnitude
//!     at +0x14 (6250, the magnitude of the signed -6250 scale), the signed
//!     scale at +0x20 and the DCB GPIO VID lines resolved in VID0..VID7
//!     order followed by the 0xff sentinel at +0x24..+0x2b. Slot 1 (PSV/PWM)
//!     writes super.type 3 at +0x00, source 5 at +0x28 and hiOffset
//!     0xffffffff at +0x30 with the PWM tail.
//!   - VOLT_RAIL header extension is +0x0c = split-rail HAL 1, +0x10 =
//!     occupancy mask 3, +0x14 = 0, +0x18..+0x1f = 0. Each entry writes the
//!     five VFE equations (the parsed boot equation is dropped), the power
//!     equation, default device index 0/1, +0x14 = 0, +0x18 = the
//!     caller-supplied device mask, +0x1c = the clocks table's programmable
//!     domain mask (0x137), six zero delta words, boot word +0x38 = 0 (the
//!     parsed 800000 uV boot value is not serialized there), +0x3c = 0,
//!     +0x3d = the PMU domain byte (1 LOGIC / 2 SRAM), +0x40 = 0, 3X masks
//!     +0x44 = 0xffff0000 and +0x48 = 0x0000ffff, and adcDevIdx +0x4c = 0.
//!   - VOLT_POLICY header +0x0c is the parsed PERF-core policy index (0).
//!     Slot 0 writes type 2, LOGIC master 0 / SRAM slave 1, delta equations
//!     0/1, zero words at +0x0c/+0x10 and the parsed intermediate settle
//!     time 128 at +0x14.
//! - `[I]/[O]` The device +0x14 step word has no isolated static
//!   assignment; its captured 6250 equals the magnitude of the type-1 scale
//!   and the sweep-derived PSV step (`volt_pwm_step_uv`), which is what the
//!   two encoders derive. The rail clock-domain array at +0x1c is derived
//!   from the parsed clocks table (`master_mask | slave_mask`), not copied
//!   from the capture.
//! - `[O]` The captured layout is proven for both supported P100 VBIOS shapes:
//!   the fixture-derived 86.00.41.00.06 shape and the captured 86.00.4D.00.01
//!   shape encode the complete 0x810/0xa20/0x410 windows byte-for-byte on both
//!   controller strides (34 and 42). [`LayoutProvenance::p100`] validates the
//!   parsed shape values the captured layout fixes (device and rail masks,
//!   exact GPIO VID mask 0x7f, policy header 0, delta equations 0/1, power
//!   equations 0/1, programmable domain mask 0x137 and policy settle 128) and
//!   refuses a mismatch; `TEMPLATE` still refuses as
//!   [`Refusal::UnprovenEncoder`].
//!
//! The env-gated oracle test (`NV_RS_P100_PM_CAPTURE_DIR`, legacy
//! `P100_PM_CAPTURE_DIR`) loads the three captured SET windows, asserts the
//! exact lengths 0x810/0xa20/0x410 and compares the complete encoded windows
//! byte-for-byte on both supported shapes; it fails closed (skips cleanly)
//! when the directory is absent. The oracle fixture is derived from the parsed
//! VBIOS fixture tables, not from captured bytes.

use super::gp100_pmu_volt_therm_clk::{
    group, validate_p100_pmu_clock_tables, Refusal, ValidatedP100, UNIT_CLK, UNIT_VOLT,
};
use super::gp100_vbios_tables::Gp100TableSource;
use super::gp100_voltage::{
    GpioVoltage, VoltageDevice, VoltagePolicy, VoltageRail, DEVICE_PSV, DEVICE_TYPE_1,
    DOMAIN_HAL_SPLIT_RAIL, DOMAIN_LOGIC, DOMAIN_SRAM,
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

/// Constant P100 VOLT encoder words observed in the stock capture `[O]`.
const VOLT_DEVICE_SUPER_TYPE_PWM: u8 = 3;
const VOLT_DEVICE_PWM_SOURCE: u8 = 5;
const VOLT_DEVICE_HI_OFFSET_INVALID: u32 = 0xffff_ffff;
const VOLT_DEVICE_GPIO_PIN_INVALID: u8 = 0xff;
const VOLT_RAIL_3X_MASK_A: u32 = 0xffff_0000;
const VOLT_RAIL_3X_MASK_B: u32 = 0x0000_ffff;
const VOLT_RAIL_ADC_DEV_IDX: u16 = 0;

/// Fixed shape values the captured P100 VOLT layout proves, checked against
/// the parsed tables before a production token is minted or used.
const PROVEN_DEVICE_MASK: u32 = 0x3;
const PROVEN_RAIL_MASK: u32 = 0x3;
const PROVEN_VID_MASK: u8 = 0x7f;
const PROVEN_POLICY_HEADER: u8 = 0;
const PROVEN_DELTA_MIN_EQUATION: u8 = 0;
const PROVEN_DELTA_MAX_EQUATION: u8 = 1;
const PROVEN_POWER_EQUATIONS: [u8; 2] = [0, 1];
const PROVEN_PROGRAMMABLE_MASK: u32 = 0x137;
const PROVEN_POLICY_SETTLE_US: u16 = 128;

/// The two supported P100 VBIOS shapes whose VOLT and CLK super-surface
/// layouts were captured and matched by the oracles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum P100Shape {
    /// VBIOS 86.00.41.00.06: 34-byte frequency controllers and a 0x10-byte
    /// base-clock header.
    Image41,
    /// VBIOS 86.00.4D.00.01: 42-byte frequency controllers and a 0x12-byte
    /// base-clock header.
    Image4d,
}

impl P100Shape {
    /// Identify the shape from the parsed tables; `None` for any other shape.
    pub(crate) fn from_tables<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Option<Self> {
        match (
            tables.clocks().controllers.stride,
            tables.base_clocks().header_size,
        ) {
            (34, 0x10) => Some(Self::Image41),
            (42, 0x12) => Some(Self::Image4d),
            _ => None,
        }
    }

    /// Frequency-controller record stride in bytes.
    pub const fn controller_stride(self) -> u8 {
        match self {
            Self::Image41 => 34,
            Self::Image4d => 42,
        }
    }

    /// Base-clock header size in bytes.
    pub const fn base_clock_header(self) -> u8 {
        match self {
            Self::Image41 => 0x10,
            Self::Image4d => 0x12,
        }
    }
}

/// Provenance a caller asserts for the P100 VOLT byte layout.
///
/// [`LayoutProvenance::TEMPLATE`] refuses every header and entry with
/// [`Refusal::UnprovenEncoder`]. [`LayoutProvenance::p100`] is the production
/// token for the two supported P100 VBIOS shapes; it validates the parsed
/// tables against every shape value the captured layout fixes and refuses any
/// other shape or mismatch. Emitters re-check the tables against the token's
/// shape before writing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayoutProvenance {
    shape: Option<P100Shape>,
}

impl LayoutProvenance {
    /// Public token: refuses every P100 VOLT encoder.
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

/// Validate the parsed tables against one of the two supported P100 shapes
/// and the fixed shape values the captured VOLT layout proves.
fn proven_shape<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<P100Shape, Refusal> {
    let validated = validate(tables)?;
    let Some(shape) = P100Shape::from_tables(tables) else {
        return Err(Refusal::UnprovenVbiosShape {
            stride: tables.clocks().controllers.stride,
            base_header: tables.base_clocks().header_size,
        });
    };
    let policy = tables.voltage().policy;
    let matches = validated.volt.device_mask == PROVEN_DEVICE_MASK
        && validated.volt.device_slots == 2
        && validated.volt.rail_mask == PROVEN_RAIL_MASK
        && validated.volt.rail_count == 2
        && validated.volt.logic_vid_mask == PROVEN_VID_MASK
        && validated.volt.policy_header == PROVEN_POLICY_HEADER
        && validated.volt.delta_min_equation == PROVEN_DELTA_MIN_EQUATION
        && validated.volt.delta_max_equation == PROVEN_DELTA_MAX_EQUATION
        && validated.volt.power_equations == PROVEN_POWER_EQUATIONS
        && validated.clk.programmable_mask == PROVEN_PROGRAMMABLE_MASK
        && policy.settle_time_intermediate_us == PROVEN_POLICY_SETTLE_US;
    if !matches {
        return Err(Refusal::VoltShapeMismatch);
    }
    Ok(shape)
}

/// PMU rail domain byte in PMU numbering (LOGIC = 1, SRAM = 2).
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
    /// Any other VBIOS domain refuses.
    pub fn from_vbios(domain: u8) -> Result<Self, Refusal> {
        match domain {
            DOMAIN_LOGIC => Ok(Self::Logic),
            DOMAIN_SRAM => Ok(Self::Sram),
            other => Err(Refusal::VoltDeviceDomain(other)),
        }
    }

    /// PMU domain byte written at rail entry +0x3d.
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

fn validate<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<ValidatedP100, Refusal> {
    validate_p100_pmu_clock_tables(tables)
}

fn refuse_template<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    class: u8,
    provenance: LayoutProvenance,
) -> Result<(), Refusal> {
    let Some(asserted) = provenance.shape else {
        return Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class,
        });
    };
    if proven_shape(tables)? != asserted {
        return Err(Refusal::VoltShapeMismatch);
    }
    Ok(())
}

/// Serializes the VOLT_DEVICE group header (0x10 bytes): E32 prefix `[A]`
/// with the validated device mask/slot span and the captured zero extension
/// words +0x0c..+0x0f `[O]`.
pub fn volt_device_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; VOLT_DEVICE_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_VOLT_DEVICE, provenance)?;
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
/// plus the captured extension words `[O]`: split-rail HAL byte 1 at +0x0c,
/// occupancy mask at +0x10, zero +0x14..+0x1f.
pub fn volt_rail_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; VOLT_RAIL_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    if validated.volt.domain_hal != DOMAIN_HAL_SPLIT_RAIL {
        return Err(Refusal::VoltHal(validated.volt.domain_hal));
    }
    refuse_template(tables, CLASS_VOLT_RAIL, provenance)?;
    let mut out = [0u8; VOLT_RAIL_HEADER_BYTES];
    let slots = (32 - validated.volt.rail_mask.leading_zeros()) as u16;
    e32_prefix(&mut out, CLASS_VOLT_RAIL, slots, validated.volt.rail_mask);
    out[0x0c] = validated.volt.domain_hal;
    le::idx::put_u32(&mut out, 0x10, validated.volt.rail_mask);
    Ok(out)
}

/// Serializes the VOLT_POLICY group header (0x10 bytes): E32 prefix `[A]`
/// with one policy slot/mask and the parsed PERF-core policy index at +0x0c
/// (`0` on P100 `[A]/[O]`).
pub fn volt_policy_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; VOLT_POLICY_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_VOLT_POLICY, provenance)?;
    let mut out = [0u8; VOLT_POLICY_HEADER_BYTES];
    e32_prefix(&mut out, CLASS_VOLT_POLICY, 1, 0x1);
    out[0x0c] = validated.volt.policy_header;
    Ok(out)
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

fn refuse_gpio_vid_shape(device: &VoltageDevice, gpio_mask: u8) -> Result<(), Refusal> {
    // Type-1 GPIO-VID preconditions [A]/[I]: the LOGIC slot-0 device, a
    // non-zero settle, a negative scale (the P100 VID slope), a base inside
    // [min, max] and a VID mask matching the DCB GPIO VID lines.
    let kind = Refusal::VoltDeviceKind {
        domain: device.volt_domain,
        kind: device.kind,
    };
    if device.kind != DEVICE_TYPE_1 {
        return Err(kind);
    }
    if device.volt_domain != DOMAIN_LOGIC {
        return Err(Refusal::VoltDeviceDomain(device.volt_domain));
    }
    if device.index != 0 || device.settle_time_us == 0 || device.scale_uv >= 0 {
        return Err(kind);
    }
    if device.base_uv < device.min_uv || device.base_uv > device.max_uv {
        return Err(kind);
    }
    let mask = device.vid_mask().ok_or(kind)?;
    if mask != gpio_mask {
        return Err(Refusal::VoltVidMask {
            device: mask,
            gpio: gpio_mask,
        });
    }
    Ok(())
}

/// Resolves the DCB GPIO VID lines in VID0..VID7 order for the device
/// pin bytes at +0x24..+0x2b `[A]/[O]`, padding unused slots with 0xff.
fn resolved_gpio_pins(gpio: &GpioVoltage) -> [u8; 8] {
    let mut pins = [VOLT_DEVICE_GPIO_PIN_INVALID; 8];
    let mut next = 0;
    for vid in 0..8 {
        if gpio.vid_mask & (1 << vid) == 0 {
            continue;
        }
        let Some(entry) = gpio.vids[vid] else {
            continue;
        };
        if let Some(slot) = pins.get_mut(next) {
            *slot = entry.line;
            next += 1;
        }
    }
    pins
}

/// Serializes the LOGIC type-1 GPIO-VID VOLT_DEVICE entry (0x40 bytes)
/// with the captured P100 layout `[O]`.
///
/// Writes kind 1 at +0x00; settle at +0x08; min/max at +0x0c/+0x10; the
/// unsigned step magnitude (`|scale_uv|`, 6250 on the fixture) at +0x14;
/// zero override words at +0x18/+0x1a; base at +0x1c; the signed scale at
/// +0x20; the DCB GPIO VID lines resolved in VID order plus the 0xff
/// sentinel at +0x24..+0x2b; and the VID mask at +0x2c.
///
/// Only the type-1 LOGIC shape emits behind a validated production
/// [`LayoutProvenance::p100`] token; a caller-built mismatch refuses without
/// writing. [`LayoutProvenance::TEMPLATE`] refuses with
/// [`Refusal::UnprovenEncoder`].
pub fn emit_gpio_vid_device_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    device: &VoltageDevice,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_DEVICE_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let validated = validate(tables)?;
    let gpio_mask = validated.volt.logic_vid_mask;
    refuse_gpio_vid_shape(device, gpio_mask)?;
    refuse_template(tables, CLASS_VOLT_DEVICE, provenance)?;
    let mut buf = [0u8; VOLT_DEVICE_ENTRY_BYTES];
    buf[0x00] = device.kind;
    le::idx::put_u32(&mut buf, 0x08, u32::from(device.settle_time_us));
    le::idx::put_u32(&mut buf, 0x0c, device.min_uv);
    le::idx::put_u32(&mut buf, 0x10, device.max_uv);
    // +0x14: step magnitude [O] (6250 on P100; |scale_uv| for type 1).
    le::idx::put_u32(&mut buf, 0x14, device.scale_uv.unsigned_abs());
    le::idx::put_u32(&mut buf, 0x1c, device.base_uv);
    le::idx::put_u32(&mut buf, 0x20, device.scale_uv as u32);
    buf[0x24..0x2c].copy_from_slice(&resolved_gpio_pins(tables.gpio()));
    buf[0x2c] = gpio_mask;
    out.copy_from_slice(&buf);
    Ok(())
}

/// Serializes the SRAM PSV VOLT_DEVICE entry (0x40 bytes) with the
/// captured P100 PWM tail `[O]`, derived from the parsed device `[A]/[I]`.
///
/// Writes: super.type 3 at +0x00; switchDelayUs = the device settle at
/// +0x08 (128 µs on P100); voltageMin/Max at +0x0c/+0x10; voltStepUV at
/// +0x14 is the sweep-derived PSV step (`volt_pwm_step_uv`, 6250 µV on the
/// fixture); zero overrides at +0x18/+0x1a; rawPeriod at +0x1c from the
/// 108 MHz source; base/scale at +0x20/+0x24; source 5 at +0x28; gpioPin
/// 0xff at +0x2c; hiOffset 0xffffffff at +0x30; sourceLo 0 at +0x34;
/// bTrigger 0 at +0x38.
///
/// Only the PSV shape emits behind a validated production
/// [`LayoutProvenance::p100`] token; a caller-built mismatch refuses without
/// writing. [`LayoutProvenance::TEMPLATE`] refuses with
/// [`Refusal::UnprovenEncoder`].
pub fn emit_psv_device_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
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
    refuse_template(tables, CLASS_VOLT_DEVICE, provenance)?;
    let mut buf = [0u8; VOLT_DEVICE_ENTRY_BYTES];
    buf[0x00] = VOLT_DEVICE_SUPER_TYPE_PWM;
    le::idx::put_u32(&mut buf, 0x08, u32::from(device.settle_time_us));
    le::idx::put_u32(&mut buf, 0x0c, device.min_uv);
    le::idx::put_u32(&mut buf, 0x10, device.max_uv);
    le::idx::put_u32(&mut buf, 0x14, step_uv);
    le::idx::put_u32(&mut buf, 0x1c, period);
    le::idx::put_u32(&mut buf, 0x20, device.base_uv);
    le::idx::put_u32(&mut buf, 0x24, device.scale_uv as u32);
    buf[0x28] = VOLT_DEVICE_PWM_SOURCE;
    buf[0x2c] = VOLT_DEVICE_GPIO_PIN_INVALID;
    le::idx::put_u32(&mut buf, 0x30, VOLT_DEVICE_HI_OFFSET_INVALID);
    out.copy_from_slice(&buf);
    Ok(())
}

/// Serializes one VOLT_DEVICE entry by device kind.
///
/// - PSV (SRAM, P100 slot 1): [`emit_psv_device_entry`].
/// - Type-1 GPIO-VID (LOGIC, P100 slot 0): [`emit_gpio_vid_device_entry`].
/// - Any other kind: [`Refusal::VoltDeviceKind`].
///
/// Both kinds refuse [`Refusal::UnprovenEncoder`] under
/// [`LayoutProvenance::TEMPLATE`]; a validated [`LayoutProvenance::p100`]
/// token emits. Nothing is written on refusal (validate-then-write).
pub fn emit_volt_device_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    device: &VoltageDevice,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_DEVICE_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    // The validator re-checks the DCB GPIO shape (VID mask and line count)
    // against the parsed tables before any dispatch below.
    match device.kind {
        DEVICE_TYPE_1 => emit_gpio_vid_device_entry(tables, device, provenance, out),
        DEVICE_PSV => emit_psv_device_entry(tables, device, provenance, out),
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

/// Serializes one VOLT_RAIL entry (0x50 bytes) with the captured P100 rail
/// layout `[O]`, derived from the parsed rail and validated tables.
///
/// Writes: super.type 2 at +0x00; the five VFE equations at +0x06..+0x0e
/// (0xff -> 0xffff); leakage power index at +0x10; the rail's default
/// volt-device index at +0x11; IPC-Vmin 0xff at +0x12; dynamic power index
/// 0xff at +0x13; clock-domain array word +0x14 = 0; `dev_mask` at +0x18;
/// the clocks table's programmable domain mask at +0x1c; six zero delta
/// words at +0x20..+0x38; boot word +0x38 = 0 (the parsed boot voltage is
/// not serialized there on the captured layout); +0x3c = 0; the PMU domain
/// byte at +0x3d from the explicit [`VoltDomain::from_vbios`] mapping;
/// +0x40 = 0; 3X masks 0xffff0000 at +0x44 and 0x0000ffff at +0x48; and
/// adcDevIdx 0 at +0x4c.
///
/// VFE equations: `[reliability, alt_reliability, over_voltage, boot,
/// vmin, margin]`. The validator checks all six, including boot at eq[3]
/// (enabled on both P100 rails). The captured layout has five equation
/// slots (+0x06..+0x0e) and no boot-equation word, so eq[3] is validated
/// and dropped.
///
/// Both rails emit under a validated [`LayoutProvenance::p100`] token;
/// [`LayoutProvenance::TEMPLATE`] refuses with [`Refusal::UnprovenEncoder`]. Any rail index other than 0/1
/// refuses with [`Refusal::VoltRailIndex`]. Nothing is written on refusal.
#[allow(clippy::too_many_arguments)]
pub fn emit_volt_rail_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    rail: &VoltageRail,
    dev_mask: u32,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_RAIL_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let validated = validate(tables)?;
    if dev_mask == 0 || dev_mask & !validated.volt.device_mask != 0 {
        return Err(Refusal::VoltRailDevMask(dev_mask));
    }
    let domain = rail_domain_of(rail)?;
    refuse_template(tables, CLASS_VOLT_RAIL, provenance)?;
    // VFE equation order in VoltageRail::vfe_equations:
    // [reliability, alt_reliability, over_voltage, boot, vmin, margin].
    // The rail entry carries the five at +0x06..+0x0e; boot voltage is not
    // serialized in this window.
    let eq = rail.vfe_equations;
    let mut buf = [0u8; VOLT_RAIL_ENTRY_BYTES];
    buf[0x00] = 0x02; // super.type = VOLT_RAIL [A]/[O]
    le::idx::put_u16(&mut buf, 0x06, equation_word(eq[0])); // reliability
    le::idx::put_u16(&mut buf, 0x08, equation_word(eq[1])); // alt reliability
    le::idx::put_u16(&mut buf, 0x0a, equation_word(eq[2])); // over-voltage
    le::idx::put_u16(&mut buf, 0x0c, equation_word(eq[4])); // minimum (vmin)
    le::idx::put_u16(&mut buf, 0x0e, equation_word(eq[5])); // margin
    buf[0x10] = rail.power_equation; // leakage power-equation index
    buf[0x11] = match domain {
        VoltDomain::Logic => validated.volt.logic_device,
        VoltDomain::Sram => validated.volt.sram_device,
    };
    buf[0x12] = 0xff; // voltDevIdxIpcVmin = INVALID [A]
    buf[0x13] = 0xff; // dynamic = none [A] (no slot in the P100 rail record)
                      // +0x14 clkDomainsProgMask = 0 [O].
    le::idx::put_u32(&mut buf, 0x18, dev_mask); // voltDevMask (caller-supplied)
    le::idx::put_u32(&mut buf, 0x1c, validated.clk.programmable_mask); // clkDomainsMask [O]
                                                                       // +0x20..+0x38 voltDeltaUV[6] = 0 [O]; +0x38 boot word = 0 [O].
    buf[0x3d] = domain.pmu_byte(); // voltDomain byte present at +0x3d [O]
    le::idx::put_u32(&mut buf, 0x44, VOLT_RAIL_3X_MASK_A);
    le::idx::put_u32(&mut buf, 0x48, VOLT_RAIL_3X_MASK_B);
    le::idx::put_u16(&mut buf, 0x4c, VOLT_RAIL_ADC_DEV_IDX);
    out.copy_from_slice(&buf);
    Ok(())
}

/// The domain a rail index drives on the P100 split-rail HAL `[A]`: rail 0
/// = VBIOS LOGIC 0, rail 1 = VBIOS SRAM 1; any other rail index refuses
/// with [`Refusal::VoltRailIndex`] rather than a device-domain error.
fn rail_domain_of(rail: &VoltageRail) -> Result<VoltDomain, Refusal> {
    match rail.index {
        0 => VoltDomain::from_vbios(DOMAIN_LOGIC),
        1 => VoltDomain::from_vbios(DOMAIN_SRAM),
        other => Err(Refusal::VoltRailIndex(other)),
    }
}

/// Serializes the split-rail multi-step VOLT_POLICY entry (0x20 bytes) with
/// the captured P100 layout `[O]`.
///
/// Writes type 2 at +0x00, LOGIC master 0 at +0x06, SRAM slave 1 at +0x07,
/// delta equations at +0x08/+0x0a, zero words at +0x0c/+0x10, and the
/// parsed intermediate settle time 128 at +0x14.
///
/// Shape disagreements mirror the validator's policy refusals. The public
/// [`LayoutProvenance::TEMPLATE`] token refuses with
/// [`Refusal::UnprovenEncoder`]; a validated [`LayoutProvenance::p100`]
/// token emits. Nothing is written on refusal.
pub fn emit_volt_policy_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    policy: &VoltagePolicy,
    provenance: LayoutProvenance,
    out: &mut [u8; VOLT_POLICY_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    // Mirror the validator's policy refusals for a caller-built policy
    // that disagrees with the parsed tables (defense in depth).
    let parsed = &tables.voltage().policy;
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
    refuse_template(tables, CLASS_VOLT_POLICY, provenance)?;
    let mut buf = [0u8; VOLT_POLICY_ENTRY_BYTES];
    buf[0x00] = policy.kind;
    buf[0x06] = policy.master_domain;
    buf[0x07] = policy.slave_domain;
    le::idx::put_u16(&mut buf, 0x08, u16::from(policy.delta_min_equation));
    le::idx::put_u16(&mut buf, 0x0a, u16::from(policy.delta_max_equation));
    // +0x0c and +0x10 are 0 in the captured layout [O].
    le::idx::put_u16(&mut buf, 0x14, policy.settle_time_intermediate_us);
    out.copy_from_slice(&buf);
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

/// Serializes the complete VOLT_DEVICE `CMD_SET` window (0x810 bytes): the
/// zero-filled region, the `[O]` header and every parsed device entry at its
/// slot offset.
///
/// Validates the tables, the provenance and every entry before writing the
/// output; on any refusal `out` is left untouched. The output slice must be
/// exactly [`VOLT_DEVICE_REGION_BYTES`] bytes.
pub fn emit_volt_device_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(VOLT_DEVICE_REGION_BYTES, out.len())?;
    let header = volt_device_header(tables, provenance)?;
    for device in tables.voltage().devices_iter() {
        let mut entry = [0u8; VOLT_DEVICE_ENTRY_BYTES];
        emit_volt_device_entry(tables, device, provenance, &mut entry)?;
    }
    le::idx::zero(out);
    le::idx::copy(&mut out[..VOLT_DEVICE_HEADER_BYTES], &header);
    for device in tables.voltage().devices_iter() {
        let mut entry = [0u8; VOLT_DEVICE_ENTRY_BYTES];
        emit_volt_device_entry(tables, device, provenance, &mut entry)?;
        let at = VOLT_DEVICE_HEADER_BYTES + usize::from(device.index) * VOLT_DEVICE_ENTRY_BYTES;
        let end = at + VOLT_DEVICE_ENTRY_BYTES;
        let Some(slot) = out.get_mut(at..end) else {
            return Err(Refusal::BufferLength {
                expected: end as u32,
                got: out.len() as u32,
            });
        };
        le::idx::copy(slot, &entry);
    }
    Ok(())
}

/// Serializes the complete VOLT_RAIL `CMD_SET` window (0xa20 bytes): the
/// zero-filled region, the `[O]` header and both parsed rail entries at their
/// slot offsets, each with the parsed default device's one-bit mask.
///
/// Validates the tables, the provenance and every entry before writing the
/// output; on any refusal `out` is left untouched. The output slice must be
/// exactly [`VOLT_RAIL_REGION_BYTES`] bytes.
pub fn emit_volt_rail_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(VOLT_RAIL_REGION_BYTES, out.len())?;
    let header = volt_rail_header(tables, provenance)?;
    let rails = tables.voltage().rails();
    let mut masks = [0u32; 2];
    for (slot, rail) in rails.iter().enumerate() {
        let domain = match rail.index {
            0 => DOMAIN_LOGIC,
            1 => DOMAIN_SRAM,
            other => return Err(Refusal::VoltRailIndex(other)),
        };
        let device = tables
            .voltage()
            .device_for_domain(domain)
            .ok_or(Refusal::VoltDeviceDomain(domain))?;
        masks[slot] = 1u32 << device.index;
        let mut entry = [0u8; VOLT_RAIL_ENTRY_BYTES];
        emit_volt_rail_entry(tables, rail, masks[slot], provenance, &mut entry)?;
    }
    le::idx::zero(out);
    le::idx::copy(&mut out[..VOLT_RAIL_HEADER_BYTES], &header);
    for (slot, rail) in rails.iter().enumerate() {
        let mut entry = [0u8; VOLT_RAIL_ENTRY_BYTES];
        emit_volt_rail_entry(tables, rail, masks[slot], provenance, &mut entry)?;
        let at = VOLT_RAIL_HEADER_BYTES + usize::from(rail.index) * VOLT_RAIL_ENTRY_BYTES;
        let end = at + VOLT_RAIL_ENTRY_BYTES;
        let Some(target) = out.get_mut(at..end) else {
            return Err(Refusal::BufferLength {
                expected: end as u32,
                got: out.len() as u32,
            });
        };
        le::idx::copy(target, &entry);
    }
    Ok(())
}

/// Serializes the complete VOLT_POLICY `CMD_SET` window (0x410 bytes): the
/// zero-filled region, the `[O]` header and the parsed split-rail policy entry
/// at slot 0.
///
/// Validates the tables, the provenance and the entry before writing the
/// output; on any refusal `out` is left untouched. The output slice must be
/// exactly [`VOLT_POLICY_REGION_BYTES`] bytes.
pub fn emit_volt_policy_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(VOLT_POLICY_REGION_BYTES, out.len())?;
    let header = volt_policy_header(tables, provenance)?;
    let mut entry = [0u8; VOLT_POLICY_ENTRY_BYTES];
    emit_volt_policy_entry(tables, &tables.voltage().policy, provenance, &mut entry)?;
    le::idx::zero(out);
    le::idx::copy(&mut out[..VOLT_POLICY_HEADER_BYTES], &header);
    le::idx::copy(
        &mut out[VOLT_POLICY_HEADER_BYTES..VOLT_POLICY_HEADER_BYTES + VOLT_POLICY_ENTRY_BYTES],
        &entry,
    );
    Ok(())
}

/// CLK geometry-only check: every CLK entry payload refuses as
/// [`Refusal::UnprovenEncoder`]. Included so the VOLT-encoder module does
/// not silently grow a CLK writer: the GV100 CLK encoders are templates
/// only for P100 (HAL-1 domain identities, two-VF-entry programs, VIN
/// calibration and 34-byte controllers are `[U]`). Geometry (header/entry/
/// region arithmetic) is proven in
/// [`gp100_pmu_volt_therm_clk`](super::gp100_pmu_volt_therm_clk) and is not
/// re-emitted here. Nothing is written.
pub fn emit_clk_entry_refused<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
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
pub(super) mod tests;
