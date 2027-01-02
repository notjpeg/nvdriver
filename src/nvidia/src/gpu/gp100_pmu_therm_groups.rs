//! Tesla P100 (GP100) THERM PMU board-object group byte encoders: pure,
//! caller-free serializers for the THERM classes `0x22..0x24` `CMD_SET`
//! windows, gated on
//! [`validate_p100_pmu_clock_tables`](super::gp100_pmu_volt_therm_clk::validate_p100_pmu_clock_tables)
//! shapes and on an explicit [`LayoutProvenance`] token.
//!
//! Scope: no register or PMU transport access. Every emitter validates first
//! and writes nothing on refusal (validate-then-write); there is no partial
//! write. [`LayoutProvenance::TEMPLATE`] refuses every proven header, entry
//! and window with [`Refusal::UnprovenEncoder`]; [`LayoutProvenance::p100`]
//! is the production token for the two supported P100 VBIOS shapes
//! (86.00.41.00.06 with 34-byte frequency controllers and a 0x10 base-clock
//! header, and 86.00.4D.00.01 with 42-byte controllers and a 0x12 header) and
//! refuses any other shape or a thermal shape that differs from the captured
//! layout. The whole-family refusal hook in
//! [`gp100_pmu_volt_therm_clk`](super::gp100_pmu_volt_therm_clk) remains
//! refusal-only, and this module's window emitters are the production THERM
//! API.
//!
//! Evidence (tags per the P100 THERM layout analysis):
//! - `[A]` Group geometry (header/entry/region/slots: device
//!   0x10/0x20/0x410/32, channel 0x30/0x30/0x3000/255, policy 0x50/0x90/
//!   0x1250/32) comes from the stock 580.178.04 constructor registrations,
//!   cross-checked against
//!   [`THERM_GROUPS`](super::gp100_pmu_volt_therm_clk::THERM_GROUPS).
//! - `[A]` The common header prefix follows the proven E32 writer
//!   ([`write_boardobjgrp_e32_header`](super::pmu_pmgr::write_boardobjgrp_e32_header)):
//!   kind/version bytes at +0x00/+0x01, class at +0x02, slot span at +0x04,
//!   zero flags at +0x06 and the occupancy mask at +0x08.
//! - `[O]` The P100 stock super-surface capture (`86.00.4D.00.01`) fixes:
//!   - THERM_DEVICE `0x22`: header kind/version `1/1`, count/mask from the
//!     enabled GPU device slots and zero extension at +0x0c..+0x0f. The
//!     GPU device row writes class `1` at entry +0x00. P100's three-byte
//!     thermal device table has no extended device fields: the captured
//!     nonzero bytes at +0x06..+0x16 are the stock provider object's
//!     uninitialized extended fields for a stride-three row, so the encoder
//!     writes them zero (the GP107 type-one writer zeroes the same fields).
//!     The full captured `0x410` window therefore differs from the
//!     deterministic encoder only in those uninitialized bytes.
//!   - THERM_CHANNEL `0x23`: header kind/version `2/1`, count/mask from the
//!     enabled channel slots; each entry writes class `1`, scaling enabled
//!     `1` at +0x04, unity SFXP8.8 scaling `0x0100` at +0x06, zero offset at
//!     +0x08, range-valid `1` at +0x0a, temperature bounds in 24.8 fixed
//!     point at +0x0c/+0x10 (provider 0: -40..135 C; other providers:
//!     -256..255.96875 C), channel sensor at +0x1c, device index at +0x24 and
//!     provider at +0x25.
//! - `[U]` THERM_POLICY_24 `0x24`: only the group geometry is proven. Its
//!   VBIOS input table and entry semantics are not established by the
//!   in-tree parsers or the captured layout, so the window emitter refuses
//!   [`Refusal::UnsupportedThermClass`] and writes nothing. Class `0x25` is
//!   likewise refused.
//!
//! The env-gated oracle test (`NV_RS_P100_PM_CAPTURE_DIR`, legacy
//! `P100_PM_CAPTURE_DIR`) loads the captured full super-surface or the
//! individual class windows, asserts the exact lengths 0x410/0x3000/0x1250,
//! compares the complete channel window byte-for-byte and checks the device
//! window's proven bytes match (asserting the encoder leaves the stock
//! uninitialized extended fields zero); it fails closed (skips cleanly) when
//! the capture is absent. The oracle fixture is built from parsed table
//! fields, not from captured bytes.

use super::gp100_perf_tables::{Thermal, THERM_CHANNEL_DEVICE, THERM_DEVICE_GPU};
use super::gp100_pmu_volt_groups::P100Shape;
use super::gp100_pmu_volt_therm_clk::{
    validate_p100_pmu_clock_tables, Refusal, ValidatedP100, UNIT_THERM,
};
use super::gp100_vbios_tables::Gp100TableSource;
use crate::le;

pub const THERM_DEVICE_HEADER_BYTES: usize = 0x10;
pub const THERM_DEVICE_ENTRY_BYTES: usize = 0x20;
pub const THERM_DEVICE_REGION_BYTES: usize = 0x410;
pub const THERM_CHANNEL_HEADER_BYTES: usize = 0x30;
pub const THERM_CHANNEL_ENTRY_BYTES: usize = 0x30;
pub const THERM_CHANNEL_REGION_BYTES: usize = 0x3000;
pub const THERM_POLICY_24_HEADER_BYTES: usize = 0x50;
pub const THERM_POLICY_24_ENTRY_BYTES: usize = 0x90;
pub const THERM_POLICY_24_REGION_BYTES: usize = 0x1250;

const THERM_DEVICE_SLOTS: usize = 32;
const THERM_CHANNEL_SLOTS: usize = 255;

const _: () = assert!(
    THERM_DEVICE_HEADER_BYTES + THERM_DEVICE_SLOTS * THERM_DEVICE_ENTRY_BYTES
        == THERM_DEVICE_REGION_BYTES
);
const _: () = assert!(
    THERM_CHANNEL_HEADER_BYTES + THERM_CHANNEL_SLOTS * THERM_CHANNEL_ENTRY_BYTES
        == THERM_CHANNEL_REGION_BYTES
);

/// Class bytes for the THERM groups (stock constructor registrations `[A]`).
pub const CLASS_THERM_DEVICE: u8 = 0x22;
pub const CLASS_THERM_CHANNEL: u8 = 0x23;
pub const CLASS_THERM_POLICY_24: u8 = 0x24;

/// Captured P100 group header kind/version bytes `[O]`.
const THERM_DEVICE_HEADER_KIND: u8 = 1;
const THERM_DEVICE_HEADER_VERSION: u8 = 1;
const THERM_CHANNEL_HEADER_KIND: u8 = 2;
const THERM_CHANNEL_HEADER_VERSION: u8 = 1;

/// Unity SFXP8.8 channel scale and the 24.8 fixed-point temperature bounds
/// shared with the proven GP107 channel writer `[A]`.
const THERM_CHANNEL_SCALE_ONE: u16 = 1 << 8;
const THERM_CHANNEL_GPU_MIN_24_8: i32 = -40 * 256;
const THERM_CHANNEL_GPU_MAX_24_8: i32 = 135 * 256;
const THERM_CHANNEL_SIGNED_MIN_24_8: i32 = -256 * 256;
const THERM_CHANNEL_SIGNED_MAX_24_8: i32 = 256 * 256 - 8;

/// Fixed shape values the captured P100 THERM layout proves, checked against
/// the parsed tables before a production token is minted or used.
const PROVEN_DEVICE_MASK: u32 = 0x1;
const PROVEN_DEVICE_ROWS: u16 = 4;
const PROVEN_DEVICE_ROW: [u8; 3] = [THERM_DEVICE_GPU, 0, 0];
const PROVEN_CHANNEL_MASK: u32 = 0x3;
const PROVEN_CHANNEL_ROWS: u16 = 8;
const PROVEN_CHANNEL_HEADER: [u8; 5] = [0, 1, 0xff, 0xff, 0xff];

/// Provenance a caller asserts for the P100 THERM byte layout.
///
/// [`LayoutProvenance::TEMPLATE`] refuses every proven header, entry and
/// window with [`Refusal::UnprovenEncoder`]. [`LayoutProvenance::p100`] is
/// the production token for the two supported P100 VBIOS shapes; it validates
/// the parsed tables against every shape value the captured layout fixes and
/// refuses any other shape or mismatch. Emitters re-check the tables against
/// the token's shape before writing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayoutProvenance {
    shape: Option<P100Shape>,
}

impl LayoutProvenance {
    /// Public token: refuses every proven P100 THERM encoder.
    pub const TEMPLATE: Self = Self { shape: None };

    /// Production token for either supported P100 VBIOS shape. Validates the
    /// parsed tables against the two captured shapes and the fixed THERM
    /// shape values the capture proves; any mismatch refuses.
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

fn validate<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<ValidatedP100, Refusal> {
    validate_p100_pmu_clock_tables(tables)
}

/// Validate one enabled channel row against the P100/GP107 channel shape:
/// device class channel, enabled GPU provider equal to the sensor index and
/// the single supported flag low byte.
fn channel_row<'a>(thermal: &'a Thermal<'_>, index: u8) -> Result<&'a [u8; 5], Refusal> {
    let row = thermal
        .channel(index)
        .ok_or(Refusal::ThermChannelShape(index))?;
    if row[0] != THERM_CHANNEL_DEVICE {
        return Err(Refusal::ThermChannelShape(index));
    }
    let device = thermal
        .device(row[1])
        .ok_or(Refusal::ThermChannelShape(index))?;
    if device[0] != THERM_DEVICE_GPU {
        return Err(Refusal::ThermChannelShape(index));
    }
    let provider = row[2];
    let sensor = row[3];
    if provider > 3 || sensor > 0x0f || provider != sensor || row[4] & 0x3f != 1 {
        return Err(Refusal::ThermChannelShape(index));
    }
    Ok(row)
}

/// Validate the parsed tables against one of the two supported P100 shapes
/// and the fixed shape values the captured THERM layout proves.
fn proven_shape<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<P100Shape, Refusal> {
    let validated = validate(tables)?;
    let Some(shape) = P100Shape::from_tables(tables) else {
        return Err(Refusal::UnprovenVbiosShape {
            stride: tables.clocks().controllers.stride,
            base_header: tables.base_clocks().header_size,
        });
    };
    let thermal = tables.thermal();
    if validated.therm.device_mask != PROVEN_DEVICE_MASK
        || validated.therm.device_rows != PROVEN_DEVICE_ROWS
        || validated.therm.channel_mask != PROVEN_CHANNEL_MASK
        || validated.therm.channel_rows != PROVEN_CHANNEL_ROWS
        || validated.therm.channel_header != PROVEN_CHANNEL_HEADER
    {
        return Err(Refusal::ThermShapeMismatch);
    }
    let device = thermal.device(0).ok_or(Refusal::ThermShapeMismatch)?;
    if *device != PROVEN_DEVICE_ROW {
        return Err(Refusal::ThermDeviceRow(0));
    }
    for index in 0..PROVEN_CHANNEL_ROWS {
        let slot = u8::try_from(index).map_err(|_| Refusal::ThermShapeMismatch)?;
        if thermal.is_channel(slot) {
            let _ = channel_row(thermal, slot)?;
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
            unit: UNIT_THERM,
            class,
        });
    };
    if proven_shape(tables)? != asserted {
        return Err(Refusal::ThermShapeMismatch);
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

/// Write the common E32 THERM header prefix plus the P100 kind/version bytes
/// `[A]/[O]`.
fn therm_header(out: &mut [u8], class: u8, kind: u8, version: u8, slots: u8, mask: u32) {
    le::idx::zero(out);
    super::pmu_pmgr::write_boardobjgrp_e32_header(out, class, slots, mask);
    out[0] = kind;
    out[1] = version;
}

/// Serializes the THERM_DEVICE group header (0x10 bytes): the captured E32
/// prefix and zero extension `[O]`.
pub fn therm_device_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; THERM_DEVICE_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_THERM_DEVICE, provenance)?;
    let slots =
        u8::try_from(validated.therm.device_slots).map_err(|_| Refusal::ThermShapeMismatch)?;
    let mut out = [0u8; THERM_DEVICE_HEADER_BYTES];
    therm_header(
        &mut out,
        CLASS_THERM_DEVICE,
        THERM_DEVICE_HEADER_KIND,
        THERM_DEVICE_HEADER_VERSION,
        slots,
        validated.therm.device_mask,
    );
    Ok(out)
}

/// Serializes one THERM_DEVICE entry (0x20 bytes) from the parsed thermal
/// device row `[O]`.
///
/// Only the GPU class byte at +0x00 is populated: P100's three-byte thermal
/// device rows carry no extended fields, so the stock extended bytes are
/// uninitialized and are written zero here. On refusal `out` is untouched.
pub fn therm_device_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    index: u8,
    provenance: LayoutProvenance,
    out: &mut [u8; THERM_DEVICE_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    refuse_template(tables, CLASS_THERM_DEVICE, provenance)?;
    let thermal = tables.thermal();
    let row = thermal
        .device(index)
        .ok_or(Refusal::ThermDeviceRow(index))?;
    if *row != PROVEN_DEVICE_ROW {
        return Err(Refusal::ThermDeviceRow(index));
    }
    le::idx::zero(out);
    out[0] = row[0];
    Ok(())
}

/// Serializes the complete THERM_DEVICE `CMD_SET` window (0x410 bytes).
///
/// Validates the tables, token and every enabled device entry before writing;
/// on refusal `out` is left untouched.
pub fn emit_therm_device_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(THERM_DEVICE_REGION_BYTES, out.len())?;
    let header = therm_device_header(tables, provenance)?;
    let thermal = tables.thermal();
    let mut scratch = [0u8; THERM_DEVICE_ENTRY_BYTES];
    for slot in 0..THERM_DEVICE_SLOTS {
        let index = slot as u8;
        if thermal
            .device(index)
            .is_some_and(|row| row[0] == THERM_DEVICE_GPU)
        {
            therm_device_entry(tables, index, provenance, &mut scratch)?;
        }
    }
    le::idx::zero(out);
    le::idx::copy(&mut out[..THERM_DEVICE_HEADER_BYTES], &header);
    for slot in 0..THERM_DEVICE_SLOTS {
        let index = slot as u8;
        if thermal
            .device(index)
            .is_some_and(|row| row[0] == THERM_DEVICE_GPU)
        {
            therm_device_entry(tables, index, provenance, &mut scratch)?;
            let at = THERM_DEVICE_HEADER_BYTES + slot * THERM_DEVICE_ENTRY_BYTES;
            let end = at + THERM_DEVICE_ENTRY_BYTES;
            let Some(dst) = out.get_mut(at..end) else {
                return Err(Refusal::BufferLength {
                    expected: end as u32,
                    got: out.len() as u32,
                });
            };
            le::idx::copy(dst, &scratch);
        }
    }
    Ok(())
}

/// Serializes the THERM_CHANNEL group header (0x30 bytes) `[O]`.
pub fn therm_channel_header<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
) -> Result<[u8; THERM_CHANNEL_HEADER_BYTES], Refusal> {
    let validated = validate(tables)?;
    refuse_template(tables, CLASS_THERM_CHANNEL, provenance)?;
    let slots =
        u8::try_from(validated.therm.channel_slots).map_err(|_| Refusal::ThermShapeMismatch)?;
    let mut out = [0u8; THERM_CHANNEL_HEADER_BYTES];
    therm_header(
        &mut out,
        CLASS_THERM_CHANNEL,
        THERM_CHANNEL_HEADER_KIND,
        THERM_CHANNEL_HEADER_VERSION,
        slots,
        validated.therm.channel_mask,
    );
    Ok(out)
}

/// Serializes one THERM_CHANNEL entry (0x30 bytes) from the parsed channel
/// row `[O]`.
///
/// The channel must be enabled and satisfy the P100/GP107 provider, sensor
/// and flag shape; on refusal `out` is untouched.
pub fn therm_channel_entry<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    index: u8,
    provenance: LayoutProvenance,
    out: &mut [u8; THERM_CHANNEL_ENTRY_BYTES],
) -> Result<(), Refusal> {
    let _validated = validate(tables)?;
    refuse_template(tables, CLASS_THERM_CHANNEL, provenance)?;
    let thermal = tables.thermal();
    let row = channel_row(thermal, index)?;
    let provider = row[2];
    let (min_temp, max_temp) = if provider == 0 {
        (THERM_CHANNEL_GPU_MIN_24_8, THERM_CHANNEL_GPU_MAX_24_8)
    } else {
        (THERM_CHANNEL_SIGNED_MIN_24_8, THERM_CHANNEL_SIGNED_MAX_24_8)
    };
    le::idx::zero(out);
    out[0] = THERM_CHANNEL_DEVICE;
    out[4] = 1;
    le::idx::put_u16(out, 6, THERM_CHANNEL_SCALE_ONE);
    out[0x0a] = 1;
    le::idx::put_u32(out, 0x0c, min_temp as u32);
    le::idx::put_u32(out, 0x10, max_temp as u32);
    out[0x1c] = row[3];
    out[0x24] = row[1];
    out[0x25] = provider;
    Ok(())
}

/// Serializes the complete THERM_CHANNEL `CMD_SET` window (0x3000 bytes).
///
/// Validates the tables, token and every enabled channel entry before
/// writing; on refusal `out` is left untouched.
pub fn emit_therm_channel_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(THERM_CHANNEL_REGION_BYTES, out.len())?;
    let header = therm_channel_header(tables, provenance)?;
    let thermal = tables.thermal();
    let mut scratch = [0u8; THERM_CHANNEL_ENTRY_BYTES];
    for slot in 0..THERM_CHANNEL_SLOTS {
        let index = slot as u8;
        if thermal.is_channel(index) {
            therm_channel_entry(tables, index, provenance, &mut scratch)?;
        }
    }
    le::idx::zero(out);
    le::idx::copy(&mut out[..THERM_CHANNEL_HEADER_BYTES], &header);
    for slot in 0..THERM_CHANNEL_SLOTS {
        let index = slot as u8;
        if thermal.is_channel(index) {
            therm_channel_entry(tables, index, provenance, &mut scratch)?;
            let at = THERM_CHANNEL_HEADER_BYTES + slot * THERM_CHANNEL_ENTRY_BYTES;
            let end = at + THERM_CHANNEL_ENTRY_BYTES;
            let Some(dst) = out.get_mut(at..end) else {
                return Err(Refusal::BufferLength {
                    expected: end as u32,
                    got: out.len() as u32,
                });
            };
            le::idx::copy(dst, &scratch);
        }
    }
    Ok(())
}

/// Refuses the THERM_POLICY_24 `CMD_SET` window (0x1250 bytes).
///
/// Only the geometry of class `0x24` is proven; its VBIOS input table and
/// entry field mapping are not established from the parsed THERM tables, so
/// every call refuses [`Refusal::UnsupportedThermClass`] and leaves `out`
/// untouched.
pub fn emit_therm_policy_24_window<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    _provenance: LayoutProvenance,
    out: &mut [u8],
) -> Result<(), Refusal> {
    check_window_len(THERM_POLICY_24_REGION_BYTES, out.len())?;
    validate(tables)?;
    Err(Refusal::UnsupportedThermClass(CLASS_THERM_POLICY_24))
}

#[cfg(test)]
#[path = "gp100_pmu_therm_groups_tests.rs"]
pub(super) mod tests;
