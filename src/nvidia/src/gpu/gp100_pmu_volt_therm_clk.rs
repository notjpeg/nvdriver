//! Tesla P100 (GP100) VOLT/THERM/CLK PMU board-object group metadata, request
//! envelopes, VBIOS-shape validator and refusal-only encoders.
//!
//! Scope: pure metadata and validation only. Nothing here touches a GPU
//! register or a PMU transport. The whole-family `emit` below stays
//! refusal-only (THERM/CLK byte layouts remain unproven; the proven VOLT
//! window encoders live in
//! [`gp100_pmu_volt_groups`](super::gp100_pmu_volt_groups) behind the
//! production `LayoutProvenance::p100` token).
//!
//! Evidence:
//! - `[A]` unit IDs, class IDs, super-surface offsets, header/entry/region
//!   sizes, slots and scratch sizes come from the stock 580.178.04
//!   constructor registrations (`_nv060941rm`/`_nv060968rm`/`_nv060945rm`
//!   for VOLT, `_nv059442rm`/`_nv059036rm`/`_nv058901rm`/`_nv059151rm`
//!   for THERM, `_nv020295rm`/`_nv020005rm`/`_nv020139rm`/`_nv020625rm`/
//!   `_nv020041rm`/`_nv019994rm` for CLK).
//! - `[O]` status/copy-out windows and the 0x14-byte `BOARDOBJ_GRP_CMD`
//!   envelope (`[1]` unit, `[2]` function 0, `[0x10]` class, `[0x11]`
//!   copy-out flag; the transport writes `[4] = 0x1b`) come from the
//!   recorded #2277 board-object replay. [`group_request`] leaves byte 4 zero
//!   for the transport.
//! - The validator uses master's GP100 BIT `C` v2 / BIT `P` v2 parsers:
//!   [`gp100_voltage`](super::gp100_voltage),
//!   [`gp100_clock_tables`](super::gp100_clock_tables) and
//!   [`gp100_perf_tables`](super::gp100_perf_tables).
//!
//! Missing or unproven `[M]` (do not invent per-card constants or tables):
//! - VOLT: two stock super-surface captures `[O]` from two P100 cards (both
//!   VBIOS 86.00.4D.00.01) are byte-identical and fix the P100 device/rail/
//!   policy byte layout; the fixture-derived 86.00.41.00.06 shape matches them
//!   byte-for-byte on both controller strides in the env-gated oracle.
//!   [`gp100_pmu_volt_groups`](super::gp100_pmu_volt_groups) holds the
//!   byte-exact production window encoders behind `LayoutProvenance::p100`;
//!   `emit` below remains the whole-family refusal hook.
//! - THERM: the stock super-surface capture fixes the 0x22 device and 0x23
//!   channel layouts (including the P100 provider/selector bounds and the
//!   uninitialized extended device fields on the 3-byte thermal table).
//!   [`gp100_pmu_therm_groups`](super::gp100_pmu_therm_groups) holds the
//!   production window encoders behind `LayoutProvenance::p100`; classes
//!   0x24/0x25 still have no established VBIOS input or output layout, 0x25's
//!   scratch size is unknown, and #2277 models a unit 0x14 function 0x03
//!   request that conflicts with the class-0x25 constructor, so its opcode is
//!   unresolved. The validator and `emit` refuse both classes explicitly.
//! - CLK: the stock super-surface capture fixes the P100 HAL 1 per-domain
//!   identity/mask table, two-VF-entry program layout, VIN entry calibration
//!   words, NAFLL LUT/leader layout, VF point generation and both 34/42-byte
//!   frequency-controller forms (VIN calibration source remains `[U]` and is
//!   a caller input). [`gp100_pmu_clk_groups`](super::gp100_pmu_clk_groups)
//!   holds the byte-exact production window encoders behind
//!   `LayoutProvenance::p100`; `emit` below remains the whole-family refusal
//!   hook.
//! - The CLK 0x05 status window descriptor reports `0xa0220` bytes, the
//!   feature-gated dual-table extent (a second `0x50110` window at
//!   `+0x50110`), while the single-table replay copy-out used `0x50110`
//!   (`0x110 + 2048 * 0xa0`) and `slots` counts one table's 2048 slots. The
//!   descriptor keeps the reported region and marks it unproven.
//!
//! Every check is bounds-safe on the parsed tables; a shape this code does
//! not recognise yields a [`Refusal`], never a panic and never fabricated
//! bytes.

use super::gp100_clock_tables::{DOMAIN_COUNT, FIXED, MASTER, SLAVE};
use super::gp100_perf_tables::{Vfe, EQU_DISABLED, THERM_DEVICE_GPU};
use super::gp100_vbios_tables::Gp100TableSource;
use super::gp100_voltage::{
    DEVICE_PSV, DEVICE_TYPE_1, DOMAIN_HAL_SPLIT_RAIL, DOMAIN_LOGIC, DOMAIN_SRAM,
    POLICY_SPLIT_RAIL_MULTI_STEP,
};

pub const UNIT_VOLT: u8 = 0x0e;
pub const UNIT_THERM: u8 = 0x14;
pub const UNIT_CLK: u8 = 0x0d;

/// Function ID of a low-priority `BOARDOBJ_GRP_CMD` request.
pub const FUNC_BOARDOBJ_GRP_CMD: u8 = 0x00;
/// Size in bytes of the `BOARDOBJ_GRP_CMD` request envelope.
pub const REQUEST_BYTES: usize = 0x14;
/// Byte 4 value the PMU transport writes into every board-object request
/// (`STATUS_PRESET`); [`group_request`] leaves byte 4 zero.
pub const TRANSPORT_STATUS_PRESET: u8 = 0x1b;

/// P100 clocks-table domain HAL (1; GP107 uses 2).
pub const P100_CLK_HAL: u8 = 1;
/// P100 VBIOS table counts established from both images.
pub const P100_FLL_COUNT: u8 = 9;
pub const P100_VIN_COUNT: u8 = 8;
pub const P100_CONTROLLER_COUNT: u8 = 9;
/// P100 frequency-controller record strides (86.00.41 and 86.00.4d).
pub const P100_CONTROLLER_STRIDES: [u8; 2] = [34, 42];
/// P100 split-rail voltage devices and DCB GPIO VID lines.
pub const P100_VOLT_DEVICES: u8 = 2;
pub const P100_GPIO_VID_LINES: u32 = 7;
/// P100 thermal tables describe one GPU device.
pub const P100_THERM_GPU_DEVICES: usize = 1;

/// One super-surface window: offset, header bytes, per-entry stride, window
/// length and slot capacity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    pub surface: u32,
    pub header: u32,
    pub entry: u32,
    pub region: u32,
    pub slots: u32,
}

const fn region(surface: u32, header: u32, entry: u32, region: u32, slots: u32) -> Region {
    assert!(region >= header + entry * slots);
    Region {
        surface,
        header,
        entry,
        region,
        slots,
    }
}

/// Whether a zero-diff oracle proves the P100 byte encoder for a group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OracleStatus {
    /// Surface/header/entry metadata is `[A]`/`[O]`, but the P100 byte
    /// encoder has no zero-diff oracle on both images yet: `emit` refuses.
    UnprovenEncoder,
    /// The VBIOS input table and/or PMU opcode layout is unknown `[M]`:
    /// the validator and `emit` refuse explicitly.
    MissingLayout,
}

/// One VOLT/THERM/CLK board-object group as stock configures it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroupDesc {
    pub unit: u8,
    pub class: u8,
    pub name: &'static str,
    /// `CMD_SET` super-surface window.
    pub set: Region,
    /// Scratch bytes stock allocates for the group; `None` means unknown `[M]`.
    pub scratch: Option<u32>,
    /// Status/copy-out (`bCopyOut = 1`) windows in stock order; empty means
    /// no status region was found.
    pub status: &'static [Region],
    pub oracle: OracleStatus,
}

impl GroupDesc {
    /// The 0x14-byte request envelope for this group. Byte 4 (the transport's
    /// status preset, [`TRANSPORT_STATUS_PRESET`]) is left zero.
    pub fn request(&self, copy_out: bool) -> [u8; REQUEST_BYTES] {
        group_request(self.unit, self.class, copy_out)
    }

    /// The primary status/copy-out window, when stock registers one.
    pub fn copy_out(&self) -> Option<&'static Region> {
        self.status.first()
    }
}

/// VOLT unit 0x0e, in stock `CMD_SET` order (device, rail, policy).
pub static VOLT_GROUPS: [GroupDesc; 3] = [
    // _nv060941rm (0x9d0340). No status/copy-out region was found.
    GroupDesc {
        unit: UNIT_VOLT,
        class: 0x13,
        name: "VOLT_DEVICE",
        set: region(0x1e_4b50, 0x10, 0x40, 0x810, 32),
        scratch: Some(0x40),
        status: &[],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv060968rm (0x9caea0); copy-out status at 0x1e_6da0.
    GroupDesc {
        unit: UNIT_VOLT,
        class: 0x12,
        name: "VOLT_RAIL",
        set: region(0x1e_5770, 0x20, 0x50, 0xa20, 32),
        scratch: Some(0x50),
        status: &[region(0x1e_6da0, 0x10, 0x60, 0xc10, 32)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv060945rm (0x9d4410); copy-out status at 0x1e_6190.
    GroupDesc {
        unit: UNIT_VOLT,
        class: 0x14,
        name: "VOLT_POLICY",
        set: region(0x1e_5360, 0x10, 0x20, 0x410, 32),
        scratch: Some(0x20),
        status: &[region(0x1e_6190, 0x10, 0x60, 0xc10, 32)],
        oracle: OracleStatus::UnprovenEncoder,
    },
];

/// THERM unit 0x14. Classes 0x22..0x24 are stock's three `CMD_SET`s; class
/// 0x25's opcode and VBIOS input layout are unresolved (`[M]`, see module
/// docs), so both 0x24 and 0x25 refuse.
pub static THERM_GROUPS: [GroupDesc; 4] = [
    // _nv059036rm (0xa78d70); status at 0x43850.
    GroupDesc {
        unit: UNIT_THERM,
        class: 0x22,
        name: "THERM_DEVICE",
        set: region(0x3c4b0, 0x10, 0x20, 0x410, 32),
        scratch: Some(0x20),
        status: &[region(0x43850, 0x10, 0x10, 0x210, 32)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv058901rm (0xa74970); status at 0x3dd30.
    GroupDesc {
        unit: UNIT_THERM,
        class: 0x23,
        name: "THERM_CHANNEL",
        set: region(0x394b0, 0x30, 0x30, 0x3000, 255),
        scratch: Some(0x30),
        status: &[region(0x3dd30, 0x30, 0x40, 0x3ff0, 255)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv059151rm (0xa817c0); VBIOS input/output layout unknown [M]; status
    // at 0x42130 has a 0x120-byte header.
    GroupDesc {
        unit: UNIT_THERM,
        class: 0x24,
        name: "THERM_POLICY_24",
        set: region(0x3cae0, 0x50, 0x90, 0x1250, 32),
        scratch: Some(0x90),
        status: &[region(0x42130, 0x120, 0xb0, 0x1720, 32)],
        oracle: OracleStatus::MissingLayout,
    },
    // _nv059442rm (0xa66f10); scratch, VBIOS input and output layouts unknown
    // [M]; status at 0x41d20.
    GroupDesc {
        unit: UNIT_THERM,
        class: 0x25,
        name: "THERM_POLICY_25",
        set: region(0x3c8c0, 0x20, 0x10, 0x220, 32),
        scratch: None,
        status: &[region(0x41d20, 0x10, 0x20, 0x410, 32)],
        oracle: OracleStatus::MissingLayout,
    },
];

/// CLK unit 0x0d, classes 0x01..0x06 in stock order.
pub static CLK_GROUPS: [GroupDesc; 6] = [
    // _nv020295rm (0x196640); status at 0x27a0c0.
    GroupDesc {
        unit: UNIT_CLK,
        class: 0x01,
        name: "CLK_DOMAIN",
        set: region(0x079d30, 0x70, 0x190, 0x3270, 32),
        scratch: Some(0x190),
        status: &[region(0x27a0c0, 0x30, 0x20, 0x430, 32)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv020005rm (0x1a6090); status at 0x159280.
    GroupDesc {
        unit: UNIT_CLK,
        class: 0x02,
        name: "CLK_PROG",
        set: region(0x07f3f0, 0x30, 0xb0, 0xaf80, 255),
        scratch: Some(0xb0),
        status: &[region(0x159280, 0x30, 0x10, 0x1020, 255)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv020139rm (0x1d47f0); status at 0xaabc0.
    GroupDesc {
        unit: UNIT_CLK,
        class: 0x03,
        name: "CLK_ADC_VIN",
        set: region(0x079500, 0x30, 0x40, 0x830, 32),
        scratch: Some(0x40),
        status: &[region(0xaabc0, 0x10, 0x30, 0x610, 32)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv020625rm (0x1d0620); statuses at 0xac840 and 0x542000.
    GroupDesc {
        unit: UNIT_CLK,
        class: 0x04,
        name: "CLK_NAFLL",
        set: region(0x07ebc0, 0x30, 0x40, 0x830, 32),
        scratch: Some(0x40),
        status: &[
            region(0xac840, 0x10, 0x620, 0xc410, 32),
            region(0x542000, 0x10, 0x830, 0x10610, 32),
        ],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv020041rm (0x1aed50); the reported status window is the dual-table
    // 0xa0220 bytes (second window at +0x50110), while the single-table
    // replay copy-out used 0x50110 (0x110 + 2048 * 0xa0); slots is per table
    // and the dual status extent is unproven [M].
    GroupDesc {
        unit: UNIT_CLK,
        class: 0x05,
        name: "CLK_VF_POINT",
        set: region(0x08a370, 0x110, 0x20, 0x10110, 2048),
        scratch: Some(0x110),
        status: &[region(0xb8c50, 0x110, 0xa0, 0xa0220, 2048)],
        oracle: OracleStatus::UnprovenEncoder,
    },
    // _nv019994rm (0x1c6d90); status at 0xab1d0.
    GroupDesc {
        unit: UNIT_CLK,
        class: 0x06,
        name: "CLK_FREQ_CONTROL",
        set: region(0x07cfa0, 0x20, 0xe0, 0x1c20, 32),
        scratch: Some(0xe0),
        status: &[region(0xab1d0, 0x70, 0xb0, 0x1670, 32)],
        oracle: OracleStatus::UnprovenEncoder,
    },
];

/// Look up a group descriptor by `(unit, class)`.
pub fn group(unit: u8, class: u8) -> Option<&'static GroupDesc> {
    let groups: &[GroupDesc] = match unit {
        UNIT_VOLT => &VOLT_GROUPS,
        UNIT_THERM => &THERM_GROUPS,
        UNIT_CLK => &CLK_GROUPS,
        _ => return None,
    };
    groups.iter().find(|desc| desc.class == class)
}

/// Build the 0x14-byte `BOARDOBJ_GRP_CMD` request envelope: `[1]` unit,
/// `[2]` function 0, `[0x10]` class, `[0x11]` copy-out flag. Byte 4 is left
/// zero for the PMU transport to set [`TRANSPORT_STATUS_PRESET`].
pub fn group_request(unit: u8, class: u8, copy_out: bool) -> [u8; REQUEST_BYTES] {
    let mut request = [0u8; REQUEST_BYTES];
    request[1] = unit;
    request[2] = FUNC_BOARDOBJ_GRP_CMD;
    request[0x10] = class;
    request[0x11] = u8::from(copy_out);
    request
}

/// Why a group or table shape is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// Not one of the VOLT/THERM/CLK board-object groups.
    UnknownGroup { unit: u8, class: u8 },
    /// The group has metadata but no proven P100 byte encoder yet.
    UnprovenEncoder { unit: u8, class: u8 },
    /// THERM class 0x24/0x25 has no established VBIOS table or PMU layout.
    UnsupportedThermClass(u8),
    /// The voltage rail table's domain HAL is not split-rail HAL 1.
    VoltHal(u8),
    /// The voltage table does not enable exactly the two P100 devices.
    VoltDeviceCount(u8),
    /// A voltage rail index is not P100's LOGIC 0 / SRAM 1.
    VoltRailIndex(u8),
    /// A rail entry's caller-supplied device mask is zero or names a disabled device slot.
    VoltRailDevMask(u32),
    /// A split-rail domain has no voltage device.
    VoltDeviceDomain(u8),
    /// A domain's voltage device kind is not P100's (LOGIC type 1, SRAM PSV 2).
    VoltDeviceKind { domain: u8, kind: u8 },
    /// The voltage device rows are not LOGIC at slot 0 and SRAM at slot 1.
    VoltDeviceOrder { logic: u8, sram: u8 },
    /// The VBIOS policy kind is not split-rail multi-step (2).
    VoltPolicyKind(u8),
    /// The split-rail policy does not drive LOGIC from SRAM.
    VoltPolicyDomains { master: u8, slave: u8 },
    /// The split-rail policy omits its minimum or maximum delta equation.
    VoltPolicyDelta,
    /// The LOGIC device VID mask disagrees with the DCB GPIO VID mask.
    VoltVidMask { device: u8, gpio: u8 },
    /// The DCB GPIO table does not expose the seven P100 VID lines.
    VoltGpioLines(u32),
    /// The thermal device table does not enable exactly one GPU device.
    ThermGpuDevices(usize),
    /// The thermal channel table has no enabled channels.
    ThermChannels,
    /// A thermal channel-header index does not name an enabled channel.
    ThermChannelHeader { slot: u8, index: u8 },
    /// The clocks table domain HAL is not P100 HAL 1.
    ClkHal(u8),
    /// A clock domain has a usage other than fixed/master/slave (0/1/2).
    ClkDomainUsage { index: u8, usage: u8 },
    /// A clock domain's program range leaves the program table.
    ClkDomainProgram(u8),
    /// The clocks table has no master or no slave domain.
    ClkDomains,
    /// The FLL table count is not P100's 9.
    ClkFllCount(u8),
    /// An FLL row, device ID or VIN/controller reference is duplicate or invalid.
    ClkFllReference(u8),
    /// The FLL domain distribution is not P100's six on domain 0 plus 1, 2, 4.
    ClkFllDomains,
    /// The VIN table count is not P100's 8.
    ClkVinCount(u8),
    /// A VIN row or device ID is duplicate or invalid.
    ClkVinReference(u8),
    /// The VIN descriptors do not cover both split-rail voltage domains.
    ClkVinDomains,
    /// The frequency-controller table count is not P100's 9.
    ClkControllerCount(u8),
    /// The frequency-controller record stride is not 34 or 42.
    ClkControllerStride(u8),
    /// A frequency-controller row, ID or domain reference is invalid.
    ClkControllerReference(u8),
    /// FLL and frequency-controller sets differ.
    ClkControllerLinks,
    /// A table names a VFE equation that is absent or disabled.
    VfeReference(u8),
    /// The parsed VBIOS shape is not one of the two supported P100 images.
    UnprovenVbiosShape { stride: u8, base_header: u8 },
    /// A parsed P100 shape value differs from the value the captured VOLT
    /// layout proves.
    VoltShapeMismatch,
    /// A parsed P100 THERM shape value differs from the value the captured
    /// THERM layout proves.
    ThermShapeMismatch,
    /// A thermal device row is not the captured P100 GPU device shape.
    ThermDeviceRow(u8),
    /// A thermal channel row has an unsupported provider/sensor/flag shape.
    ThermChannelShape(u8),
    /// A parsed P100 shape value differs from the value the captured CLK
    /// layout proves.
    ClkShapeMismatch,
    /// The VIN calibration inputs do not cover each parsed P100 VIN device
    /// ID exactly once.
    ClkAdcCalibration,
    /// A frequency-controller record has nonzero bytes outside the captured
    /// P100 layout (`extra[3]` or `extra[7]`).
    ClkControllerExtra,
    /// The output slice is not the exact length of the requested window.
    BufferLength { expected: u32, got: u32 },
}

impl Refusal {
    /// Explicit human-readable reason for a refusal.
    pub fn reason(self) -> &'static str {
        match self {
            Self::UnknownGroup { .. } => "unknown PMU unit/class",
            Self::UnprovenEncoder { .. } => {
                "P100 byte layout not proven by a zero-diff oracle on both VBIOS images"
            }
            Self::UnsupportedThermClass(_) => {
                "THERM class 0x24/0x25 has no VBIOS parser or established P100 layout"
            }
            Self::VoltHal(_) => "voltage rail domain HAL is not split-rail HAL 1",
            Self::VoltDeviceCount(_) => "voltage table does not enable two P100 devices",
            Self::VoltRailIndex(_) => "voltage rail index is not P100's LOGIC 0 / SRAM 1",
            Self::VoltRailDevMask(_) => "rail device mask is zero or names a disabled device slot",
            Self::VoltDeviceDomain(_) => "split-rail voltage domain has no device",
            Self::VoltDeviceKind { .. } => {
                "voltage device kind is not P100 LOGIC type 1 / SRAM PSV type 2"
            }
            Self::VoltDeviceOrder { .. } => "voltage device slots are not LOGIC 0 and SRAM 1",
            Self::VoltPolicyKind(_) => "voltage policy is not split-rail multi-step (2)",
            Self::VoltPolicyDomains { .. } => "voltage policy is not LOGIC -> SRAM",
            Self::VoltPolicyDelta => "split-rail policy omits a delta equation",
            Self::VoltVidMask { .. } => "LOGIC device VID mask disagrees with DCB GPIO VID",
            Self::VoltGpioLines(_) => "DCB GPIO table does not expose seven P100 VID lines",
            Self::ThermGpuDevices(_) => "thermal device table does not enable one GPU device",
            Self::ThermChannels => "thermal channel table has no enabled channels",
            Self::ThermChannelHeader { .. } => "thermal channel header names a disabled channel",
            Self::ClkHal(_) => "clock domain HAL is not P100 HAL 1",
            Self::ClkDomainUsage { .. } => "clock domain usage is not fixed/master/slave",
            Self::ClkDomainProgram(_) => "clock domain program range is out of bounds",
            Self::ClkDomains => "clock domain table has no master or slave domain",
            Self::ClkFllCount(_) => "FLL table count is not P100's 9",
            Self::ClkFllReference(_) => "FLL row, device ID or reference is duplicate or invalid",
            Self::ClkFllDomains => "FLL domains are not P100's 6x domain 0 plus 1, 2, 4",
            Self::ClkVinCount(_) => "VIN table count is not P100's 8",
            Self::ClkVinReference(_) => "VIN row or device ID is duplicate or invalid",
            Self::ClkVinDomains => "VIN descriptors do not cover both voltage domains",
            Self::ClkControllerCount(_) => "frequency-controller count is not P100's 9",
            Self::ClkControllerStride(_) => "frequency-controller stride is not 34 or 42",
            Self::ClkControllerReference(_) => {
                "frequency-controller row, ID or domain reference is invalid"
            }
            Self::ClkControllerLinks => "FLL and frequency-controller sets do not match",
            Self::VfeReference(_) => "table references an absent or disabled VFE equation",
            Self::UnprovenVbiosShape { .. } => {
                "VBIOS shape is not one of the two supported P100 images"
            }
            Self::VoltShapeMismatch => {
                "parsed P100 shape value differs from the captured VOLT layout"
            }
            Self::ThermShapeMismatch => {
                "parsed P100 shape value differs from the captured THERM layout"
            }
            Self::ThermDeviceRow(_) => {
                "thermal device row is not the captured P100 GPU device shape"
            }
            Self::ThermChannelShape(_) => {
                "thermal channel row has an unsupported provider/sensor/flag shape"
            }
            Self::ClkShapeMismatch => {
                "parsed P100 shape value differs from the captured CLK layout"
            }
            Self::ClkAdcCalibration => {
                "VIN calibration inputs do not cover the parsed P100 VIN device IDs"
            }
            Self::ClkControllerExtra => {
                "frequency-controller record has bytes outside the captured P100 layout"
            }
            Self::BufferLength { .. } => "output buffer is not the exact window length",
        }
    }
}

/// VBIOS-derived masks, slots and indices for the VOLT tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ValidatedVolt {
    /// Bit `i` set for each enabled voltage-device slot.
    pub device_mask: u32,
    /// Highest enabled device slot + 1.
    pub device_slots: u16,
    pub logic_device: u8,
    pub sram_device: u8,
    /// Bit `r` set for each rail (0 and 1).
    pub rail_mask: u32,
    pub rail_count: u8,
    /// Power-equation indices named by rails 0 and 1.
    pub power_equations: [u8; 2],
    /// Policy-table header byte 4 (`VoltageTables::perf_core_policy`; 0).
    pub policy_header: u8,
    pub domain_hal: u8,
    pub logic_vid_mask: u8,
    pub delta_min_equation: u8,
    pub delta_max_equation: u8,
}

/// VBIOS-derived masks, slots and indices for the THERM devices/channels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ValidatedTherm {
    pub gpu_devices: u8,
    pub device_rows: u16,
    /// Bit `i` set for each enabled GPU device slot.
    pub device_mask: u32,
    /// Highest enabled GPU device slot + 1.
    pub device_slots: u16,
    /// Bit `i` set for each enabled channel slot.
    pub channel_mask: u32,
    pub enabled_channels: u8,
    /// Highest enabled channel slot + 1.
    pub channel_slots: u16,
    pub channel_rows: u16,
    /// GPU average, GPU max, board, memory and PSU channel indices (0xff skip).
    pub channel_header: [u8; 5],
}

/// VBIOS-derived masks, slots and indices for the CLK tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ValidatedClk {
    pub hal: u8,
    /// All ten HAL-1 domain slots present.
    pub domain_mask: u32,
    /// Domains whose entries own programs (masters and slaves).
    pub programmable_mask: u32,
    pub master_mask: u32,
    pub slave_mask: u32,
    pub fixed_mask: u32,
    pub program_count: u8,
    /// Bit `i` set for each enabled FLL row.
    pub fll_mask: u32,
    pub fll_count: u8,
    /// Bit `d` set for each FLL device ID.
    pub fll_device_mask: u32,
    /// Bit `d` set for each clock domain carrying an FLL.
    pub fll_domain_mask: u32,
    /// Bit `i` set for each enabled VIN row.
    pub vin_mask: u32,
    pub vin_count: u8,
    /// Bit `d` set for each VIN device ID.
    pub vin_device_mask: u32,
    /// Bit `d` set for each split-rail voltage domain (0 and 1).
    pub vin_domain_mask: u32,
    /// Bit `i` set for each enabled frequency-controller row.
    pub controller_mask: u32,
    pub controller_count: u8,
    pub controller_stride: u8,
    /// Bit `d` set for each domain carrying a controller.
    pub controller_domain_mask: u32,
    /// Bit `d` set for each controller ID.
    pub controller_id_mask: u32,
}

/// The VBIOS-derived VOLT/THERM/CLK validation result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ValidatedP100 {
    pub volt: ValidatedVolt,
    pub therm: ValidatedTherm,
    pub clk: ValidatedClk,
}

impl ValidatedP100 {
    /// Descriptor for a group whose VBIOS inputs validated. THERM classes
    /// 0x24/0x25 have no established layout `[M]` and are refused; the
    /// returned group's [`GroupDesc::oracle`] still governs `emit`.
    pub fn group(&self, unit: u8, class: u8) -> Result<&'static GroupDesc, Refusal> {
        let desc = group(unit, class).ok_or(Refusal::UnknownGroup { unit, class })?;
        if desc.oracle == OracleStatus::MissingLayout {
            return Err(Refusal::UnsupportedThermClass(class));
        }
        Ok(desc)
    }
}

fn vfe_equation_enabled(vfe: &Vfe<'_>, index: u8) -> bool {
    vfe.equation(index)
        .is_some_and(|equation| equation[0] != EQU_DISABLED)
}

/// Validate the P100 VOLT/THERM/CLK VBIOS tables and return their masks,
/// slots and indices. Table versions and exact base shapes are enforced by
/// the existing parsers before this point; the validator re-checks the P100
/// HALs, counts, strides, device order/kinds, split-rail policy, duplicate
/// or out-of-range references and VFE equation references, and refuses any
/// mismatch.
pub fn validate_p100_pmu_clock_tables<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
) -> Result<ValidatedP100, Refusal> {
    let volt = validate_volt(tables)?;
    let therm = validate_therm(tables)?;
    let clk = validate_clk(tables)?;
    Ok(ValidatedP100 { volt, therm, clk })
}

fn validate_volt<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
) -> Result<ValidatedVolt, Refusal> {
    let voltage = tables.voltage();
    if voltage.domain_hal != DOMAIN_HAL_SPLIT_RAIL {
        return Err(Refusal::VoltHal(voltage.domain_hal));
    }
    if voltage.device_count() != P100_VOLT_DEVICES {
        return Err(Refusal::VoltDeviceCount(voltage.device_count()));
    }
    let logic = voltage
        .device_for_domain(DOMAIN_LOGIC)
        .ok_or(Refusal::VoltDeviceDomain(DOMAIN_LOGIC))?;
    let sram = voltage
        .device_for_domain(DOMAIN_SRAM)
        .ok_or(Refusal::VoltDeviceDomain(DOMAIN_SRAM))?;
    if logic.kind != DEVICE_TYPE_1 {
        return Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_LOGIC,
            kind: logic.kind,
        });
    }
    if sram.kind != DEVICE_PSV {
        return Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: sram.kind,
        });
    }
    if logic.index != 0 || sram.index != 1 {
        return Err(Refusal::VoltDeviceOrder {
            logic: logic.index,
            sram: sram.index,
        });
    }
    let gpio = tables.gpio();
    let vid_lines = gpio.vid_lines();
    if vid_lines != P100_GPIO_VID_LINES {
        return Err(Refusal::VoltGpioLines(vid_lines));
    }
    if logic.vid_mask() != Some(gpio.vid_mask) {
        return Err(Refusal::VoltVidMask {
            device: logic.vid_mask().unwrap_or(0),
            gpio: gpio.vid_mask,
        });
    }
    let logic_vid_mask = gpio.vid_mask;
    let mut device_mask = 0u32;
    for device in voltage.devices_iter() {
        let bit = 1u32
            .checked_shl(u32::from(device.index))
            .ok_or(Refusal::VoltDeviceOrder {
                logic: logic.index,
                sram: sram.index,
            })?;
        device_mask |= bit;
    }
    if device_mask.count_ones() != u32::from(P100_VOLT_DEVICES) {
        return Err(Refusal::VoltDeviceCount(voltage.device_count()));
    }
    let rails = voltage.rails();
    let rail_mask = rails
        .iter()
        .fold(0u32, |mask, rail| mask | (1u32 << rail.index));
    let policy = voltage.policy;
    if policy.kind != POLICY_SPLIT_RAIL_MULTI_STEP {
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
    for index in voltage
        .rail_vfe_equations()
        .chain(voltage.policy_vfe_equations())
    {
        if !vfe_equation_enabled(tables.vfe(), index) {
            return Err(Refusal::VfeReference(index));
        }
    }
    Ok(ValidatedVolt {
        device_mask,
        device_slots: (32 - device_mask.leading_zeros()) as u16,
        logic_device: logic.index,
        sram_device: sram.index,
        rail_mask,
        rail_count: rails.len() as u8,
        power_equations: [rails[0].power_equation, rails[1].power_equation],
        policy_header: voltage.perf_core_policy,
        domain_hal: voltage.domain_hal,
        logic_vid_mask,
        delta_min_equation: policy.delta_min_equation,
        delta_max_equation: policy.delta_max_equation,
    })
}

fn validate_therm<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
) -> Result<ValidatedTherm, Refusal> {
    let thermal = tables.thermal();
    if thermal.gpu_devices() != P100_THERM_GPU_DEVICES {
        return Err(Refusal::ThermGpuDevices(thermal.gpu_devices()));
    }
    let device_rows = thermal.device_rows();
    let mut device_mask = 0u32;
    for index in 0..device_rows {
        let slot =
            u8::try_from(index).map_err(|_| Refusal::ThermGpuDevices(thermal.gpu_devices()))?;
        let row = thermal
            .device(slot)
            .ok_or(Refusal::ThermGpuDevices(thermal.gpu_devices()))?;
        if row[0] == THERM_DEVICE_GPU {
            let bit = 1u32
                .checked_shl(index as u32)
                .ok_or(Refusal::ThermGpuDevices(thermal.gpu_devices()))?;
            device_mask |= bit;
        }
    }
    if device_mask.count_ones() as usize != P100_THERM_GPU_DEVICES {
        return Err(Refusal::ThermGpuDevices(thermal.gpu_devices()));
    }
    let channel_rows = thermal.channel_rows();
    if channel_rows == 0 || channel_rows > 32 {
        return Err(Refusal::ThermChannels);
    }
    let mut channel_mask = 0u32;
    for index in 0..channel_rows {
        if thermal.is_channel(index as u8) {
            channel_mask |= 1u32 << index;
        }
    }
    let enabled_channels = channel_mask.count_ones() as u8;
    if enabled_channels == 0 {
        return Err(Refusal::ThermChannels);
    }
    for (slot, &index) in thermal.channel_header.iter().enumerate() {
        if index != 0xff && !thermal.is_channel(index) {
            return Err(Refusal::ThermChannelHeader {
                slot: slot as u8,
                index,
            });
        }
    }
    Ok(ValidatedTherm {
        gpu_devices: 1,
        device_rows: device_rows as u16,
        device_mask,
        device_slots: (32 - device_mask.leading_zeros()) as u16,
        channel_mask,
        enabled_channels,
        channel_slots: (32 - channel_mask.leading_zeros()) as u16,
        channel_rows: channel_rows as u16,
        channel_header: thermal.channel_header,
    })
}

fn validate_clk<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Result<ValidatedClk, Refusal> {
    let clocks = tables.clocks();
    let domains = &clocks.domains;
    if domains.hal != P100_CLK_HAL {
        return Err(Refusal::ClkHal(domains.hal));
    }
    let programs = clocks.programs.programs();
    let program_count = programs.len();
    let (mut domain_mask, mut master_mask, mut slave_mask, mut fixed_mask) = (0, 0, 0, 0);
    for domain in domains.domains() {
        let bit = 1u32
            .checked_shl(u32::from(domain.index))
            .ok_or(Refusal::ClkDomainProgram(domain.index))?;
        domain_mask |= bit;
        match domain.usage {
            MASTER => master_mask |= bit,
            SLAVE => slave_mask |= bit,
            FIXED => fixed_mask |= bit,
            usage => {
                return Err(Refusal::ClkDomainUsage {
                    index: domain.index,
                    usage,
                })
            }
        }
        if let Some((first, last)) = domain.programs {
            if first > last || usize::from(last) >= program_count {
                return Err(Refusal::ClkDomainProgram(domain.index));
            }
        }
    }
    if domain_mask != (1u32 << DOMAIN_COUNT) - 1 || master_mask == 0 || slave_mask == 0 {
        return Err(Refusal::ClkDomains);
    }
    for index in clocks.programs.vfe_equations() {
        if !vfe_equation_enabled(tables.vfe(), index) {
            return Err(Refusal::VfeReference(index));
        }
    }

    let fll_count = clocks.flls.count();
    if fll_count != P100_FLL_COUNT {
        return Err(Refusal::ClkFllCount(fll_count));
    }
    let (mut fll_mask, mut fll_device_mask, mut fll_domain_mask) = (0u32, 0u32, 0u32);
    let mut fll_domain_counts = [0u8; DOMAIN_COUNT];
    for fll in clocks.flls.flls() {
        let row = 1u32
            .checked_shl(u32::from(fll.index))
            .filter(|bit| fll_mask & bit == 0)
            .ok_or(Refusal::ClkFllReference(fll.index))?;
        fll_mask |= row;
        let device = 1u32
            .checked_shl(u32::from(fll.device_id))
            .filter(|bit| fll_device_mask & bit == 0)
            .ok_or(Refusal::ClkFllReference(fll.index))?;
        fll_device_mask |= device;
        let domain = 1u32
            .checked_shl(u32::from(fll.domain))
            .ok_or(Refusal::ClkFllReference(fll.index))?;
        fll_domain_mask |= domain;
        let counts = fll_domain_counts
            .get_mut(usize::from(fll.domain))
            .ok_or(Refusal::ClkFllReference(fll.index))?;
        *counts = counts
            .checked_add(1)
            .ok_or(Refusal::ClkFllReference(fll.index))?;
        let vins_ok = clocks
            .vins
            .get(fll.vin_logic)
            .is_some_and(|vin| vin.volt_domain == DOMAIN_LOGIC)
            && clocks
                .vins
                .get(fll.vin_sram)
                .is_some_and(|vin| vin.volt_domain == DOMAIN_SRAM);
        let controller_ok = clocks
            .controllers
            .get(fll.freq_controller)
            .is_some_and(|controller| {
                controller.domain == fll.domain && controller.id == fll.device_id
            });
        if !vins_ok || !controller_ok {
            return Err(Refusal::ClkFllReference(fll.index));
        }
        if fll.min_freq_vfe_equation != u8::MAX
            && !vfe_equation_enabled(tables.vfe(), fll.min_freq_vfe_equation)
        {
            return Err(Refusal::VfeReference(fll.min_freq_vfe_equation));
        }
    }
    if fll_mask.count_ones() != u32::from(P100_FLL_COUNT)
        || fll_device_mask.count_ones() != u32::from(P100_FLL_COUNT)
    {
        return Err(Refusal::ClkFllCount(fll_count));
    }
    // Six GPC FLLs share domain 0; FLLs also clock domains 1, 2 and 4.
    if fll_domain_counts[0] != 6 || fll_domain_mask != 0x17 {
        return Err(Refusal::ClkFllDomains);
    }

    let vin_count = clocks.vins.count();
    if vin_count != P100_VIN_COUNT {
        return Err(Refusal::ClkVinCount(vin_count));
    }
    let (mut vin_mask, mut vin_device_mask, mut vin_domain_mask) = (0u32, 0u32, 0u32);
    for vin in clocks.vins.vins() {
        let row = 1u32
            .checked_shl(u32::from(vin.index))
            .filter(|bit| vin_mask & bit == 0)
            .ok_or(Refusal::ClkVinReference(vin.index))?;
        vin_mask |= row;
        let device = 1u32
            .checked_shl(u32::from(vin.device_id))
            .filter(|bit| vin_device_mask & bit == 0)
            .ok_or(Refusal::ClkVinReference(vin.index))?;
        vin_device_mask |= device;
        if vin.volt_domain > DOMAIN_SRAM {
            return Err(Refusal::ClkVinReference(vin.index));
        }
        vin_domain_mask |= 1u32 << vin.volt_domain;
    }
    if vin_mask.count_ones() != u32::from(P100_VIN_COUNT)
        || vin_device_mask.count_ones() != u32::from(P100_VIN_COUNT)
    {
        return Err(Refusal::ClkVinCount(vin_count));
    }
    if vin_domain_mask != 0x3 {
        return Err(Refusal::ClkVinDomains);
    }

    let controller_count = clocks.controllers.count();
    if controller_count != P100_CONTROLLER_COUNT {
        return Err(Refusal::ClkControllerCount(controller_count));
    }
    let stride = clocks.controllers.stride;
    if !P100_CONTROLLER_STRIDES.contains(&stride) {
        return Err(Refusal::ClkControllerStride(stride));
    }
    let (mut controller_mask, mut controller_domain_mask, mut controller_id_mask) =
        (0u32, 0u32, 0u32);
    for controller in clocks.controllers.controllers() {
        let row = 1u32
            .checked_shl(u32::from(controller.index))
            .filter(|bit| controller_mask & bit == 0)
            .ok_or(Refusal::ClkControllerReference(controller.index))?;
        controller_mask |= row;
        let id = 1u32
            .checked_shl(u32::from(controller.id))
            .filter(|bit| controller_id_mask & bit == 0)
            .ok_or(Refusal::ClkControllerReference(controller.index))?;
        controller_id_mask |= id;
        let domain = clocks
            .domains
            .get(controller.domain)
            .ok_or(Refusal::ClkControllerReference(controller.index))?;
        if domain.programs.is_none() {
            return Err(Refusal::ClkControllerReference(controller.index));
        }
        controller_domain_mask |= 1u32 << controller.domain;
    }
    if controller_mask.count_ones() != u32::from(P100_CONTROLLER_COUNT)
        || controller_id_mask.count_ones() != u32::from(P100_CONTROLLER_COUNT)
    {
        return Err(Refusal::ClkControllerCount(controller_count));
    }
    if controller_domain_mask != fll_domain_mask || controller_id_mask != fll_device_mask {
        return Err(Refusal::ClkControllerLinks);
    }
    Ok(ValidatedClk {
        hal: domains.hal,
        domain_mask,
        programmable_mask: master_mask | slave_mask,
        master_mask,
        slave_mask,
        fixed_mask,
        program_count: program_count as u8,
        fll_mask,
        fll_count,
        fll_device_mask,
        fll_domain_mask,
        vin_mask,
        vin_count,
        vin_device_mask,
        vin_domain_mask,
        controller_mask,
        controller_count,
        controller_stride: stride,
        controller_domain_mask,
        controller_id_mask,
    })
}

/// Refuse to emit a group's SET bytes: every VOLT/THERM/CLK group is refused
/// until its byte layout passes the zero-diff oracle on both P100 images.
/// Nothing is written to `_sink`; THERM 0x24/0x25 refuse with
/// [`Refusal::UnsupportedThermClass`].
pub fn emit<S: FnMut(u32, u8)>(unit: u8, class: u8, _sink: &mut S) -> Result<(), Refusal> {
    let desc = group(unit, class).ok_or(Refusal::UnknownGroup { unit, class })?;
    match desc.oracle {
        OracleStatus::MissingLayout => Err(Refusal::UnsupportedThermClass(class)),
        OracleStatus::UnprovenEncoder => Err(Refusal::UnprovenEncoder { unit, class }),
    }
}

#[cfg(test)]
#[path = "gp100_pmu_volt_therm_clk_tests.rs"]
mod tests;
