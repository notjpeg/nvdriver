//! Pure Tesla P100 (GP100) class-5 `CLK_VF_POINT` status decode and per-rail
//! `freqToVolt` query API.
//!
//! Scope: pure decoding and lookup only. Nothing here touches a GPU register,
//! BAR0, a PMU transport or command memory, and there is no live caller. The
//! P100 class-5 status window extent and split-rail entry layout are unproven,
//! so the live layout, rail-map and query entry points refuse
//! (`ExtentUnproven`, `DualTableUnproven`, `LayoutUnproven`,
//! `RailLayoutUnproven`). Parsing works
//! only with an explicit caller-supplied [`VfLayout`] token, and rail lookups
//! require an explicit [`VfRailMap`]; this module never falls back to the
//! GV100 132-slot mapping or to a clock program's `gain_equation`.
//!
//! Evidence:
//! - `[A]`/`[O]` status offset `0xb8c50`, header `0x110`, entry stride `0xa0`,
//!   scratch `0x110` and the 0x14-byte `BOARDOBJ_GRP_CMD` copy-out request
//!   come from the P100 `CLK_VF_POINT` descriptor and the recorded #2277
//!   board-object replay. The recorded copy-out used `0x50110` bytes
//!   (`0x110 + 2048 * 0xa0`), the single-table extent. The descriptor reports
//!   a `0xa0220`-byte status region, the feature-gated dual-table extent with
//!   a second `0x50110` window at `+0x50110`; the dual extent is unproven on
//!   P100 and is refused as `DualTableUnproven`. Only the exact `0x50110`
//!   single-table extent and an exact trimmed window are accepted.
//! - `[I]` The observed class-5 entry shape (128 type-3 GPC slots, fixed
//!   type-2 slots, frequency at `+0x0c`, voltage at `+0x10`) is shared with
//!   the GV100 decode path. It is not proven on P100: the caller must pass
//!   [`VfLayout::ObservedClass5`] explicitly.
//! - `[U]` The P100 split-rail layout (which slots and fields carry LOGIC and
//!   SRAM), the meaning of the clock program's two VF entries, the curve
//!   units and the live fuse/temperature inputs are unproven. No rail map is
//!   inferred; the caller supplies [`VfRailMap`] and any validation inputs.
//!
//! All reads are bounds-checked; malformed windows and maps yield a
//! [`Refusal`], never a panic.

use super::gp100_clock_plan::ClockPlan;
use super::gp100_clock_tables::{ClockProgram, DOMAIN_COUNT};
use super::gp100_operating_point::{Rails, RAILS};
use super::gp100_perf_tables::Vfe;
use super::gp100_pmu_volt_therm_clk::{group_request, ValidatedClk, REQUEST_BYTES, UNIT_CLK};
use super::gp100_rail_target::{self, FusePolicy, Target, Temperature, Validated};
use super::gp100_voltage::VoltageTables;
use crate::le::idx;

/// `RM_PMU_UNIT_CLK` class of the VF-point board-object group.
pub const CLASS_VF_POINT: u8 = 0x05;
/// Super-surface offset of the P100 class-5 status/copy-out window.
pub const STATUS_OFFSET: usize = 0x0b_8c50;
/// Status window header size in bytes.
pub const HEADER_BYTES: usize = 0x110;
/// Status entry stride in bytes.
pub const ENTRY_STRIDE: usize = 0xa0;
/// Scratch bytes stock allocates for the class-5 group.
pub const SCRATCH_BYTES: usize = 0x110;
/// Single-table STATUS copy-out length observed in the recorded #2277 replay
/// (`HEADER_BYTES + 2048 * ENTRY_STRIDE`).
pub const OBSERVED_COPY_OUT_BYTES: usize = 0x5_0110;
/// Dual-table STATUS extent reported by the P100 descriptor (two
/// [`OBSERVED_COPY_OUT_BYTES`] windows back to back, the second at
/// `+0x50110`). Feature-gated and unproven on P100, refused as
/// `DualTableUnproven`.
pub const DUAL_STATUS_BYTES: usize = 0xa_0220;
/// Slot capacity of one status table.
pub const MAX_SLOTS: usize = 2048;

/// LOGIC rail index in [`RAILS`] order.
pub const RAIL_LOGIC: u8 = 0;
/// SRAM rail index in [`RAILS`] order.
pub const RAIL_SRAM: u8 = 1;

const GROUP_TYPE: u8 = 0x05;
const HEADER_COUNT_OFFSET: usize = 0x04;
const MASK_OFFSET: usize = 0x08;
const ENTRY_TYPE_GPC: u8 = 3;
const ENTRY_TYPE_FIXED: u8 = 2;
const GPC_SLOTS: usize = 128;
const FIXED_SLOTS: usize = 4;
const MIN_SLOTS: usize = GPC_SLOTS + FIXED_SLOTS;
const FREQ_OFFSET: usize = 0x0c;
const VOLT_OFFSET: usize = 0x10;
const MASK_BYTES: usize = MAX_SLOTS / 8;

const _: () = assert!(OBSERVED_COPY_OUT_BYTES == HEADER_BYTES + MAX_SLOTS * ENTRY_STRIDE);
const _: () = assert!(DUAL_STATUS_BYTES == 2 * OBSERVED_COPY_OUT_BYTES);
const _: () = assert!(MASK_OFFSET + MASK_BYTES <= HEADER_BYTES);
const _: () = assert!(VOLT_OFFSET + 4 <= ENTRY_STRIDE);
const _: () = assert!(MIN_SLOTS <= MAX_SLOTS);

/// Build the 0x14-byte `BOARDOBJ_GRP_CMD` request envelope for a class-5
/// `CLK_VF_POINT` status copy-out.
///
/// Byte 4 is left zero for the transport to set the status preset (`0x1b`);
/// stock allocates [`SCRATCH_BYTES`] bytes of command scratch for this group.
pub fn build_clk_vf_point_get_status_rpc() -> [u8; REQUEST_BYTES] {
    group_request(UNIT_CLK, CLASS_VF_POINT, true)
}

/// The class-5 status entry layout a caller asserts for a window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VfLayout {
    /// No P100 class-5 layout is proven; parsing refuses as `LayoutUnproven`.
    Unproven,
    /// Caller assertion that the window uses the observed class-5 shape:
    /// 128 type-3 slots followed by type-2 fixed slots, frequency at `+0x0c`
    /// and voltage at `+0x10`. This shape is not proven on P100 and is never
    /// selected implicitly.
    ObservedClass5,
}

impl VfLayout {
    /// The live layout: refused until a P100 capture proves the entry shape.
    pub fn live() -> Result<Self, Refusal> {
        Err(Refusal::LayoutUnproven)
    }
}

/// One rail's slice of decoded status entries: a slot range and the entry
/// field carrying that rail's voltage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RailSlice {
    /// First status slot in the slice.
    pub first_slot: usize,
    /// Number of consecutive slots in the slice.
    pub slots: usize,
    /// Byte offset of this rail's `u32` voltage field in each entry.
    pub volt_offset: usize,
}

/// Explicit LOGIC/SRAM mapping of status slots and voltage fields.
///
/// There is no default map: the P100 split-rail class-5 layout is unproven.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VfRailMap {
    rails: [RailSlice; RAILS],
}

impl VfRailMap {
    /// Map LOGIC and SRAM to their own slot slices and voltage fields. Empty,
    /// out-of-range, misaligned or overlapping mappings are refused.
    pub fn new(logic: RailSlice, sram: RailSlice) -> Result<Self, Refusal> {
        validate_slice(logic)?;
        validate_slice(sram)?;
        if logic == sram {
            return Err(Refusal::RailLayoutUnproven);
        }
        let same_field = logic.volt_offset == sram.volt_offset;
        let overlaps = logic.first_slot < sram.first_slot + sram.slots
            && sram.first_slot < logic.first_slot + logic.slots;
        if same_field && overlaps {
            return Err(Refusal::RailLayoutUnproven);
        }
        Ok(Self {
            rails: [logic, sram],
        })
    }

    /// The slice for `rail` (0 LOGIC, 1 SRAM).
    pub fn slice(&self, rail: u8) -> Result<RailSlice, Refusal> {
        self.rails
            .get(usize::from(rail))
            .copied()
            .ok_or(Refusal::Rail(rail))
    }

    /// Refused: the P100 split-rail status mapping is unproven. A clock
    /// program's two VF entries and their `gain_equation` fields are not a
    /// proven rail-to-slot/field mapping.
    pub fn from_gpc_program(_program: &ClockProgram) -> Result<Self, Refusal> {
        Err(Refusal::RailLayoutUnproven)
    }

    /// The live rail map: refused until a P100 capture proves the mapping.
    pub fn live() -> Result<Self, Refusal> {
        Err(Refusal::RailLayoutUnproven)
    }
}

fn validate_slice(slice: RailSlice) -> Result<(), Refusal> {
    let end = slice
        .first_slot
        .checked_add(slice.slots)
        .ok_or(Refusal::RailLayoutUnproven)?;
    if slice.slots == 0
        || end > MAX_SLOTS
        || slice.volt_offset < 4
        || !slice.volt_offset.is_multiple_of(4)
        || slice.volt_offset == FREQ_OFFSET
        || slice.volt_offset > ENTRY_STRIDE - 4
    {
        return Err(Refusal::RailLayoutUnproven);
    }
    Ok(())
}

/// One raw decoded status point. No rail label is assigned here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VfPoint {
    pub slot: usize,
    pub freq_mhz: u32,
    pub volt_uv: u32,
}

/// A requested clock for one P100 HAL-1 clock domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DomainTarget {
    /// Domain index in the ten-domain HAL-1 table.
    pub domain: u8,
    /// Requested clock in MHz, in the status curve's units.
    pub target_mhz: u32,
}

/// Measured boot point for the optional VF-status self-check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootCheck {
    /// Requested GPC clock in MHz, in the status curve's units.
    pub target_mhz: u32,
    /// Measured LOGIC and SRAM rail voltages in microvolts, in [`RAILS`] order.
    pub rails_uv: [u32; RAILS],
}

/// Explicit inputs for the optional [`gp100_rail_target::validate`] check.
/// The caller supplies every table, rail cap, temperature and fuse policy; no
/// defaults are selected here.
pub struct TargetValidation<'a, 'v> {
    pub plan: &'a ClockPlan,
    pub vfe: &'a Vfe<'v>,
    pub voltage: &'a VoltageTables,
    pub rails: &'a Rails,
    pub temperature: Temperature,
    pub fuses: FusePolicy,
}

/// Why a status window, map or query was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The window length is neither the exact trimmed window nor the exact
    /// single-table extent.
    ExtentUnproven,
    /// The window is the dual-table STATUS extent (`DUAL_STATUS_BYTES`),
    /// which is feature-gated and uncaptured on P100.
    DualTableUnproven,
    /// The caller did not supply a proven class-5 layout token.
    LayoutUnproven,
    /// The rail-to-slot/field mapping is missing, invalid or does not fit the
    /// parsed window.
    RailLayoutUnproven,
    /// Header type, class or slot count is not the observed class-5 shape.
    Header,
    /// Header mask bits do not match the slot count.
    Mask,
    /// An entry type is not the observed GPC/fixed type for its slot.
    Type,
    /// An entry frequency or voltage is zero.
    ZeroPoint,
    /// A rail curve decreases as frequency rises.
    NotMonotonic,
    /// The requested clock has no point at or above it on the rail curve.
    NotFound,
    /// Rail index is not LOGIC (0) or SRAM (1).
    Rail(u8),
    /// A domain is fixed, has no FLL, is duplicated or is outside the P100
    /// domain/FLL shape.
    UnsupportedDomain,
    /// The optional [`gp100_rail_target::validate`] check refused the target.
    Target(gp100_rail_target::Refusal),
    /// The optional boot self-check found a rail floor above the measured
    /// boot rail voltage.
    Boot {
        rail: u8,
        floor_uv: u32,
        boot_uv: u32,
    },
}

impl Refusal {
    /// Explicit human-readable reason for a refusal.
    pub fn reason(self) -> &'static str {
        match self {
            Self::ExtentUnproven => {
                "status window length is not the single-table extent or exact trimmed window"
            }
            Self::DualTableUnproven => {
                "dual-table STATUS extent is feature-gated and uncaptured on P100"
            }
            Self::LayoutUnproven => "P100 class-5 status entry layout is unproven",
            Self::RailLayoutUnproven => "P100 split-rail status mapping is unproven or invalid",
            Self::Header => "class-5 status header type, class or count is invalid",
            Self::Mask => "class-5 status mask bits do not match the slot count",
            Self::Type => "class-5 status entry type does not match its slot",
            Self::ZeroPoint => "class-5 status entry has a zero frequency or voltage",
            Self::NotMonotonic => "class-5 status rail curve decreases as frequency rises",
            Self::NotFound => "no class-5 status point reaches the requested clock",
            Self::Rail(_) => "rail index is not LOGIC (0) or SRAM (1)",
            Self::UnsupportedDomain => {
                "clock domain is fixed, lacks an FLL, is duplicated or is outside P100"
            }
            Self::Target(_) => "rail-target validation refused the queried voltages",
            Self::Boot { .. } => "queried rail voltage exceeds the measured boot rail",
        }
    }
}

/// Borrowed, validated view of a class-5 status window.
pub struct P100VfStatus<'a> {
    entries: &'a [[u8; ENTRY_STRIDE]],
    layout: VfLayout,
}

impl<'a> P100VfStatus<'a> {
    /// Parse a completed class-5 status window.
    ///
    /// `layout` must be an explicit caller assertion; [`VfLayout::Unproven`]
    /// refuses. The length must be exactly [`OBSERVED_COPY_OUT_BYTES`] or
    /// exactly the window for its header count (`HEADER_BYTES + count *
    /// ENTRY_STRIDE`); [`DUAL_STATUS_BYTES`] refuses as
    /// [`Refusal::DualTableUnproven`] and every other length as
    /// [`Refusal::ExtentUnproven`]. Header type/class/count/mask, entry types
    /// and nonzero frequency/voltage are checked, and the first 128 GPC slots
    /// must be non-decreasing in both frequency and voltage.
    pub fn parse(status: &'a [u8], layout: VfLayout) -> Result<Self, Refusal> {
        if layout == VfLayout::Unproven {
            return Err(Refusal::LayoutUnproven);
        }
        if status.len() == DUAL_STATUS_BYTES {
            return Err(Refusal::DualTableUnproven);
        }
        let header = status.get(..HEADER_BYTES).ok_or(Refusal::ExtentUnproven)?;
        if header[0] != GROUP_TYPE || header[2] != CLASS_VF_POINT {
            return Err(Refusal::Header);
        }
        let count = usize::from(idx::u16(header, HEADER_COUNT_OFFSET));
        if !(MIN_SLOTS..=MAX_SLOTS).contains(&count) {
            return Err(Refusal::Header);
        }
        let needed = HEADER_BYTES + count * ENTRY_STRIDE;
        if status.len() != needed && status.len() != OBSERVED_COPY_OUT_BYTES {
            return Err(Refusal::ExtentUnproven);
        }
        for slot in 0..count {
            if header[MASK_OFFSET + slot / 8] & (1 << (slot % 8)) == 0 {
                return Err(Refusal::Mask);
            }
        }
        for slot in count..MAX_SLOTS {
            if header[MASK_OFFSET + slot / 8] & (1 << (slot % 8)) != 0 {
                return Err(Refusal::Mask);
            }
        }
        let entries = status[HEADER_BYTES..needed].as_chunks::<ENTRY_STRIDE>().0;
        let mut last_freq = 0u32;
        let mut last_volt = 0u32;
        for (slot, entry) in entries.iter().enumerate() {
            let expected_type = if slot < GPC_SLOTS {
                ENTRY_TYPE_GPC
            } else {
                ENTRY_TYPE_FIXED
            };
            if entry[0] != expected_type {
                return Err(Refusal::Type);
            }
            let point = decode_point(slot, entry, VOLT_OFFSET);
            if point.freq_mhz == 0 || point.volt_uv == 0 {
                return Err(Refusal::ZeroPoint);
            }
            if slot < GPC_SLOTS {
                if point.freq_mhz < last_freq || point.volt_uv < last_volt {
                    return Err(Refusal::NotMonotonic);
                }
                last_freq = point.freq_mhz;
                last_volt = point.volt_uv;
            }
        }
        Ok(Self { entries, layout })
    }

    /// The explicit layout token this window was parsed with.
    pub fn layout(&self) -> VfLayout {
        self.layout
    }

    /// Number of status slots in the parsed window.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Always false: a parsed window has at least [`MIN_SLOTS`] entries.
    pub fn is_empty(&self) -> bool {
        false
    }

    /// Every raw point in slot order, decoded without a rail mapping.
    pub fn raw_points(&self) -> impl ExactSizeIterator<Item = VfPoint> + '_ {
        self.entries
            .iter()
            .enumerate()
            .map(|(slot, entry)| decode_point(slot, entry, VOLT_OFFSET))
    }

    /// The observed GPC slots (`0..128`), decoded without a rail mapping.
    pub fn gpc_points(&self) -> impl DoubleEndedIterator<Item = VfPoint> + '_ {
        self.entries[..GPC_SLOTS]
            .iter()
            .enumerate()
            .map(|(slot, entry)| decode_point(slot, entry, VOLT_OFFSET))
    }

    /// Lowest voltage on `rail` whose point reaches `target_mhz`.
    ///
    /// The caller must supply `map`; no rail mapping is inferred. Every point
    /// in the mapped slice must have a nonzero frequency and voltage and be
    /// non-decreasing in both.
    pub fn rail_volt_uv(&self, map: &VfRailMap, rail: u8, target_mhz: u32) -> Result<u32, Refusal> {
        let slice = self.checked_slice(map, rail)?;
        let end = slice.first_slot + slice.slots;
        self.lookup(slice, slice.first_slot, end, target_mhz)
    }

    /// Lowest voltage on `rail` in the observed GPC slots that reaches
    /// `target_mhz`. The caller supplies `map`; fixed slots are excluded.
    pub fn gpc_min_voltage_uv(
        &self,
        map: &VfRailMap,
        rail: u8,
        target_mhz: u32,
    ) -> Result<u32, Refusal> {
        let slice = self.checked_slice(map, rail)?;
        let end = slice.first_slot + slice.slots;
        self.lookup(slice, slice.first_slot, end.min(GPC_SLOTS), target_mhz)
    }

    /// Maximum rail voltage over an explicit set of P100 programmable domains.
    ///
    /// `clocks` supplies the validated P100 domain/FLL masks. Every target
    /// domain must be present in the domain mask, programmable (master or
    /// slave) and carry an FLL; the target set must cover every programmable
    /// FLL domain exactly once. Fixed domains, programmable domains without
    /// an FLL, duplicates, missing domains and out-of-range indices refuse as
    /// [`Refusal::UnsupportedDomain`].
    pub fn max_over_programmable_domains(
        &self,
        map: &VfRailMap,
        rail: u8,
        targets: &[DomainTarget],
        clocks: &ValidatedClk,
    ) -> Result<u32, Refusal> {
        map.slice(rail)?;
        let supported = clocks.programmable_mask & clocks.fll_domain_mask;
        if supported == 0 {
            return Err(Refusal::UnsupportedDomain);
        }
        let mut seen = 0u32;
        let mut max_uv = 0u32;
        for target in targets {
            let bit = 1u32
                .checked_shl(u32::from(target.domain))
                .filter(|_| usize::from(target.domain) < DOMAIN_COUNT)
                .ok_or(Refusal::UnsupportedDomain)?;
            if clocks.domain_mask & bit == 0
                || clocks.programmable_mask & bit == 0
                || clocks.fll_domain_mask & bit == 0
                || seen & bit != 0
            {
                return Err(Refusal::UnsupportedDomain);
            }
            seen |= bit;
            let volt_uv = self.rail_volt_uv(map, rail, target.target_mhz)?;
            max_uv = max_uv.max(volt_uv);
        }
        if seen != supported {
            return Err(Refusal::UnsupportedDomain);
        }
        Ok(max_uv)
    }

    /// Validate the queried per-rail floors for `target_gpc2_khz` with the
    /// existing [`gp100_rail_target::validate`].
    ///
    /// Every validation input is explicit in `inputs`; no fuse policy,
    /// temperature, rail cap or table is chosen here. A refusal from the
    /// existing validator is returned as [`Refusal::Target`].
    pub fn validate_target(
        &self,
        map: &VfRailMap,
        clocks: &ValidatedClk,
        domains: &[DomainTarget],
        target_gpc2_khz: u32,
        inputs: &TargetValidation<'_, '_>,
    ) -> Result<Validated, Refusal> {
        let logic_uv = self.max_over_programmable_domains(map, RAIL_LOGIC, domains, clocks)?;
        let sram_uv = self.max_over_programmable_domains(map, RAIL_SRAM, domains, clocks)?;
        let target = Target {
            gpc2_khz: target_gpc2_khz,
            rails_uv: [logic_uv, sram_uv],
        };
        gp100_rail_target::validate(
            inputs.plan,
            inputs.vfe,
            inputs.voltage,
            inputs.rails,
            inputs.temperature,
            inputs.fuses,
            target,
        )
        .map_err(Refusal::Target)
    }

    /// Optional boot self-check: each rail's floor for `boot.target_mhz` must
    /// not exceed the measured boot rail voltage.
    pub fn check_boot(&self, map: &VfRailMap, boot: BootCheck) -> Result<(), Refusal> {
        for rail in 0..RAILS {
            let floor_uv = self.rail_volt_uv(map, rail as u8, boot.target_mhz)?;
            if floor_uv > boot.rails_uv[rail] {
                return Err(Refusal::Boot {
                    rail: rail as u8,
                    floor_uv,
                    boot_uv: boot.rails_uv[rail],
                });
            }
        }
        Ok(())
    }

    fn checked_slice(&self, map: &VfRailMap, rail: u8) -> Result<RailSlice, Refusal> {
        let slice = map.slice(rail)?;
        let end = slice
            .first_slot
            .checked_add(slice.slots)
            .ok_or(Refusal::RailLayoutUnproven)?;
        if end > self.entries.len() {
            return Err(Refusal::RailLayoutUnproven);
        }
        Ok(slice)
    }

    fn lookup(
        &self,
        slice: RailSlice,
        first: usize,
        last: usize,
        target_mhz: u32,
    ) -> Result<u32, Refusal> {
        let start = first.max(slice.first_slot);
        let end = last.min(slice.first_slot + slice.slots);
        if start >= end {
            return Err(Refusal::NotFound);
        }
        let mut last_freq = 0u32;
        let mut last_volt = 0u32;
        let mut found = None;
        for (slot, entry) in self.entries.iter().enumerate().take(end).skip(start) {
            let point = decode_point(slot, entry, slice.volt_offset);
            if point.freq_mhz == 0 || point.volt_uv == 0 {
                return Err(Refusal::ZeroPoint);
            }
            if point.freq_mhz < last_freq || point.volt_uv < last_volt {
                return Err(Refusal::NotMonotonic);
            }
            last_freq = point.freq_mhz;
            last_volt = point.volt_uv;
            if found.is_none() && point.freq_mhz >= target_mhz {
                found = Some(point.volt_uv);
            }
        }
        found.ok_or(Refusal::NotFound)
    }
}

/// Entry point a live caller would use for a class-5 status copy-out window.
/// No transport is called and no default layout or rail map is chosen: the
/// observed single-table extent refuses as [`Refusal::LayoutUnproven`], the
/// dual-table extent refuses as [`Refusal::DualTableUnproven`], and any other
/// window length as [`Refusal::ExtentUnproven`].
pub fn live_query(status: &[u8]) -> Result<P100VfStatus<'_>, Refusal> {
    match status.len() {
        OBSERVED_COPY_OUT_BYTES => Err(Refusal::LayoutUnproven),
        DUAL_STATUS_BYTES => Err(Refusal::DualTableUnproven),
        _ => Err(Refusal::ExtentUnproven),
    }
}

fn decode_point(slot: usize, entry: &[u8; ENTRY_STRIDE], volt_offset: usize) -> VfPoint {
    VfPoint {
        slot,
        freq_mhz: idx::u32(entry, FREQ_OFFSET),
        volt_uv: idx::u32(entry, volt_offset),
    }
}

#[cfg(test)]
#[path = "gp100_pmu_vf_status_tests.rs"]
mod tests;
