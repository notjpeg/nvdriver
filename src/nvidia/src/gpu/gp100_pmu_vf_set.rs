//! Pure Tesla P100 (GP100) class-5 `CLK_VF_POINT` SET geometry, capture-oracle
//! parser, prerequisite state machine and refusal-only encoder.
//!
//! Scope: pure header/geometry validation and ordering only. Nothing here
//! touches a GPU register, BAR0, a PMU transport or command memory, and there
//! is no live caller. The live emit and query entry points always refuse
//! (`UnprovenEncoder`); the P100 class-5 SET entry field layout is not proven,
//! so entry decoding refuses (`EntryLayoutUnproven`) unless the caller passes
//! explicit captured field evidence. This module never falls back to the GV100
//! 132-slot mapping or to a clock program's `gain_equation`.
//!
//! Evidence:
//! - `[A]` SET super-surface offset `0x08a370`, header `0x110`, entry stride
//!   `0x20`, single-table length `0x10110` (`0x110 + 2048 * 0x20`) and scratch
//!   `0x110` come from the P100 `CLK_VF_POINT` descriptor (`_nv020035rm`
//!   single-table; `_nv021211rm` accesses base + `0x110` + index * `0x20` up to
//!   index `0x7ff`). `[O]` the recorded #2277 board-object replay used the
//!   `0x10110` extent.
//! - `[A]` The dual-table constructor `_nv020041rm` uses `0x20220` bytes with a
//!   second SET window at `+0x10110`. Its feature gates are clear on Pascal,
//!   but no P100 capture confirms it: [`DUAL_SET_BYTES`] is feature-gated and
//!   refused as `DualTableUnproven` until captured.
//! - `[I]` Header type `5`, class `5`, the `u16` count at `+0x04` and the
//!   2048-bit mask at `+0x08` follow the class-5 header writer and the GV100
//!   template. The count/mask are validated against the P100 capture before
//!   any encoder is enabled.
//! - `[U]` The P100 class-5 SET entry field semantics, point count/type
//!   assignment, VF-point generation, LUT constants, fixed-point program data
//!   and split-rail mapping are unproven. Parsing stops at header/geometry;
//!   entry decode requires explicit caller-supplied captured field evidence.
//! - `[O]`/`[A]` stock order is #1..#42: PERF/PMGR/VOLT/THERM/CLK SETs through
//!   class-5 #34; `CLK_LOAD` #35/#36; class-6 #37; PERF LOAD/VFE active #38;
//!   VFE variable copy-out #39; rail-limit evaluation #40/#41; class-5 STATUS
//!   copy-out #42. PMGR #5..#9 is optional in the recorded replay.
//!   [`P100Class5Prerequisites`] models that order without I/O.
//!
//! All reads are bounds-checked; malformed windows yield a [`Refusal`], never a
//! panic.

use super::gp100_pmu_volt_therm_clk::{group_request, REQUEST_BYTES, UNIT_CLK};
use crate::le::idx;

/// `RM_PMU_UNIT_CLK` class of the VF-point board-object group.
pub const CLASS_VF_POINT: u8 = 0x05;
/// Super-surface offset of the P100 class-5 SET window.
pub const SET_OFFSET: usize = 0x08_a370;
/// SET window header size in bytes.
pub const HEADER_BYTES: usize = 0x110;
/// SET entry stride in bytes.
pub const ENTRY_STRIDE: usize = 0x20;
/// Single-table SET extent in bytes (`HEADER_BYTES + MAX_SLOTS * ENTRY_STRIDE`).
pub const SET_BYTES: usize = 0x1_0110;
/// Slot capacity of the SET table.
pub const MAX_SLOTS: usize = 2048;
/// Scratch bytes stock allocates for the class-5 group.
pub const SCRATCH_BYTES: usize = 0x110;
/// Dual-table SET extent (`_nv020041rm` feature-gated variant). Refused for
/// P100 as `DualTableUnproven` until a capture proves the second window.
pub const DUAL_SET_BYTES: usize = 0x2_0220;

const GROUP_TYPE: u8 = 0x05;
const HEADER_COUNT_OFFSET: usize = 0x04;
const MASK_OFFSET: usize = 0x08;
const MASK_BYTES: usize = MAX_SLOTS / 8;
const MIN_SLOTS: usize = 1;
const FIELD_BYTES: usize = 4;

const _: () = assert!(SET_BYTES == HEADER_BYTES + MAX_SLOTS * ENTRY_STRIDE);
const _: () = assert!(DUAL_SET_BYTES == 2 * SET_BYTES);
const _: () = assert!(MASK_OFFSET + MASK_BYTES <= HEADER_BYTES);
const _: () = assert!(MIN_SLOTS <= MAX_SLOTS);

/// Build the 0x14-byte `BOARDOBJ_GRP_CMD` request envelope for the class-5
/// `CLK_VF_POINT` SET upload.
///
/// Byte 4 is left zero for the transport to set the status preset (`0x1b`);
/// stock allocates [`SCRATCH_BYTES`] bytes of command scratch for this group.
pub fn build_clk_vf_point_set_rpc() -> [u8; REQUEST_BYTES] {
    group_request(UNIT_CLK, CLASS_VF_POINT, false)
}

/// The class-5 SET table layout a caller asserts for a window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VfSetLayout {
    /// No P100 class-5 SET layout is proven; parsing refuses as
    /// `LayoutUnproven`.
    Unproven,
    /// Caller assertion that the window is the observed single-table extent
    /// (`0x10110` or its exact trimmed form). This shape is not proven on P100
    /// and is never selected implicitly.
    ObservedSingleTable,
}

impl VfSetLayout {
    /// The live layout: refused as `LayoutUnproven` until a P100 capture
    /// proves the table extent.
    pub fn live() -> Result<Self, Refusal> {
        Err(Refusal::LayoutUnproven)
    }
}

/// Entry field layout a caller asserts from a stock capture.
///
/// There is no default and none is derived from the status decoder or GV100:
/// the P100 class-5 SET entry fields are unproven. A caller that has captured
/// the entry bytes supplies the observed byte offsets, type bytes and GPC slot
/// count; decoding then validates only those supplied fields and never assigns
/// rail or equation semantics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VfSetEntryLayout {
    /// No captured P100 entry layout; decoding refuses as
    /// `EntryLayoutUnproven`.
    Unproven,
    /// Explicit captured layout: a type byte at `type_offset`, the frequency
    /// and voltage `u32` fields at `freq_offset`/`volt_offset`, the first
    /// `gpc_slots` entries carrying `gpc_type` and the rest `fixed_type`.
    Captured {
        type_offset: u8,
        freq_offset: u8,
        volt_offset: u8,
        gpc_slots: u16,
        gpc_type: u8,
        fixed_type: u8,
    },
}

impl VfSetEntryLayout {
    /// The live entry layout: refused until a capture proves the fields.
    pub fn live() -> Result<Self, Refusal> {
        Err(Refusal::EntryLayoutUnproven)
    }
}

/// One raw decoded SET point. No rail label, unit or equation meaning is
/// assigned here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VfSetPoint {
    pub slot: usize,
    pub freq: u32,
    pub volt: u32,
}

/// Why a SET window, entry layout or prerequisite step was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The window length is neither the single-table extent nor its exact
    /// trimmed form.
    ExtentUnproven,
    /// The window is the dual-table extent (`DUAL_SET_BYTES`), which is
    /// feature-gated and uncaptured on P100.
    DualTableUnproven,
    /// The caller did not supply a proven class-5 SET table layout token, or
    /// the live layout is unproven.
    LayoutUnproven,
    /// The caller did not supply explicit captured entry field evidence.
    EntryLayoutUnproven,
    /// Header type, class or slot count is not the observed class-5 shape.
    Header,
    /// Header mask bits do not match the slot count.
    Mask,
    /// An entry type byte does not match the explicitly supplied layout.
    Type,
    /// An entry frequency or voltage field is zero.
    ZeroPoint,
    /// An entry curve decreases as the first field rises.
    NotMonotonic,
    /// A class-5 prerequisite step has not completed.
    PrerequisiteMissing(Class5Step),
    /// The live path has no proven P100 class-5 SET encoder.
    UnprovenEncoder,
}

impl Refusal {
    /// Explicit human-readable reason for a refusal.
    pub fn reason(self) -> &'static str {
        match self {
            Self::ExtentUnproven => {
                "SET window length is not the single-table extent or exact trimmed window"
            }
            Self::DualTableUnproven => {
                "dual-table SET extent is feature-gated and uncaptured on P100"
            }
            Self::LayoutUnproven => "P100 class-5 SET table layout is unproven",
            Self::EntryLayoutUnproven => "P100 class-5 SET entry field layout is unproven",
            Self::Header => "class-5 SET header type, class or count is invalid",
            Self::Mask => "class-5 SET mask bits do not match the slot count",
            Self::Type => "class-5 SET entry type does not match the captured layout",
            Self::ZeroPoint => "class-5 SET entry has a zero frequency or voltage",
            Self::NotMonotonic => "class-5 SET curve decreases as frequency rises",
            Self::PrerequisiteMissing(_) => "class-5 prerequisite step has not completed",
            Self::UnprovenEncoder => {
                "P100 class-5 SET byte layout is not proven by a zero-diff capture oracle"
            }
        }
    }
}

/// Step in the stock P100 class-5 request order (#1..#42).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class5Step {
    /// PERF board-object SETs (stock #1..#4).
    PerfTables,
    /// PMGR board-object SETs (stock #5..#9), optional in the recorded replay.
    PmgrTables,
    /// VOLT board-object SETs before the thermal group (stock #17..#19).
    VoltTables,
    /// THERM board-object SETs (stock #23..#29).
    ThermTables,
    /// CLK classes 1..4 SETs (stock #30..#33).
    ClkTables,
    /// Class-5 `CLK_VF_POINT` SET upload (stock #34).
    VfSet,
    /// `CLK_LOAD` requests (stock #35/#36).
    ClkLoad,
    /// Class-6 `CLK_FREQ_CONTROL` SET (stock #37).
    Class6,
    /// PERF LOAD / VFE active request (stock #38).
    PerfLoad,
    /// VFE variable copy-out (stock #39).
    VfeCopyOut,
    /// Rail-limit evaluation (stock #40/#41).
    RailLimits,
    /// Class-5 `CLK_VF_POINT` STATUS copy-out (stock #42).
    VfStatus,
}

impl Class5Step {
    /// Every step in stock order.
    pub const ALL: [Self; 12] = [
        Self::PerfTables,
        Self::PmgrTables,
        Self::VoltTables,
        Self::ThermTables,
        Self::ClkTables,
        Self::VfSet,
        Self::ClkLoad,
        Self::Class6,
        Self::PerfLoad,
        Self::VfeCopyOut,
        Self::RailLimits,
        Self::VfStatus,
    ];

    /// Whether this step may be skipped: only PMGR board-object SETs
    /// (#5..#9) are optional in the recorded replay, matching
    /// `gp100_pmu_upload`'s optional PMGR requirement.
    pub const fn is_optional(self) -> bool {
        matches!(self, Self::PmgrTables)
    }

    /// Position of this step in [`Class5Step::ALL`].
    pub const fn index(self) -> usize {
        match self {
            Self::PerfTables => 0,
            Self::PmgrTables => 1,
            Self::VoltTables => 2,
            Self::ThermTables => 3,
            Self::ClkTables => 4,
            Self::VfSet => 5,
            Self::ClkLoad => 6,
            Self::Class6 => 7,
            Self::PerfLoad => 8,
            Self::VfeCopyOut => 9,
            Self::RailLimits => 10,
            Self::VfStatus => 11,
        }
    }

    /// The explicit `NotReady` value for this step.
    pub const fn not_ready(self) -> NotReady {
        match self {
            Self::PerfTables => NotReady::PerfTables,
            Self::PmgrTables => NotReady::PmgrTables,
            Self::VoltTables => NotReady::VoltTables,
            Self::ThermTables => NotReady::ThermTables,
            Self::ClkTables => NotReady::ClkTables,
            Self::VfSet => NotReady::VfSet,
            Self::ClkLoad => NotReady::ClkLoad,
            Self::Class6 => NotReady::Class6,
            Self::PerfLoad => NotReady::PerfLoad,
            Self::VfeCopyOut => NotReady::VfeCopyOut,
            Self::RailLimits => NotReady::RailLimits,
            Self::VfStatus => NotReady::VfStatus,
        }
    }
}

/// Why a class-5 step is not ready. Every variant names the first missing
/// required step in stock order; no I/O is performed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NotReady {
    PerfTables,
    PmgrTables,
    VoltTables,
    ThermTables,
    ClkTables,
    ClkLoad,
    Class6,
    PerfLoad,
    VfeCopyOut,
    RailLimits,
    VfSet,
    VfStatus,
}

impl NotReady {
    /// The stock-order step this value names.
    pub const fn step(self) -> Class5Step {
        match self {
            Self::PerfTables => Class5Step::PerfTables,
            Self::PmgrTables => Class5Step::PmgrTables,
            Self::VoltTables => Class5Step::VoltTables,
            Self::ThermTables => Class5Step::ThermTables,
            Self::ClkTables => Class5Step::ClkTables,
            Self::VfSet => Class5Step::VfSet,
            Self::ClkLoad => Class5Step::ClkLoad,
            Self::Class6 => Class5Step::Class6,
            Self::PerfLoad => Class5Step::PerfLoad,
            Self::VfeCopyOut => Class5Step::VfeCopyOut,
            Self::RailLimits => Class5Step::RailLimits,
            Self::VfStatus => Class5Step::VfStatus,
        }
    }
}

impl From<NotReady> for Refusal {
    fn from(not_ready: NotReady) -> Self {
        Self::PrerequisiteMissing(not_ready.step())
    }
}

/// Pure state machine for the stock class-5 request order.
///
/// Class-5 SET (#34) is never ready before the PERF, VOLT, THERM and CLK
/// classes 1..4 SETs (#1..#4, #17..#19, #23..#29, #30..#33); PMGR #5..#9 is
/// optional in the recorded replay and may be skipped, matching
/// `gp100_pmu_upload`. Class-5 STATUS (#42) is never ready before SET upload,
/// `CLK_LOAD`, class-6, PERF LOAD/VFE active, VFE copy-out and rail-limit
/// evaluation (#34..#41). Steps are recorded in stock order without skipping
/// any required step; no bytes are sent and no transport is consulted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct P100Class5Prerequisites {
    done: u16,
}

impl P100Class5Prerequisites {
    /// No step has completed yet.
    pub const fn new() -> Self {
        Self { done: 0 }
    }

    /// Whether `step` has been recorded complete.
    pub const fn is_done(&self, step: Class5Step) -> bool {
        self.done & (1 << step.index()) != 0
    }

    /// Record `step` complete. A missing earlier required step returns its
    /// [`NotReady`] value and records nothing; recording a completed step again
    /// is a no-op.
    pub fn mark(&mut self, step: Class5Step) -> Result<(), NotReady> {
        for earlier in &Class5Step::ALL[..step.index()] {
            if !earlier.is_optional() && !self.is_done(*earlier) {
                return Err(earlier.not_ready());
            }
        }
        self.done |= 1 << step.index();
        Ok(())
    }

    /// Class-5 SET readiness: requires #1..#4, #17..#19, #23..#29 and
    /// #30..#33 (PERF, VOLT, THERM and CLK classes 1..4 SETs), never the SET
    /// upload itself or optional PMGR #5..#9.
    pub fn ready_for_set(&self) -> Result<(), NotReady> {
        for step in &Class5Step::ALL[..Class5Step::VfSet.index()] {
            if !step.is_optional() && !self.is_done(*step) {
                return Err(step.not_ready());
            }
        }
        Ok(())
    }

    /// Class-5 STATUS readiness: requires SET upload through rail-limit
    /// evaluation (#34..#41), never the STATUS copy-out request itself or
    /// optional PMGR #5..#9.
    pub fn ready_for_status(&self) -> Result<(), NotReady> {
        for step in &Class5Step::ALL[..Class5Step::VfStatus.index()] {
            if !step.is_optional() && !self.is_done(*step) {
                return Err(step.not_ready());
            }
        }
        Ok(())
    }

    /// Whether the class-5 STATUS step (#42) itself completed.
    pub fn status_completed(&self) -> Result<(), NotReady> {
        if self.is_done(Class5Step::VfStatus) {
            Ok(())
        } else {
            Err(NotReady::VfStatus)
        }
    }

    /// Class-5 SET readiness as a [`Refusal::PrerequisiteMissing`].
    pub fn require_set(&self) -> Result<(), Refusal> {
        self.ready_for_set().map_err(Refusal::from)
    }

    /// Class-5 STATUS readiness as a [`Refusal::PrerequisiteMissing`].
    pub fn require_status(&self) -> Result<(), Refusal> {
        self.ready_for_status().map_err(Refusal::from)
    }
}

/// Borrowed, validated class-5 SET header/geometry view.
pub struct P100VfSet<'a> {
    entries: &'a [[u8; ENTRY_STRIDE]],
    layout: VfSetLayout,
}

impl<'a> P100VfSet<'a> {
    /// Parse a class-5 SET window header and geometry.
    ///
    /// `layout` must be the explicit [`VfSetLayout::ObservedSingleTable`]
    /// token; [`VfSetLayout::Unproven`] refuses as [`Refusal::LayoutUnproven`].
    /// The length must be exactly [`SET_BYTES`] or exactly
    /// `HEADER_BYTES + count * ENTRY_STRIDE`; [`DUAL_SET_BYTES`] refuses as
    /// [`Refusal::DualTableUnproven`] and every other length as
    /// [`Refusal::ExtentUnproven`]. Header type, class, `u16` count
    /// (`1..=MAX_SLOTS`) and the mask bits are validated. Entry fields are not
    /// interpreted: only header/geometry is parsed, and entry decode requires
    /// an explicit captured [`VfSetEntryLayout`].
    pub fn parse(window: &'a [u8], layout: VfSetLayout) -> Result<Self, Refusal> {
        if layout != VfSetLayout::ObservedSingleTable {
            return Err(Refusal::LayoutUnproven);
        }
        if window.len() == DUAL_SET_BYTES {
            return Err(Refusal::DualTableUnproven);
        }
        let header = window.get(..HEADER_BYTES).ok_or(Refusal::ExtentUnproven)?;
        if header[0] != GROUP_TYPE || header[2] != CLASS_VF_POINT {
            return Err(Refusal::Header);
        }
        let count = usize::from(idx::u16(header, HEADER_COUNT_OFFSET));
        if !(MIN_SLOTS..=MAX_SLOTS).contains(&count) {
            return Err(Refusal::Header);
        }
        let needed = HEADER_BYTES + count * ENTRY_STRIDE;
        if window.len() != SET_BYTES && window.len() != needed {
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
        let entries = window[HEADER_BYTES..needed].as_chunks::<ENTRY_STRIDE>().0;
        Ok(Self { entries, layout })
    }

    /// The explicit table layout token this window was parsed with.
    pub fn layout(&self) -> VfSetLayout {
        self.layout
    }

    /// Number of SET slots in the parsed window.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Always false: a parsed window has at least one slot.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Decode entries only under explicit captured field evidence.
    ///
    /// [`VfSetEntryLayout::Unproven`] refuses as
    /// [`Refusal::EntryLayoutUnproven`]. A captured layout is validated for
    /// in-bounds, non-overlapping offsets and `gpc_slots <= len`; entries are
    /// then checked for the supplied type bytes, nonzero frequency/voltage and
    /// a non-decreasing GPC curve. No rail mapping or equation meaning is
    /// assigned.
    pub fn decode_entries(&self, layout: VfSetEntryLayout) -> Result<VfSetEntries<'_>, Refusal> {
        let fields = validate_entry_layout(layout, self.entries.len())?;
        let mut last_freq = 0u32;
        let mut last_volt = 0u32;
        for (slot, entry) in self.entries.iter().enumerate() {
            let expected_type = if slot < fields.gpc_slots {
                fields.gpc_type
            } else {
                fields.fixed_type
            };
            if entry[fields.type_offset] != expected_type {
                return Err(Refusal::Type);
            }
            let point = decode_point(slot, entry, fields);
            if point.freq == 0 || point.volt == 0 {
                return Err(Refusal::ZeroPoint);
            }
            if slot < fields.gpc_slots {
                if point.freq < last_freq || point.volt < last_volt {
                    return Err(Refusal::NotMonotonic);
                }
                last_freq = point.freq;
                last_volt = point.volt;
            }
        }
        Ok(VfSetEntries {
            entries: self.entries,
            fields,
        })
    }
}

#[derive(Clone, Copy)]
struct EntryFields {
    type_offset: usize,
    freq_offset: usize,
    volt_offset: usize,
    gpc_slots: usize,
    gpc_type: u8,
    fixed_type: u8,
}

fn validate_entry_layout(layout: VfSetEntryLayout, count: usize) -> Result<EntryFields, Refusal> {
    let VfSetEntryLayout::Captured {
        type_offset,
        freq_offset,
        volt_offset,
        gpc_slots,
        gpc_type,
        fixed_type,
    } = layout
    else {
        return Err(Refusal::EntryLayoutUnproven);
    };
    let type_offset = usize::from(type_offset);
    let freq_offset = usize::from(freq_offset);
    let volt_offset = usize::from(volt_offset);
    let freq_end = freq_offset + FIELD_BYTES;
    let volt_end = volt_offset + FIELD_BYTES;
    if type_offset >= ENTRY_STRIDE
        || freq_end > ENTRY_STRIDE
        || volt_end > ENTRY_STRIDE
        || ranges_overlap(type_offset, type_offset + 1, freq_offset, freq_end)
        || ranges_overlap(type_offset, type_offset + 1, volt_offset, volt_end)
        || ranges_overlap(freq_offset, freq_end, volt_offset, volt_end)
    {
        return Err(Refusal::EntryLayoutUnproven);
    }
    let gpc_slots = usize::from(gpc_slots);
    if gpc_slots > count || gpc_slots > MAX_SLOTS {
        return Err(Refusal::EntryLayoutUnproven);
    }
    Ok(EntryFields {
        type_offset,
        freq_offset,
        volt_offset,
        gpc_slots,
        gpc_type,
        fixed_type,
    })
}

fn ranges_overlap(a_start: usize, a_end: usize, b_start: usize, b_end: usize) -> bool {
    a_start < b_end && b_start < a_end
}

fn decode_point(slot: usize, entry: &[u8; ENTRY_STRIDE], fields: EntryFields) -> VfSetPoint {
    VfSetPoint {
        slot,
        freq: idx::u32(entry, fields.freq_offset),
        volt: idx::u32(entry, fields.volt_offset),
    }
}

/// Borrowed, validated view of the decoded SET entries under an explicit
/// captured layout.
pub struct VfSetEntries<'a> {
    entries: &'a [[u8; ENTRY_STRIDE]],
    fields: EntryFields,
}

impl VfSetEntries<'_> {
    /// Number of decoded entries.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Always false: a decoded window has at least one entry.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Every raw point in slot order, decoded without a rail mapping.
    pub fn points(&self) -> impl ExactSizeIterator<Item = VfSetPoint> + '_ {
        self.entries
            .iter()
            .enumerate()
            .map(|(slot, entry)| decode_point(slot, entry, self.fields))
    }

    /// The first `gpc_slots` entries, decoded without a rail mapping.
    pub fn gpc_points(&self) -> impl DoubleEndedIterator<Item = VfSetPoint> + '_ {
        self.entries[..self.fields.gpc_slots]
            .iter()
            .enumerate()
            .map(|(slot, entry)| decode_point(slot, entry, self.fields))
    }
}

/// Live query entry point for a class-5 SET window. No transport is called and
/// no layout is selected implicitly: the live path always refuses
/// [`Refusal::UnprovenEncoder`] until a P100 capture oracle exists on both
/// VBIOS images.
pub fn live_query(_window: &[u8]) -> Result<P100VfSet<'_>, Refusal> {
    Err(Refusal::UnprovenEncoder)
}

/// Live SET encoder. Nothing is written to `_sink`; the P100 class-5 SET byte
/// layout has no zero-diff capture oracle on both VBIOS images yet, so every
/// call refuses [`Refusal::UnprovenEncoder`].
pub fn emit<S: FnMut(u32, u8)>(_sink: &mut S) -> Result<(), Refusal> {
    Err(Refusal::UnprovenEncoder)
}

#[cfg(test)]
#[path = "gp100_pmu_vf_set_tests.rs"]
mod tests;
