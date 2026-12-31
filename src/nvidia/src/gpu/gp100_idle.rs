//! GP100 (Tesla P100): idle clocks under the application clock plan (`gp100_idle_s`).
//!
//! NVIDIA's driver idles a P100 at 405 MHz, the first point of its P0 plan (rung 0, 810000 kHz
//! of the doubled GPC clock). With `gp100_idle_s` seconds without work, the plan's hold tick
//! lowers the target to the lowest plan rung through the same checked move, and raises it again
//! as soon as work is seen. No per-card ladder or voltage is stored here: the rungs come from
//! the card's own VBIOS clock plan (`gp100_clock_plan::ClockPlan`), and a wake stops at the
//! measured boot rung unless `gp100_plan_rails=1` proves the derived rails for a higher rung.
//!
//! The work signals are read only:
//! - `NV_PTOP_DEVICE_INFO` (0x22700, 64 words): the engines' FIFO engine ids, as Linux's
//!   nouveau reads them (`nvkm/subdev/top/gk104.c`, `gk104_top_parse`: an ENUM word, bits 1:0
//!   = 2, with bit 5 set carries the engine id in bits 29:26). [`engine_mask`].
//! - `NV_PFIFO_ENGINE_STATUS(i)` (0x2640 + 8 i): bit 31 `ENGINE` (0 idle, 1 busy) and bit 15
//!   `CTXSW` (a context switch in progress), from NVIDIA's open-gpu-doc
//!   `manuals/volta/gv100/dev_fifo.ref.txt` and nouveau's `gk104_engn_status`
//!   (`nvkm/engine/fifo/gk104.c`; nouveau's GP100 FIFO uses these gk104 engine functions).
//! - `NV_PGRAPH_STATUS` (`0x400700`) then `NV_PGRAPH_ACTIVITY` (`0x40060c`) bit 0 (GR work
//!   pending), read as nouveau's `gf100_gr_wait_idle` (`nvkm/engine/gr/gf100.c`) does to make
//!   `0x2640` up to date; bit 0 set in either GR word is work.
//!
//! An engine counts as working while its busy bit or its context switch bit is set; a read
//! that fails, a PRI fault word or an all-ones word counts as work too (unknown is never
//! idle). A loaded server that waits has channels and a resident context but no engine busy:
//! idle. A long kernel with no new submissions keeps GR busy: never idle.
//!
//! Two host-side signals also count as activity: a change in the RM activity epoch
//! (`ActivityWatch`: channel/TSG scheduling, allocations and explicit wake signals) and a
//! fresh board-power reading that rises by at least [`POWER_ACTIVITY_MW`] over the previous
//! fresh reading (`PowerWatch`). A drop is recorded but is not activity: the idle drop itself
//! lowers board power. A missing board-power reading is not activity and leaves the last
//! reading in place.

use super::bar0_poll::is_pri_fault_word;

/// `NV_PTOP_DEVICE_INFO`, 64 words.
pub const DEVICE_INFO: u32 = 0x2_2700;
pub const DEVICE_INFO_WORDS: u32 = 64;
/// `NV_PFIFO_ENGINE_STATUS(i)`.
pub const ENGINE_STATUS: u32 = 0x2640;
pub const ENGINE_STATUS_STRIDE: u32 = 8;
/// `NV_PFIFO_ENGINE_STATUS_ENGINE_BUSY` (bit 31).
pub const ENGINE_BUSY: u32 = 1 << 31;
/// `NV_PFIFO_ENGINE_STATUS_CTXSW_IN_PROGRESS` (bit 15).
pub const ENGINE_CTXSW: u32 = 1 << 15;
/// `NV_PGRAPH_STATUS` (`0x400700`): read first, as nouveau does, so that `ENGINE_STATUS` is
/// up to date; bit 0 is GR busy.
pub const GR_STATUS: u32 = 0x40_0700;
/// `NV_PGRAPH_ACTIVITY` (`0x40060c`): bit 0 set while GR work is pending.
pub const GR_ACTIVITY_PENDING: u32 = 0x40_060c;
pub const GR_BUSY: u32 = 1;
/// `gp100_idle_s` at most (s); above this the idle drop is off.
pub const MAX_IDLE_S: u32 = 3600;
/// A fresh board-power reading at least this much (mW) above the previous fresh baseline is
/// activity. It is a policy margin, not a per-card value: it keeps a small sensor fluctuation
/// from waking the card while a load's rise still does.
pub const POWER_ACTIVITY_MW: u32 = 2_000;

/// The engine id of one `NV_PTOP_DEVICE_INFO` word, or None when the word is not an engine
/// ENUM word.
pub const fn engine_id(word: u32) -> Option<u32> {
    if word & 3 == 2 && word & 0x20 != 0 {
        Some((word >> 26) & 0xf)
    } else {
        None
    }
}

/// The `ENGINE_STATUS` indices of the engines in `NV_PTOP_DEVICE_INFO` (bit i: engine id i).
/// 0: none found (the signal is then never idle).
pub fn engine_mask(words: impl IntoIterator<Item = u32>) -> u16 {
    let mut mask = 0u16;
    for word in words {
        if let Some(id) = engine_id(word) {
            mask |= 1 << id;
        }
    }
    mask
}

/// A word that is not a register value: a failed PRI access or all ones.
pub const fn not_a_value(word: u32) -> bool {
    is_pri_fault_word(word)
}

/// What one look found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Seen {
    /// No engine busy.
    Idle,
    /// GR busy or pending (or unreadable): the word.
    Graphics(u32),
    /// An engine busy, in a context switch, or unreadable: its id and its word.
    Engine(u32, u32),
}

impl Seen {
    pub const fn idle(self) -> bool {
        matches!(self, Self::Idle)
    }

    /// For notes: bit 31 GR, else the engine id in bits 7:0; then the word.
    pub const fn code(self) -> (u32, u32) {
        match self {
            Self::Idle => (0, 0),
            Self::Graphics(word) => (1 << 31, word),
            Self::Engine(id, word) => (id, word),
        }
    }
}

/// One look: the GR activity-pending word (`0x40060c`), then `status(id)` for every engine of
/// `mask` (None: the read failed). Any engine working, or anything unknown, is not idle; an
/// empty mask is not idle.
pub fn look(pending: Option<u32>, mask: u16, mut status: impl FnMut(u32) -> Option<u32>) -> Seen {
    match pending {
        Some(word) if !not_a_value(word) && word & GR_BUSY == 0 => {}
        Some(word) => return Seen::Graphics(word),
        None => return Seen::Graphics(u32::MAX),
    }
    if mask == 0 {
        return Seen::Engine(0xff, 0);
    }
    for id in 0..16 {
        if mask & (1 << id) == 0 {
            continue;
        }
        match status(id) {
            Some(word) if !not_a_value(word) && word & (ENGINE_BUSY | ENGINE_CTXSW) == 0 => {}
            Some(word) => return Seen::Engine(id, word),
            None => return Seen::Engine(id, u32::MAX),
        }
    }
    Seen::Idle
}

/// What a look changed (`IdleWatch::sample`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    /// Nothing changed.
    None,
    /// No work for the whole idle time: the target is rung 0 now. The ms without work.
    WentIdle(u64),
    /// Work while idle: the target is the plan's again. The ms the card was idle.
    Woke(u64),
}

/// The idle state from the looks: idle after `after_ms` of looks that all saw no work, awake
/// at the first look that sees work.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IdleWatch {
    /// Since when no look saw work (ms; None: the last look saw work, or none yet).
    quiet_since: Option<u64>,
    /// Since when the target is rung 0 (None: not idle).
    idle_since: Option<u64>,
}

impl IdleWatch {
    pub const NEW: Self = Self {
        quiet_since: None,
        idle_since: None,
    };

    pub const fn idle(&self) -> bool {
        self.idle_since.is_some()
    }

    /// One look at `now_ms`; `after_ms` 0 never goes idle.
    pub fn sample(&mut self, now_ms: u64, quiet: bool, after_ms: u64) -> Change {
        if !quiet {
            self.quiet_since = None;
            return match self.idle_since.take() {
                Some(since) => Change::Woke(now_ms.saturating_sub(since)),
                None => Change::None,
            };
        }
        let quiet = *self.quiet_since.get_or_insert(now_ms);
        let quiet_ms = now_ms.saturating_sub(quiet);
        if after_ms == 0 || self.idle_since.is_some() || quiet_ms < after_ms {
            return Change::None;
        }
        self.idle_since = Some(now_ms);
        Change::WentIdle(quiet_ms)
    }
}

impl Default for IdleWatch {
    fn default() -> Self {
        Self::NEW
    }
}

/// The RM activity epoch at the last look: a changed count is activity once, also across the
/// wrap. The first look only takes the count (activity before the hold is not work for it).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ActivityWatch {
    last: Option<u32>,
}

impl ActivityWatch {
    pub const NEW: Self = Self { last: None };

    pub fn sample(&mut self, count: u32) -> bool {
        let active = self.last.is_some_and(|last| last != count);
        self.last = Some(count);
        active
    }
}

impl Default for ActivityWatch {
    fn default() -> Self {
        Self::NEW
    }
}

/// Board-power activity from fresh readings. A rise of at least [`POWER_ACTIVITY_MW`] over the
/// last fresh reading is activity; a drop is recorded but is not (the idle drop lowers power).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PowerWatch {
    last_mw: Option<u32>,
}

impl PowerWatch {
    pub const NEW: Self = Self { last_mw: None };

    /// One tick's fresh reading (None: no fresh reading this tick; leaves the last reading).
    /// The baseline only moves down or to an activity's reading, so a steady gradual rise
    /// reaches the margin instead of being absorbed by every reading.
    pub fn sample(&mut self, reading_mw: Option<u32>) -> bool {
        let Some(mw) = reading_mw else {
            return false;
        };
        let active = self
            .last_mw
            .is_some_and(|last| mw >= last.saturating_add(POWER_ACTIVITY_MW));
        if active || self.last_mw.is_none_or(|last| mw < last) {
            self.last_mw = Some(mw);
        }
        active
    }
}

impl Default for PowerWatch {
    fn default() -> Self {
        Self::NEW
    }
}

/// The limit the hold follows: the application clock limit, or, while idle, the lower of it
/// and `idle_khz` (rung 0's GPC clock).
pub fn target_limit(clock_limit: Option<u32>, idle: bool, idle_khz: u32) -> Option<u32> {
    match (clock_limit, idle) {
        (limit, false) => limit,
        (Some(limit), true) => Some(limit.min(idle_khz)),
        (None, true) => Some(idle_khz),
    }
}

/// `gp100_idle_s` as ms (0: off; above [`MAX_IDLE_S`]: off).
pub const fn after_ms(idle_s: u32) -> u64 {
    if idle_s > MAX_IDLE_S {
        0
    } else {
        idle_s as u64 * 1000
    }
}

#[cfg(test)]
#[path = "gp100_idle_tests.rs"]
mod tests;
