//! GP100 (Tesla P100): the host's thermal ceiling over the application clock plan.
//!
//! NVIDIA's 580 driver reports a GPU Slowdown Temp of 82 C and a GPU Shutdown Temp of 85 C
//! for the Tesla P100 (`GP100_THERMAL_SLOWDOWN_C` / `GP100_THERMAL_SHUTDOWN_C` in
//! `rmapi::nvml_ctrl`, from the recorded `0x20808546` answers). Our cold start writes no
//! thermal threshold or enable, so the host keeps a ceiling of its own over the plan's rungs
//! (`gp100_clock_plan::ClockPlan`, the card's own VBIOS clock plan).
//!
//! The ceiling reads the existing die temperature path (`gp100_plan` / `gp100_rail_target::
//! Temperature`, the indexed `0x20460` sensor) on every plan hold tick, once a second:
//! - [`TRIP_READINGS`] valid readings in a row at or above [`SLOWDOWN_C`] clamp the limit moves'
//!   ceiling to the floor rung (`gp100_app_clock::floor_rung`). One stray reading does not move
//!   the card;
//! - once engaged, the ceiling is held until every reading for [`RELEASE_MS`] is at least
//!   [`RELEASE_BELOW_C`] C under the threshold (hysteresis), then released;
//! - a reading that is not a temperature (None: the caller refused it, including a PRI error
//!   word or an out-of-range value) neither trips nor releases: the ceiling stays as it was,
//!   and `gp100_plan` refuses moves while the temperature read is invalid.
//!
//! Nothing here reads a register, picks a clock ladder or asks for a voltage: the rungs come
//! from the card's own VBIOS tables and the move is the plan's own checked move at the
//! measured boot rails while `gp100_plan_rails=0`, and on the derived rails proven for the
//! target rung with `gp100_plan_rails=1`.

use crate::rmapi::nvml_ctrl::GP100_THERMAL_SLOWDOWN_C;

/// NVIDIA's GPU Slowdown Temp for the P100, the default ceiling threshold (C).
pub const SLOWDOWN_C: u32 = GP100_THERMAL_SLOWDOWN_C;
/// Readings (about 1 s apart) in a row at or above [`SLOWDOWN_C`] before the ceiling engages.
pub const TRIP_READINGS: u8 = 3;
/// Release hysteresis: every reading this far under the threshold (C).
pub const RELEASE_BELOW_C: u32 = 5;
/// How long every reading must stay under the hysteresis before the ceiling releases (ms).
pub const RELEASE_MS: u64 = 30_000;

/// What one temperature reading changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decision {
    /// Nothing changed.
    None,
    /// The ceiling engaged at this temperature (C).
    Engaged { celsius: u32 },
    /// The ceiling released at this temperature (C), after `ms` engaged with a peak of `peak` C.
    Released { celsius: u32, peak: u32, ms: u64 },
    /// A reading that is not a temperature (the first of a run of them).
    Lost,
}

/// The thermal ceiling of one GPU. Small, so the kernel holds it inline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ceiling {
    hot: u8,
    engaged: bool,
    lost: bool,
    peak: u8,
    /// When it engaged, and since when every reading was cool enough (`NEVER`: not).
    engaged_ms: u64,
    cool_ms: u64,
}

const NEVER: u64 = u64::MAX;

impl Ceiling {
    pub const NEW: Self = Self {
        hot: 0,
        engaged: false,
        lost: false,
        peak: 0,
        engaged_ms: NEVER,
        cool_ms: NEVER,
    };

    pub const fn threshold(&self) -> u32 {
        SLOWDOWN_C
    }

    pub const fn engaged(&self) -> bool {
        self.engaged
    }

    /// The ceiling the limit moves use: `ceiling` (already lowered by the other rules), at most
    /// `floor` while engaged. A ceiling already below the floor (the idle drop's rung 0) stays
    /// as it is.
    pub fn apply(&self, ceiling: usize, floor: usize) -> usize {
        if self.engaged {
            ceiling.min(floor)
        } else {
            ceiling
        }
    }

    /// One reading at `now_ms` (None: not a temperature, refused by the caller).
    pub fn reading(&mut self, celsius: Option<u32>, now_ms: u64) -> Decision {
        let Some(celsius) = celsius else {
            self.hot = 0;
            self.cool_ms = NEVER;
            if self.lost {
                return Decision::None;
            }
            self.lost = true;
            return Decision::Lost;
        };
        self.lost = false;
        if !self.engaged {
            if celsius < SLOWDOWN_C {
                self.hot = 0;
                return Decision::None;
            }
            self.hot = self.hot.saturating_add(1);
            if self.hot < TRIP_READINGS {
                return Decision::None;
            }
            self.engaged = true;
            self.engaged_ms = now_ms;
            self.cool_ms = NEVER;
            self.peak = celsius.min(255) as u8;
            return Decision::Engaged { celsius };
        }
        self.peak = self.peak.max(celsius.min(255) as u8);
        if celsius.saturating_add(RELEASE_BELOW_C) > SLOWDOWN_C {
            self.cool_ms = NEVER;
            return Decision::None;
        }
        if self.cool_ms == NEVER {
            self.cool_ms = now_ms;
        }
        if now_ms.saturating_sub(self.cool_ms) < RELEASE_MS {
            return Decision::None;
        }
        let decision = Decision::Released {
            celsius,
            peak: u32::from(self.peak),
            ms: now_ms.saturating_sub(self.engaged_ms),
        };
        self.engaged = false;
        self.hot = 0;
        self.cool_ms = NEVER;
        self.engaged_ms = NEVER;
        decision
    }
}

impl Default for Ceiling {
    fn default() -> Self {
        Self::NEW
    }
}

#[cfg(test)]
#[path = "gp100_thermal_tests.rs"]
mod tests;
