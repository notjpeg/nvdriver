//! GP100 (Tesla P100): the application clock plan state, its control surface and the host hold
//! loop over the signed session's move path (`gp100_clock_move`).
//!
//! The control surface fails closed: the plan holds only when `gp100_plan` is on and admits
//! this board (`2` auto, the default, admits only an exact Tesla P100 PCIe 16 GB `10de:15f8`;
//! `1` force keeps the historical check, which also admits only `10de:15f8`; `0` off never holds
//! the plan):
//! - `0x2080e0a6` (`-ac` / `-rac` application clock set): only when the plan holds, through
//!   [`gp100_app_clock::read_set`] (length, vpstate 0 mask, nonzero, membership in the recorded
//!   frequency list); the request is stored only on success;
//! - `0x2080e086` (3 bytes, the limit enable): only when the plan holds;
//! - `0x2080a0a6` (vpstates control): echoes the requested vpstate 0 GPC value when the plan
//!   holds, and keeps the static GP100 reply otherwise;
//! - `0x2080901a` (frequency list) is the existing recorded board reply, unchanged.
//!
//! Readiness is not a chip test. [`State::plan_ready`] needs the parameter on, a running
//! signed session whose retained transport and guarded move path are ready, the card's parsed
//! VBIOS tables, the boot point held on one of the plan's rungs and no session/guard distrust.
//! The signed P100 start has not loaded the VOLT/CLK board tables or sent `VOLT_LOAD`, so the
//! plan asks `gp100_clock_move::readiness` for `TableSetup::Required`; the unproven
//! VOLT/THERM/CLK board-table encoders refuse it with `NotReady::TableEncoders` before any
//! `VOLT_RAIL_GET_VOLTAGE` or `CLK_MEASURE` RPC. The direct RPC path (`TableSetup::None`) is for
//! a PMU whose board tables another path already loaded. Hardware validation has not been done
//! on a P100 with this path: `gp100_plan` on (`2` auto on exact `10de:15f8` by default, or `1`
//! force) is the explicit gate until it is.
//!
//! Moves change only the plan's four-clock rung and validate every target with
//! `gp100_rail_target`. With `gp100_plan_rails=0` (default) a move holds the measured boot rail
//! voltages (no per-card voltage ladder or curve is stored in this tree): the measured boot
//! point's rails are carried into each `gp100_clock_move` target, so the ceiling is clamped to
//! the boot rung and an application clock limit or governor step-up above it stays at the boot
//! rung (only equal or lower rungs are reached). With `gp100_plan_rails=1` each move proves the
//! card's GPC master clock program from the live fuse words and derives the validated target
//! rails for the target rung at the live temperature (`gp100_rail_plan::derive_rung_target`),
//! so a rung above the measured boot rung can be targeted; a fuse, proof or validation refusal
//! fails closed with note `fe000002` and never falls back to the boot rails. A rung that does
//! not reach its clocks is restored to the boot point and is not tried again until the
//! application clock limit changes or its cooldown expires. A guard trip or session distrust
//! stops all further moves and reports the plan not ready.
//!
//! The power cap (`gp100_pwr_cap`) feeds [`gp100_power_cap::Governor`] once per poll tick with a
//! live reading only (`Some(mw)` for a fresh `P100Poll::Reading`, `None` for `Retry`, `Stopped`
//! or no poll). The governor only lowers a ceiling over the plan's rungs, never below
//! `gp100_app_clock::floor_rung`; a lost reading holds the ceiling and warns, never raises it,
//! and clearing the cap releases it.
//!
//! The thermal ceiling ([`gp100_thermal::Ceiling`]) reads the existing die temperature on every
//! hold tick: three valid readings in a row at or over NVIDIA's 82 C GPU Slowdown Temp clamp
//! the target to `gp100_app_clock::floor_rung`, held with a 5 C / 30 s release hysteresis. An
//! invalid or PRI-fault temperature reading refuses the tick's move and neither trips nor
//! releases the ceiling; the idle drop below the floor still goes while it is held. A refused
//! move aimed by the thermal ceiling or the idle drop is retried on the next tick instead of
//! being held for the application clock cooldown (`Blocked`), so the ceiling stays enforced.
//!
//! The opt-in idle drop (`gp100_idle_s`, off by default) lowers the target to rung 0 (405 MHz,
//! the lowest VBIOS plan rung) after that many quiet seconds and raises it on the next activity,
//! through the same checked move: at the measured boot rails, and never above the measured boot
//! rung, while `gp100_plan_rails=0`, and on the derived rails proven for the target rung with
//! `gp100_plan_rails=1`. No register or voltage is written by this state machine.

use super::{
    gp100_app_clock::{self, AppClock, Blocked, Rung, UpFailures},
    gp100_clock_move::Restore,
    gp100_clock_plan::ClockPlan,
    gp100_idle::{self, Change as IdleChange, IdleWatch, PowerWatch},
    gp100_power_cap::{Decision, Governor, Input as GovernorInput},
    gp100_thermal::{self, Ceiling},
};
use crate::rmapi::status;
use nv_rs_abi::NvStatus;

/// No rung held or targeted yet.
pub const NO_RUNG: u16 = u16::MAX;
/// Most rungs a plan can have: the recorded `0x2080901a` frequency list.
pub const MAX_RUNGS: usize = gp100_app_clock::FREQUENCIES.len();
/// Tesla P100 PCIe 16 GB PCI device id (`10de:15f8`); the only board the plan has ever run
/// on and the only one the auto and force modes admit.
pub const P100_DEVICE_ID: u16 = 0x15f8;

/// Module parameter `gp100_plan`: `2` auto (default), `1` force (the historical opt-in),
/// `0` off. Any other value is refused at module load / start (fail closed), never treated
/// as on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanMode {
    /// `gp100_plan=0`: never hold the plan; the controls keep their refusals.
    Off,
    /// `gp100_plan=1` (force, the historical opt-in): run the historical board check; only the
    /// exact `10de:15f8` board has ever run the plan.
    Force,
    /// `gp100_plan=2` (default, unset): hold the plan only on an exact `10de:15f8` when the
    /// signed session, parsed VBIOS tables and guarded move path are ready; every other board
    /// is untouched and stays exactly as with `Off`.
    Auto,
}

impl PlanMode {
    pub const fn from_param(value: u32) -> Option<Self> {
        match value {
            0 => Some(Self::Off),
            1 => Some(Self::Force),
            2 => Some(Self::Auto),
            _ => None,
        }
    }

    /// True when this open should consider the plan at all. `Off` never; `Force` and `Auto`
    /// only for the exact `10de:15f8` board (the historical board check).
    pub const fn admits(self, pci_device: u16) -> bool {
        match self {
            Self::Off => false,
            Self::Force | Self::Auto => pci_device == P100_DEVICE_ID,
        }
    }
}

/// The runtime-owned part of the plan state, written by the kernel runtime from `GpuFacts`
/// through `rmapi_node` (`gp100_plan_view` / `update_gp100_plan_status`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RuntimeStatus {
    /// The `gp100_plan` module parameter is on and admits this board.
    pub enabled: bool,
    /// The signed session, retained transport, parsed VBIOS tables and guarded move path are
    /// ready (the board-table setup `TableSetup::Required` has run).
    pub ready: bool,
    /// The `gp100_pwr_cap` module parameter is on.
    pub pwr_cap: bool,
    /// The last board-power poll outcome was a fresh `P100Poll::Reading` (not `Retry`/`Stopped`).
    pub reading_fresh: bool,
    /// A guarded move failed without a verified position, or the guarded write session is
    /// distrusted: no further move may run.
    pub guard_trip: bool,
    /// The signed session is distrusted or unreadable.
    pub distrusted: bool,
    /// The rung the plan holds (`NO_RUNG` before the boot snapshot).
    pub held_rung: u16,
    /// The rung the plan last aimed at (`NO_RUNG` before the boot snapshot).
    pub target_rung: u16,
    /// The governor's ceiling (`NO_RUNG` when released).
    pub governor_ceiling: u16,
}

impl RuntimeStatus {
    pub const OFF: Self = Self {
        enabled: false,
        ready: false,
        pwr_cap: false,
        reading_fresh: false,
        guard_trip: false,
        distrusted: false,
        held_rung: NO_RUNG,
        target_rung: NO_RUNG,
        governor_ceiling: NO_RUNG,
    };
}

/// The plan and application clock state held in `GpuFacts` for one GPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    /// The `gp100_plan` module parameter is on and admits this board.
    pub enabled: bool,
    /// The kernel's guarded move readiness predicate holds.
    pub ready: bool,
    /// The `gp100_pwr_cap` module parameter is on.
    pub pwr_cap: bool,
    /// The last board-power poll outcome was a fresh reading.
    pub reading_fresh: bool,
    /// A guarded move failed without a verified position, or the write session is distrusted.
    pub guard_trip: bool,
    /// The signed session is distrusted or unreadable.
    pub distrusted: bool,
    /// The application clock request (`0x2080e0a6`/`0x2080e086`).
    pub app_clock: AppClock,
    /// The rung the plan holds (`NO_RUNG`: none).
    pub held_rung: u16,
    /// The rung the plan last aimed at (`NO_RUNG`: none).
    pub target_rung: u16,
    /// The governor's ceiling (`NO_RUNG`: released).
    pub governor_ceiling: u16,
}

impl State {
    pub const NEW: Self = Self {
        enabled: false,
        ready: false,
        pwr_cap: false,
        reading_fresh: false,
        guard_trip: false,
        distrusted: false,
        app_clock: AppClock::DEFAULT,
        held_rung: NO_RUNG,
        target_rung: NO_RUNG,
        governor_ceiling: NO_RUNG,
    };

    /// The plan holds: the opt-in is on, the guarded move path is ready, the boot point was
    /// snapshotted onto a rung, and neither the session nor a guard tripped. Only this permits
    /// the application clock controls and moves.
    pub const fn plan_ready(&self) -> bool {
        self.enabled
            && self.ready
            && self.held_rung != NO_RUNG
            && !self.guard_trip
            && !self.distrusted
    }

    /// `has_power_governor`: the plan holds, the power cap is opted in, and the last board-power
    /// poll outcome was a fresh reading (not a sticky retry or a stopped poll).
    pub const fn power_governor_ready(&self) -> bool {
        self.plan_ready() && self.pwr_cap && self.reading_fresh
    }

    /// Applies the runtime-owned fields without touching the application clock state, which the
    /// RM control path owns.
    pub fn apply_runtime(&mut self, status: RuntimeStatus) {
        self.enabled = status.enabled;
        self.ready = status.ready;
        self.pwr_cap = status.pwr_cap;
        self.reading_fresh = status.reading_fresh;
        self.guard_trip = status.guard_trip;
        self.distrusted = status.distrusted;
        self.held_rung = status.held_rung;
        self.target_rung = status.target_rung;
        self.governor_ceiling = status.governor_ceiling;
    }

    /// The runtime-owned fields, keeping `app_clock` out of the FFI copy.
    pub const fn runtime(&self) -> RuntimeStatus {
        RuntimeStatus {
            enabled: self.enabled,
            ready: self.ready,
            pwr_cap: self.pwr_cap,
            reading_fresh: self.reading_fresh,
            guard_trip: self.guard_trip,
            distrusted: self.distrusted,
            held_rung: self.held_rung,
            target_rung: self.target_rung,
            governor_ceiling: self.governor_ceiling,
        }
    }
}

impl Default for State {
    fn default() -> Self {
        Self::NEW
    }
}

/// `0x2080e0a6`: the application clock set. Not ready is `NOT_SUPPORTED` (SD-158: never OK
/// for a clock that is not held); with a held plan, a short block is `INVALID_PARAM_STRUCT` and
/// a malformed or unlisted value `INVALID_ARGUMENT`, and only success stores the request.
#[inline(never)]
pub fn set_app_clock(state: &mut State, params: &mut [u8]) -> NvStatus {
    if !state.plan_ready() {
        return status::NOT_SUPPORTED;
    }
    match gp100_app_clock::read_set(params) {
        Ok(mhz2) => {
            state.app_clock.requested_mhz2 = mhz2;
            status::OK
        }
        Err(gp100_app_clock::SetRefused::Short) => status::INVALID_PARAM_STRUCT,
        Err(_) => status::INVALID_ARGUMENT,
    }
}

/// `0x2080e086`: the application clock limit enable. Not ready is `NOT_SUPPORTED`; with a held
/// plan, shorter than 3 bytes is `INVALID_PARAM_STRUCT`; only success stores the enable.
#[inline(never)]
pub fn set_app_clock_enable(state: &mut State, params: &mut [u8]) -> NvStatus {
    if !state.plan_ready() {
        return status::NOT_SUPPORTED;
    }
    match gp100_app_clock::read_enable(params) {
        Some(enabled) => {
            state.app_clock.enabled = enabled;
            status::OK
        }
        None => status::INVALID_PARAM_STRUCT,
    }
}

/// `0x2080a0a6`: with a held plan, the vpstates control echoes the requested vpstate 0 GPC value
/// (`gp100_app_clock::vpstates_control`); otherwise the existing static GP100 reply.
#[inline(never)]
pub fn vpstates_control(state: &State, params: &mut [u8]) -> NvStatus {
    if state.plan_ready() {
        if gp100_app_clock::vpstates_control(params, state.app_clock.requested_mhz2) {
            status::OK
        } else {
            status::INVALID_PARAM_STRUCT
        }
    } else {
        crate::rmapi::nvml_ctrl::perf_vpstates_control_gp100(params)
    }
}

/// Fills `out` with the plan's rungs: every distinct four-clock point of the recorded
/// `0x2080901a` frequency list, ascending by GPC2CLK. Returns how many were written (at most
/// [`MAX_RUNGS`]); `0` when none fit.
pub fn fill_rungs(plan: &ClockPlan, out: &mut [Rung]) -> usize {
    let mut count = 0usize;
    for &mhz2 in gp100_app_clock::FREQUENCIES.iter() {
        let rung = plan.point_khz(u32::from(mhz2) * 1000);
        if count > 0 && out[count - 1] == rung {
            continue;
        }
        if count == out.len() || count == MAX_RUNGS {
            break;
        }
        out[count] = rung;
        count += 1;
    }
    let top = plan.point_khz(u32::MAX);
    if count == 0 || out[count - 1] != top {
        if count < out.len() && count < MAX_RUNGS {
            out[count] = top;
            count += 1;
        }
    }
    count
}

/// What one plan tick asks of the guarded move path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveOutcome {
    /// The target rung was reached and verified; the card holds it.
    Moved,
    /// The move was refused or restored to the rung held; the card is unchanged.
    Refused,
    /// The move left the card at an unverified position or the session is distrusted: no further
    /// move may be sent.
    GuardTrip,
}

/// The hardware move path the hold loop drives. The kernel implements it over
/// `gp100_clock_move::move_card` / `restore_card_boot`; tests drive a fake.
pub trait MovePath {
    /// Moves to `gpc2_khz` (the rung's GPC2CLK) while targeting `rails_uv` (the measured boot
    /// rail voltages; a derived-rail implementation may instead use proven per-rung rails for
    /// `gpc2_khz`). The implementation validates the target before any write and restores on
    /// failure.
    fn move_to(&mut self, rung: usize, gpc2_khz: u32, rails_uv: [u32; 2]) -> MoveOutcome;

    /// Restores the session's boot point (the one read before any move) and verifies it.
    fn restore_boot(&mut self) -> Restore;
}

/// One hold tick's inputs. `feed_governor` is true only on the 1 s poll tick: the governor is
/// fed `reading_mw = Some(mw)` for a fresh reading and `None` for a retry, a stopped poll or no
/// poll. Other ticks only follow an application clock change with the existing ceiling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HoldInput {
    /// The application clock state from `GpuFacts`.
    pub app_clock: AppClock,
    /// `gp100_power_cap::active_cap(limit_mw, default_mw)`.
    pub cap_mw: Option<u32>,
    /// The fresh reading of this poll tick (`None` on retry/stopped/no poll).
    pub reading_mw: Option<u32>,
    /// Feed the governor on this tick (once per poll tick).
    pub feed_governor: bool,
    /// The live die temperature in whole degrees (None: invalid, PRI-fault or out of range:
    /// the thermal ceiling leaves its state alone and the tick refuses any move).
    pub temperature_c: Option<u32>,
    /// The caller's engine/activity look saw work (false: no engine busy and no activity).
    pub work: bool,
    /// A move may be validated at the temperature reading.
    pub allow_move: bool,
    /// Monotonic milliseconds for the blocked/cooldown state and the thermal/idle timers.
    pub now_ms: u64,
}

/// What one hold tick did, for notes, logging and `GpuFacts`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HoldDecision {
    /// The governor decision of a poll tick, if any.
    pub governor: Option<Decision>,
    /// The rung held before the move (or `NO_RUNG` when no move ran).
    pub move_from: u16,
    /// The rung a move was sent to (`NO_RUNG` when no move ran).
    pub move_to: u16,
    /// 0 no move, 1 moved, 2 refused, 3 guard trip.
    pub move_outcome: u8,
    /// The rung the plan aimed at after this tick.
    pub target: u16,
    /// The governor ceiling after this tick (`NO_RUNG`: released).
    pub ceiling: u16,
    /// The thermal ceiling decision of this tick, if any.
    pub thermal: Option<gp100_thermal::Decision>,
    /// The idle state change of this tick, if any.
    pub idle: Option<IdleChange>,
}

impl HoldDecision {
    const NONE: Self = Self {
        governor: None,
        move_from: NO_RUNG,
        move_to: NO_RUNG,
        move_outcome: 0,
        target: NO_RUNG,
        ceiling: NO_RUNG,
        thermal: None,
        idle: None,
    };
}

/// The hold state of one plan: the rung the card holds, the rung the application clock asks
/// for, the governor's ceiling and the failure/cooldown state. Small and `Copy`-free; the rungs
/// themselves stay with the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hold {
    boot_rung: u16,
    held: u16,
    target: u16,
    boot_rails_uv: [u32; 2],
    governor: Governor,
    thermal: Ceiling,
    idle: IdleWatch,
    idle_after_ms: u64,
    power: PowerWatch,
    up_failures: UpFailures,
    blocked: Option<Blocked>,
    guard_trip: bool,
    moved: bool,
    rail_raise: bool,
}

impl Hold {
    /// The hold over a rung table and the measured boot point. `None` when the boot point is not
    /// one of the plan's rungs (a measured clock outside the table).
    pub fn new(rungs: &[Rung], boot_clocks: [u32; 4], boot_rails_uv: [u32; 2]) -> Option<Self> {
        let boot_rung = rungs.iter().position(|rung| *rung == boot_clocks)?;
        Some(Self {
            boot_rung: boot_rung as u16,
            held: boot_rung as u16,
            target: boot_rung as u16,
            boot_rails_uv,
            governor: Governor::NEW,
            thermal: Ceiling::NEW,
            idle: IdleWatch::NEW,
            idle_after_ms: 0,
            power: PowerWatch::NEW,
            up_failures: UpFailures::NONE,
            blocked: None,
            guard_trip: false,
            moved: false,
            rail_raise: false,
        })
    }

    pub const fn held(&self) -> u16 {
        self.held
    }

    pub const fn target(&self) -> u16 {
        self.target
    }

    pub const fn boot_rung(&self) -> u16 {
        self.boot_rung
    }

    pub fn ceiling(&self) -> u16 {
        self.governor.ceiling().map_or(NO_RUNG, |rung| rung as u16)
    }

    pub const fn guard_trip(&self) -> bool {
        self.guard_trip
    }

    pub const fn moved(&self) -> bool {
        self.moved
    }

    /// Allow targets above the measured boot rung, for the opt-in derived-rail path
    /// (`gp100_plan_rails`) whose move path derives and proves the target rails. Off keeps the
    /// measured boot-rung clamp.
    pub fn allow_above_boot(&mut self, allow: bool) {
        self.rail_raise = allow;
    }

    /// Opts this hold into the idle drop after `after_ms` quiet milliseconds (0: off).
    pub fn enable_idle(&mut self, after_ms: u64) {
        self.idle_after_ms = after_ms;
    }

    pub const fn idle_after_ms(&self) -> u64 {
        self.idle_after_ms
    }

    pub const fn idle(&self) -> bool {
        self.idle.idle()
    }

    pub const fn thermal_engaged(&self) -> bool {
        self.thermal.engaged()
    }

    /// Marks the hold stopped after a session or guard failure found outside a move (for example
    /// `check_in_use`). No further move is sent.
    pub fn trip(&mut self) {
        self.guard_trip = true;
    }

    /// One hold tick: feed the governor on a poll tick, feed the thermal ceiling and the idle
    /// state (the latter only when idle is opted in), select the rung (`target_rung` over the
    /// plan's rungs, never below the floor except while idle or when the boot rung itself is
    /// lower), and run at most one checked move when the target differs from the rung held.
    /// Without the opt-in rail raise, no target is above the measured boot rung: the ceiling is
    /// clamped to it because only the measured boot rails are held. An invalid temperature
    /// refuses the move and does not change the thermal ceiling; board-power activity is taken
    /// from `reading_mw` on a poll tick.
    pub fn tick(
        &mut self,
        rungs: &[Rung],
        input: HoldInput,
        path: &mut impl MovePath,
    ) -> HoldDecision {
        let mut decision = HoldDecision {
            target: self.held,
            ceiling: self.ceiling(),
            ..HoldDecision::NONE
        };
        if self.guard_trip || rungs.is_empty() {
            return decision;
        }
        let floor = gp100_app_clock::floor_rung(rungs);
        let top = rungs.len() - 1;
        let boot = usize::from(self.boot_rung);
        let limit = input.app_clock.limit_khz();
        let thermal_decision = self.thermal.reading(input.temperature_c, input.now_ms);
        if thermal_decision != gp100_thermal::Decision::None {
            decision.thermal = Some(thermal_decision);
        }
        let idle_change = if self.idle_after_ms > 0 {
            let power_work = self
                .power
                .sample(input.reading_mw.filter(|_| input.feed_governor));
            self.idle
                .sample(input.now_ms, !input.work && !power_work, self.idle_after_ms)
        } else {
            IdleChange::None
        };
        if idle_change != IdleChange::None {
            decision.idle = Some(idle_change);
        }
        let idle = self.idle.idle();
        self.up_failures.follow(limit);
        self.up_failures.expire(input.now_ms);
        // Without an enabled application clock limit the plan holds its boot rung; the governor
        // may lower it below that (never below the floor) and releases it back to it. Without
        // the opt-in rail raise no rung above the boot rung is targeted: only the boot rails
        // are held, so a higher limit or a step-up stays at the boot rung.
        let clamp = if self.rail_raise { top } else { boot };
        let base_ceiling = if limit.is_some() {
            self.up_failures.ceiling(top).max(floor).min(clamp)
        } else {
            boot
        };
        let free = gp100_app_clock::target_rung(rungs, base_ceiling, limit, false);
        if input.feed_governor {
            let governor_decision = self.governor.tick(GovernorInput {
                cap_mw: input.cap_mw,
                reading_mw: input.reading_mw,
                held: usize::from(self.held),
                free,
                floor,
                settled: true,
            });
            if governor_decision != Decision::None {
                decision.governor = Some(governor_decision);
            }
        }
        let ceiling = self.governor.apply(base_ceiling);
        let ceiling = self.thermal.apply(ceiling, floor);
        let aim_limit = gp100_idle::target_limit(limit, idle, rungs[0][0]);
        let to = gp100_app_clock::target_rung(rungs, ceiling, aim_limit, idle);
        // The thermal ceiling and the idle drop are safety/target drivers, not the application
        // clock limit: a refused move they aim is retried on the next tick instead of waiting
        // out the 10-minute `Blocked` cooldown.
        let safety_driven = idle || self.thermal.engaged();
        self.target = to as u16;
        decision.target = self.target;
        decision.ceiling = self.ceiling();
        if to == usize::from(self.held) || !input.allow_move || input.temperature_c.is_none() {
            return decision;
        }
        if let Some(blocked) = self.blocked {
            if safety_driven || !blocked.holds(limit) || blocked.expired(input.now_ms) {
                self.blocked = None;
            } else if blocked.blocks(to, limit) {
                return decision;
            }
        }
        if self.up_failures.stopped() && to > usize::from(self.held) {
            return decision;
        }
        let from = self.held;
        let outcome = path.move_to(to, rungs[to][0], self.boot_rails_uv);
        decision.move_from = from;
        decision.move_to = to as u16;
        match outcome {
            MoveOutcome::Moved => {
                self.held = to as u16;
                self.moved = true;
                if to > usize::from(from) {
                    self.up_failures.arrived_up();
                }
                decision.move_outcome = 1;
                decision.target = self.held;
            }
            MoveOutcome::Refused => {
                if !safety_driven {
                    self.blocked = Some(Blocked {
                        rung: to,
                        limit,
                        at_ms: input.now_ms,
                    });
                }
                if to > usize::from(from) {
                    self.up_failures.failed_up(floor, to, input.now_ms);
                }
                decision.move_outcome = 2;
            }
            MoveOutcome::GuardTrip => {
                self.guard_trip = true;
                // The card may be off the boot point: teardown still asks the path to restore.
                self.moved = true;
                decision.move_outcome = 3;
            }
        }
        decision
    }

    /// Restores the session's boot point after any move that left the boot rung (a refused move
    /// kept the card at boot and needs none). A failed restore marks the hold stopped.
    pub fn restore(&mut self, path: &mut impl MovePath) -> Restore {
        if !self.moved {
            return Restore::NotNeeded;
        }
        let result = path.restore_boot();
        match result {
            Restore::Restored | Restore::NotNeeded => {
                self.moved = false;
                self.held = self.boot_rung;
                self.target = self.boot_rung;
            }
            Restore::Failed(_) | Restore::NotReady => self.guard_trip = true,
        }
        result
    }
}

#[cfg(test)]
#[path = "gp100_plan_tests.rs"]
mod tests;
