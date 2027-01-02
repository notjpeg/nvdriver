//! Tesla P100 application clock plan and host power cap runtime (`gp100_plan` tri-state: `2`
//! auto, the default, on an exact `10de:15f8` only; `1` force the historical opt-in check; `0`
//! off; `gp100_pwr_cap` default off).
//!
//! The runtime side of [`nv_rs_core::gpu::gp100_plan`]: it holds the card's own VBIOS tables
//! parsed from a bounded PROM copy, reads the boot point through the signed session's read-only
//! post-start handle, and drives `gp100_clock_move` for at most one checked move per hold tick.
//! Readiness asks for the board-table setup (`TableSetup::Required`) and refuses by default:
//! the signed P100 start leaves only the PMU firmware and graphics bootstraps running, so the
//! board tables and `VOLT_LOAD` the stock `VOLT_RAIL_GET_VOLTAGE` read depends on have not been
//! sent, and no direct rail read is sent to the unloaded unit. The opt-in `gp100_volt_upload=1`
//! experiment uploads the 23 stock-order steps through the signed session's guarded write handle:
//! the PERF `#1..#4`, VOLT `#17..#19`, THERM `#25/#26` and CLK `#30..#34`/`#37` super-surface SETs,
//! the `#16` PMU GPIO pin table, `#20 VOLT_LOAD`, the THERM `#23`/`#28`/`#29` RPCs, `#35/#36`
//! `CLK_LOAD` and `#38` PERF LOAD/VFE active (THERM `#24`/`#27` and optional PMGR/extras are
//! skipped; no clock or voltage register is written); only after that upload returns success does `TableSetup::Required`
//! readiness proceed to the boot snapshot read (the CLK ADC/VIN calibration words are zero
//! placeholder inputs in this experiment). Any upload error records note `4c47002e`, refuses with
//! `4c470029` high byte `06`, and fails closed. The experiment is not production validated.
//!
//! An enabled plan (`gp100_plan` on: `2` auto on exact `10de:15f8` by default, or `1` force)
//! validates its boot point and every move target against the
//! card's live [`gp100_vfe_fuses`] read ([`gp100_vfe_fuses::read_live_fuses_into`]): each
//! distinct fuse value register named by the VFE `VAR_SENSED_FUSE` variables is read once
//! through the checked host `read32` (the proven GP100 fuse map in `gp100_pmu_tables::FUSE`,
//! range `0x21000..0x22000`; no BAR0 sweep and no write). The words are read into a stack array
//! and borrowed by `gp100_rail_target::validate_point_raw`, so no fuse policy or limit table is
//! passed or returned by value on this path. A read error, a PRI-fault/all-ones word, an
//! unmapped, conflicting or reserved field or a missing word refuses the start or the move and is
//! never satisfied from the VBIOS defaults; the boot-rung clamp and measured boot rails are
//! unchanged. With the plan off no plan is built and no fuse register is read. With the opt-in
//! `gp100_plan_rails=1` each move proves the card's GPC master clock program from those live
//! fuses (`gp100_rail_plan::derive_rung_target`: units over the plan's range, VF-root equality
//! over both rail grids) and derives the validated target rails for the target rung at the live
//! temperature; any refusal fails closed and the move never falls back to the boot rails.
//! (Stock divergence SD-262.)
//!
//! With `gp100_plan_rails=0` (default) moves hold the measured boot rail voltages; no per-card
//! voltage ladder or curve is stored and no move targets a rung above the measured boot rung, so
//! an application clock request or governor step-up above it stays at the boot rung and only
//! equal or lower rungs are reached. With `gp100_plan_rails=1` a move may target a higher rung
//! once its derived rails are proven; a restore always returns to the measured boot rails. A
//! move or restore goes through the write session's
//! `VoltageGuard`; a guard trip, session distrust or an unready retained transport stops every
//! further move and leaves the plan not ready. Teardown restores the boot point before the
//! caller shuts the retained transport down and stops the PMU; while a restore failed and the
//! PMU still runs it refuses later opens.
//!
//! The hold tick also feeds the thermal ceiling (`gp100_thermal`, NVIDIA's 82 C GPU Slowdown
//! Temp on the existing die temperature path: three valid readings in a row clamp the target to
//! the floor rung with a 5 C / 30 s release hysteresis; an invalid/PRI read refuses the move and
//! holds the ceiling) and, with the default-off `gp100_idle_s` option, the idle drop to rung 0
//! (405 MHz) when the GR/PFIFO engine look, the RM activity epoch and the board-power reading
//! show no work, waking on the next activity. Idle and wake use the same checked move (the
//! measured boot rails, or the derived rails of `gp100_plan_rails=1`), and a wake never targets
//! above the measured boot rung with `gp100_plan_rails=0`.
//!
//! The plan tick runs one checked move under the RM API lock and the register mutex (serialized
//! with the board-power poll and GR reset). Its moves and restores use the bounded arrival watch
//! `Arrival::PLAN` (4.5 s each, about 9 s at worst for a failed move and its restore); during
//! that time `VoltageGuard` checks the rail window on every guarded request and readback; the
//! 200 ms `check_in_use` voltage check is delayed at most one bounded move and restore and runs
//! again on the next park iteration.

use super::{devinit_bringup::HeapBuf, ga10x_gsp::Heap, gpu::LockedGpuRegisters};
use core::mem::MaybeUninit;
use nv_rs_core::gpu::{
    gp100_app_clock::AppClock,
    gp100_clock_move::{
        self, boot_from_snapshot, move_card_fused, plan_from_parsed, read_boot_snapshot,
        restore_card_boot_parts, Boot, NotReady, Position, Restore, SnapshotError, TableRefusal,
        TableSetup,
    },
    gp100_clock_plan::ClockPlan,
    gp100_clock_tables::{ClockProgram, ClockTables},
    gp100_idle,
    gp100_operating_point::{Arrival, Rails, MESSAGE_BYTES, RAILS},
    gp100_perf_tables::{BaseClocks, Pstates, Thermal, Vfe, MAX_VARIABLES},
    gp100_plan::{
        self, fill_rungs, Hold, HoldDecision, HoldInput, MoveOutcome, MovePath, RuntimeStatus,
        MAX_RUNGS,
    },
    gp100_pmu_volt_upload::{self, UploadError},
    gp100_rail_plan::derive_rung_target,
    gp100_rail_target::{self, Target, Temperature},
    gp100_secure_boot::{Host, Session},
    gp100_vbios_tables::{Gp100Rom, Gp100TableRefs},
    gp100_vfe_fuses::read_live_fuses_into,
    gp100_voltage::{self, VoltageTables},
    pmu_fbq::Transport,
    thermal_power::{temperature_register, DieSensor},
};

unsafe extern "C" {
    fn nv_rs_gp100_plan() -> u32;
}

/// The module parameter `gp100_plan` as a mode (`2` auto, `1` force, `0` off); `None` for any
/// out-of-range value, which the caller must refuse fail-closed.
pub(crate) fn mode() -> Option<nv_rs_core::gpu::gp100_plan::PlanMode> {
    // SAFETY: gpu_owner.c returns a read-only (0400) module parameter; no argument, no state.
    nv_rs_core::gpu::gp100_plan::PlanMode::from_param(unsafe { nv_rs_gp100_plan() })
}

/// GP100 plan activation result (`4c470029`): `0` ready; high byte `01` VBIOS tables/plan
/// refused, `02` guarded move readiness refused, `03` boot snapshot/point refused, `04` PROM
/// copy failed, `05` environment (0 no signed session, 1 temperature, 2 memory, 3 register lock),
/// `06` guarded board-table upload experiment refused (`1` tables/provenance, `2` plan
/// metadata/payload, `3` buffer, `4` guard, `5` surface write, `6` SET/RPC request including
/// the `#16` call, the THERM `#23`/`#28`/`#29` RPCs and `#38` PERF LOAD/VFE active, `7`
/// `VOLT_LOAD`, `8` `CLK_LOAD`).
pub(crate) const NOTE_GP100_PLAN_START: u32 = 0x4c47_0029;
/// GP100 plan move/restore (`4c47002a`): `(kind << 24) | (from << 16) | (to << 8) | outcome`,
/// kind 1 move (outcome 1 moved, 2 refused, 3 guard trip), kind 2 restore (1 restored,
/// 2 not needed, 3 failed, 4 not ready).
pub(crate) const NOTE_GP100_PLAN_MOVE: u32 = 0x4c47_002a;
/// GP100 power cap governor decision (`4c47002b`), two notes: `(kind << 24) | (from << 16) |
/// (target << 8)`, where `from` is the rung held before a move in the same tick (`0xff` when no
/// move ran) and `target` is the rung aimed at after the tick, then mean mW (or the held ceiling
/// rung for `Lost`, `0xffffffff` when none). kind 1 down, 2 up, 3 released, 4 floor, 5 lost.
pub(crate) const NOTE_GP100_PLAN_GOVERNOR: u32 = 0x4c47_002b;
/// GP100 thermal ceiling (`4c47002c`), two notes: `(kind << 24) | (celsius << 16) |
/// (threshold << 8)` where kind 1 engaged, 2 released, 3 invalid/PRI reading refused (`celsius`
/// `0xff`), then the rung aimed at after the tick (`0xffff` when none).
pub(crate) const NOTE_GP100_PLAN_THERMAL: u32 = 0x4c47_002c;
/// GP100 idle drop (`4c47002d`), two notes: `(kind << 24) | (ms & 0x00ff_ffff)` where kind 1
/// went idle after `ms` quiet, 2 woke after `ms` idle, then the rung aimed at after the tick
/// (`0xffff` when none).
pub(crate) const NOTE_GP100_PLAN_IDLE: u32 = 0x4c47_002d;
/// GP100 guarded board-table upload experiment (`gp100_volt_upload=1`, `4c47002e`): `0` when all
/// 23 stock-order steps (`#1..#4`, `#16`, `#17..#19`, `#20`, `#23`, `#25`, `#26`, `#28`, `#29`,
/// `#30..#34`, `#35`, `#36`, `#37`, `#38`) uploaded, otherwise `(stock << 8) | reason` with
/// `reason` 1 tables/provenance, 2 plan metadata/payload, 3 buffer, 4 guard, 5 surface write,
/// 6 SET/RPC request (the `#16` call is stock 16; the THERM `#23`/`#28`/`#29` RPCs and `#38`
/// PERF LOAD/VFE active use the same reason), 7 `VOLT_LOAD`, 8 `CLK_LOAD` (`#35`/`#36`), and
/// `stock` 0 before the first step.
pub(crate) const NOTE_GP100_PLAN_UPLOAD: u32 = 0x4c47_002e;

/// Upper bound of the PROM bytes copied for the P100 plan tables. A table pointing beyond it is
/// refused as truncated rather than read past the copy.
pub(crate) const PLAN_PROM_BYTES: usize = 0x2_0000;
/// `4c470029` environment refusal code for a missing signed session (high byte `05`, low byte 0).
pub(crate) const PLAN_REFUSAL_NO_SESSION: u32 = 0x0500;

/// Why the plan could not start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PlanRefusal {
    /// The bounded VBIOS PROM copy could not be read cleanly.
    Prom,
    /// The card's tables were refused: 1 VBIOS tables, 2 clock plan, 3 voltage device, 4 rungs.
    Tables(u8),
    /// The guarded move readiness predicate refused: 1 signed session, 2 transport, 3 tables,
    /// 4 table encoders (unproven board-table uploads).
    Readiness(u8),
    /// The guarded board-table upload experiment refused: 1 tables/provenance, 2 plan
    /// metadata/payload, 3 buffer, 4 guard, 5 surface write, 6 SET/RPC request, 7 `VOLT_LOAD`,
    /// 8 `CLK_LOAD`.
    Upload(u8),
    /// The boot snapshot or its validation was refused: 1 not ready, 2 reply, 3 rail, 4 clock
    /// reply, 5 clock mismatch, 6 rail-target validation, 7 live fuse read of the VFE variables,
    /// 8 clean firmware refusal of a boot snapshot request.
    Snapshot(u8),
    /// The die temperature did not read in 1..=125 C.
    Temperature,
    /// Heap allocation for the rung table failed.
    Memory,
}

impl PlanRefusal {
    pub(crate) const fn code(self) -> u32 {
        match self {
            Self::Prom => 0x0401,
            Self::Tables(reason) => 0x0100 | reason as u32,
            Self::Readiness(reason) => 0x0200 | reason as u32,
            Self::Snapshot(reason) => 0x0300 | reason as u32,
            Self::Upload(reason) => 0x0600 | reason as u32,
            Self::Temperature => 0x0501,
            Self::Memory => 0x0502,
        }
    }
}

fn snapshot_refusal(error: SnapshotError) -> PlanRefusal {
    match error {
        SnapshotError::NotReady => PlanRefusal::Snapshot(1),
        SnapshotError::Reply(_) => PlanRefusal::Snapshot(2),
        SnapshotError::Refused { .. } => PlanRefusal::Snapshot(8),
        SnapshotError::Rail { .. } => PlanRefusal::Snapshot(3),
        SnapshotError::ClockReply { .. } => PlanRefusal::Snapshot(4),
        SnapshotError::Clock { .. } => PlanRefusal::Snapshot(5),
    }
}

/// The control inputs read from `GpuFacts` for one plan tick: the application clock request, the
/// active host power cap (`gp100_power_cap::active_cap`) and the RM activity epoch for idle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct PlanView {
    pub app_clock: AppClock,
    pub cap_mw: Option<u32>,
    pub activity_epoch: u32,
}

/// The rung table on the heap: the plan's four-clock points, ascending by GPC2CLK.
struct Rungs {
    slots: [[u32; 4]; MAX_RUNGS],
}

/// The signed P100 plan: the card's rung table, its rails, the boot point and the hold state.
pub(crate) struct Plan {
    state: PlanState,
    card: PlanCard,
}

/// `idle_engines`: the device info has not been read yet.
const IDLE_ENGINES_UNREAD: u16 = u16::MAX;

/// The state of one plan: the heap rung table, the hold state, the power-cap enable, the
/// derived-rail opt-in, the board-power poll freshness and the idle look/idle-drop state.
struct PlanState {
    rungs: Heap<Rungs>,
    rung_count: u8,
    hold: Hold,
    pwr_cap: bool,
    reading_fresh: bool,
    rails_plan: bool,
    idle_after_ms: u64,
    /// The engine mask from `NV_PTOP_DEVICE_INFO` (`IDLE_ENGINES_UNREAD` before the first look;
    /// 0: no engine found or the table could not be read, so idle never engages).
    idle_engines: u16,
    activity: gp100_idle::ActivityWatch,
}

/// The card-side data of one plan: the parsed tables, rails and boot point used to build the
/// guarded move path.
struct PlanCard {
    clock_plan: ClockPlan,
    gpc_program: ClockProgram,
    voltage: Heap<VoltageTables>,
    rails: Rails,
    boot: Boot,
}

impl PlanState {
    fn reading_fresh(&self) -> bool {
        self.reading_fresh
    }

    fn status(&self, session_distrusted: bool, transport_ready: bool) -> RuntimeStatus {
        let guard_trip = self.hold.guard_trip();
        RuntimeStatus {
            enabled: true,
            ready: !session_distrusted && transport_ready && !guard_trip,
            pwr_cap: self.pwr_cap,
            reading_fresh: self.reading_fresh,
            guard_trip,
            distrusted: session_distrusted,
            held_rung: self.hold.held(),
            target_rung: self.hold.target(),
            governor_ceiling: self.hold.ceiling(),
        }
    }

    /// One hold tick: updates the poll freshness, refuses without a request when the session or
    /// retained transport is not ready, then feeds the hold (the governor only on a poll tick,
    /// the thermal ceiling every tick, the idle state when opted in) and runs at most one checked
    /// move over `path`. `temperature_c` is None for an invalid/PRI temperature read; `work` is
    /// the caller's engine/activity look.
    #[inline(never)]
    fn tick(
        &mut self,
        view: PlanView,
        poll: Option<Option<u32>>,
        now_ns: u64,
        temperature_c: Option<u32>,
        work: bool,
        allow_move: bool,
        session_failed: bool,
        transport_ready: bool,
        path: &mut impl MovePath,
    ) -> HoldDecision {
        if let Some(reading) = poll {
            self.reading_fresh = reading.is_some();
        }
        if session_failed || !transport_ready {
            if session_failed {
                self.hold.trip();
            }
            return HoldDecision {
                governor: None,
                move_from: gp100_plan::NO_RUNG,
                move_to: gp100_plan::NO_RUNG,
                move_outcome: 0,
                target: self.hold.target(),
                ceiling: self.hold.ceiling(),
                thermal: None,
                idle: None,
            };
        }
        let count = usize::from(self.rung_count);
        self.hold.allow_above_boot(self.rails_plan);
        let input = HoldInput {
            app_clock: view.app_clock,
            cap_mw: view.cap_mw,
            reading_mw: poll.flatten(),
            feed_governor: poll.is_some(),
            temperature_c,
            work,
            allow_move,
            now_ms: now_ns / 1_000_000,
        };
        self.hold
            .tick(&self.rungs.as_ref().slots[..count], input, path)
    }

    /// Restores the session's boot point through the guarded move path and verifies it.
    fn restore(&mut self, path: &mut impl MovePath) -> Restore {
        self.hold.restore(path)
    }
}

impl Plan {
    /// Parses the card's VBIOS tables (the large tables on heap storage), optionally runs the
    /// guarded board-table upload experiment (`volt_upload`, module parameter
    /// `gp100_volt_upload=1`), checks the guarded move readiness (`TableSetup::Required`; refused
    /// while no guarded upload loaded the prerequisites, before any RPC), reads the boot point
    /// through the read-only post-start handle and validates it against the card's own
    /// voltage/VFE tables. The default path sends no write.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    pub(crate) fn new<H: Host>(
        rom: &[u8],
        session: &mut Session,
        transport: &mut Transport,
        host: &mut H,
        temperature: Temperature,
        pwr_cap: bool,
        reading_fresh: bool,
        rails_plan: bool,
        idle_after_ms: u64,
        volt_upload: bool,
    ) -> Result<Heap<Self>, PlanRefusal> {
        let gp100rom = Gp100Rom::new(rom).map_err(|_| PlanRefusal::Tables(1))?;
        // SAFETY: `ClockTables`, `Pstates` and `VoltageTables` hold integer fields (the `bool`
        // in `ClockProgram` is in a fixed array, where all-zero is `false`) and `Option`s of
        // plain integer records with no niche, so the all-zero bit pattern is a valid blank
        // table that `parse_into` fills in place.
        let mut clocks = (unsafe { Heap::<ClockTables>::zeroed() }).ok_or(PlanRefusal::Memory)?;
        clocks
            .get()
            .parse_into(&gp100rom)
            .map_err(|_| PlanRefusal::Tables(1))?;
        let mut pstates = (unsafe { Heap::<Pstates>::zeroed() }).ok_or(PlanRefusal::Memory)?;
        pstates
            .get()
            .parse_into(&gp100rom)
            .map_err(|_| PlanRefusal::Tables(1))?;
        let mut voltage =
            (unsafe { Heap::<VoltageTables>::zeroed() }).ok_or(PlanRefusal::Memory)?;
        voltage
            .get()
            .parse_into(&gp100rom)
            .map_err(|_| PlanRefusal::Tables(1))?;
        let thermal = Thermal::from_rom(&gp100rom).map_err(|_| PlanRefusal::Tables(1))?;
        let vfe = Vfe::from_rom(&gp100rom, &thermal).map_err(|_| PlanRefusal::Tables(1))?;
        let clock_plan = plan_from_parsed(clocks.get(), pstates.get(), voltage.as_ref(), &vfe)
            .map_err(|refusal| match refusal {
                TableRefusal::Vbios(_) => PlanRefusal::Tables(1),
                TableRefusal::ClockPlan(_) => PlanRefusal::Tables(2),
                TableRefusal::VoltageDevice(_) => PlanRefusal::Tables(3),
            })?;
        let readiness_refusal = |refusal| {
            PlanRefusal::Readiness(match refusal {
                NotReady::SignedSession => 1,
                NotReady::Transport => 2,
                NotReady::Tables(_) => 3,
                NotReady::TableEncoders => 4,
            })
        };
        let mut uploaded = false;
        if volt_upload {
            // Refuse a missing session or unready transport before trying the write handle,
            // keeping the existing readiness refusal codes.
            gp100_clock_move::readiness_parts_uploaded(
                session,
                transport,
                TableSetup::None,
                false,
            )
            .map_err(readiness_refusal)?;
            let gpio = gp100_voltage::gpio_voltage(&gp100rom)
                .map_err(|_| PlanRefusal::Tables(1))?;
            let base_clocks =
                BaseClocks::from_rom(&gp100rom, pstates.get())
                    .map_err(|_| PlanRefusal::Tables(1))?;
            let tables = Gp100TableRefs {
                gpio: &gpio,
                voltage: voltage.get(),
                clocks: clocks.get(),
                pstates: pstates.get(),
                base_clocks: &base_clocks,
                thermal: &thermal,
                vfe: &vfe,
            };
            let Some(mut buffer) = HeapBuf::alloc(gp100_pmu_volt_upload::BUFFER_BYTES) else {
                let error = UploadError::Buffer {
                    stock: 0,
                    need: gp100_pmu_volt_upload::BUFFER_BYTES,
                    got: 0,
                };
                host.note(NOTE_GP100_PLAN_UPLOAD, error.note());
                return Err(PlanRefusal::Upload(error.code()));
            };
            match gp100_pmu_volt_upload::upload_volt_tables(
                session,
                transport,
                host,
                rom,
                &tables,
                buffer.as_mut_slice(),
            ) {
                Ok(()) => {
                    uploaded = true;
                    host.note(NOTE_GP100_PLAN_UPLOAD, 0);
                }
                Err(error) => {
                    host.note(NOTE_GP100_PLAN_UPLOAD, error.note());
                    return Err(PlanRefusal::Upload(error.code()));
                }
            }
        }
        gp100_clock_move::readiness_parts_uploaded(
            session,
            transport,
            TableSetup::Required,
            uploaded,
        )
        .map_err(readiness_refusal)?;
        // SAFETY: all-zero is a valid `Rungs` (integer arrays only).
        let mut rungs = unsafe { Heap::<Rungs>::zeroed() }.ok_or(PlanRefusal::Memory)?;
        let count = fill_rungs(&clock_plan, &mut rungs.get().slots);
        if count == 0 || count > MAX_RUNGS {
            return Err(PlanRefusal::Tables(4));
        }
        let rails =
            Rails::new(voltage.as_ref(), [u32::MAX; RAILS]).ok_or(PlanRefusal::Tables(3))?;
        let snapshot = read_boot_snapshot(session, transport, host)
            .map_err(snapshot_refusal)?;
        let boot = boot_from_snapshot(&clock_plan, &rails, snapshot)
            .map_err(snapshot_refusal)?;
        let boot_target = Target {
            gpc2_khz: boot.point().clocks_khz()[0],
            rails_uv: boot.point().rails_uv(),
        };
        // An enabled plan validates against the card's live fuses only. The reads are the
        // proven GP100 fuse value registers (read once each by `read_live_fuses_into`); any
        // refusal fails closed and the VBIOS defaults are never substituted.
        let mut fuses = [None; MAX_VARIABLES];
        read_live_fuses_into(&vfe, |register| host.read32(register), &mut fuses)
            .map_err(|_| PlanRefusal::Snapshot(7))?;
        let validated = gp100_rail_target::validate_point_raw(
            &clock_plan,
            &vfe,
            voltage.as_ref(),
            &rails,
            temperature,
            &fuses,
            boot_target,
        )
        .map_err(|_| PlanRefusal::Snapshot(6))?;
        if validated != *boot.point() {
            return Err(PlanRefusal::Snapshot(6));
        }
        let mut hold = Hold::new(
            &rungs.as_ref().slots[..count],
            boot.point().clocks_khz(),
            boot.point().rails_uv(),
        )
        .ok_or(PlanRefusal::Tables(4))?;
        hold.enable_idle(idle_after_ms);
        // SAFETY: `MaybeUninit` takes any bit pattern.
        let mut slot =
            (unsafe { Heap::<MaybeUninit<Plan>>::zeroed() }).ok_or(PlanRefusal::Memory)?;
        let plan = slot.get().as_mut_ptr();
        // SAFETY: every field is written once into the owned heap slot before it is handed out
        // as a `Plan`; each write either moves a heap owner or copies a plain `Copy` value.
        unsafe {
            core::ptr::addr_of_mut!((*plan).state.rungs).write(rungs);
            core::ptr::addr_of_mut!((*plan).state.rung_count).write(count as u8);
            core::ptr::addr_of_mut!((*plan).state.hold).write(hold);
            core::ptr::addr_of_mut!((*plan).state.pwr_cap).write(pwr_cap);
            core::ptr::addr_of_mut!((*plan).state.reading_fresh).write(reading_fresh);
            core::ptr::addr_of_mut!((*plan).state.rails_plan).write(rails_plan);
            core::ptr::addr_of_mut!((*plan).state.idle_after_ms).write(idle_after_ms);
            core::ptr::addr_of_mut!((*plan).state.idle_engines).write(IDLE_ENGINES_UNREAD);
            core::ptr::addr_of_mut!((*plan).state.activity).write(gp100_idle::ActivityWatch::NEW);
            core::ptr::addr_of_mut!((*plan).card.clock_plan).write(clock_plan);
            core::ptr::addr_of_mut!((*plan).card.gpc_program).write(*clock_plan.gpc_program());
            core::ptr::addr_of_mut!((*plan).card.voltage).write(voltage);
            core::ptr::addr_of_mut!((*plan).card.rails).write(rails);
            core::ptr::addr_of_mut!((*plan).card.boot).write(boot);
        }
        // SAFETY: the slot was just fully initialized as a `Plan` and its ownership moved here.
        let raw = slot.into_raw().cast::<Plan>();
        match unsafe { Heap::from_raw(raw) } {
            Some(plan) => Ok(plan),
            None => Err(PlanRefusal::Memory),
        }
    }

    pub(crate) fn pwr_cap(&self) -> bool {
        self.state.pwr_cap
    }

    pub(crate) fn reading_fresh(&self) -> bool {
        self.state.reading_fresh()
    }

    pub(crate) fn status(&self, session_distrusted: bool, transport_ready: bool) -> RuntimeStatus {
        self.state.status(session_distrusted, transport_ready)
    }

    /// Marks the plan stopped after a session/guard failure found outside a move.
    pub(crate) fn trip(&mut self) {
        self.state.hold.trip();
    }

    /// One hold tick: feeds the governor only on a poll tick (`poll: Some(Some(mw))` for a fresh
    /// reading, `Some(None)` for retry/stopped/no poll; `None` on a non-poll tick), selects the
    /// target rung and runs at most one checked move when the target differs from the rung held.
    #[inline(never)]
    pub(crate) fn tick<H: Host>(
        &mut self,
        rom: &[u8],
        session: &mut Session,
        transport: &mut Transport,
        host: &mut H,
        view: PlanView,
        poll: Option<Option<u32>>,
        now_ns: u64,
        temperature: Option<Temperature>,
    ) -> HoldDecision {
        let Plan { state, card } = self;
        let failed = session_failed(session);
        let transport_ready = gp100_clock_move::transport_ready(transport);
        let temperature_c = temperature.map(|temperature| temperature.celsius() as u32);
        let work = if !failed && transport_ready && state.idle_after_ms > 0 {
            idle_look(state, host, view.activity_epoch)
        } else {
            true
        };
        let allow_move = temperature.is_some();
        let mut path = CardPath {
            session,
            transport,
            host,
            rom,
            clock_plan: card.clock_plan,
            gpc_program: &card.gpc_program,
            voltage: card.voltage.as_ref(),
            rails: card.rails,
            boot: card.boot,
            rails_plan: state.rails_plan,
            temperature,
        };
        state.tick(
            view,
            poll,
            now_ns,
            temperature_c,
            work,
            allow_move,
            failed,
            transport_ready,
            &mut path,
        )
    }

    /// Restores the session's boot point through the guarded move path and verifies it.
    #[inline(never)]
    pub(crate) fn restore<H: Host>(
        &mut self,
        rom: &[u8],
        session: &mut Session,
        transport: &mut Transport,
        host: &mut H,
    ) -> Restore {
        let Plan { state, card } = self;
        let mut path = CardPath {
            session,
            transport,
            host,
            rom,
            clock_plan: card.clock_plan,
            gpc_program: &card.gpc_program,
            voltage: card.voltage.as_ref(),
            rails: card.rails,
            boot: card.boot,
            rails_plan: state.rails_plan,
            temperature: None,
        };
        state.restore(&mut path)
    }

    /// A plan for kernel tests without a signed start: the state is real, while the card-side
    /// tables are blank and valid all-zero values that the unstarted test session refuses before
    /// reading.
    #[cfg(test)]
    fn from_test_state(state: PlanState) -> Option<Heap<Self>> {
        let card = PlanCard {
            // SAFETY: `ClockPlan` holds integer fields only, so all-zero is a valid value.
            clock_plan: unsafe { core::mem::zeroed() },
            // SAFETY: `ClockProgram` holds integer fields only, so all-zero is a valid value.
            gpc_program: unsafe { core::mem::zeroed() },
            // SAFETY: all-zero is a valid blank `VoltageTables` (integer fields and `None`
            // devices, the same blank value `Plan::new` parses into).
            voltage: unsafe { Heap::<VoltageTables>::zeroed() }?,
            // SAFETY: `Rails` holds integer voltage device fields only.
            rails: unsafe { core::mem::zeroed() },
            // SAFETY: `Boot` holds integer clock and rail arrays only.
            boot: unsafe { core::mem::zeroed() },
        };
        // SAFETY: `MaybeUninit` takes any bit pattern.
        let mut slot = unsafe { Heap::<MaybeUninit<Plan>>::zeroed() }?;
        let plan = slot.get().as_mut_ptr();
        // SAFETY: both fields are written once into the owned heap slot before it is handed out.
        unsafe {
            core::ptr::addr_of_mut!((*plan).state).write(state);
            core::ptr::addr_of_mut!((*plan).card).write(card);
        }
        // SAFETY: the slot was just fully initialized as a `Plan` and its ownership moved here.
        let raw = slot.into_raw().cast::<Plan>();
        unsafe { Heap::from_raw(raw) }
    }
}

/// The guarded move path over one signed session: `move_card` holds the measured boot rail
/// voltages and validates the target against the card's own tables; `restore_card_boot` returns
/// the card to the session's boot point.
struct CardPath<'a, H: Host> {
    session: &'a mut Session,
    transport: &'a mut Transport,
    host: &'a mut H,
    rom: &'a [u8],
    clock_plan: ClockPlan,
    gpc_program: &'a ClockProgram,
    voltage: &'a VoltageTables,
    rails: Rails,
    boot: Boot,
    rails_plan: bool,
    temperature: Option<Temperature>,
}

/// One read-only idle look with `gp100_idle_s` set: the engine mask from
/// `NV_PTOP_DEVICE_INFO` once, then `NV_PGRAPH_STATUS` (`0x400700`), the GR activity-pending
/// word (`0x40060c`) and the `NV_PFIFO_ENGINE_STATUS` of every engine, plus a change in the RM
/// activity epoch. An unreadable table, a failed/PRI/all-ones GR read, bit 0 set in either GR
/// word, no engine found, any busy/switching/unreadable engine or a changed epoch counts as
/// work, so the card never drops to rung 0 on an unknown signal. No write is sent.
#[inline(never)]
fn idle_look<H: Host>(state: &mut PlanState, host: &mut H, activity_epoch: u32) -> bool {
    if state.idle_engines == IDLE_ENGINES_UNREAD {
        let mut mask = 0u16;
        let mut failed = false;
        for index in 0..gp100_idle::DEVICE_INFO_WORDS {
            let offset = gp100_idle::DEVICE_INFO + 4 * index;
            match host.read32(offset) {
                Ok(word) => {
                    if let Some(id) = gp100_idle::engine_id(word) {
                        mask |= 1 << id;
                    }
                }
                Err(_) => {
                    failed = true;
                    break;
                }
            }
        }
        state.idle_engines = if failed { 0 } else { mask };
    }
    let mask = state.idle_engines;
    if mask == 0 {
        return true;
    }
    // Read 0x400700 first so that ENGINE_STATUS is up to date. A failed read, a PRI fault
    // word or all ones, or bit 0 set counts as work: unknown is never idle.
    match host.read32(gp100_idle::GR_STATUS) {
        Ok(word) if !gp100_idle::not_a_value(word) && word & gp100_idle::GR_BUSY == 0 => {}
        _ => return true,
    }
    let gr = host.read32(gp100_idle::GR_ACTIVITY_PENDING).ok();
    let seen = gp100_idle::look(gr, mask, |id| {
        let offset = gp100_idle::ENGINE_STATUS + gp100_idle::ENGINE_STATUS_STRIDE * id;
        host.read32(offset).ok()
    });
    let started = state.activity.sample(activity_epoch);
    !seen.idle() || started
}

fn session_failed(session: &Session) -> bool {
    session.distrusted()
        || session.unreadable()
        || session.voltage_changed()
        || !session.pmu_runs()
}

impl<H: Host> MovePath for CardPath<'_, H> {
    #[inline(never)]
    fn move_to(&mut self, _rung: usize, gpc2_khz: u32, rails_uv: [u32; 2]) -> MoveOutcome {
        let Some(temperature) = self.temperature else {
            return MoveOutcome::Refused;
        };
        // SAFETY: a byte array has a valid all-zero bit pattern; the allocator returns zeroed
        // memory and the message builders zero it again before each request.
        let Some(mut message) = (unsafe { Heap::<[u8; MESSAGE_BYTES]>::zeroed() }) else {
            return MoveOutcome::Refused;
        };
        let Ok(gp100rom) = Gp100Rom::new(self.rom) else {
            return MoveOutcome::Refused;
        };
        let Ok(thermal) = Thermal::from_rom(&gp100rom) else {
            return MoveOutcome::Refused;
        };
        let Ok(vfe) = Vfe::from_rom(&gp100rom, &thermal) else {
            return MoveOutcome::Refused;
        };
        let mut fuses = [None; MAX_VARIABLES];
        if read_live_fuses_into(&vfe, |register| self.host.read32(register), &mut fuses).is_err() {
            // Fail closed: no move, and never fall back to the VBIOS defaults.
            self.host.note(NOTE_GP100_PLAN_MOVE, 0xfd00_0002);
            return MoveOutcome::Refused;
        }
        let target = if self.rails_plan {
            // Opt-in derived rails (`gp100_plan_rails`): prove the card's GPC program
            // and derive the validated target rails for this rung at the live
            // temperature/fuses. Any refusal fails closed; the boot rails are never a
            // fallback here.
            match derive_rung_target(
                &self.clock_plan,
                &vfe,
                self.voltage,
                &self.rails,
                temperature,
                &fuses,
                self.gpc_program,
                gpc2_khz,
            ) {
                Ok(target) => target,
                Err(_) => {
                    self.host.note(NOTE_GP100_PLAN_MOVE, 0xfe00_0002);
                    return MoveOutcome::Refused;
                }
            }
        } else {
            Target { gpc2_khz, rails_uv }
        };
        match move_card_fused(
            self.session,
            self.transport,
            self.host,
            &self.clock_plan,
            self.voltage,
            &vfe,
            &self.rails,
            temperature,
            &fuses,
            target,
            message.get(),
        ) {
            Ok(position) => {
                let moved = match position {
                    Position::Target => true,
                    Position::Boot => false,
                    Position::Unknown => return MoveOutcome::GuardTrip,
                };
                if session_failed(self.session) {
                    MoveOutcome::GuardTrip
                } else if moved {
                    MoveOutcome::Moved
                } else {
                    MoveOutcome::Refused
                }
            }
            Err(_) => {
                if session_failed(self.session) {
                    MoveOutcome::GuardTrip
                } else {
                    MoveOutcome::Refused
                }
            }
        }
    }

    #[inline(never)]
    fn restore_boot(&mut self) -> Restore {
        // SAFETY: a byte array has a valid all-zero bit pattern; the allocator returns zeroed
        // memory and the message builders zero it again before each request.
        let Some(mut message) = (unsafe { Heap::<[u8; MESSAGE_BYTES]>::zeroed() }) else {
            return Restore::NotReady;
        };
        restore_card_boot_parts(
            self.session,
            self.transport,
            self.host,
            &self.clock_plan,
            &self.rails,
            &self.boot,
            message.get(),
            Arrival::PLAN,
        )
    }
}

/// The lower real register of the indexed P100 die temperature sensor (`0x20460`), in 1..=125 C.
pub(crate) fn read_temperature(guard: &mut LockedGpuRegisters) -> Option<Temperature> {
    let raw = guard
        .read(temperature_register(Some(DieSensor::Indexed)))
        .ok()?;
    Temperature::from_sensor_word(raw).ok()
}

/// The heap ROM copy of the P100 VBIOS, or `None` when a word did not read cleanly. Every word
/// that read cleanly is copied as is: a real P100 image has `0xffff_ffff` padding words and
/// `0xbad0_xxxx` table data words, so no readback value is filtered. The caller holds the RM API
/// lock and the register lock (`start_gp100_plan` keeps the copy under the register guard so no
/// PRAMIN window move or register user overlaps it).
#[inline(never)]
pub(crate) unsafe fn copy_prom(pci: *mut core::ffi::c_void) -> Option<HeapBuf> {
    let mut buffer = HeapBuf::alloc(PLAN_PROM_BYTES)?;
    let base = 0x30_0000u64;
    let bytes = buffer.as_mut_slice();
    for (index, chunk) in bytes.chunks_exact_mut(4).enumerate() {
        let mut word = 0u32;
        // SAFETY: `pci` is the caller's live adapter token and `word` is a live local.
        if unsafe { nv_rs_pci_read32(pci, base + 4 * index as u64, &mut word) } != 0 {
            return None;
        }
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    Some(buffer)
}

unsafe extern "C" {
    fn nv_rs_pci_read32(pci: *mut core::ffi::c_void, offset: u64, value: *mut u32) -> i32;
}

#[cfg(test)]
#[path = "gp100_plan_tests.rs"]
pub(crate) mod tests;
