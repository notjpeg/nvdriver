// SPDX-License-Identifier: LicenseRef-MITNC-1.1
//! The guarded P100 clock/voltage move path over the retained post-start PMU session.
//!
//! This is the bridge between the pure message builders of [`gp100_operating_point`], the pure
//! target validation of [`gp100_rail_target`] and the guarded write handle of
//! [`gp100_secure_boot::Session::post_start_write`]. It sends only the exact allowlisted `VOLT`
//! and `CLK` RPCs of one reversible move; it uploads no board table, writes no host register and
//! fabricates no bytes.
//!
//! One move:
//! - refuses before any RPC unless the signed session, the retained transport and the card's own
//!   parsed tables are ready ([`readiness`]);
//! - validates the requested point with [`gp100_rail_target::validate`] before any RPC;
//! - reads the boot snapshot (both rails through `VOLT_RAIL_GET_VOLTAGE` and the four report
//!   clocks through `CLK_MEASURE`, polled in bounded rounds until each domain is steady) through
//!   a read-only handle, and maps the measured clocks onto the card's plan point they match;
//! - builds the [`VoltageGuard`] window from the boot and target rails only, opens the guarded
//!   write handle and runs [`gp100_operating_point::move_reversible`] through
//!   [`PostStartFirmware`]: voltage first on a rise, clocks first on a fall, and one verified
//!   restore in the reverse order after a forward failure;
//! - verifies all four clocks and both rails of the resulting point, and restores the boot
//!   snapshot once if that verification fails;
//! - sends no request after a failure or distrust: the guarded session shuts its transport down
//!   and refuses every later call, so a restore after such a failure gets no RPC either.
//!
//! Teardown: a move that reached the target returns a [`MoveResult`] holding the boot snapshot.
//! The caller restores the boot point with [`MoveResult::restore_boot`] (or
//! [`restore_card_boot`] after several moves) and checks [`MoveResult::may_stop`] before it shuts
//! the transport down and calls [`gp100_secure_boot::stop`]; while `may_stop` is false the
//! transport and session stay alive and the PMU is not stopped. The kernel plan (`gp100_plan`
//! on: `2` auto on exact `10de:15f8` by default, or `1` force) is the caller: it runs one checked
//! move per hold tick and restores the
//! session's boot point at teardown. Its moves and restores use the bounded arrival watch
//! [`Arrival::PLAN`] (4.5 s each, about 9 s at worst for a failed move and its restore while the
//! RM API lock and register mutex are held, instead of 16 s with the full 8 s watch); the
//! guarded session checks the rail window on every request and readback meanwhile.
//!
//! Readiness is never claimed for a caller that needs the board tables uploaded
//! before a move unless the guarded upload experiment already returned success,
//! and the default [`readiness`] refuses [`TableSetup::Required`] with
//! [`NotReady::TableEncoders`]. The signed P100 start leaves only the PMU firmware and the
//! graphics bootstraps running: the stock `VOLT`/`CLK` board-object SETs and
//! `VOLT_LOAD`/`CLK_LOAD` requests ([`TableSetup::Required`]) have not run, so a direct
//! `VOLT_RAIL_GET_VOLTAGE` or `CLK_MEASURE` is not served there. The kernel plan therefore asks
//! for `TableSetup::Required`; [`readiness_parts_uploaded`] lets that readiness pass only when
//! the guarded opt-in P100 board-table upload experiment already returned success
//! (`gp100_volt_upload=1`). `TableSetup::None` is for a PMU whose board tables another path
//! already loaded.

use super::{
    gp100_clock_plan::{ClockPlan, Refused as ClockPlanRefused, CLOCKS},
    gp100_clock_tables::ClockTables,
    gp100_operating_point::{
        self, build_clk_measure_rpc, parse_clk_measure_reply, restore_boot as restore_point,
        Arrival, Error as MoveError, Firmware, Outcome, Point, Rails, MEASURE_GAP_MS,
        MESSAGE_BYTES, RAILS,
    },
    gp100_perf_tables::{Pstates, Vfe, MAX_VARIABLES},
    gp100_rail_target::{self, FusePolicy, Refusal as TargetRefusal, Target, Temperature},
    gp100_secure_boot::{Host, PostStart, Session, VoltageGuard},
    gp100_vbios_tables::{Error as VbiosError, Gp100Rom, Gp100Tables, Table},
    gp100_voltage::{VoltageTables, DOMAIN_LOGIC, DOMAIN_SRAM},
    pmu_fbq::Transport,
    pmu_volt::{
        build_volt_rail_get_voltage_rpc, parse_volt_rail_get_voltage_reply,
        FUNC_VOLT_RAIL_GET_VOLTAGE,
    },
};
use nv_rs_abi::NvStatus;

/// Consecutive steady `CLK_MEASURE` readings a boot-snapshot domain needs before it is used.
pub const BOOT_STEADY: u32 = 14;
/// Bounded boot-snapshot polling rounds (8 s at [`MEASURE_GAP_MS`], matching stock's measurement
/// watch).
pub const BOOT_ROUNDS: u32 = 80;

/// The card's own VBIOS tables parsed for a move: the clock plan, the voltage tables and the VFE
/// table.
pub struct CardTables<'a> {
    plan: ClockPlan,
    voltage: VoltageTables,
    vfe: Vfe<'a>,
}

/// Why the card's tables did not give what a move needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableRefusal {
    /// A VBIOS table failed to parse or cross-check ([`Gp100Tables::from_rom`]).
    Vbios(VbiosError),
    /// The clock plan refused the parsed clock and P-state tables.
    ClockPlan(ClockPlanRefused),
    /// The voltage tables name no device for this rail (`DOMAIN_LOGIC` or `DOMAIN_SRAM`).
    VoltageDevice(u8),
}

impl<'a> CardTables<'a> {
    /// Parses and cross-checks the card's VBIOS tables. No register, PMU message or table upload
    /// happens here.
    pub fn from_rom(rom: &Gp100Rom<'a>) -> Result<Self, TableRefusal> {
        let tables = Gp100Tables::from_rom(rom).map_err(TableRefusal::Vbios)?;
        let plan = ClockPlan::from_tables(&tables.clocks, &tables.pstates)
            .map_err(TableRefusal::ClockPlan)?;
        for domain in [DOMAIN_LOGIC, DOMAIN_SRAM] {
            if tables.voltage.device_for_domain(domain).is_none() {
                return Err(TableRefusal::VoltageDevice(domain));
            }
        }
        Ok(Self {
            plan,
            voltage: tables.voltage,
            vfe: tables.vfe,
        })
    }

    pub fn plan(&self) -> &ClockPlan {
        &self.plan
    }

    pub fn voltage(&self) -> &VoltageTables {
        &self.voltage
    }

    pub fn vfe(&self) -> &Vfe<'a> {
        &self.vfe
    }
}

/// Whether the caller needs the VOLT/THERM/CLK board tables uploaded before a move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableSetup {
    /// No board-table upload is needed: the allowlisted `VOLT` and `CLK` RPCs of a move suffice.
    None,
    /// The caller needs the VOLT/THERM/CLK board tables uploaded before the move. Default
    /// readiness refuses this; [`readiness_parts_uploaded`] admits it only after the guarded
    /// upload experiment already returned success.
    Required,
}

/// Why the guarded move path is not ready.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NotReady {
    /// No signed start is in effect: the session has not reached its layout, the PMU firmware
    /// does not run, or the session is distrusted or unreadable.
    SignedSession,
    /// The retained post-start transport is not ready, has failed, has a halted Falcon or holds
    /// an irregular or refused message.
    Transport,
    /// The card's own VBIOS tables did not give the clock plan, voltage and VFE tables.
    Tables(TableRefusal),
    /// The caller needs the board tables uploaded before a move, and the default readiness
    /// refuses that without a successful guarded upload.
    TableEncoders,
}

/// Whether the retained post-start transport is ready for a move or a read: ready, not failed, no
/// PMU Falcon halt, and no irregular or rejected message.
pub fn transport_ready(transport: &Transport) -> bool {
    transport.is_ready()
        && !transport.has_failed()
        && !transport.is_falcon_halted()
        && transport.irregular_messages == 0
        && transport.rejected_messages == 0
}

/// Whether a guarded move may run: a running signed session, its retained transport ready and the
/// card's own tables parsed. The session and transport checks are those
/// [`Session::post_start_write`] makes. `tables` is the result of [`CardTables::from_rom`]. A
/// caller that needs the board tables uploaded first ([`TableSetup::Required`]) is refused here
/// without the guarded upload path; see [`readiness_parts_uploaded`].
/// Checks the signed session and retained transport without a table object.
fn session_transport_ready(session: &Session, transport: &Transport) -> Result<(), NotReady> {
    let signed = session.needs_stop()
        && session.pmu_runs()
        && !session.distrusted()
        && !session.unreadable()
        && session.surface().is_some()
        && session.baseline_voltage().is_some();
    if !signed {
        return Err(NotReady::SignedSession);
    }
    if !transport_ready(transport) {
        return Err(NotReady::Transport);
    }
    Ok(())
}

fn check_setup(setup: TableSetup) -> Result<(), NotReady> {
    if setup == TableSetup::Required {
        return Err(NotReady::TableEncoders);
    }
    Ok(())
}

pub fn readiness(
    session: &Session,
    transport: &Transport,
    tables: Result<&CardTables<'_>, TableRefusal>,
    setup: TableSetup,
) -> Result<(), NotReady> {
    session_transport_ready(session, transport)?;
    if let Err(refusal) = tables {
        return Err(NotReady::Tables(refusal));
    }
    check_setup(setup)
}

/// [`readiness`] for a caller that parsed the card's tables itself (for example on the heap).
pub fn readiness_parts(
    session: &Session,
    transport: &Transport,
    setup: TableSetup,
) -> Result<(), NotReady> {
    readiness_parts_uploaded(session, transport, setup, false)
}

/// [`readiness_parts`] for the opt-in P100 board-table upload experiment: `uploaded` is true
/// only after the guarded upload returned success. With `uploaded` false the default refusal of
/// [`TableSetup::Required`] is unchanged; with `uploaded` true that setup is allowed to proceed
/// to its reads while the session and retained transport are still checked to be ready.
pub fn readiness_parts_uploaded(
    session: &Session,
    transport: &Transport,
    setup: TableSetup,
    uploaded: bool,
) -> Result<(), NotReady> {
    session_transport_ready(session, transport)?;
    if uploaded {
        return Ok(());
    }
    check_setup(setup)
}

/// Cross-checks already parsed P100 tables and builds the clock plan as [`CardTables::from_rom`]
/// does. Large tables may be parsed into heap storage before this call.
pub fn plan_from_parsed(
    clocks: &ClockTables,
    pstates: &Pstates,
    voltage: &super::gp100_voltage::VoltageTables,
    vfe: &Vfe<'_>,
) -> Result<ClockPlan, TableRefusal> {
    vfe.check_references(Table::VoltRail, voltage.rail_vfe_equations())
        .map_err(TableRefusal::Vbios)?;
    vfe.check_references(Table::VoltPolicy, voltage.policy_vfe_equations())
        .map_err(TableRefusal::Vbios)?;
    vfe.check_references(Table::ClockPrograms, clocks.programs.vfe_equations())
        .map_err(TableRefusal::Vbios)?;
    vfe.check_references(Table::Fll, clocks.flls.vfe_equations())
        .map_err(TableRefusal::Vbios)?;
    let plan = ClockPlan::from_tables(clocks, pstates).map_err(TableRefusal::ClockPlan)?;
    for domain in [
        super::gp100_voltage::DOMAIN_LOGIC,
        super::gp100_voltage::DOMAIN_SRAM,
    ] {
        if voltage.device_for_domain(domain).is_none() {
            return Err(TableRefusal::VoltageDevice(domain));
        }
    }
    Ok(plan)
}

/// The [`Firmware`] of one guarded write handle. Every message goes through [`PostStart::call`],
/// so the exact write allowlist and the [`VoltageGuard`] check each request and its rail
/// readbacks; a failure leaves the session failed and accepts no further request.
pub struct PostStartFirmware<'p, 'a, 't, H: Host> {
    post: &'p mut PostStart<'a, 't>,
    host: &'p mut H,
}

impl<'p, 'a, 't, H: Host> PostStartFirmware<'p, 'a, 't, H> {
    pub fn new(post: &'p mut PostStart<'a, 't>, host: &'p mut H) -> Self {
        Self { post, host }
    }
}

impl<H: Host> Firmware for PostStartFirmware<'_, '_, '_, H> {
    #[inline(never)]
    fn call(&mut self, message: &mut [u8]) -> bool {
        self.post.call(&mut *self.host, message, 0).is_ok()
    }

    fn wait(&mut self) {
        self.host.delay_us(MEASURE_GAP_MS * 1000);
    }
}

/// What a boot snapshot request asked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootRequest {
    Rail(u8),
    Clock(usize),
}

/// What the PMU read back before any write: the two rails and the four report clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootSnapshot {
    /// The rail voltages in µV, in the order of the firmware's rail numbers (LOGIC, SRAM).
    pub rails_uv: [u32; RAILS],
    /// The measured report clocks in kHz, in the order of [`CLOCKS`].
    pub clocks_khz: [u32; CLOCKS.len()],
}

/// Why a boot snapshot could not be read or matched to the plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SnapshotError {
    /// The signed session or its retained transport was not ready; no request was sent.
    NotReady,
    /// The request did not answer cleanly. The session's post-start failure policy applies.
    Reply(BootRequest),
    /// The PMU answered with a clean reply that refused the request (a non-OK status or a
    /// nonzero firmware status byte). The frame was valid and the transport and session stay
    /// usable; no request follows in this snapshot.
    Refused {
        request: BootRequest,
        status: NvStatus,
        firmware: u8,
    },
    /// The rail reply was zero or a voltage the regulator cannot make.
    Rail { rail: u8, uv: u32 },
    /// The clock reply did not echo its domain, or the clock stayed zero or did not settle within
    /// [`BOOT_ROUNDS`] rounds.
    ClockReply { index: u8 },
    /// The measured clock did not match the plan point at the measured GPC clock.
    Clock {
        index: u8,
        measured_khz: u32,
        plan_khz: u32,
    },
}

/// The boot snapshot of one move and the on-grid [`Point`] a restore asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boot {
    snapshot: BootSnapshot,
    point: Point,
}

impl Boot {
    /// The rails and measured clocks read before any write.
    pub fn snapshot(&self) -> &BootSnapshot {
        &self.snapshot
    }

    /// The on-grid boot point: the plan point the measured clocks match, with the measured rail
    /// voltages.
    pub fn point(&self) -> &Point {
        &self.point
    }
}

/// Sends one read-only snapshot request and requires a clean reply. A transport, framing,
/// timeout or voltage failure marks the session through [`PostStart::call_reply`]; a clean
/// firmware refusal is returned as [`SnapshotError::Refused`] and leaves the session and
/// transport usable.
fn snapshot_reply<H: Host>(
    post: &mut PostStart<'_, '_>,
    host: &mut H,
    request: &mut [u8],
    which: BootRequest,
) -> Result<(), SnapshotError> {
    match post.call_reply(host, request, 0) {
        Ok((status, firmware)) if status == NvStatus::OK && firmware == 0 => Ok(()),
        Ok((status, firmware)) => Err(SnapshotError::Refused {
            request: which,
            status,
            firmware,
        }),
        Err(_) => Err(SnapshotError::Reply(which)),
    }
}

/// Waits [`MEASURE_GAP_MS`] of host time by yielding through [`Host::tick`], so the boot snapshot
/// does not busy-wait in the kernel while the PMU's clock measurement settles.
fn wait_measure_gap<H: Host>(host: &mut H) {
    let gap = u64::from(MEASURE_GAP_MS) * 1_000_000;
    let start = host.monotonic_ns();
    while host.monotonic_ns().wrapping_sub(start) < gap {
        host.tick();
    }
}

/// Whether a new clock reading is within the boot snapshot's 0.2 % steady band of the candidate.
fn boot_steady_within(candidate: u32, measured: u32) -> bool {
    candidate.abs_diff(measured) <= (candidate / 500).max(1)
}

/// Reads the boot snapshot through a read-only handle: both rails (`VOLT_RAIL_GET_VOLTAGE`), then
/// the four report clocks (`CLK_MEASURE`). The PMU's clock measurement can return zero for the
/// first seconds after the board tables load and then ramp, so the clocks are polled in bounded
/// rounds: each round reads every unfinished domain once, waits [`MEASURE_GAP_MS`] between rounds,
/// and requires [`BOOT_STEADY`] consecutive readings within 0.2 % before a domain is used. No write
/// is sent, and the read-only handle keeps the strict host voltage baseline on every request. The
/// first failed request stops the snapshot; a clean firmware refusal leaves the session usable,
/// while a transport, framing, timeout or voltage failure fails it closed as
/// [`PostStart::call_reply`] does. A domain that stays zero or never settles refuses with
/// [`SnapshotError::ClockReply`].
pub fn read_boot_snapshot<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
) -> Result<BootSnapshot, SnapshotError> {
    let mut post = session
        .post_start(transport)
        .map_err(|_| SnapshotError::NotReady)?;
    let mut rails_uv = [0u32; RAILS];
    for (rail, slot) in rails_uv.iter_mut().enumerate() {
        let rail = rail as u8;
        let mut request = build_volt_rail_get_voltage_rpc(rail);
        snapshot_reply(&mut post, host, &mut request, BootRequest::Rail(rail))?;
        let uv = parse_volt_rail_get_voltage_reply(&request);
        if uv == 0 {
            return Err(SnapshotError::Rail { rail, uv });
        }
        *slot = uv;
    }
    let mut clocks_khz = [0u32; CLOCKS.len()];
    let mut candidates = [0u32; CLOCKS.len()];
    let mut steady = [0u32; CLOCKS.len()];
    let mut done = [false; CLOCKS.len()];
    let mut rounds = 0;
    while rounds < BOOT_ROUNDS && !done.iter().all(|&done| done) {
        if rounds > 0 {
            wait_measure_gap(host);
        }
        for (index, domain) in CLOCKS.into_iter().enumerate() {
            if done[index] {
                continue;
            }
            let Some(mut request) = build_clk_measure_rpc(domain) else {
                return Err(SnapshotError::ClockReply { index: index as u8 });
            };
            snapshot_reply(&mut post, host, &mut request, BootRequest::Clock(index))?;
            let Some(khz) = parse_clk_measure_reply(&request, domain) else {
                return Err(SnapshotError::ClockReply { index: index as u8 });
            };
            if khz == 0 {
                candidates[index] = 0;
                steady[index] = 0;
                continue;
            }
            if candidates[index] != 0 && boot_steady_within(candidates[index], khz) {
                steady[index] += 1;
            } else {
                steady[index] = 1;
            }
            candidates[index] = khz;
            if steady[index] >= BOOT_STEADY {
                clocks_khz[index] = khz;
                done[index] = true;
            }
        }
        rounds += 1;
    }
    let Some(index) = done.iter().position(|&done| !done) else {
        return Ok(BootSnapshot {
            rails_uv,
            clocks_khz,
        });
    };
    Err(SnapshotError::ClockReply { index: index as u8 })
}

/// Builds the on-grid boot [`Point`] from a snapshot. The measured GPC clock selects the plan
/// point; every measured clock must match that point within the move's clock tolerance, and both
/// rails must be voltages the regulators can make.
pub fn boot_from_snapshot(
    plan: &ClockPlan,
    rails: &Rails,
    snapshot: BootSnapshot,
) -> Result<Boot, SnapshotError> {
    let point =
        Point::new(plan, snapshot.clocks_khz[0], rails, snapshot.rails_uv).map_err(|error| {
            match error {
                MoveError::Voltage(rail) => SnapshotError::Rail {
                    rail,
                    uv: snapshot.rails_uv[usize::from(rail)],
                },
                _ => SnapshotError::ClockReply { index: 0 },
            }
        })?;
    for (index, (measured, wanted)) in snapshot
        .clocks_khz
        .iter()
        .zip(point.clocks_khz())
        .enumerate()
    {
        if !point.clock_reached(index, *measured) {
            return Err(SnapshotError::Clock {
                index: index as u8,
                measured_khz: *measured,
                plan_khz: wanted,
            });
        }
    }
    Ok(Boot { snapshot, point })
}

/// Why a move refused before its transaction: no clock or voltage write was sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The session, the transport or the card's tables are not ready ([`readiness`]).
    NotReady(NotReady),
    /// [`gp100_rail_target::validate`] refused the target; no RPC was sent.
    Target(TargetRefusal),
    /// One rail would have to rise and the other to fall.
    Mixed,
    /// The boot snapshot could not be read or matched to the plan.
    Snapshot(SnapshotError),
    /// The boot and target rails did not give a valid [`VoltageGuard`] window.
    Guard,
}

/// Where the card is after a guarded move, as far as the move path verified it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Position {
    /// At the boot snapshot, verified: the move refused before a write, or was restored.
    Boot,
    /// At the target point, verified. The caller restores the boot point before teardown.
    Target,
    /// Not verified: a forward move failed and its restore did not verify. The guarded session
    /// accepts no request; teardown must not stop the PMU while the rails may differ.
    Unknown,
}

/// One guarded move that ran, with the boot snapshot it restores to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MoveResult {
    boot: Boot,
    target: Point,
    outcome: Outcome,
    position: Position,
}

impl MoveResult {
    /// The boot snapshot read before any write and the on-grid point restored at teardown.
    pub fn boot(&self) -> &Boot {
        &self.boot
    }

    /// The validated target point.
    pub fn target(&self) -> &Point {
        &self.target
    }

    /// The forward transaction outcome, including the one restore a forward failure attempted.
    pub fn outcome(&self) -> &Outcome {
        &self.outcome
    }

    /// Where the card is as far as the move verified it.
    pub fn position(&self) -> Position {
        self.position
    }

    /// Whether the card is verified at its boot point. Only then may teardown shut the retained
    /// transport down and call [`gp100_secure_boot::stop`]; while it is false the transport and
    /// session stay alive. [`MoveResult::restore_boot`] brings a moved card back first.
    pub fn may_stop(&self) -> bool {
        self.position == Position::Boot
    }

    /// Restores the boot point through a guarded write handle and verifies it: the reverse of the
    /// move's direction (voltage first on a rise, clocks first on a fall), one attempt, and no
    /// request after a failure. Call this before the transport is shut down and before
    /// [`gp100_secure_boot::stop`], then check [`MoveResult::may_stop`]. Nothing is sent when the
    /// card is already verified at boot, or after an earlier failure.
    pub fn restore_boot<H: Host>(
        &mut self,
        session: &mut Session,
        transport: &mut Transport,
        host: &mut H,
    ) -> Restore {
        let mut message = [0u8; MESSAGE_BYTES];
        self.restore_boot_with_message(session, transport, host, &mut message, Arrival::FULL)
    }

    /// [`MoveResult::restore_boot`] using a caller-provided message buffer (for a caller that
    /// keeps the buffer off the kernel stack) and the given arrival watch.
    #[inline(never)]
    pub fn restore_boot_with_message<H: Host>(
        &mut self,
        session: &mut Session,
        transport: &mut Transport,
        host: &mut H,
        message: &mut [u8; MESSAGE_BYTES],
        arrival: Arrival,
    ) -> Restore {
        match self.position {
            Position::Boot => return Restore::NotNeeded,
            Position::Unknown => {
                return Restore::Failed(
                    self.outcome
                        .restore_error
                        .or(self.outcome.error)
                        .unwrap_or(MoveError::NotReached),
                );
            }
            Position::Target => {}
        }
        let boot_uv = self.boot.point.rails_uv();
        let target_uv = self.target.rails_uv();
        let min_uv = [boot_uv[0].min(target_uv[0]), boot_uv[1].min(target_uv[1])];
        let max_uv = [boot_uv[0].max(target_uv[0]), boot_uv[1].max(target_uv[1])];
        // Both points carry nonzero rails on the regulator grid, so the window contains the
        // current (target) rails as its baseline.
        let Some(mut guard) = VoltageGuard::new(target_uv, min_uv, max_uv) else {
            return Restore::NotReady;
        };
        let Ok(mut post) = session.post_start_write(transport, &mut guard) else {
            return Restore::NotReady;
        };
        // The forward move's direction: a fall restores with a rise (voltage first).
        let forward_falls = target_uv
            .iter()
            .zip(boot_uv)
            .any(|(target, boot)| *target < boot);
        let restored = {
            let mut firmware = PostStartFirmware::new(&mut post, host);
            restore_point(
                &mut firmware,
                message,
                forward_falls,
                &self.boot.point,
                arrival,
            )
        };
        match restored {
            Ok(()) => match verify_point(&mut post, host, &self.boot.point) {
                Ok(()) => {
                    self.position = Position::Boot;
                    Restore::Restored
                }
                Err(error) => {
                    self.position = Position::Unknown;
                    Restore::Failed(error)
                }
            },
            Err(stopped) => {
                self.position = Position::Unknown;
                Restore::Failed(stopped.error)
            }
        }
    }
}

/// What a teardown restore did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Restore {
    /// The card is already verified at boot (or never left it): nothing was sent.
    NotNeeded,
    /// The boot point was restored and verified.
    Restored,
    /// The restore failed; no further request may be sent, and teardown must not stop the PMU
    /// while the rails may differ.
    Failed(MoveError),
    /// The session or transport was not ready; no request was sent.
    NotReady,
}

#[inline(never)]
fn move_card_with<H: Host, F>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    plan: &ClockPlan,
    rails: &Rails,
    target: Target,
    message: &mut [u8; MESSAGE_BYTES],
    arrival: Arrival,
    validate_target: F,
) -> Result<MoveResult, Refusal>
where
    F: Fn(Target) -> Result<Point, TargetRefusal>,
{
    // Validate the target before any RPC: a refused target sends nothing at all.
    let target_point = validate_target(target).map_err(Refusal::Target)?;

    let snapshot = read_boot_snapshot(session, transport, host).map_err(Refusal::Snapshot)?;
    let boot = boot_from_snapshot(plan, rails, snapshot).map_err(Refusal::Snapshot)?;
    let now_uv = boot.point().rails_uv();
    let to_uv = target_point.rails_uv();
    let rises = now_uv.iter().zip(to_uv).any(|(now, to)| to > *now);
    let falls = now_uv.iter().zip(to_uv).any(|(now, to)| to < *now);
    if rises && falls {
        return Err(Refusal::Mixed);
    }
    let min_uv = [now_uv[0].min(to_uv[0]), now_uv[1].min(to_uv[1])];
    let max_uv = [now_uv[0].max(to_uv[0]), now_uv[1].max(to_uv[1])];
    let mut guard = VoltageGuard::new(now_uv, min_uv, max_uv).ok_or(Refusal::Guard)?;
    let validate = |point: &Point| {
        validate_target(Target {
            gpc2_khz: point.clocks_khz()[0],
            rails_uv: point.rails_uv(),
        })
        .map(|_| ())
    };
    let mut post = session
        .post_start_write(transport, &mut guard)
        .map_err(|_| Refusal::NotReady(NotReady::Transport))?;
    let outcome = {
        let mut firmware = PostStartFirmware::new(&mut post, host);
        gp100_operating_point::move_reversible(
            &mut firmware,
            message,
            boot.point(),
            now_uv,
            &target_point,
            validate,
            arrival,
        )
    };
    let outcome = verify_outcome(
        &mut post,
        host,
        &boot.point,
        &target_point,
        falls,
        message,
        outcome,
        arrival,
    );
    let position = if outcome.moved {
        Position::Target
    } else if outcome.restored
        || (!outcome.changed
            && matches!(
                outcome.error,
                Some(MoveError::Mixed) | Some(MoveError::Target(_))
            ))
    {
        Position::Boot
    } else {
        Position::Unknown
    };
    Ok(MoveResult {
        boot,
        target: target_point,
        outcome,
        position,
    })
}

/// Runs one guarded move: readiness, pure target validation before any RPC, the boot snapshot
/// through a read-only handle, then [`gp100_operating_point::move_reversible`] over the guarded
/// write handle, and a full verification of the resulting point. No board table is uploaded, no
/// host register is written and no byte is fabricated.
pub fn move_card<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    tables: &CardTables<'_>,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    target: Target,
) -> Result<MoveResult, Refusal> {
    readiness(session, transport, Ok(tables), TableSetup::None).map_err(Refusal::NotReady)?;
    let fuses = &fuses;
    let validate = |target: Target| {
        gp100_rail_target::validate(
            tables.plan(),
            tables.vfe(),
            tables.voltage(),
            rails,
            temperature,
            *fuses,
            target,
        )
        .map(|validated| *validated.point())
    };
    let mut message = [0u8; MESSAGE_BYTES];
    move_card_with(
        session,
        transport,
        host,
        tables.plan(),
        rails,
        target,
        &mut message,
        Arrival::FULL,
        validate,
    )
}

/// [`move_card`] for a caller that parsed the card's tables itself and supplies its own raw
/// fuse words, typically the live read-only
/// [`gp100_vfe_fuses::read_live_fuses_into`](super::gp100_vfe_fuses::read_live_fuses_into).
/// Returns the verified position only; the caller chooses the words and no default is
/// substituted here. Validation semantics are [`gp100_rail_target::validate_point_raw`]'s.
#[inline(never)]
pub fn move_card_fused<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    plan: &ClockPlan,
    voltage: &super::gp100_voltage::VoltageTables,
    vfe: &Vfe<'_>,
    rails: &Rails,
    temperature: Temperature,
    fuses: &[Option<u32>; MAX_VARIABLES],
    target: Target,
    message: &mut [u8; MESSAGE_BYTES],
) -> Result<Position, Refusal> {
    readiness_parts(session, transport, TableSetup::None).map_err(Refusal::NotReady)?;
    let validate = |target: Target| {
        gp100_rail_target::validate_point_raw(plan, vfe, voltage, rails, temperature, fuses, target)
    };
    let result = move_card_with(
        session,
        transport,
        host,
        plan,
        rails,
        target,
        message,
        Arrival::PLAN,
        validate,
    )?;
    Ok(result.position())
}

/// [`move_card`] for a caller that parsed the card's tables itself and uses the VBIOS default
/// fuse policy. Returns the verified position only.
#[inline(never)]
pub fn move_card_defaults<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    plan: &ClockPlan,
    voltage: &super::gp100_voltage::VoltageTables,
    vfe: &Vfe<'_>,
    rails: &Rails,
    temperature: Temperature,
    target: Target,
    message: &mut [u8; MESSAGE_BYTES],
) -> Result<Position, Refusal> {
    readiness_parts(session, transport, TableSetup::None).map_err(Refusal::NotReady)?;
    let validate = |target: Target| {
        gp100_rail_target::validate_defaults(plan, vfe, voltage, rails, temperature, target)
    };
    let result = move_card_with(
        session,
        transport,
        host,
        plan,
        rails,
        target,
        message,
        Arrival::PLAN,
        validate,
    )?;
    Ok(result.position())
}

/// Checks the point a transaction left and, when a forward failure needs it, verifies the one
/// restore it made. A move that reached the target but fails the full four-clock readback is
/// restored to `boot` once in the reverse order; no second restore is tried.
fn verify_outcome<H: Host>(
    post: &mut PostStart<'_, '_>,
    host: &mut H,
    boot: &Point,
    target: &Point,
    forward_falls: bool,
    message: &mut [u8; MESSAGE_BYTES],
    outcome: Outcome,
    arrival: Arrival,
) -> Outcome {
    if outcome.moved {
        let Err(error) = verify_point(post, host, target) else {
            return outcome;
        };
        let restored = {
            let mut firmware = PostStartFirmware::new(post, host);
            restore_point(&mut firmware, message, forward_falls, boot, arrival)
        };
        let restore_error = match restored {
            Ok(()) => verify_point(post, host, boot).err(),
            Err(stopped) => Some(stopped.error),
        };
        return Outcome {
            moved: false,
            changed: true,
            restored: restore_error.is_none(),
            error: Some(error),
            restore_error,
        };
    }
    if outcome.restored {
        // The transaction verified the rails and the GPC clock; check the other three clocks too.
        if let Err(error) = verify_point(post, host, boot) {
            return Outcome {
                moved: false,
                restored: false,
                error: outcome.error,
                restore_error: Some(error),
                ..outcome
            };
        }
    }
    outcome
}

/// Reads both rails and all four report clocks through the guarded handle and compares them with
/// `point`. A reply outside the guard's window fails the session inside `PostStart::call`.
fn verify_point<H: Host>(
    post: &mut PostStart<'_, '_>,
    host: &mut H,
    point: &Point,
) -> Result<(), MoveError> {
    for (rail, expected_uv) in point.rails_uv().into_iter().enumerate() {
        let mut request = build_volt_rail_get_voltage_rpc(rail as u8);
        post.call(host, &mut request, 0)
            .map_err(|_| MoveError::Reply(FUNC_VOLT_RAIL_GET_VOLTAGE))?;
        let read_uv = parse_volt_rail_get_voltage_reply(&request);
        if read_uv != expected_uv {
            return Err(MoveError::ReadBack {
                rail: rail as u8,
                expected_uv,
                read_uv,
            });
        }
    }
    for (index, domain) in CLOCKS.into_iter().enumerate() {
        let expected_khz = point.clocks_khz()[index];
        let Some(mut request) = build_clk_measure_rpc(domain) else {
            return Err(MoveError::Clock {
                index: index as u8,
                expected_khz,
                read_khz: 0,
            });
        };
        post.call(host, &mut request, 0)
            .map_err(|_| MoveError::Reply(gp100_operating_point::FUNC_CLK_MEASURE))?;
        let read_khz = parse_clk_measure_reply(&request, domain).unwrap_or(0);
        if !point.clock_reached(index, read_khz) {
            return Err(MoveError::Clock {
                index: index as u8,
                expected_khz,
                read_khz,
            });
        }
    }
    Ok(())
}

/// Restores the session's boot point `boot` (the point read before any move) from wherever the
/// card is now, through one guarded write handle, and verifies the restored point. The current
/// rails are read first through a read-only handle so the guard window and the order of the
/// restore are chosen from them: a boot point above the current rails rises voltage first, a boot
/// point below them falls clocks first. A mixed rail direction is refused before any write.
///
/// Use this when the boot point is the session's (a previous move's own `MoveResult::boot` is
/// the point before that move, not necessarily the point before the session). A card already at
/// `boot` sends nothing; a session or transport that is not ready sends nothing. Returns
/// [`Restore::Restored`] only when the boot point was restored and its rails and four clocks
/// verified.
pub fn restore_card_boot<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    tables: &CardTables<'_>,
    rails: &Rails,
    boot: &Boot,
) -> Restore {
    let mut message = [0u8; MESSAGE_BYTES];
    restore_card_boot_parts(
        session,
        transport,
        host,
        tables.plan(),
        rails,
        boot,
        &mut message,
        Arrival::FULL,
    )
}

/// [`restore_card_boot`] for a caller that parsed the card's tables itself: the boot point and
/// the clock plan are enough for the snapshot and restore checks.
#[inline(never)]
pub fn restore_card_boot_parts<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    plan: &ClockPlan,
    rails: &Rails,
    boot: &Boot,
    message: &mut [u8; MESSAGE_BYTES],
    arrival: Arrival,
) -> Restore {
    if readiness_parts(session, transport, TableSetup::None).is_err() {
        return Restore::NotReady;
    }
    let snapshot = match read_boot_snapshot(session, transport, host) {
        Ok(snapshot) => snapshot,
        Err(SnapshotError::NotReady) => return Restore::NotReady,
        Err(SnapshotError::Reply(BootRequest::Rail(_)))
        | Err(SnapshotError::Refused {
            request: BootRequest::Rail(_),
            ..
        }) => return Restore::Failed(MoveError::Reply(FUNC_VOLT_RAIL_GET_VOLTAGE)),
        Err(SnapshotError::Reply(BootRequest::Clock(_)))
        | Err(SnapshotError::Refused {
            request: BootRequest::Clock(_),
            ..
        }) => return Restore::Failed(MoveError::Reply(gp100_operating_point::FUNC_CLK_MEASURE)),
        Err(_) => return Restore::Failed(MoveError::NotReached),
    };
    let current = match boot_from_snapshot(plan, rails, snapshot) {
        Ok(current) => current,
        Err(_) => return Restore::Failed(MoveError::NotReached),
    };
    if current.point == *boot.point() {
        return Restore::NotNeeded;
    }
    let boot_uv = boot.point().rails_uv();
    let current_uv = current.point.rails_uv();
    let rises = boot_uv
        .iter()
        .zip(current_uv)
        .any(|(boot, current)| *boot > current);
    let falls = boot_uv
        .iter()
        .zip(current_uv)
        .any(|(boot, current)| *boot < current);
    if rises && falls {
        return Restore::Failed(MoveError::Mixed);
    }
    let mut restore = MoveResult {
        boot: *boot,
        target: current.point,
        outcome: Outcome {
            moved: false,
            changed: false,
            restored: false,
            error: None,
            restore_error: None,
        },
        position: Position::Target,
    };
    restore.restore_boot_with_message(session, transport, host, message, arrival)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::super::{
        gp100_perf_tables::MAX_VARIABLES,
        gp100_rail_target::{Limit, Refusal as TargetRefusal},
        gp100_vbios_tables::fixture::{table, Image, PERF},
        gp100_vfe::{tests::fixture_image, Refusal as VfeRefusal},
    };
    use super::*;
    use crate::gpu::{
        gp100_clock_tables,
        gp100_secure_boot::{
            card::{with_start_keeping, Card, Wrong, RAILS_AT_REST},
            memory::AcrImage,
            stop,
        },
        pmu_fbq::Transport,
    };
    use std::vec::Vec;

    const HIGH_UV: [u32; RAILS] = [800_000, 806_250];
    const STOP_CONTROLLERS: (u8, u8) = (0x0d, 0x0a);
    const CHECK: (u8, u8) = (0x0e, 0x05);
    const SET_VOLTAGE: (u8, u8) = (0x0e, 0x02);
    const READ_RAIL: (u8, u8) = (0x0e, 0x04);
    const SET_CLOCKS: (u8, u8) = (0x0d, 0x0b);
    const MEASURE: (u8, u8) = (0x0d, 0x09);
    const BOOT_CLOCKS: [u32; 4] = [810_000, 1_544_000, 1_544_000, 1_670_000];

    /// The FLLs of the P100 clock plan: two on the GPC domain, one for each of XBAR, LTC and SYS.
    const FLLS: [(u8, u8); 6] = [(0, 3), (0, 4), (0, 8), (2, 1), (1, 2), (4, 0)];

    /// A synthetic P100 image with every table a move reads: perf, voltage, VFE, DCB GPIO and the
    /// clock tables with the recorded P100 plan points.
    fn p100_image() -> Image {
        let mut image = fixture_image();
        let gpio = table(
            &[0x41, 6, 3, 5, 0, 0],
            &[
                &[0, 0x04, 0, 0, 0x4f],
                &[1, 0x05, 0, 0, 0x4f],
                &[2, 0x09, 0, 0, 0],
            ],
        );
        let at = image.put(&gpio);
        image.gpio(at);
        gp100_clock_tables::tests::install(&mut image, 34);

        // GPC program 4: 3000 MHz, slaves at 99/97/90 % as NVIDIA's recorded points show.
        let program = gp100_clock_tables::tests::pointer(&image, 0x0c) + 8 + 4 * 29;
        image.rom[program] = 0xa0;
        image.rom[program + 1..program + 3].copy_from_slice(&3000u16.to_le_bytes());
        for (slave, (domain, percent)) in [(1u8, 99u16), (2, 97), (4, 90)].into_iter().enumerate() {
            let at = program + 13 + 3 * slave;
            image.rom[at] = domain;
            image.rom[at + 1..at + 3].copy_from_slice(&percent.to_le_bytes());
        }

        // An FLL and one frequency controller on each of the four clock domains.
        let mut flls: Vec<[u8; 15]> = Vec::new();
        let mut controllers: Vec<[u8; 34]> = Vec::new();
        for (index, &(domain, id)) in FLLS.iter().enumerate() {
            let index = index as u8;
            let [low, high] = 405u16.to_le_bytes();
            flls.push([
                1,
                domain,
                id,
                0,
                0,
                index % 3,
                3,
                16,
                0,
                0xff,
                index,
                low,
                high,
                0,
                0,
            ]);
            let mut controller = [0u8; 34];
            controller[..3].copy_from_slice(&[1, domain, id]);
            controller[7] = 0x20;
            controller[0x1a] = 0x4c;
            controllers.push(controller);
        }
        let rows: Vec<&[u8]> = flls.iter().map(|row| &row[..]).collect();
        let at = image.put(&table(&[0x10, 6, 15, 6, 0, 0], &rows));
        image.clock_pointer(0x10, at);
        let rows: Vec<&[u8]> = controllers.iter().map(|row| &row[..]).collect();
        let at = image.put(&table(&[0x10, 6, 34, 6, 0, 0], &rows));
        image.clock_pointer(0x18, at);

        // P0 p-state clocks of both P100 VBIOS images.
        let pstates = u32::from_le_bytes(image.rom[PERF..PERF + 4].try_into().unwrap()) as usize;
        let row = pstates + 10 + 2 * (3 + 10 * 6);
        for (domain, nominal, min, max) in [
            (0usize, 810u16, 405u16, 2657u16),
            (1, 1544, 1544, 2657),
            (2, 1544, 1544, 2657),
            (4, 1670, 1670, 2657),
        ] {
            let at = row + 3 + domain * 6;
            image.rom[at..at + 2].copy_from_slice(&nominal.to_le_bytes());
            let range = u32::from(min) | u32::from(max) << 14;
            image.rom[at + 2..at + 6].copy_from_slice(&range.to_le_bytes());
        }
        image
    }

    fn card_tables(image: &Image) -> Result<CardTables<'_>, TableRefusal> {
        let rom = Gp100Rom::new(&image.rom).map_err(TableRefusal::Vbios)?;
        CardTables::from_rom(&rom)
    }

    fn rails(tables: &CardTables<'_>) -> Rails {
        Rails::new(tables.voltage(), [u32::MAX; RAILS]).unwrap()
    }

    fn temp(celsius: i32) -> Temperature {
        Temperature::from_celsius(celsius).unwrap()
    }

    fn target(gpc2_khz: u32, rails_uv: [u32; RAILS]) -> Target {
        Target { gpc2_khz, rails_uv }
    }

    fn write_kinds(card: &Card) -> Vec<(u8, u8)> {
        card.requests
            .iter()
            .filter(|&&(unit, function, _, _)| {
                let kind = (unit, function);
                matches!(kind, SET_VOLTAGE | SET_CLOCKS | CHECK | STOP_CONTROLLERS)
            })
            .map(|&(unit, function, _, _)| (unit, function))
            .collect()
    }

    fn checksum(card: &Card, kind: (u8, u8)) -> u32 {
        card.checksums
            .iter()
            .find(|(call, _)| *call == kind)
            .unwrap()
            .1
    }

    fn finish(
        card: &mut Card,
        session: &mut Session,
        unload: AcrImage<'_>,
        transport: &mut Transport,
    ) {
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    }

    #[test]
    fn card_tables_give_the_recorded_p100_clock_plan() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        assert_eq!(tables.plan().point_khz(0), BOOT_CLOCKS);
        assert_eq!(
            tables.plan().point_khz(1_037_000),
            [1_037_000, 1_544_000, 1_544_000, 1_670_000]
        );
        assert_eq!(
            tables.plan().point_khz(u32::MAX),
            [2_657_000, 2_607_000, 2_556_000, 2_379_000]
        );
        // Without the VBIOS tables no CardTables are made, and the reason names the parser.
        let empty = Image::new();
        assert!(matches!(card_tables(&empty), Err(TableRefusal::Vbios(_))));
        // A plan whose P0 bounds hold no FLL step is refused by the plan.
        let mut broken = p100_image();
        let program = gp100_clock_tables::tests::pointer(&broken, 0x0c) + 8 + 4 * 29;
        broken.rom[program + 1..program + 3].copy_from_slice(&100u16.to_le_bytes());
        assert!(matches!(
            card_tables(&broken),
            Err(TableRefusal::ClockPlan(_))
        ));
    }

    #[test]
    fn readiness_needs_the_signed_session_transport_and_tables() {
        let image = p100_image();
        let parsed = card_tables(&image);
        let Ok(tables) = &parsed else {
            panic!("the fixture tables parse");
        };
        let rails = rails(tables);
        // A fresh session is not a signed start: no request is sent.
        let mut card = Card::new();
        let mut session = Session::default();
        let mut transport = Transport::default();
        assert_eq!(
            readiness(&session, &transport, Ok(tables), TableSetup::None),
            Err(NotReady::SignedSession)
        );
        assert_eq!(
            move_card(
                &mut session,
                &mut transport,
                &mut card,
                tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(810_000, RAILS_AT_REST),
            ),
            Err(Refusal::NotReady(NotReady::SignedSession))
        );
        assert!(card.requests.is_empty());

        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            assert_eq!(
                readiness(session, transport, Ok(tables), TableSetup::None),
                Ok(())
            );
            // Table encoders are not loaded: a caller that needs the board tables uploaded is
            // refused unless the guarded upload experiment already returned success.
            assert_eq!(
                readiness(session, transport, Ok(tables), TableSetup::Required),
                Err(NotReady::TableEncoders)
            );
            // A table refusal is reported by the predicate.
            let empty = Image::new();
            let refusal = card_tables(&empty).err().unwrap();
            assert_eq!(
                readiness(session, transport, Err(refusal), TableSetup::None),
                Err(NotReady::Tables(refusal))
            );
            // A retained transport that was shut down is not ready and sends nothing.
            transport.shut_down();
            let requests = card.requests.len();
            assert_eq!(
                readiness(session, transport, Ok(tables), TableSetup::None),
                Err(NotReady::Transport)
            );
            assert_eq!(
                move_card(
                    session,
                    transport,
                    &mut *card,
                    tables,
                    &rails,
                    temp(25),
                    FusePolicy::Defaults,
                    target(810_000, RAILS_AT_REST),
                ),
                Err(Refusal::NotReady(NotReady::Transport))
            );
            assert_eq!(card.requests.len(), requests);
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_guarded_move_rises_voltage_first_and_restores_at_teardown() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            let mut moved = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(1_037_000, [681_250; 2]),
            )
            .unwrap();
            assert_eq!(moved.position(), Position::Target);
            assert!(!moved.may_stop());
            let outcome = *moved.outcome();
            assert!(outcome.moved && outcome.changed && !outcome.restored);
            assert_eq!((outcome.error, outcome.restore_error), (None, None));
            assert_eq!(moved.boot().snapshot().rails_uv, RAILS_AT_REST);
            assert_eq!(moved.boot().point().clocks_khz(), BOOT_CLOCKS);
            assert_eq!(
                moved.target().clocks_khz(),
                [1_037_000, 1_544_000, 1_544_000, 1_670_000]
            );

            // The boot snapshot: rails 0 and 1, then the four report clocks.
            assert_eq!(
                card.requests[started..started + 6],
                [
                    (READ_RAIL.0, READ_RAIL.1, 0, 0),
                    (READ_RAIL.0, READ_RAIL.1, 0, 1),
                    (MEASURE.0, MEASURE.1, 0x1000, 0),
                    (MEASURE.0, MEASURE.1, 0x4000, 0),
                    (MEASURE.0, MEASURE.1, 0x2000, 0),
                    (MEASURE.0, MEASURE.1, 0x8000, 0),
                ]
            );
            // A rise: the voltage goes before the clocks, with the recorded message checksums.
            let order = write_kinds(card);
            assert_eq!(order, [STOP_CONTROLLERS, CHECK, SET_VOLTAGE, SET_CLOCKS]);
            assert_eq!(checksum(card, STOP_CONTROLLERS), 0x4a11_68f0);
            assert_eq!(checksum(card, CHECK), 0x8174_857b);
            assert_eq!(checksum(card, SET_VOLTAGE), 0x8174_857b);
            assert_eq!(checksum(card, SET_CLOCKS), 0xb1ee_efb8);
            assert_eq!(card.rails_uv, [681_250; 2]);
            assert_eq!(
                card.survey_clocks_khz,
                [1_037_000, 1_544_000, 1_544_000, 1_670_000]
            );
            assert!(transport.is_ready());
            assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());

            // Teardown: the boot point is restored with clocks first (the reverse of the rise),
            // then read back and verified before the transport is shut down and the PMU stopped.
            let before_restore = card.requests.len();
            assert_eq!(
                moved.restore_boot(session, transport, &mut *card),
                Restore::Restored
            );
            assert_eq!(moved.position(), Position::Boot);
            assert!(moved.may_stop());
            assert_eq!(card.rails_uv, RAILS_AT_REST);
            assert_eq!(card.survey_clocks_khz, BOOT_CLOCKS);
            let restore: Vec<(u8, u8, u32, u8)> = card.requests[before_restore..]
                .iter()
                .copied()
                .filter(|&(unit, function, _, _)| {
                    matches!(
                        (unit, function),
                        STOP_CONTROLLERS | CHECK | SET_CLOCKS | SET_VOLTAGE
                    )
                })
                .collect();
            assert_eq!(
                restore,
                [
                    (STOP_CONTROLLERS.0, STOP_CONTROLLERS.1, 3, 0),
                    (CHECK.0, CHECK.1, 1, 2),
                    (SET_CLOCKS.0, SET_CLOCKS.1, 4, 0),
                    (SET_VOLTAGE.0, SET_VOLTAGE.1, 1, 2),
                ]
            );
            // A second restore sends nothing.
            let requests = card.requests.len();
            assert_eq!(
                moved.restore_boot(session, transport, &mut *card),
                Restore::NotNeeded
            );
            assert_eq!(card.requests.len(), requests);
            // Only the exact VOLT and CLK RPCs of a move: no board-object table request, no
            // surface write and no I2C request.
            assert!(card.requests[started..]
                .iter()
                .all(|&(unit, function, _, _)| {
                    matches!((unit, function), (0x0e, 0x02..=0x05) | (0x0d, 0x09..=0x0b))
                }));
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_guarded_move_falls_clocks_first() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        // Boot at the 1.037 GHz point and at [687_500, 693_750] µV; target the P0-low clocks and
        // [681_250, 687_500] µV, the recorded down-clock message.
        let boot_clocks = tables.plan().point_khz(1_037_000);
        let boot_uv = [687_500, 693_750];
        let target_uv = [681_250, 687_500];
        card.survey_clocks_khz = boot_clocks;
        card.rails_uv = boot_uv;
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let mut moved = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(810_000, target_uv),
            )
            .unwrap();
            assert_eq!(moved.position(), Position::Target);
            assert_eq!(moved.boot().point().clocks_khz(), boot_clocks);
            assert_eq!(moved.boot().point().rails_uv(), boot_uv);
            assert_eq!(moved.target().clocks_khz(), BOOT_CLOCKS);
            // A fall: the clocks go before the voltage, with the recorded down-clock checksum.
            let order = write_kinds(card);
            assert_eq!(order, [STOP_CONTROLLERS, CHECK, SET_CLOCKS, SET_VOLTAGE]);
            assert_eq!(checksum(card, SET_CLOCKS), 0x4482_10d9);
            assert_eq!(card.survey_clocks_khz, BOOT_CLOCKS);
            assert_eq!(card.rails_uv, target_uv);

            // Teardown restores the rise: voltage first, then the clocks.
            let before_restore = card.requests.len();
            assert_eq!(
                moved.restore_boot(session, transport, &mut *card),
                Restore::Restored
            );
            let restore: Vec<(u8, u8)> = card.requests[before_restore..]
                .iter()
                .filter(|&&(unit, function, _, _)| {
                    matches!((unit, function), SET_CLOCKS | SET_VOLTAGE)
                })
                .map(|&(unit, function, _, _)| (unit, function))
                .collect();
            assert_eq!(restore, [SET_VOLTAGE, SET_CLOCKS]);
            assert_eq!(card.survey_clocks_khz, boot_clocks);
            assert_eq!(card.rails_uv, boot_uv);
            assert!(moved.may_stop());
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_guarded_move_restores_after_a_clock_that_does_not_reach() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        card.clocks_follow = false;
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let mut moved = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(1_037_000, [681_250; 2]),
            )
            .unwrap();
            let outcome = *moved.outcome();
            assert!(!outcome.moved && outcome.changed && outcome.restored);
            assert_eq!(outcome.error, Some(MoveError::NotReached));
            assert_eq!(outcome.restore_error, None);
            assert_eq!(moved.position(), Position::Boot);
            assert!(moved.may_stop());
            assert_eq!(card.rails_uv, RAILS_AT_REST);
            assert_eq!(card.survey_clocks_khz, BOOT_CLOCKS);
            // Forward: voltage before clocks. The one restore: clocks before voltage.
            let order: Vec<(u8, u8)> = card
                .requests
                .iter()
                .filter(|&&(unit, function, _, _)| {
                    matches!((unit, function), SET_CLOCKS | SET_VOLTAGE)
                })
                .map(|&(unit, function, _, _)| (unit, function))
                .collect();
            assert_eq!(order, [SET_VOLTAGE, SET_CLOCKS, SET_CLOCKS, SET_VOLTAGE]);
            // The restore is the only one; a later teardown request sends nothing.
            let requests = card.requests.len();
            assert_eq!(
                moved.restore_boot(session, transport, &mut *card),
                Restore::NotNeeded
            );
            assert_eq!(card.requests.len(), requests);
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_guarded_move_verifies_all_four_clocks_and_restores_on_a_mismatch() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        // A slave clock that stays at its boot value: the GPC clock reaches the target, the full
        // point readback sees XBAR below it, and the boot point is restored once.
        card.stuck_clock = Some(1);
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let moved = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(u32::MAX, HIGH_UV),
            )
            .unwrap();
            let outcome = *moved.outcome();
            assert!(!outcome.moved && outcome.changed && outcome.restored);
            assert_eq!(
                outcome.error,
                Some(MoveError::Clock {
                    index: 1,
                    expected_khz: 2_607_000,
                    read_khz: 1_544_000,
                })
            );
            assert_eq!(outcome.restore_error, None);
            assert_eq!(moved.position(), Position::Boot);
            assert!(moved.may_stop());
            assert_eq!(card.rails_uv, RAILS_AT_REST);
            assert_eq!(card.survey_clocks_khz, BOOT_CLOCKS);
            // One forward and one restore move: no second restore is sent.
            let order: Vec<(u8, u8)> = card
                .requests
                .iter()
                .filter(|&&(unit, function, _, _)| {
                    matches!((unit, function), SET_CLOCKS | SET_VOLTAGE)
                })
                .map(|&(unit, function, _, _)| (unit, function))
                .collect();
            assert_eq!(order, [SET_VOLTAGE, SET_CLOCKS, SET_CLOCKS, SET_VOLTAGE]);
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_guarded_move_refuses_a_bad_target_before_any_rpc() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            // Above the VFE reliability limit: refused before the boot snapshot is read.
            assert_eq!(
                move_card(
                    session,
                    transport,
                    &mut *card,
                    &tables,
                    &rails,
                    temp(25),
                    FusePolicy::Defaults,
                    target(810_000, [1_075_000; 2]),
                ),
                Err(Refusal::Target(TargetRefusal::AboveLimit {
                    rail: 0,
                    uv: 1_075_000,
                    limit: Limit::Reliability,
                    limit_uv: 1_068_750,
                }))
            );
            assert_eq!(card.requests.len(), started);
            // Missing fuse inputs are refused before any RPC too.
            assert_eq!(
                move_card(
                    session,
                    transport,
                    &mut *card,
                    &tables,
                    &rails,
                    temp(25),
                    FusePolicy::Raw([None; MAX_VARIABLES]),
                    target(810_000, [681_250; 2]),
                ),
                Err(Refusal::Target(TargetRefusal::Vfe(
                    VfeRefusal::MissingFuse(1)
                )))
            );
            assert_eq!(card.requests.len(), started);
            assert_eq!(card.rails_uv, RAILS_AT_REST);
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_guarded_move_refuses_mixed_rails_without_a_write() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        // LOGIC rises and SRAM falls, with the policy delta still valid.
        card.rails_uv = [668_750, 681_250];
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            assert_eq!(
                move_card(
                    session,
                    transport,
                    &mut *card,
                    &tables,
                    &rails,
                    temp(25),
                    FusePolicy::Defaults,
                    target(810_000, [675_000, 675_000]),
                ),
                Err(Refusal::Mixed)
            );
            // Only the boot snapshot reads were sent; no clock or voltage write.
            assert_eq!(
                card.requests.len(),
                started + 2 + CLOCKS.len() * BOOT_STEADY as usize
            );
            assert!(card.requests[started..]
                .iter()
                .all(|&(unit, function, _, _)| {
                    (unit, function) == READ_RAIL || (unit, function) == MEASURE
                }));
            assert_eq!(card.rails_uv, [668_750, 681_250]);
            assert_eq!(card.survey_clocks_khz, BOOT_CLOCKS);
            assert!(transport.is_ready());
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_boot_snapshot_polls_zero_clock_replies_until_steady() {
        let mut card = Card::new();
        let zero_rounds = 10;
        card.survey_clock_zero_reads = zero_rounds;
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            let snapshot = read_boot_snapshot(session, transport, card).expect("boot snapshot");
            assert_eq!(snapshot.rails_uv, RAILS_AT_REST);
            assert_eq!(snapshot.clocks_khz, card.survey_clocks_khz);
            assert_eq!(
                card.requests.len(),
                started + 2 + 4 * (zero_rounds + BOOT_STEADY as usize)
            );
            assert!(card.requests[started + 2..]
                .iter()
                .all(|&(unit, function, _, _)| (unit, function) == MEASURE));
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_boot_snapshot_refuses_a_clock_that_stays_zero_within_the_bounded_rounds() {
        let mut card = Card::new();
        card.survey_clocks_khz = [0; 4];
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            assert_eq!(
                read_boot_snapshot(session, transport, card),
                Err(SnapshotError::ClockReply { index: 0 })
            );
            assert_eq!(
                card.requests.len(),
                started + 2 + 4 * BOOT_ROUNDS as usize,
                "bounded to BOOT_ROUNDS rounds"
            );
            assert!(session.pmu_runs() && transport.is_ready());
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_boot_snapshot_refuses_zero_rails_and_a_failed_read() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        // A zero rail reply stops the snapshot before any write.
        let mut card = Card::new();
        card.rails_uv = [0, 0];
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            assert_eq!(
                move_card(
                    session,
                    transport,
                    &mut *card,
                    &tables,
                    &rails,
                    temp(25),
                    FusePolicy::Defaults,
                    target(810_000, [681_250; 2]),
                ),
                Err(Refusal::Snapshot(SnapshotError::Rail { rail: 0, uv: 0 }))
            );
            assert_eq!(card.requests.len(), started + 1);
            assert_eq!(card.requests[started], (READ_RAIL.0, READ_RAIL.1, 0, 0));
            assert!(transport.is_ready());
            assert!(!session.distrusted());
            finish(card, session, unload, transport);
        });

        // A boot snapshot read that times out fails the session closed and sends nothing more.
        let mut card = Card::with(Wrong::NoReply(3));
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            assert_eq!(
                move_card(
                    session,
                    transport,
                    &mut *card,
                    &tables,
                    &rails,
                    temp(25),
                    FusePolicy::Defaults,
                    target(810_000, [681_250; 2]),
                ),
                Err(Refusal::Snapshot(SnapshotError::Reply(BootRequest::Rail(
                    0
                ))))
            );
            assert_eq!(card.requests.len(), started + 1);
            assert!(session.distrusted() && !session.pmu_runs());
            assert!(!transport.is_ready());
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn a_clean_pmu_refusal_of_the_boot_snapshot_leaves_the_session_usable() {
        for (wrong, request, status, firmware, sent) in [
            (
                Wrong::Refuses(3),
                BootRequest::Rail(0),
                NvStatus(0x56),
                1,
                1,
            ),
            (
                Wrong::FwStatus(0x30, 3),
                BootRequest::Rail(0),
                NvStatus(0x14),
                0x30,
                1,
            ),
            (
                Wrong::Refuses(4),
                BootRequest::Rail(1),
                NvStatus(0x56),
                1,
                2,
            ),
            (
                Wrong::Refuses(5),
                BootRequest::Clock(0),
                NvStatus(0x56),
                1,
                3,
            ),
        ] {
            let mut card = Card::with(wrong);
            with_start_keeping(&mut card, |card, session, unload, transport, result| {
                assert!(result.is_ok(), "{wrong:?}");
                let started = card.requests.len();
                assert_eq!(
                    read_boot_snapshot(session, transport, card),
                    Err(SnapshotError::Refused {
                        request,
                        status,
                        firmware,
                    }),
                    "{wrong:?}"
                );
                assert_eq!(card.requests.len(), started + sent, "{wrong:?}");
                assert!(session.pmu_runs(), "{wrong:?}");
                assert!(
                    !session.distrusted() && !session.unreadable() && !session.voltage_changed(),
                    "{wrong:?}"
                );
                assert!(transport.is_ready(), "{wrong:?}");
                assert!(session.post_start(transport).is_ok(), "{wrong:?}");
                finish(card, session, unload, transport);
            });
        }
    }

    #[test]
    fn a_malformed_or_failed_boot_snapshot_reply_fails_closed() {
        for wrong in [
            Wrong::Short(3),
            Wrong::Irregular(3),
            Wrong::Halts(3),
            Wrong::Event(3),
            Wrong::TrailingRefused(3),
        ] {
            let mut card = Card::with(wrong);
            with_start_keeping(&mut card, |card, session, unload, transport, result| {
                assert!(result.is_ok(), "{wrong:?}");
                let started = card.requests.len();
                assert_eq!(
                    read_boot_snapshot(session, transport, card),
                    Err(SnapshotError::Reply(BootRequest::Rail(0))),
                    "{wrong:?}"
                );
                assert_eq!(card.requests.len(), started + 1, "{wrong:?}");
                assert!(session.distrusted() && !session.pmu_runs(), "{wrong:?}");
                assert!(!transport.is_ready(), "{wrong:?}");
                assert!(session.post_start(transport).is_err(), "{wrong:?}");
                finish(card, session, unload, transport);
            });
        }
    }

    #[test]
    fn a_guarded_move_stops_without_an_rpc_after_a_forward_failure() {
        let snapshot = 3 + 2 + CLOCKS.len() * BOOT_STEADY as usize;
        for (wrong, error, restore_error, requests) in [
            (
                Wrong::NoReply(snapshot + 5),
                MoveError::Reply(READ_RAIL.1),
                MoveError::Reply(STOP_CONTROLLERS.1),
                snapshot + 6,
            ),
            (
                Wrong::Refuses(snapshot + 4),
                MoveError::Reply(SET_VOLTAGE.1),
                MoveError::Reply(STOP_CONTROLLERS.1),
                snapshot + 5,
            ),
        ] {
            let image = p100_image();
            let tables = card_tables(&image).unwrap();
            let rails = rails(&tables);
            let mut card = Card::with(wrong);
            with_start_keeping(&mut card, |card, session, unload, transport, result| {
                assert!(result.is_ok(), "{wrong:?}");
                let mut moved = move_card(
                    session,
                    transport,
                    &mut *card,
                    &tables,
                    &rails,
                    temp(25),
                    FusePolicy::Defaults,
                    target(1_037_000, [681_250; 2]),
                )
                .unwrap();
                let outcome = *moved.outcome();
                assert!(
                    !outcome.moved && outcome.changed && !outcome.restored,
                    "{wrong:?}"
                );
                assert_eq!(outcome.error, Some(error), "{wrong:?}");
                assert_eq!(outcome.restore_error, Some(restore_error), "{wrong:?}");
                assert_eq!(moved.position(), Position::Unknown, "{wrong:?}");
                assert!(!moved.may_stop(), "{wrong:?}");
                assert_eq!(card.requests.len(), requests, "{wrong:?}");
                assert!(session.distrusted() && !session.pmu_runs(), "{wrong:?}");
                assert!(!transport.is_ready(), "{wrong:?}");
                // Every later request is refused: the teardown restore sends no RPC either.
                assert_eq!(
                    moved.restore_boot(session, transport, &mut *card),
                    Restore::Failed(restore_error),
                    "{wrong:?}"
                );
                assert_eq!(card.requests.len(), requests, "{wrong:?}");
                transport.shut_down();
                assert_eq!(stop(card, session, Some(unload)), Ok(()), "{wrong:?}");
                card.assert_restored();
            });
        }
    }

    #[test]
    fn a_guarded_move_refuses_a_rail_readback_that_misses_the_target() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        // LOGIC does not move: the reply is inside the guard's window but not the pending target.
        card.stuck_rail = Some(0);
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let mut moved = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(1_037_000, [681_250; 2]),
            )
            .unwrap();
            let outcome = *moved.outcome();
            assert!(!outcome.moved && outcome.changed && !outcome.restored);
            assert_eq!(outcome.error, Some(MoveError::Reply(READ_RAIL.1)));
            assert_eq!(
                outcome.restore_error,
                Some(MoveError::Reply(STOP_CONTROLLERS.1))
            );
            assert_eq!(moved.position(), Position::Unknown);
            assert!(!moved.may_stop());
            assert_eq!(card.rails_uv, [668_750, 681_250]);
            assert!(session.distrusted() && !session.pmu_runs());
            let requests = card.requests.len();
            assert_eq!(
                moved.restore_boot(session, transport, &mut *card),
                Restore::Failed(MoveError::Reply(STOP_CONTROLLERS.1))
            );
            assert_eq!(card.requests.len(), requests);
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn restoring_the_session_boot_point_works_after_several_moves() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);

        // Without a signed session nothing is sent.
        let mut fresh_card = Card::new();
        let mut fresh_session = Session::default();
        let mut fresh_transport = Transport::default();
        assert_eq!(
            restore_card_boot(
                &mut fresh_session,
                &mut fresh_transport,
                &mut fresh_card,
                &tables,
                &rails,
                &Boot {
                    snapshot: BootSnapshot {
                        rails_uv: RAILS_AT_REST,
                        clocks_khz: BOOT_CLOCKS,
                    },
                    point: Point::new(tables.plan(), 810_000, &rails, RAILS_AT_REST).unwrap(),
                },
            ),
            Restore::NotReady
        );
        assert!(fresh_card.requests.is_empty());

        let mut card = Card::new();
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            // First move: boot A -> rung B. Save the session boot point A.
            let first = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(1_037_000, [681_250; 2]),
            )
            .unwrap();
            let boot_a = *first.boot();
            assert_eq!(boot_a.point().clocks_khz(), BOOT_CLOCKS);
            // Second move: boot B -> high point C. Its own boot is B, not the session boot.
            let second = move_card(
                session,
                transport,
                &mut *card,
                &tables,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                target(u32::MAX, HIGH_UV),
            )
            .unwrap();
            assert_eq!(second.position(), Position::Target);
            assert_ne!(second.boot().point().clocks_khz(), BOOT_CLOCKS);
            assert_eq!(card.rails_uv, HIGH_UV);
            assert_eq!(card.survey_clocks_khz, tables.plan().point_khz(u32::MAX));

            // Restoring A from C goes clocks first (a fall) and verifies rails and all four
            // clocks of A.
            let before = card.requests.len();
            assert_eq!(
                restore_card_boot(session, transport, &mut *card, &tables, &rails, &boot_a,),
                Restore::Restored
            );
            assert_eq!(card.rails_uv, RAILS_AT_REST);
            assert_eq!(card.survey_clocks_khz, BOOT_CLOCKS);
            assert!(card.requests.len() > before);
            assert!(session.pmu_runs() && !session.distrusted());
            assert!(transport.is_ready());
            // Already at boot: only the read-only snapshot is read, no write is sent.
            let writes_at_boot = write_kinds(card).len();
            assert_eq!(
                restore_card_boot(session, transport, &mut *card, &tables, &rails, &boot_a,),
                Restore::NotNeeded
            );
            assert_eq!(write_kinds(card).len(), writes_at_boot);
            finish(card, session, unload, transport);
        });
    }

    #[test]
    fn the_guard_window_refuses_an_out_of_window_target_before_the_transport() {
        let image = p100_image();
        let tables = card_tables(&image).unwrap();
        let rails = rails(&tables);
        let mut card = Card::new();
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let started = card.requests.len();
            // A window at the boot rails only: the sanity check of a higher target is refused by
            // the guard before anything reaches the transport.
            let boot_uv = RAILS_AT_REST;
            let mut guard = VoltageGuard::new(boot_uv, boot_uv, boot_uv).unwrap();
            let target_point = Point::new(tables.plan(), 1_037_000, &rails, [681_250; 2]).unwrap();
            let mut message = [0u8; MESSAGE_BYTES];
            let stopped = {
                let mut post = session.post_start_write(transport, &mut guard).unwrap();
                let mut firmware = PostStartFirmware::new(&mut post, card);
                gp100_operating_point::move_to(
                    &mut firmware,
                    &mut message,
                    boot_uv,
                    &target_point,
                    Arrival::FULL,
                )
            };
            assert_eq!(
                stopped,
                Err(gp100_operating_point::Stopped {
                    error: MoveError::Reply(CHECK.1),
                    changed: false,
                })
            );
            assert_eq!(
                card.requests[started..],
                [(STOP_CONTROLLERS.0, STOP_CONTROLLERS.1, 3, 0)]
            );
            assert_eq!(card.rails_uv, RAILS_AT_REST);
            assert!(!session.distrusted() && session.pmu_runs());
            assert!(transport.is_ready());
            finish(card, session, unload, transport);
        });
    }
}
