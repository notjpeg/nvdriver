extern crate std;

use super::*;
use crate::gpu::gp100_app_clock::{floor_rung, AppClock, COOLDOWN_MS, FREQUENCIES};
use crate::gpu::gp100_clock_plan::tests::p100_plan;
use crate::gpu::gp100_idle::Change as IdleChange;
use crate::gpu::gp100_power_cap::{Decision, LOST_S, UP_HOLD_BACK_S, WINDOW};
use crate::gpu::gp100_thermal::Decision as ThermalDecision;
use std::vec;
use std::vec::Vec;

const BOOT_UV: [u32; 2] = [681_250, 687_500];

fn ready_state() -> State {
    State {
        enabled: true,
        ready: true,
        pwr_cap: false,
        reading_fresh: false,
        guard_trip: false,
        distrusted: false,
        app_clock: AppClock::DEFAULT,
        held_rung: 0,
        target_rung: 0,
        governor_ceiling: NO_RUNG,
    }
}

fn rungs() -> Vec<Rung> {
    let plan = p100_plan();
    let mut table = vec![[0u32; 4]; MAX_RUNGS];
    let count = fill_rungs(&plan, &mut table);
    table.truncate(count);
    table
}

fn boot_coords(rung: &Rung) -> [u32; 4] {
    *rung
}

fn app_limit(mhz2: u16) -> u32 {
    u32::from(mhz2) * 1000
}

struct FakePath {
    moves: Vec<(usize, u32, [u32; 2])>,
    restores: usize,
    outcome: MoveOutcome,
    restore_result: Restore,
    fail_after: Option<usize>,
}

impl FakePath {
    fn new(outcome: MoveOutcome) -> Self {
        Self {
            moves: Vec::new(),
            restores: 0,
            outcome,
            restore_result: Restore::Restored,
            fail_after: None,
        }
    }
}

impl MovePath for FakePath {
    fn move_to(&mut self, rung: usize, gpc2_khz: u32, rails_uv: [u32; 2]) -> MoveOutcome {
        self.moves.push((rung, gpc2_khz, rails_uv));
        if self.fail_after.is_some_and(|n| self.moves.len() > n) {
            return MoveOutcome::Refused;
        }
        self.outcome
    }

    fn restore_boot(&mut self) -> Restore {
        self.restores += 1;
        self.restore_result
    }
}

#[test]
fn plan_readiness_is_opt_in_signed_ready_and_not_distrusted() {
    let mut state = State::NEW;
    assert!(!state.plan_ready());
    assert!(!state.power_governor_ready());
    let mut params = vec![0u8; gp100_app_clock::CONTROL_BYTES];
    params[4] = 1;
    params[gp100_app_clock::APP_CLOCK_OFFSET..gp100_app_clock::APP_CLOCK_OFFSET + 2]
        .copy_from_slice(&2227u16.to_le_bytes());
    let sent = params.clone();
    // Default off: the controls keep the NOT_SUPPORTED refusal for any input.
    assert_eq!(
        set_app_clock(&mut state, &mut params),
        status::NOT_SUPPORTED
    );
    assert_eq!(params, sent);
    assert_eq!(
        set_app_clock_enable(&mut state, &mut [1, 1, 0]),
        status::NOT_SUPPORTED
    );
    assert_eq!(state, State::NEW);

    // Every readiness condition is required, one at a time.
    let mut enabled = ready_state();
    enabled.ready = false;
    assert!(!enabled.plan_ready());
    assert_eq!(
        set_app_clock(&mut enabled, &mut params),
        status::NOT_SUPPORTED
    );
    let mut unheld = ready_state();
    unheld.held_rung = NO_RUNG;
    assert!(!unheld.plan_ready(), "no boot rung held yet");
    assert_eq!(
        set_app_clock(&mut unheld, &mut params),
        status::NOT_SUPPORTED
    );
    let mut tripped = ready_state();
    tripped.guard_trip = true;
    assert!(!tripped.plan_ready());
    let mut distrusted = ready_state();
    distrusted.distrusted = true;
    assert!(!distrusted.plan_ready());
    let mut powered = ready_state();
    powered.pwr_cap = true;
    assert!(powered.plan_ready());
    assert!(!powered.power_governor_ready(), "no fresh reading yet");
    powered.reading_fresh = true;
    assert!(powered.power_governor_ready());

    // apply_runtime updates the runtime fields and keeps the control-owned app clock.
    let mut state = ready_state();
    state.app_clock.requested_mhz2 = 2227;
    state.app_clock.enabled = true;
    let status = RuntimeStatus {
        enabled: true,
        ready: false,
        pwr_cap: true,
        reading_fresh: true,
        guard_trip: false,
        distrusted: true,
        held_rung: 4,
        target_rung: 6,
        governor_ceiling: 3,
    };
    state.apply_runtime(status);
    assert_eq!(state.app_clock.requested_mhz2, 2227);
    assert!(state.app_clock.enabled);
    assert_eq!(state.runtime(), status);
    assert!(!state.plan_ready());
}

#[test]
fn controls_validate_after_readiness_and_store_only_on_success() {
    let mut state = ready_state();
    // Short -> INVALID_PARAM_STRUCT, and nothing stored.
    let mut short =
        vec![0u8; gp100_app_clock::CONTROL_HEADER + gp100_app_clock::CONTROL_STRIDE - 1];
    short[4] = 1;
    assert_eq!(
        set_app_clock(&mut state, &mut short),
        status::INVALID_PARAM_STRUCT
    );
    assert_eq!(state.app_clock, AppClock::DEFAULT);

    // No vpstate 0 -> INVALID_ARGUMENT.
    let mut control = vec![0u8; gp100_app_clock::CONTROL_BYTES];
    control[4] = 0x7e;
    assert_eq!(
        set_app_clock(&mut state, &mut control),
        status::INVALID_ARGUMENT
    );
    assert_eq!(state.app_clock, AppClock::DEFAULT);

    // Zero and not-listed -> INVALID_ARGUMENT.
    control[4] = 1;
    assert_eq!(
        set_app_clock(&mut state, &mut control),
        status::INVALID_ARGUMENT
    );
    assert_eq!(state.app_clock, AppClock::DEFAULT);
    control[gp100_app_clock::APP_CLOCK_OFFSET..gp100_app_clock::APP_CLOCK_OFFSET + 2]
        .copy_from_slice(&2226u16.to_le_bytes());
    assert_eq!(
        set_app_clock(&mut state, &mut control),
        status::INVALID_ARGUMENT
    );
    assert_eq!(state.app_clock, AppClock::DEFAULT);

    // A listed value is accepted and stored.
    for listed in [FREQUENCIES[0], 2227, 2379, 3822] {
        control[gp100_app_clock::APP_CLOCK_OFFSET..gp100_app_clock::APP_CLOCK_OFFSET + 2]
            .copy_from_slice(&listed.to_le_bytes());
        assert_eq!(set_app_clock(&mut state, &mut control), status::OK);
        assert_eq!(state.app_clock.requested_mhz2, listed);
    }
    // The enable: short is INVALID_PARAM_STRUCT, 3 bytes toggles.
    assert_eq!(
        set_app_clock_enable(&mut state, &mut [1, 1]),
        status::INVALID_PARAM_STRUCT
    );
    assert!(!state.app_clock.enabled);
    assert_eq!(set_app_clock_enable(&mut state, &mut [1, 1, 0]), status::OK);
    assert!(state.app_clock.enabled);
    assert_eq!(set_app_clock_enable(&mut state, &mut [0, 1, 0]), status::OK);
    assert!(!state.app_clock.enabled);
}

#[test]
fn vpstates_control_echoes_the_requested_clock_only_when_the_plan_holds() {
    let mut state = ready_state();
    state.app_clock.requested_mhz2 = 2227;
    let mut control = vec![0u8; gp100_app_clock::CONTROL_BYTES];
    assert_eq!(vpstates_control(&state, &mut control), status::OK);
    let echoed = u16::from_le_bytes(
        control[gp100_app_clock::APP_CLOCK_OFFSET..gp100_app_clock::APP_CLOCK_OFFSET + 2]
            .try_into()
            .unwrap(),
    );
    assert_eq!(echoed, 2227);

    // With the plan not ready, the existing static GP100 reply is kept (2379).
    let mut static_reply = vec![0u8; gp100_app_clock::CONTROL_BYTES];
    assert_eq!(State::NEW.runtime(), RuntimeStatus::OFF);
    assert!(!State::NEW.plan_ready());
    let mut off = State::NEW;
    off.app_clock.requested_mhz2 = 2227;
    assert_eq!(vpstates_control(&off, &mut static_reply), status::OK);
    let echoed = u16::from_le_bytes(
        static_reply[gp100_app_clock::APP_CLOCK_OFFSET..gp100_app_clock::APP_CLOCK_OFFSET + 2]
            .try_into()
            .unwrap(),
    );
    assert_eq!(echoed, gp100_app_clock::DEFAULT_MHZ2);
    // Short block refused.
    let mut short = vec![0u8; gp100_app_clock::CONTROL_BYTES - 1];
    assert_eq!(
        vpstates_control(&state, &mut short),
        status::INVALID_PARAM_STRUCT
    );
}

#[test]
fn fill_rungs_gives_the_recorded_plan_ladder_in_order() {
    let plan = p100_plan();
    let mut table = vec![[0u32; 4]; MAX_RUNGS];
    let count = fill_rungs(&plan, &mut table);
    assert!(count > 1 && count <= MAX_RUNGS);
    let table = &table[..count];
    assert!(table.windows(2).all(|pair| pair[0][0] < pair[1][0]));
    assert_eq!(table[0], plan.point_khz(0));
    assert_eq!(table[count - 1], plan.point_khz(u32::MAX));
    // Every rung is the plan's point for its GPC clock.
    for rung in table {
        assert_eq!(*rung, plan.point_khz(rung[0]));
    }
    // A buffer shorter than the ladder is filled up to its length, never past it.
    let mut short = [[0u32; 4]; 3];
    assert_eq!(fill_rungs(&plan, &mut short), 3);
}

#[test]
fn an_enabled_application_limit_moves_once_and_holds() {
    let rungs = rungs();
    let boot = gp100_app_clock::target_rung(&rungs, rungs.len() - 1, Some(app_limit(2227)), false);
    let limit = gp100_app_clock::target_rung(&rungs, rungs.len() - 1, Some(app_limit(1113)), false);
    // The chosen boot rung is above the limit's rung (which clamps at the floor).
    assert!(limit < boot);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let input = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 1113,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let mut path = FakePath::new(MoveOutcome::Moved);
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_from as usize, boot);
    assert_eq!(decision.move_to as usize, limit);
    assert_eq!(path.moves.len(), 1);
    assert_eq!(path.moves[0], (limit, rungs[limit][0], BOOT_UV));
    assert_eq!(usize::from(hold.held()), limit);
    // A second tick holds the same rung and sends nothing.
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(path.moves.len(), 1);
}

#[test]
fn without_an_enabled_limit_the_hold_stays_at_its_boot_rung() {
    let rungs = rungs();
    let boot = gp100_app_clock::limit_rung(&rungs, rungs.len() - 1, Some(2_227_000));
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let input = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    for _ in 0..3 {
        let decision = hold.tick(&rungs, input, &mut path);
        assert_eq!(decision.move_outcome, 0);
    }
    assert!(path.moves.is_empty());
    assert_eq!(usize::from(hold.held()), boot);
}

#[test]
fn governor_lowers_ceiling_at_most_to_the_floor_and_warns_there() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    // Start a few rungs above the floor so the governor can step down.
    let boot = (floor + 5).min(rungs.len() - 1);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let input = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: Some(150_000),
        reading_mw: Some(200_000),
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let mut saw_down = false;
    let mut saw_floor = false;
    for _ in 0..(WINDOW * (rungs.len() + 5)) {
        let decision = hold.tick(&rungs, input, &mut path);
        if let Some(Decision::Down { .. }) = decision.governor {
            saw_down = true;
        }
        if let Some(Decision::Floor { rung, .. }) = decision.governor {
            saw_floor = true;
            assert_eq!(rung, floor);
        }
        assert!(usize::from(hold.held()) >= floor);
        for &(target, _, _) in &path.moves {
            assert!(target >= floor, "target {target} below floor {floor}");
        }
    }
    assert!(saw_down);
    assert!(saw_floor);
    assert_eq!(usize::from(hold.held()), floor);
    assert_eq!(hold.ceiling() as usize, floor);
    // Once at the floor no more moves are sent even when still over the cap.
    let moves = path.moves.len();
    for _ in 0..(WINDOW * 3) {
        hold.tick(&rungs, input, &mut path);
    }
    assert_eq!(path.moves.len(), moves);
}

#[test]
fn governor_lost_reading_holds_and_warns_never_raises() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let active = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: Some(150_000),
        reading_mw: Some(200_000),
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    // Settle one step down so a ceiling exists.
    for _ in 0..WINDOW {
        hold.tick(&rungs, active, &mut path);
    }
    let held = hold.held();
    let ceiling_for_loss = hold.ceiling();
    assert!(ceiling_for_loss != NO_RUNG);
    assert!(usize::from(held) <= boot);

    // Lost reading: after LOST_S ticks the governor warns and holds the ceiling.
    let lost = HoldInput {
        reading_mw: None,
        ..active
    };
    let mut warned = false;
    let mut held_for_loss = ceiling_for_loss;
    for _ in 0..(LOST_S as usize + 5) {
        let decision = hold.tick(&rungs, lost, &mut path);
        if let Some(Decision::Lost {
            ceiling: lost_ceiling,
        }) = decision.governor
        {
            warned = true;
            assert_eq!(lost_ceiling.map_or(NO_RUNG, |c| c as u16), ceiling_for_loss);
        }
        assert!(hold.ceiling() <= held_for_loss);
        held_for_loss = hold.ceiling();
    }
    assert!(warned);
    assert!(hold.ceiling() != NO_RUNG);
    // Never raises while the reading stays lost.
    assert_eq!(usize::from(hold.held()), usize::from(held));

    // A returning reading below the cap by the margin steps up after UP_HOLD_S ticks.
    let low = HoldInput {
        reading_mw: Some(100_000),
        ..active
    };
    let mut saw_raise = false;
    for _ in 0..(UP_HOLD_BACK_S as usize + WINDOW + 2) {
        let decision = hold.tick(&rungs, low, &mut path);
        if let Some(Decision::Up { .. } | Decision::Released { .. }) = decision.governor {
            saw_raise = true;
            break;
        }
    }
    assert!(saw_raise);
    assert!(usize::from(hold.held()) > usize::from(held));
}

#[test]
fn governor_cap_cleared_releases_the_ceiling_and_returns_to_the_base_rung() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let active = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: Some(150_000),
        reading_mw: Some(200_000),
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    for _ in 0..WINDOW {
        hold.tick(&rungs, active, &mut path);
    }
    assert!(hold.ceiling() != NO_RUNG);
    assert!(usize::from(hold.held()) < boot);

    // Clearing the cap releases the ceiling at once and returns to the boot rung.
    let cleared = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 2_000,
    };
    let decision = hold.tick(&rungs, cleared, &mut path);
    assert_eq!(decision.governor, Some(Decision::Released { mean_mw: 0 }));
    assert_eq!(hold.ceiling(), NO_RUNG);
    assert_eq!(usize::from(hold.held()), boot);

    // Setting the limit to the board default is the same None cap and releases too.
    for _ in 0..WINDOW {
        hold.tick(&rungs, active, &mut path);
    }
    assert!(hold.ceiling() != NO_RUNG);
    let default_cap = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: Some(200_000),
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 3_000,
    };
    let decision = hold.tick(&rungs, default_cap, &mut path);
    assert_eq!(decision.governor, Some(Decision::Released { mean_mw: 0 }));
    assert_eq!(hold.ceiling(), NO_RUNG);
    assert_eq!(usize::from(hold.held()), boot);
}

#[test]
fn a_refused_move_blocks_the_rung_and_stops_up_moves_until_the_limit_changes() {
    let rungs = rungs();
    let boot = rungs.len() - 1;
    let target = gp100_app_clock::target_rung(&rungs, boot, Some(app_limit(2379)), false);
    assert!(target > floor_rung(&rungs) && target < boot);
    let limit = gp100_app_clock::target_rung(&rungs, boot, Some(app_limit(2227)), false);
    assert!(limit < target);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Refused);
    let input = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 2379,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(path.moves.len(), 1);
    assert_eq!(path.moves[0].0, target);
    // The same target is not tried again while the limit is unchanged.
    for _ in 0..5 {
        let decision = hold.tick(&rungs, input, &mut path);
        assert_eq!(decision.move_outcome, 0);
    }
    assert_eq!(path.moves.len(), 1);
    // A different limit lifts the block and tries the new rung.
    let changed = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 2227,
            enabled: true,
        },
        ..input
    };
    path.outcome = MoveOutcome::Moved;
    let decision = hold.tick(&rungs, changed, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(path.moves.len(), 2);
    assert_eq!(path.moves[1].0, limit);
}

#[test]
fn a_guard_trip_stops_moves_and_restore_returns_to_boot() {
    let rungs = rungs();
    let boot = gp100_app_clock::target_rung(&rungs, rungs.len() - 1, Some(app_limit(2227)), false);
    let limit = gp100_app_clock::target_rung(&rungs, rungs.len() - 1, Some(app_limit(1113)), false);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let input = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 1113,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let mut path = FakePath::new(MoveOutcome::GuardTrip);
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 3);
    assert!(hold.guard_trip());
    assert_eq!(usize::from(hold.held()), boot, "a guard trip does not move");
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(path.moves.len(), 1);
    // The path's restore handles the verification; the hold never claims the boot rung itself.
    path.restore_result = Restore::Restored;
    assert_eq!(hold.restore(&mut path), Restore::Restored);
    assert_eq!(path.restores, 1);

    // A verified move restores the boot point at teardown and is then NotNeeded.
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    assert_eq!(hold.tick(&rungs, input, &mut path).move_outcome, 1);
    assert_eq!(usize::from(hold.held()), limit);
    assert_eq!(hold.restore(&mut path), Restore::Restored);
    assert_eq!(usize::from(hold.held()), boot);
    assert_eq!(path.restores, 1);
    assert_eq!(hold.restore(&mut path), Restore::NotNeeded);
    assert_eq!(path.restores, 1);
    // A failed restore marks the hold stopped.
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    hold.tick(&rungs, input, &mut path);
    path.restore_result = Restore::NotReady;
    assert_eq!(hold.restore(&mut path), Restore::NotReady);
    assert!(hold.guard_trip());
}

#[test]
fn a_missing_allow_move_temperature_skips_the_move_but_keeps_the_target() {
    let rungs = rungs();
    let boot = gp100_app_clock::target_rung(&rungs, rungs.len() - 1, Some(app_limit(2227)), false);
    let limit = gp100_app_clock::target_rung(&rungs, rungs.len() - 1, Some(app_limit(1113)), false);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let input = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 1113,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: false,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let mut path = FakePath::new(MoveOutcome::Moved);
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(decision.target as usize, limit);
    assert!(path.moves.is_empty());
    assert_eq!(usize::from(hold.held()), boot);
}

#[test]
fn a_refused_or_failed_rung_is_retried_after_the_cooldown() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = floor + 1;
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    // First move down to the floor so a move back up to the boot rung is allowed.
    let down = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 1113,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 500,
    };
    let decision = hold.tick(&rungs, down, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(usize::from(hold.held()), floor);
    let input = HoldInput {
        app_clock: AppClock {
            requested_mhz2: FREQUENCIES[FREQUENCIES.len() - 1],
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    path.outcome = MoveOutcome::Refused;
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(decision.move_to as usize, boot);
    assert_eq!(path.moves.len(), 2);
    // The failed move up lowered the move ceiling below the rung it failed at: the target is
    // the rung held, and nothing is retried while the cooldown runs.
    let early = HoldInput {
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000 + COOLDOWN_MS - 1,
        ..input
    };
    let decision = hold.tick(&rungs, early, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(decision.target as usize, floor);
    assert_eq!(path.moves.len(), 2);
    // After the cooldown the ceiling lifts and the same limit tries the boot rung again.
    path.outcome = MoveOutcome::Moved;
    let after = HoldInput {
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000 + COOLDOWN_MS,
        ..input
    };
    let decision = hold.tick(&rungs, after, &mut path);
    assert_eq!(decision.target as usize, boot);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(path.moves.len(), 3);
    assert_eq!(path.moves[2].0, boot);
    assert_eq!(usize::from(hold.held()), boot);
}

#[test]
fn a_target_above_the_boot_rung_is_refused() {
    let rungs = rungs();
    // Rung 0 is the recorded idle point (405 MHz shown = 810 MHz doubled).
    assert_eq!(rungs[0][0], 810_000);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[0]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let idle = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 2227,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    // 1113 MHz shown above an idle 405 MHz boot: refused, the plan holds the boot rung.
    for tick in 0..3 {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                temperature_c: Some(25),
                work: false,
                now_ms: 1_000 + tick,
                ..idle
            },
            &mut path,
        );
        assert_eq!(decision.target, 0);
        assert_eq!(decision.move_to, NO_RUNG);
        assert_eq!(decision.move_outcome, 0);
    }
    assert!(path.moves.is_empty());
    assert_eq!(usize::from(hold.held()), 0);

    // A boot rung at or above the requested one moves down (or stays) and never past boot.
    let boot = rungs.len() - 1;
    let lower = gp100_app_clock::target_rung(&rungs, boot, Some(app_limit(2227)), false);
    assert!(lower < boot && lower > 0);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let down = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 2227,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let decision = hold.tick(&rungs, down, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to as usize, lower);
    assert_eq!(path.moves[0], (lower, rungs[lower][0], BOOT_UV));
    // A request above the boot rung returns at most to the boot rung, never above it.
    let high = HoldInput {
        app_clock: AppClock {
            requested_mhz2: FREQUENCIES[FREQUENCIES.len() - 1],
            enabled: true,
        },
        temperature_c: Some(25),
        work: false,
        now_ms: 2_000,
        ..down
    };
    let decision = hold.tick(&rungs, high, &mut path);
    assert_eq!(decision.target as usize, boot);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to as usize, boot);
    assert_eq!(usize::from(hold.held()), boot);
    // At the boot rung the same request stays there.
    let moves = path.moves.len();
    let decision = hold.tick(&rungs, high, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(path.moves.len(), moves);
    assert_eq!(usize::from(hold.held()), boot);
}

#[test]
fn a_rail_raise_allows_a_target_above_the_boot_rung() {
    let rungs = rungs();
    let boot = rungs.len() - 1;
    let expected = gp100_app_clock::target_rung(&rungs, boot, Some(app_limit(2227)), false);
    assert!(expected > 0 && expected < boot);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[0]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let request = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 2227,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    // The default (`gp100_plan_rails=0`) holds the boot rung: no target above boot.
    let decision = hold.tick(&rungs, request, &mut path);
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 0);
    assert!(path.moves.is_empty());

    // With the rail raise the same request may target a rung above the boot rung.
    hold.allow_above_boot(true);
    let decision = hold.tick(&rungs, request, &mut path);
    assert_eq!(decision.target as usize, expected);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to as usize, expected);
    assert_eq!(path.moves[0], (expected, rungs[expected][0], BOOT_UV));
    assert_eq!(usize::from(hold.held()), expected);

    // With the rail raise off again the boot-rung clamp returns and the hold moves back down.
    hold.allow_above_boot(false);
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 2_000,
            ..request
        },
        &mut path,
    );
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, 0);
    assert_eq!(path.moves[1], (0, rungs[0][0], BOOT_UV));
    assert_eq!(usize::from(hold.held()), 0);
}

#[test]
fn a_refused_down_move_is_blocked_until_the_cooldown_expires() {
    let rungs = rungs();
    let boot = rungs.len() - 1;
    let floor = floor_rung(&rungs);
    assert!(boot > floor);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let input = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 1113,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 5_000,
    };
    let mut path = FakePath::new(MoveOutcome::Refused);
    let decision = hold.tick(&rungs, input, &mut path);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(decision.move_to as usize, floor);
    assert_eq!(path.moves.len(), 1);
    assert_eq!(hold.ceiling(), NO_RUNG);
    // The refused rung is not tried again while blocked.
    let early = HoldInput {
        temperature_c: Some(25),
        work: false,
        now_ms: 5_000 + COOLDOWN_MS - 1,
        ..input
    };
    assert_eq!(hold.tick(&rungs, early, &mut path).move_outcome, 0);
    assert_eq!(path.moves.len(), 1);
    // After the cooldown the rung is tried again.
    path.outcome = MoveOutcome::Moved;
    let after = HoldInput {
        temperature_c: Some(25),
        work: false,
        now_ms: 5_000 + COOLDOWN_MS,
        ..input
    };
    let decision = hold.tick(&rungs, after, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(path.moves.len(), 2);
    assert_eq!(path.moves[1].0, floor);
    assert_eq!(usize::from(hold.held()), floor);
}

#[test]
fn a_refused_thermal_down_move_is_retried_on_the_next_tick() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    assert!(boot > floor);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Refused);
    let input = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(82),
        work: false,
        now_ms: 1_000,
    };
    // Two hot readings do not trip; the third engages the ceiling and is refused at the floor.
    for tick in 0..2u64 {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                now_ms: 1_000 + tick * 1_000,
                ..input
            },
            &mut path,
        );
        assert_eq!(decision.move_outcome, 0);
    }
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 3_000,
            ..input
        },
        &mut path,
    );
    assert_eq!(
        decision.thermal,
        Some(ThermalDecision::Engaged { celsius: 82 })
    );
    assert_eq!(decision.target as usize, floor);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(path.moves.len(), 1);
    // The thermal ceiling is not held off for the application clock cooldown: the next tick
    // tries the floor again and holds it.
    path.outcome = MoveOutcome::Moved;
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 4_000,
            ..input
        },
        &mut path,
    );
    assert_eq!(decision.target as usize, floor);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(path.moves.len(), 2);
    assert_eq!(path.moves[1].0, floor);
    assert_eq!(usize::from(hold.held()), floor);
}

#[test]
fn a_refused_idle_down_move_is_retried_on_the_next_tick() {
    let rungs = rungs();
    let boot = rungs.len() - 1;
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    hold.enable_idle(2_000);
    let mut path = FakePath::new(MoveOutcome::Refused);
    let input = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    for tick in 0..2u64 {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                now_ms: 1_000 + tick * 1_000,
                ..input
            },
            &mut path,
        );
        assert_eq!(decision.idle, None);
        assert_eq!(decision.move_outcome, 0);
    }
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 3_000,
            ..input
        },
        &mut path,
    );
    assert_eq!(decision.idle, Some(IdleChange::WentIdle(2_000)));
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(path.moves.len(), 1);
    // The idle drop is not held off for the application clock cooldown: the next tick tries
    // rung 0 again and holds it.
    path.outcome = MoveOutcome::Moved;
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 4_000,
            ..input
        },
        &mut path,
    );
    assert_eq!(decision.idle, None);
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, 0);
    assert_eq!(path.moves.len(), 2);
    assert_eq!(hold.held(), 0);
}

#[test]
fn a_tick_without_a_board_power_poll_does_not_feed_the_governor() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let active = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: Some(150_000),
        reading_mw: Some(200_000),
        feed_governor: true,
        allow_move: true,
        temperature_c: Some(25),
        work: false,
        now_ms: 1_000,
    };
    let mut path = FakePath::new(MoveOutcome::Moved);
    for _ in 0..WINDOW {
        hold.tick(&rungs, active, &mut path);
    }
    let ceiling = hold.ceiling();
    assert!(ceiling != NO_RUNG);
    assert!(usize::from(hold.held()) < boot);
    let moves = path.moves.len();
    // Non-poll ticks with no fresh reading leave the governor's lost counter and ceiling alone.
    let non_poll = HoldInput {
        cap_mw: Some(150_000),
        reading_mw: None,
        feed_governor: false,
        ..active
    };
    for tick in 0..(LOST_S as u64 + 5) {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                temperature_c: Some(25),
                work: false,
                now_ms: 2_000 + tick * 1_000,
                ..non_poll
            },
            &mut path,
        );
        assert_eq!(decision.governor, None);
        assert_eq!(hold.ceiling(), ceiling);
    }
    assert_eq!(path.moves.len(), moves);
    // Poll ticks that keep reporting a lost reading warn and hold the same ceiling.
    let lost = HoldInput {
        feed_governor: true,
        ..non_poll
    };
    let mut warned = false;
    for tick in 0..(LOST_S as u64 + 2) {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                temperature_c: Some(25),
                work: false,
                now_ms: 10_000 + tick * 1_000,
                ..lost
            },
            &mut path,
        );
        if let Some(Decision::Lost { ceiling: held }) = decision.governor {
            warned = true;
            assert_eq!(held.map_or(NO_RUNG, |c| c as u16), ceiling);
        }
        assert_eq!(hold.ceiling(), ceiling);
    }
    assert!(warned);
}

/// Pushes `temperature_c` at `now_ms` with no application clock limit and no board power poll.
fn thermal_tick(
    hold: &mut Hold,
    rungs: &[Rung],
    path: &mut FakePath,
    temperature_c: Option<u32>,
    now_ms: u64,
) -> HoldDecision {
    hold.tick(
        rungs,
        HoldInput {
            app_clock: AppClock::DEFAULT,
            cap_mw: None,
            reading_mw: None,
            feed_governor: false,
            temperature_c,
            work: false,
            allow_move: true,
            now_ms,
        },
        path,
    )
}

#[test]
fn the_thermal_ceiling_clamps_to_the_floor_and_holds_through_hysteresis() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    assert!(boot > floor);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    // Two readings at 82 C do not trip; the third in a row engages and moves to the floor.
    let first = thermal_tick(&mut hold, &rungs, &mut path, Some(82), 1_000);
    assert_eq!(first.thermal, None);
    assert_eq!(first.target as usize, boot);
    assert_eq!(first.move_outcome, 0);
    let second = thermal_tick(&mut hold, &rungs, &mut path, Some(83), 2_000);
    assert_eq!(second.thermal, None);
    assert_eq!(second.move_outcome, 0);
    let engaged = thermal_tick(&mut hold, &rungs, &mut path, Some(82), 3_000);
    assert_eq!(
        engaged.thermal,
        Some(ThermalDecision::Engaged { celsius: 82 })
    );
    assert_eq!(engaged.target as usize, floor);
    assert_eq!(engaged.move_outcome, 1);
    assert_eq!(engaged.move_to as usize, floor);
    assert!(hold.thermal_engaged());
    assert_eq!(usize::from(hold.held()), floor);
    // 78 C is not 5 C under 82 C: the ceiling is held for as long as it lasts.
    for second in 0..60u64 {
        let decision = thermal_tick(
            &mut hold,
            &rungs,
            &mut path,
            Some(78),
            4_000 + second * 1_000,
        );
        assert_eq!(decision.thermal, None);
        assert_eq!(decision.target as usize, floor);
        assert_eq!(decision.move_outcome, 0);
    }
    // 77 C for 30 s releases; the plan returns to the boot rung (never above it) in that tick.
    let cool_start = 100_000;
    let mut released = None;
    for second in 0..31u64 {
        let decision = thermal_tick(
            &mut hold,
            &rungs,
            &mut path,
            Some(77),
            cool_start + second * 1_000,
        );
        if let Some(ThermalDecision::Released { celsius, peak, ms }) = decision.thermal {
            assert_eq!((celsius, peak, ms), (77, 82, cool_start + 30_000 - 3_000));
            assert_eq!(decision.target as usize, boot);
            assert_eq!(decision.move_outcome, 1);
            released = Some(second);
        } else {
            assert_eq!(decision.target as usize, floor);
            assert_eq!(decision.move_outcome, 0);
        }
    }
    assert_eq!(released, Some(30));
    assert!(!hold.thermal_engaged());
    assert_eq!(usize::from(hold.held()), boot);
    let back = thermal_tick(&mut hold, &rungs, &mut path, Some(77), cool_start + 31_000);
    assert_eq!(back.target as usize, boot);
    assert_eq!(back.move_outcome, 0);
}

#[test]
fn an_invalid_temperature_refuses_the_move_and_keeps_the_thermal_ceiling() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    let low = HoldInput {
        app_clock: AppClock {
            requested_mhz2: 1113,
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        temperature_c: None,
        work: false,
        allow_move: true,
        now_ms: 1_000,
    };
    // An invalid (PRI/unreadable) temperature refuses the move even with `allow_move`.
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    let decision = hold.tick(&rungs, low, &mut path);
    assert_eq!(decision.thermal, Some(ThermalDecision::Lost));
    assert_eq!(decision.move_outcome, 0);
    assert!(path.moves.is_empty());
    // The next valid reading moves as the limit asks.
    let valid = HoldInput {
        temperature_c: Some(25),
        now_ms: 2_000,
        ..low
    };
    let decision = hold.tick(&rungs, valid, &mut path);
    assert_eq!(decision.thermal, None);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(usize::from(hold.held()), floor);

    // Engaged: invalid readings hold the ceiling and never release it.
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    let mut path = FakePath::new(MoveOutcome::Moved);
    for tick in 0..3 {
        thermal_tick(&mut hold, &rungs, &mut path, Some(82), 1_000 + tick * 1_000);
    }
    assert!(hold.thermal_engaged());
    for tick in 0..60u64 {
        let decision = thermal_tick(&mut hold, &rungs, &mut path, None, 10_000 + tick * 1_000);
        assert_eq!(decision.target as usize, floor);
        assert_eq!(decision.move_outcome, 0);
        assert_eq!(
            decision.thermal,
            (tick == 0).then_some(ThermalDecision::Lost)
        );
    }
    assert!(hold.thermal_engaged());
    let mut released = false;
    for tick in 0..31u64 {
        let decision = thermal_tick(
            &mut hold,
            &rungs,
            &mut path,
            Some(77),
            100_000 + tick * 1_000,
        );
        released |= matches!(decision.thermal, Some(ThermalDecision::Released { .. }));
    }
    assert!(released);
    assert!(!hold.thermal_engaged());
}

#[test]
fn idle_drops_to_rung_0_and_wakes_never_above_the_boot_rung() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = rungs.len() - 1;
    assert!(boot > floor && floor > 0);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    hold.enable_idle(2_000);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let high = HoldInput {
        app_clock: AppClock {
            requested_mhz2: FREQUENCIES[FREQUENCIES.len() - 1],
            enabled: true,
        },
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        temperature_c: Some(25),
        work: false,
        allow_move: true,
        now_ms: 1_000,
    };
    // Two quiet seconds are not enough; the third moves to rung 0 (405 MHz shown).
    for tick in 0..2 {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                now_ms: 1_000 + tick * 1_000,
                ..high
            },
            &mut path,
        );
        assert_eq!(decision.idle, None);
        assert_eq!(decision.target as usize, boot);
        assert_eq!(decision.move_outcome, 0);
    }
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 3_000,
            ..high
        },
        &mut path,
    );
    assert_eq!(decision.idle, Some(IdleChange::WentIdle(2_000)));
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, 0);
    assert_eq!(path.moves[0], (0, 810_000, BOOT_UV));
    assert_eq!(hold.held(), 0);
    assert!(hold.idle());
    // The high application clock limit does not raise the idle target.
    let decision = hold.tick(
        &rungs,
        HoldInput {
            now_ms: 4_000,
            ..high
        },
        &mut path,
    );
    assert_eq!(decision.idle, None);
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 0);
    // Work wakes at once and the target returns to the boot rung at most, never above it.
    let decision = hold.tick(
        &rungs,
        HoldInput {
            work: true,
            now_ms: 5_000,
            ..high
        },
        &mut path,
    );
    assert_eq!(decision.idle, Some(IdleChange::Woke(2_000)));
    assert_eq!(decision.target as usize, boot);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to as usize, boot);
    assert_eq!(hold.held() as usize, boot);
    assert!(!hold.idle());

    // With the boot rung at rung 0 (idle boot point), a high limit never moves above it.
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[0]), BOOT_UV).unwrap();
    hold.enable_idle(0);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let awake = HoldInput {
        now_ms: 1_000,
        ..high
    };
    let decision = hold.tick(&rungs, awake, &mut path);
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 0);
    assert!(path.moves.is_empty());
}

#[test]
fn idle_and_the_thermal_ceiling_leave_the_idle_rung_at_zero() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 3).min(rungs.len() - 1);
    assert!(boot > floor && floor > 0);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    hold.enable_idle(1_000);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let input = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        temperature_c: Some(82),
        work: false,
        allow_move: true,
        now_ms: 1_000,
    };
    // Three hot readings while quiet: the thermal ceiling engages and the idle drop both
    // happen; the lowest rung wins (the thermal ceiling never raises the idle rung to the floor).
    let mut idle = false;
    for tick in 0..3u64 {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                now_ms: 1_000 + tick * 1_000,
                ..input
            },
            &mut path,
        );
        idle |= decision.idle == Some(IdleChange::WentIdle(1_000));
    }
    assert!(idle);
    assert!(hold.thermal_engaged());
    assert!(hold.idle());
    assert_eq!(hold.held(), 0);
    // Work while still hot wakes to the floor, not the boot rung.
    let decision = hold.tick(
        &rungs,
        HoldInput {
            work: true,
            now_ms: 10_000,
            ..input
        },
        &mut path,
    );
    assert_eq!(decision.target as usize, floor);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to as usize, floor);
    assert_eq!(usize::from(hold.held()), floor);
}

#[test]
fn idle_waits_for_quiet_and_wakes_on_a_rising_board_power_reading() {
    let rungs = rungs();
    let boot = rungs.len() - 1;
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    hold.enable_idle(2_000);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let base = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: true,
        temperature_c: Some(25),
        work: false,
        allow_move: true,
        now_ms: 1_000,
    };
    let tick = |hold: &mut Hold, path: &mut FakePath, reading: Option<u32>, now_ms: u64| {
        hold.tick(
            &rungs,
            HoldInput {
                reading_mw: reading,
                now_ms,
                ..base
            },
            path,
        )
    };
    // First fresh reading is only the baseline; a rising reading restarts the quiet time.
    assert_eq!(tick(&mut hold, &mut path, Some(40_000), 1_000).idle, None);
    assert_eq!(tick(&mut hold, &mut path, Some(43_000), 2_000).idle, None);
    // Stable readings: quiet since 3_000; 2 s later the card goes idle.
    assert_eq!(tick(&mut hold, &mut path, Some(43_000), 3_000).idle, None);
    assert_eq!(tick(&mut hold, &mut path, Some(43_000), 4_000).idle, None);
    let decision = tick(&mut hold, &mut path, Some(43_000), 5_000);
    assert_eq!(decision.idle, Some(IdleChange::WentIdle(2_000)));
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, 0);
    // A drop (the idle drop itself) is not activity.
    let decision = tick(&mut hold, &mut path, Some(35_000), 6_000);
    assert_eq!(decision.idle, None);
    assert_eq!(decision.target, 0);
    assert!(hold.idle());
    // A rise of the policy margin while idle wakes the card.
    let decision = tick(&mut hold, &mut path, Some(38_000), 7_000);
    assert_eq!(decision.idle, Some(IdleChange::Woke(2_000)));
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to as usize, boot);
    assert!(!hold.idle());
}

#[test]
fn idle_is_off_by_default_and_the_power_cap_ignores_the_idle_rung() {
    let rungs = rungs();
    let floor = floor_rung(&rungs);
    let boot = (floor + 4).min(rungs.len() - 1);
    let mut hold = Hold::new(&rungs, boot_coords(&rungs[boot]), BOOT_UV).unwrap();
    assert_eq!(hold.idle_after_ms(), 0);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let quiet = HoldInput {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        reading_mw: None,
        feed_governor: false,
        temperature_c: Some(25),
        work: false,
        allow_move: true,
        now_ms: 1_000,
    };
    for tick in 0..60u64 {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                now_ms: 1_000 + tick * 1_000,
                ..quiet
            },
            &mut path,
        );
        assert_eq!(decision.idle, None);
        assert_eq!(decision.target as usize, boot);
    }
    assert!(!hold.idle());
    assert!(path.moves.is_empty());

    // With the cap over the limit and idle on: the idle drop lands at rung 0 and the governor
    // does not count the idle rung against the cap.
    hold.enable_idle(1_000);
    let capped = HoldInput {
        cap_mw: Some(150_000),
        reading_mw: Some(200_000),
        feed_governor: true,
        ..quiet
    };
    let mut decisions = vec![];
    for tick in 0..WINDOW {
        let decision = hold.tick(
            &rungs,
            HoldInput {
                now_ms: 10_000 + tick as u64 * 1_000,
                ..capped
            },
            &mut path,
        );
        if let Some(decision) = decision.governor {
            decisions.push(decision);
        }
    }
    assert!(decisions.is_empty(), "{decisions:?}");
    assert_eq!(hold.ceiling(), NO_RUNG);
    assert!(hold.idle());
    assert_eq!(hold.held(), 0);
}

#[test]
fn plan_mode_from_param_is_tri_state_and_fail_closed() {
    assert_eq!(PlanMode::from_param(0), Some(PlanMode::Off));
    assert_eq!(PlanMode::from_param(1), Some(PlanMode::Force));
    assert_eq!(PlanMode::from_param(2), Some(PlanMode::Auto));
    for value in [3u32, 4, u32::MAX] {
        assert_eq!(PlanMode::from_param(value), None, "{value:#x}");
    }
}

#[test]
fn plan_mode_admits_only_exact_p100_pcie_16gb() {
    use crate::gpu::gp100_board_ids::Board;

    assert_eq!(P100_DEVICE_ID, Board::Pcie16Gb.pci_device_id());
    assert!(!PlanMode::Off.admits(P100_DEVICE_ID));
    assert!(PlanMode::Force.admits(P100_DEVICE_ID));
    assert!(PlanMode::Force.admits(0x15f8));
    assert!(PlanMode::Auto.admits(P100_DEVICE_ID));
    assert!(PlanMode::Auto.admits(0x15f8));
    for device in [0x15f7u16, 0x15f9, 0x15f0, 0x1b06, 0] {
        assert!(!PlanMode::Auto.admits(device), "{device:#x}");
        assert!(!PlanMode::Force.admits(device), "{device:#x}");
        assert!(!PlanMode::Off.admits(device), "{device:#x}");
    }
}
