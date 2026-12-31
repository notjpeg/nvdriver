use super::*;
use core::ffi::c_void;
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::gp100_app_clock;
use nv_rs_core::gpu::gp100_power_cap::{Decision, WINDOW};
use nv_rs_core::gpu::registers::RegisterIo;
use std::vec;
use std::vec::Vec;

const BOOT_UV: [u32; 2] = [681_250, 687_500];
const BOOT_RUNG: usize = 3;

/// Four rungs of a synthetic P100 ladder: 405, 556.5, 797 and 1113.5 MHz shown. The floor is
/// rung 2 (797 MHz shown), so a boot at rung 3 has room to step down and back up.
fn rung_table() -> (Heap<Rungs>, u8) {
    const TABLE: [[u32; 4]; 4] = [
        [810_000, 1_544_000, 1_544_000, 1_670_000],
        [1_113_000, 1_544_000, 1_544_000, 1_670_000],
        [1_594_000, 1_544_000, 1_544_000, 1_670_000],
        [2_227_000, 1_544_000, 1_544_000, 1_670_000],
    ];
    // SAFETY: all-zero is a valid `Rungs` (integer arrays only).
    let mut rungs = unsafe { Heap::<Rungs>::zeroed() }.unwrap();
    rungs.get().slots[..4].copy_from_slice(&TABLE);
    (rungs, 4)
}

fn plan_state(boot: usize, pwr_cap: bool, reading_fresh: bool) -> PlanState {
    let (rungs, count) = rung_table();
    let hold = {
        let slots = &rungs.as_ref().slots[..usize::from(count)];
        Hold::new(slots, slots[boot], BOOT_UV).unwrap()
    };
    PlanState {
        rungs,
        rung_count: count,
        hold,
        pwr_cap,
        reading_fresh,
        idle_after_ms: 0,
        idle_engines: IDLE_ENGINES_UNREAD,
        activity: gp100_idle::ActivityWatch::NEW,
    }
}

struct FakePath {
    moves: Vec<(usize, u32, [u32; 2])>,
    restores: usize,
    outcome: MoveOutcome,
    restore_result: Restore,
}

impl FakePath {
    fn new(outcome: MoveOutcome) -> Self {
        Self {
            moves: Vec::new(),
            restores: 0,
            outcome,
            restore_result: Restore::Restored,
        }
    }
}

impl MovePath for FakePath {
    fn move_to(&mut self, rung: usize, gpc2_khz: u32, rails_uv: [u32; 2]) -> MoveOutcome {
        self.moves.push((rung, gpc2_khz, rails_uv));
        self.outcome
    }

    fn restore_boot(&mut self) -> Restore {
        self.restores += 1;
        self.restore_result
    }
}

/// A state that already moved down from the boot rung to the floor rung.
fn moved_state() -> PlanState {
    let mut state = plan_state(BOOT_RUNG, false, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(state.hold.held(), 2);
    assert!(state.hold.moved());
    state
}

/// The plan fixture [`crate::gp100_signed_gr::retire`] tests attach to a fake signed session.
pub(crate) fn plan_for_retire(moved: bool) -> Heap<Plan> {
    let state = if moved {
        moved_state()
    } else {
        plan_state(BOOT_RUNG, false, false)
    };
    Plan::from_test_state(state).expect("test plan heap")
}

struct NullHost;

impl RegisterIo for NullHost {
    fn read32(&mut self, _: u32) -> Result<u32, NvStatus> {
        Ok(0)
    }

    fn write32(&mut self, _: u32, _: u32) -> Result<(), NvStatus> {
        Ok(())
    }
}

impl Host for NullHost {
    fn delay_us(&mut self, _: u32) {}
    fn monotonic_ns(&mut self) -> u64 {
        0
    }
    fn tick(&mut self) {}
    fn note(&mut self, _: u32, _: u32) {}
}

#[test]
fn a_poll_tick_feeds_the_governor_and_marks_the_reading_fresh() {
    let mut state = plan_state(BOOT_RUNG, true, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let view = PlanView {
        app_clock: AppClock::DEFAULT,
        cap_mw: Some(150_000),
        activity_epoch: 0,
    };
    // A non-poll tick neither changes freshness nor feeds the governor.
    let decision = state.tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.governor, None);
    assert!(!state.reading_fresh());
    assert!(path.moves.is_empty());
    // A poll tick without a reading marks it stale and feeds no reading.
    let decision = state.tick(view, Some(None), 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.governor, None);
    assert!(!state.reading_fresh());
    assert!(path.moves.is_empty());
    // Fresh readings over the cap step the ceiling down to the floor and run the move.
    let mut stepped = false;
    for tick in 0..WINDOW {
        let decision = state.tick(
            view,
            Some(Some(200_000)),
            2_000_000_000 + tick as u64 * 1_000_000_000,
            Some(25),
            false,
            true,
            false,
            true,
            &mut path,
        );
        assert!(state.reading_fresh());
        if matches!(decision.governor, Some(Decision::Down { from: 3, to: 2, .. })) {
            stepped = true;
        }
    }
    assert!(stepped);
    assert_eq!(state.hold.ceiling(), 2);
    assert_eq!(state.hold.held(), 2);
    assert_eq!(path.moves, [(2, 1_594_000, BOOT_UV)]);
    // Clearing the cap releases the ceiling and returns to the boot rung at most.
    let cleared = PlanView {
        app_clock: AppClock::DEFAULT,
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(
        cleared,
        Some(Some(200_000)),
        10_000_000_000,
        Some(25),
        false,
        true,
        false,
        true,
        &mut path,
    );
    assert_eq!(decision.governor, Some(Decision::Released { mean_mw: 0 }));
    assert_eq!(state.hold.ceiling(), gp100_plan::NO_RUNG);
    assert_eq!(state.hold.held(), BOOT_RUNG as u16);
    assert_eq!(path.moves.len(), 2);
    assert_eq!(path.moves[1], (BOOT_RUNG, 2_227_000, BOOT_UV));
}

#[test]
fn a_plan_view_limit_moves_down_but_never_above_the_boot_rung() {
    let mut state = plan_state(BOOT_RUNG, false, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let same = PlanView {
        app_clock: AppClock {
            requested_mhz2: 2227,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(same, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(state.hold.held(), BOOT_RUNG as u16);
    assert!(path.moves.is_empty());
    let lower = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(lower, None, 2_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, 2);
    assert_eq!(path.moves[0], (2, 1_594_000, BOOT_UV));
    let top = PlanView {
        app_clock: AppClock {
            requested_mhz2: gp100_app_clock::FREQUENCIES[gp100_app_clock::FREQUENCIES.len() - 1],
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(top, None, 3_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, BOOT_RUNG as u16);
    assert_eq!(state.hold.held(), BOOT_RUNG as u16);
    let moves = path.moves.len();
    let decision = state.tick(top, None, 4_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(path.moves.len(), moves);
}

#[test]
fn a_target_above_the_idle_boot_rung_is_refused() {
    let mut state = plan_state(0, false, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 2227,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    for tick in 0..3 {
        let decision = state.tick(
            view,
            None,
            1_000_000_000 + tick,
            Some(25),
            false,
            true,
            false,
            true,
            &mut path,
        );
        assert_eq!(decision.target, 0);
        assert_eq!(decision.move_to, gp100_plan::NO_RUNG);
        assert_eq!(decision.move_outcome, 0);
    }
    assert!(path.moves.is_empty());
    assert_eq!(state.hold.held(), 0);
}

#[test]
fn an_unready_session_or_transport_refuses_without_a_move() {
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: Some(150_000),
        activity_epoch: 0,
    };
    // An unready transport sends nothing and does not trip the plan; freshness still updates.
    let mut state = plan_state(BOOT_RUNG, true, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let decision = state.tick(
        view,
        Some(Some(200_000)),
        1_000_000_000,
        Some(25),
        false,
        true,
        false,
        false,
        &mut path,
    );
    assert!(state.reading_fresh());
    assert!(!state.hold.guard_trip());
    assert_eq!(decision.governor, None);
    assert_eq!(decision.move_to, gp100_plan::NO_RUNG);
    assert_eq!(decision.move_outcome, 0);
    assert!(path.moves.is_empty());

    // A failed session trips the plan; even ready flags later send no move.
    let mut state = plan_state(BOOT_RUNG, true, false);
    let decision = state.tick(
        view,
        Some(None),
        1_000_000_000,
        Some(25),
        false,
        true,
        true,
        true,
        &mut path,
    );
    assert!(state.hold.guard_trip());
    assert!(!state.reading_fresh());
    assert_eq!(decision.move_outcome, 0);
    assert!(!state.status(false, true).ready);
    let decision = state.tick(
        view,
        Some(Some(200_000)),
        2_000_000_000,
        Some(25),
        false,
        true,
        false,
        true,
        &mut path,
    );
    assert_eq!(decision.move_outcome, 0);
    assert!(path.moves.is_empty());
    let status = state.status(false, true);
    assert!(status.enabled && status.pwr_cap);
    assert!(status.guard_trip && !status.ready);
    assert_eq!(status.held_rung, BOOT_RUNG as u16);
    assert!(!state.status(true, true).ready);
    assert!(state.status(true, true).distrusted);
}

#[test]
fn restoring_a_plan_before_and_after_a_move() {
    let mut state = plan_state(BOOT_RUNG, false, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    assert_eq!(state.restore(&mut path), Restore::NotNeeded);
    assert_eq!(path.restores, 0);
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    assert_eq!(
        state
            .tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path)
            .move_outcome,
        1
    );
    assert_eq!(state.hold.held(), 2);
    path.restore_result = Restore::NotReady;
    assert_eq!(state.restore(&mut path), Restore::NotReady);
    assert!(state.hold.guard_trip());
    assert_eq!(path.restores, 1);

    let mut state = plan_state(BOOT_RUNG, false, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    assert_eq!(
        state
            .tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path)
            .move_outcome,
        1
    );
    assert_eq!(state.restore(&mut path), Restore::Restored);
    assert_eq!(state.hold.held(), BOOT_RUNG as u16);
    assert_eq!(path.restores, 1);
    assert_eq!(state.restore(&mut path), Restore::NotNeeded);
    assert_eq!(path.restores, 1);
}

#[test]
fn a_plan_tick_and_restore_wire_the_session_and_transport_checks() {
    let mut plan = Plan::from_test_state(plan_state(BOOT_RUNG, true, false)).unwrap();
    let plan = plan.get();
    let rom = [0u8; 4];
    let mut session = Session::default();
    let mut transport = Transport::default();
    let mut host = NullHost;
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: Some(150_000),
        activity_epoch: 0,
    };
    let temperature = Temperature::from_celsius(25).unwrap();
    let decision = plan.tick(
        &rom,
        &mut session,
        &mut transport,
        &mut host,
        view,
        Some(Some(200_000)),
        1_000_000_000,
        Some(temperature),
    );
    assert!(plan.reading_fresh());
    assert_eq!(decision.move_outcome, 0);
    let status = plan.status(false, true);
    assert!(status.enabled && status.pwr_cap && status.reading_fresh);
    assert!(status.guard_trip && !status.ready);
    assert_eq!(
        plan.restore(&rom, &mut session, &mut transport, &mut host),
        Restore::NotNeeded
    );

    // A moved plan whose session never started is refused before any card table is read.
    let mut moved = Plan::from_test_state(moved_state()).unwrap();
    let moved = moved.get();
    assert_eq!(
        moved.restore(&rom, &mut session, &mut transport, &mut host),
        Restore::NotReady
    );
    assert!(moved.status(false, true).guard_trip);
    assert!(!moved.status(false, true).ready);
}

#[test]
fn copy_prom_reads_exactly_the_plan_window_and_refuses_bad_words() {
    unsafe extern "C" {
        fn fixture_pci_create() -> *mut c_void;
        fn fixture_pci_close(pci: *mut c_void) -> i32;
        fn fixture_mmio_enable();
        fn fixture_mmio_disable();
        fn fixture_mmio_fail_read(offset: u64);
        fn fixture_mmio_set(offset: u64, value: u32);
        fn fixture_prom_set(bytes: *const u8, size: usize);
        fn fixture_register_accesses() -> u32;
    }
    let mut prom = vec![0u8; PLAN_PROM_BYTES];
    for (index, chunk) in prom.chunks_exact_mut(4).enumerate() {
        chunk.copy_from_slice(&(0x1234_0000u32.wrapping_add(index as u32)).to_le_bytes());
    }
    // SAFETY: the fixture owns the isolated PCI token and MMIO/PROM map for this test.
    let pci = unsafe { fixture_pci_create() };
    assert!(!pci.is_null());
    let _close = crate::gp100_signed_gr::tests::Restore(|| {
        // SAFETY: the fixture's own token, after the register guard is dropped.
        assert_eq!(unsafe { fixture_pci_close(pci) }, 0);
    });
    let _cleanup = crate::gp100_signed_gr::tests::Restore(|| {
        // SAFETY: restores the global MMIO/PROM fixtures even when the test fails.
        unsafe {
            fixture_mmio_disable();
            fixture_prom_set(core::ptr::null(), 0);
        }
    });
    // SAFETY: the test exclusively owns the MMIO/PROM fixtures while it runs.
    unsafe {
        fixture_mmio_enable();
        fixture_prom_set(prom.as_ptr(), prom.len());
        fixture_mmio_set(0x30_0000 + 4 * 5, 0xfeed_beef);
    }
    let before = unsafe { fixture_register_accesses() };
    let copy = unsafe { copy_prom(pci) }.expect("clean PROM copy");
    let reads = unsafe { fixture_register_accesses() } - before;
    // Exactly one read for each word of 0x300000..0x320000 (128 KiB), no more.
    assert_eq!(reads, (PLAN_PROM_BYTES / 4) as u32);
    let bytes = copy.as_slice();
    assert_eq!(bytes.len(), PLAN_PROM_BYTES);
    let word = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    assert_eq!(word(0), 0x1234_0000);
    assert_eq!(word(4 * 5), 0xfeed_beef);
    assert_eq!(
        word(PLAN_PROM_BYTES - 4),
        0x1234_0000u32.wrapping_add((PLAN_PROM_BYTES / 4 - 1) as u32)
    );

    // A failed read stops at once and returns no buffer.
    unsafe {
        fixture_mmio_enable();
        fixture_prom_set(prom.as_ptr(), prom.len());
        fixture_mmio_fail_read(0x30_0000 + 4 * 7);
    }
    let before = unsafe { fixture_register_accesses() };
    assert!(unsafe { copy_prom(pci) }.is_none());
    assert_eq!(unsafe { fixture_register_accesses() } - before, 8);

    // A PRI fault or all-ones word is refused and returned as no buffer.
    for bad in [u32::MAX, 0xbad0_0000] {
        unsafe {
            fixture_mmio_enable();
            fixture_prom_set(prom.as_ptr(), prom.len());
            fixture_mmio_set(0x30_0000 + 4 * 3, bad);
        }
        let before = unsafe { fixture_register_accesses() };
        assert!(unsafe { copy_prom(pci) }.is_none());
        assert_eq!(unsafe { fixture_register_accesses() } - before, 4);
    }
}

#[test]
fn a_plan_tick_refuses_moves_on_an_invalid_temperature() {
    let mut state = plan_state(BOOT_RUNG, false, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(
        view,
        None,
        1_000_000_000,
        None,
        false,
        true,
        false,
        true,
        &mut path,
    );
    assert_eq!(
        decision.thermal,
        Some(nv_rs_core::gpu::gp100_thermal::Decision::Lost)
    );
    assert_eq!(decision.move_outcome, 0);
    assert_eq!(decision.target, 2);
    assert!(path.moves.is_empty());
    // A valid reading on the next tick moves to the limit's rung.
    let decision = state.tick(
        view,
        None,
        2_000_000_000,
        Some(25),
        false,
        true,
        false,
        true,
        &mut path,
    );
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(decision.move_to, 2);
    assert_eq!(state.hold.held(), 2);
}

struct IdleHost {
    device_info: Vec<u32>,
    failed: bool,
    gr_status: Option<u32>,
    pending: Option<u32>,
    engine_status: u32,
}

impl RegisterIo for IdleHost {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        if offset >= gp100_idle::DEVICE_INFO
            && offset < gp100_idle::DEVICE_INFO + 4 * gp100_idle::DEVICE_INFO_WORDS
        {
            if self.failed {
                return Err(NvStatus::NOT_SUPPORTED);
            }
            let index = ((offset - gp100_idle::DEVICE_INFO) / 4) as usize;
            return Ok(self.device_info.get(index).copied().unwrap_or(0));
        }
        if offset == gp100_idle::GR_STATUS {
            return self.gr_status.ok_or(NvStatus::NOT_SUPPORTED);
        }
        if offset == gp100_idle::GR_ACTIVITY_PENDING {
            return self.pending.ok_or(NvStatus::NOT_SUPPORTED);
        }
        if offset >= gp100_idle::ENGINE_STATUS
            && offset < gp100_idle::ENGINE_STATUS + 8 * 16
            && (offset - gp100_idle::ENGINE_STATUS) % 8 == 0
        {
            return Ok(self.engine_status);
        }
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn write32(&mut self, _: u32, _: u32) -> Result<(), NvStatus> {
        Ok(())
    }
}

impl Host for IdleHost {
    fn delay_us(&mut self, _: u32) {}
    fn monotonic_ns(&mut self) -> u64 {
        0
    }
    fn tick(&mut self) {}
    fn note(&mut self, _: u32, _: u32) {}
}

#[test]
fn idle_look_reads_the_engine_state_and_the_activity_epoch() {
    let mut state = plan_state(BOOT_RUNG, false, false);
    state.idle_after_ms = 5_000;
    let engine = 2 | 0x20;
    let mut host = IdleHost {
        device_info: vec![engine],
        failed: false,
        gr_status: Some(0),
        pending: Some(0),
        engine_status: 0,
    };
    // The first activity epoch is the baseline, as in the hold.
    assert!(!idle_look(&mut state, &mut host, 7));
    assert!(!idle_look(&mut state, &mut host, 7));
    // A changed RM activity epoch is work.
    assert!(idle_look(&mut state, &mut host, 8));
    // The GR status word (0x400700): bit 0 busy, a PRI fault/all-ones word or a failed read is
    // work.
    for busy in [Some(1), Some(u32::MAX), Some(0xbad0_0000), Some(0xbadf_1100), None] {
        host.gr_status = busy;
        assert!(idle_look(&mut state, &mut host, 8), "{busy:?}");
    }
    host.gr_status = Some(0);
    // The GR activity-pending word (0x40060c): the same fail-closed cases.
    for busy in [Some(1), Some(u32::MAX), Some(0xbad0_0000), None] {
        host.pending = busy;
        assert!(idle_look(&mut state, &mut host, 8), "{busy:?}");
    }
    host.pending = Some(0);
    // An engine busy/context-switching, or an unreadable register is work.
    host.engine_status = 0x0000_e005;
    assert!(idle_look(&mut state, &mut host, 8));
    host.engine_status = 0;
    assert!(!idle_look(&mut state, &mut host, 8));

    // No engine listed, or an unreadable device-info table: never idle.
    for failed in [false, true] {
        let mut state = plan_state(BOOT_RUNG, false, false);
        state.idle_after_ms = 5_000;
        let mut host = IdleHost {
            device_info: Vec::new(),
            failed,
            gr_status: Some(0),
            pending: Some(0),
            engine_status: 0,
        };
        assert!(idle_look(&mut state, &mut host, 0));
    }
}

#[test]
fn plan_state_and_hold_stay_small() {
    // The kernel stack gate (make modules) bounds every kernel function's stack; `Hold` is a
    // local in `Plan::new` and is copied into `PlanState`.
    assert!(core::mem::size_of::<Hold>() <= 256);
    assert!(core::mem::size_of::<PlanState>() <= 320);
}
