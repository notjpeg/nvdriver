use super::*;
use core::ffi::c_void;

unsafe extern "C" {
    safe fn fixture_gp100_plan_set(mode: u32);
}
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
        rails_plan: false,
        idle_after_ms: 0,
        idle_engines: IDLE_ENGINES_UNREAD,
        activity: gp100_idle::ActivityWatch::NEW,
    }
}

/// A plan state with the derived-rail opt-in (`gp100_plan_rails`) on or off.
fn plan_state_rails(boot: usize, rails_plan: bool) -> PlanState {
    let mut state = plan_state(boot, false, false);
    state.rails_plan = rails_plan;
    state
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

/// A host that records every fuse read and note, with a per-register word or
/// error answer (the `Card`/`Plain` fixture shape in `gp100_signed_gr_tests`).
#[derive(Default)]
struct RecordingHost {
    reads: Vec<u32>,
    notes: Vec<(u32, u32)>,
    words: Vec<(u32, Result<u32, NvStatus>)>,
}

impl RecordingHost {
    fn refusing(register: u32, word: u32) -> Self {
        Self {
            words: vec![(register, Ok(word))],
            ..Self::default()
        }
    }

    fn erroring(register: u32) -> Self {
        Self {
            words: vec![(register, Err(NvStatus::INVALID_ARGUMENT))],
            ..Self::default()
        }
    }
}

impl RegisterIo for RecordingHost {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        self.reads.push(register);
        for (answer, result) in &self.words {
            if *answer == register {
                return *result;
            }
        }
        Ok(0)
    }

    fn write32(&mut self, _: u32, _: u32) -> Result<(), NvStatus> {
        Ok(())
    }
}

impl Host for RecordingHost {
    fn delay_us(&mut self, _: u32) {}
    fn monotonic_ns(&mut self) -> u64 {
        0
    }
    fn tick(&mut self) {}
    fn note(&mut self, code: u32, value: u32) {
        self.notes.push((code, value));
    }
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
fn a_disabled_or_unstarted_plan_reads_no_fuse_registers() {
    // The disabled-plan path never builds a plan (`start_gp100_plan` gates on
    // `mode.admits(pci_device)`, and `enable_plan` re-checks `plan_enabled()`), and an
    // unstarted test plan refuses in `Plan::tick` before `CardPath::move_to` reads a
    // single fuse register.
    let mut plan = Plan::from_test_state(plan_state(BOOT_RUNG, true, false)).unwrap();
    let plan = plan.get();
    let rom = [0u8; 4];
    let mut session = Session::default();
    let mut transport = Transport::default();
    let mut host = RecordingHost::default();
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let temperature = Temperature::from_celsius(25).unwrap();
    let decision = plan.tick(
        &rom,
        &mut session,
        &mut transport,
        &mut host,
        view,
        None,
        1_000_000_000,
        Some(temperature),
    );
    assert_eq!(decision.move_outcome, 0);
    assert!(host.reads.is_empty());
}

#[test]
fn live_fuses_refused_hold_the_move_and_trip() {
    // A live-fuse read refusal (error, PRI-fault/all-ones word) holds the
    // move: `CardPath::move_to` notes `0xfd000002` and returns `Refused`;
    // the hold loop blocks the rung and the card stays at boot. No move
    // reaches the card.
    for host in [
        RecordingHost::refusing(0x214a8, 0xbad0_1234),
        RecordingHost::refusing(0x214a8, u32::MAX),
        RecordingHost::erroring(0x214a8),
    ] {
        let rom = live_fuse_fixture_rom();
        let mut session = Session::default();
        let mut transport = Transport::default();
        let mut host = host;
        // SAFETY: all-zero is a valid blank `VoltageTables` (integer fields and `None`
        // devices); the unstarted session refuses the move after the fuse read.
        let voltage = unsafe { core::mem::zeroed::<VoltageTables>() };
        let mut path = fuse_card_path(&rom, &mut session, &mut transport, &mut host, &voltage);
        let outcome = path.move_to(2, 1_594_000, BOOT_UV);
        assert_eq!(outcome, MoveOutcome::Refused);
        assert!(host.notes.contains(&(NOTE_GP100_PLAN_MOVE, 0xfd00_0002)));
        assert_eq!(host.reads, vec![0x214a8]);
    }

    // Through the hold loop the refusal blocks the rung (`move_outcome` 2),
    // holds the card at boot and never trips the guard.
    let rom = live_fuse_fixture_rom();
    let mut state = plan_state(BOOT_RUNG, false, false);
    let mut session = Session::default();
    let mut transport = Transport::default();
    let mut host = RecordingHost::erroring(0x214a8);
    // SAFETY: all-zero is a valid blank `VoltageTables`; the path refuses before use.
    let voltage = unsafe { core::mem::zeroed::<VoltageTables>() };
    let mut path = fuse_card_path(&rom, &mut session, &mut transport, &mut host, &voltage);
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(decision.move_to, 2);
    assert_eq!(state.hold.held(), BOOT_RUNG as u16);
    assert!(!state.hold.guard_trip());
    assert_eq!(state.restore(&mut path), Restore::NotNeeded);
    drop(path);
    assert_eq!(host.reads, vec![0x214a8]);
    // A second tick at the same blocked limit retries no move (and so reads
    // no further fuse register).
    let reads = host.reads.len();
    let mut path = fuse_card_path(&rom, &mut session, &mut transport, &mut host, &voltage);
    let decision = state.tick(view, None, 2_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 0);
    drop(path);
    assert_eq!(host.reads.len(), reads);
}

#[test]
fn live_fuses_success_reads_each_vfe_fuse_register_once() {
    // The two fuse variables share register `0x214a8`; a successful read
    // reads that register exactly once (and never a second register) before
    // the guarded move proceeds. The move itself refuses on the blank test
    // session, so the read count is the observable.
    let rom = live_fuse_fixture_rom();
    let mut session = Session::default();
    let mut transport = Transport::default();
    let mut host = RecordingHost {
        words: vec![(0x214a8, Ok(2))],
        ..RecordingHost::default()
    };
    // SAFETY: all-zero is a valid blank `VoltageTables`; the path refuses before use.
    let voltage = unsafe { core::mem::zeroed::<VoltageTables>() };
    let mut path = fuse_card_path(&rom, &mut session, &mut transport, &mut host, &voltage);
    // The fuse read succeeds, then the move refuses against the blank test
    // session before any guarded write, leaving `GuardTrip` (known refusal).
    let outcome = path.move_to(2, 1_594_000, BOOT_UV);
    assert_eq!(outcome, MoveOutcome::GuardTrip);
    assert_eq!(host.reads, vec![0x214a8]);
    assert!(!host.notes.iter().any(|&(_, v)| v == 0xfd00_0002));
}

fn field_desc(reg_index: u16, lo: u16, hi: u16) -> u16 {
    (reg_index << 10) | (hi << 5) | lo
}

/// A ROM whose VFE table carries two `VAR_SENSED_FUSE` variables (value field
/// `0x07`, proven register `0x214a8`) over the proven field/register tables:
/// the smallest image `CardPath::move_to` can decode live fuses from.
fn live_fuse_fixture_rom() -> Vec<u8> {
    use nv_rs_core::gpu::gp100_perf_tables::VAR_SENSED_FUSE;

    // The proven GP100 fuse map (`gp100_pmu_tables::FUSE`): id, word, register.
    // Hard-coded here because the kernel crate cannot see the core-private map.
    const FUSE: [(u8, u32, u32); 7] = [
        (0x07, 0x0c00, 0x214a8),
        (0x08, 0x0300, 0x214a0),
        (0x09, 0x0c00, 0x212d4),
        (0x0a, 0x0300, 0x214a4),
        (0x0e, 0x0300, 0x216ec),
        (0x0f, 0x0504, 0x216ec),
        (0x0b, 0x2000, 0x212ac),
    ];

    fn table(header: &[u8], rows: &[&[u8]]) -> Vec<u8> {
        let mut out = header.to_vec();
        for row in rows {
            out.extend_from_slice(row);
        }
        out
    }

    // A BIT/P v2 image over a 16 KiB buffer (addresses below), mirroring the
    // core `fixture::Image` layout the VFE parser expects.
    const BIT: usize = 0x40;
    const CLOCK: usize = 0x100;
    const PERF: usize = 0x140;
    const VIRT: usize = 0x1f0;
    const DCB: usize = 0x200;
    let mut rom = vec![0u8; 0x4000];
    rom[0] = 0x55;
    rom[1] = 0xaa;
    rom[0x36..0x38].copy_from_slice(&(DCB as u16).to_le_bytes());
    let header = [0xff, 0xb8, b'B', b'I', b'T', 0, 0, 1, 12, 6, 3, 0];
    rom[BIT..BIT + 12].copy_from_slice(&header);
    let sum = header.iter().fold(0u8, |s, b| s.wrapping_add(*b));
    rom[BIT + 11] = 0u8.wrapping_sub(sum);
    for (index, (id, version, size, ptr)) in [
        (b'C', 2u8, 0x1cu16, CLOCK),
        (b'P', 2, 0x9c, PERF),
        (b'V', 1, 6, VIRT),
    ]
    .into_iter()
    .enumerate()
    {
        let at = BIT + 12 + index * 6;
        rom[at] = id;
        rom[at + 1] = version;
        rom[at + 2..at + 4].copy_from_slice(&size.to_le_bytes());
        rom[at + 4..at + 6].copy_from_slice(&(ptr as u16).to_le_bytes());
    }
    rom[DCB..DCB + 12].copy_from_slice(&[0x41, 0x23, 0, 0, 0, 0, 0xcb, 0xbd, 0xdc, 0x4e, 0, 0]);

    let mut next = 0x400usize;
    macro_rules! put {
        ($bytes:expr) => {{
            let at = next;
            let bytes = $bytes;
            rom[at..at + bytes.len()].copy_from_slice(bytes);
            next = (at + bytes.len() + 0x0f) & !0x0f;
            at
        }};
    }

    let fields: Vec<[u8; 3]> = FUSE
        .iter()
        .enumerate()
        .map(|(index, &(id, word, _))| {
            let width = (word >> 8) & 0xff;
            let lo = (word & 0x1f) as u16;
            let hi = lo + width as u16 - 1;
            let desc = field_desc(index as u16, lo, hi);
            [id, desc as u8, (desc >> 8) as u8]
        })
        .collect();
    let field_rows: Vec<&[u8]> = fields.iter().map(|r| &r[..]).collect();
    let at = put!(&table(&[0x10, 3, fields.len() as u8], &field_rows));
    rom[VIRT..VIRT + 4].copy_from_slice(&(at as u32).to_le_bytes());

    let registers: Vec<[u8; 13]> = FUSE
        .iter()
        .map(|&(_, _, register)| {
            let mut row = [0u8; 13];
            row[0] = 0x34;
            row[1..5].copy_from_slice(&register.to_le_bytes());
            row
        })
        .collect();
    let reg_rows: Vec<&[u8]> = registers.iter().map(|r| &r[..]).collect();
    let at = put!(&table(&[0x10, 13, registers.len() as u8], &reg_rows));
    rom[VIRT + 2..VIRT + 6].copy_from_slice(&(at as u32).to_le_bytes());

    // Thermal header the VFE parser needs (like the perf-table fixture).
    let thermal = table(&[0x10, 4, 3, 2], &[&[1, 0, 0], &[0, 0x0b, 0]]);
    let at = put!(&thermal);
    rom[PERF + 0x14..PERF + 0x18].copy_from_slice(&(at as u32).to_le_bytes());
    let channels = table(
        &[0x10, 9, 5, 3, 0, 1, 0xff, 0xff, 0],
        &[&[1, 0, 0, 0, 0xc1], &[1, 0, 1, 1, 1], &[0; 5]],
    );
    let at = put!(&channels);
    rom[PERF + 0x48..PERF + 0x4c].copy_from_slice(&(at as u32).to_le_bytes());

    let mut fuse_variable = |value_id: u8, version_id: u8| {
        let mut record = [0u8; 0x19];
        record[0] = VAR_SENSED_FUSE;
        record[9] = value_id;
        record[10] = version_id;
        record
    };
    // Two fuse variables plus one dummy equation (`ne` must be nonzero).
    let mut data = vec![0x30, 7, 0x19u8, 2, 0x18, 1, 200];
    data.extend_from_slice(&fuse_variable(0x07, 0x08));
    data.extend_from_slice(&fuse_variable(0x07, 0x08));
    let mut equation = [0u8; 0x18];
    equation[0] = 1; // EQU_QUADRATIC reading variable 0
    equation[1] = 0;
    equation[2] = 0xff;
    data.extend_from_slice(&equation);
    let at = put!(&data);
    rom[PERF + 0x20..PERF + 0x24].copy_from_slice(&(at as u32).to_le_bytes());
    let _ = next;
    rom
}

fn fuse_card_path<'a, H: Host>(
    rom: &'a [u8],
    session: &'a mut Session,
    transport: &'a mut Transport,
    host: &'a mut H,
    voltage: &'a VoltageTables,
) -> CardPath<'a, H> {
    CardPath {
        session,
        transport,
        host,
        rom,
        // SAFETY: `ClockPlan` holds integer fields only, so all-zero is a valid value.
        clock_plan: unsafe { core::mem::zeroed() },
        // SAFETY: `ClockProgram` holds integer fields only, so all-zero is a valid value.
        gpc_program: Box::leak(Box::new(unsafe { core::mem::zeroed() })),
        voltage,
        // SAFETY: `Rails` holds integer voltage device fields only.
        rails: unsafe { core::mem::zeroed() },
        // SAFETY: `Boot` holds integer clock and rail arrays only.
        boot: unsafe { core::mem::zeroed() },
        rails_plan: false,
        temperature: Some(Temperature::from_celsius(25).unwrap()),
    }
}

#[test]
fn derived_rails_opt_in_raises_the_boot_rung_clamp() {
    let top = gp100_app_clock::FREQUENCIES[gp100_app_clock::FREQUENCIES.len() - 1];
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: top,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    // Off: the boot-rung clamp holds; no move above boot.
    let mut state = plan_state_rails(0, false);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let decision = state.tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.target, 0);
    assert_eq!(decision.move_outcome, 0);
    assert!(path.moves.is_empty());
    // On: the target above boot is selected and handed to the move path; the
    // kernel path derives and validates its rails.
    let mut state = plan_state_rails(0, true);
    let mut path = FakePath::new(MoveOutcome::Moved);
    let decision = state.tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.target, 3);
    assert_eq!(decision.move_to, 3);
    assert_eq!(decision.move_outcome, 1);
    assert_eq!(path.moves, [(3, 2_227_000, BOOT_UV)]);
    assert_eq!(state.hold.held(), 3);
}

#[test]
fn derived_rails_proof_refusal_fails_closed_without_a_move() {
    // With `gp100_plan_rails` on, a refused live fuse read still fails closed:
    // the move is refused with note `0xfd000002`, no derived target is
    // attempted and there is no fallback to the boot rails.
    let rom = live_fuse_fixture_rom();
    let mut session = Session::default();
    let mut transport = Transport::default();
    let mut host = RecordingHost::erroring(0x214a8);
    // SAFETY: all-zero is a valid blank `VoltageTables`; the fuse read refuses before use.
    let voltage = unsafe { core::mem::zeroed::<VoltageTables>() };
    let mut path = fuse_card_path(&rom, &mut session, &mut transport, &mut host, &voltage);
    path.rails_plan = true;
    let outcome = path.move_to(2, 1_594_000, BOOT_UV);
    assert_eq!(outcome, MoveOutcome::Refused);
    assert!(host.notes.contains(&(NOTE_GP100_PLAN_MOVE, 0xfd00_0002)));
    assert!(!host.notes.iter().any(|&(_, v)| v == 0xfe00_0002));
    assert_eq!(host.reads, vec![0x214a8]);

    // The same table through the hold loop: the refused move blocks the rung
    // and the card stays at boot.
    let mut state = plan_state_rails(BOOT_RUNG, true);
    let mut path = fuse_card_path(&rom, &mut session, &mut transport, &mut host, &voltage);
    path.rails_plan = true;
    let view = PlanView {
        app_clock: AppClock {
            requested_mhz2: 1_594,
            enabled: true,
        },
        cap_mw: None,
        activity_epoch: 0,
    };
    let decision = state.tick(view, None, 1_000_000_000, Some(25), false, true, false, true, &mut path);
    assert_eq!(decision.move_outcome, 2);
    assert_eq!(decision.move_to, 2);
    assert_eq!(state.hold.held(), BOOT_RUNG as u16);
    assert!(!state.hold.guard_trip());
}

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

#[test]
fn copy_prom_reads_exactly_the_plan_window_and_refuses_read_errors() {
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
}

#[test]
fn copy_prom_keeps_all_ones_padding_and_pri_range_data_words() {
    // A real P100 image (86.00.41.00.06) fills unused space with `0xffff_ffff` (for example at
    // 0x61bc and 0x73bc) and holds `0xbad0_xxxx` as table data (0xbad0122e at 0x1c6f4); both are
    // copied verbatim instead of refusing the whole PROM.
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
        fixture_mmio_set(0x30_0000 + 0x61bc, u32::MAX);
        fixture_mmio_set(0x30_0000 + 0x1c6f4, 0xbad0_122e);
    }
    let before = unsafe { fixture_register_accesses() };
    let copy = unsafe { copy_prom(pci) }.expect("PROM copy with padding and PRI-range data");
    assert_eq!(
        unsafe { fixture_register_accesses() } - before,
        (PLAN_PROM_BYTES / 4) as u32
    );
    let bytes = copy.as_slice();
    let word = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    assert_eq!(word(0x61bc), u32::MAX);
    assert_eq!(word(0x1c6f4), 0xbad0_122e);
    assert_eq!(word(4), 0x1234_0001);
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
fn plan_refusal_codes_cover_a_clean_boot_snapshot_refusal() {
    assert_eq!(PlanRefusal::Readiness(4).code(), 0x0204);
    assert_eq!(
        snapshot_refusal(SnapshotError::Refused {
            request: nv_rs_core::gpu::gp100_clock_move::BootRequest::Rail(0),
            status: NvStatus(0x56),
            firmware: 1,
        }),
        PlanRefusal::Snapshot(8)
    );
    assert_eq!(PlanRefusal::Snapshot(8).code(), 0x0308);
    assert_eq!(
        snapshot_refusal(SnapshotError::Refused {
            request: nv_rs_core::gpu::gp100_clock_move::BootRequest::Clock(0),
            status: NvStatus(0x56),
            firmware: 1,
        }),
        PlanRefusal::Snapshot(8)
    );
    assert_eq!(PlanRefusal::Upload(1).code(), 0x0601);
    assert_eq!(PlanRefusal::Upload(7).code(), 0x0607);
    assert_eq!(PlanRefusal::Upload(8).code(), 0x0608);
    assert_eq!(NOTE_GP100_PLAN_UPLOAD, 0x4c47_002e);
}

#[test]
fn plan_state_and_hold_stay_small() {
    // The kernel stack gate (make modules) bounds every kernel function's stack; `Hold` is a
    // local in `Plan::new` and is copied into `PlanState`.
    assert!(core::mem::size_of::<Hold>() <= 256);
    assert!(core::mem::size_of::<PlanState>() <= 320);
}

#[test]
fn the_plan_mode_is_read_from_the_module_parameter() {
    use crate::gp100_signed_gr::tests::Restore;
    use nv_rs_core::gpu::gp100_plan::PlanMode;

    assert_eq!(mode(), Some(PlanMode::Off));
    let restore = Restore(|| fixture_gp100_plan_set(0));
    let cases = [(0u32, PlanMode::Off), (1, PlanMode::Force), (2, PlanMode::Auto)];
    for (param, expected) in cases {
        fixture_gp100_plan_set(param);
        assert_eq!(mode(), Some(expected), "param {param}");
        assert_eq!(expected.admits(0x15f8), expected != PlanMode::Off);
        assert!(!expected.admits(0x15f7), "param {param}");
    }
    fixture_gp100_plan_set(3);
    assert_eq!(mode(), None, "out-of-range must fail closed");
    drop(restore);
    assert_eq!(mode(), Some(PlanMode::Off));
}
