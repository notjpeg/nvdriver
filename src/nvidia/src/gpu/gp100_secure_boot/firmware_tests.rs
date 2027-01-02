// SPDX-License-Identifier: LicenseRef-MITNC-1.1
extern crate std;
use super::{
    super::{
        card::{
            with_images, with_start, with_start_in, with_start_keeping, Card, Wrong, BOOT_VECTOR,
            FB_MMU_BUFFER_SIZE, FB_MMU_CTRL, FB_MMU_READ, FECS, GPCCS, MMU_COPY, PMC, PMC_BITS,
            PMU, RAILS_AT_REST, VOLTAGE_AT_REST, VRAM,
        },
        check_in_use,
        graphics::MAX_IMAGE_BYTES,
        memory::{CODE_BYTES, REGION_BYTES, SURFACE_BYTES, SURFACE_VA},
        start as start_session, stop, stop_after_failure, Stage, VoltageGuard, PMC_ENABLE,
    },
    *,
};
use crate::{
    gpu::{
        gp100_acr,
        gp100_operating_point::{build_clk_measure_rpc, FUNC_CLK_MEASURE},
        gp100_pmu_survey::{self, Request as SurveyRequest, SurveyError},
        gr_golden::FECS_METHOD_PUSH,
        legacy_hal::pre_gsp_boot::NV_PMC_ENABLE_PMU_BIT,
        pmu_clk_groups::UNIT_CLK,
        pmu_fbq::{self, Transport},
        pmu_i2c::{self, encode_rx_reg16, SURFACE_I2C_OFFSET},
        pmu_level::{CLOCK_DIVIDER, CLOCK_MUX, CLOCK_PLL_COEFFICIENT, CLOCK_PLL_CONFIG},
        pmu_volt::{
            build_volt_load_rpc, build_volt_rail_get_voltage_rpc, FUNC_VOLT_RAIL_GET_VOLTAGE,
            FUNC_VOLT_SET_VOLTAGE, RPC_SIZE_VOLT_SET_VOLTAGE, UNIT_VOLT,
        },
    },
    le,
};
use std::{vec, vec::Vec};

/// Region, FECS, GPCCS: `RM_PMU_UNIT_ACR` functions 0 and 2.
const THREE_REQUESTS: [(u8, u8, u32, u8); 3] = [(10, 0, 1, 0), (10, 2, 2, 1), (10, 2, 3, 1)];
/// The rail window the write-session tests allow on both rails, in microvolts.
const GUARD_MIN_UV: [u32; 2] = [600_000, 600_000];
const GUARD_MAX_UV: [u32; 2] = [1_000_000, 1_000_000];
const HIGH_UV: [u32; 2] = [800_000, 800_000];

fn voltage_guard() -> VoltageGuard {
    VoltageGuard::new(RAILS_AT_REST, GUARD_MIN_UV, GUARD_MAX_UV).unwrap()
}

/// A `VOLT_SET_VOLTAGE` or `VOLT_SANITY_CHECK` message for both rails, floor equal to target.
fn volt_request(function: u8, targets: [u32; 2]) -> [u8; RPC_SIZE_VOLT_SET_VOLTAGE] {
    let mut rpc = [0u8; RPC_SIZE_VOLT_SET_VOLTAGE];
    rpc[1] = 0x0e;
    rpc[2] = function;
    rpc[0x10] = 1;
    rpc[0x14] = 2;
    for (rail, target) in targets.into_iter().enumerate() {
        let record = 0x18 + rail * 0x18;
        rpc[record] = rail as u8;
        le::idx::put_u32(&mut rpc, record + 4, target);
        le::idx::put_u32(&mut rpc, record + 8, target);
    }
    rpc
}

/// A clock message of `bytes` with the given function.
fn clk_request(function: u8, bytes: usize) -> Vec<u8> {
    let mut rpc = vec![0u8; bytes];
    rpc[1] = 0x0d;
    rpc[2] = function;
    rpc
}

#[test]
fn the_pmu_firmware_gets_three_requests_and_runs_until_the_stop() {
    let mut card = Card::new();
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok());
        assert_eq!(card.requests, THREE_REQUESTS);
        assert!(card.pmu_live && card.protected());
        let order = [
            (PMU + 0x100, 2),
            (PMU + 0x104, BOOT_VECTOR),
            (PMU + 0x130, 2),
            (PMU + 0x004, BIT_MESSAGE),
            (MSGQ_TAIL, 1),
            (0x10_a4a4, 1),
            (0x10_a4a4, 2),
            (0x10_a4a4, 3),
            (GPCCS + 0x130, 2),
            (FECS + 0x130, 2),
        ]
        .map(|write| card.position(write));
        assert!(order.is_sorted(), "{order:?}");
        assert_eq!(card.note_values(note::VOLTAGE_BEFORE), VOLTAGE_AT_REST);
        assert_eq!(card.note_values(note::PMU_FIRST_MESSAGE), [0]);
        assert_eq!(card.note_values(note::REGION_REQUEST), [0]);
        assert_eq!(card.note_values(note::BOOTSTRAP_REQUEST), [0, 0]);
        assert_eq!(card.note_values(note::REPLY_COPY), [2, 2, 2]);
        assert_eq!(card.note_values(note::PMU_BIND_REPAIRED), [0]);
        assert_eq!(card.note_values(note::PMU_ARGUMENTS_WRONG), [0]);
        assert_eq!(card.note_values(note::PMU_MESSAGES), [0, 0]);
        assert_eq!(card.note_values(note::PMU_INTERRUPTS).len(), 1);
        assert!(card.note_values(note::VOLTAGE_CHECKS)[0] > 300);

        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert_eq!(card.requests, THREE_REQUESTS);
        assert!(!card.pmu_live && !session.distrusted());
        assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);
    });
}

#[test]
fn the_voltage_registers_are_only_read() {
    for wrong in [Wrong::Nothing, Wrong::Voltage(500), Wrong::Silent] {
        let mut card = Card::with(wrong);
        with_start(&mut card, |card, session, unload, _| {
            let _ = stop(card, session, Some(unload));
        });
        // NVIDIA's thermal, fan and voltage registers, and the clock tree.
        assert_eq!(card.writes_to(0x2_0000..0x2_1000), 0, "{wrong:?}");
        assert_eq!(card.writes_to(0x13_0000..0x13_8000), 0, "{wrong:?}");
        assert_eq!(card.writes_to(0xe000..0xf000), 0, "{wrong:?}");
        // The GPIO lines and their update trigger.
        assert_eq!(card.writes_to(0xd600..0xd700), 0, "{wrong:?}");
    }
}

#[test]
fn both_voltage_regulators_are_compared() {
    let mut card = Card::new();
    let before = voltage::before(&mut card).unwrap();
    assert_eq!(before, VOLTAGE_AT_REST);
    // The level read back from a pin and the trigger of a duty are no settings.
    card.set(0xd610, 0x7000);
    card.set(0x2_0344, 0x8000_0050);
    card.set(0x2_034c, 0x8000_003b);
    card.notes.clear();
    assert_eq!(voltage::check(&mut card, &before), Ok(()));
    assert!(card.writes.is_empty() && card.notes.is_empty());
    let lines = [0xd610, 0xd614, 0xd618, 0xd628, 0xd62c, 0xd638, 0xd67c];
    let registers = [0x2_0340, 0x2_0344, 0x2_0348, 0x2_034c]
        .into_iter()
        .chain(lines);
    for (index, register) in registers.enumerate() {
        assert_eq!(voltage::REGISTERS[index].0, register);
        let bit = if index < 4 { 1 } else { 1 << 12 };
        let value = VOLTAGE_AT_REST[index] ^ bit;
        card.writes.clear();
        card.set(register, value);
        let checked = voltage::check(&mut card, &before);
        assert_eq!(checked, Err(Error::Voltage), "{register:#x}");
        // The PMU was reset, and that is all.
        card.position((PMC_ENABLE, PMC & !NV_PMC_ENABLE_PMU_BIT));
        assert_eq!(card.get(register), value);
        card.set(register, VOLTAGE_AT_REST[index]);
        // One different answer is a change, also when the next one is as before.
        card.bad_reads = Some((register, value, 1));
        let checked = voltage::check(&mut card, &before);
        assert_eq!(checked, Err(Error::Voltage), "{register:#x}");
        assert_eq!(voltage::check(&mut card, &before), Ok(()));
    }
}

#[test]
fn a_voltage_register_that_does_not_read_is_read_once_more() {
    let mut card = Card::new();
    for (index, (register, _)) in voltage::REGISTERS.into_iter().enumerate() {
        for answer in [0xbadf_1100, u32::MAX] {
            let check = |card: &mut Card, times: usize| {
                card.writes.clear();
                card.notes.clear();
                card.bad_reads = Some((register, answer, times));
                voltage::check(card, &VOLTAGE_AT_REST)
            };
            assert_eq!(check(&mut card, 1), Ok(()));
            assert!(card.writes.is_empty() && card.notes.is_empty());

            assert_eq!(check(&mut card, 2), Err(Error::Unreadable));
            card.position((PMC_ENABLE, PMC & !NV_PMC_ENABLE_PMU_BIT));
            let mut words = VOLTAGE_AT_REST.to_vec();
            words[index] = u32::MAX;
            words.push(0);
            assert_eq!(card.note_values(note::VOLTAGE_UNREADABLE), words);
            assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);

            // The second answer differs, or another register.
            for changed in [index, (index + 1) % voltage::REGISTERS.len()] {
                let (other, _) = voltage::REGISTERS[changed];
                card.set(other, VOLTAGE_AT_REST[changed] ^ 1);
                let times = if changed == index { 1 } else { 2 };
                assert_eq!(check(&mut card, times), Err(Error::Voltage));
                assert_eq!(card.note_values(note::VOLTAGE_UNREADABLE), []);
                card.set(other, VOLTAGE_AT_REST[changed]);
            }
        }
        // The first look at the settings does the same.
        card.bad_reads = Some((register, u32::MAX, 1));
        assert_eq!(voltage::before(&mut card), Ok(VOLTAGE_AT_REST));
        card.bad_reads = Some((register, u32::MAX, 2));
        assert_eq!(voltage::before(&mut card), Err(Error::Unreadable));
    }
}

#[test]
fn an_unreadable_voltage_stops_this_card_and_is_no_change() {
    // One bad answer changes nothing.
    let mut card = Card::with(Wrong::Unreadable(500, 1));
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok());
        assert_eq!(card.wrong, Wrong::Nothing);
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert!(!session.unreadable() && !session.distrusted());
    });
    // Two in a row, and a register that never reads again.
    for (times, failures) in [(2, 0), (usize::MAX, 1 << 7)] {
        let mut card = Card::with(Wrong::Unreadable(500, times));
        with_start(&mut card, |card, session, _, result| {
            assert_eq!(result, Err(Error::Unreadable));
            assert!(card.requests.is_empty());
            card.assert_restored();
            assert!(session.unreadable() && !session.distrusted());
            assert!(!session.still_protected());
            assert_eq!(card.note_values(note::STOP_FAILURES), [failures]);
            assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);
        });
    }
    // The same while the card is in use. A change that the teardown sees counts as ever.
    for changes in [false, true] {
        let mut card = Card::new();
        with_start(&mut card, |card, session, unload, result| {
            assert!(result.is_ok());
            card.bad_reads = Some((0xd638, 0xbadf_1100, 2));
            assert_eq!(check_in_use(card, session), Err(Error::Unreadable));
            assert!(!card.pmu_live && card.protected());
            assert!(session.unreadable() && !session.distrusted());
            card.writes.clear();
            assert_eq!(check_in_use(card, session), Ok(()));
            assert_eq!(card.writes, []);
            if changes {
                card.change_voltage();
            }
            let stopped = stop(card, session, Some(unload));
            assert_eq!(stopped.is_err(), changes);
            assert!(!card.protected() && session.unreadable());
            assert_eq!(session.distrusted(), changes);
            assert_eq!(session.voltage_changed(), changes);
        });
    }
    // The PMU of a card that answers cannot be stopped: that is no question of one bad register.
    let mut card = Card::new();
    with_start(&mut card, |card, session, _, result| {
        assert!(result.is_ok());
        card.pmu_stays_on = true;
        card.bad_reads = Some((0xd638, 0xbadf_1100, 2));
        assert_eq!(check_in_use(card, session), Err(Error::Fault));
        assert!(session.distrusted() && !session.voltage_changed());
    });
}

#[test]
fn a_card_that_is_gone_is_not_distrusted() {
    // While it is in use: seen by the caller's loop, by the teardown, or by a failed step.
    for way in 0..3 {
        let mut card = Card::new();
        with_start(&mut card, |card, session, unload, result| {
            assert!(result.is_ok());
            card.gone = true;
            if way == 0 {
                assert_eq!(check_in_use(card, session), Err(Error::Unreadable));
            }
            let stopped = if way == 2 {
                stop_after_failure(card, session, Some(unload))
            } else {
                stop(card, session, Some(unload))
            };
            assert!(stopped.is_err());
            assert!(session.unreadable() && !session.distrusted());
            assert!(session.still_protected());
            // Everything failed but nothing changed, and the PMU's reset is not held against it.
            assert_eq!(card.note_values(note::STOP_FAILURES), [0x9f]);
            assert_eq!(card.note_values(note::VOLTAGE_CHANGED), []);
        });
    }
    // During the start.
    for write in [(PMU + 0x130, 2), (FECS + 0x130, 2)] {
        let mut card = Card::new();
        card.goes_with = Some(write);
        with_start(&mut card, |card, session, _, result| {
            assert!(card.gone);
            assert_eq!(result, Err(Error::Unreadable));
            assert!(session.unreadable() && !session.distrusted());
        });
    }
}

#[test]
fn a_context_size_that_cannot_be_fails_the_start() {
    for (size, error) in [
        (0, Error::Timeout),
        (0xbadf_1100, Error::Timeout),
        (0xf00, Error::Fault),
        (MAX_IMAGE_BYTES + 0x100, Error::Fault),
        (0x4000_0000, Error::Fault),
    ] {
        let mut card = Card::new();
        card.main_image = size;
        with_start(&mut card, |card, _, _, result| {
            assert_eq!(result, Err(error), "{size:#x}");
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [Stage::Falcons as u32]);
            card.assert_restored();
        });
    }
    for size in [0xb_0f00, 0x15_c600, MAX_IMAGE_BYTES] {
        let mut card = Card::new();
        card.main_image = size;
        with_start(&mut card, |_, _, _, result| {
            assert_eq!(result.map(|sizes| sizes.main), Ok(size));
        });
    }
}

#[test]
fn an_unexpected_pmu_firmware_is_stopped_and_rolled_back() {
    const PMU_STAGE: Stage = Stage::PmuFirmware;
    const REQUEST_STAGE: Stage = Stage::Requests;
    for (wrong, error, stage, requests) in [
        (Wrong::NotHandedOver, Error::PmuFirmware, PMU_STAGE, 0),
        (Wrong::Arguments, Error::Fault, PMU_STAGE, 0),
        (Wrong::Silent, Error::Timeout, PMU_STAGE, 0),
        (Wrong::Garbage, Error::PmuFirmware, PMU_STAGE, 0),
        (Wrong::BadStatus, Error::PmuFirmware, PMU_STAGE, 0),
        (Wrong::NoReply(0), Error::Timeout, REQUEST_STAGE, 1),
        (Wrong::Refuses(0), Error::PmuFirmware, REQUEST_STAGE, 1),
        (Wrong::NoReply(1), Error::Timeout, REQUEST_STAGE, 2),
        (Wrong::Refuses(2), Error::PmuFirmware, REQUEST_STAGE, 3),
        (Wrong::Event(1), Error::PmuFirmware, REQUEST_STAGE, 2),
        (Wrong::Halts(1), Error::PmuFirmware, REQUEST_STAGE, 2),
    ] {
        let mut card = Card::with(wrong);
        with_start(&mut card, |card, session, unload, result| {
            assert_eq!(result, Err(error), "{wrong:?}");
            assert_eq!(card.requests, &THREE_REQUESTS[..requests], "{wrong:?}");
            card.assert_restored();
            assert!(!session.still_protected());
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [stage as u32], "{wrong:?}");
            assert_eq!(card.note_values(note::STOP_FAILURES), [0], "{wrong:?}");
            // Only the damaged argument block comes before the firmware starts and is not its
            // doing.
            assert_eq!(session.distrusted(), wrong != Wrong::Arguments, "{wrong:?}");
            card.writes.clear();
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert_eq!(card.writes, []);
        });
    }
}

#[test]
fn a_fault_word_is_no_answer_of_the_pmu() {
    let fault = 0xbadf_1100;
    let started = (PMU + 0x130, 2);
    let acknowledged = (IRQSCLR, BIT_MESSAGE);
    let forever = usize::MAX;
    for (wrong, after, register, times, error) in [
        // No message came, whatever the queue's head reads as.
        (Wrong::Silent, started, MSGQ_HEAD, forever, Error::Timeout),
        // Read for the log and then to see whether the PMU still runs.
        (Wrong::Nothing, started, CPUCTL, 2, Error::Fault),
        (Wrong::Nothing, acknowledged, MSGQ_HEAD, 1, Error::Fault),
        (Wrong::Nothing, started, BUS_FLUSH, forever, Error::Timeout),
    ] {
        let mut card = Card::with(wrong);
        card.bad_after = Some((after, (register, fault, times)));
        with_start(&mut card, |card, session, _, result| {
            assert_eq!(result, Err(error), "{register:#x}");
            card.assert_restored();
            assert!(session.distrusted());
        });
    }
    // One with the bit of a halted PMU does not end a request either.
    let mut card = Card::new();
    card.bad_after = Some(((0x10_a4a4, 1), (IRQSTAT, fault | BIT_HALT, 1)));
    with_start(&mut card, |card, _, _, result| {
        assert!(result.is_ok());
        assert_eq!(card.bad_reads, Some((IRQSTAT, fault | BIT_HALT, 0)));
    });
}

/// Nothing runs in the PMU yet, so the card is not distrusted.
#[test]
fn a_clock_that_is_not_known_ends_the_start() {
    let fault = 0xbadf_1100;
    // The multiplexer, the divider, the PLL, and how many of them are read.
    for (words, count, result) in [
        ([0, 0, 0, 0], 1, Ok(())),
        ([3, 0, 1, 0x0202], 4, Ok(())),
        // No known input, an empty one, one of another PLL, a PLL that is off or refused.
        ([0x1000_0000, 0, 0, 0], 1, Err(Error::Clock)),
        ([2, 0, 0, 0], 1, Err(Error::Clock)),
        ([0x3_0000, 0, 0, 0], 1, Err(Error::Clock)),
        ([3, 0, 0, 0x0202], 4, Err(Error::Clock)),
        ([3, 0, 1, 0x0200], 4, Err(Error::Clock)),
        ([fault, 0, 0, 0], 1, Err(Error::Fault)),
        ([3, fault, 1, 0x0202], 2, Err(Error::Fault)),
        ([3, 0, fault, 0x0202], 3, Err(Error::Fault)),
        ([3, 0, 1, fault], 4, Err(Error::Fault)),
    ] {
        let mut card = Card::new();
        let registers = [
            CLOCK_MUX,
            CLOCK_DIVIDER,
            CLOCK_PLL_CONFIG,
            CLOCK_PLL_COEFFICIENT,
        ];
        for (register, word) in registers.into_iter().zip(words) {
            card.set(register, word);
        }
        with_start(&mut card, |card, session, _, started| {
            assert_eq!(started.map(|_| ()), result, "{words:x?}");
            let noted = words.map(|word| if word == fault { u32::MAX } else { word });
            assert_eq!(card.note_values(note::PMU_CLOCK_WORDS), noted[..count]);
            let khz: &[u32] = if result.is_ok() { &[27_000] } else { &[] };
            assert_eq!(card.note_values(note::PMU_CLOCK), khz);
            assert!(!session.distrusted() && !session.unreadable());
            if result.is_err() {
                assert!(card.requests.is_empty() && !session.pmu_runs());
                card.assert_restored();
            }
        });
    }
}

#[test]
fn a_binding_the_acr_changed_is_repaired() {
    // Binding the instance block again also writes the transfer indices.
    let forgotten: [(&[u32], u32); 3] = [
        (&[PMU + 0x480], 1),
        (&[PMU + 0x480, PMU + 0xe00], 1),
        (&[PMU + 0xe10], 2),
    ];
    for (registers, repaired) in forgotten {
        let mut card = Card::new();
        card.forgotten = registers;
        with_start(&mut card, |card, _, _, result| {
            assert!(result.is_ok());
            assert_eq!(card.note_values(note::PMU_BIND_REPAIRED), [repaired]);
        });
    }
}

#[test]
fn a_card_is_distrusted_once_the_firmware_ran_and_something_failed() {
    let mut card = Card::new();
    card.fecs_answers = false;
    with_start(&mut card, |card, session, _, result| {
        assert_eq!(result, Err(Error::Timeout));
        assert!(session.distrusted() && !session.voltage_changed());
        assert_eq!(card.note_values(note::FECS_TIMEOUT), [0]);
        card.assert_restored();
    });
    // Before the firmware ran, a failure is no reason.
    let mut card = Card::new();
    card.load_mailbox = 7;
    with_start(&mut card, |_, session, _, result| {
        assert_eq!(result, Err(Error::Acr(7)));
        assert!(!session.distrusted());
    });
    // The PMU cannot be stopped.
    let mut card = Card::new();
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok() && !session.distrusted());
        card.pmu_stays_on = true;
        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Fault));
        let bits = 1 << 5 | 1 << 1 | 1 << 2 | 1 << 3;
        assert_eq!(card.note_values(note::STOP_FAILURES), [bits]);
        // GR is off, but nothing of the MMU changes under the PMU.
        card.position((PMC_ENABLE, PMC_BITS & !0x1100));
        for set in [0, MMU_COPY] {
            let registers = FB_MMU_CTRL + set..FB_MMU_READ + set + 4;
            assert_eq!(card.writes_to(registers), 0);
            assert_eq!(card.get(FB_MMU_READ + set), 0x03fe_2400);
        }
        assert!(session.distrusted() && session.still_protected());
        assert!(session.pmu_runs() && session.needs_stop());
        card.pmu_stays_on = false;
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert!(!session.pmu_runs() && !session.needs_stop());
        card.assert_restored();
    });
}

#[test]
fn a_session_with_a_mark_or_a_running_one_is_not_started() {
    let init = |_: &mut Card| unreachable!();
    let new = Session::default;
    let distrusted = |voltage_changed| Session {
        distrusted: true,
        voltage_changed,
        ..new()
    };
    let unreadable = Session {
        unreadable: true,
        ..new()
    };
    for (mut session, error) in [
        (distrusted(false), Error::PmuFirmware),
        (distrusted(true), Error::Voltage),
        (unreadable, Error::Unreadable),
    ] {
        let mut card = Card::new();
        with_start_in(&mut card, &mut session, init, |card, _, _, result| {
            assert_eq!(result, Err(error));
            assert!(card.writes.is_empty() && card.notes.is_empty());
        });
    }
    let mut card = Card::new();
    with_start(&mut card, |card, session, _, result| {
        assert!(result.is_ok());
        card.writes.clear();
        with_start_in(card, session, init, |card, session, unload, result| {
            assert_eq!(result, Err(Error::Busy));
            assert!(card.writes.is_empty() && card.pmu_live && session.needs_stop());
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert!(!session.needs_stop() && !session.still_protected());
            card.assert_restored();
        });
    });
}

#[test]
fn a_failure_after_a_good_start_distrusts_the_card() {
    let mut card = Card::new();
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok() && !session.distrusted());
        assert_eq!(stop_after_failure(card, session, Some(unload)), Ok(()));
        assert!(session.distrusted() && !session.still_protected());
        card.assert_restored();
    });
    // The voltage is still compared on the way out.
    let mut card = Card::new();
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok());
        card.change_voltage();
        let stopped = stop_after_failure(card, session, Some(unload));
        assert_eq!(stopped, Err(Error::Voltage));
        assert!(session.distrusted());
    });
    // Nothing had started.
    let mut card = Card::new();
    let mut session = Session::default();
    assert_eq!(stop_after_failure(&mut card, &mut session, None), Ok(()));
    assert!(card.writes.is_empty() && !session.distrusted());
}

#[test]
fn firmware_that_hides_the_pmu_is_stopped_all_the_same() {
    for wrong in [Wrong::Nothing, Wrong::Voltage(500), Wrong::Silent] {
        let mut card = Card::with(wrong);
        card.pmu_hides = true;
        with_start(&mut card, |card, session, unload, result| {
            assert_eq!(result.is_ok(), wrong == Wrong::Nothing);
            assert_eq!(card.pmu_live, result.is_ok());
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert!(!card.pmu_live && !card.protected());
            assert!(!session.still_protected());
        });
    }
}

#[test]
fn a_voltage_change_stops_the_pmu() {
    for (wrong, stage, requests) in [
        (Wrong::Voltage(0), Stage::PmuFirmware, 0),
        (Wrong::Voltage(1900), Stage::PmuFirmware, 0),
        (Wrong::VoltageAt(0), Stage::Requests, 1),
        (Wrong::VoltageAt(2), Stage::Requests, 3),
        (Wrong::VoltageWithFecs, Stage::Falcons, 3),
    ] {
        let mut card = Card::with(wrong);
        with_start(&mut card, |card, session, _, result| {
            assert_eq!(result, Err(Error::Voltage), "{wrong:?}");
            assert_eq!(card.requests.len(), requests, "{wrong:?}");
            assert!(!card.pmu_live && !card.protected());
            assert!(!session.still_protected() && session.distrusted());
            assert!(session.voltage_changed());
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [stage as u32], "{wrong:?}");
            // The words as found then, and the reset that worked; again at the start and the end of
            // the teardown, since the driver leaves the changed voltage alone.
            let mut changed = VOLTAGE_AT_REST.to_vec();
            changed[3] += 1;
            changed.push(0);
            let notes = card.note_values(note::VOLTAGE_CHANGED);
            assert_eq!(notes, changed.repeat(3), "{wrong:?}");
            assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
        });
    }
}

/// FECS names a context size that cannot be, and only the teardown compares the voltage again.
#[test]
fn a_voltage_change_behind_another_error_is_known() {
    let mut stays = Card::with(Wrong::VoltageWithFecs);
    // It is over once the PMU is reset.
    let mut ends = Card::new();
    ends.bad_after = Some(((FECS + 0x130, 2), (0x2_034c, 0x3c, 1)));
    for (card, comparisons) in [(&mut stays, 2), (&mut ends, 1)] {
        card.main_image = 0xf00;
        with_start(card, |card, session, _, result| {
            assert_eq!(result, Err(Error::Fault));
            assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
            assert!(session.distrusted() && session.voltage_changed());
            let notes = card.note_values(note::VOLTAGE_CHANGED);
            assert_eq!(notes.len(), comparisons * 12);
        });
    }
}

/// The voltage changes while something is waited for, and is back when the answer comes.
#[test]
fn a_voltage_change_that_ends_before_the_answer_is_seen() {
    let waits = [
        ((BUS_FLUSH, 1), Stage::Requests, 0),
        ((FECS + 0x130, 2), Stage::Falcons, 3),
        ((FECS_METHOD_PUSH, 0x10), Stage::Falcons, 3),
        ((FECS_METHOD_PUSH, 0x16), Stage::Falcons, 3),
        ((FECS_METHOD_PUSH, 0x25), Stage::Falcons, 3),
    ];
    for (waited, stage, requests) in waits {
        let mut card = Card::new();
        card.answers_after = 20_000_000;
        card.blip = Some((waited, 10_000_000));
        with_start(&mut card, |card, session, _, result| {
            assert_eq!(result, Err(Error::Voltage), "{waited:x?}");
            assert_eq!(card.requests.len(), requests, "{waited:x?}");
            let failed = card.note_values(note::FAILED_STAGE);
            assert_eq!(failed, [stage as u32], "{waited:x?}");
            assert!(session.distrusted() && session.voltage_changed());
            assert!(!session.pmu_runs() && !session.still_protected());
            assert!(!card.pmu_live && !card.protected());
            assert_eq!(card.note_values(note::FECS_TIMEOUT), []);
        });
    }
    // Slow answers alone are no error.
    let mut card = Card::new();
    card.answers_after = 20_000_000;
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok());
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

/// The first message is taken by then, and no request follows. `with_start` looks at the transport.
#[test]
fn a_voltage_change_after_the_first_message_shuts_the_transport_down() {
    let mut card = Card::new();
    card.bad_after = Some(((MSGQ_TAIL, 1), (0x2_034c, 0x3c, 1)));
    with_start(&mut card, |card, session, _, result| {
        assert_eq!(result, Err(Error::Voltage));
        assert!(card.requests.is_empty() && session.voltage_changed());
        assert_eq!(card.note_values(note::PMU_FIRST_MESSAGE), [0]);
        assert_eq!(card.note_values(note::FAILED_STAGE), [12]);
        card.assert_restored();
    });
}

/// The reset of the PMU fails after a comparison did, so the firmware runs on.
#[test]
fn a_pmu_that_was_not_stopped_is_reset_by_the_next_call() {
    // A voltage that changed for one moment, and a register that did not read.
    for (answer, times, error) in [(0x3000, 1, Error::Voltage), (0xbadf_1100, 2, Error::Fault)] {
        let mut card = Card::new();
        with_start(&mut card, |card, session, unload, result| {
            assert!(result.is_ok() && session.pmu_runs());
            card.pmu_stays_on = true;
            card.bad_reads = Some((0xd638, answer, times));
            assert_eq!(check_in_use(card, session), Err(error));
            assert!(session.pmu_runs() && card.pmu_live && session.distrusted());
            assert_eq!(check_in_use(card, session), Err(Error::Fault));
            assert!(session.pmu_runs() && card.pmu_live);
            card.pmu_stays_on = false;
            assert_eq!(check_in_use(card, session), Ok(()));
            assert!(!session.pmu_runs() && !card.pmu_live);
            assert!(card.protected() && session.distrusted());
            card.writes.clear();
            assert_eq!(check_in_use(card, session), Ok(()));
            assert_eq!(card.writes, []);
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert_eq!(session.voltage_changed(), error == Error::Voltage);
            card.assert_restored();
        });
    }
}

/// The card goes between two tries to reset the PMU.
#[test]
fn a_card_that_goes_after_a_change_is_unreadable_as_well() {
    let mut card = Card::new();
    with_start(&mut card, |card, session, _, result| {
        assert!(result.is_ok());
        card.pmu_stays_on = true;
        card.change_voltage();
        assert_eq!(check_in_use(card, session), Err(Error::Voltage));
        assert_eq!(check_in_use(card, session), Err(Error::Fault));
        assert!(session.pmu_runs() && !session.unreadable());
        card.gone = true;
        assert_eq!(check_in_use(card, session), Err(Error::Unreadable));
        assert!(session.pmu_runs() && session.unreadable());
        assert!(session.distrusted() && session.voltage_changed());
    });
}

/// The board refuses the unload image. That image ran after a reset that worked, so the firmware is
/// stopped although the reset before it had failed.
#[test]
fn an_unload_image_that_answers_shows_that_the_firmware_was_stopped() {
    let mut card = Card::new();
    with_start(&mut card, |card, session, unload, result| {
        assert!(result.is_ok() && session.pmu_runs());
        card.bad_reads = Some((PMC_ENABLE, 0xbadf_1100, 1));
        card.unload_mailboxes = vec![0x10];
        card.writes.clear();
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Fault));
        let bits = 1 << 2 | 1 << 3 | 1 << 5;
        assert_eq!(card.note_values(note::STOP_FAILURES), [bits]);
        // GR went off before that, and the MMU's buffers went back after it.
        let order = [
            (PMC_ENABLE, PMC_BITS & !0x1100),
            (PMU + 0x100, 2),
            (FB_MMU_BUFFER_SIZE, 0x0002_0011),
        ]
        .map(|write| card.position(write));
        assert!(order.is_sorted(), "{order:?}");
        card.assert_registers_restored();
        assert_eq!(card.note_values(note::ACR_MAILBOX), [0, 0x10]);
        assert!(!session.pmu_runs() && !card.pmu_live);
        assert!(session.distrusted() && session.still_protected());
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

/// The flags in the replies of a real card were not seen, so this is no error.
#[test]
fn a_reply_without_a_status_is_noted() {
    for request in 0..3 {
        let mut card = Card::with(Wrong::Short(request));
        with_start(&mut card, |card, _, _, result| {
            assert!(result.is_ok());
            let mut copies = [2; 3];
            copies[request] = 1;
            assert_eq!(card.note_values(note::REPLY_COPY), copies);
        });
    }
}

#[test]
fn a_voltage_change_while_the_card_is_in_use_stops_the_pmu() {
    // Seen by the caller's loop, or only by the teardown.
    for looped in [true, false] {
        let mut card = Card::new();
        with_start(&mut card, |card, session, unload, result| {
            assert!(result.is_ok());
            card.writes.clear();
            assert_eq!(check_in_use(card, session), Ok(()));
            assert_eq!(card.writes, []);
            card.set(0xd638, 0x3000);
            if looped {
                assert_eq!(check_in_use(card, session), Err(Error::Voltage));
                assert!(!card.pmu_live && session.distrusted() && session.voltage_changed());
                assert_eq!(card.note_values(note::VOLTAGE_CHANGED).len(), 12);
                // The region is held and the falcons run until the teardown. No second reset.
                assert!(card.protected());
                assert_eq!(card.writes_to(FECS..GPCCS + 0x1000), 0);
                card.writes.clear();
                assert_eq!(check_in_use(card, session), Ok(()));
                assert_eq!(card.writes, []);
            }
            assert_eq!(stop(card, session, Some(unload)), Err(Error::Voltage));
            assert!(!card.pmu_live && !card.protected());
            assert!(session.distrusted() && session.voltage_changed());
            assert!(!session.still_protected());
            assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
            // Before the release and after it.
            assert_eq!(card.note_values(note::VOLTAGE_CHANGED).len(), 24);
            assert_eq!(card.get(0xd638), 0x3000);
        });
    }
}

#[test]
fn the_boot_vector_is_the_pmu_entry_of_the_image() {
    let mut image = vec![0u8; 0x1000];
    for (index, (falcon, header)) in [(3, 0x100), (2, 0x300), (0, 0x500)].into_iter().enumerate() {
        le::set::u32(&mut image, index * 24, falcon);
        le::set::u32(&mut image, index * 24 + 4, header);
        le::set::u32(&mut image, header as usize + 208, 0x100 * falcon + 7);
    }
    le::set::u32(&mut image, 72, u32::MAX);
    assert_eq!(boot_vector(&image), Some(7));
    le::set::u32(&mut image, 48, u32::MAX);
    assert_eq!(boot_vector(&image), None);
    le::set::u32(&mut image, 48, 0);
    le::set::u32(&mut image, 52, 0xffff_ff80);
    assert_eq!(boot_vector(&image), None);
    assert_eq!(boot_vector(&[]), None);
}

#[test]
fn a_keeping_start_keeps_the_transport_ready_for_a_read_only_i2c_read() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        assert!(transport.is_ready());
        assert_eq!(card.requests, THREE_REQUESTS);
        let payload = [0x54, 0x49, 0x00, 0x00];
        card.surface_put(SURFACE_I2C_OFFSET, &payload);
        let mut read = [0u8; 4];
        {
            let mut post = session.post_start(transport).unwrap();
            assert!(post.surface().is_some());
            assert_eq!(post.voltage(), Some(&VOLTAGE_AT_REST));
            let mut request = encode_rx_reg16(2, 0x40, 0xfe, 100);
            assert_eq!(
                post.call(card, &mut request, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES),
                Ok(())
            );
            assert_eq!(post.read(card, SURFACE_I2C_OFFSET, &mut read), Ok(()));
        }
        assert_eq!(read, payload);
        assert_eq!(card.requests.len(), 4);
        assert_eq!(card.requests[3], (0x01, 0x01, 0x0002_0080, 0x2f));
        assert!(transport.is_ready());
        transport.shut_down();
        assert!(!transport.is_ready());
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        card.assert_restored();
    });
}

#[test]
fn the_post_start_allowlist_accepts_only_the_recorded_read_only_requests() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let before = card.requests.len();
        {
            let mut post = session.post_start(transport).unwrap();
            let mut rail = build_volt_rail_get_voltage_rpc(0);
            assert_eq!(post.call(card, &mut rail, 0), Ok(()));
            let mut rail = build_volt_rail_get_voltage_rpc(1);
            assert_eq!(post.call(card, &mut rail, 0), Ok(()));
            let mut clock = build_clk_measure_rpc(0x1000).unwrap();
            assert_eq!(post.call(card, &mut clock, 0), Ok(()));
            assert_eq!(card.requests.len(), before + 3);
            let mut refused: Vec<Vec<u8>> = Vec::new();
            let mut short = build_volt_rail_get_voltage_rpc(0).to_vec();
            short.pop();
            refused.push(short);
            let mut long = build_volt_rail_get_voltage_rpc(0).to_vec();
            long.push(0);
            refused.push(long);
            let mut short = build_clk_measure_rpc(0x1000).unwrap().to_vec();
            short.pop();
            refused.push(short);
            let mut long = build_clk_measure_rpc(0x1000).unwrap().to_vec();
            long.push(0);
            refused.push(long);
            let mut set_voltage = vec![0u8; 0xd8];
            set_voltage[1] = UNIT_VOLT;
            set_voltage[2] = FUNC_VOLT_SET_VOLTAGE;
            refused.push(set_voltage);
            let mut set_clock = vec![0u8; 0xd8];
            set_clock[1] = UNIT_CLK;
            set_clock[2] = 0x0b;
            refused.push(set_clock);
            let mut load_clock = vec![0u8; 0x20];
            load_clock[1] = UNIT_CLK;
            load_clock[2] = 0x0a;
            refused.push(load_clock);
            let mut group_set = vec![0u8; 0x14];
            group_set[1] = UNIT_VOLT;
            group_set[2] = 0x00;
            refused.push(group_set);
            for mut request in refused {
                assert_eq!(
                    post.call(card, &mut request[..], 0),
                    Err(Error::PmuFirmware),
                    "{:02x?}",
                    request[..0x18.min(request.len())].to_vec()
                );
            }
            assert_eq!(card.requests.len(), before + 3);
        }
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_pmu_survey_reads_the_two_rails_and_four_clocks_over_the_post_start_session() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let before = card.requests.len();
        let survey = {
            let mut post = session.post_start(transport).unwrap();
            gp100_pmu_survey::survey_post_start(&mut post, card)
        }
        .unwrap();
        assert_eq!(survey.rails_uv, [668_750, 668_750]);
        assert_eq!(
            survey.clocks_khz,
            [810_000, 1_544_000, 1_544_000, 1_670_000]
        );
        assert_eq!(card.requests.len(), before + 6);
        assert_eq!(
            &card.requests[before..],
            [
                (UNIT_VOLT, FUNC_VOLT_RAIL_GET_VOLTAGE, 0, 0),
                (UNIT_VOLT, FUNC_VOLT_RAIL_GET_VOLTAGE, 0, 1),
                (UNIT_CLK, FUNC_CLK_MEASURE, 0x1000, 0),
                (UNIT_CLK, FUNC_CLK_MEASURE, 0x4000, 0),
                (UNIT_CLK, FUNC_CLK_MEASURE, 0x2000, 0),
                (UNIT_CLK, FUNC_CLK_MEASURE, 0x8000, 0),
            ]
        );
        assert_eq!(card.writes_to(0x2_0000..0x2_1000), 0);
        assert_eq!(card.writes_to(0x13_0000..0x13_8000), 0);
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_pmu_survey_failure_stops_at_the_failing_request_and_fails_closed() {
    for (wrong, expected) in [
        (
            Wrong::NoReply(3),
            SurveyError::Timeout(SurveyRequest::Rail(0)),
        ),
        (
            Wrong::Halts(3),
            SurveyError::Transport(SurveyRequest::Rail(0)),
        ),
        (
            Wrong::Irregular(3),
            SurveyError::Transport(SurveyRequest::Rail(0)),
        ),
        (
            Wrong::Short(3),
            SurveyError::Transport(SurveyRequest::Rail(0)),
        ),
        (
            Wrong::Event(3),
            SurveyError::Transport(SurveyRequest::Rail(0)),
        ),
    ] {
        let mut card = Card::with(wrong);
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok(), "{wrong:?}");
            let survey = {
                let mut post = session.post_start(transport).unwrap();
                gp100_pmu_survey::survey_post_start(&mut post, card)
            };
            assert_eq!(survey, Err(expected), "{wrong:?}");
            assert_eq!(card.requests.len(), 4, "{wrong:?}");
            assert!(session.post_start(transport).is_err(), "{wrong:?}");
            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Ok(()), "{wrong:?}");
            card.assert_restored();
        });
    }
}

#[test]
fn a_pmu_survey_clean_refusal_stops_without_distrusting_the_session() {
    for (wrong, expected, sent) in [
        (
            Wrong::Refuses(3),
            SurveyError::Refused(SurveyRequest::Rail(0), NvStatus(0x56)),
            4,
        ),
        (
            Wrong::FwStatus(0x30, 3),
            SurveyError::Refused(SurveyRequest::Rail(0), NvStatus(0x14)),
            4,
        ),
        (
            Wrong::Refuses(5),
            SurveyError::Refused(SurveyRequest::Clock(0), NvStatus(0x56)),
            6,
        ),
        (
            Wrong::FwStatus(0x30, 8),
            SurveyError::Refused(SurveyRequest::Clock(3), NvStatus(0x14)),
            9,
        ),
    ] {
        let mut card = Card::with(wrong);
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok(), "{wrong:?}");
            let survey = {
                let mut post = session.post_start(transport).unwrap();
                gp100_pmu_survey::survey_post_start(&mut post, card)
            };
            assert_eq!(survey, Err(expected), "{wrong:?}");
            assert_eq!(card.requests.len(), sent, "{wrong:?}");
            assert!(transport.is_ready(), "{wrong:?}");
            assert!(
                !session.distrusted()
                    && !session.unreadable()
                    && !session.voltage_changed()
                    && session.pmu_runs(),
                "{wrong:?}"
            );
            assert!(session.post_start(transport).is_ok(), "{wrong:?}");
            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Ok(()), "{wrong:?}");
            card.assert_restored();
        });
    }
}

#[test]
fn a_pmu_survey_session_refuses_for_board_tables_without_sending_a_request() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let before = card.requests.len();
        let survey = gp100_pmu_survey::survey_session(session, transport, card);
        assert_eq!(survey, Err(SurveyError::TableEncoders));
        assert_eq!(card.requests.len(), before);
        assert!(transport.is_ready());
        assert!(session.pmu_runs());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        assert!(session.post_start(transport).is_ok());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_pmu_survey_range_failure_stops_without_distrusting_the_session() {
    let mut card = Card::new();
    card.rails_uv = [0, 668_750];
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let survey = {
            let mut post = session.post_start(transport).unwrap();
            gp100_pmu_survey::survey_post_start(&mut post, card)
        };
        assert_eq!(survey, Err(SurveyError::RailRange { rail: 0, uv: 0 }));
        assert_eq!(card.requests.len(), 4);
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && session.pmu_runs());
        assert!(session.post_start(transport).is_ok());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn the_default_start_still_shuts_the_transport_down() {
    let mut card = Card::new();
    with_images(|layout, images| {
        let mut transport = Transport::default();
        let mut session = Session::default();
        let firmware = PmuFirmware {
            boot_vector: BOOT_VECTOR,
            transport: &mut transport,
        };
        let result = start_session(
            &mut card,
            &mut session,
            layout,
            images,
            firmware,
            |_| Ok(()),
        );
        assert!(result.is_ok());
        assert!(!transport.is_ready());
        assert!(session.post_start(&mut transport).is_err());
        assert_eq!(stop(&mut card, &mut session, Some(images.unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_post_start_request_checks_its_bounds_limits_and_read_only_unit() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let before = card.requests.len();
        {
            let mut post = session.post_start(transport).unwrap();
            let mut short = [0u8; 0x0f];
            assert_eq!(post.call(card, &mut short, 0), Err(Error::PmuFirmware));
            let mut long = vec![0u8; pmu_fbq::REQUEST_BYTES_LIMIT + 1];
            long[1] = pmu_i2c::UNIT_I2C;
            long[2] = pmu_i2c::FUNC_I2C_RX_QUEUE;
            assert_eq!(post.call(card, &mut long, 0), Err(Error::PmuFirmware));
            let mut request = encode_rx_reg16(2, 0x40, 0xfe, 100);
            let too_much_scratch = pmu_fbq::COMMAND_ELEMENT as usize;
            assert_eq!(
                post.call(card, &mut request, too_much_scratch),
                Err(Error::PmuFirmware)
            );
            // Voltage and clock writes and table SETs are refused before anything reaches the
            // transport, also without a guard.
            let mut volt = vec![0u8; 0xd8];
            volt[1] = 0x0e;
            volt[2] = 0x02;
            assert_eq!(post.call(card, &mut volt, 0), Err(Error::PmuFirmware));
            let mut clk = vec![0u8; 0xd8];
            clk[1] = 0x0d;
            clk[2] = 0x0b;
            assert_eq!(post.call(card, &mut clk, 0), Err(Error::PmuFirmware));
            let mut group = boardobj_group_request(0x0e, 0x12, false).unwrap();
            assert_eq!(post.call(card, &mut group, 0), Err(Error::PmuFirmware));
            assert_eq!(
                post.write_surface(card, 0, &[0u8; 4]),
                Err(Error::PmuFirmware)
            );
            assert_eq!(card.requests.len(), before);
            // Surface reads check bounds and word alignment the same way.
            let mut four = [0u8; 4];
            assert_eq!(
                post.read(card, SURFACE_BYTES as u32, &mut four),
                Err(Error::PmuFirmware)
            );
            assert_eq!(post.read(card, 2, &mut four), Err(Error::PmuFirmware));
            let mut three = [0u8; 3];
            assert_eq!(post.read(card, 0, &mut three), Err(Error::PmuFirmware));
            assert_eq!(
                post.read(card, (SURFACE_BYTES - 4) as u32, &mut [0u8; 8]),
                Err(Error::PmuFirmware)
            );
        }
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_failed_post_start_request_fails_closed() {
    for (wrong, expected) in [
        (Wrong::Event(3), Error::PmuFirmware),
        (Wrong::Irregular(3), Error::PmuFirmware),
        (Wrong::TrailingRefused(3), Error::PmuFirmware),
        (Wrong::Short(3), Error::PmuFirmware),
        (Wrong::Refuses(3), Error::PmuFirmware),
        (Wrong::Halts(3), Error::PmuFirmware),
        (Wrong::NoReply(3), Error::Timeout),
    ] {
        let mut card = Card::with(wrong);
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok(), "{wrong:?}");
            assert!(transport.is_ready(), "{wrong:?}");
            let called = {
                let mut post = session.post_start(transport).unwrap();
                let mut request = encode_rx_reg16(2, 0x40, 0xfe, 100);
                post.call(card, &mut request, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES)
            };
            assert_eq!(called, Err(expected), "{wrong:?}");
            assert_eq!(card.requests.len(), 4, "{wrong:?}");
            assert!(!card.pmu_live, "{wrong:?}");
            assert!(session.distrusted(), "{wrong:?}");
            assert!(
                !session.voltage_changed() && !session.unreadable(),
                "{wrong:?}"
            );
            assert!(!session.pmu_runs(), "{wrong:?}");
            assert!(!transport.is_ready(), "{wrong:?}");
            assert!(session.post_start(transport).is_err(), "{wrong:?}");
            transport.shut_down();
            assert!(!transport.is_ready(), "{wrong:?}");
            assert_eq!(stop(card, session, Some(unload)), Ok(()), "{wrong:?}");
            assert!(!session.still_protected(), "{wrong:?}");
            card.assert_restored();
        });
    }
}

#[test]
fn a_voltage_change_during_a_post_start_request_stops_the_pmu() {
    let mut card = Card::with(Wrong::VoltageAt(3));
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        assert!(transport.is_ready());
        let called = {
            let mut post = session.post_start(transport).unwrap();
            let mut request = encode_rx_reg16(2, 0x40, 0xfe, 100);
            post.call(card, &mut request, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES)
        };
        assert_eq!(called, Err(Error::Voltage));
        assert!(!card.pmu_live);
        assert!(session.distrusted() && session.voltage_changed() && !session.unreadable());
        assert!(!session.pmu_runs());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Voltage));
        assert!(!card.protected() && !card.pmu_live && !session.still_protected());
        assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
        assert!(session.distrusted() && session.voltage_changed());
        card.assert_restored();
    });
}

#[test]
fn a_voltage_change_after_a_post_start_request_stops_the_pmu() {
    for via_read in [true, false] {
        let mut card = Card::new();
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let payload = [0x54, 0x49, 0x00, 0x00];
            card.surface_put(SURFACE_I2C_OFFSET, &payload);
            let outcome = {
                let mut post = session.post_start(transport).unwrap();
                let mut request = encode_rx_reg16(2, 0x40, 0xfe, 100);
                assert_eq!(
                    post.call(card, &mut request, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES),
                    Ok(())
                );
                card.change_voltage();
                if via_read {
                    let mut read = [0u8; 4];
                    Some(post.read(card, SURFACE_I2C_OFFSET, &mut read))
                } else {
                    None
                }
            };
            match outcome {
                Some(result) => assert_eq!(result, Err(Error::Voltage)),
                None => assert_eq!(check_in_use(card, session), Err(Error::Voltage)),
            }
            assert!(session.distrusted() && session.voltage_changed() && !session.unreadable());
            assert!(!session.pmu_runs() && !card.pmu_live);
            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Err(Error::Voltage));
            assert!(!card.protected() && !card.pmu_live && !session.still_protected());
            card.assert_restored();
        });
    }
}

#[test]
fn an_unreadable_voltage_during_a_post_start_request_marks_the_card() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        card.bad_reads = Some((voltage::REGISTERS[3].0, 0xbadf_1100, usize::MAX));
        let called = {
            let mut post = session.post_start(transport).unwrap();
            let mut request = encode_rx_reg16(2, 0x40, 0xfe, 100);
            post.call(card, &mut request, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES)
        };
        assert_eq!(called, Err(Error::Unreadable));
        assert!(!card.pmu_live);
        assert!(session.unreadable() && !session.distrusted() && !session.voltage_changed());
        assert!(!session.pmu_runs());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Unreadable));
        assert!(!card.protected() && !card.pmu_live && !session.still_protected());
        assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 7]);
        assert!(session.unreadable() && !session.distrusted());
        card.assert_restored();
    });
}

#[test]
fn stop_after_a_keeping_start_still_releases_the_region_and_checks_the_voltage() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok() && transport.is_ready());
        transport.shut_down();
        card.change_voltage();
        assert_eq!(stop(card, session, Some(unload)), Err(Error::Voltage));
        assert!(!card.protected() && !card.pmu_live && !session.still_protected());
        assert_eq!(card.note_values(note::STOP_FAILURES), [1 << 6]);
        assert!(session.distrusted() && session.voltage_changed());
        card.assert_restored();
    });
}

#[test]
fn a_keeping_start_that_fails_shuts_the_transport_down() {
    for (wrong, error, requests) in [
        (Wrong::NoReply(1), Error::Timeout, 2),
        (Wrong::Refuses(2), Error::PmuFirmware, 3),
        (Wrong::Event(1), Error::PmuFirmware, 2),
        (Wrong::VoltageAt(1), Error::Voltage, 2),
    ] {
        let mut card = Card::with(wrong);
        with_start_keeping(&mut card, |card, session, _, transport, result| {
            assert_eq!(result, Err(error), "{wrong:?}");
            assert_eq!(card.requests.len(), requests, "{wrong:?}");
            assert!(!transport.is_ready(), "{wrong:?}");
            if error == Error::Voltage {
                assert!(
                    session.distrusted() && session.voltage_changed(),
                    "{wrong:?}"
                );
            }
            assert!(!card.pmu_live, "{wrong:?}");
            card.assert_restored();
        });
    }
}

fn p100_power_layout() -> crate::gpu::gp100_power_sensor::Layout {
    use crate::gpu::gp100_power_sensor::{Input, Layout, Sensor};
    Layout {
        port: 2,
        sensors: [
            Sensor {
                addr: 0x40,
                shunt_q8: [0x200; 3],
            },
            Sensor {
                addr: 0x41,
                shunt_q8: [0x100, 0x100, 0x66],
            },
        ],
        board: [
            Input {
                sensor: 0,
                input: 0,
            },
            Input {
                sensor: 0,
                input: 2,
            },
        ],
        board_offset_ma: 400,
    }
}

fn p100_card_reply(addr: u8, reg: u8) -> u16 {
    use crate::gpu::gp100_power_sensor::{DIE_ID_INA3221, MFG_ID_TI};
    match (addr, reg) {
        (0x40, 0xfe) => MFG_ID_TI,
        (0x40, 0xff) => DIE_ID_INA3221,
        (0x40, 0x01) => 10 << 3,
        (0x40, 0x02) => 1542 << 3,
        (0x40, 0x05) => 108 << 3,
        (0x40, 0x06) => 1541 << 3,
        _ => 0,
    }
}

#[test]
fn a_post_start_i2c_read_classifies_sensor_and_firmware_failures() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        card.surface_put(SURFACE_I2C_OFFSET, &[0x54, 0x49, 0, 0]);
        {
            let mut post = session.post_start(transport).unwrap();
            assert_eq!(
                pmu_i2c::post_start_i2c_read_reg16(&mut post, card, 2, 0x40, 0xfe, 100),
                Ok(0x5449)
            );
        }
        // A sensor NACK is a clean firmware reply: the session stays running for a retry.
        card.wrong = Wrong::FwStatus(0x30, 4);
        {
            let mut post = session.post_start(transport).unwrap();
            assert_eq!(
                pmu_i2c::post_start_i2c_read_reg16(&mut post, card, 2, 0x40, 0xfe, 100),
                Err(crate::gpu::pmgr_i2c::I2cError::NoAck)
            );
        }
        assert!(session.pmu_runs() && !session.distrusted() && !session.unreadable());
        assert!(card.pmu_live);
        // A firmware timeout is immediate and fails the session closed.
        card.wrong = Wrong::FwStatus(0x33, 5);
        {
            let mut post = session.post_start(transport).unwrap();
            assert_eq!(
                pmu_i2c::post_start_i2c_read_reg16(&mut post, card, 2, 0x40, 0xfe, 100),
                Err(crate::gpu::pmgr_i2c::I2cError::Timeout)
            );
        }
        assert!(session.distrusted() && !session.voltage_changed() && !session.unreadable());
        assert!(!session.pmu_runs() && !card.pmu_live);
        assert!(session.post_start(transport).is_err());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn the_default_post_start_still_keeps_strict_read_only_gating() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        {
            let mut post = session.post_start(transport).unwrap();
            let mut i2c = encode_rx_reg16(2, 0x40, 0xfe, 100);
            assert_eq!(
                post.call(card, &mut i2c, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES),
                Ok(())
            );
            assert_eq!(card.requests.len(), 4);
            // The read-only handle refuses every write request and every surface write.
            let mut set = volt_request(FUNC_VOLT_SET_VOLTAGE, HIGH_UV);
            assert_eq!(post.call(card, &mut set, 0), Err(Error::PmuFirmware));
            let mut clk = clk_request(0x0a, 0x20);
            assert_eq!(post.call(card, &mut clk, 0), Err(Error::PmuFirmware));
            let mut group = boardobj_group_request(0x0e, 0x12, false).unwrap();
            assert_eq!(post.call(card, &mut group, 0), Err(Error::PmuFirmware));
            assert_eq!(
                post.write_surface(card, 0, &[0u8; 4]),
                Err(Error::PmuFirmware)
            );
            assert_eq!(card.requests.len(), 4);
            assert!(transport.is_ready());
        }
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_p100_poller_stops_through_the_retained_post_start_session() {
    let layout = p100_power_layout();
    let mut card = Card::new();
    card.i2c_reply = Some(p100_card_reply);
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut poller = pmu_i2c::P100PowerPoller::new();
        {
            let mut post = session.post_start(transport).unwrap();
            let poll = poller.poll_with(
                |port, addr, reg, speed| {
                    pmu_i2c::post_start_i2c_read_reg16(&mut post, card, port, addr, reg, speed)
                },
                &layout,
                100,
            );
            match poll {
                pmu_i2c::P100Poll::Reading(board) => {
                    let mw = board.total_mw.unwrap();
                    assert!(mw.abs_diff(34_025) <= 3, "{mw}")
                }
                other => panic!("{other:?}"),
            }
        }
        // A wrong identity is a sensor-level failure: three strikes stop polling, session stays.
        card.i2c_reply = Some(|addr, reg| {
            if reg == 0xfe {
                0x1234
            } else {
                p100_card_reply(addr, reg)
            }
        });
        for _ in 0..pmu_i2c::P100_MAX_SENSOR_FAILURES {
            let mut post = session.post_start(transport).unwrap();
            let poll = poller.poll_with(
                |port, addr, reg, speed| {
                    pmu_i2c::post_start_i2c_read_reg16(&mut post, card, port, addr, reg, speed)
                },
                &layout,
                100,
            );
            if poll != pmu_i2c::P100Poll::Retry {
                assert_eq!(
                    poll,
                    pmu_i2c::P100Poll::Stopped(pmu_i2c::P100_STOP_IDENTITY)
                );
            }
        }
        assert_eq!(poller.stop_reason(), Some(pmu_i2c::P100_STOP_IDENTITY));
        assert_eq!(poller.last_mw(), None);
        assert!(session.pmu_runs() && !session.distrusted() && !session.unreadable());
        // AlreadyStopped sends nothing.
        let requests = card.requests.len();
        {
            let mut post = session.post_start(transport).unwrap();
            assert_eq!(
                poller.poll_with(
                    |port, addr, reg, speed| {
                        pmu_i2c::post_start_i2c_read_reg16(&mut post, card, port, addr, reg, speed)
                    },
                    &layout,
                    100,
                ),
                pmu_i2c::P100Poll::AlreadyStopped
            );
        }
        assert_eq!(card.requests.len(), requests);
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn boardobj_group_request_builds_only_known_envelopes() {
    let group = boardobj_group_request(0x0e, 0x12, false).unwrap();
    assert_eq!(group[0], 0);
    assert_eq!(group[1], 0x0e);
    assert_eq!(group[2], 0x00);
    assert_eq!(group[3], 0);
    // Byte 4 is left zero for the transport's status preset.
    assert_eq!(group[4], 0);
    assert_eq!(group[0x10], 0x12);
    assert_eq!(group[0x11], 0);
    let copy = boardobj_group_request(0x14, 0x23, true).unwrap();
    assert_eq!(copy[0x10], 0x23);
    assert_eq!(copy[0x11], 1);
    for (unit, class) in [
        (0x0e, 0x01),
        (0x0e, 0x22),
        (0x0d, 0x07),
        (0x12, 0x12),
        (0x99, 0x12),
    ] {
        assert_eq!(
            boardobj_group_request(unit, class, false),
            Err(Error::PmuFirmware)
        );
    }
}

#[test]
fn a_write_post_start_accepts_exact_clock_voltage_and_table_requests() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            assert_eq!(card.requests.len(), 3);
            let mut load = build_volt_load_rpc();
            assert_eq!(post.call(card, &mut load, 0), Ok(()));
            let mut rail = build_volt_rail_get_voltage_rpc(0);
            assert_eq!(post.call(card, &mut rail, 0), Ok(()));
            let mut sanity = volt_request(0x05, HIGH_UV);
            assert_eq!(post.call(card, &mut sanity, 0), Ok(()));
            // A target in the window becomes pending, then verifies on readback.
            card.rails_uv = HIGH_UV;
            let mut set = volt_request(FUNC_VOLT_SET_VOLTAGE, HIGH_UV);
            assert_eq!(post.call(card, &mut set, 0), Ok(()));
            for rail in 0..2 {
                let mut get = build_volt_rail_get_voltage_rpc(rail);
                assert_eq!(post.call(card, &mut get, 0), Ok(()));
            }
            for (function, bytes) in [(0x09, 0x94), (0x0a, 0x20), (0x0b, 0xd8)] {
                let mut clk = clk_request(function, bytes);
                assert_eq!(post.call(card, &mut clk, 0), Ok(()));
            }
            let mut i2c = encode_rx_reg16(2, 0x40, 0xfe, 100);
            assert_eq!(
                post.call(card, &mut i2c, pmu_i2c::SCRATCH_ALIGNED_REG16_BYTES),
                Ok(())
            );
            assert_eq!(card.requests.len(), 13);
        }
        assert_eq!(guard.baseline_uv(), HIGH_UV);
        assert_eq!(guard.pending_uv(), [None, None]);
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_write_post_start_accepts_allowlisted_table_set_and_copy_out_requests() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            for (unit, class, copy_out) in [
                (0x0e, 0x12, false),
                (0x0e, 0x13, false),
                (0x0e, 0x14, false),
                (0x14, 0x22, false),
                (0x0d, 0x01, false),
                (0x13, 0x1c, false),
                (0x18, 0x28, true),
            ] {
                let mut group = boardobj_group_request(unit, class, copy_out).unwrap();
                assert_eq!(
                    post.call(card, &mut group, 0x40),
                    Ok(()),
                    "{unit:#x} {class:#x} {copy_out}"
                );
            }
            assert_eq!(card.requests.len(), 10);
        }
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_write_post_start_accepts_only_the_exact_gpio_pin_table_request() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let before = card.requests.len();
            for (len, byte3, byte4) in [(0xd3, 0, 0), (0xd5, 0, 0), (0xd4, 1, 0), (0xd4, 0, 0x1b)] {
                let mut request = vec![0u8; len];
                request[1] = 0x18;
                request[2] = 0x04;
                if len > 4 {
                    request[3] = byte3;
                    request[4] = byte4;
                }
                assert_eq!(
                    post.call(card, &mut request, 0),
                    Err(Error::PmuFirmware),
                    "len {len:#x} byte3 {byte3} byte4 {byte4:#x}"
                );
                assert_eq!(card.requests.len(), before);
            }
            let mut request = vec![0u8; 0xd4];
            request[1] = 0x18;
            request[2] = 0x04;
            request[0x10] = 0x20;
            assert_eq!(post.call(card, &mut request, 0), Ok(()));
            assert_eq!(card.requests.len(), before + 1);
            assert_eq!(
                (card.requests[before].0, card.requests[before].1),
                (0x18, 0x04)
            );
        }
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_write_post_start_accepts_only_the_exact_therm_and_perf_rpcs() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let before = card.requests.len();
            for (unit, function, len, byte3, byte4) in [
                (0x14, 0x06, 0x1b, 0, 0),
                (0x14, 0x06, 0x1d, 0, 0),
                (0x14, 0x06, 0x1c, 1, 0),
                (0x14, 0x06, 0x1c, 0, 0x1b),
                (0x14, 0x0a, 0x13, 0, 0),
                (0x14, 0x0a, 0x15, 0, 0),
                (0x14, 0x0a, 0x14, 1, 0),
                (0x14, 0x0a, 0x14, 0, 0x1b),
                (0x14, 0x04, 0x13, 0, 0),
                (0x14, 0x04, 0x15, 0, 0),
                (0x14, 0x04, 0x14, 1, 0),
                (0x14, 0x04, 0x14, 0, 0x1b),
                (0x13, 0x02, 0x13, 0, 0),
                (0x13, 0x02, 0x15, 0, 0),
                (0x13, 0x02, 0x14, 1, 0),
                (0x13, 0x02, 0x14, 0, 0x1b),
            ] {
                let mut request = vec![0u8; len];
                request[1] = unit;
                request[2] = function;
                request[3] = byte3;
                request[4] = byte4;
                assert_eq!(
                    post.call(card, &mut request, 0),
                    Err(Error::PmuFirmware),
                    "{unit:#x} {function:#x} len {len:#x} byte3 {byte3} byte4 {byte4:#x}"
                );
                assert_eq!(card.requests.len(), before);
            }
            for (unit, function, len, poke) in [
                (0x14u8, 0x06u8, 0x1cusize, None),
                (0x14, 0x0a, 0x14, Some((0x10, 1))),
                (0x14, 0x04, 0x14, Some((0x10, 1))),
                (0x13, 0x02, 0x14, Some((0x10, 1))),
            ] {
                let mut request = vec![0u8; len];
                request[1] = unit;
                request[2] = function;
                if let Some((at, value)) = poke {
                    request[at] = value;
                }
                assert_eq!(post.call(card, &mut request, 0), Ok(()));
                let seen = card.requests.last().unwrap();
                assert_eq!((seen.0, seen.1), (unit, function));
            }
            assert_eq!(card.requests.len(), before + 4);
        }
        assert!(transport.is_ready());
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_write_post_start_refuses_unknown_requests_and_bad_envelopes() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let before = card.requests.len();
            let mut bad: Vec<(Vec<u8>, Error)> = Vec::new();
            for (unit, function, len) in [
                (0x0e, 0x06, 0xd8),
                (0x0d, 0x0c, 0xd8),
                (0x01, 0x02, 0x1c),
                (0x0e, 0x03, 0x20),
                (0x0d, 0x0b, 0x20),
                (0x0e, 0x04, 0x10),
                (0x0d, 0x09, 0x20),
            ] {
                let mut rpc = vec![0u8; len];
                rpc[1] = unit;
                rpc[2] = function;
                bad.push((rpc, Error::PmuFirmware));
            }
            for (unit, class, byte4, copy_out) in [
                (0x12, 0x12, 0, 0),
                (0x0e, 0x22, 0, 0),
                (0x0e, 0x12, 0x1b, 0),
                (0x0e, 0x12, 0, 2),
            ] {
                let mut group = boardobj_group_request(0x0e, 0x12, false).unwrap();
                group[1] = unit;
                group[0x10] = class;
                group[4] = byte4;
                group[0x11] = copy_out;
                bad.push((group.to_vec(), Error::PmuFirmware));
            }
            for (count, rail, floor_bad) in
                [(0, 0, false), (3, 0, false), (2, 2, true), (2, 0, true)]
            {
                let mut set = volt_request(FUNC_VOLT_SET_VOLTAGE, HIGH_UV);
                set[0x14] = count;
                set[0x18] = rail;
                if floor_bad {
                    le::idx::put_u32(&mut set, 0x18 + 8, HIGH_UV[0] + 1);
                }
                bad.push((set.to_vec(), Error::PmuFirmware));
            }
            let mut zero_target = volt_request(FUNC_VOLT_SET_VOLTAGE, [0, HIGH_UV[1]]);
            le::idx::put_u32(&mut zero_target, 0x18 + 4, 0);
            le::idx::put_u32(&mut zero_target, 0x18 + 8, 0);
            bad.push((zero_target.to_vec(), Error::PmuFirmware));
            let mut out_of_window = volt_request(FUNC_VOLT_SET_VOLTAGE, HIGH_UV);
            le::idx::put_u32(&mut out_of_window, 0x18 + 4, GUARD_MAX_UV[0] + 250);
            le::idx::put_u32(&mut out_of_window, 0x18 + 8, GUARD_MAX_UV[0]);
            bad.push((out_of_window.to_vec(), Error::VoltageWindow));
            let mut bad_rail = build_volt_rail_get_voltage_rpc(0);
            bad_rail[0x14] = 2;
            bad.push((bad_rail.to_vec(), Error::PmuFirmware));
            for (mut request, expected) in bad {
                assert_eq!(
                    post.call(card, &mut request, 0),
                    Err(expected),
                    "{request:?}"
                );
                assert_eq!(card.requests.len(), before);
            }
            let mut good = clk_request(0x0a, 0x20);
            assert_eq!(post.call(card, &mut good, 0), Ok(()));
            assert_eq!(card.requests.len(), before + 1);
            assert!(transport.is_ready());
        }
        assert!(!session.distrusted() && !session.unreadable() && !session.voltage_changed());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn the_voltage_guard_validates_its_window_and_baseline() {
    assert!(VoltageGuard::new(RAILS_AT_REST, [700_000, 600_000], GUARD_MAX_UV).is_none());
    assert!(VoltageGuard::new(RAILS_AT_REST, GUARD_MIN_UV, [600_000, 1_000_000]).is_none());
    assert!(VoltageGuard::new(RAILS_AT_REST, [0, 0], GUARD_MAX_UV).is_none());
    assert!(VoltageGuard::new(RAILS_AT_REST, [700_000, 700_000], [600_000, 1_000_000]).is_none());
    let guard = voltage_guard();
    assert_eq!(guard.baseline_uv(), RAILS_AT_REST);
    assert_eq!(guard.pending_uv(), [None, None]);
}

#[test]
fn a_write_session_voltage_guard_accepts_only_verified_rail_targets() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            for rail in 0..2 {
                let mut get = build_volt_rail_get_voltage_rpc(rail);
                assert_eq!(post.call(card, &mut get, 0), Ok(()));
            }
        }
        assert_eq!(guard.baseline_uv(), RAILS_AT_REST);
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let mut set = volt_request(FUNC_VOLT_SET_VOLTAGE, HIGH_UV);
            assert_eq!(post.call(card, &mut set, 0), Ok(()));
        }
        // The target is pending, not the baseline, until its readback arrives.
        assert_eq!(guard.baseline_uv(), RAILS_AT_REST);
        assert_eq!(guard.pending_uv(), [Some(HIGH_UV[0]), Some(HIGH_UV[1])]);
        card.rails_uv = HIGH_UV;
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let mut get = build_volt_rail_get_voltage_rpc(0);
            assert_eq!(post.call(card, &mut get, 0), Ok(()));
        }
        assert_eq!(guard.baseline_uv(), [HIGH_UV[0], RAILS_AT_REST[1]]);
        assert_eq!(guard.pending_uv(), [None, Some(HIGH_UV[1])]);
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let mut get = build_volt_rail_get_voltage_rpc(1);
            assert_eq!(post.call(card, &mut get, 0), Ok(()));
            // The verified value is the new baseline for an ordinary readback.
            let mut get_again = build_volt_rail_get_voltage_rpc(0);
            assert_eq!(post.call(card, &mut get_again, 0), Ok(()));
        }
        assert_eq!(guard.baseline_uv(), HIGH_UV);
        assert_eq!(guard.pending_uv(), [None, None]);
        // Move back down only after the targets verify.
        card.rails_uv = RAILS_AT_REST;
        {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let mut set = volt_request(FUNC_VOLT_SET_VOLTAGE, RAILS_AT_REST);
            assert_eq!(post.call(card, &mut set, 0), Ok(()));
            for rail in 0..2 {
                let mut get = build_volt_rail_get_voltage_rpc(rail);
                assert_eq!(post.call(card, &mut get, 0), Ok(()));
            }
        }
        assert_eq!(guard.baseline_uv(), RAILS_AT_REST);
        assert_eq!(guard.pending_uv(), [None, None]);
        assert!(transport.is_ready());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn a_write_session_voltage_guard_rejects_drift_outside_and_baseline_mismatch() {
    // Baseline mismatch: inside the window, but different from the verified baseline.
    for (set_target, rail, uv) in [
        (None, 0, 700_000),
        (None, 0, GUARD_MAX_UV[0] + 1),
        (None, 1, GUARD_MIN_UV[1] - 1),
        // Drift after a target: inside the window, different from the pending target.
        (Some(HIGH_UV), 0, 799_000),
        // The old baseline is no longer accepted once a target is pending.
        (Some(HIGH_UV), 0, RAILS_AT_REST[0]),
    ] {
        let mut card = Card::new();
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let mut guard = voltage_guard();
            let called = {
                let mut post = session.post_start_write(transport, &mut guard).unwrap();
                if let Some(target) = set_target {
                    let mut set = volt_request(FUNC_VOLT_SET_VOLTAGE, target);
                    assert_eq!(post.call(card, &mut set, 0), Ok(()));
                }
                card.rails_uv[usize::from(rail)] = uv;
                let mut get = build_volt_rail_get_voltage_rpc(rail);
                post.call(card, &mut get, 0)
            };
            assert_eq!(
                called,
                Err(Error::VoltageWindow),
                "{set_target:?} {rail} {uv}"
            );
            assert_eq!(card.requests.len(), 4 + usize::from(set_target.is_some()));
            assert!(!card.pmu_live);
            assert!(session.distrusted());
            assert!(!session.voltage_changed() && !session.unreadable());
            assert!(!session.pmu_runs());
            assert!(!transport.is_ready());
            assert!(session.post_start_write(transport, &mut guard).is_err());
            assert!(session.post_start(transport).is_err());
            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            assert!(!session.still_protected());
            card.assert_restored();
        });
    }
}

#[test]
fn a_write_post_start_failure_shuts_the_transport_down_and_accepts_no_more() {
    for (wrong, expected) in [
        (Wrong::Refuses(3), Error::PmuFirmware),
        (Wrong::NoReply(3), Error::Timeout),
        (Wrong::Irregular(3), Error::PmuFirmware),
        (Wrong::Halts(3), Error::PmuFirmware),
        (Wrong::Event(3), Error::PmuFirmware),
        (Wrong::TrailingRefused(3), Error::PmuFirmware),
        (Wrong::Short(3), Error::PmuFirmware),
    ] {
        let mut card = Card::with(wrong);
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok(), "{wrong:?}");
            let mut guard = voltage_guard();
            let called = {
                let mut post = session.post_start_write(transport, &mut guard).unwrap();
                let mut request = clk_request(0x0a, 0x20);
                post.call(card, &mut request, 0)
            };
            assert_eq!(called, Err(expected), "{wrong:?}");
            assert_eq!(card.requests.len(), 4, "{wrong:?}");
            assert!(!card.pmu_live, "{wrong:?}");
            assert!(session.distrusted(), "{wrong:?}");
            assert!(
                !session.voltage_changed() && !session.unreadable(),
                "{wrong:?}"
            );
            assert!(!session.pmu_runs(), "{wrong:?}");
            assert!(!transport.is_ready(), "{wrong:?}");
            assert!(
                session.post_start_write(transport, &mut guard).is_err(),
                "{wrong:?}"
            );
            assert!(session.post_start(transport).is_err(), "{wrong:?}");
            assert_eq!(card.requests.len(), 4, "{wrong:?}");
            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Ok(()), "{wrong:?}");
            assert!(!session.still_protected(), "{wrong:?}");
            card.assert_restored();
        });
    }
}

#[test]
fn a_write_session_writes_only_preencoded_surface_bytes_within_bounds() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut guard = voltage_guard();
        let called = {
            let mut post = session.post_start_write(transport, &mut guard).unwrap();
            let bytes = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
            assert_eq!(post.write_surface(card, 0x40, &bytes), Ok(()));
            assert_eq!(card.surface_get(0x40), 0x4433_2211);
            assert_eq!(card.surface_get(0x44), 0x8877_6655);
            let stores = card.stores.len();
            for (offset, bytes) in [
                (0x40, &[][..]),
                (0x40, &[0x11, 0x22, 0x33][..]),
                (2, &[0xaa; 4][..]),
                (SURFACE_BYTES as u32, &[0xaa; 4][..]),
                ((SURFACE_BYTES - 4) as u32, &[0xaa; 8][..]),
            ] {
                assert_eq!(
                    post.write_surface(card, offset, bytes),
                    Err(Error::PmuFirmware)
                );
            }
            assert_eq!(card.stores.len(), stores);
            assert_eq!(card.surface_get(0x40), 0x4433_2211);
            // A word that does not keep the write fails the session.
            let address = card.translate(SURFACE_VA + 0x80);
            card.stuck = Some(address);
            post.write_surface(card, 0x80, &[0xaa; 4])
        };
        assert_eq!(called, Err(Error::Memory));
        assert!(!transport.is_ready());
        assert!(!card.pmu_live);
        assert!(session.distrusted());
        assert!(!session.voltage_changed() && !session.unreadable());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

/// Whether the driver's own files fit a start. Prints no content.
#[test]
#[ignore = "set NV_RS_GP100_FIRMWARE to gp100.fw and NV_RS_GP100_LINUX_FIRMWARE to nvidia/gp100"]
fn the_580_records_fit_the_start() {
    use crate::gpu::{
        firmware_pack::Pack,
        firmware_unpack::{self, Workspace},
        wpr_blob::{self, Composed, Gp100Inputs},
    };
    use std::{boxed::Box, env::var_os, fs::read, path::PathBuf};
    let bytes = read(var_os("NV_RS_GP100_FIRMWARE").unwrap()).unwrap();
    let directory = PathBuf::from(var_os("NV_RS_GP100_LINUX_FIRMWARE").unwrap());
    let boot: Vec<u8> = read(directory.join("acr/bl.bin")).unwrap();
    let pack = Pack::parse(&bytes).unwrap();
    let mut workspace = Box::new(Workspace::new());
    let mut decode = |descriptor| {
        let record = pack.descriptor(descriptor).unwrap();
        let mut output = vec![0; record.header.decoded_size as usize];
        let limits = firmware_unpack::Limits {
            max_output: output.len(),
            max_blocks: 4096,
            max_symbols: 1 << 24,
        };
        firmware_unpack::unpack(
            record.header,
            record.stored,
            &mut output,
            &mut workspace,
            limits,
        )
        .unwrap();
        output
    };

    // The ACR: the version-1 descriptor and the signature fit its data.
    let acr = [
        0x114_fb60, 0x114_fb78, 0x114_fc50, 0x114_fc68, 0x114_fc80, 0x114_fc98,
    ]
    .map(&mut decode);
    let [image, layout, production, debug, patch_location, signature_index] = &acr;
    let records = gp100_acr::LoadRecords {
        image,
        layout,
        production,
        debug,
        patch_location,
        signature_index,
    };
    let firmware = gp100_acr::AcrFirmware::from_records(&records, &boot).unwrap();
    let place = Layout::new(VRAM, &[]).unwrap();
    let mut load = vec![0; firmware.image_size()];
    let (shadow, wpr) = (place.shadow(), place.wpr());
    firmware
        .load_image_with_shadow(shadow, wpr, REGION_BYTES, false, &mut load)
        .unwrap();
    assert!(load.len() <= CODE_BYTES);

    // The region image names the PMU's entry. HWCFG is a Tesla P100's.
    let inputs = Gp100Inputs {
        region_base: wpr,
        pmu_debug_word: 0,
        pmu_hwcfg: 0x400d_40c0,
    };
    let mut region = vec![0; REGION_BYTES as usize];
    let mut scratch = vec![0; wpr_blob::gp100_scratch_bytes(&pack).unwrap()];
    let mut composed = Composed::EMPTY;
    wpr_blob::compose_gp100_into(
        &pack,
        &inputs,
        &mut Workspace::new(),
        &mut scratch,
        &mut region,
        &mut composed,
    )
    .unwrap();
    assert_eq!(composed.count, 3);
    assert!(boot_vector(&region).is_some_and(|vector| vector < 0xc000));
}

#[test]
fn refused_message_after_request_reply_fails_boot() {
    for index in [2, 0, 1] {
        let mut card = Card::with(Wrong::TrailingRefused(index));
        with_start(&mut card, |card, session, _, result| {
            assert_eq!(result, Err(Error::PmuFirmware));
            assert_eq!(
                card.note_values(note::FAILED_STAGE),
                [Stage::Requests as u32]
            );
            assert_eq!(card.requests.len(), index + 1);
            assert!(session.distrusted());
        });
    }
}
