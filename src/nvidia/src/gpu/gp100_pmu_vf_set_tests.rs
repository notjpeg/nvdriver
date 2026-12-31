extern crate std;

use super::*;
use std::format;
use std::println;
use std::vec;
use std::vec::Vec;

fn install_mask(window: &mut [u8], count: usize) {
    for slot in 0..count {
        window[MASK_OFFSET + slot / 8] |= 1 << (slot % 8);
    }
}

fn entry_start(slot: usize) -> usize {
    HEADER_BYTES + slot * ENTRY_STRIDE
}

fn fixture_count(count: usize, bytes: usize) -> Vec<u8> {
    let mut window = vec![0u8; bytes];
    if bytes < HEADER_BYTES {
        return window;
    }
    window[0] = GROUP_TYPE;
    window[2] = CLASS_VF_POINT;
    idx::put_u16(&mut window, HEADER_COUNT_OFFSET, count as u16);
    install_mask(&mut window, count);
    window
}

fn fixture(count: usize) -> Vec<u8> {
    fixture_count(count, HEADER_BYTES + count * ENTRY_STRIDE)
}

fn captured_layout(gpc_slots: u16, gpc_type: u8, fixed_type: u8) -> VfSetEntryLayout {
    VfSetEntryLayout::Captured {
        type_offset: 0,
        freq_offset: 0x0c,
        volt_offset: 0x10,
        gpc_slots,
        gpc_type,
        fixed_type,
    }
}

fn fill_entries(window: &mut [u8], count: usize, gpc_slots: usize) {
    for slot in 0..count {
        let start = entry_start(slot);
        if slot < gpc_slots {
            window[start] = 3;
            let i = slot as u32;
            idx::put_u32(window, start + 0x0c, 405 + 15 * i);
            idx::put_u32(window, start + 0x10, 450_000 + 6250 * i);
        } else {
            window[start] = 2;
            let i = (slot - gpc_slots) as u32;
            idx::put_u32(window, start + 0x0c, 850 + 25 * i);
            idx::put_u32(window, start + 0x10, 618_750 + 25_000 * i);
        }
    }
}

fn fixture_hash(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

#[test]
fn request_and_descriptor_match_the_class5_set_shape() {
    let request = build_clk_vf_point_set_rpc();
    let mut expected = [0u8; REQUEST_BYTES];
    expected[1] = UNIT_CLK;
    expected[0x10] = CLASS_VF_POINT;
    assert_eq!(request, expected);
    assert_eq!(request, group_request(UNIT_CLK, CLASS_VF_POINT, false));
    assert_eq!(request[4], 0, "byte 4 stays zero for the transport");
    assert_eq!(request[1], 0x0d);
    assert_eq!(request[2], 0);
    assert_eq!(request[0x10], 0x05);
    assert_eq!(request[0x11], 0);

    let desc = super::super::gp100_pmu_volt_therm_clk::group(UNIT_CLK, CLASS_VF_POINT)
        .expect("P100 CLK_VF_POINT descriptor");
    assert_eq!(desc.scratch, Some(SCRATCH_BYTES as u32));
    assert_eq!(SCRATCH_BYTES, 0x110);
    assert_eq!(desc.set.surface, SET_OFFSET as u32);
    assert_eq!(desc.set.surface, 0x08a370);
    assert_eq!(desc.set.header, HEADER_BYTES as u32);
    assert_eq!(desc.set.entry, ENTRY_STRIDE as u32);
    assert_eq!(desc.set.region, SET_BYTES as u32);
    assert_eq!(desc.set.region, 0x10110);
    assert_eq!(desc.set.slots, MAX_SLOTS as u32);
    assert_eq!(SET_BYTES, HEADER_BYTES + MAX_SLOTS * ENTRY_STRIDE);
    assert_eq!(DUAL_SET_BYTES, 2 * SET_BYTES);
    assert_eq!(desc.request(false), request);
    assert_eq!(
        desc.oracle,
        super::super::gp100_pmu_volt_therm_clk::OracleStatus::UnprovenEncoder
    );
}

#[test]
fn parse_accepts_exact_full_and_trimmed_single_table_windows() {
    for count in [1usize, 132, MAX_SLOTS] {
        let window = fixture(count);
        let vf = P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).unwrap();
        assert_eq!(vf.layout(), VfSetLayout::ObservedSingleTable);
        assert_eq!(vf.len(), count);
        assert!(!vf.is_empty());
    }

    let mut full = fixture_count(132, SET_BYTES);
    // Entries are opaque to geometry parsing: arbitrary type/zero bytes do
    // not change the header/geometry result.
    full[entry_start(0)] = 0xff;
    idx::put_u32(&mut full, entry_start(0) + 0x0c, 0);
    let vf = P100VfSet::parse(&full, VfSetLayout::ObservedSingleTable).unwrap();
    assert_eq!(vf.len(), 132);

    let full = fixture_count(MAX_SLOTS, SET_BYTES);
    let vf = P100VfSet::parse(&full, VfSetLayout::ObservedSingleTable).unwrap();
    assert_eq!(vf.len(), MAX_SLOTS);
}

#[test]
fn parse_refuses_unproven_layout_and_unproven_or_dual_extents() {
    assert_eq!(VfSetLayout::live(), Err(Refusal::LayoutUnproven));
    let window = fixture(132);
    assert_eq!(
        P100VfSet::parse(&window, VfSetLayout::Unproven).err(),
        Some(Refusal::LayoutUnproven)
    );
    assert!(P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).is_ok());

    let mut dual = fixture_count(132, DUAL_SET_BYTES);
    assert_eq!(
        P100VfSet::parse(&dual, VfSetLayout::ObservedSingleTable).err(),
        Some(Refusal::DualTableUnproven)
    );
    // The dual extent is refused before header validation.
    dual[0] = 0;
    assert_eq!(
        P100VfSet::parse(&dual, VfSetLayout::ObservedSingleTable).err(),
        Some(Refusal::DualTableUnproven)
    );

    let needed = HEADER_BYTES + 132 * ENTRY_STRIDE;
    for bytes in [
        0,
        HEADER_BYTES - 1,
        HEADER_BYTES,
        HEADER_BYTES + 1,
        needed - 1,
        needed + 1,
        SET_BYTES - 1,
        SET_BYTES + 1,
        DUAL_SET_BYTES - 1,
        DUAL_SET_BYTES + 1,
    ] {
        let bad = fixture_count(132, bytes);
        assert_eq!(
            P100VfSet::parse(&bad, VfSetLayout::ObservedSingleTable).err(),
            Some(Refusal::ExtentUnproven),
            "length {bytes:#x}"
        );
    }

    // A count that needs more than a trimmed window still refuses the short
    // extent before reading past the buffer.
    let mut short = fixture(132);
    idx::put_u16(&mut short, HEADER_COUNT_OFFSET, MAX_SLOTS as u16);
    assert_eq!(
        P100VfSet::parse(&short, VfSetLayout::ObservedSingleTable).err(),
        Some(Refusal::ExtentUnproven)
    );
}

#[test]
fn parse_refuses_header_count_and_mask() {
    let base = fixture(132);
    for (offset, bad) in [(0, 4), (0, 6), (2, 4), (2, 6)] {
        let mut window = base.clone();
        window[offset] = bad;
        assert_eq!(
            P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).err(),
            Some(Refusal::Header),
            "header byte {offset}"
        );
    }
    for count in [0u16, (MAX_SLOTS + 1) as u16, u16::MAX] {
        let mut window = base.clone();
        idx::put_u16(&mut window, HEADER_COUNT_OFFSET, count);
        assert_eq!(
            P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).err(),
            Some(Refusal::Header),
            "count {count}"
        );
    }
    for slot in [0usize, 7, 8, 127, 131] {
        let mut window = base.clone();
        window[MASK_OFFSET + slot / 8] &= !(1 << (slot % 8));
        assert_eq!(
            P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).err(),
            Some(Refusal::Mask),
            "cleared slot {slot}"
        );
    }
    for slot in [132usize, 133, 2047] {
        let mut window = base.clone();
        window[MASK_OFFSET + slot / 8] |= 1 << (slot % 8);
        assert_eq!(
            P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).err(),
            Some(Refusal::Mask),
            "extra slot {slot}"
        );
    }
}

#[test]
fn entry_decode_refuses_until_captured_layout_is_explicit() {
    assert_eq!(VfSetEntryLayout::live(), Err(Refusal::EntryLayoutUnproven));
    let mut window = fixture(4);
    fill_entries(&mut window, 4, 2);
    let vf = P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).unwrap();

    assert_eq!(
        vf.decode_entries(VfSetEntryLayout::Unproven).err(),
        Some(Refusal::EntryLayoutUnproven)
    );

    for layout in [
        VfSetEntryLayout::Captured {
            type_offset: ENTRY_STRIDE as u8,
            freq_offset: 0x0c,
            volt_offset: 0x10,
            gpc_slots: 2,
            gpc_type: 3,
            fixed_type: 2,
        },
        VfSetEntryLayout::Captured {
            type_offset: 0,
            freq_offset: 0x1d,
            volt_offset: 0x10,
            gpc_slots: 2,
            gpc_type: 3,
            fixed_type: 2,
        },
        VfSetEntryLayout::Captured {
            type_offset: 0,
            freq_offset: 0x0c,
            volt_offset: 0x0e,
            gpc_slots: 2,
            gpc_type: 3,
            fixed_type: 2,
        },
        VfSetEntryLayout::Captured {
            type_offset: 0x0c,
            freq_offset: 0x0c,
            volt_offset: 0x10,
            gpc_slots: 2,
            gpc_type: 3,
            fixed_type: 2,
        },
        // More GPC slots than the header count.
        captured_layout(5, 3, 2),
    ] {
        assert_eq!(
            vf.decode_entries(layout).err(),
            Some(Refusal::EntryLayoutUnproven),
            "layout {layout:?}"
        );
    }

    let entries = vf.decode_entries(captured_layout(2, 3, 2)).unwrap();
    assert_eq!(entries.len(), 4);
    assert!(!entries.is_empty());
    let points: Vec<_> = entries.points().collect();
    assert_eq!(points.len(), 4);
    assert_eq!(
        points[0],
        VfSetPoint {
            slot: 0,
            freq: 405,
            volt: 450_000,
        }
    );
    assert_eq!(
        points[1],
        VfSetPoint {
            slot: 1,
            freq: 420,
            volt: 456_250,
        }
    );
    assert_eq!(
        points[2],
        VfSetPoint {
            slot: 2,
            freq: 850,
            volt: 618_750,
        }
    );
    assert_eq!(
        points[3],
        VfSetPoint {
            slot: 3,
            freq: 875,
            volt: 643_750,
        }
    );
    let gpc: Vec<_> = entries.gpc_points().collect();
    assert_eq!(gpc.len(), 2);
    assert_eq!(gpc[0], points[0]);
    assert_eq!(gpc[1], points[1]);
}

#[test]
fn entry_decode_refuses_type_zero_and_decreasing_points() {
    let layout = captured_layout(2, 3, 2);
    let base = fixture(4);
    let mut good = base.clone();
    fill_entries(&mut good, 4, 2);

    for slot in [0usize, 1, 2, 3] {
        let mut window = good.clone();
        window[entry_start(slot)] ^= 1;
        let vf = P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).unwrap();
        assert_eq!(
            vf.decode_entries(layout).err(),
            Some(Refusal::Type),
            "type at slot {slot}"
        );
        for field in [0x0c, 0x10] {
            let mut window = good.clone();
            let at = entry_start(slot) + field;
            idx::put_u32(&mut window, at, 0);
            let vf = P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).unwrap();
            assert_eq!(
                vf.decode_entries(layout).err(),
                Some(Refusal::ZeroPoint),
                "slot {slot} field {field:#x}"
            );
        }
    }

    // A plateau (equal frequency and voltage) is a valid monotonic curve.
    let mut plateau = good.clone();
    let first = (
        idx::u32(&good, entry_start(0) + 0x0c),
        idx::u32(&good, entry_start(0) + 0x10),
    );
    idx::put_u32(&mut plateau, entry_start(1) + 0x0c, first.0);
    idx::put_u32(&mut plateau, entry_start(1) + 0x10, first.1);
    let vf = P100VfSet::parse(&plateau, VfSetLayout::ObservedSingleTable).unwrap();
    assert!(vf.decode_entries(layout).is_ok());

    for (field, bad) in [(0x0c, 404), (0x10, 449_999)] {
        let mut window = good.clone();
        let at = entry_start(1) + field;
        idx::put_u32(&mut window, at, bad);
        let vf = P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable).unwrap();
        assert_eq!(
            vf.decode_entries(layout).err(),
            Some(Refusal::NotMonotonic),
            "field {field:#x}"
        );
    }

    // Fixed slots are type-checked but not part of the monotonic curve.
    let mut fixed_dec = good.clone();
    idx::put_u32(&mut fixed_dec, entry_start(3) + 0x0c, 1);
    let vf = P100VfSet::parse(&fixed_dec, VfSetLayout::ObservedSingleTable).unwrap();
    assert!(vf.decode_entries(layout).is_ok());
}

#[test]
fn prerequisites_keep_set_after_tables_and_status_after_all_steps() {
    let mut state = P100Class5Prerequisites::new();
    assert_eq!(state.ready_for_set(), Err(NotReady::PerfTables));
    assert_eq!(state.ready_for_status(), Err(NotReady::PerfTables));
    assert_eq!(
        state.require_set(),
        Err(Refusal::PrerequisiteMissing(Class5Step::PerfTables))
    );
    assert_eq!(state.status_completed(), Err(NotReady::VfStatus));

    // Steps #1..#33: SET is not ready until every required table group
    // completed; optional PMGR #5..#9 may be skipped.
    let before_set = [
        (Class5Step::PerfTables, Some(NotReady::VoltTables)),
        (Class5Step::PmgrTables, Some(NotReady::VoltTables)),
        (Class5Step::VoltTables, Some(NotReady::ThermTables)),
        (Class5Step::ThermTables, Some(NotReady::ClkTables)),
        (Class5Step::ClkTables, None),
    ];
    for (step, after) in before_set {
        assert_eq!(state.mark(step), Ok(()));
        match after {
            Some(next) => {
                assert_eq!(state.ready_for_set(), Err(next), "{step:?}");
                assert_eq!(state.ready_for_status(), Err(next), "{step:?}");
            }
            None => {
                assert_eq!(state.ready_for_set(), Ok(()));
                assert_eq!(state.require_set(), Ok(()));
                // Status still requires the SET upload itself (#34).
                assert_eq!(state.ready_for_status(), Err(NotReady::VfSet));
            }
        }
    }

    // Out-of-order steps record nothing and name the first missing step.
    let mut fresh = P100Class5Prerequisites::new();
    assert_eq!(fresh.mark(Class5Step::VfSet), Err(NotReady::PerfTables));
    assert_eq!(fresh.mark(Class5Step::VfStatus), Err(NotReady::PerfTables));
    assert!(!fresh.is_done(Class5Step::VfSet));
    assert!(!fresh.is_done(Class5Step::VfStatus));

    // Steps #34..#41: STATUS is not ready until every step completed.
    let after_set = [
        (Class5Step::VfSet, Some(NotReady::ClkLoad)),
        (Class5Step::ClkLoad, Some(NotReady::Class6)),
        (Class5Step::Class6, Some(NotReady::PerfLoad)),
        (Class5Step::PerfLoad, Some(NotReady::VfeCopyOut)),
        (Class5Step::VfeCopyOut, Some(NotReady::RailLimits)),
        (Class5Step::RailLimits, None),
    ];
    for (step, after) in after_set {
        assert_eq!(state.mark(step), Ok(()));
        match after {
            Some(next) => assert_eq!(state.ready_for_status(), Err(next), "{step:?}"),
            None => {
                assert_eq!(state.ready_for_status(), Ok(()));
                assert_eq!(state.require_status(), Ok(()));
                assert_eq!(state.status_completed(), Err(NotReady::VfStatus));
            }
        }
    }

    assert_eq!(state.mark(Class5Step::VfStatus), Ok(()));
    assert_eq!(state.status_completed(), Ok(()));
    assert!(state.is_done(Class5Step::VfStatus));
    assert_eq!(state.ready_for_set(), Ok(()));
    assert_eq!(state.ready_for_status(), Ok(()));

    // Every step's NotReady round-trips to the same step.
    for step in Class5Step::ALL {
        assert_eq!(step.not_ready().step(), step);
        assert_eq!(
            Refusal::from(step.not_ready()),
            Refusal::PrerequisiteMissing(step)
        );
        assert_eq!(step.is_optional(), step == Class5Step::PmgrTables);
    }
}

#[test]
fn prerequisites_skip_optional_pmgr_like_the_upload_plan() {
    let mut state = P100Class5Prerequisites::new();
    assert_eq!(state.mark(Class5Step::PerfTables), Ok(()));
    assert_eq!(state.ready_for_set(), Err(NotReady::VoltTables));
    assert_eq!(state.mark(Class5Step::VoltTables), Ok(()));
    assert_eq!(state.mark(Class5Step::ThermTables), Ok(()));
    assert_eq!(state.mark(Class5Step::ClkTables), Ok(()));
    assert_eq!(state.ready_for_set(), Ok(()));
    assert!(!state.is_done(Class5Step::PmgrTables));

    for step in [
        Class5Step::VfSet,
        Class5Step::ClkLoad,
        Class5Step::Class6,
        Class5Step::PerfLoad,
        Class5Step::VfeCopyOut,
        Class5Step::RailLimits,
    ] {
        assert_eq!(state.mark(step), Ok(()), "{step:?}");
    }
    assert_eq!(state.ready_for_status(), Ok(()));
    assert!(!state.is_done(Class5Step::PmgrTables));
}

#[test]
fn live_emit_and_query_always_refuse() {
    let mut sink_calls = 0u32;
    let mut sink = |_addr: u32, _byte: u8| sink_calls += 1;
    assert_eq!(emit(&mut sink), Err(Refusal::UnprovenEncoder));
    assert_eq!(sink_calls, 0);

    let single = fixture(132);
    assert_eq!(live_query(&single).err(), Some(Refusal::UnprovenEncoder));
    let full = fixture_count(132, SET_BYTES);
    assert_eq!(live_query(&full).err(), Some(Refusal::UnprovenEncoder));
    let dual = fixture_count(132, DUAL_SET_BYTES);
    assert_eq!(live_query(&dual).err(), Some(Refusal::UnprovenEncoder));
    assert_eq!(live_query(&[]).err(), Some(Refusal::UnprovenEncoder));
}

#[test]
fn optional_real_capture_diagnostic_skips_when_fixture_absent() {
    let Some(home) = std::env::var_os("HOME") else {
        println!("skipped: p100_vf_set_capture: HOME not set");
        return;
    };
    // Card fixture tokens match the P100 VBIOS shapes used by the ROM tests:
    // "0a" is 86.00.41.00.06 and "09" is 86.00.4d.00.01.
    for (card, vbios) in [("0a", "86.00.41.00.06"), ("09", "86.00.4d.00.01")] {
        let path =
            std::path::PathBuf::from(&home).join(format!("nvdriver-test/p100-vfset-{card}.bin"));
        let window = match std::fs::read(&path) {
            Ok(window) => window,
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
                println!("skipped: p100_vf_set_capture_{card} ({vbios}): fixture not found");
                continue;
            }
            Err(err) => panic!("{card} ({vbios}): read capture: {err}"),
        };
        let hash = fixture_hash(&window);
        println!(
            "P100 VF SET capture {card} (VBIOS {vbios}): bytes {:#x}, hash {hash:#018x}",
            window.len()
        );
        assert_eq!(
            window.len(),
            SET_BYTES,
            "{card} ({vbios}): capture must be the exact single-table extent; \
             the dual extent is refused as DualTableUnproven"
        );
        let vf = P100VfSet::parse(&window, VfSetLayout::ObservedSingleTable)
            .unwrap_or_else(|refusal| panic!("{card} ({vbios}): {refusal:?}"));
        assert_eq!(window[0], GROUP_TYPE, "{card} ({vbios}): header type");
        assert_eq!(window[2], CLASS_VF_POINT, "{card} ({vbios}): class");
        let count = usize::from(idx::u16(&window, HEADER_COUNT_OFFSET));
        assert!(
            (MIN_SLOTS..=MAX_SLOTS).contains(&count),
            "{card} ({vbios}): header count {count}"
        );
        assert_eq!(vf.len(), count, "{card} ({vbios}): parsed slot count");
        for slot in 0..MAX_SLOTS {
            let set = window[MASK_OFFSET + slot / 8] & (1 << (slot % 8)) != 0;
            assert_eq!(set, slot < count, "{card} ({vbios}): mask slot {slot}");
        }
        let gpc_slots = (0..count)
            .take_while(|&slot| window[entry_start(slot)] == 3)
            .count();
        assert!(
            gpc_slots > 0,
            "{card} ({vbios}): observed type pattern has no type-3 GPC slots"
        );
        assert!(
            gpc_slots < count,
            "{card} ({vbios}): observed type pattern has no type-2 fixed slots"
        );
        assert!(
            (gpc_slots..count).all(|slot| window[entry_start(slot)] == 2),
            "{card} ({vbios}): observed type pattern is a type-3 GPC prefix \
             followed by type-2 fixed slots"
        );
        println!(
            "  single-table shape: slots {count}, GPC type-3 {gpc_slots}, fixed type-2 {}",
            count - gpc_slots
        );
    }
}
