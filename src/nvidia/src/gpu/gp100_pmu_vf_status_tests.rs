extern crate std;

use super::super::gp100_clock_plan::tests::p100_plan;
use super::super::gp100_clock_tables::{FIXED, MASTER, SLAVE};
use super::super::gp100_vfe::tests::{fixture_image, with_tables};
use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

const MIN_READ_BYTES: usize = HEADER_BYTES + MIN_SLOTS * ENTRY_STRIDE;
const SECOND_VOLT_OFFSET: usize = 0x14;

fn install_mask(status: &mut [u8], count: usize) {
    for slot in 0..count {
        status[MASK_OFFSET + slot / 8] |= 1 << (slot % 8);
    }
}

fn entry_start(slot: usize) -> usize {
    HEADER_BYTES + slot * ENTRY_STRIDE
}

fn fixture_count(count: usize, bytes: usize) -> Vec<u8> {
    let mut status = vec![0u8; bytes];
    if bytes < HEADER_BYTES {
        return status;
    }
    status[0] = GROUP_TYPE;
    status[2] = CLASS_VF_POINT;
    idx::put_u16(&mut status, HEADER_COUNT_OFFSET, count as u16);
    install_mask(&mut status, count);
    for slot in 0..count {
        let start = entry_start(slot);
        if slot < GPC_SLOTS {
            status[start] = ENTRY_TYPE_GPC;
            let i = slot as u32;
            idx::put_u32(&mut status, start + FREQ_OFFSET, 405 + 15 * i);
            idx::put_u32(&mut status, start + VOLT_OFFSET, 450_000 + 6250 * i);
            idx::put_u32(&mut status, start + SECOND_VOLT_OFFSET, 450_000 + 6250 * i);
        } else {
            status[start] = ENTRY_TYPE_FIXED;
            let fixed = [
                (850u32, 618_750u32),
                (810, 643_750),
                (1080, 693_750),
                (1325, 768_750),
            ];
            let (freq, volt) = fixed[(slot - GPC_SLOTS) % fixed.len()];
            idx::put_u32(&mut status, start + FREQ_OFFSET, freq);
            idx::put_u32(&mut status, start + VOLT_OFFSET, volt);
            idx::put_u32(&mut status, start + SECOND_VOLT_OFFSET, 700_000);
        }
    }
    status
}

fn fixture(bytes: usize) -> Vec<u8> {
    fixture_count(MIN_SLOTS, bytes)
}

fn rail_map() -> VfRailMap {
    VfRailMap::new(
        RailSlice {
            first_slot: 0,
            slots: GPC_SLOTS,
            volt_offset: VOLT_OFFSET,
        },
        RailSlice {
            first_slot: 0,
            slots: GPC_SLOTS,
            volt_offset: SECOND_VOLT_OFFSET,
        },
    )
    .unwrap()
}

fn p100_clocks() -> ValidatedClk {
    ValidatedClk {
        hal: 1,
        domain_mask: 0x3ff,
        programmable_mask: 0x137,
        master_mask: 0x101,
        slave_mask: 0x36,
        fixed_mask: 0x2c8,
        program_count: 11,
        fll_mask: 0x1ff,
        fll_count: 9,
        fll_device_mask: 0x1ff,
        fll_domain_mask: 0x17,
        vin_mask: 0xff,
        vin_count: 8,
        vin_device_mask: 0xff,
        vin_domain_mask: 0x3,
        controller_mask: 0x1ff,
        controller_count: 9,
        controller_stride: 42,
        controller_domain_mask: 0x17,
        controller_id_mask: 0x1ff,
    }
}

fn p100_domains() -> [DomainTarget; 4] {
    [
        DomainTarget {
            domain: 0,
            target_mhz: 810,
        },
        DomainTarget {
            domain: 1,
            target_mhz: 1544,
        },
        DomainTarget {
            domain: 2,
            target_mhz: 1544,
        },
        DomainTarget {
            domain: 4,
            target_mhz: 1670,
        },
    ]
}

#[test]
fn request_and_descriptor_match_the_class5_shape() {
    let request = build_clk_vf_point_get_status_rpc();
    let mut expected = [0u8; REQUEST_BYTES];
    expected[1] = UNIT_CLK;
    expected[0x10] = CLASS_VF_POINT;
    expected[0x11] = 1;
    assert_eq!(request, expected);
    assert_eq!(request, group_request(UNIT_CLK, CLASS_VF_POINT, true));
    assert_eq!(request[4], 0, "byte 4 stays zero for the transport");
    assert_eq!(request[1], 0x0d);
    assert_eq!(request[2], 0);
    assert_eq!(request[0x10], 0x05);

    let desc = super::super::gp100_pmu_volt_therm_clk::group(UNIT_CLK, CLASS_VF_POINT)
        .expect("P100 CLK_VF_POINT descriptor");
    assert_eq!(desc.scratch, Some(SCRATCH_BYTES as u32));
    assert_eq!(SCRATCH_BYTES, 0x110);
    let status = desc.copy_out().expect("class-5 status region");
    assert_eq!(status.surface, STATUS_OFFSET as u32);
    assert_eq!(status.surface, 0xb8c50);
    assert_eq!(status.header, HEADER_BYTES as u32);
    assert_eq!(status.entry, ENTRY_STRIDE as u32);
    // The descriptor reports the dual-table region (two 0x50110 windows)
    // while `slots` counts one table's 2048 slots.
    assert_eq!(status.region, DUAL_STATUS_BYTES as u32);
    assert_eq!(status.region, 0xa0220);
    assert_eq!(status.slots, MAX_SLOTS as u32);
    assert_eq!(OBSERVED_COPY_OUT_BYTES, 0x50110);
    assert_eq!(OBSERVED_COPY_OUT_BYTES, 0x110 + 2048 * 0xa0);
    assert_eq!(DUAL_STATUS_BYTES, 2 * OBSERVED_COPY_OUT_BYTES);
    assert_ne!(OBSERVED_COPY_OUT_BYTES, DUAL_STATUS_BYTES);
}

#[test]
fn parse_trims_and_accepts_single_table_extents() {
    for bytes in [MIN_READ_BYTES, OBSERVED_COPY_OUT_BYTES] {
        let status = fixture(bytes);
        let vf = P100VfStatus::parse(&status, VfLayout::ObservedClass5).unwrap();
        assert_eq!(vf.layout(), VfLayout::ObservedClass5);
        assert_eq!(vf.len(), MIN_SLOTS);
        assert!(!vf.is_empty());
        let raw: Vec<_> = vf.raw_points().collect();
        assert_eq!(raw.len(), MIN_SLOTS);
        assert_eq!(
            raw[0],
            VfPoint {
                slot: 0,
                freq_mhz: 405,
                volt_uv: 450_000,
            }
        );
        assert_eq!(
            raw[127],
            VfPoint {
                slot: 127,
                freq_mhz: 405 + 15 * 127,
                volt_uv: 450_000 + 6250 * 127,
            }
        );
        assert_eq!(
            raw[128],
            VfPoint {
                slot: 128,
                freq_mhz: 850,
                volt_uv: 618_750,
            }
        );
        assert_eq!(
            raw[131],
            VfPoint {
                slot: 131,
                freq_mhz: 1325,
                volt_uv: 768_750,
            }
        );
        let gpc: Vec<_> = vf.gpc_points().collect();
        assert_eq!(gpc.len(), GPC_SLOTS);
        assert_eq!(gpc[0], raw[0]);
        assert_eq!(gpc[127], raw[127]);
    }

    let full = fixture_count(MAX_SLOTS, OBSERVED_COPY_OUT_BYTES);
    let vf = P100VfStatus::parse(&full, VfLayout::ObservedClass5).unwrap();
    assert_eq!(vf.len(), MAX_SLOTS);
}

#[test]
fn parse_refuses_unproven_layout_and_ambiguous_extents() {
    assert_eq!(VfLayout::live(), Err(Refusal::LayoutUnproven));
    let status = fixture(MIN_READ_BYTES);
    assert_eq!(
        P100VfStatus::parse(&status, VfLayout::Unproven).err(),
        Some(Refusal::LayoutUnproven)
    );
    assert!(P100VfStatus::parse(&status, VfLayout::ObservedClass5).is_ok());

    for bytes in [
        0,
        HEADER_BYTES - 1,
        MIN_READ_BYTES - 1,
        MIN_READ_BYTES + 1,
        OBSERVED_COPY_OUT_BYTES - 1,
        OBSERVED_COPY_OUT_BYTES + 1,
        DUAL_STATUS_BYTES - 1,
        DUAL_STATUS_BYTES + 1,
    ] {
        let bad = fixture(bytes);
        assert_eq!(
            P100VfStatus::parse(&bad, VfLayout::ObservedClass5).err(),
            Some(Refusal::ExtentUnproven),
            "length {bytes:#x}"
        );
    }

    // A count that needs more than a trimmed window still refuses the short
    // extent before reading past the buffer.
    let mut short = fixture(MIN_READ_BYTES);
    idx::put_u16(&mut short, HEADER_COUNT_OFFSET, MAX_SLOTS as u16);
    assert_eq!(
        P100VfStatus::parse(&short, VfLayout::ObservedClass5).err(),
        Some(Refusal::ExtentUnproven)
    );

    let full = fixture(OBSERVED_COPY_OUT_BYTES);
    assert_eq!(live_query(&full).err(), Some(Refusal::LayoutUnproven));
    let dual = fixture(DUAL_STATUS_BYTES);
    assert_eq!(live_query(&dual).err(), Some(Refusal::DualTableUnproven));
    let odd = fixture(MIN_READ_BYTES);
    assert_eq!(live_query(&odd).err(), Some(Refusal::ExtentUnproven));
}

#[test]
fn parse_refuses_dual_table_extent_before_header_validation() {
    let dual = fixture_count(MAX_SLOTS, DUAL_STATUS_BYTES);
    assert_eq!(
        P100VfStatus::parse(&dual, VfLayout::ObservedClass5).err(),
        Some(Refusal::DualTableUnproven)
    );
    let mut bad_header = dual;
    bad_header[0] = 0;
    assert_eq!(
        P100VfStatus::parse(&bad_header, VfLayout::ObservedClass5).err(),
        Some(Refusal::DualTableUnproven)
    );
    // The unproven layout token still takes precedence over the dual extent.
    assert_eq!(
        P100VfStatus::parse(&bad_header, VfLayout::Unproven).err(),
        Some(Refusal::LayoutUnproven)
    );
}

#[test]
fn parse_refuses_header_count_and_mask() {
    let base = fixture(MIN_READ_BYTES);
    for (offset, bad) in [(0, 4), (0, 6), (2, 4), (2, 6)] {
        let mut status = base.clone();
        status[offset] = bad;
        assert_eq!(
            P100VfStatus::parse(&status, VfLayout::ObservedClass5).err(),
            Some(Refusal::Header),
            "header byte {offset}"
        );
    }
    for count in [0u16, 1, 131, (MAX_SLOTS + 1) as u16] {
        let mut status = base.clone();
        idx::put_u16(&mut status, HEADER_COUNT_OFFSET, count);
        assert_eq!(
            P100VfStatus::parse(&status, VfLayout::ObservedClass5).err(),
            Some(Refusal::Header),
            "count {count}"
        );
    }
    for slot in [0usize, 7, 127, 131] {
        let mut status = base.clone();
        status[MASK_OFFSET + slot / 8] &= !(1 << (slot % 8));
        assert_eq!(
            P100VfStatus::parse(&status, VfLayout::ObservedClass5).err(),
            Some(Refusal::Mask),
            "cleared slot {slot}"
        );
    }
    let mut extra = base.clone();
    extra[MASK_OFFSET + 132 / 8] |= 1 << (132 % 8);
    assert_eq!(
        P100VfStatus::parse(&extra, VfLayout::ObservedClass5).err(),
        Some(Refusal::Mask)
    );
}

#[test]
fn parse_refuses_entry_type_zero_and_decreasing_points() {
    let base = fixture(MIN_READ_BYTES);
    for slot in [0usize, 127, 128, 131] {
        let mut status = base.clone();
        status[entry_start(slot)] ^= 1;
        assert_eq!(
            P100VfStatus::parse(&status, VfLayout::ObservedClass5).err(),
            Some(Refusal::Type),
            "type at slot {slot}"
        );
        for field in [FREQ_OFFSET, VOLT_OFFSET] {
            let mut status = base.clone();
            let at = entry_start(slot) + field;
            idx::put_u32(&mut status, at, 0);
            assert_eq!(
                P100VfStatus::parse(&status, VfLayout::ObservedClass5).err(),
                Some(Refusal::ZeroPoint),
                "slot {slot} field {field:#x}"
            );
        }
    }

    // A plateau (equal frequency and voltage) is a valid monotonic curve.
    let mut plateau = base.clone();
    let first = (
        idx::u32(&base, entry_start(0) + FREQ_OFFSET),
        idx::u32(&base, entry_start(0) + VOLT_OFFSET),
    );
    idx::put_u32(&mut plateau, entry_start(1) + FREQ_OFFSET, first.0);
    idx::put_u32(&mut plateau, entry_start(1) + VOLT_OFFSET, first.1);
    assert!(P100VfStatus::parse(&plateau, VfLayout::ObservedClass5).is_ok());

    for (field, bad) in [(FREQ_OFFSET, 404), (VOLT_OFFSET, 449_999)] {
        let mut status = base.clone();
        let at = entry_start(1) + field;
        idx::put_u32(&mut status, at, bad);
        assert_eq!(
            P100VfStatus::parse(&status, VfLayout::ObservedClass5).err(),
            Some(Refusal::NotMonotonic),
            "field {field:#x}"
        );
    }
}

#[test]
fn rail_map_is_explicit_and_refuses_invalid_or_unproven_mappings() {
    assert_eq!(VfRailMap::live(), Err(Refusal::RailLayoutUnproven));
    let program = ClockProgram {
        index: 0,
        kind: 0,
        source: 0,
        ovoc: false,
        max_mhz: 0,
        param0: 0,
        param1: 0,
        reserved: [0; 8],
        slaves: [super::super::gp100_clock_tables::SlaveEntry {
            domain: 0xff,
            param: 0,
        }; 4],
        vf: [super::super::gp100_clock_tables::VfEntry {
            vfe_equation: 2,
            gain_equation: 3,
        }; 2],
    };
    assert_eq!(
        VfRailMap::from_gpc_program(&program),
        Err(Refusal::RailLayoutUnproven)
    );

    let valid = RailSlice {
        first_slot: 0,
        slots: GPC_SLOTS,
        volt_offset: VOLT_OFFSET,
    };
    let other = RailSlice {
        first_slot: 0,
        slots: GPC_SLOTS,
        volt_offset: SECOND_VOLT_OFFSET,
    };
    let bad_slices = [
        RailSlice { slots: 0, ..valid },
        RailSlice {
            first_slot: MAX_SLOTS,
            slots: 1,
            ..valid
        },
        RailSlice {
            first_slot: usize::MAX,
            slots: 1,
            ..valid
        },
        RailSlice {
            volt_offset: 0,
            ..valid
        },
        RailSlice {
            volt_offset: 0x0e,
            ..valid
        },
        RailSlice {
            volt_offset: FREQ_OFFSET,
            ..valid
        },
        RailSlice {
            volt_offset: ENTRY_STRIDE - 2,
            ..valid
        },
    ];
    for bad in bad_slices {
        assert_eq!(
            VfRailMap::new(bad, other),
            Err(Refusal::RailLayoutUnproven),
            "bad slice {bad:?}"
        );
    }
    assert_eq!(
        VfRailMap::new(valid, valid),
        Err(Refusal::RailLayoutUnproven)
    );
    let overlap = RailSlice {
        first_slot: 1,
        slots: GPC_SLOTS,
        volt_offset: VOLT_OFFSET,
    };
    assert_eq!(
        VfRailMap::new(valid, overlap),
        Err(Refusal::RailLayoutUnproven)
    );

    let map = rail_map();
    assert_eq!(map.slice(RAIL_LOGIC), Ok(valid));
    assert_eq!(map.slice(RAIL_SRAM), Ok(other));
    assert_eq!(map.slice(2), Err(Refusal::Rail(2)));

    let status = fixture(MIN_READ_BYTES);
    let vf = P100VfStatus::parse(&status, VfLayout::ObservedClass5).unwrap();
    let too_wide = VfRailMap::new(
        RailSlice {
            first_slot: 120,
            slots: 20,
            volt_offset: VOLT_OFFSET,
        },
        other,
    )
    .unwrap();
    assert_eq!(
        vf.rail_volt_uv(&too_wide, RAIL_LOGIC, 405),
        Err(Refusal::RailLayoutUnproven)
    );
    assert_eq!(vf.rail_volt_uv(&map, 2, 405), Err(Refusal::Rail(2)));
}

#[test]
fn per_rail_lookup_uses_the_explicit_slice_and_field() {
    let status = fixture(MIN_READ_BYTES);
    let vf = P100VfStatus::parse(&status, VfLayout::ObservedClass5).unwrap();
    let map = rail_map();

    for (mhz, logic_uv, sram_uv) in [
        (0, 450_000, 450_000),
        (405, 450_000, 450_000),
        (406, 456_250, 456_250),
        (420, 456_250, 456_250),
        (405 + 15 * 127, 1_243_750, 1_243_750),
    ] {
        assert_eq!(vf.rail_volt_uv(&map, RAIL_LOGIC, mhz), Ok(logic_uv));
        assert_eq!(vf.rail_volt_uv(&map, RAIL_SRAM, mhz), Ok(sram_uv));
        assert_eq!(vf.gpc_min_voltage_uv(&map, RAIL_LOGIC, mhz), Ok(logic_uv));
        assert_eq!(vf.gpc_min_voltage_uv(&map, RAIL_SRAM, mhz), Ok(sram_uv));
    }
    assert_eq!(
        vf.rail_volt_uv(&map, RAIL_LOGIC, 405 + 15 * 127 + 1),
        Err(Refusal::NotFound)
    );
    assert_eq!(
        vf.gpc_min_voltage_uv(&map, RAIL_SRAM, 405 + 15 * 127 + 1),
        Err(Refusal::NotFound)
    );

    // The second field is validated by the query, not by parse's observed
    // field: a zero or decreasing SRAM voltage is refused there.
    for (slot, bad, expected) in [
        (0usize, 0u32, Refusal::ZeroPoint),
        (1, 449_999, Refusal::NotMonotonic),
    ] {
        let mut status = fixture(MIN_READ_BYTES);
        let at = entry_start(slot) + SECOND_VOLT_OFFSET;
        idx::put_u32(&mut status, at, bad);
        let vf = P100VfStatus::parse(&status, VfLayout::ObservedClass5).unwrap();
        assert_eq!(
            vf.rail_volt_uv(&map, RAIL_SRAM, 405),
            Err(expected),
            "slot {slot}"
        );
    }
}

#[test]
fn max_over_programmable_domains_refuses_ambiguous_domains() {
    let status = fixture(MIN_READ_BYTES);
    let vf = P100VfStatus::parse(&status, VfLayout::ObservedClass5).unwrap();
    let map = rail_map();
    let clocks = p100_clocks();
    let domains = p100_domains();

    assert_eq!(
        vf.max_over_programmable_domains(&map, RAIL_LOGIC, &domains, &clocks),
        Ok(981_250)
    );
    assert_eq!(
        vf.max_over_programmable_domains(&map, RAIL_SRAM, &domains, &clocks),
        Ok(981_250)
    );
    assert_eq!(
        vf.max_over_programmable_domains(&map, RAIL_LOGIC, &domains, &clocks),
        vf.rail_volt_uv(&map, RAIL_LOGIC, 1670)
    );

    for (bad_domains, label) in [
        (Vec::<DomainTarget>::new(), "empty"),
        (domains[..3].to_vec(), "missing domain"),
        (
            vec![
                DomainTarget {
                    domain: 0,
                    target_mhz: 810,
                },
                DomainTarget {
                    domain: 0,
                    target_mhz: 810,
                },
                DomainTarget {
                    domain: 2,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 4,
                    target_mhz: 1670,
                },
            ],
            "duplicate",
        ),
        (
            vec![
                DomainTarget {
                    domain: 0,
                    target_mhz: 810,
                },
                DomainTarget {
                    domain: 1,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 3,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 4,
                    target_mhz: 1670,
                },
            ],
            "fixed domain",
        ),
        (
            vec![
                DomainTarget {
                    domain: 0,
                    target_mhz: 810,
                },
                DomainTarget {
                    domain: 1,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 2,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 5,
                    target_mhz: 1670,
                },
            ],
            "programmable without FLL",
        ),
        (
            vec![
                DomainTarget {
                    domain: 0,
                    target_mhz: 810,
                },
                DomainTarget {
                    domain: 1,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 2,
                    target_mhz: 1544,
                },
                DomainTarget {
                    domain: 10,
                    target_mhz: 1670,
                },
            ],
            "out of range",
        ),
    ] {
        assert_eq!(
            vf.max_over_programmable_domains(&map, RAIL_LOGIC, &bad_domains, &clocks),
            Err(Refusal::UnsupportedDomain),
            "{label}"
        );
    }

    let mut no_fll = p100_clocks();
    no_fll.fll_domain_mask = 0;
    assert_eq!(
        vf.max_over_programmable_domains(&map, RAIL_LOGIC, &domains, &no_fll),
        Err(Refusal::UnsupportedDomain)
    );
    let mut fixed_only = p100_clocks();
    fixed_only.programmable_mask = 0;
    assert_eq!(
        vf.max_over_programmable_domains(&map, RAIL_LOGIC, &domains, &fixed_only),
        Err(Refusal::UnsupportedDomain)
    );
    // Masks must still agree on which domains are programmable and FLL.
    let mut extra_fll = p100_clocks();
    extra_fll.programmable_mask |= 1 << 8;
    extra_fll.fll_domain_mask |= 1 << 8;
    assert_eq!(
        vf.max_over_programmable_domains(&map, RAIL_LOGIC, &domains, &extra_fll),
        Err(Refusal::UnsupportedDomain)
    );
    assert_eq!(MASTER, 1);
    assert_eq!(SLAVE, 2);
    assert_eq!(FIXED, 0);
}

#[test]
fn validate_target_uses_explicit_inputs_and_checks_boot() {
    // Plateau both rail fields at the known valid HIGH_UV pair once the
    // frequency is high enough; parse's observed field stays monotonic.
    let mut status = fixture(MIN_READ_BYTES);
    for slot in 0..GPC_SLOTS {
        let start = entry_start(slot);
        let logic = (450_000 + 6250 * slot as u32).min(800_000);
        let sram = (450_000 + 6250 * slot as u32).min(806_250);
        idx::put_u32(&mut status, start + VOLT_OFFSET, logic);
        idx::put_u32(&mut status, start + SECOND_VOLT_OFFSET, sram);
    }
    let vf = P100VfStatus::parse(&status, VfLayout::ObservedClass5).unwrap();
    let map = rail_map();
    let clocks = p100_clocks();
    let domains = p100_domains();

    let image = fixture_image();
    with_tables(&image, |vfe, voltage| {
        let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
        let plan = p100_plan();
        let inputs = TargetValidation {
            plan: &plan,
            vfe,
            voltage,
            rails: &rails,
            temperature: Temperature::from_celsius(25).unwrap(),
            fuses: FusePolicy::Defaults,
        };
        let validated = vf
            .validate_target(&map, &clocks, &domains, 810_000, &inputs)
            .unwrap();
        assert_eq!(validated.point().rails_uv(), [800_000, 806_250]);

        // A floor above the reliability limit propagates the existing
        // validator's refusal.
        let mut high = status.clone();
        for slot in 0..GPC_SLOTS {
            let at = entry_start(slot) + VOLT_OFFSET;
            idx::put_u32(&mut high, at, 1_075_000);
        }
        let high_vf = P100VfStatus::parse(&high, VfLayout::ObservedClass5).unwrap();
        assert!(matches!(
            high_vf.validate_target(&map, &clocks, &domains, 810_000, &inputs),
            Err(Refusal::Target(_))
        ));
    });

    assert_eq!(
        vf.check_boot(
            &map,
            BootCheck {
                target_mhz: 810,
                rails_uv: [800_000, 806_250],
            }
        ),
        Ok(())
    );
    assert_eq!(
        vf.check_boot(
            &map,
            BootCheck {
                target_mhz: 810,
                rails_uv: [600_000, 806_250],
            }
        ),
        Err(Refusal::Boot {
            rail: RAIL_LOGIC,
            floor_uv: 618_750,
            boot_uv: 600_000,
        })
    );
    assert_eq!(
        vf.check_boot(
            &map,
            BootCheck {
                target_mhz: 405 + 15 * 127 + 1,
                rails_uv: [u32::MAX, u32::MAX],
            }
        ),
        Err(Refusal::NotFound)
    );
}

#[test]
fn optional_real_capture_diagnostic_skips_when_fixture_absent() {
    let Ok(path) = std::env::var("NV_RS_P100_VF_STATUS") else {
        println!("skipped: NV_RS_P100_VF_STATUS not set");
        return;
    };
    let status = std::fs::read(path).expect("read NV_RS_P100_VF_STATUS");
    let count = if status.len() >= HEADER_BYTES {
        usize::from(idx::u16(&status, HEADER_COUNT_OFFSET))
    } else {
        0
    };
    println!(
        "P100 VF status diagnostic: bytes {:#x}, header type {:#x}, class {:#x}, count {count}",
        status.len(),
        status.first().copied().unwrap_or(0),
        status.get(2).copied().unwrap_or(0),
    );
    match P100VfStatus::parse(&status, VfLayout::ObservedClass5) {
        Ok(vf) => println!("  observed-layout parse: {} slots", vf.len()),
        Err(refusal) => println!(
            "  observed-layout parse: refused ({refusal:?}: {})",
            refusal.reason()
        ),
    }
}
