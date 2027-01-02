extern crate std;

use super::super::gp100_pmu_tables::{self, Image, Vbios};
use super::super::gp100_pmu_volt_therm_clk::{
    self, group_request, REQUEST_BYTES, TRANSPORT_STATUS_PRESET, UNIT_CLK,
};
use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

const BIT: usize = 0x40;
const PERF: usize = 0x100;

fn not_ready(stock: u8) -> Refusal {
    Refusal::NotReady(NotReady::UploadStep(UploadStep::new(stock)))
}

fn assert_envelope(rpc: &[u8], unit: u8, function: u8, pokes: &[(usize, u8)]) {
    let mut expected = vec![0u8; rpc.len()];
    expected[1] = unit;
    expected[2] = function;
    for &(at, value) in pokes {
        expected[at] = value;
    }
    assert_eq!(rpc, expected.as_slice());
    assert_eq!(rpc[4], 0, "byte 4 stays zero for the transport");
}

fn expected_requirement(stock: u8) -> Requirement {
    if matches!(stock, 5..=13 | 15) {
        Requirement::Optional
    } else {
        Requirement::Required
    }
}

fn expected_envelope(stock: u8) -> ProvenState {
    if matches!(stock, 10..=13 | 15 | 16 | 20..=24 | 28 | 29) {
        ProvenState::Observed
    } else {
        ProvenState::Proven
    }
}

fn expected_payload(stock: u8) -> ProvenState {
    match stock {
        1..=9 | 16 | 35 | 36 | 38 | 41 => ProvenState::Proven,
        27 => ProvenState::MissingLayout,
        20..=23 | 28 | 29 | 39 | 42 => ProvenState::Observed,
        _ => ProvenState::Unproven,
    }
}

fn expected_kind(stock: u8) -> UploadKind {
    match stock {
        1..=10 | 17..=19 | 25..=27 | 30..=34 | 37 => UploadKind::BoardObjectSet,
        39 | 42 => UploadKind::BoardObjectCopyOut,
        11 | 24 | 40 => UploadKind::RpcBody,
        12 | 13 | 20..=23 | 28 | 29 | 35 | 36 | 38 => UploadKind::BuiltRpc,
        16 => UploadKind::GpioPins,
        15 => UploadKind::Perfmon,
        41 => UploadKind::Evaluate,
        _ => unreachable!(),
    }
}

/// A valid BIT 'P' v2 directory whose PERF slots are all null: every table
/// lookup refuses, without any synthetic table bytes.
fn malformed_vbios_image() -> Vec<u8> {
    let mut rom = vec![0u8; 0x200];
    rom[BIT..BIT + 12].copy_from_slice(&[0xff, 0xb8, b'B', b'I', b'T', 0, 0, 1, 12, 6, 2, 0]);
    rom[BIT + 12..BIT + 18].copy_from_slice(&[
        b'P',
        2,
        0x9c,
        0,
        (PERF & 0xff) as u8,
        (PERF >> 8) as u8,
    ]);
    let sum = rom[BIT..BIT + 11]
        .iter()
        .fold(0u8, |sum, &byte| sum.wrapping_add(byte));
    rom[BIT + 11] = 0u8.wrapping_sub(sum);
    rom
}

/// A valid BIT 'P' v2 directory whose P-state table writes header and row
/// fields and then refuses at its final initial-level check. The raw table
/// encoder therefore leaves a partly written region on this image.
fn partial_malformed_vbios_image() -> Vec<u8> {
    let mut rom = malformed_vbios_image();
    rom.resize(0x1100, 0);
    rom[PERF..PERF + 4].copy_from_slice(&0x1000u32.to_le_bytes());
    let t = 0x1000;
    // P-state 5.x: version 5.0, header 10, base 3, count 1, sub-stride 6,
    // 10 domains, reserved, initial level 0.
    rom[t..t + 8].copy_from_slice(&[0x50, 10, 3, 1, 6, 10, 0, 0]);
    // Row 0 is present (level 1) but not the initial level 0, so `pstate`
    // returns None after writing the header and row.
    rom[t + 10] = 1;
    rom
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
fn plan_matches_recorded_stock_order_and_metadata() {
    assert_eq!(P100_UPLOAD_PLAN.len(), 41);
    let stocks: Vec<u8> = P100_UPLOAD_PLAN.iter().map(|spec| spec.stock).collect();
    let expected_stocks: Vec<u8> = (1..=STOCK_REQUEST_COUNT)
        .filter(|&stock| stock != ABSENT_STOCK)
        .collect();
    assert_eq!(stocks, expected_stocks);

    #[rustfmt::skip]
    let expected: [(u8, u8, u8, Option<u8>, u16, u16, Option<(u32, u32)>, Option<(u32, u32)>); 41] = [
        (1, 0x13, 0, Some(0x1c), 0x14, 0x420, Some((0x1d_1130, 0x8410)), None),
        (2, 0x13, 0, Some(0x1b), 0x14, 0x110, Some((0x1c_0200, 0x1_0f30)), None),
        (3, 0x13, 0, Some(0x19), 0x14, 0x1e0, Some((0x1a_23b0, 0x1_de50)), None),
        (4, 0x13, 0, Some(0x1a), 0x14, 0x110, Some((0x15_a2a0, 0x4_8110)), None),
        (5, 0x18, 0, Some(0x2a), 0x14, 0x10, Some((0x01_b6e0, 0x210)), None),
        (6, 0x18, 0, Some(0x26), 0x14, 0x30, Some((0x01_b0d0, 0x610)), None),
        (7, 0x18, 0, Some(0x27), 0x14, 0x3f0, Some((0x01_32b0, 0x7e20)), None),
        (8, 0x18, 0, Some(0x28), 0x14, 0x150, Some((0x02_03b0, 0x3240)), None),
        (9, 0x18, 0, Some(0x29), 0x14, 0x1e0, Some((0x01_bcf0, 0x46c0)), None),
        (10, 0x0c, 0, Some(0x00), 0x14, 0x20, Some((0x4_3a60, 0x410)), None),
        (11, 0x0c, 1, None, 0x1c, 0, None, None),
        (12, 0x06, 1, None, 0x38, 0, None, None),
        (13, 0x06, 0x20, None, 0x1c, 0, None, None),
        (15, 0x11, 0, None, 0xc0, 0, None, None),
        (16, 0x18, 4, None, 0xd4, 0, None, None),
        (17, 0x0e, 0, Some(0x13), 0x14, 0x40, Some((0x1e_4b50, 0x810)), None),
        (18, 0x0e, 0, Some(0x12), 0x14, 0x50, Some((0x1e_5770, 0xa20)), None),
        (19, 0x0e, 0, Some(0x14), 0x14, 0x20, Some((0x1e_5360, 0x410)), None),
        (20, 0x0e, 3, None, 0x10, 0, None, None),
        (21, 0x0e, 4, None, 0x18, 0, None, None),
        (22, 0x0e, 4, None, 0x18, 0, None, None),
        (23, 0x14, 6, None, 0x1c, 0, None, None),
        (24, 0x14, 3, None, 0x14, 0, None, None),
        (25, 0x14, 0, Some(0x22), 0x14, 0x20, Some((0x3_c4b0, 0x410)), None),
        (26, 0x14, 0, Some(0x23), 0x14, 0x30, Some((0x3_94b0, 0x3000)), None),
        (27, 0x14, 0, Some(0x24), 0x14, 0x90, Some((0x3_cae0, 0x1250)), None),
        (28, 0x14, 0x0a, None, 0x14, 0, None, None),
        (29, 0x14, 4, None, 0x14, 0, None, None),
        (30, 0x0d, 0, Some(0x01), 0x14, 0x190, Some((0x7_9d30, 0x3270)), None),
        (31, 0x0d, 0, Some(0x02), 0x14, 0xb0, Some((0x7_f3f0, 0xaf80)), None),
        (32, 0x0d, 0, Some(0x03), 0x14, 0x40, Some((0x7_9500, 0x830)), None),
        (33, 0x0d, 0, Some(0x04), 0x14, 0x40, Some((0x7_ebc0, 0x830)), None),
        (34, 0x0d, 0, Some(0x05), 0x14, 0x110, Some((0x8_a370, 0x1_0110)), None),
        (35, 0x0d, 0x0a, None, 0x20, 0, None, None),
        (36, 0x0d, 0x0a, None, 0x20, 0, None, None),
        (37, 0x0d, 0, Some(0x06), 0x14, 0xe0, Some((0x7_cfa0, 0x1c20)), None),
        (38, 0x13, 2, None, 0x14, 0, None, None),
        (39, 0x13, 0, Some(0x19), 0x14, 0x30, None, Some((0x1d_9540, 0x3000))),
        (40, 0x13, 0x0d, None, 0x214, 0, None, None),
        (41, 0x13, 0x0e, None, 0x54, 0, None, None),
        (42, 0x0d, 0, Some(0x05), 0x14, 0x110, None, Some((0xb_8c50, 0x5_0110))),
    ];
    assert_eq!(expected.len(), P100_UPLOAD_PLAN.len());
    for (spec, &(stock, unit, function, class, bytes, scratch, set, copy_out)) in
        P100_UPLOAD_PLAN.iter().zip(expected.iter())
    {
        assert_eq!(spec.stock, stock);
        assert_eq!(spec.unit, unit, "stock #{stock}");
        assert_eq!(spec.function, function, "stock #{stock}");
        assert_eq!(spec.class, class, "stock #{stock}");
        assert_eq!(spec.bytes, bytes, "stock #{stock}");
        assert_eq!(spec.scratch, scratch, "stock #{stock}");
        assert_eq!(spec.set_surface.zip(spec.set_region), set, "stock #{stock}");
        assert_eq!(
            spec.copy_out_surface.zip(spec.copy_out_region),
            copy_out,
            "stock #{stock}"
        );
        assert_eq!(spec.kind, expected_kind(stock), "stock #{stock}");
        assert_eq!(
            spec.requirement,
            expected_requirement(stock),
            "stock #{stock}"
        );
        assert_eq!(spec.envelope, expected_envelope(stock), "stock #{stock}");
        assert_eq!(spec.payload, expected_payload(stock), "stock #{stock}");
    }

    // #1..#9 metadata cross-checks the existing PERF/PMGR table encoder.
    for (index, group) in gp100_pmu_tables::GROUPS.iter().enumerate() {
        let stock = index as u8 + 1;
        let spec = plan_for(stock).unwrap();
        assert_eq!(spec.class, Some(group.class));
        assert_eq!(spec.set_surface, Some(group.surface));
        assert_eq!(spec.set_region, Some(group.region));
        assert_eq!(
            gp100_pmu_tables::request_len(index),
            Some(usize::from(spec.scratch) + REQUEST_BYTES)
        );
    }

    // VOLT/THERM/CLK group descriptors and the class-5 SET/STATUS constants.
    for (stock, desc) in [
        (17u8, &gp100_pmu_volt_therm_clk::VOLT_GROUPS[0]),
        (18, &gp100_pmu_volt_therm_clk::VOLT_GROUPS[1]),
        (19, &gp100_pmu_volt_therm_clk::VOLT_GROUPS[2]),
        (25, &gp100_pmu_volt_therm_clk::THERM_GROUPS[0]),
        (26, &gp100_pmu_volt_therm_clk::THERM_GROUPS[1]),
        (27, &gp100_pmu_volt_therm_clk::THERM_GROUPS[2]),
        (30, &gp100_pmu_volt_therm_clk::CLK_GROUPS[0]),
        (31, &gp100_pmu_volt_therm_clk::CLK_GROUPS[1]),
        (32, &gp100_pmu_volt_therm_clk::CLK_GROUPS[2]),
        (33, &gp100_pmu_volt_therm_clk::CLK_GROUPS[3]),
        (34, &gp100_pmu_volt_therm_clk::CLK_GROUPS[4]),
        (37, &gp100_pmu_volt_therm_clk::CLK_GROUPS[5]),
    ] {
        let spec = plan_for(stock).unwrap();
        assert_eq!(spec.unit, desc.unit, "stock #{stock}");
        assert_eq!(spec.class, Some(desc.class), "stock #{stock}");
        assert_eq!(spec.set_surface, Some(desc.set.surface), "stock #{stock}");
        assert_eq!(spec.set_region, Some(desc.set.region), "stock #{stock}");
        assert_eq!(
            Some(u32::from(spec.scratch)),
            desc.scratch,
            "stock #{stock}"
        );
    }
    let vf_set = plan_for(34).unwrap();
    assert_eq!(
        vf_set.set_surface,
        Some(super::super::gp100_pmu_vf_set::SET_OFFSET as u32)
    );
    assert_eq!(
        vf_set.set_region,
        Some(super::super::gp100_pmu_vf_set::SET_BYTES as u32)
    );
    assert_eq!(
        u32::from(vf_set.scratch),
        super::super::gp100_pmu_vf_set::SCRATCH_BYTES as u32
    );
    let vf_status = plan_for(42).unwrap();
    assert_eq!(
        vf_status.copy_out_surface,
        Some(super::super::gp100_pmu_vf_status::STATUS_OFFSET as u32)
    );
    assert_eq!(
        vf_status.copy_out_region,
        Some(super::super::gp100_pmu_vf_status::OBSERVED_COPY_OUT_BYTES as u32)
    );
    assert_eq!(
        u32::from(vf_status.scratch),
        super::super::gp100_pmu_vf_status::SCRATCH_BYTES as u32
    );
    let extra_set = plan_for(10).unwrap();
    assert_eq!(extra_set.set_surface, Some(0x4_3a60));
    assert_eq!(extra_set.set_region, Some(0x410));
    let vfe_copy_out = plan_for(39).unwrap();
    assert_eq!(vfe_copy_out.copy_out_surface, Some(0x1d_9540));
    assert_eq!(vfe_copy_out.copy_out_region, Some(0x3000));
    assert_eq!(vfe_copy_out.scratch, 48);

    // #14 is absent from the plan and explicitly refused.
    assert!(is_absent(ABSENT_STOCK));
    assert_eq!(ABSENT_STOCK, 14);
    assert_eq!(
        plan_for(ABSENT_STOCK),
        Err(Refusal::AbsentRequest { stock: 14 })
    );
    assert_eq!(plan_for(0), Err(Refusal::UnknownRequest { stock: 0 }));
    assert_eq!(plan_for(43), Err(Refusal::UnknownRequest { stock: 43 }));
    assert!(!is_absent(13));
}

#[test]
fn proven_envelope_builders_match_stock_bytes() {
    let vin = build_clk_load_vin_rpc();
    assert_eq!(vin.len(), 0x20);
    assert_envelope(&vin, 0x0d, 0x0a, &[(0x10, 2), (0x14, 0x18)]);

    let average = build_clk_load_average_rpc();
    assert_eq!(average.len(), 0x20);
    assert_envelope(&average, 0x0d, 0x0a, &[(0x10, 4), (0x14, 4)]);
    assert_eq!(
        average,
        super::super::gp10x_boost3_governor::build_clk_load_fll_rpc()
    );

    let class6 = build_class6_set_rpc();
    assert_eq!(class6, group_request(UNIT_CLK, 0x06, false));
    assert_envelope(&class6, 0x0d, 0, &[(0x10, 0x06), (0x11, 0)]);

    let therm_06 = build_therm_0x06_rpc();
    assert_eq!(therm_06.len(), THERM_0X06_BYTES);
    assert_eq!(THERM_0X06_BYTES, 0x1c);
    assert_envelope(&therm_06, 0x14, 0x06, &[]);

    let therm_0a = build_therm_0x0a_rpc();
    assert_eq!(therm_0a.len(), REQUEST_BYTES);
    assert_envelope(&therm_0a, 0x14, 0x0a, &[(0x10, 1)]);

    let therm_04 = build_therm_0x04_rpc();
    assert_eq!(therm_04.len(), REQUEST_BYTES);
    assert_envelope(&therm_04, 0x14, 0x04, &[(0x10, 1)]);

    let vfe_active = build_perf_load_vfe_active_rpc();
    assert_envelope(&vfe_active, 0x13, 0x02, &[(0x10, 1)]);
    assert_eq!(
        vfe_active,
        super::super::pmu_vfe::build_gv100_vfe_load_rpc(true)
    );

    let copy_out = build_vfe_variable_copy_out_rpc();
    assert_eq!(copy_out, group_request(0x13, 0x19, true));
    assert_envelope(&copy_out, 0x13, 0, &[(0x10, 0x19), (0x11, 1)]);

    let evaluate_set = build_vfe_evaluate_set_envelope();
    assert_envelope(&evaluate_set, 0x13, 0x0d, &[]);
    assert_eq!(VFE_EVALUATE_SET_BYTES, 0x214);
    assert_eq!(plan_for(40).unwrap().bytes, VFE_EVALUATE_SET_BYTES);

    for mask in [0u32, 0x3f, 0xa5a5_5a5a, u32::MAX] {
        let evaluate_get = build_vfe_evaluate_get_rpc(mask);
        assert_eq!(evaluate_get.len(), VFE_EVALUATE_GET_BYTES);
        assert_eq!(evaluate_get[0], 0);
        assert_eq!(evaluate_get[1], 0x13);
        assert_eq!(evaluate_get[2], 0x0e);
        assert_eq!(evaluate_get[4], 0);
        let mut expected = vec![0u8; VFE_EVALUATE_GET_BYTES];
        expected[1] = 0x13;
        expected[2] = 0x0e;
        expected[VFE_EVALUATE_MASK_OFFSET..VFE_EVALUATE_MASK_OFFSET + 4]
            .copy_from_slice(&mask.to_le_bytes());
        assert_eq!(evaluate_get, expected.as_slice(), "mask {mask:#x}");
    }
    assert_eq!(VFE_EVALUATE_GET_BYTES, 0x54);
    assert_eq!(VFE_EVALUATE_MASK_OFFSET, 0x50);

    // Every built envelope leaves byte 4 zero for the transport.
    for request in [
        vin.as_slice(),
        average.as_slice(),
        class6.as_slice(),
        therm_06.as_slice(),
        therm_0a.as_slice(),
        therm_04.as_slice(),
        vfe_active.as_slice(),
        copy_out.as_slice(),
        evaluate_set.as_slice(),
        build_vfe_evaluate_get_rpc(0x3f).as_slice(),
    ] {
        assert_eq!(request[4], 0);
    }
}

#[test]
fn transport_status_preset_is_canonical_between_tables_and_envelopes() {
    assert_eq!(TRANSPORT_STATUS_PRESET, 0x1b);
    assert_eq!(REQUEST_BYTES, 0x14);
    for (index, group) in gp100_pmu_tables::GROUPS.iter().enumerate() {
        let stock = index as u8 + 1;
        let spec = plan_for(stock).unwrap();
        assert_eq!(spec.class, Some(group.class));
        let envelope = group_request(spec.unit, group.class, false);
        assert_eq!(envelope[4], 0, "group_request leaves byte 4 zero");
        for (i, &byte) in envelope.iter().enumerate() {
            let expected = if i == 4 {
                TRANSPORT_STATUS_PRESET
            } else {
                byte
            };
            assert_eq!(
                gp100_pmu_tables::request_byte(index, i),
                expected,
                "stock #{stock} byte {i:#x}"
            );
        }
        assert_eq!(gp100_pmu_tables::request_byte(index, 4), 0x1b);
        assert_eq!(envelope[1], spec.unit);
        assert_eq!(envelope[2], spec.function);
    }
}

#[test]
fn payload_dispatch_refuses_unproven_groups_without_writing() {
    let image = Image::new();
    let vb = image.vbios();

    // #1..#9 forward byte-for-byte to the existing PERF/PMGR encoder.
    for stock in 1..=9u8 {
        let index = usize::from(stock - 1);
        let mut ours = Vec::new();
        let mut writes = 0u32;
        assert_eq!(
            emit_set_payload(&vb, stock, &mut |at, byte| {
                ours.push((at, byte));
                writes += 1;
            }),
            Ok(()),
            "stock #{stock}"
        );
        let mut theirs = Vec::new();
        assert!(
            gp100_pmu_tables::emit(&vb, index, &mut |at, byte| theirs.push((at, byte))).is_some(),
            "table encoder refused stock #{stock}"
        );
        assert_eq!(ours, theirs, "stock #{stock}");
        assert!(writes > 0, "stock #{stock} wrote nothing");
    }

    // Every other SET surface refuses without writing; THERM 0x24 has no layout.
    for stock in [10u8, 17, 18, 19, 25, 26, 27, 30, 31, 32, 33, 34, 37] {
        let mut writes = 0u32;
        let expected = if stock == 27 {
            Refusal::MissingLayout { stock: 27 }
        } else {
            Refusal::UnprovenPayload { stock }
        };
        assert_eq!(
            emit_set_payload(&vb, stock, &mut |_, _| writes += 1),
            Err(expected),
            "stock #{stock}"
        );
        assert_eq!(writes, 0, "stock #{stock} wrote to the sink");
    }

    // Non-SET requests, including the #40 0x214-byte SET body, refuse as bodies.
    for stock in [
        11u8, 12, 13, 15, 16, 20, 21, 22, 23, 24, 28, 29, 35, 36, 38, 39, 40, 41, 42,
    ] {
        let mut writes = 0u32;
        assert_eq!(
            emit_set_payload(&vb, stock, &mut |_, _| writes += 1),
            Err(Refusal::UnprovenBody { stock }),
            "stock #{stock}"
        );
        assert_eq!(writes, 0, "stock #{stock} wrote to the sink");
    }

    let mut writes = 0u32;
    assert_eq!(
        emit_set_payload(&vb, ABSENT_STOCK, &mut |_, _| writes += 1),
        Err(Refusal::AbsentRequest { stock: 14 })
    );
    assert_eq!(
        emit_set_payload(&vb, 43, &mut |_, _| writes += 1),
        Err(Refusal::UnknownRequest { stock: 43 })
    );
    assert_eq!(writes, 0);

    // A valid BIT directory with malformed/null tables refuses #1..#9.
    let malformed = malformed_vbios_image();
    let malformed_vb = Vbios::new(&malformed, BIT as u32, malformed.len() as u32, 0)
        .expect("validated BIT 'P' v2 with null table slots");
    for stock in 1..=9u8 {
        let mut writes = 0u32;
        assert_eq!(
            emit_set_payload(&malformed_vb, stock, &mut |_, _| writes += 1),
            Err(Refusal::MalformedTables { stock }),
            "malformed stock #{stock}"
        );
        assert_eq!(writes, 0, "malformed stock #{stock} wrote to the sink");
    }

    // A table that fails after writing proves the validation pass: the raw
    // encoder writes before returning None, while emit_set_payload forwards
    // nothing to its sink on the same image.
    let partial = partial_malformed_vbios_image();
    let partial_vb = Vbios::new(&partial, BIT as u32, partial.len() as u32, 0)
        .expect("validated BIT 'P' v2 with partial P-state table");
    let mut raw_writes = 0u32;
    assert_eq!(
        gp100_pmu_tables::emit(&partial_vb, 0, &mut |_, _| raw_writes += 1),
        None
    );
    assert!(raw_writes > 0, "raw table encoder wrote nothing");
    let mut writes = 0u32;
    assert_eq!(
        emit_set_payload(&partial_vb, 1, &mut |_, _| writes += 1),
        Err(Refusal::MalformedTables { stock: 1 })
    );
    assert_eq!(writes, 0, "partial malformed table reached the sink");
}

#[test]
fn live_emit_always_refuses_without_writing() {
    for spec in &P100_UPLOAD_PLAN {
        let mut writes = 0u32;
        let expected = if spec.payload == ProvenState::Proven {
            Refusal::NotWired
        } else {
            Refusal::UnprovenEncoder
        };
        assert_eq!(
            live_emit(spec.stock, &mut |_, _| writes += 1),
            Err(expected),
            "stock #{}",
            spec.stock
        );
        assert_eq!(writes, 0, "stock #{} wrote to the sink", spec.stock);
    }
    let mut writes = 0u32;
    assert_eq!(
        live_emit(ABSENT_STOCK, &mut |_, _| writes += 1),
        Err(Refusal::AbsentRequest { stock: 14 })
    );
    assert_eq!(
        live_emit(0, &mut |_, _| writes += 1),
        Err(Refusal::UnknownRequest { stock: 0 })
    );
    assert_eq!(writes, 0);

    // Proven #1..#9 and #16 payloads are NotWired; unproven bodies
    // (#11/#24/#40) refuse UnprovenEncoder instead of claiming no caller only.
    for stock in (1..=9u8).chain([16]) {
        assert_eq!(
            live_emit(stock, &mut |_, _| unreachable!()),
            Err(Refusal::NotWired),
            "proven stock #{stock}"
        );
    }
    for stock in [11u8, 24, 40] {
        assert_eq!(
            live_emit(stock, &mut |_, _| unreachable!()),
            Err(Refusal::UnprovenEncoder),
            "unproven body stock #{stock}"
        );
    }
}

#[test]
fn readiness_requires_stock_prerequisites() {
    let mut state = P100UploadReadiness::new();
    assert_eq!(state.ready_for(1), Ok(()));
    assert_eq!(state.ready_for(38), Err(not_ready(1)));
    assert_eq!(state.ready_for(42), Err(not_ready(1)));
    assert_eq!(
        state.ready_for(ABSENT_STOCK),
        Err(Refusal::AbsentRequest { stock: 14 })
    );
    assert_eq!(
        state.ready_for(43),
        Err(Refusal::UnknownRequest { stock: 43 })
    );
    assert_eq!(
        state.mark(ABSENT_STOCK),
        Err(Refusal::AbsentRequest { stock: 14 })
    );
    assert_eq!(state.mark(38), Err(not_ready(1)));
    assert!(!state.is_done(38));

    // Out-of-order marks record nothing and name the first missing mandatory step.
    let mut fresh = P100UploadReadiness::new();
    assert_eq!(fresh.mark(38), Err(not_ready(1)));
    assert_eq!(fresh.mark(5), Err(not_ready(1)));
    assert!(!fresh.is_done(1));
    assert!(!fresh.is_done(5));
    assert!(!fresh.is_done(38));
    assert_eq!(fresh.mark(1), Ok(()));
    assert_eq!(fresh.mark(1), Ok(()));
    assert_eq!(fresh.mark(3), Err(not_ready(2)));
    assert!(!fresh.is_done(3));
    assert_eq!(fresh.ready_for(3), Err(not_ready(2)));

    // Optional PMGR #5..#9 and extras #10..#13/#15 can be skipped; #16 is required.
    let mut state = P100UploadReadiness::new();
    for stock in 1..=4u8 {
        assert_eq!(state.mark(stock), Ok(()));
    }
    assert_eq!(state.ready_for(38), Err(not_ready(16)));
    assert_eq!(state.mark(16), Ok(()));
    // Optional #5..#9 cannot be marked after a later request completed.
    assert_eq!(state.mark(5), Err(Refusal::OutOfOrder { stock: 5 }));
    assert!(!state.is_done(5));
    assert_eq!(state.ready_for(5), Err(Refusal::OutOfOrder { stock: 5 }));
    for stock in 17..=37u8 {
        assert_eq!(
            state.ready_for(38),
            Err(not_ready(stock)),
            "before #{stock}"
        );
        assert_eq!(state.mark(stock), Ok(()), "mark #{stock}");
    }
    assert_eq!(state.ready_for(38), Ok(()));
    assert_eq!(state.mark(38), Ok(()));
    assert_eq!(state.ready_for(38), Ok(()));

    // #42 requires #34..#41 (and all mandatory steps before #34).
    let mut state = P100UploadReadiness::new();
    for stock in 1..=4u8 {
        assert_eq!(state.mark(stock), Ok(()));
    }
    assert_eq!(state.mark(16), Ok(()));
    for stock in 17..=33u8 {
        assert_eq!(state.mark(stock), Ok(()), "mark #{stock}");
    }
    assert_eq!(state.ready_for(42), Err(not_ready(34)));
    for stock in 34..=41u8 {
        assert_eq!(
            state.ready_for(42),
            Err(not_ready(stock)),
            "before #{stock}"
        );
        assert_eq!(state.mark(stock), Ok(()), "mark #{stock}");
    }
    assert_eq!(state.ready_for(42), Ok(()));
    assert_eq!(state.mark(42), Ok(()));
    assert_eq!(state.ready_for(42), Ok(()));

    // Optional requests are accepted in stock order when marked.
    let mut with_optional = P100UploadReadiness::new();
    for stock in 1..=16u8 {
        if stock != ABSENT_STOCK {
            assert_eq!(with_optional.mark(stock), Ok(()), "mark #{stock}");
        }
    }
    assert_eq!(with_optional.ready_for(17), Ok(()));

    // A missing #20 (or any mandatory #20..#22/#23..#29) still blocks #38.
    let mut missing_volt_load = P100UploadReadiness::new();
    for stock in 1..=4u8 {
        assert_eq!(missing_volt_load.mark(stock), Ok(()));
    }
    assert_eq!(missing_volt_load.mark(16), Ok(()));
    for stock in 17..=19u8 {
        assert_eq!(missing_volt_load.mark(stock), Ok(()), "mark #{stock}");
    }
    assert_eq!(missing_volt_load.ready_for(38), Err(not_ready(20)));
    assert_eq!(missing_volt_load.mark(21), Err(not_ready(20)));
    assert!(!missing_volt_load.is_done(21));
    for stock in 20..=37u8 {
        assert_eq!(missing_volt_load.mark(stock), Ok(()), "mark #{stock}");
    }
    assert_eq!(missing_volt_load.ready_for(38), Ok(()));

    // Every NotReady round-trips its stock step.
    assert_eq!(NotReady::UploadStep(UploadStep::new(16)).step().stock(), 16);
    assert_eq!(
        Refusal::from(NotReady::UploadStep(UploadStep::new(16))),
        not_ready(16)
    );
}

#[test]
fn readiness_aligns_with_existing_class5_prerequisites() {
    use super::super::gp100_pmu_vf_set::{Class5Step, P100Class5Prerequisites};

    let mut upload = P100UploadReadiness::new();
    let mut class5 = P100Class5Prerequisites::new();
    for spec in &P100_UPLOAD_PLAN {
        assert_eq!(upload.mark(spec.stock), Ok(()), "mark #{}", spec.stock);
        let step = match spec.stock {
            4 => Some(Class5Step::PerfTables),
            9 => Some(Class5Step::PmgrTables),
            19 => Some(Class5Step::VoltTables),
            29 => Some(Class5Step::ThermTables),
            33 => Some(Class5Step::ClkTables),
            34 => Some(Class5Step::VfSet),
            36 => Some(Class5Step::ClkLoad),
            37 => Some(Class5Step::Class6),
            38 => Some(Class5Step::PerfLoad),
            39 => Some(Class5Step::VfeCopyOut),
            41 => Some(Class5Step::RailLimits),
            42 => Some(Class5Step::VfStatus),
            _ => None,
        };
        if let Some(step) = step {
            if step == Class5Step::VfSet {
                assert_eq!(class5.ready_for_set(), Ok(()));
            }
            if step == Class5Step::VfStatus {
                assert_eq!(class5.ready_for_status(), Ok(()));
            }
            assert_eq!(class5.mark(step), Ok(()), "class-5 {step:?}");
        }
    }
    assert_eq!(class5.status_completed(), Ok(()));
    assert_eq!(upload.ready_for(42), Ok(()));
}

#[test]
fn readiness_aligns_with_class5_when_optional_pmgr_is_skipped() {
    use super::super::gp100_pmu_vf_set::{Class5Step, P100Class5Prerequisites};

    let mut upload = P100UploadReadiness::new();
    let mut class5 = P100Class5Prerequisites::new();
    for spec in &P100_UPLOAD_PLAN {
        if spec.requirement == Requirement::Optional {
            continue;
        }
        assert_eq!(upload.mark(spec.stock), Ok(()), "mark #{}", spec.stock);
        let step = match spec.stock {
            4 => Some(Class5Step::PerfTables),
            9 => Some(Class5Step::PmgrTables),
            19 => Some(Class5Step::VoltTables),
            29 => Some(Class5Step::ThermTables),
            33 => Some(Class5Step::ClkTables),
            34 => Some(Class5Step::VfSet),
            36 => Some(Class5Step::ClkLoad),
            37 => Some(Class5Step::Class6),
            38 => Some(Class5Step::PerfLoad),
            39 => Some(Class5Step::VfeCopyOut),
            41 => Some(Class5Step::RailLimits),
            42 => Some(Class5Step::VfStatus),
            _ => None,
        };
        if let Some(step) = step {
            if step == Class5Step::VfSet {
                assert_eq!(class5.ready_for_set(), Ok(()));
                assert_eq!(upload.ready_for(34), Ok(()));
            }
            if step == Class5Step::VfStatus {
                assert_eq!(class5.ready_for_status(), Ok(()));
                assert_eq!(upload.ready_for(42), Ok(()));
            }
            assert_eq!(class5.mark(step), Ok(()), "class-5 {step:?}");
        }
    }
    assert!(!upload.is_done(9));
    assert!(!class5.is_done(Class5Step::PmgrTables));
    assert_eq!(class5.status_completed(), Ok(()));
    assert_eq!(upload.ready_for(42), Ok(()));
}

#[test]
fn table_setup_required_still_refuses_table_encoders() {
    use super::super::gp100_clock_move::{readiness_parts, NotReady as MoveNotReady, TableSetup};
    use super::super::gp100_secure_boot::card::{with_start_keeping, Card};

    let mut card = Card::new();
    with_start_keeping(&mut card, |_card, session, _unload, transport, result| {
        assert!(result.is_ok());
        assert_eq!(
            readiness_parts(session, transport, TableSetup::Required),
            Err(MoveNotReady::TableEncoders)
        );
        assert_eq!(
            readiness_parts(session, transport, TableSetup::None),
            Ok(())
        );
    });
}

#[test]
fn optional_real_capture_diagnostic_skips_when_fixture_absent() {
    let (Ok(rom_path), Ok(surf_path)) = (
        std::env::var("NV_RS_P100_VBIOS"),
        std::env::var("NV_RS_P100_SURF"),
    ) else {
        println!("skipped: NV_RS_P100_VBIOS / NV_RS_P100_SURF not set");
        return;
    };
    let rom = std::fs::read(rom_path).expect("read NV_RS_P100_VBIOS");
    let surf = std::fs::read(surf_path).expect("read NV_RS_P100_SURF");
    println!(
        "P100 upload diagnostic: rom {:#x} bytes hash {:#018x}, surface {:#x} bytes hash {:#018x}",
        rom.len(),
        fixture_hash(&rom),
        surf.len(),
        fixture_hash(&surf)
    );
    let Some(bit) = super::super::rom_bit::locate_validated(&rom) else {
        println!("  BIT directory: refused");
        return;
    };
    let Some(vb) = Vbios::new(&rom, bit as u32, 0xf400, 0x2d500 - 0xf400) else {
        println!("  BIT 'P' v2 view: refused");
        return;
    };
    for spec in &P100_UPLOAD_PLAN {
        let (Some(surface), Some(region)) = (spec.set_surface, spec.set_region) else {
            continue;
        };
        let start = surface as usize;
        let end = start.saturating_add(region as usize);
        if end > surf.len() {
            println!(
                "  stock #{} class {:02x}: surface outside capture",
                spec.stock,
                spec.class.unwrap_or(0)
            );
            continue;
        }
        let mut buf = vec![0u8; region as usize];
        let mut writes = 0u32;
        let result = emit_set_payload(&vb, spec.stock, &mut |at, byte| {
            if let Some(slot) = buf.get_mut(at as usize) {
                *slot = byte;
                writes += 1;
            }
        });
        let stock = &surf[start..end];
        let diff = buf
            .iter()
            .zip(stock)
            .filter(|(ours, stock)| ours != stock)
            .count();
        let nonzero = stock.iter().filter(|&&byte| byte != 0).count();
        match result {
            Ok(()) => println!(
                "  stock #{} class {:02x}: emitted, writes {writes}, differ {diff}, stock nz {nonzero}",
                spec.stock,
                spec.class.unwrap_or(0)
            ),
            Err(refusal) => println!(
                "  stock #{} class {:02x}: refused ({refusal:?}), writes {writes}, differ {diff}, stock nz {nonzero}",
                spec.stock,
                spec.class.unwrap_or(0)
            ),
        }
    }
}
