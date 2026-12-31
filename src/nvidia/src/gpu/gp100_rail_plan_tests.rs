extern crate std;

use super::super::gp100_clock_curve::RAIL_LOGIC;
use super::super::gp100_clock_plan::tests::p100_plan;
use super::super::gp100_clock_tables::{
    ClockProgram, ClockTables, SlaveEntry, VfEntry, MASTER_RATIO,
};
use super::super::gp100_perf_tables::{Pstates, MAX_VARIABLES, VAR_SENSED_FUSE};
use super::super::gp100_rail_target::{Limit as TargetLimit, Refusal as TargetRefusal};
use super::super::gp100_vbios_tables::fixture::{table, Image};
use super::super::gp100_vbios_tables::{Gp100Rom, Gp100Tables};
use super::super::gp100_vfe::tests::{equation_at, fixture_image, quadratic, with_tables};
use super::*;
use std::vec::Vec;

const LOGIC_ROOT: u8 = 8;
const SRAM_ROOT: u8 = 10;
const TEST_KC: i32 = 25;
const VOLTAGE_VARIABLE: u8 = 2;
const P100_RUNG_COUNT: usize = 74;

fn temp(temp_c: i32) -> Temperature {
    Temperature::from_celsius(temp_c).unwrap()
}

fn ranged_equation(low_mhz: f32, high_mhz: f32, slope: f32) -> [u8; 24] {
    quadratic(
        VOLTAGE_VARIABLE,
        0xff,
        [low_mhz, high_mhz],
        [0.0, slope, 0.0],
        2,
    )
}

fn set_equation(image: &mut Image, index: u8, equation: &[u8; 24]) {
    let at = equation_at(image, usize::from(index));
    image.rom[at..at + 24].copy_from_slice(equation);
}

/// Install the proven GP100 VFIELD descriptors (field ids 7/8 with their
/// registers) on a fixture ROM so `decode_fuses` succeeds on its fuse
/// variables (ids 7/8 at variables 1 and 4).
fn install_proven_fields(image: &mut Image) {
    let mut fields = Vec::new();
    for (index, &(id, word, _)) in super::super::gp100_pmu_tables::FUSE.iter().enumerate() {
        let width = ((word >> 8) & 0xff) as u16;
        let lo = (word & 0xff) as u16;
        let desc = ((index as u16) << 10) | ((width - 1) << 5) | lo;
        let mut row = [0u8; 3];
        row[0] = id;
        row[1..3].copy_from_slice(&desc.to_le_bytes());
        fields.push(row);
    }
    let field_rows: Vec<&[u8]> = fields.iter().map(|r| &r[..]).collect();
    let at = image.put(&table(&[0x10, 3, fields.len() as u8], &field_rows));
    image.virtual_pointer(0, at);
    let mut registers = Vec::new();
    for &(_, _, register) in super::super::gp100_pmu_tables::FUSE.iter() {
        let mut row = [0u8; 13];
        row[0] = 0x34;
        row[1..5].copy_from_slice(&register.to_le_bytes());
        registers.push(row);
    }
    let reg_rows: Vec<&[u8]> = registers.iter().map(|r| &r[..]).collect();
    let at = image.put(&table(&[0x10, 13, registers.len() as u8], &reg_rows));
    image.virtual_pointer(2, at);
}

fn ranged_image_base(logic: [f32; 2], logic_slope: f32, sram: [f32; 2], sram_slope: f32) -> Image {
    let mut image = fixture_image();
    set_equation(
        &mut image,
        LOGIC_ROOT,
        &ranged_equation(logic[0], logic[1], logic_slope),
    );
    set_equation(
        &mut image,
        SRAM_ROOT,
        &ranged_equation(sram[0], sram[1], sram_slope),
    );
    image
}

fn ranged_image(logic: [f32; 2], logic_slope: f32, sram: [f32; 2], sram_slope: f32) -> Image {
    let mut image = ranged_image_base(logic, logic_slope, sram, sram_slope);
    install_proven_fields(&mut image);
    image
}

/// The two roots clamp to 810..=2657 MHz over both rail grids: identical
/// curves whose measured range proves the plan's 2x units.
fn plan_image() -> Image {
    ranged_image([810.0, 2657.0], 0.0025, [810.0, 2657.0], 0.0025)
}

/// Raw words matching the fixture fuse defaults (variable 1 = 2,
/// variable 4 = -2 as u32 words): the same value as `Defaults`, but raw.
fn live_words() -> [Option<u32>; MAX_VARIABLES] {
    let mut words = [None; MAX_VARIABLES];
    words[1] = Some(2);
    words[4] = Some(0xffff_fffe);
    words
}

fn gpc_program(roots: [u8; 2]) -> ClockProgram {
    ClockProgram {
        index: 0,
        kind: MASTER_RATIO,
        source: 0,
        ovoc: false,
        max_mhz: 4_000,
        param0: 0,
        param1: 0,
        reserved: [0; 8],
        slaves: [SlaveEntry {
            domain: 0,
            param: 0,
        }; 4],
        vf: [
            VfEntry {
                vfe_equation: roots[0],
                gain_equation: 0,
            },
            VfEntry {
                vfe_equation: roots[1],
                gain_equation: 1,
            },
        ],
    }
}

fn derive(
    image: &Image,
    plan: &ClockPlan,
    temperature: Temperature,
    raw: &[Option<u32>; MAX_VARIABLES],
    program: &ClockProgram,
) -> Result<PlanTargets, Refusal> {
    with_tables(image, |vfe, voltage| {
        let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
        derive_plan_targets(plan, vfe, voltage, &rails, temperature, raw, program)
    })
}

#[test]
fn gp100_rail_plan_derives_monotonic_targets_for_p100_plan() {
    let image = plan_image();
    let plan = p100_plan();
    let raw = live_words();
    let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);
    let derived = derive(&image, &plan, temp(TEST_KC), &raw, &program).unwrap();

    let mut expected = [[0u32; 4]; MAX_PLAN_RUNGS + 1];
    let count = fill_rungs(&plan, &mut expected);
    assert_eq!(count, P100_RUNG_COUNT);
    assert_eq!(derived.len(), count);
    assert_eq!(derived.as_slice().len(), count);

    let mut last_rails = [0u32; RAILS];
    for (index, entry) in derived.as_slice().iter().enumerate() {
        assert_eq!(usize::from(entry.rung), index);
        assert_eq!(entry.target.gpc2_khz, expected[index][0]);
        assert_eq!(entry.gpc2_khz(), expected[index][0]);
        for rail in 0..RAILS {
            assert!(
                entry.target.rails_uv[rail] >= last_rails[rail],
                "rung {index} rail {rail}: {} < {}",
                entry.target.rails_uv[rail],
                last_rails[rail]
            );
            last_rails[rail] = entry.target.rails_uv[rail];
        }
    }
}

#[test]
fn gp100_rail_plan_derives_single_rung_target_from_proven_program() {
    let image = plan_image();
    let plan = p100_plan();
    let raw = live_words();
    let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);
    let top = plan.point_khz(u32::MAX)[0];
    let derived = derive(&image, &plan, temp(TEST_KC), &raw, &program).unwrap();
    let expected = *derived.as_slice().last().unwrap();
    let single = with_tables(&image, |vfe, voltage| {
        let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
        derive_rung_target(
            &plan,
            vfe,
            voltage,
            &rails,
            temp(TEST_KC),
            &raw,
            &program,
            top,
        )
    })
    .unwrap();
    assert_eq!(single, expected.target);
    assert_eq!(single.gpc2_khz, top);
    assert_eq!(single.rails_uv, expected.target.rails_uv);
    // A missing raw fuse refuses before the unit and mapping proofs run.
    let missing = with_tables(&image, |vfe, voltage| {
        let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
        derive_rung_target(
            &plan,
            vfe,
            voltage,
            &rails,
            temp(TEST_KC),
            &[None; MAX_VARIABLES],
            &program,
            top,
        )
    });
    assert_eq!(missing, Err(Refusal::MissingRawFuse(1)));
    // A proof failure (the two roots disagree at an exact grid voltage) also
    // refuses the single-rung entry.
    let mismatched = ranged_image([810.0, 2657.0], 0.0025, [810.0, 2657.0], 0.0026);
    let result = with_tables(&mismatched, |vfe, voltage| {
        let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
        derive_rung_target(
            &plan,
            vfe,
            voltage,
            &rails,
            temp(TEST_KC),
            &raw,
            &program,
            top,
        )
    });
    assert!(
        matches!(result, Err(Refusal::CurveMismatch { .. })),
        "{result:?}"
    );
}

#[test]
fn gp100_rail_plan_refuses_mismatched_roots_and_units() {
    let plan = p100_plan();
    let raw = live_words();
    let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);

    // Two clamped ranges that match 2x units but differ at intermediate grid
    // voltages: the units proof succeeds and the mapping proof refuses.
    let mismatched = ranged_image([810.0, 2657.0], 0.0025, [810.0, 2657.0], 0.0026);
    let result = derive(&mismatched, &plan, temp(TEST_KC), &raw, &program);
    assert!(
        matches!(result, Err(Refusal::CurveMismatch { .. })),
        "{result:?}"
    );

    // One root in 2x units and the other in half-rate 1x units.
    let units = ranged_image([810.0, 2657.0], 0.0025, [405.0, 1328.5], 0.0012);
    assert_eq!(
        derive(&units, &plan, temp(TEST_KC), &raw, &program),
        Err(Refusal::UnitsDisagree {
            first_root: LOGIC_ROOT,
            second_root: SRAM_ROOT,
        })
    );

    // A range matching neither interpretation is refused as unproven.
    let unproven = ranged_image([0.0, 100_000.0], 0.0025, [0.0, 100_000.0], 0.0025);
    let result = derive(&unproven, &plan, temp(TEST_KC), &raw, &program);
    assert!(
        matches!(
            result,
            Err(Refusal::UnitsUnproven {
                root: LOGIC_ROOT,
                ..
            })
        ),
        "{result:?}"
    );
}

#[test]
fn gp100_rail_plan_refuses_missing_raw_fuse() {
    let image = plan_image();
    let plan = p100_plan();
    let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);

    assert_eq!(
        derive(
            &image,
            &plan,
            temp(TEST_KC),
            &[None; MAX_VARIABLES],
            &program
        ),
        Err(Refusal::MissingRawFuse(1))
    );
    let mut missing = live_words();
    missing[1] = None;
    assert_eq!(
        derive(&image, &plan, temp(TEST_KC), &missing, &program),
        Err(Refusal::MissingRawFuse(1))
    );
    let mut missing = live_words();
    missing[4] = None;
    assert_eq!(
        derive(&image, &plan, temp(TEST_KC), &missing, &program),
        Err(Refusal::MissingRawFuse(4))
    );
}

#[test]
fn gp100_rail_plan_refuses_limit_violation() {
    let image = plan_image();
    let plan = p100_plan();
    let raw = live_words();
    let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);

    // At 85 C the reliability ceiling is 1_000_000 uV; the higher rungs need
    // more than the curve's grid can supply under that ceiling.
    let result = derive(&image, &plan, temp(85), &raw, &program);
    assert!(
        matches!(
            result,
            Err(Refusal::Validation(TargetRefusal::AboveLimit {
                rail: RAIL_LOGIC,
                limit: TargetLimit::Reliability,
                ..
            }))
        ),
        "{result:?}"
    );

    // A caller cap on LOGIC below a later rung's curve minimum refuses as
    // unreachable on that rail.
    with_tables(&image, |vfe, voltage| {
        let rails = Rails::new(voltage, [800_000, u32::MAX]).unwrap();
        let result =
            derive_plan_targets(&plan, vfe, voltage, &rails, temp(TEST_KC), &raw, &program);
        assert!(
            matches!(
                result,
                Err(Refusal::Unreachable {
                    rail: RAIL_LOGIC,
                    ..
                })
            ),
            "{result:?}"
        );
    });
}

/// A P100-shaped card whose GPC nominal is 50 MHz and maximum 3822 MHz, so
/// every recorded frequency maps to a distinct rung (more than the fixed cap).
fn dense_plan() -> ClockPlan {
    use super::super::gp100_clock_tables::tests as clock_fixture;

    let mut image = Image::new();
    clock_fixture::install(&mut image, 34);
    let program = clock_fixture::pointer(&image, 0x0c) + 8 + 4 * 29;
    image.rom[program] = 0xa0 | MASTER_RATIO;
    image.rom[program + 1..program + 3].copy_from_slice(&4_000u16.to_le_bytes());
    for (n, (domain, param)) in [(1u8, 99u16), (2, 97), (4, 90)].iter().enumerate() {
        let at = program + 13 + 3 * n;
        image.rom[at] = *domain;
        image.rom[at + 1..at + 3].copy_from_slice(&param.to_le_bytes());
    }
    let flls_card = [
        (0u8, 3u8, 16u8),
        (0, 4, 16),
        (0, 8, 16),
        (2, 1, 16),
        (1, 2, 16),
        (4, 0, 16),
    ];
    let mut flls = Vec::new();
    let mut controllers = Vec::new();
    for (index, &(domain, id, mdiv)) in flls_card.iter().enumerate() {
        let [low, high] = 405u16.to_le_bytes();
        let index = index as u8;
        flls.push([
            1, domain, id, 0, 0, 0, 3, mdiv, 0, 0xff, index, low, high, 0, 0,
        ]);
        let mut controller = [0u8; 34];
        controller[..3].copy_from_slice(&[1, domain, id]);
        controllers.push(controller);
    }
    let count = flls_card.len() as u8;
    let rows: Vec<&[u8]> = flls.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, 15, count, 0, 0], &rows));
    image.clock_pointer(0x10, at);
    let rows: Vec<&[u8]> = controllers.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, 34, count, 0, 0], &rows));
    image.clock_pointer(0x18, at);

    let p0 = [
        (0usize, 50u16, 50u16, 3822u16),
        (1, 1544, 1544, 2657),
        (2, 1544, 1544, 2657),
        (4, 1670, 1670, 2657),
    ];
    let mut pstate = std::vec![15, 0, 0];
    for domain in 0..10 {
        let (nominal, min, max) = p0
            .iter()
            .find(|row| row.0 == domain)
            .map_or((100, 100, 100), |row| (row.1, row.2, row.3));
        pstate.extend_from_slice(&nominal.to_le_bytes());
        pstate.extend_from_slice(&(u32::from(min) | u32::from(max) << 14).to_le_bytes());
    }
    let header = [0x50, 10, 3, 1, 6, 10, 0, 15, 0, 1];
    let at = image.put(&table(&header, &[&pstate]));
    image.perf_pointer(0, at);

    let rom = Gp100Rom::new(&image.rom).unwrap();
    let tables = ClockTables::from_rom(&rom).unwrap();
    ClockPlan::from_tables(&tables, &Pstates::from_rom(&rom).unwrap()).unwrap()
}

#[test]
fn gp100_rail_plan_refuses_more_rungs_than_cap() {
    let image = plan_image();
    let plan = dense_plan();
    let raw = live_words();
    let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);
    let mut rungs = [[0u32; 4]; MAX_PLAN_RUNGS + 1];
    assert_eq!(fill_rungs(&plan, &mut rungs), MAX_PLAN_RUNGS + 1);
    assert_eq!(
        derive(&image, &plan, temp(TEST_KC), &raw, &program),
        Err(Refusal::TooManyRungs)
    );
}

fn read_rom(card: &str) -> Option<Vec<u8>> {
    let home = std::env::var_os("HOME").expect("HOME must be set to locate the GP100 ROM fixtures");
    let path =
        std::path::PathBuf::from(home).join(std::format!("nvdriver-test/vbios/gp100-{card}.rom"));
    match std::fs::read(&path) {
        Ok(rom) => Some(rom),
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => None,
        Err(err) => panic!("{card}: read {}: {err}", path.display()),
    }
}

/// Raw fuse words equal to the VFE records' stored defaults, so the real-ROM
/// diagnostic exercises the raw-only entry with the VBIOS default values.
fn default_raw_words(vfe: &Vfe<'_>) -> [Option<u32>; MAX_VARIABLES] {
    let mut words = [None; MAX_VARIABLES];
    for index in 0..MAX_VARIABLES as u8 {
        if let Some(variable) = vfe.variable(index) {
            if variable[0] == VAR_SENSED_FUSE {
                words[usize::from(index)] = Some(u32::from_le_bytes(
                    variable[13..17].try_into().expect("default word"),
                ));
            }
        }
    }
    words
}

#[test]
fn gp100_rom_rail_plan_0a() {
    let Some(rom) = read_rom("0a") else {
        std::println!(
            "skipped: gp100_rom_rail_plan_0a: $HOME/nvdriver-test/vbios/gp100-0a.rom not found"
        );
        return;
    };
    let image = Gp100Rom::new(&rom).unwrap();
    let tables = Gp100Tables::from_rom(&image).unwrap();
    let plan = ClockPlan::from_tables(&tables.clocks, &tables.pstates).unwrap();
    let gpc_domain = tables
        .clocks
        .flls
        .flls()
        .find(|fll| fll.device_id >= 3)
        .map(|fll| fll.domain)
        .expect("a GPC FLL");
    let (first, last) = tables
        .clocks
        .domains
        .get(gpc_domain)
        .and_then(|domain| domain.programs)
        .expect("GPC program range");
    assert_eq!(first, last);
    let program = tables
        .clocks
        .programs
        .programs()
        .get(usize::from(first))
        .expect("GPC program");
    let rails = Rails::new(&tables.voltage, [u32::MAX; RAILS]).unwrap();
    for temp_c in [25, 85] {
        let raw = default_raw_words(&tables.vfe);
        let targets = derive_plan_targets(
            &plan,
            &tables.vfe,
            &tables.voltage,
            &rails,
            temp(temp_c),
            &raw,
            program,
        );
        match targets {
            Ok(targets) => {
                let mut last_rails = [0u32; RAILS];
                for entry in targets.as_slice() {
                    for rail in 0..RAILS {
                        assert!(
                            entry.target.rails_uv[rail] >= last_rails[rail],
                            "{temp_c} C rung {} rail {rail}",
                            entry.rung
                        );
                        last_rails[rail] = entry.target.rails_uv[rail];
                    }
                    std::println!(
                        "0a: {temp_c} C rung {:>2} gpc2 {:>7} kHz rails [{}, {}] uV",
                        entry.rung,
                        entry.target.gpc2_khz,
                        entry.target.rails_uv[0],
                        entry.target.rails_uv[1],
                    );
                }
                std::println!("0a: {temp_c} C derived {} rungs", targets.len());
                assert_eq!(targets.len(), P100_RUNG_COUNT);
            }
            Err(refusal) => {
                std::println!("0a: {temp_c} C refused: {refusal:?}");
                panic!("real P100 0a rail plan refused at {temp_c} C: {refusal:?}");
            }
        }
    }
}
