extern crate std;

use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

use super::super::gp100_vbios_tables::fixture::{table, Image, CLOCK, PERF};
use super::super::gp100_vbios_tables::{Error as VbiosError, Gp100Rom, Gp100Tables, Table};

const PROGRAM_BYTES: usize = 29;
const BLANK_PROGRAM: [u8; PROGRAM_BYTES] = [
    0, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0, 0, 0xff, 0, 0, 0xff, 0, 0, 0xff, 0, 0, 0xff,
    0xff, 0xff, 0xff,
];

// P100 HAL 1 domain shape from the clock-table evidence: two masters (GPC
// and P-state group), four slaves, four fixed domains.
const DOMAIN_ROWS: [(u8, u8, u8, u8); DOMAIN_COUNT] = [
    (MASTER, 4, 4, 0),
    (SLAVE, 6, 6, 0),
    (SLAVE, 7, 7, 0),
    (FIXED, 0xff, 0xff, 0xcb),
    (SLAVE, 8, 8, 0),
    (SLAVE, 5, 5, 8),
    (FIXED, 0xff, 0xff, 0x58),
    (FIXED, 0xff, 0xff, 0x1c),
    (MASTER, 0, 3, 0),
    (FIXED, 0xff, 0xff, 0x03),
];

fn program(flags: u8, mhz: u16, slaves: &[(u8, u16)], vf: [u8; 4]) -> [u8; PROGRAM_BYTES] {
    let mut row = [0u8; PROGRAM_BYTES];
    row[0] = flags;
    row[1..3].copy_from_slice(&mhz.to_le_bytes());
    for n in 0..4 {
        row[13 + 3 * n] = 0xff;
    }
    for (n, (domain, param)) in slaves.iter().enumerate() {
        row[13 + 3 * n] = *domain;
        row[14 + 3 * n..16 + 3 * n].copy_from_slice(&param.to_le_bytes());
    }
    row[25..29].copy_from_slice(&vf);
    if (flags >> 4) & 7 == 2 {
        row[5] = 0x40;
    }
    row
}

fn install_clock(image: &mut Image, stride: u8) {
    let domains: Vec<[u8; 9]> = DOMAIN_ROWS
        .iter()
        .map(|&(usage, first, last, byte3)| [usage, first, last, byte3, 0, 0, 0, 0x10, 0])
        .collect();
    let refs: Vec<&[u8]> = domains.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 7, 9, 10, 1, 0xe8, 3], &refs));
    image.clock_pointer(8, at);

    let vf_psv = [2, 0xff, 3, 0xff];
    let vf_fll = [0, 1, 0, 1];
    let vf_none = [0xff; 4];
    let programs = [
        program(0x11, 405, &[(5, 810)], vf_psv),
        program(0x11, 648, &[(5, 810)], vf_psv),
        program(0x11, 810, &[(5, 1080)], vf_psv),
        program(0x01, 1080, &[(5, 1296)], vf_psv),
        program(0xa0, 1800, &[(1, 0x40), (2, 0x30), (4, 0x20)], vf_fll),
        program(0x12, 810, &[], vf_none),
        program(0x22, 1700, &[], vf_none),
        program(0x22, 1600, &[], vf_none),
        program(0x22, 1500, &[], vf_none),
        BLANK_PROGRAM,
        BLANK_PROGRAM,
    ];
    let refs: Vec<&[u8]> = programs.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 8, 13, 11, 3, 4, 2, 2], &refs));
    image.clock_pointer(0x0c, at);

    // type, domain, id, lut(2), vin logic, vin sram, fll params(2),
    // min-freq VFE, controller row, reference MHz(2), FFR cutoff(2).
    let fll = |domain: u8, id: u8, vin_logic: u8, vin_sram: u8, ctrl: u8| -> [u8; 15] {
        [
            1, domain, id, 0x00, 0x06, vin_logic, vin_sram, 0x10, 0, 3, ctrl, 0x95, 0x01, 0, 0,
        ]
    };
    let flls = [
        fll(0, 3, 0, 4, 0),
        fll(0, 4, 1, 5, 1),
        fll(0, 5, 2, 6, 2),
        fll(0, 6, 3, 7, 3),
        fll(0, 7, 0, 4, 4),
        fll(0, 8, 1, 5, 5),
        fll(1, 2, 2, 6, 6),
        fll(2, 1, 3, 7, 7),
        fll(4, 0, 0, 4, 8),
    ];
    let refs: Vec<&[u8]> = flls.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, 15, 9, 0x40, 0x04], &refs));
    image.clock_pointer(0x10, at);

    let vins: [[u8; 3]; 8] = [
        [1, 0, 0],
        [1, 0, 1],
        [1, 0, 2],
        [1, 0, 3],
        [1, 1, 4],
        [1, 1, 5],
        [1, 1, 6],
        [1, 1, 7],
    ];
    let refs: Vec<&[u8]> = vins.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 9, 3, 8, 0x0a, 0, 0x24, 0x40, 6], &refs));
    image.clock_pointer(0x14, at);

    let controller = |domain: u8, id: u8| -> Vec<u8> {
        let mut row = vec![0u8; usize::from(stride)];
        row[..6].copy_from_slice(&[1, domain, id, 1, 0, 1]);
        row[7] = 0x20;
        row[0x1a] = 0x4c;
        if stride == 42 {
            row[0x22] = 1;
        }
        row
    };
    let controllers = [
        controller(0, 3),
        controller(0, 4),
        controller(0, 5),
        controller(0, 6),
        controller(0, 7),
        controller(0, 8),
        controller(1, 2),
        controller(2, 1),
        controller(4, 0),
    ];
    let refs: Vec<&[u8]> = controllers.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, stride, 9, 0x64, 0], &refs));
    image.clock_pointer(0x18, at);
}

fn install_volt(image: &mut Image) {
    let mut logic = super::super::gp100_voltage::tests::psv(
        0, 0x0a_007f, 487_500, 1_200_000, 1_200_000, 0xff_e796,
    );
    logic[0] = DEVICE_TYPE_1;
    let sram =
        super::super::gp100_voltage::tests::psv(1, 675_000, 300_000, 1_300_000, 300_000, 1_000_000);
    let devices = table(&[0x10, 4, 24, 4], &[&logic, &sram, &[0; 24], &[0; 24]]);
    let at = image.put(&devices);
    image.perf_pointer(0x6c, at);

    let rail = |boot: u32, first: u8| {
        let mut row = [0xffu8; 11];
        row[..4].copy_from_slice(&boot.to_le_bytes());
        row[4] = first;
        row[6] = first + 1;
        row[7] = first / 2;
        row[8] = first;
        row[9] = first + 1;
        row
    };
    let rails = table(
        &[0x10, 5, 11, 2, 1],
        &[&rail(800_000, 0), &rail(800_000, 2)],
    );
    let at = image.put(&rails);
    image.perf_pointer(0x68, at);

    let policy = table(&[0x10, 5, 9, 1, 0], &[&[2, 0, 1, 0, 1, 0x80, 0, 0, 0]]);
    let at = image.put(&policy);
    image.perf_pointer(0x70, at);
}

fn install_gpio(image: &mut Image) {
    let rows: [[u8; 5]; 7] = [
        [0, 0x04, 0, 0, 0x4f],
        [1, 0x05, 0, 0, 0x4f],
        [2, 0x06, 0, 0, 0x4f],
        [3, 0x1a, 0, 0, 0x4f],
        [4, 0x73, 0, 0, 0x4f],
        [5, 0x74, 0, 0, 0x4f],
        [6, 0x75, 0, 0, 0x4f],
    ];
    let refs: Vec<&[u8]> = rows.iter().map(|row| &row[..]).collect();
    let gpio = table(&[0x41, 6, 7, 5, 0, 0], &refs);
    let at = image.put(&gpio);
    image.gpio(at);
}

/// A hand-made P100-shaped image covering the P v2, C v2, V v1 and DCB GPIO
/// tables the validator reads. No bytes come from a real board.
fn full_p100_image(stride: u8) -> Image {
    let mut image = Image::new();
    super::super::gp100_perf_tables::tests::install(&mut image, 0x10);
    install_volt(&mut image);
    install_clock(&mut image, stride);
    install_gpio(&mut image);
    image
}

fn perf_pointer(image: &Image, slot: usize) -> usize {
    let at = PERF + slot;
    u32::from_le_bytes(image.rom[at..at + 4].try_into().unwrap()) as usize
}

fn clock_pointer(image: &Image, slot: usize) -> usize {
    let at = CLOCK + slot;
    u32::from_le_bytes(image.rom[at..at + 4].try_into().unwrap()) as usize
}

fn gpio_pointer(image: &Image) -> usize {
    let dcb = usize::from(u16::from_le_bytes(
        image.rom[0x36..0x38].try_into().unwrap(),
    ));
    usize::from(u16::from_le_bytes(
        image.rom[dcb + 10..dcb + 12].try_into().unwrap(),
    ))
}

fn parse(image: &Image) -> Result<Gp100Tables<'_>, VbiosError> {
    let rom = Gp100Rom::new(&image.rom)?;
    Gp100Tables::from_rom(&rom)
}

fn validate(image: &Image) -> Result<ValidatedP100, Refusal> {
    let tables = parse(image).expect("fixture parses");
    validate_p100_pmu_clock_tables(&tables)
}

fn all_groups() -> impl Iterator<Item = &'static GroupDesc> {
    VOLT_GROUPS
        .iter()
        .chain(THERM_GROUPS.iter())
        .chain(CLK_GROUPS.iter())
}

// ------------------------------------------------------------------ descriptors and requests

#[test]
fn descriptors_match_the_reported_p100_metadata() {
    let expected: [(u8, u8, &str, u32, u32, u32, u32, u32, Option<u32>, usize); 13] = [
        (
            UNIT_VOLT,
            0x13,
            "VOLT_DEVICE",
            0x1e_4b50,
            0x10,
            0x40,
            0x810,
            32,
            Some(0x40),
            0,
        ),
        (
            UNIT_VOLT,
            0x12,
            "VOLT_RAIL",
            0x1e_5770,
            0x20,
            0x50,
            0xa20,
            32,
            Some(0x50),
            1,
        ),
        (
            UNIT_VOLT,
            0x14,
            "VOLT_POLICY",
            0x1e_5360,
            0x10,
            0x20,
            0x410,
            32,
            Some(0x20),
            1,
        ),
        (
            UNIT_THERM,
            0x22,
            "THERM_DEVICE",
            0x3c4b0,
            0x10,
            0x20,
            0x410,
            32,
            Some(0x20),
            1,
        ),
        (
            UNIT_THERM,
            0x23,
            "THERM_CHANNEL",
            0x394b0,
            0x30,
            0x30,
            0x3000,
            255,
            Some(0x30),
            1,
        ),
        (
            UNIT_THERM,
            0x24,
            "THERM_POLICY_24",
            0x3cae0,
            0x50,
            0x90,
            0x1250,
            32,
            Some(0x90),
            1,
        ),
        (
            UNIT_THERM,
            0x25,
            "THERM_POLICY_25",
            0x3c8c0,
            0x20,
            0x10,
            0x220,
            32,
            None,
            1,
        ),
        (
            UNIT_CLK,
            0x01,
            "CLK_DOMAIN",
            0x079d30,
            0x70,
            0x190,
            0x3270,
            32,
            Some(0x190),
            1,
        ),
        (
            UNIT_CLK,
            0x02,
            "CLK_PROG",
            0x07f3f0,
            0x30,
            0xb0,
            0xaf80,
            255,
            Some(0xb0),
            1,
        ),
        (
            UNIT_CLK,
            0x03,
            "CLK_ADC_VIN",
            0x079500,
            0x30,
            0x40,
            0x830,
            32,
            Some(0x40),
            1,
        ),
        (
            UNIT_CLK,
            0x04,
            "CLK_NAFLL",
            0x07ebc0,
            0x30,
            0x40,
            0x830,
            32,
            Some(0x40),
            2,
        ),
        (
            UNIT_CLK,
            0x05,
            "CLK_VF_POINT",
            0x08a370,
            0x110,
            0x20,
            0x10110,
            2048,
            Some(0x110),
            1,
        ),
        (
            UNIT_CLK,
            0x06,
            "CLK_FREQ_CONTROL",
            0x07cfa0,
            0x20,
            0xe0,
            0x1c20,
            32,
            Some(0xe0),
            1,
        ),
    ];
    let mut seen = Vec::new();
    for (unit, class, name, surface, header, entry, region_len, slots, scratch, status_count) in
        expected
    {
        let desc = group(unit, class).expect("descriptor exists");
        assert_eq!(
            (
                desc.unit,
                desc.class,
                desc.name,
                desc.set.surface,
                desc.set.header,
                desc.set.entry,
                desc.set.region,
                desc.set.slots,
                desc.scratch,
                desc.status.len(),
            ),
            (
                unit,
                class,
                name,
                surface,
                header,
                entry,
                region_len,
                slots,
                scratch,
                status_count,
            )
        );
        assert!(
            desc.set.region >= desc.set.header + desc.set.entry * desc.set.slots,
            "{name}"
        );
        for status in desc.status {
            assert!(
                status.region >= status.header + status.entry * status.slots,
                "{name} status"
            );
        }
        assert!(
            !seen.contains(&(unit, class)),
            "duplicate {unit:#x}/{class:#x}"
        );
        seen.push((unit, class));
    }
    assert_eq!(seen.len(), 13);
    assert_eq!(group(UNIT_VOLT, 0x14).unwrap().name, "VOLT_POLICY");
    assert_eq!(group(UNIT_CLK, 0x06).unwrap().name, "CLK_FREQ_CONTROL");
    assert!(group(0x13, 0x13).is_none());
    assert!(group(UNIT_CLK, 0x07).is_none());

    let status = |unit, class| group(unit, class).unwrap().status;
    assert_eq!(status(UNIT_VOLT, 0x13), &[]);
    assert_eq!(
        status(UNIT_VOLT, 0x12),
        &[Region {
            surface: 0x1e_6da0,
            header: 0x10,
            entry: 0x60,
            region: 0xc10,
            slots: 32,
        }]
    );
    assert_eq!(
        status(UNIT_THERM, 0x24),
        &[Region {
            surface: 0x42130,
            header: 0x120,
            entry: 0xb0,
            region: 0x1720,
            slots: 32,
        }]
    );
    assert_eq!(
        status(UNIT_THERM, 0x25),
        &[Region {
            surface: 0x41d20,
            header: 0x10,
            entry: 0x20,
            region: 0x410,
            slots: 32,
        }]
    );
    assert_eq!(
        status(UNIT_CLK, 0x04),
        &[
            Region {
                surface: 0xac840,
                header: 0x10,
                entry: 0x620,
                region: 0xc410,
                slots: 32,
            },
            Region {
                surface: 0x542000,
                header: 0x10,
                entry: 0x830,
                region: 0x10610,
                slots: 32,
            },
        ]
    );
    assert_eq!(
        status(UNIT_CLK, 0x05),
        &[Region {
            surface: 0xb8c50,
            header: 0x110,
            entry: 0xa0,
            region: 0xa0220,
            slots: 2048,
        }]
    );
    assert!(group(UNIT_VOLT, 0x13).unwrap().copy_out().is_none());
    assert_eq!(
        group(UNIT_VOLT, 0x14).unwrap().copy_out().unwrap().surface,
        0x1e_6190
    );
    for desc in all_groups() {
        let expected_oracle = if desc.unit == UNIT_THERM && matches!(desc.class, 0x24 | 0x25) {
            OracleStatus::MissingLayout
        } else {
            OracleStatus::UnprovenEncoder
        };
        assert_eq!(desc.oracle, expected_oracle, "{}", desc.name);
    }
}

#[test]
fn request_envelope_matches_boardobj_group_shape() {
    assert_eq!(REQUEST_BYTES, 0x14);
    assert_eq!(TRANSPORT_STATUS_PRESET, 0x1b);
    let mut expected = [0u8; REQUEST_BYTES];
    expected[1] = UNIT_VOLT;
    expected[2] = FUNC_BOARDOBJ_GRP_CMD;
    expected[0x10] = 0x13;
    assert_eq!(group_request(UNIT_VOLT, 0x13, false), expected);
    assert_eq!(expected[4], 0, "byte 4 stays zero for the transport");
    expected[0x11] = 1;
    assert_eq!(group_request(UNIT_VOLT, 0x13, true), expected);
    assert_eq!(expected[4], 0);
    for desc in all_groups() {
        let set = desc.request(false);
        let copy_out = desc.request(true);
        assert_eq!((set[0], set[1], set[2]), (0, desc.unit, 0));
        assert_eq!((set[4], set[0x10], set[0x11]), (0, desc.class, 0));
        assert_eq!((copy_out[0x10], copy_out[0x11]), (desc.class, 1));
        assert_eq!(copy_out[4], 0);
        assert!(set
            .iter()
            .enumerate()
            .all(|(i, &byte)| { i == 1 || i == 0x10 || byte == 0 }));
    }
}

#[test]
fn emit_refuses_every_group_without_writing() {
    for desc in all_groups() {
        let mut writes = 0usize;
        let result = emit(desc.unit, desc.class, &mut |_, _| writes += 1);
        assert_eq!(writes, 0, "{} wrote bytes", desc.name);
        let expected = match desc.oracle {
            OracleStatus::MissingLayout => Refusal::UnsupportedThermClass(desc.class),
            OracleStatus::UnprovenEncoder => Refusal::UnprovenEncoder {
                unit: desc.unit,
                class: desc.class,
            },
        };
        assert_eq!(result, Err(expected));
        assert!(!result.unwrap_err().reason().is_empty());
    }
    let mut wrote = false;
    assert_eq!(
        emit(UNIT_VOLT, 0x99, &mut |_, _| wrote = true),
        Err(Refusal::UnknownGroup {
            unit: UNIT_VOLT,
            class: 0x99,
        })
    );
    assert!(!wrote);
}

// ------------------------------------------------------------------ validator

#[test]
fn validator_accepts_the_documented_p100_shape_for_both_controller_strides() {
    for stride in P100_CONTROLLER_STRIDES {
        let image = full_p100_image(stride);
        let validated = validate(&image).expect("synthetic P100 shape validates");
        assert_eq!(
            (
                validated.volt.device_mask,
                validated.volt.device_slots,
                validated.volt.logic_device,
                validated.volt.sram_device,
                validated.volt.rail_mask,
                validated.volt.rail_count,
                validated.volt.domain_hal,
                validated.volt.logic_vid_mask,
            ),
            (0x3, 2, 0, 1, 0x3, 2, 1, 0x7f)
        );
        assert_eq!(
            (
                validated.volt.policy_header,
                validated.volt.delta_min_equation,
                validated.volt.delta_max_equation,
                validated.volt.power_equations,
            ),
            (0, 0, 1, [0, 1])
        );
        assert_eq!(
            (
                validated.therm.gpu_devices,
                validated.therm.device_rows,
                validated.therm.device_mask,
                validated.therm.device_slots,
                validated.therm.channel_mask,
                validated.therm.enabled_channels,
                validated.therm.channel_slots,
                validated.therm.channel_rows,
                validated.therm.channel_header,
            ),
            (1, 2, 0x1, 1, 0x3, 2, 2, 3, [0, 1, 0xff, 0xff, 0])
        );
        assert_eq!(
            (
                validated.clk.hal,
                validated.clk.domain_mask,
                validated.clk.programmable_mask,
                validated.clk.master_mask,
                validated.clk.slave_mask,
                validated.clk.fixed_mask,
                validated.clk.program_count,
            ),
            (1, 0x3ff, 0x137, 0x101, 0x36, 0x2c8, 11)
        );
        assert_eq!(
            (
                validated.clk.fll_mask,
                validated.clk.fll_count,
                validated.clk.fll_device_mask,
                validated.clk.fll_domain_mask,
            ),
            (0x1ff, 9, 0x1ff, 0x17)
        );
        assert_eq!(
            (
                validated.clk.vin_mask,
                validated.clk.vin_count,
                validated.clk.vin_device_mask,
                validated.clk.vin_domain_mask,
            ),
            (0xff, 8, 0xff, 0x3)
        );
        assert_eq!(
            (
                validated.clk.controller_mask,
                validated.clk.controller_count,
                validated.clk.controller_stride,
                validated.clk.controller_domain_mask,
                validated.clk.controller_id_mask,
            ),
            (0x1ff, 9, stride, 0x17, 0x1ff)
        );
        for (unit, class) in [
            (UNIT_VOLT, 0x13),
            (UNIT_VOLT, 0x12),
            (UNIT_VOLT, 0x14),
            (UNIT_THERM, 0x22),
            (UNIT_THERM, 0x23),
            (UNIT_CLK, 0x01),
            (UNIT_CLK, 0x02),
            (UNIT_CLK, 0x03),
            (UNIT_CLK, 0x04),
            (UNIT_CLK, 0x05),
            (UNIT_CLK, 0x06),
        ] {
            assert_eq!(validated.group(unit, class).unwrap().class, class);
        }
        for class in [0x24, 0x25] {
            assert_eq!(
                validated.group(UNIT_THERM, class),
                Err(Refusal::UnsupportedThermClass(class))
            );
        }
        assert_eq!(
            validated.group(UNIT_THERM, 0x26),
            Err(Refusal::UnknownGroup {
                unit: UNIT_THERM,
                class: 0x26,
            })
        );
    }
}

#[test]
fn validator_refuses_non_p100_volt_shapes() {
    // Device VID mask disagrees with the DCB GPIO mask.
    let mut image = full_p100_image(42);
    let at = perf_pointer(&image, 0x6c) + 4 + 4;
    image.rom[at] = 0x3f;
    assert!(parse(&image).is_ok());
    assert_eq!(
        validate(&image),
        Err(Refusal::VoltVidMask {
            device: 0x3f,
            gpio: 0x7f,
        })
    );

    // Six GPIO VID lines instead of P100's seven.
    let mut image = full_p100_image(42);
    let gpio = gpio_pointer(&image);
    image.rom[gpio + 2] = 6;
    let at = perf_pointer(&image, 0x6c) + 4 + 4;
    image.rom[at] = 0x3f;
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::VoltGpioLines(6)));

    // SRAM device is GPIO type 1 instead of PSV.
    let mut image = full_p100_image(42);
    let at = perf_pointer(&image, 0x6c) + 4 + 24;
    image.rom[at] = DEVICE_TYPE_1;
    assert!(parse(&image).is_ok());
    assert_eq!(
        validate(&image),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_TYPE_1,
        })
    );

    // Device rows swapped: SRAM in slot 0, LOGIC in slot 1.
    let mut image = full_p100_image(42);
    let devices = perf_pointer(&image, 0x6c);
    for n in 0..24 {
        image.rom.swap(devices + 4 + n, devices + 4 + 24 + n);
    }
    assert!(parse(&image).is_ok());
    assert_eq!(
        validate(&image),
        Err(Refusal::VoltDeviceOrder { logic: 1, sram: 0 })
    );

    // Split-rail policy without its minimum delta equation.
    let mut image = full_p100_image(42);
    let policy = perf_pointer(&image, 0x70);
    image.rom[policy + 5 + 3] = 0xff;
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::VoltPolicyDelta));

    // Parser refusals for shapes the validator relies on.
    let mut image = full_p100_image(42);
    let policy = perf_pointer(&image, 0x70);
    image.rom[policy + 5] = 1;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Record(Table::VoltPolicy, 0))
    );

    let mut image = full_p100_image(42);
    let policy = perf_pointer(&image, 0x70);
    image.rom[policy + 5 + 2] = 0;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Record(Table::VoltPolicy, 0))
    );

    let mut image = full_p100_image(42);
    let rails = perf_pointer(&image, 0x68);
    image.rom[rails + 4] = 0;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::VoltRail))
    );

    let mut image = full_p100_image(42);
    image.perf_pointer(0x68, 0);
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::NullPointer(Table::VoltRail))
    );

    let mut image = full_p100_image(42);
    let devices = perf_pointer(&image, 0x6c);
    image.rom[devices] = 0x11;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::VoltDevice))
    );
}

#[test]
fn validator_refuses_non_p100_therm_shapes() {
    // Two GPU devices instead of P100's one.
    let mut image = full_p100_image(42);
    let devices = perf_pointer(&image, 0x14);
    image.rom[devices + 4 + 3] = 1;
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::ThermGpuDevices(2)));

    // All channel rows disabled and every header index skipped. The fixture's
    // VFE temperature variable must stop naming channel 0 so the parser keeps
    // accepting the otherwise well-formed channels table.
    let mut image = full_p100_image(42);
    let channels = perf_pointer(&image, 0x48);
    image.rom[channels + 4..channels + 9].fill(0xff);
    for row in 0..3 {
        image.rom[channels + 9 + 5 * row] = 0;
    }
    let vfe = perf_pointer(&image, 0x20);
    image.rom[vfe + 7 + 0x19] = 2;
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::ThermChannels));

    // Parser refusals for unsupported device/channel classes and bad header refs.
    let mut image = full_p100_image(42);
    let devices = perf_pointer(&image, 0x14);
    image.rom[devices + 4] = 2;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Record(Table::ThermDevices, 0))
    );

    let mut image = full_p100_image(42);
    let channels = perf_pointer(&image, 0x48);
    image.rom[channels + 9] = 2;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Record(Table::ThermChannels, 0))
    );

    let mut image = full_p100_image(42);
    let channels = perf_pointer(&image, 0x48);
    image.rom[channels + 4] = 5;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::ThermChannels))
    );

    let mut image = full_p100_image(42);
    let channels = perf_pointer(&image, 0x48);
    image.rom[channels] = 0x11;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::ThermChannels))
    );
}

#[test]
fn validator_refuses_non_p100_clock_shapes() {
    // FLL count 8.
    let mut image = full_p100_image(42);
    let flls = clock_pointer(&image, 0x10);
    image.rom[flls + 3] = 8;
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::ClkFllCount(8)));

    // VIN count 7: disable VIN row 7 and point the two FLLs that named it
    // at row 6, so the parser still accepts the remaining references.
    let mut image = full_p100_image(42);
    let vins = clock_pointer(&image, 0x14);
    image.rom[vins + 9 + 7 * 3] = 0;
    let flls = clock_pointer(&image, 0x10);
    for row in [3usize, 7] {
        image.rom[flls + 6 + row * 15 + 6] = 6;
    }
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::ClkVinCount(7)));

    // Frequency-controller count 10: append a valid tenth controller (id 9)
    // and point BIT C at the extended table.
    let mut image = full_p100_image(42);
    let controllers = clock_pointer(&image, 0x18);
    let mut extended = image.rom[controllers..controllers + 6 + 9 * 42].to_vec();
    extended[3] = 10;
    let mut extra = vec![0u8; 42];
    extra[..6].copy_from_slice(&[1, 0, 9, 1, 0, 1]);
    extra[7] = 0x20;
    extended.extend_from_slice(&extra);
    let at = image.put(&extended);
    image.clock_pointer(0x18, at);
    assert!(parse(&image).is_ok());
    assert_eq!(validate(&image), Err(Refusal::ClkControllerCount(10)));

    // FLL on domain 1 instead of domain 0 changes the P100 distribution.
    let mut image = full_p100_image(42);
    let flls = clock_pointer(&image, 0x10);
    image.rom[flls + 6 + 5 * 15 + 1] = 1;
    let controllers = clock_pointer(&image, 0x18);
    image.rom[controllers + 6 + 5 * 42 + 1] = 1;
    if let Err(err) = parse(&image) {
        panic!("mutation should parse: {err:?}");
    }
    assert_eq!(validate(&image), Err(Refusal::ClkFllDomains));

    // Parser refusals for HAL, controller stride, VF entry count, duplicate
    // refs and missing tables.
    let mut image = full_p100_image(42);
    let domains = clock_pointer(&image, 0x08);
    image.rom[domains + 4] = 2;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::ClockDomains))
    );

    let mut image = full_p100_image(42);
    let controllers = clock_pointer(&image, 0x18);
    image.rom[controllers + 2] = 36;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::FreqControllers))
    );

    let mut image = full_p100_image(42);
    let programs = clock_pointer(&image, 0x0c);
    image.rom[programs + 7] = 1;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::ClockPrograms))
    );

    let mut image = full_p100_image(42);
    let flls = clock_pointer(&image, 0x10);
    image.rom[flls + 6 + 15 + 2] = image.rom[flls + 6 + 2];
    assert_eq!(parse(&image).err(), Some(VbiosError::Record(Table::Fll, 1)));

    let mut image = full_p100_image(42);
    let vins = clock_pointer(&image, 0x14);
    image.rom[vins + 9 + 3 + 2] = image.rom[vins + 9 + 2];
    assert_eq!(parse(&image).err(), Some(VbiosError::Record(Table::Vin, 1)));

    let mut image = full_p100_image(42);
    let controllers = clock_pointer(&image, 0x18);
    image.rom[controllers + 6 + 1] = 3;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Reference(Table::FreqControllers, 0))
    );

    let mut image = full_p100_image(42);
    let programs = clock_pointer(&image, 0x0c);
    image.rom[programs + 8 + 4 * PROGRAM_BYTES + 13] = 5;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Reference(Table::ClockPrograms, 4))
    );

    let mut image = full_p100_image(42);
    image.clock_pointer(0x18, 0);
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::NullPointer(Table::FreqControllers))
    );

    let mut image = full_p100_image(42);
    let domains = clock_pointer(&image, 0x08);
    image.rom[domains] = 0x11;
    assert_eq!(
        parse(&image).err(),
        Some(VbiosError::Header(Table::ClockDomains))
    );
}

// ------------------------------------------------------------------ optional oracle

#[test]
fn real_p100_oracle_harness_skips_when_fixtures_absent() {
    let (Ok(rom_path), Ok(surf_path)) = (
        std::env::var("NV_RS_P100_VBIOS"),
        std::env::var("NV_RS_P100_SURF"),
    ) else {
        println!("skipped: NV_RS_P100_VBIOS / NV_RS_P100_SURF not set");
        return;
    };
    let rom = std::fs::read(rom_path).expect("read NV_RS_P100_VBIOS");
    let surf = std::fs::read(surf_path).expect("read NV_RS_P100_SURF");
    let gp = Gp100Rom::new(&rom).expect("GP100 BIT tokens");
    let tables = Gp100Tables::from_rom(&gp).expect("GP100 VBIOS tables");
    let validated = validate_p100_pmu_clock_tables(&tables).expect("P100 tables validate");
    for desc in all_groups() {
        if desc.oracle == OracleStatus::MissingLayout {
            // No VBIOS input layout exists for THERM 0x24/0x25; never invent one.
            assert_eq!(
                validated.group(desc.unit, desc.class),
                Err(Refusal::UnsupportedThermClass(desc.class))
            );
            println!(
                "P100 {:02x}/{:02x} {}: missing layout, validator refuses",
                desc.unit, desc.class, desc.name
            );
            continue;
        }
        assert_eq!(
            validated.group(desc.unit, desc.class).unwrap().class,
            desc.class
        );
        let mut buf = vec![0u8; desc.set.region as usize];
        let emitted = emit(desc.unit, desc.class, &mut |at, byte| {
            buf[at as usize] = byte;
        });
        match emitted {
            Ok(()) => {
                let start = desc.set.surface as usize;
                let stock = &surf[start..start + buf.len()];
                let diff = buf
                    .iter()
                    .zip(stock)
                    .filter(|(ours, stock)| ours != stock)
                    .count();
                println!(
                    "P100 {:02x}/{:02x} {}: emitted, differ {diff}",
                    desc.unit, desc.class, desc.name
                );
                assert_eq!(diff, 0, "{} differs from stock surface", desc.name);
            }
            Err(refusal) => {
                assert!(buf.iter().all(|&byte| byte == 0));
                println!(
                    "P100 {:02x}/{:02x} {}: refused ({:?}: {})",
                    desc.unit,
                    desc.class,
                    desc.name,
                    refusal,
                    refusal.reason()
                );
            }
        }
    }
}
