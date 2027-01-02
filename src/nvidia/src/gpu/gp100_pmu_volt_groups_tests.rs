extern crate std;

use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

use super::super::gp100_clock_tables::{DOMAIN_COUNT, FIXED, MASTER, SLAVE};
use super::super::gp100_vbios_tables::fixture::{table, Image, PERF, VIRT};
use super::super::gp100_vbios_tables::{Gp100Rom, Gp100Tables};
use super::super::gp100_voltage::DEVICE_TYPE_1;

const PROGRAM_BYTES: usize = 29;
const BLANK_PROGRAM: [u8; PROGRAM_BYTES] = [
    0, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0, 0, 0xff, 0, 0, 0xff, 0, 0, 0xff, 0, 0, 0xff,
    0xff, 0xff, 0xff,
];

// P100 HAL 1 domain shape (mirrors gp100_pmu_volt_therm_clk_tests fixture).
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

fn install_vfe_volt_equations(image: &mut Image) {
    // The P100 rail records name VFE equations up to 0x41 (65). Rebuild the
    // fixture VFE table with 66 equations, keeping the original equations
    // 0..4 and enabling the equations the real voltage tables reference.
    let old = perf_pointer(image, 0x20);
    let variables = image.rom[old + 7..old + 7 + 4 * 25].to_vec();
    let old_equations = image.rom[old + 7 + 4 * 25..old + 7 + 4 * 25 + 5 * 24].to_vec();
    let mut equations = vec![[0u8; 24]; 0x42];
    for equation in &mut equations {
        equation[1] = 0xff;
        equation[2] = 0xff;
    }
    for index in 0..4 {
        equations[index].copy_from_slice(&old_equations[index * 24..(index + 1) * 24]);
    }
    for index in [4u8, 5, 7, 9, 0x0a, 0x31, 0x41] {
        let equation = &mut equations[usize::from(index)];
        *equation = [0u8; 24];
        equation[0] = 4; // EQU_QUADRATIC_FXP, output type volt delta
        equation[1] = 0; // VAR_SENSED_FUSE
        equation[2] = 0xff;
        equation[0x17] = 1;
    }
    let mut vfe = vec![0x30, 7, 0x19, 4, 0x18, 0x42, 200];
    vfe.extend_from_slice(&variables);
    for equation in &equations {
        vfe.extend_from_slice(equation);
    }
    let at = image.put(&vfe);
    image.perf_pointer(0x20, at);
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

    let rail = |boot: u32, equations: [u8; 6], power: u8| {
        let mut row = [0xffu8; 11];
        row[..4].copy_from_slice(&boot.to_le_bytes());
        row[4] = equations[0];
        row[5] = equations[1];
        row[6] = equations[2];
        row[7] = power;
        row[8] = equations[3];
        row[9] = equations[4];
        row[10] = equations[5];
        row
    };
    let rails = table(
        &[0x10, 5, 11, 2, 1],
        &[
            &rail(800_000, [2, 0xff, 5, 4, 0x31, 0xff], 0),
            &rail(800_000, [7, 0xff, 0x0a, 9, 0x41, 0xff], 1),
        ],
    );
    let at = image.put(&rails);
    image.perf_pointer(0x68, at);

    let policy = table(&[0x10, 5, 9, 1, 0], &[&[2, 0, 1, 0, 1, 0x80, 0, 0, 0]]);
    let at = image.put(&policy);
    image.perf_pointer(0x70, at);
    install_vfe_volt_equations(image);
}

fn install_gpio(image: &mut Image) {
    let rows: [[u8; 5]; 7] = [
        [0, 0x04, 0, 0, 0x4f],
        [1, 0x05, 0, 0, 0x4f],
        [2, 0x06, 0, 0, 0x4f],
        [6, 0x1a, 0, 0, 0x4f],
        [7, 0x73, 0, 0, 0x4f],
        [10, 0x74, 0, 0, 0x4f],
        [27, 0x75, 0, 0, 0x4f],
    ];
    let refs: Vec<&[u8]> = rows.iter().map(|row| &row[..]).collect();
    let gpio = table(&[0x41, 6, 7, 5, 0, 0], &refs);
    let at = image.put(&gpio);
    image.gpio(at);
}

/// A hand-made P100-shaped image (no bytes from a real board) that
/// satisfies `validate_p100_pmu_clock_tables` on both controller strides.
pub(crate) fn full_p100_image(stride: u8) -> Image {
    full_p100_shape(stride, if stride == 34 { 0x10 } else { 0x12 })
}

pub(crate) fn full_p100_shape(stride: u8, base_header: u8) -> Image {
    let mut image = Image::new();
    super::super::gp100_perf_tables::tests::install(&mut image, base_header);
    // The PERF/PMGR VFE encoder's fixed fuse map names fuse ids 7 and 8 at
    // 0x214a8 and 0x214a0; point the fixture's VFIELD registers there so the
    // same image covers both the VOLT and PERF encoders.
    let read16 = |rom: &[u8], at: usize| usize::from(u16::from_le_bytes([rom[at], rom[at + 1]]));
    let registers = read16(&image.rom, VIRT + 2) + 3;
    image.rom[registers + 1..registers + 5].copy_from_slice(&0x0002_14a8u32.to_le_bytes());
    image.rom[registers + 13 + 1..registers + 13 + 5]
        .copy_from_slice(&0x0002_14a0u32.to_le_bytes());
    install_volt(&mut image);
    // The PERF/PMGR VFE serializer skips type-4 EQU_QUADRATIC_FXP equations,
    // so a MINMAX that branches on one would refuse; make the fixture's
    // equation 1 a normal quadratic so the same image covers both encoders.
    let vfe = perf_pointer(&image, 0x20);
    image.rom[vfe + 7 + 4 * 25 + 24] = 1;
    // No type-0 gaps in the leading equation run: the PERF/PMGR VFE encoder
    // refuses a sparse table. Keep every unimplemented equation as the
    // unsent QUADRATIC_FXP entry the encoder skips.
    for index in 4..0x42usize {
        let at = vfe + 7 + 4 * 25 + index * 24;
        image.rom[at..at + 24].fill(0);
        image.rom[at] = 4;
        image.rom[at + 1] = 0;
        image.rom[at + 2] = 0xff;
        image.rom[at + 0x17] = 1;
    }
    install_clock(&mut image, stride);
    install_gpio(&mut image);
    image
}

/// The production provenance token for a valid P100 fixture.
fn proven(tables: &Gp100Tables<'_>) -> LayoutProvenance {
    LayoutProvenance::p100(tables).expect("supported P100 shape")
}

fn parse(image: &Image) -> super::super::gp100_vbios_tables::Gp100Tables<'_> {
    let rom = Gp100Rom::new(&image.rom).expect("fixture BIT tokens");
    super::super::gp100_vbios_tables::Gp100Tables::from_rom(&rom)
        .expect("synthetic P100 shape parses")
}

fn parse_err(image: &Image) -> Option<super::super::gp100_vbios_tables::Error> {
    let rom = Gp100Rom::new(&image.rom).ok()?;
    super::super::gp100_vbios_tables::Gp100Tables::from_rom(&rom).err()
}

fn perf_pointer(image: &Image, slot: usize) -> usize {
    let at = PERF + slot;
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

const SENTINEL: u8 = 0xa5;

fn assert_unchanged(buf: &[u8]) {
    assert!(
        buf.iter().all(|&b| b == SENTINEL),
        "refusal must not write any byte"
    );
}

fn u16_at(buf: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([buf[off], buf[off + 1]])
}

fn u32_at(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

// ------------------------------------------------------------------ headers

#[test]
fn volt_device_header_golden_bytes() {
    for stride in [34u8, 42] {
        let image = full_p100_image(stride);
        let tables = parse(&image);
        assert_eq!(
            volt_device_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_DEVICE,
            })
        );
        let hdr = volt_device_header(&tables, proven(&tables)).expect("device header emits");
        // E32 prefix [A] plus the captured zero extension words [O]:
        // [0x01, 0xff, class, 0], slot span 2, flags 0, mask 0x3, zero tail.
        let mut expected = [0u8; VOLT_DEVICE_HEADER_BYTES];
        expected[0] = 0x01;
        expected[1] = 0xff;
        expected[2] = 0x13;
        expected[4..6].copy_from_slice(&2u16.to_le_bytes());
        expected[8..12].copy_from_slice(&0x3u32.to_le_bytes());
        assert_eq!(hdr, expected, "stride {stride}");
    }
}

#[test]
fn volt_rail_header_template_refuses_proven_emits_extension() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    assert_eq!(
        volt_rail_header(&tables, LayoutProvenance::TEMPLATE),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_RAIL,
        })
    );
    // The production proven token emits the captured extension bytes [O]:
    // HAL 1 at +0x0c
    // and the repeated mask at +0x10, over the proven E32 prefix.
    let hdr = volt_rail_header(&tables, proven(&tables)).expect("proven rail header");
    assert_eq!(&hdr[0..4], &[0x01, 0xff, 0x12, 0x00]);
    assert_eq!(u16_at(&hdr, 4), 2, "slot span");
    assert_eq!(u16_at(&hdr, 6), 0, "flags");
    assert_eq!(u32_at(&hdr, 8), 0x3, "occupancy mask");
    assert_eq!(hdr[0x0c], 1, "split-rail HAL byte");
    assert_eq!(u32_at(&hdr, 0x10), 0x3, "repeated mask");
    assert!(hdr[0x14..].iter().all(|&b| b == 0));
}

#[test]
fn volt_policy_header_refuses_template_and_emits_proven_bytes() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    assert_eq!(
        volt_policy_header(&tables, LayoutProvenance::TEMPLATE),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_POLICY,
        })
    );
    let hdr = volt_policy_header(&tables, proven(&tables)).expect("policy header");
    let mut expected = [0u8; VOLT_POLICY_HEADER_BYTES];
    expected[0] = 0x01;
    expected[1] = 0xff;
    expected[2] = 0x14;
    expected[4..6].copy_from_slice(&1u16.to_le_bytes());
    expected[8..12].copy_from_slice(&1u32.to_le_bytes());
    assert_eq!(hdr, expected);
}

// ------------------------------------------------------------------ PSV device

#[test]
fn psv_entry_proven_golden_offsets() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let sram = *tables
        .voltage
        .device_for_domain(DOMAIN_SRAM)
        .expect("SRAM PSV device");
    // TEMPLATE refuses and writes nothing.
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &sram, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_DEVICE,
        })
    );
    assert_unchanged(&out);

    // The production proven token writes the captured P100 PWM layout [O]:
    // super.type 3, source 5, hiOffset 0xffffffff.
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_psv_device_entry(&tables, &sram, proven(&tables), &mut out)
        .expect("PSV entry emits behind the proven token");
    assert_eq!(out[0x00], 0x03, "super.type 3 (PWM) [O]");
    assert_eq!(out[0x01], 0);
    assert_eq!(u32_at(&out, 0x04), 0);
    assert_eq!(u32_at(&out, 0x08), 128, "switchDelayUs = settle");
    assert_eq!(u32_at(&out, 0x0c), 300_000, "voltageMinUV passthrough");
    assert_eq!(u32_at(&out, 0x10), 1_300_000, "voltageMaxUV passthrough");
    assert_eq!(u32_at(&out, 0x14), 6_250, "voltStepUV sweep-derived [A]");
    assert_eq!(u16_at(&out, 0x18), 0, "override word 0");
    assert_eq!(u16_at(&out, 0x1a), 0, "override word 1");
    assert_eq!(u32_at(&out, 0x1c), 160, "rawPeriod = 108MHz/675kHz");
    assert_eq!(u32_at(&out, 0x20), 300_000, "voltageBaseUV passthrough");
    assert_eq!(u32_at(&out, 0x24), 1_000_000, "voltageOffsetScaleUV");
    assert_eq!(out[0x28], 0x05, "source THERM_VID_PWM_1 [O]");
    assert_eq!(out[0x2c], 0xff, "gpioPin INVALID [A]");
    assert_eq!(out[0x2d], 0, "gpioPin padding");
    assert_eq!(u32_at(&out, 0x30), 0xffff_ffff, "hiOffset INVALID [O]");
    assert_eq!(u32_at(&out, 0x34), 0, "sourceLo");
    assert_eq!(out[0x38], 0, "bTrigger");
    assert_eq!(u32_at(&out, 0x3c), 0, "reserved");
}

#[test]
fn psv_entry_refusals_write_nothing() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let sram = *tables
        .voltage
        .device_for_domain(DOMAIN_SRAM)
        .expect("SRAM PSV");

    // Negative scale: the GPIO-VID slope shape on a PSV record.
    let mut neg = sram;
    neg.scale_uv = -6_250;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &neg, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);

    // Zero frequency: no representable period.
    let mut zero_freq = sram;
    zero_freq.frequency_hz = 0;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert!(matches!(
        emit_psv_device_entry(&tables, &zero_freq, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind { .. })
    ));
    assert_unchanged(&out);

    // Wrong kind (type-1 GPIO-VID record through the PSV emitter).
    let logic = *tables
        .voltage
        .device_for_domain(DOMAIN_LOGIC)
        .expect("LOGIC device");
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &logic, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_LOGIC,
            kind: DEVICE_TYPE_1,
        })
    );
    assert_unchanged(&out);

    // Zero settle: the GV100 parser refuses switch_delay_us == 0.
    let mut zero_settle = sram;
    zero_settle.settle_time_us = 0;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &zero_settle, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);

    // Wrong slot: the PSV device is P100 slot 1 only.
    let mut wrong_slot = sram;
    wrong_slot.index = 0;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &wrong_slot, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);

    // Base voltage outside [min, max] (both sides).
    let mut low_base = sram;
    low_base.base_uv = sram.min_uv - 1;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &low_base, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);
    let mut high_base = sram;
    high_base.base_uv = sram.max_uv + 1;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &high_base, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);

    // A caller-built base above i32::MAX must refuse, not truncate.
    let mut huge_base = sram;
    huge_base.min_uv = 0;
    huge_base.max_uv = u32::MAX;
    huge_base.base_uv = 0x8000_0000;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_psv_device_entry(&tables, &huge_base, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);
}

#[test]
fn gpio_vid_entry_proven_matches_captured_layout() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let logic = *tables
        .voltage
        .device_for_domain(DOMAIN_LOGIC)
        .expect("LOGIC GPIO-VID device");
    assert_eq!(logic.kind, DEVICE_TYPE_1);
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_volt_device_entry(&tables, &logic, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_DEVICE,
        }),
        "GPIO-VID entry refuses under TEMPLATE"
    );
    assert_unchanged(&out);

    let mut out = [0u8; VOLT_DEVICE_ENTRY_BYTES];
    emit_volt_device_entry(&tables, &logic, proven(&tables), &mut out)
        .expect("GPIO-VID entry emits via dispatch behind the proven token");
    assert_eq!(out[0x00], 1, "kind = type-1 GPIO-VID");
    assert!(out[0x01..0x08].iter().all(|&b| b == 0));
    assert_eq!(u32_at(&out, 0x08), 128, "settle");
    assert_eq!(u32_at(&out, 0x0c), 487_500, "min");
    assert_eq!(u32_at(&out, 0x10), 1_200_000, "max");
    assert_eq!(u32_at(&out, 0x14), 6_250, "step magnitude |scale|");
    assert_eq!(u16_at(&out, 0x18), 0, "override word 0");
    assert_eq!(u16_at(&out, 0x1a), 0, "override word 1");
    assert_eq!(u32_at(&out, 0x1c), 1_200_000, "base");
    assert_eq!(u32_at(&out, 0x20), 0xffff_e796, "signed scale -6250");
    assert_eq!(
        &out[0x24..0x2c],
        &[0, 1, 2, 6, 7, 10, 27, 0xff],
        "resolved DCB GPIO VID lines + 0xff sentinel"
    );
    assert_eq!(out[0x2c], 0x7f, "VID mask");
    assert!(out[0x2d..].iter().all(|&b| b == 0));

    // The direct emitter produces the same entry.
    let mut direct = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_gpio_vid_device_entry(&tables, &logic, proven(&tables), &mut direct)
        .expect("direct GPIO-VID entry");
    assert_eq!(out, direct);

    // The PSV device through the dispatching emitter emits behind the proven token
    // and refuses under TEMPLATE.
    let sram = *tables
        .voltage
        .device_for_domain(DOMAIN_SRAM)
        .expect("SRAM PSV");
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_volt_device_entry(&tables, &sram, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_DEVICE,
        })
    );
    assert_unchanged(&out);
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_volt_device_entry(&tables, &sram, proven(&tables), &mut out)
        .expect("PSV emits via dispatch behind the proven token");
    assert_eq!(out[0x00], 0x03, "type written behind the proven token");
    assert_eq!(out[0x28], 0x05, "source written behind the proven token");
    assert_eq!(u32_at(&out, 0x24), 1_000_000, "PSV tail written");
}

#[test]
fn gpio_vid_entry_refusals_write_nothing() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let logic = *tables
        .voltage
        .device_for_domain(DOMAIN_LOGIC)
        .expect("LOGIC GPIO-VID device");
    let sram = *tables
        .voltage
        .device_for_domain(DOMAIN_SRAM)
        .expect("SRAM PSV");

    // Wrong kind through the GPIO-VID emitter.
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &sram, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);

    // Wrong domain.
    let mut bad = logic;
    bad.volt_domain = DOMAIN_SRAM;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &bad, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceDomain(DOMAIN_SRAM))
    );
    assert_unchanged(&out);

    // Wrong slot, zero settle, positive scale and out-of-bounds base.
    let mut wrong_slot = logic;
    wrong_slot.index = 1;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &wrong_slot, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_LOGIC,
            kind: DEVICE_TYPE_1,
        })
    );
    assert_unchanged(&out);
    let mut zero_settle = logic;
    zero_settle.settle_time_us = 0;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &zero_settle, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_LOGIC,
            kind: DEVICE_TYPE_1,
        })
    );
    assert_unchanged(&out);
    let mut positive_scale = logic;
    positive_scale.scale_uv = 6_250;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &positive_scale, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_LOGIC,
            kind: DEVICE_TYPE_1,
        })
    );
    assert_unchanged(&out);
    let mut low_base = logic;
    low_base.base_uv = logic.min_uv - 1;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &low_base, proven(&tables), &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_LOGIC,
            kind: DEVICE_TYPE_1,
        })
    );
    assert_unchanged(&out);

    // VID mask disagreement with the DCB GPIO mask.
    let mut bad_mask = logic;
    bad_mask.frequency_hz = 0x0a_003f;
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_gpio_vid_device_entry(&tables, &bad_mask, proven(&tables), &mut out),
        Err(Refusal::VoltVidMask {
            device: 0x3f,
            gpio: 0x7f,
        })
    );
    assert_unchanged(&out);
}

#[test]
fn device_entry_revalidates_tables_before_emitting() {
    // VID mask disagrees with the DCB GPIO mask: the validator refuses
    // before any byte is considered.
    let mut image = full_p100_image(42);
    let at = perf_pointer(&image, 0x6c) + 4 + 4;
    image.rom[at] = 0x3f;
    assert!(parse_err(&image).is_none(), "fixture still parses");
    let tables = parse(&image);
    let sram = tables.voltage.device_for_domain(DOMAIN_SRAM).unwrap();
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_volt_device_entry(&tables, sram, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::VoltVidMask {
            device: 0x3f,
            gpio: 0x7f,
        })
    );
    assert_unchanged(&out);

    // Six GPIO VID lines instead of seven.
    let mut image = full_p100_image(42);
    let gpio = gpio_pointer(&image);
    image.rom[gpio + 2] = 6;
    let at = perf_pointer(&image, 0x6c) + 4 + 4;
    image.rom[at] = 0x3f;
    let tables = parse(&image);
    let sram = tables.voltage.device_for_domain(DOMAIN_SRAM).unwrap();
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    assert_eq!(
        emit_volt_device_entry(&tables, sram, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::VoltGpioLines(6))
    );
    assert_unchanged(&out);
}

// ------------------------------------------------------------------ rail entry

#[test]
fn rail_entries_proven_match_captured_layout() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let rails = tables.voltage.rails();

    // TEMPLATE refuses both rails and writes nothing.
    for (rail, mask) in [(&rails[0], 0x1u32), (&rails[1], 0x2u32)] {
        let mut out = [SENTINEL; VOLT_RAIL_ENTRY_BYTES];
        assert_eq!(
            emit_volt_rail_entry(&tables, rail, mask, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_RAIL,
            })
        );
        assert_unchanged(&out);
    }

    // Rail 0 (LOGIC): parsed equations [rel 2, alt ff, ov 5, boot 4,
    // vmin 0x31, margin ff], power 0; captured layout values [O].
    let mut out = [0u8; VOLT_RAIL_ENTRY_BYTES];
    emit_volt_rail_entry(&tables, &rails[0], 0x1, proven(&tables), &mut out)
        .expect("LOGIC rail entry emits");
    assert_eq!(out[0x00], 0x02, "super.type VOLT_RAIL [A]");
    assert_eq!(u16_at(&out, 0x06), 2, "reliability");
    assert_eq!(u16_at(&out, 0x08), 0xffff, "alt reliability none");
    assert_eq!(u16_at(&out, 0x0a), 5, "over-voltage");
    assert_eq!(u16_at(&out, 0x0c), 0x31, "vmin");
    assert_eq!(u16_at(&out, 0x0e), 0xffff, "margin none");
    assert_eq!(out[0x10], 0, "leakage power index");
    assert_eq!(out[0x11], 0x00, "default device index");
    assert_eq!(out[0x12], 0xff, "IPC-Vmin invalid");
    assert_eq!(out[0x13], 0xff, "dynamic none");
    assert_eq!(u32_at(&out, 0x14), 0, "clkDomainsProgMask");
    assert_eq!(u32_at(&out, 0x18), 0x1, "voltDevMask caller-supplied");
    assert_eq!(
        u32_at(&out, 0x1c),
        0x137,
        "clkDomainsMask programmable mask"
    );
    assert!(out[0x20..0x38].iter().all(|&b| b == 0), "voltDeltaUV[6]");
    assert_eq!(u32_at(&out, 0x38), 0, "boot word captured zero");
    assert_eq!(out[0x3c], 0, "tail word captured zero");
    assert_eq!(out[0x3d], 0x01, "LOGIC domain byte (explicit mapping)");
    assert_eq!(out[0x3e], 0);
    assert_eq!(out[0x3f], 0);
    assert_eq!(u32_at(&out, 0x40), 0);
    assert_eq!(u32_at(&out, 0x44), 0xffff_0000, "3X mask A");
    assert_eq!(u32_at(&out, 0x48), 0x0000_ffff, "3X mask B");
    assert_eq!(u16_at(&out, 0x4c), 0, "adcDevIdx captured zero");
    assert_eq!(u16_at(&out, 0x4e), 0);

    // Rail 1 (SRAM): parsed equations [rel 7, alt ff, ov 0x0a, boot 9,
    // vmin 0x41, margin ff], power 1.
    let mut out = [0u8; VOLT_RAIL_ENTRY_BYTES];
    emit_volt_rail_entry(&tables, &rails[1], 0x2, proven(&tables), &mut out)
        .expect("SRAM rail entry emits behind the proven token");
    assert_eq!(out[0x00], 0x02, "super.type VOLT_RAIL [A]");
    assert_eq!(u16_at(&out, 0x06), 7);
    assert_eq!(u16_at(&out, 0x08), 0xffff);
    assert_eq!(u16_at(&out, 0x0a), 0x0a);
    assert_eq!(u16_at(&out, 0x0c), 0x41);
    assert_eq!(u16_at(&out, 0x0e), 0xffff);
    assert_eq!(out[0x10], 1, "leakage power index from rail record");
    assert_eq!(out[0x11], 1, "default device index");
    assert_eq!(u32_at(&out, 0x14), 0);
    assert_eq!(u32_at(&out, 0x18), 0x2);
    assert_eq!(u32_at(&out, 0x1c), 0x137);
    assert_eq!(u32_at(&out, 0x38), 0);
    assert_eq!(out[0x3c], 0);
    assert_eq!(out[0x3d], 0x02, "SRAM domain byte");
    assert_eq!(u32_at(&out, 0x44), 0xffff_0000);
    assert_eq!(u32_at(&out, 0x48), 0x0000_ffff);
    assert_eq!(u16_at(&out, 0x4c), 0);
}

#[test]
fn rail_domain_mapping_refuses_unmapped_domain() {
    assert_eq!(VoltDomain::from_vbios(0), Ok(VoltDomain::Logic));
    assert_eq!(VoltDomain::from_vbios(1), Ok(VoltDomain::Sram));
    assert_eq!(VoltDomain::Logic.pmu_byte(), 1);
    assert_eq!(VoltDomain::Sram.pmu_byte(), 2);
    assert_eq!(VoltDomain::from_vbios(2), Err(Refusal::VoltDeviceDomain(2)));
    assert_eq!(
        VoltDomain::from_vbios(0xff),
        Err(Refusal::VoltDeviceDomain(0xff))
    );

    // A caller-built rail with an out-of-range index refuses with nothing
    // written (it is not P100's LOGIC 0 / SRAM 1 rail index).
    let image = full_p100_image(42);
    let tables = parse(&image);
    let mut bad = tables.voltage.rails()[0];
    bad.index = 7;
    let mut out = [SENTINEL; VOLT_RAIL_ENTRY_BYTES];
    assert_eq!(
        emit_volt_rail_entry(&tables, &bad, 0x1, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::VoltRailIndex(7))
    );
    assert_unchanged(&out);
    assert!(!Refusal::VoltRailIndex(7).reason().is_empty());
}

#[test]
fn rail_entry_refuses_zero_or_disabled_device_mask_bits() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let rail = tables.voltage.rails()[0];
    // Validated P100 device slots are bits 0 and 1; 0 or any bit past them is refused.
    for mask in [0u32, 0x4, 0x8, 0x1_0000] {
        let mut out = [SENTINEL; VOLT_RAIL_ENTRY_BYTES];
        assert_eq!(
            emit_volt_rail_entry(&tables, &rail, mask, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::VoltRailDevMask(mask)),
            "mask {mask:#x}"
        );
        assert_unchanged(&out);
    }
    assert!(!Refusal::VoltRailDevMask(0).reason().is_empty());
}

// ------------------------------------------------------------------ policy

#[test]
fn policy_entry_proven_matches_captured_layout() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let policy = tables.voltage.policy;

    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &policy, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_POLICY,
        }),
        "split-rail multi-step policy refuses under TEMPLATE"
    );
    assert_unchanged(&out);

    let mut out = [0u8; VOLT_POLICY_ENTRY_BYTES];
    emit_volt_policy_entry(&tables, &policy, proven(&tables), &mut out)
        .expect("policy entry emits behind the proven token");
    let mut expected = [0u8; VOLT_POLICY_ENTRY_BYTES];
    expected[0x00] = 2;
    expected[0x06] = 0;
    expected[0x07] = 1;
    expected[0x08..0x0a].copy_from_slice(&0u16.to_le_bytes());
    expected[0x0a..0x0c].copy_from_slice(&1u16.to_le_bytes());
    expected[0x0c..0x10].copy_from_slice(&0u32.to_le_bytes());
    expected[0x10..0x14].copy_from_slice(&0u32.to_le_bytes());
    expected[0x14..0x16].copy_from_slice(&128u16.to_le_bytes());
    assert_eq!(out, expected);

    // Shape disagreements mirror the validator's policy refusals.
    let mut bad = policy;
    bad.master_domain = DOMAIN_SRAM;
    bad.slave_domain = DOMAIN_LOGIC;
    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &bad, proven(&tables), &mut out),
        Err(Refusal::VoltPolicyDomains {
            master: DOMAIN_SRAM,
            slave: DOMAIN_LOGIC,
        })
    );
    assert_unchanged(&out);

    let mut bad = policy;
    bad.delta_min_equation = 0xff;
    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &bad, proven(&tables), &mut out),
        Err(Refusal::VoltPolicyDelta)
    );
    assert_unchanged(&out);

    let mut bad = policy;
    bad.kind = 1;
    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &bad, proven(&tables), &mut out),
        Err(Refusal::VoltPolicyKind(1))
    );
    assert_unchanged(&out);
}

// ------------------------------------------------------------------ CLK

#[test]
fn clk_entry_payloads_refuse_geometry_only() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    for class in [0x01u8, 0x02, 0x03, 0x04, 0x05, 0x06] {
        assert_eq!(
            emit_clk_entry_refused(&tables, class, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class,
            }),
            "CLK class {class:#04x} payload stays unproven"
        );
    }
    // Unknown class bytes consult the CLK group table first, so they
    // refuse as UnknownGroup, not as an unproven encoder.
    assert_eq!(
        emit_clk_entry_refused(&tables, 0x7f, LayoutProvenance::TEMPLATE),
        Err(Refusal::UnknownGroup {
            unit: UNIT_CLK,
            class: 0x7f,
        })
    );
    assert_eq!(
        emit_clk_entry_refused(&tables, CLASS_VOLT_DEVICE, LayoutProvenance::TEMPLATE),
        Err(Refusal::UnknownGroup {
            unit: UNIT_CLK,
            class: CLASS_VOLT_DEVICE,
        })
    );
    // Geometry arithmetic stays the sibling module's proven claim.
    let desc = super::super::gp100_pmu_volt_therm_clk::group(UNIT_VOLT, CLASS_VOLT_DEVICE)
        .expect("VOLT_DEVICE descriptor");
    assert_eq!(
        desc.set.header + desc.set.entry * desc.set.slots,
        desc.set.region
    );
    assert_eq!(desc.set.region as usize, VOLT_DEVICE_REGION_BYTES);
    let desc = super::super::gp100_pmu_volt_therm_clk::group(UNIT_VOLT, CLASS_VOLT_RAIL)
        .expect("VOLT_RAIL descriptor");
    assert_eq!(desc.set.region as usize, VOLT_RAIL_REGION_BYTES);
    let desc = super::super::gp100_pmu_volt_therm_clk::group(UNIT_VOLT, CLASS_VOLT_POLICY)
        .expect("VOLT_POLICY descriptor");
    assert_eq!(desc.set.region as usize, VOLT_POLICY_REGION_BYTES);
}

#[test]
fn production_provenance_emits_both_p100_shapes_and_window_emitters_match() {
    for (stride, expected_shape) in [(34u8, P100Shape::Image41), (42u8, P100Shape::Image4d)] {
        let image = full_p100_image(stride);
        let tables = parse(&image);
        let provenance = LayoutProvenance::p100(&tables).expect("production token");
        assert_eq!(provenance.shape(), Some(expected_shape));
        assert_eq!(expected_shape.controller_stride(), stride);
        assert_eq!(
            expected_shape.base_clock_header(),
            if stride == 34 { 0x10 } else { 0x12 }
        );

        // The complete window emitters emit the same bytes as the
        // header/entry oracle helpers.
        let mut device = vec![0u8; VOLT_DEVICE_REGION_BYTES];
        emit_volt_device_window(&tables, provenance, &mut device).expect("device window");
        assert_eq!(device, encode_device_window(&tables));
        let mut rail = vec![0u8; VOLT_RAIL_REGION_BYTES];
        emit_volt_rail_window(&tables, provenance, &mut rail).expect("rail window");
        assert_eq!(rail, encode_rail_window(&tables));
        let mut policy = vec![0u8; VOLT_POLICY_REGION_BYTES];
        emit_volt_policy_window(&tables, provenance, &mut policy).expect("policy window");
        assert_eq!(policy, encode_policy_window(&tables));

        // TEMPLATE refuses every window and leaves its buffer untouched.
        let mut out = vec![SENTINEL; VOLT_DEVICE_REGION_BYTES];
        assert_eq!(
            emit_volt_device_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_DEVICE,
            })
        );
        assert_unchanged(&out);
        let mut out = vec![SENTINEL; VOLT_RAIL_REGION_BYTES];
        assert_eq!(
            emit_volt_rail_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_RAIL,
            })
        );
        assert_unchanged(&out);
        let mut out = vec![SENTINEL; VOLT_POLICY_REGION_BYTES];
        assert_eq!(
            emit_volt_policy_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_POLICY,
            })
        );
        assert_unchanged(&out);
    }
}

#[test]
fn production_provenance_refuses_unknown_shapes_and_shape_value_mismatches() {
    // A stride/header pair outside the two supported P100 images parses in
    // the generic tables but the production token refuses it.
    let image = full_p100_shape(34, 0x12);
    assert!(parse_err(&image).is_none());
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::UnprovenVbiosShape {
            stride: 34,
            base_header: 0x12,
        })
    );
    let mut out = vec![SENTINEL; VOLT_DEVICE_REGION_BYTES];
    assert_eq!(
        emit_volt_device_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_DEVICE,
        })
    );
    assert_unchanged(&out);

    // The policy settle word at record +5 is not checked by the generic
    // validator, so a differing value is refused by the proven shape check.
    let mut image = full_p100_image(42);
    let policy = perf_pointer(&image, 0x70);
    image.rom[policy + 5 + 5..policy + 5 + 7].copy_from_slice(&64u16.to_le_bytes());
    assert!(parse_err(&image).is_none());
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::VoltShapeMismatch)
    );

    // A different rail power equation is likewise outside the captured shape.
    let mut image = full_p100_image(42);
    let rails = perf_pointer(&image, 0x68);
    image.rom[rails + 5 + 7] = 2;
    assert!(parse_err(&image).is_none());
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::VoltShapeMismatch)
    );

    // A token minted for one shape is refused against the other shape's tables.
    let image_41 = full_p100_image(34);
    let tables_41 = parse(&image_41);
    let provenance_41 = LayoutProvenance::p100(&tables_41).unwrap();
    let image_4d = full_p100_image(42);
    let tables_4d = parse(&image_4d);
    let mut out = vec![SENTINEL; VOLT_DEVICE_REGION_BYTES];
    assert_eq!(
        emit_volt_device_window(&tables_4d, provenance_41, &mut out),
        Err(Refusal::VoltShapeMismatch)
    );
    assert_unchanged(&out);

    // Wrong output lengths refuse before any write.
    let mut short = vec![SENTINEL; VOLT_DEVICE_REGION_BYTES - 4];
    assert_eq!(
        emit_volt_device_window(&tables_41, provenance_41, &mut short),
        Err(Refusal::BufferLength {
            expected: VOLT_DEVICE_REGION_BYTES as u32,
            got: (VOLT_DEVICE_REGION_BYTES - 4) as u32,
        })
    );
    assert_unchanged(&short);
    assert!(!Refusal::VoltShapeMismatch.reason().is_empty());
    assert!(!Refusal::UnprovenVbiosShape {
        stride: 34,
        base_header: 0x12,
    }
    .reason()
    .is_empty());
    assert!(!Refusal::BufferLength {
        expected: 4,
        got: 2
    }
    .reason()
    .is_empty());
}

// ------------------------------------------------------------------ oracle

fn capture_window(dir: &std::path::Path, captured: &str, legacy: &str) -> Vec<u8> {
    let path = dir.join(captured);
    match std::fs::read(&path) {
        Ok(bytes) => bytes,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
            std::fs::read(dir.join(legacy)).expect("legacy capture window")
        }
        Err(err) => panic!("read {}: {err}", path.display()),
    }
}

fn assert_window_equal(name: &str, captured: &[u8], encoded: &[u8]) {
    assert_eq!(captured.len(), encoded.len(), "{name} window length");
    if let Some(at) = captured
        .iter()
        .zip(encoded)
        .position(|(left, right)| left != right)
    {
        panic!(
            "{name} window differs at +{at:#05x}: captured {:#04x}, encoder {:#04x}",
            captured[at], encoded[at]
        );
    }
}

fn encode_device_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let mut window = vec![0u8; VOLT_DEVICE_REGION_BYTES];
    let hdr = volt_device_header(tables, proven(tables)).expect("device header");
    window[..VOLT_DEVICE_HEADER_BYTES].copy_from_slice(&hdr);
    for device in tables.voltage.devices_iter() {
        let mut entry = [0u8; VOLT_DEVICE_ENTRY_BYTES];
        emit_volt_device_entry(tables, device, proven(tables), &mut entry).expect("device entry");
        let at = VOLT_DEVICE_HEADER_BYTES + usize::from(device.index) * VOLT_DEVICE_ENTRY_BYTES;
        window[at..at + VOLT_DEVICE_ENTRY_BYTES].copy_from_slice(&entry);
    }
    window
}

fn encode_rail_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let mut window = vec![0u8; VOLT_RAIL_REGION_BYTES];
    let hdr = volt_rail_header(tables, proven(tables)).expect("rail header");
    window[..VOLT_RAIL_HEADER_BYTES].copy_from_slice(&hdr);
    for rail in tables.voltage.rails() {
        let domain = match rail.index {
            0 => DOMAIN_LOGIC,
            1 => DOMAIN_SRAM,
            other => panic!("unexpected rail index {other}"),
        };
        let device = tables
            .voltage
            .device_for_domain(domain)
            .expect("rail voltage device");
        let dev_mask = 1u32 << device.index;
        let mut entry = [0u8; VOLT_RAIL_ENTRY_BYTES];
        emit_volt_rail_entry(tables, rail, dev_mask, proven(tables), &mut entry)
            .expect("rail entry");
        let at = VOLT_RAIL_HEADER_BYTES + usize::from(rail.index) * VOLT_RAIL_ENTRY_BYTES;
        window[at..at + VOLT_RAIL_ENTRY_BYTES].copy_from_slice(&entry);
    }
    window
}

fn encode_policy_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let mut window = vec![0u8; VOLT_POLICY_REGION_BYTES];
    let hdr = volt_policy_header(tables, proven(tables)).expect("policy header");
    window[..VOLT_POLICY_HEADER_BYTES].copy_from_slice(&hdr);
    let mut entry = [0u8; VOLT_POLICY_ENTRY_BYTES];
    emit_volt_policy_entry(tables, &tables.voltage.policy, proven(tables), &mut entry)
        .expect("policy entry");
    window[VOLT_POLICY_HEADER_BYTES..VOLT_POLICY_HEADER_BYTES + VOLT_POLICY_ENTRY_BYTES]
        .copy_from_slice(&entry);
    window
}

#[test]
fn oracle_capture_windows_match_encoders_byte_for_byte() {
    let Ok(dir) = std::env::var("NV_RS_P100_PM_CAPTURE_DIR")
        .or_else(|_| std::env::var("P100_PM_CAPTURE_DIR"))
    else {
        println!("skipped: NV_RS_P100_PM_CAPTURE_DIR not set (fail-closed, no oracle)");
        return;
    };
    let dir = std::path::Path::new(&dir);
    let dev = capture_window(dir, "volt_device_1e4b50_810.bin", "volt_device.bin");
    assert_eq!(dev.len(), VOLT_DEVICE_REGION_BYTES, "0x810");
    let rail = capture_window(dir, "volt_rail_1e5770_a20.bin", "volt_rail.bin");
    assert_eq!(rail.len(), VOLT_RAIL_REGION_BYTES, "0xa20");
    let policy = capture_window(dir, "volt_policy_1e5360_410.bin", "volt_policy.bin");
    assert_eq!(policy.len(), VOLT_POLICY_REGION_BYTES, "0x410");

    // Captured E32 headers and extensions.
    assert_eq!(&dev[..4], &[0x01, 0xff, 0x13, 0x00]);
    assert_eq!(u16_at(&dev, 4), 2, "device slot span");
    assert_eq!(u16_at(&dev, 6), 0, "device flags");
    assert_eq!(u32_at(&dev, 8), 0x3, "device mask");
    assert!(dev[0x0c..0x10].iter().all(|&b| b == 0));
    assert_eq!(&rail[..4], &[0x01, 0xff, 0x12, 0x00]);
    assert_eq!(u16_at(&rail, 4), 2, "rail slot span");
    assert_eq!(u16_at(&rail, 6), 0, "rail flags");
    assert_eq!(u32_at(&rail, 8), 0x3, "rail mask");
    assert_eq!(rail[0x0c], 1, "rail HAL byte");
    assert_eq!(u32_at(&rail, 0x10), 0x3, "rail repeated mask");
    assert!(rail[0x14..0x20].iter().all(|&b| b == 0));
    assert_eq!(&policy[..4], &[0x01, 0xff, 0x14, 0x00]);
    assert_eq!(u16_at(&policy, 4), 1, "policy slot span");
    assert_eq!(u16_at(&policy, 6), 0, "policy flags");
    assert_eq!(u32_at(&policy, 8), 0x1, "policy mask");
    assert_eq!(policy[0x0c], 0, "policy PERF-core index");
    assert!(policy[0x0d..0x10].iter().all(|&b| b == 0));

    // The fixture is the decoded P100 VBIOS shape; both controller strides
    // must encode the complete windows byte-for-byte.
    for stride in [34u8, 42] {
        let image = full_p100_image(stride);
        let tables = parse(&image);
        assert_window_equal("VOLT_DEVICE", &dev, &encode_device_window(&tables));
        assert_window_equal("VOLT_RAIL", &rail, &encode_rail_window(&tables));
        assert_window_equal("VOLT_POLICY", &policy, &encode_policy_window(&tables));
        println!(
            "oracle present: lengths 0x810/0xa20/0x410 ok; full window diff 0 (stride {stride})"
        );
    }
}
