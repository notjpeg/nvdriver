extern crate std;

use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

use super::super::gp100_clock_tables::{DOMAIN_COUNT, FIXED, MASTER, SLAVE};
use super::super::gp100_vbios_tables::fixture::{table, Image, PERF};
use super::super::gp100_vbios_tables::Gp100Rom;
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

/// A hand-made P100-shaped image (no bytes from a real board) that
/// satisfies `validate_p100_pmu_clock_tables` on both controller strides.
fn full_p100_image(stride: u8) -> Image {
    let mut image = Image::new();
    super::super::gp100_perf_tables::tests::install(&mut image, 0x10);
    install_volt(&mut image);
    install_clock(&mut image, stride);
    install_gpio(&mut image);
    image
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
        let hdr = volt_device_header(&tables).expect("device header emits");
        // E32 prefix [A]: [0x01, 0xff, class, 0], slot span 2, flags 0
        // ([U] for P100, predicted 0 [I]), occupancy mask 0x3, then zero
        // padding to 0x10.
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
    // The private proven token (reachable here because tests are a child
    // module) emits the GV100-proven extension bytes [A]: HAL 1 at +0x0c
    // and the repeated mask at +0x10, over the proven E32 prefix.
    let hdr = volt_rail_header(&tables, LayoutProvenance::PROVEN).expect("proven rail header");
    assert_eq!(&hdr[0..4], &[0x01, 0xff, 0x12, 0x00]);
    assert_eq!(u16_at(&hdr, 4), 2, "slot span");
    assert_eq!(u16_at(&hdr, 6), 0, "flags");
    assert_eq!(u32_at(&hdr, 8), 0x3, "occupancy mask");
    assert_eq!(hdr[0x0c], 1, "split-rail HAL byte");
    assert_eq!(u32_at(&hdr, 0x10), 0x3, "repeated mask");
    assert!(hdr[0x14..].iter().all(|&b| b == 0));
}

#[test]
fn volt_policy_header_refuses_unproven_word() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    assert_eq!(
        volt_policy_header(&tables),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_POLICY,
        })
    );
}

// ------------------------------------------------------------------ PSV device

#[test]
fn psv_entry_passthrough_golden_offsets() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let sram = *tables
        .voltage
        .device_for_domain(DOMAIN_SRAM)
        .expect("SRAM PSV device");
    // TEMPLATE: proven offsets only; the P100-unproven type code at +0x00,
    // source at +0x28 and hiOffset at +0x30 stay zero.
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_psv_device_entry(&tables, &sram, LayoutProvenance::TEMPLATE, &mut out)
        .expect("PSV entry emits behind TEMPLATE");
    assert_eq!(out[0x00], 0, "super.type [U] stays zero under TEMPLATE");
    assert_eq!(u32_at(&out, 0x08), 128, "switchDelayUs = settle [I]");
    assert_eq!(u32_at(&out, 0x0c), 300_000, "voltageMinUV passthrough");
    assert_eq!(u32_at(&out, 0x10), 1_300_000, "voltageMaxUV passthrough");
    assert_eq!(u32_at(&out, 0x14), 6_250, "voltStepUV sweep-derived [A]");
    assert_eq!(u32_at(&out, 0x1c), 160, "rawPeriod = 108MHz/675kHz");
    assert_eq!(u32_at(&out, 0x20), 300_000, "voltageBaseUV passthrough");
    assert_eq!(u32_at(&out, 0x24), 1_000_000, "voltageOffsetScaleUV");
    assert_eq!(out[0x28], 0, "source [U] stays zero under TEMPLATE");
    assert_eq!(out[0x2c], 0xff, "gpioPin INVALID [A]");
    assert_eq!(
        u32_at(&out, 0x30),
        0,
        "hiOffset [U] stays zero under TEMPLATE"
    );
    assert_eq!(u32_at(&out, 0x34), 0, "sourceLo");
    assert_eq!(out[0x38], 0, "bTrigger");
    // Unproven bytes stay zero: type echo +0x01, switch-delay source word
    // +0x04, overrides +0x18/+0x1a, reserved +0x3c.
    assert_eq!(out[0x01], 0);
    assert_eq!(u32_at(&out, 0x04), 0);
    assert_eq!(u16_at(&out, 0x18), 0);
    assert_eq!(u16_at(&out, 0x1a), 0);
    assert_eq!(u32_at(&out, 0x3c), 0);

    // PROVEN: the private token writes the GV100-proven writer values for
    // the P100-unproven words; the proven offsets are unchanged.
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_psv_device_entry(&tables, &sram, LayoutProvenance::PROVEN, &mut out)
        .expect("PSV entry emits behind PROVEN");
    assert_eq!(out[0x00], 0x03, "super.type PWM [A] under PROVEN");
    assert_eq!(out[0x28], 0x05, "source THERM_VID_PWM_1 [I] under PROVEN");
    assert_eq!(
        u32_at(&out, 0x30),
        0xffff_ffff,
        "hiOffset INVALID [A] under PROVEN"
    );
    assert_eq!(u32_at(&out, 0x14), 6_250, "voltStepUV unchanged");
    assert_eq!(u32_at(&out, 0x1c), 160, "rawPeriod unchanged");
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
        emit_psv_device_entry(&tables, &neg, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &zero_freq, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &logic, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &zero_settle, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &wrong_slot, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &low_base, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &high_base, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_psv_device_entry(&tables, &huge_base, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::VoltDeviceKind {
            domain: DOMAIN_SRAM,
            kind: DEVICE_PSV,
        })
    );
    assert_unchanged(&out);
}

#[test]
fn gpio_vid_entry_refuses_unproven_and_writes_nothing() {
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
        "GPIO-VID tail is [U] and must stay refused"
    );
    assert_unchanged(&out);
    // The PSV device through the dispatching emitter emits.
    let sram = *tables
        .voltage
        .device_for_domain(DOMAIN_SRAM)
        .expect("SRAM PSV");
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_volt_device_entry(&tables, &sram, LayoutProvenance::TEMPLATE, &mut out)
        .expect("PSV emits via dispatch");
    assert_eq!(out[0x00], 0, "P100-unproven type stays zero under TEMPLATE");
    assert_eq!(u32_at(&out, 0x24), 1_000_000, "PSV tail written");
    let mut out = [SENTINEL; VOLT_DEVICE_ENTRY_BYTES];
    emit_volt_device_entry(&tables, &sram, LayoutProvenance::PROVEN, &mut out)
        .expect("PSV emits via dispatch behind PROVEN");
    assert_eq!(out[0x00], 0x03, "type written behind PROVEN");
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
fn rail_entries_boot_equations_and_domain_mapping() {
    let image = full_p100_image(42);
    let tables = parse(&image);
    let rails = tables.voltage.rails();

    // Rail 0 (LOGIC): fixture equations [rel 0, alt ff, ov 1, pwr 0,
    // boot 0, vmin 1, margin ff] -> ff maps to 0xffff, domain LOGIC=1.
    let mut out = [SENTINEL; VOLT_RAIL_ENTRY_BYTES];
    emit_volt_rail_entry(
        &tables,
        &rails[0],
        0x1,
        LayoutProvenance::TEMPLATE,
        &mut out,
    )
    .expect("LOGIC rail core emits");
    assert_eq!(out[0x00], 0x02, "super.type VOLT_RAIL [A]");
    assert_eq!(u16_at(&out, 0x06), 0, "reliability");
    assert_eq!(u16_at(&out, 0x08), 0xffff, "alt reliability none");
    assert_eq!(u16_at(&out, 0x0a), 1, "over-voltage");
    assert_eq!(u16_at(&out, 0x0c), 1, "vmin");
    assert_eq!(u16_at(&out, 0x0e), 0xffff, "margin none");
    assert_eq!(out[0x10], 0, "leakage power index");
    assert_eq!(out[0x11], 0x00, "default device index");
    assert_eq!(out[0x12], 0xff, "IPC-Vmin invalid");
    assert_eq!(out[0x13], 0xff, "dynamic none");
    assert_eq!(u32_at(&out, 0x14), 0, "clkDomainsProgMask");
    assert_eq!(u32_at(&out, 0x18), 0x1, "voltDevMask caller-supplied");
    assert_eq!(u32_at(&out, 0x1c), 0, "clkDomainsMask");
    assert_eq!(u32_at(&out, 0x38), 800_000, "bootVoltageUV");
    assert_eq!(out[0x3c], 0x01, "LOGIC domain byte (explicit mapping)");
    assert_eq!(out[0x3d], 0x00);
    assert_eq!(u16_at(&out, 0x4c), 0xffff, "adcDevIdx invalid");
    assert!(out[0x20..0x38].iter().all(|&b| b == 0), "voltDeltaUV[6]");

    // Rail 1 (SRAM): its mask bits, domain/devIdx and 3X/adcDevIdx words
    // are [U] for P100, so TEMPLATE refuses and writes nothing.
    let mut out = [SENTINEL; VOLT_RAIL_ENTRY_BYTES];
    assert_eq!(
        emit_volt_rail_entry(
            &tables,
            &rails[1],
            0x2,
            LayoutProvenance::TEMPLATE,
            &mut out,
        ),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_RAIL,
        }),
        "SRAM rail entry is [U] and must refuse under TEMPLATE"
    );
    assert_unchanged(&out);

    // Only the private proven token emits the SRAM rail entry.
    let mut out = [SENTINEL; VOLT_RAIL_ENTRY_BYTES];
    emit_volt_rail_entry(&tables, &rails[1], 0x2, LayoutProvenance::PROVEN, &mut out)
        .expect("SRAM rail entry emits behind PROVEN");
    assert_eq!(out[0x00], 0x02, "super.type VOLT_RAIL [A]");
    assert_eq!(u16_at(&out, 0x06), 2);
    assert_eq!(u16_at(&out, 0x08), 0xffff);
    assert_eq!(u16_at(&out, 0x0a), 3);
    assert_eq!(out[0x10], 1, "leakage power index from rail record");
    assert_eq!(u32_at(&out, 0x18), 0x2);
    assert_eq!(u32_at(&out, 0x38), 800_000);
    assert_eq!(out[0x3c], 0x02, "SRAM domain byte");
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
fn policy_entry_refuses_unproven_and_writes_nothing() {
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
        "split-rail multi-step policy is [U] and must stay refused"
    );
    assert_unchanged(&out);

    // Even the private proven token does not unlock the multi-step entry:
    // its field order is [U], not merely template-grade.
    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &policy, LayoutProvenance::PROVEN, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_VOLT,
            class: CLASS_VOLT_POLICY,
        })
    );
    assert_unchanged(&out);

    // Shape disagreements mirror the validator's policy refusals.
    let mut bad = policy;
    bad.master_domain = DOMAIN_SRAM;
    bad.slave_domain = DOMAIN_LOGIC;
    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &bad, LayoutProvenance::TEMPLATE, &mut out),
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
        emit_volt_policy_entry(&tables, &bad, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::VoltPolicyDelta)
    );
    assert_unchanged(&out);

    let mut bad = policy;
    bad.kind = 1;
    let mut out = [SENTINEL; VOLT_POLICY_ENTRY_BYTES];
    assert_eq!(
        emit_volt_policy_entry(&tables, &bad, LayoutProvenance::TEMPLATE, &mut out),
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

// ------------------------------------------------------------------ oracle

#[test]
fn oracle_harness_fails_closed_when_capture_absent() {
    let Ok(dir) = std::env::var("NV_RS_P100_PM_CAPTURE_DIR")
        .or_else(|_| std::env::var("P100_PM_CAPTURE_DIR"))
    else {
        println!("skipped: NV_RS_P100_PM_CAPTURE_DIR not set (fail-closed, no oracle)");
        return;
    };
    // Present: load the three VOLT windows and assert exact lengths. On
    // both controller strides diff the device header, the proven rail
    // header, the PSV device entry and the LOGIC rail entry. Refused
    // groups must leave the caller's buffer untouched. Any short/missing
    // window fails.
    let long = std::path::Path::new(&dir);
    let dev = std::fs::read(long.join("volt_device.bin")).expect("volt_device window");
    assert_eq!(dev.len(), VOLT_DEVICE_REGION_BYTES, "0x810");
    let rail = std::fs::read(long.join("volt_rail.bin")).expect("volt_rail window");
    assert_eq!(rail.len(), VOLT_RAIL_REGION_BYTES, "0xa20");
    let policy = std::fs::read(long.join("volt_policy.bin")).expect("volt_policy window");
    assert_eq!(policy.len(), VOLT_POLICY_REGION_BYTES, "0x410");

    for stride in [34u8, 42] {
        let image = full_p100_image(stride);
        let tables = parse(&image);

        // Header diff first (count/mask/+6 byte), then entries.
        let hdr = volt_device_header(&tables).expect("device header");
        assert_eq!(
            &dev[..hdr.len()],
            &hdr[..],
            "VOLT_DEVICE header differs (stride {stride})"
        );
        let hdr = volt_rail_header(&tables, LayoutProvenance::PROVEN).expect("proven rail header");
        assert_eq!(
            &rail[..hdr.len()],
            &hdr[..],
            "VOLT_RAIL header differs (stride {stride})"
        );
        assert_eq!(
            volt_policy_header(&tables),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_VOLT,
                class: CLASS_VOLT_POLICY,
            })
        );

        // PSV device is slot 1: header + one entry. A stock capture holds
        // the full entry, so diff it behind the proven token.
        let psv = *tables
            .voltage
            .device_for_domain(DOMAIN_SRAM)
            .expect("SRAM PSV device");
        let mut psv_buf = [0u8; VOLT_DEVICE_ENTRY_BYTES];
        emit_psv_device_entry(&tables, &psv, LayoutProvenance::PROVEN, &mut psv_buf)
            .expect("PSV entry");
        let psv_at = VOLT_DEVICE_HEADER_BYTES + VOLT_DEVICE_ENTRY_BYTES;
        assert_eq!(
            &dev[psv_at..psv_at + VOLT_DEVICE_ENTRY_BYTES],
            &psv_buf[..],
            "PSV entry differs (stride {stride})"
        );

        // LOGIC rail is rail 0: header + no entry offset.
        let rails = tables.voltage.rails();
        let mut rail_buf = [0u8; VOLT_RAIL_ENTRY_BYTES];
        emit_volt_rail_entry(
            &tables,
            &rails[0],
            0x1,
            LayoutProvenance::TEMPLATE,
            &mut rail_buf,
        )
        .expect("LOGIC rail entry");
        assert_eq!(
            &rail[VOLT_RAIL_HEADER_BYTES..VOLT_RAIL_HEADER_BYTES + VOLT_RAIL_ENTRY_BYTES],
            &rail_buf[..],
            "LOGIC rail entry differs (stride {stride})"
        );
        println!(
            "oracle present: lengths 0x810/0xa20/0x410 ok; header + PSV/LOGIC rail entry diff 0 (stride {stride})"
        );
    }
}
