extern crate std;

use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

use super::super::gp100_clock_tables::{DOMAIN_COUNT, MASTER, SLAVE};
use super::super::gp100_pmu_volt_groups::tests::{full_p100_image, full_p100_shape};
use super::super::gp100_vbios_tables::fixture::{table, Image, CLOCK, PERF};
use super::super::gp100_vbios_tables::{Gp100Rom, Gp100Tables};

const PROGRAM_BYTES: usize = 29;
const BLANK_VF: [u8; 4] = [0xff, 0xff, 0xff, 0xff];
const FLL_RESERVED: [u8; 8] = [32, 161, 7, 0, 46, 0, 0, 0];

fn program(
    flags: u8,
    max_mhz: u16,
    param0: u8,
    reserved: [u8; 8],
    slaves: &[(u8, u16)],
    vf: [u8; 4],
) -> [u8; PROGRAM_BYTES] {
    let mut row = [0u8; PROGRAM_BYTES];
    row[0] = flags;
    row[1..3].copy_from_slice(&max_mhz.to_le_bytes());
    row[3] = param0;
    row[5..13].copy_from_slice(&reserved);
    for n in 0..4 {
        row[13 + 3 * n] = 0xff;
    }
    for (n, (domain, param)) in slaves.iter().enumerate() {
        row[13 + 3 * n] = *domain;
        row[14 + 3 * n..16 + 3 * n].copy_from_slice(&param.to_le_bytes());
    }
    row[25..29].copy_from_slice(&vf);
    row
}

fn extend_vfe(image: &mut Image, ne: u8) {
    let old = u32_at(&image.rom, PERF + 0x20) as usize;
    let nv = image.rom[old + 3];
    let old_ne = image.rom[old + 5];
    let variable_end = old + 7 + 0x19 * usize::from(nv);
    let old_equations = image.rom[variable_end..variable_end + 24 * usize::from(old_ne)].to_vec();
    let variables = image.rom[old + 7..variable_end].to_vec();
    let mut vfe = vec![0x30, 7, 0x19, nv, 0x18, ne, 200];
    vfe.extend_from_slice(&variables);
    for index in 0..usize::from(ne) {
        if index < usize::from(old_ne) {
            vfe.extend_from_slice(&old_equations[index * 24..(index + 1) * 24]);
        } else {
            let mut equation = [0u8; 24];
            equation[0] = 4; // EQU_QUADRATIC_FXP (enabled)
            equation[1] = 0; // VAR_SENSED_FUSE
            equation[2] = 0xff;
            equation[0x17] = 1;
            vfe.extend_from_slice(&equation);
        }
    }
    let at = image.put(&vfe);
    image.perf_pointer(0x20, at);
}

fn controller_row(stride: u8, domain: u8, id: u8) -> Vec<u8> {
    let mut row = vec![0u8; usize::from(stride)];
    row[..6].copy_from_slice(&[1, domain, id, 1, 0, 1]);
    let params: [u32; 7] = if stride == 42 {
        [1_011_712, 0, 0, (-18_750i32) as u32, 18_750, 26, 0]
    } else {
        [1_011_712, 0, 0, (-100_000i32) as u32, 100_000, 26, 0]
    };
    for (n, &param) in params.iter().enumerate() {
        put_u32(&mut row, 6 + 4 * n, param);
    }
    if stride == 42 {
        row[34..42].copy_from_slice(&[0xff, 0, 0, 0, 0xff, 0, 0, 0]);
    }
    row
}

/// Replace the fixture's clock tables with the P100 field values decoded
/// from the 4D capture/table analysis, without embedding raw ROM bytes.
fn install_clk_tables(image: &mut Image, stride: u8) {
    let domains: [[u8; 9]; DOMAIN_COUNT] = [
        [MASTER, 4, 4, 0, 0, 0, 0, 0x11, 0],
        [SLAVE, 9, 9, 0, 0, 0, 0, 0x22, 0],
        [SLAVE, 10, 10, 0, 0, 0, 0, 0x33, 0],
        [
            super::super::gp100_clock_tables::FIXED,
            0xff,
            0xff,
            0xcb,
            0x02,
            0,
            0,
            0xff,
            0,
        ],
        [SLAVE, 11, 11, 0, 0, 0, 0, 0x55, 0],
        [SLAVE, 5, 8, 8, 0, 0, 0, 0x66, 0],
        [
            super::super::gp100_clock_tables::FIXED,
            0xff,
            0xff,
            0x58,
            0x02,
            0,
            0,
            0xff,
            0,
        ],
        [
            super::super::gp100_clock_tables::FIXED,
            0xff,
            0xff,
            0x1c,
            0x02,
            0,
            0,
            0xff,
            0,
        ],
        [MASTER, 0, 3, 0, 0, 0, 0, 0x77, 0],
        [
            super::super::gp100_clock_tables::FIXED,
            0xff,
            0xff,
            0x03,
            0,
            0,
            0,
            0x06,
            0,
        ],
    ];
    let refs: Vec<&[u8]> = domains.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 7, 9, 10, 1, 0xe8, 0x03], &refs));
    image.clock_pointer(0x08, at);

    let programs: Vec<[u8; PROGRAM_BYTES]> = vec![
        program(0x11, 405, 0xff, [0; 8], &[(5, 810)], [45, 0xff, 61, 0xff]),
        program(0x11, 648, 0xff, [0; 8], &[(5, 1080)], [49, 0xff, 65, 0xff]),
        program(0x11, 810, 0xff, [0; 8], &[(5, 1296)], [53, 0xff, 69, 0xff]),
        program(0x01, 1080, 13, [0; 8], &[(5, 1296)], [57, 0xff, 73, 0xff]),
        program(
            0xa0,
            3822,
            0xff,
            FLL_RESERVED,
            &[(1, 99), (2, 97), (4, 90)],
            [15, 77, 21, 77],
        ),
        program(0x12, 810, 0xff, [0; 8], &[], BLANK_VF),
        program(0x12, 1080, 0xff, [0; 8], &[], BLANK_VF),
        program(0x12, 1296, 0xff, [0; 8], &[], BLANK_VF),
        program(0x12, 1296, 0xff, [0; 8], &[], BLANK_VF),
        program(0x22, 3771, 0xff, FLL_RESERVED, &[], BLANK_VF),
        program(0x22, 3695, 0xff, FLL_RESERVED, &[], BLANK_VF),
        program(0x22, 3417, 0xff, FLL_RESERVED, &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
        program(0, 0, 0xff, [0; 8], &[], BLANK_VF),
    ];
    let refs: Vec<&[u8]> = programs.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 8, 13, 30, 3, 4, 2, 2], &refs));
    image.clock_pointer(0x0c, at);

    let fll_row = |domain: u8, id: u8, vin_logic: u8, vin_sram: u8, ctrl: u8, params: u8| {
        [
            1, domain, id, 0x28, 0, vin_logic, vin_sram, params, 0, 14, ctrl, 0x95, 0x01, 0x2a,
            0x03,
        ]
    };
    let flls = [
        fll_row(0, 3, 0, 6, 0, 0x10),
        fll_row(0, 4, 1, 6, 1, 0x10),
        fll_row(0, 5, 2, 6, 2, 0x10),
        fll_row(0, 6, 3, 6, 3, 0x10),
        fll_row(0, 7, 4, 6, 4, 0x10),
        fll_row(0, 8, 5, 6, 5, 0x10),
        fll_row(2, 1, 7, 6, 6, 0x30),
        fll_row(1, 2, 7, 6, 7, 0x30),
        fll_row(4, 0, 7, 6, 8, 0x30),
    ];
    let refs: Vec<&[u8]> = flls.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, 15, 9, 0x40, 0x04], &refs));
    image.clock_pointer(0x10, at);

    let vins: [[u8; 3]; 8] = [
        [1, 0, 3],
        [1, 0, 4],
        [1, 0, 5],
        [1, 0, 6],
        [1, 0, 7],
        [1, 0, 8],
        [1, 1, 10],
        [1, 0, 0],
    ];
    let refs: Vec<&[u8]> = vins.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 9, 3, 8, 0x0a, 0, 0x24, 0x40, 0x06], &refs));
    image.clock_pointer(0x14, at);

    let controllers = [
        controller_row(stride, 0, 3),
        controller_row(stride, 0, 4),
        controller_row(stride, 0, 5),
        controller_row(stride, 0, 6),
        controller_row(stride, 0, 7),
        controller_row(stride, 0, 8),
        controller_row(stride, 2, 1),
        controller_row(stride, 1, 2),
        controller_row(stride, 4, 0),
    ];
    let refs: Vec<&[u8]> = controllers.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 6, stride, 9, 0x64, 0], &refs));
    image.clock_pointer(0x18, at);
}

/// A synthetic P100 image with the captured clock-table shape and values
/// for both supported controller strides (no vendor bytes embedded).
pub(crate) fn clk_image(stride: u8) -> Image {
    let mut image = full_p100_image(stride);
    extend_vfe(&mut image, 0x60);
    install_clk_tables(&mut image, stride);
    super::super::gp100_pmu_therm_groups::tests::install_thermal(&mut image);
    image
}

fn parse(image: &Image) -> Gp100Tables<'_> {
    let rom = Gp100Rom::new(&image.rom).expect("fixture BIT tokens");
    Gp100Tables::from_rom(&rom).expect("synthetic P100 shape parses")
}

fn synthetic_calibration() -> [AdcCalibration; CLK_ADC_VIN_COUNT] {
    let ids = [3u8, 4, 5, 6, 7, 8, 10, 0];
    std::array::from_fn(|index| AdcCalibration {
        device_id: ids[index],
        word_18: 0x1000 + index as u32,
        word_1c: 0x20_0000 + index as u32 * 0x111,
    })
}

fn u32_at(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

fn put_u32(bytes: &mut [u8], at: usize, value: u32) {
    bytes[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn u16_at(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

fn clock_pointer(image: &Image, slot: usize) -> usize {
    u32_at(&image.rom, CLOCK + slot) as usize
}

const SENTINEL: u8 = 0xa5;

fn assert_unchanged(buf: &[u8]) {
    assert!(
        buf.iter().all(|&b| b == SENTINEL),
        "refusal must not write any byte"
    );
}

// ------------------------------------------------------------------ headers

#[test]
fn clk_headers_match_captured_layout_on_both_shapes() {
    for (stride, expected_shape) in [(34u8, P100Shape::Image41), (42u8, P100Shape::Image4d)] {
        let image = clk_image(stride);
        let tables = parse(&image);
        assert_eq!(
            LayoutProvenance::p100(&tables)
                .expect("production token")
                .shape(),
            Some(expected_shape)
        );
        let provenance = LayoutProvenance::p100(&tables).unwrap();

        // TEMPLATE refuses every header.
        assert_eq!(
            clk_domain_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_DOMAIN,
            })
        );
        assert_eq!(
            clk_prog_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_PROG,
            })
        );
        assert_eq!(
            clk_adc_vin_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_ADC_VIN,
            })
        );
        assert_eq!(
            clk_nafll_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_NAFLL,
            })
        );
        assert_eq!(
            clk_vf_point_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_VF_POINT,
            })
        );
        assert_eq!(
            clk_freq_control_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_FREQ_CONTROL,
            })
        );

        // DOMAIN header.
        let hdr = clk_domain_header(&tables, provenance).expect("domain header");
        assert_eq!(&hdr[..4], &[0x01, 0xff, 0x01, 0x00]);
        assert_eq!(u16_at(&hdr, 4), 10, "domain slot span");
        assert_eq!(u16_at(&hdr, 6), 0, "domain flags");
        assert_eq!(u32_at(&hdr, 8), 0x3ff, "domain mask");
        assert_eq!(u32_at(&hdr, 0x0c), 0x137, "programmable mask");
        assert_eq!(u16_at(&hdr, 0x14), 1000, "domain sampling ms");
        assert_eq!(u16_at(&hdr, 0x1a), 0xffff);
        assert_eq!(hdr[0x1c], 0x31);
        assert_eq!((hdr[0x1f], hdr[0x20], hdr[0x24]), (1, 1, 2));
        assert_eq!(
            &hdr[0x50..0x60],
            &[0, 3, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255]
        );
        assert!(hdr[0x25..0x50].iter().all(|&b| b == 0));
        assert!(hdr[0x60..].iter().all(|&b| b == 0));

        // PROG header.
        let hdr = clk_prog_header(&tables, provenance).expect("prog header");
        assert_eq!(&hdr[..4], &[0x02, 0xff, 0x02, 0x00]);
        assert_eq!(u16_at(&hdr, 4), 30);
        assert_eq!(u16_at(&hdr, 6), 0);
        assert_eq!(u32_at(&hdr, 8), 0x3fff_ffff);
        assert_eq!((hdr[0x28], hdr[0x29]), (4, 2));
        assert!(hdr[0x0c..0x28].iter().all(|&b| b == 0));
        assert!(hdr[0x2a..].iter().all(|&b| b == 0));

        // ADC/VIN header.
        let hdr = clk_adc_vin_header(&tables, provenance).expect("adc header");
        assert_eq!(&hdr[..4], &[0x01, 0x03, 0x03, 0x00]);
        assert_eq!(u16_at(&hdr, 4), 8);
        assert_eq!(u16_at(&hdr, 6), 0);
        assert_eq!(u32_at(&hdr, 8), 0xff);
        assert_eq!((hdr[0x0c], hdr[0x0d]), (1, 1));
        assert_eq!(u32_at(&hdr, 0x10), 0xff);
        assert!(hdr[0x0e..0x10].iter().all(|&b| b == 0));
        assert!(hdr[0x14..].iter().all(|&b| b == 0));

        // NAFLL header.
        let hdr = clk_nafll_header(&tables, provenance).expect("nafll header");
        assert_eq!(&hdr[..4], &[0x01, 0x01, 0x04, 0x00]);
        assert_eq!(u16_at(&hdr, 4), 9);
        assert_eq!(u16_at(&hdr, 6), 0);
        assert_eq!(u32_at(&hdr, 8), 0x1ff);
        assert_eq!(u32_at(&hdr, 0x0c), 0x1ff);
        assert_eq!(u32_at(&hdr, 0x10), 10_000);
        assert_eq!(u32_at(&hdr, 0x14), 450_000);
        assert_eq!(u16_at(&hdr, 0x18), 80);
        assert_eq!(u16_at(&hdr, 0x1a), 1088);
        assert_eq!(u32_at(&hdr, 0x1c), 0x1ff);
        assert_eq!(u32_at(&hdr, 0x20), 0x1c0);
        assert!(hdr[0x24..].iter().all(|&b| b == 0));

        // VF_POINT header with extended occupancy bytes.
        let hdr = clk_vf_point_header(&tables, provenance).expect("vf header");
        assert_eq!(&hdr[..4], &[0x05, 0xff, 0x05, 0x00]);
        assert_eq!(u16_at(&hdr, 4), 168);
        assert_eq!(u16_at(&hdr, 6), 0);
        assert!(hdr[0x08..0x1d].iter().all(|&b| b == 0xff));
        assert_eq!(hdr[0x1d], 0);
        assert!(hdr[0x1e..].iter().all(|&b| b == 0));

        // FREQ_CONTROL header.
        let hdr = clk_freq_control_header(&tables, provenance).expect("fc header");
        assert_eq!(&hdr[..4], &[0x01, 0xff, 0x06, 0x00]);
        assert_eq!(u16_at(&hdr, 4), 9);
        assert_eq!(u16_at(&hdr, 6), 0);
        assert_eq!(u32_at(&hdr, 8), 0x1ff);
        assert_eq!(u32_at(&hdr, 0x0c), 100);
        assert_eq!(hdr[0x11], 0);
        assert!(hdr[0x10..].iter().all(|&b| b == 0));
    }
}

// ------------------------------------------------------------------ entries

#[test]
fn clk_domain_entries_match_captured_layout() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let domains = tables.clocks().domains.domains();

    // TEMPLATE refuses every entry and leaves the output untouched.
    for domain in domains {
        let mut out = [SENTINEL; CLK_DOMAIN_ENTRY_BYTES];
        assert_eq!(
            clk_domain_entry(&tables, domain, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_DOMAIN,
            })
        );
        assert_unchanged(&out);
    }

    // Master domain 0: type 5, captured identity 0x0d/0x1000, NAFLL flag,
    // program range 4..4, ordering 0x11, slave mask 0x16.
    let mut out = [SENTINEL; CLK_DOMAIN_ENTRY_BYTES];
    clk_domain_entry(&tables, &domains[0], provenance, &mut out).unwrap();
    assert_eq!(out[0], 5);
    assert_eq!(u32_at(&out, 4), 0x0d);
    assert_eq!(u32_at(&out, 8), 0x1000);
    assert_eq!(out[0x0c], 1);
    assert_eq!(out[0x0d], 1);
    assert_eq!(out[0x18], 3);
    assert_eq!(out[0x1c..0x1e], [4, 4]);
    assert_eq!(out[0x54], 1);
    assert_eq!(out[0x55], 1);
    assert_eq!(u32_at(&out, 0x5c), 0x16);
    assert!(out[0x1e..0x28].iter().all(|&b| b == 0));

    // Slave domain 5: type 6, identity 0x10/0x10000, no FLL (mode 2,
    // ordering high nibble 0xff), master domain 8 at +0x59.
    let mut out = [SENTINEL; CLK_DOMAIN_ENTRY_BYTES];
    clk_domain_entry(&tables, &domains[5], provenance, &mut out).unwrap();
    assert_eq!(out[0], 6);
    assert_eq!(u32_at(&out, 4), 0x10);
    assert_eq!(u32_at(&out, 8), 0x1_0000);
    assert_eq!(out[0x0c], 0);
    assert_eq!(out[0x0d], 2);
    assert_eq!(out[0x54], 6);
    assert_eq!(out[0x55], 0xff);
    assert_eq!(out[0x59], 8);

    // Fixed domain 9: type 3, identity 0x1a/0x200000, MHz 3 at +0x14 and
    // no +0x0c flag (P100 fixed entries).
    let mut out = [SENTINEL; CLK_DOMAIN_ENTRY_BYTES];
    clk_domain_entry(&tables, &domains[9], provenance, &mut out).unwrap();
    assert_eq!(out[0], 3);
    assert_eq!(u32_at(&out, 4), 0x1a);
    assert_eq!(u32_at(&out, 8), 0x20_0000);
    assert_eq!(out[0x0c], 0);
    assert_eq!(u16_at(&out, 0x14), 3);
    assert_eq!(out[0x18], 0);
    assert_eq!(out[0x54], 0);
}

#[test]
fn clk_prog_entries_match_captured_layout() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let programs = tables.clocks().programs.programs();

    // TEMPLATE refuses every entry and writes nothing.
    for program in programs {
        let mut out = [SENTINEL; CLK_PROG_ENTRY_BYTES];
        assert_eq!(
            clk_prog_entry(&tables, program, LayoutProvenance::TEMPLATE, &mut out),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_CLK,
                class: CLASS_CLK_PROG,
            })
        );
        assert_unchanged(&out);
    }

    // Program 0: master-table, two VF entries mapped to fixed slots 160/161,
    // slave tail with captured pad byte 0x60.
    let mut out = [SENTINEL; CLK_PROG_ENTRY_BYTES];
    clk_prog_entry(&tables, &programs[0], provenance, &mut out).unwrap();
    assert_eq!(out[0], 4);
    assert_eq!(out[6], 1);
    assert_eq!(u16_at(&out, 8), 405);
    assert_eq!(out[0x0e], 45);
    assert_eq!(out[0x0f], 0x8e);
    assert_eq!(u16_at(&out, 0x10), 160);
    assert_eq!(u16_at(&out, 0x12), 160);
    assert_eq!(out[0x14], 61);
    assert_eq!(out[0x15], 0xff);
    assert_eq!(u16_at(&out, 0x16), 161);
    assert_eq!(u16_at(&out, 0x18), 161);
    assert_eq!(out[0x5e], 5);
    assert_eq!(out[0x5f], 0x60);
    assert_eq!(u16_at(&out, 0x60), 810);
    assert_eq!(out[0x62], 0xff);
    assert_eq!(out[0x63], 0x89);
    assert_eq!(out[0x66..0x6c], [0xff, 0x60, 0, 0, 0xff, 0x89]);

    // Program 4: master-ratio FLL program, LUT ranges 0..79 / 80..159,
    // reserved bytes copied to +0x50..+0x58 and the captured 0x70 word.
    let mut out = [SENTINEL; CLK_PROG_ENTRY_BYTES];
    clk_prog_entry(&tables, &programs[4], provenance, &mut out).unwrap();
    assert_eq!(out[0], 3);
    assert_eq!(out[6], 2);
    assert_eq!(out[0x0d], 1);
    assert_eq!((out[0x0e], out[0x0f]), (15, 0x8e));
    assert_eq!((u16_at(&out, 0x10), u16_at(&out, 0x12)), (0, 79));
    assert_eq!((out[0x14], out[0x15]), (21, 0xff));
    assert_eq!((u16_at(&out, 0x16), u16_at(&out, 0x18)), (80, 159));
    assert_eq!(&out[0x50..0x58], &FLL_RESERVED);
    assert_eq!(u32_at(&out, 0x58), 0x70);
    assert_eq!(&out[0x5d..0x65], &[1, 99, 2, 97, 4, 90, 0xff, 0]);

    // Slave program 5: early fields only; everything else zero.
    let mut out = [SENTINEL; CLK_PROG_ENTRY_BYTES];
    clk_prog_entry(&tables, &programs[5], provenance, &mut out).unwrap();
    assert_eq!(out[0], 1);
    assert_eq!(out[6], 1);
    assert_eq!(u16_at(&out, 8), 810);
    assert!(out[0x0c..].iter().all(|&b| b == 0));

    // Blank program 12: non-slave default entry with 0xffff VF ranges.
    let mut out = [SENTINEL; CLK_PROG_ENTRY_BYTES];
    clk_prog_entry(&tables, &programs[12], provenance, &mut out).unwrap();
    assert_eq!(out[0], 3);
    assert_eq!(out[0x0a], 0xff);
    assert_eq!(out[0x0e], 0xff);
    assert_eq!(out[0x0f], 0x8e);
    assert!(out[0x10..0x1a].iter().all(|&b| b == 0xff));
    assert!(out[0x1a..0x5d].iter().all(|&b| b == 0));
    assert_eq!(out[0x5d..0x65], [0xff, 0, 0xff, 0, 0xff, 0, 0xff, 0]);
}

#[test]
fn clk_adc_vin_entries_match_captured_layout() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let vins: Vec<_> = tables.clocks().vins.vins().collect();
    let calibration = synthetic_calibration();

    // TEMPLATE refuses; wrong device ID refuses; both leave output untouched.
    let mut out = [SENTINEL; CLK_ADC_VIN_ENTRY_BYTES];
    assert_eq!(
        clk_adc_vin_entry(
            &tables,
            vins[0],
            &calibration[0],
            LayoutProvenance::TEMPLATE,
            &mut out
        ),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class: CLASS_CLK_ADC_VIN,
        })
    );
    assert_unchanged(&out);
    let mut wrong = calibration[0];
    wrong.device_id = 0x55;
    let mut out = [SENTINEL; CLK_ADC_VIN_ENTRY_BYTES];
    assert_eq!(
        clk_adc_vin_entry(&tables, vins[0], &wrong, provenance, &mut out),
        Err(Refusal::ClkAdcCalibration)
    );
    assert_unchanged(&out);

    // VIN 0: type 1, ID 3, LOGIC domain 0, shared mask 0x08 (FLL device 3).
    let mut out = [SENTINEL; CLK_ADC_VIN_ENTRY_BYTES];
    clk_adc_vin_entry(&tables, vins[0], &calibration[0], provenance, &mut out).unwrap();
    assert_eq!(out[0], 1);
    assert_eq!(out[4], 3);
    assert_eq!(out[5], 0);
    assert_eq!(out[7], 1);
    assert_eq!(u32_at(&out, 8), 0x08);
    assert_eq!(u32_at(&out, 0x18), calibration[0].word_18);
    assert_eq!(u32_at(&out, 0x1c), calibration[0].word_1c);

    // VIN 6: SRAM domain 1 at +0x05, shared mask 0x1ff from all nine FLLs.
    let mut out = [SENTINEL; CLK_ADC_VIN_ENTRY_BYTES];
    clk_adc_vin_entry(&tables, vins[6], &calibration[6], provenance, &mut out).unwrap();
    assert_eq!((out[4], out[5]), (10, 1));
    assert_eq!(u32_at(&out, 8), 0x1ff);
    assert_eq!(u32_at(&out, 0x18), calibration[6].word_18);
    assert_eq!(u32_at(&out, 0x1c), calibration[6].word_1c);

    // VIN 7: LOGIC domain 0, shared mask 0x07 from FLLs 6..8.
    let mut out = [SENTINEL; CLK_ADC_VIN_ENTRY_BYTES];
    clk_adc_vin_entry(&tables, vins[7], &calibration[7], provenance, &mut out).unwrap();
    assert_eq!((out[4], out[5]), (0, 0));
    assert_eq!(u32_at(&out, 8), 0x07);
}

#[test]
fn clk_nafll_entries_match_captured_layout() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let flls: Vec<_> = tables.clocks().flls.flls().collect();

    // TEMPLATE refuses and leaves output untouched.
    let mut out = [SENTINEL; CLK_NAFLL_ENTRY_BYTES];
    assert_eq!(
        clk_nafll_entry(&tables, flls[0], LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class: CLASS_CLK_NAFLL,
        })
    );
    assert_unchanged(&out);

    // FLL 0 (domain 0 GPC): type 1, ID 3, mdiv 16, VIN 0/6, domain-0 flag 1,
    // API mask 0x1000, LUT 0x0a, cutoff 810, VFE 14, broadcast 0x01.
    let mut out = [SENTINEL; CLK_NAFLL_ENTRY_BYTES];
    clk_nafll_entry(&tables, flls[0], provenance, &mut out).unwrap();
    assert_eq!(out[0], 1);
    assert_eq!(out[4], 3);
    assert_eq!(out[5], 0x10);
    assert_eq!((out[6], out[7], out[8]), (0, 6, 1));
    assert_eq!(u16_at(&out, 0x0a), 405);
    assert_eq!(u16_at(&out, 0x0c), 1);
    assert_eq!(u32_at(&out, 0x10), 0x1000);
    assert_eq!(out[0x14], 0);
    assert_eq!(u16_at(&out, 0x16), 0x0a);
    assert_eq!(out[0x1c], 1);
    assert_eq!(u16_at(&out, 0x1e), 810);
    assert_eq!(u16_at(&out, 0x20), 14);
    assert_eq!(out[0x22], 0);
    assert_eq!(out[0x23], 0);
    assert_eq!(out[0x24], 1);
    assert_eq!(u32_at(&out, 0x28), 0x01);

    // FLL 8 (domain 4): API mask 0x8000, non-GPC flag 0, bit5 flag 1,
    // controller 8 and broadcast 0x100.
    let mut out = [SENTINEL; CLK_NAFLL_ENTRY_BYTES];
    clk_nafll_entry(&tables, flls[8], provenance, &mut out).unwrap();
    assert_eq!(out[4], 0);
    assert_eq!((out[6], out[7], out[8]), (7, 6, 0));
    assert_eq!(u32_at(&out, 0x10), 0x8000);
    assert_eq!(out[0x22], 8);
    assert_eq!(out[0x23], 1);
    assert_eq!(u32_at(&out, 0x28), 0x100);
}

#[test]
fn clk_freq_control_entries_match_captured_layout() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let controllers: Vec<_> = tables.clocks().controllers.controllers().collect();

    // TEMPLATE refuses and leaves output untouched.
    let mut out = [SENTINEL; CLK_FREQ_CONTROL_ENTRY_BYTES];
    assert_eq!(
        clk_freq_control_entry(
            &tables,
            controllers[0],
            LayoutProvenance::TEMPLATE,
            &mut out
        ),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class: CLASS_CLK_FREQ_CONTROL,
        })
    );
    assert_unchanged(&out);

    // Controller 0: type 1, ID 3, mode 1, API mask 0x1000, params 5/6 at
    // +0x0c/+0x10, params 0..5 at +0x24..+0x38, tail from extra bytes.
    let mut out = [SENTINEL; CLK_FREQ_CONTROL_ENTRY_BYTES];
    clk_freq_control_entry(&tables, controllers[0], provenance, &mut out).unwrap();
    assert_eq!(out[0], 1);
    assert_eq!(out[5], 3);
    assert_eq!(out[6], 1);
    assert_eq!(u32_at(&out, 8), 0x1000);
    assert_eq!(u32_at(&out, 0x0c), 26);
    assert_eq!(u32_at(&out, 0x10), 0);
    assert_eq!(u32_at(&out, 0x24), 1_011_712);
    assert_eq!(u32_at(&out, 0x30), 0xffff_b6c2);
    assert_eq!(u32_at(&out, 0x34), 18_750);
    assert_eq!(out[0x38], 0);
    assert_eq!(out[0x39], 1);
    assert_eq!(out[0x3a], 0xff);
    assert_eq!((out[0x3c], out[0x3d]), (0, 0));
    assert_eq!(out[0x3e], 0xff);
    assert_eq!((out[0x40], out[0x41]), (0, 0));
    assert!(out[0x42..].iter().all(|&b| b == 0));

    // Controller 8: domain 4 API mask 0x8000.
    let mut out = [SENTINEL; CLK_FREQ_CONTROL_ENTRY_BYTES];
    clk_freq_control_entry(&tables, controllers[8], provenance, &mut out).unwrap();
    assert_eq!(out[0], 1);
    assert_eq!(out[5], 0);
    assert_eq!(u32_at(&out, 8), 0x8000);

    // The 34-byte shape has no extra bytes: the tail fields are zero.
    let image34 = clk_image(34);
    let tables34 = parse(&image34);
    let provenance34 = LayoutProvenance::p100(&tables34).unwrap();
    let fc34 = tables34.clocks().controllers.controllers().next().unwrap();
    let mut out = [SENTINEL; CLK_FREQ_CONTROL_ENTRY_BYTES];
    clk_freq_control_entry(&tables34, fc34, provenance34, &mut out).unwrap();
    assert_eq!(u32_at(&out, 0x30), (-100_000i32) as u32);
    assert_eq!(u32_at(&out, 0x34), 100_000);
    assert_eq!((out[0x3a], out[0x3c], out[0x3d], out[0x3e]), (0, 0, 0, 0));
    assert_eq!((out[0x40], out[0x41]), (0, 0));
}

#[test]
fn clk_vf_point_window_matches_captured_structure() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let mut out = vec![SENTINEL; CLK_VF_POINT_REGION_BYTES];
    emit_clk_vf_point_window(&tables, LayoutProvenance::TEMPLATE, &mut out).unwrap_err();
    assert_eq!(
        emit_clk_vf_point_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class: CLASS_CLK_VF_POINT,
        })
    );
    assert_unchanged(&out);
    emit_clk_vf_point_window(&tables, provenance, &mut out).unwrap();
    assert_eq!(u16_at(&out, 4), 168);
    let entry = |slot: usize| &out[CLK_VF_POINT_HEADER_BYTES + slot * CLK_VF_POINT_ENTRY_BYTES..];
    assert_eq!(entry(0)[0], 3);
    assert_eq!(u32_at(entry(0), 8), 450_000);
    assert_eq!(u32_at(entry(79), 8), 1_240_000);
    assert_eq!(u32_at(entry(80), 8), 450_000);
    assert_eq!(u32_at(entry(159), 8), 1_240_000);
    assert_eq!(entry(160)[0], 2);
    assert_eq!(u16_at(entry(160), 6), 405);
    assert_eq!(u16_at(entry(161), 6), 405);
    assert_eq!(u16_at(entry(162), 6), 648);
    assert_eq!(u16_at(entry(166), 6), 1080);
    assert_eq!(u16_at(entry(167), 6), 1080);
    assert!(entry(168).iter().all(|&b| b == 0));
}

// ------------------------------------------------------------------ windows

fn encode_domain_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let provenance = LayoutProvenance::p100(tables).unwrap();
    let mut window = vec![0u8; CLK_DOMAIN_REGION_BYTES];
    let header = clk_domain_header(tables, provenance).unwrap();
    window[..CLK_DOMAIN_HEADER_BYTES].copy_from_slice(&header);
    for domain in tables.clocks().domains.domains() {
        let mut entry = [0u8; CLK_DOMAIN_ENTRY_BYTES];
        clk_domain_entry(tables, domain, provenance, &mut entry).unwrap();
        let at = CLK_DOMAIN_HEADER_BYTES + usize::from(domain.index) * CLK_DOMAIN_ENTRY_BYTES;
        window[at..at + CLK_DOMAIN_ENTRY_BYTES].copy_from_slice(&entry);
    }
    window
}

fn encode_prog_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let provenance = LayoutProvenance::p100(tables).unwrap();
    let mut window = vec![0u8; CLK_PROG_REGION_BYTES];
    let header = clk_prog_header(tables, provenance).unwrap();
    window[..CLK_PROG_HEADER_BYTES].copy_from_slice(&header);
    for program in tables.clocks().programs.programs() {
        let mut entry = [0u8; CLK_PROG_ENTRY_BYTES];
        clk_prog_entry(tables, program, provenance, &mut entry).unwrap();
        let at = CLK_PROG_HEADER_BYTES + usize::from(program.index) * CLK_PROG_ENTRY_BYTES;
        window[at..at + CLK_PROG_ENTRY_BYTES].copy_from_slice(&entry);
    }
    window
}

fn encode_adc_window(tables: &Gp100Tables<'_>, calibration: &[AdcCalibration; 8]) -> Vec<u8> {
    let provenance = LayoutProvenance::p100(tables).unwrap();
    let mut window = vec![0u8; CLK_ADC_VIN_REGION_BYTES];
    let header = clk_adc_vin_header(tables, provenance).unwrap();
    window[..CLK_ADC_VIN_HEADER_BYTES].copy_from_slice(&header);
    for vin in tables.clocks().vins.vins() {
        let entry = calibration
            .iter()
            .find(|entry| entry.device_id == vin.device_id)
            .unwrap();
        let mut bytes = [0u8; CLK_ADC_VIN_ENTRY_BYTES];
        clk_adc_vin_entry(tables, vin, entry, provenance, &mut bytes).unwrap();
        let at = CLK_ADC_VIN_HEADER_BYTES + usize::from(vin.index) * CLK_ADC_VIN_ENTRY_BYTES;
        window[at..at + CLK_ADC_VIN_ENTRY_BYTES].copy_from_slice(&bytes);
    }
    window
}

fn encode_nafll_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let provenance = LayoutProvenance::p100(tables).unwrap();
    let mut window = vec![0u8; CLK_NAFLL_REGION_BYTES];
    let header = clk_nafll_header(tables, provenance).unwrap();
    window[..CLK_NAFLL_HEADER_BYTES].copy_from_slice(&header);
    for fll in tables.clocks().flls.flls() {
        let mut entry = [0u8; CLK_NAFLL_ENTRY_BYTES];
        clk_nafll_entry(tables, fll, provenance, &mut entry).unwrap();
        let at = CLK_NAFLL_HEADER_BYTES + usize::from(fll.index) * CLK_NAFLL_ENTRY_BYTES;
        window[at..at + CLK_NAFLL_ENTRY_BYTES].copy_from_slice(&entry);
    }
    window
}

fn encode_fc_window(tables: &Gp100Tables<'_>) -> Vec<u8> {
    let provenance = LayoutProvenance::p100(tables).unwrap();
    let mut window = vec![0u8; CLK_FREQ_CONTROL_REGION_BYTES];
    let header = clk_freq_control_header(tables, provenance).unwrap();
    window[..CLK_FREQ_CONTROL_HEADER_BYTES].copy_from_slice(&header);
    for controller in tables.clocks().controllers.controllers() {
        let mut entry = [0u8; CLK_FREQ_CONTROL_ENTRY_BYTES];
        clk_freq_control_entry(tables, controller, provenance, &mut entry).unwrap();
        let at = CLK_FREQ_CONTROL_HEADER_BYTES
            + usize::from(controller.index) * CLK_FREQ_CONTROL_ENTRY_BYTES;
        window[at..at + CLK_FREQ_CONTROL_ENTRY_BYTES].copy_from_slice(&entry);
    }
    window
}

#[test]
fn window_emitters_match_entry_helpers_and_refuse_untouched() {
    let calibration = synthetic_calibration();
    for stride in [34u8, 42] {
        let image = clk_image(stride);
        let tables = parse(&image);
        let provenance = LayoutProvenance::p100(&tables).unwrap();

        let mut domain = vec![0u8; CLK_DOMAIN_REGION_BYTES];
        emit_clk_domain_window(&tables, provenance, &mut domain).unwrap();
        assert_eq!(domain, encode_domain_window(&tables));

        let mut prog = vec![0u8; CLK_PROG_REGION_BYTES];
        emit_clk_prog_window(&tables, provenance, &mut prog).unwrap();
        assert_eq!(prog, encode_prog_window(&tables));

        let mut adc = vec![0u8; CLK_ADC_VIN_REGION_BYTES];
        emit_clk_adc_vin_window(&tables, &calibration, provenance, &mut adc).unwrap();
        assert_eq!(adc, encode_adc_window(&tables, &calibration));

        let mut nafll = vec![0u8; CLK_NAFLL_REGION_BYTES];
        emit_clk_nafll_window(&tables, provenance, &mut nafll).unwrap();
        assert_eq!(nafll, encode_nafll_window(&tables));

        let mut vf = vec![0u8; CLK_VF_POINT_REGION_BYTES];
        emit_clk_vf_point_window(&tables, provenance, &mut vf).unwrap();

        let mut fc = vec![0u8; CLK_FREQ_CONTROL_REGION_BYTES];
        emit_clk_freq_control_window(&tables, provenance, &mut fc).unwrap();
        assert_eq!(fc, encode_fc_window(&tables));

        // TEMPLATE refuses every window and leaves its buffer untouched.
        for class in [0x01u8, 0x02, 0x03, 0x04, 0x05, 0x06] {
            let len = match class {
                CLASS_CLK_DOMAIN => CLK_DOMAIN_REGION_BYTES,
                CLASS_CLK_PROG => CLK_PROG_REGION_BYTES,
                CLASS_CLK_ADC_VIN => CLK_ADC_VIN_REGION_BYTES,
                CLASS_CLK_NAFLL => CLK_NAFLL_REGION_BYTES,
                CLASS_CLK_VF_POINT => CLK_VF_POINT_REGION_BYTES,
                _ => CLK_FREQ_CONTROL_REGION_BYTES,
            };
            let mut out = vec![SENTINEL; len];
            let result = match class {
                CLASS_CLK_DOMAIN => {
                    emit_clk_domain_window(&tables, LayoutProvenance::TEMPLATE, &mut out)
                }
                CLASS_CLK_PROG => {
                    emit_clk_prog_window(&tables, LayoutProvenance::TEMPLATE, &mut out)
                }
                CLASS_CLK_ADC_VIN => emit_clk_adc_vin_window(
                    &tables,
                    &calibration,
                    LayoutProvenance::TEMPLATE,
                    &mut out,
                ),
                CLASS_CLK_NAFLL => {
                    emit_clk_nafll_window(&tables, LayoutProvenance::TEMPLATE, &mut out)
                }
                CLASS_CLK_VF_POINT => {
                    emit_clk_vf_point_window(&tables, LayoutProvenance::TEMPLATE, &mut out)
                }
                _ => emit_clk_freq_control_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
            };
            assert_eq!(
                result,
                Err(Refusal::UnprovenEncoder {
                    unit: UNIT_CLK,
                    class,
                })
            );
            assert_unchanged(&out);
        }

        // Wrong output lengths refuse before writing.
        let token = LayoutProvenance::p100(&tables).unwrap();
        let mut short = vec![SENTINEL; CLK_DOMAIN_REGION_BYTES - 4];
        assert_eq!(
            emit_clk_domain_window(&tables, token, &mut short),
            Err(Refusal::BufferLength {
                expected: CLK_DOMAIN_REGION_BYTES as u32,
                got: (CLK_DOMAIN_REGION_BYTES - 4) as u32,
            })
        );
        assert_unchanged(&short);
        let mut short = vec![SENTINEL; CLK_VF_POINT_REGION_BYTES - 4];
        assert_eq!(
            emit_clk_vf_point_window(&tables, token, &mut short),
            Err(Refusal::BufferLength {
                expected: CLK_VF_POINT_REGION_BYTES as u32,
                got: (CLK_VF_POINT_REGION_BYTES - 4) as u32,
            })
        );
        assert_unchanged(&short);
    }
}

#[test]
fn both_shapes_share_clock_windows_and_differ_only_in_controller_data() {
    let calibration = synthetic_calibration();
    let image42 = clk_image(42);
    let tables42 = parse(&image42);
    let image34 = clk_image(34);
    let tables34 = parse(&image34);
    let token42 = LayoutProvenance::p100(&tables42).unwrap();
    let token34 = LayoutProvenance::p100(&tables34).unwrap();
    assert_eq!(token42.shape(), Some(P100Shape::Image4d));
    assert_eq!(token34.shape(), Some(P100Shape::Image41));

    let mut a = vec![0u8; CLK_DOMAIN_REGION_BYTES];
    let mut b = vec![0u8; CLK_DOMAIN_REGION_BYTES];
    emit_clk_domain_window(&tables42, token42, &mut a).unwrap();
    emit_clk_domain_window(&tables34, token34, &mut b).unwrap();
    assert_eq!(a, b);

    let mut a = vec![0u8; CLK_PROG_REGION_BYTES];
    let mut b = vec![0u8; CLK_PROG_REGION_BYTES];
    emit_clk_prog_window(&tables42, token42, &mut a).unwrap();
    emit_clk_prog_window(&tables34, token34, &mut b).unwrap();
    assert_eq!(a, b);

    let mut a = vec![0u8; CLK_ADC_VIN_REGION_BYTES];
    let mut b = vec![0u8; CLK_ADC_VIN_REGION_BYTES];
    emit_clk_adc_vin_window(&tables42, &calibration, token42, &mut a).unwrap();
    emit_clk_adc_vin_window(&tables34, &calibration, token34, &mut b).unwrap();
    assert_eq!(a, b);

    let mut a = vec![0u8; CLK_NAFLL_REGION_BYTES];
    let mut b = vec![0u8; CLK_NAFLL_REGION_BYTES];
    emit_clk_nafll_window(&tables42, token42, &mut a).unwrap();
    emit_clk_nafll_window(&tables34, token34, &mut b).unwrap();
    assert_eq!(a, b);

    let mut a = vec![0u8; CLK_VF_POINT_REGION_BYTES];
    let mut b = vec![0u8; CLK_VF_POINT_REGION_BYTES];
    emit_clk_vf_point_window(&tables42, token42, &mut a).unwrap();
    emit_clk_vf_point_window(&tables34, token34, &mut b).unwrap();
    assert_eq!(a, b);

    // A token minted for one shape is refused against the other shape's
    // tables and leaves the output untouched.
    let mut out = vec![SENTINEL; CLK_DOMAIN_REGION_BYTES];
    assert_eq!(
        emit_clk_domain_window(&tables34, token42, &mut out),
        Err(Refusal::ClkShapeMismatch)
    );
    assert_unchanged(&out);
}

// ------------------------------------------------------------------ refusals

#[test]
fn clk_provenance_refuses_unknown_shapes_and_shape_mismatches() {
    // The smaller P100 VOLT fixture is a valid P100 shape but not the
    // captured CLK shape (11 programs instead of 30).
    let image = full_p100_image(42);
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::ClkShapeMismatch)
    );
    let mut out = vec![SENTINEL; CLK_PROG_REGION_BYTES];
    assert_eq!(
        emit_clk_prog_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class: CLASS_CLK_PROG,
        })
    );
    assert_unchanged(&out);

    // Unknown stride/header combination refuses with UnprovenVbiosShape.
    let image = full_p100_shape(34, 0x12);
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::UnprovenVbiosShape {
            stride: 34,
            base_header: 0x12,
        })
    );

    // A differing VF gain equation is outside the captured CLK shape.
    let mut image = clk_image(42);
    let programs = clock_pointer(&image, 0x0c);
    image.rom[programs + 8 + 4 * PROGRAM_BYTES + 26] = 0xff;
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::ClkShapeMismatch)
    );

    // Nonzero controller bytes outside the captured tail mapping refuse.
    let mut image = clk_image(42);
    let controllers = clock_pointer(&image, 0x18);
    image.rom[controllers + 6 + 37] = 1; // extra[3]
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::ClkControllerExtra)
    );
    let valid_image = clk_image(42);
    let valid_tables = parse(&valid_image);
    let token = LayoutProvenance::p100(&valid_tables).unwrap();
    let mut out = vec![SENTINEL; CLK_FREQ_CONTROL_REGION_BYTES];
    assert_eq!(
        emit_clk_freq_control_window(&tables, token, &mut out),
        Err(Refusal::ClkControllerExtra)
    );
    assert_unchanged(&out);

    // A mismatching caller-built domain refuses without writing.
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let mut domain = *tables.clocks().domains.get(0).unwrap();
    domain.ordering = 0x22;
    let mut out = [SENTINEL; CLK_DOMAIN_ENTRY_BYTES];
    assert_eq!(
        clk_domain_entry(&tables, &domain, provenance, &mut out),
        Err(Refusal::ClkShapeMismatch)
    );
    assert_unchanged(&out);
}

#[test]
fn clk_adc_calibration_refuses_missing_or_duplicate_ids_untouched() {
    let image = clk_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let calibration = synthetic_calibration();

    let mut duplicate = calibration;
    duplicate[1].device_id = duplicate[0].device_id;
    let mut out = vec![SENTINEL; CLK_ADC_VIN_REGION_BYTES];
    assert_eq!(
        emit_clk_adc_vin_window(&tables, &duplicate, provenance, &mut out),
        Err(Refusal::ClkAdcCalibration)
    );
    assert_unchanged(&out);

    let mut unknown = calibration;
    unknown[7].device_id = 0x55;
    let mut out = vec![SENTINEL; CLK_ADC_VIN_REGION_BYTES];
    assert_eq!(
        emit_clk_adc_vin_window(&tables, &unknown, provenance, &mut out),
        Err(Refusal::ClkAdcCalibration)
    );
    assert_unchanged(&out);

    for refusal in [
        Refusal::ClkShapeMismatch,
        Refusal::ClkAdcCalibration,
        Refusal::ClkControllerExtra,
    ] {
        assert!(!refusal.reason().is_empty());
    }
}

// ------------------------------------------------------------------ oracle

fn fnv1a(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

fn assert_window_equal(name: &str, captured: &[u8], encoded: &[u8]) {
    assert_eq!(captured.len(), encoded.len(), "{name} window length");
    if let Some(at) = captured
        .iter()
        .zip(encoded)
        .position(|(left, right)| left != right)
    {
        panic!(
            "{name} window differs at +{at:#05x} (capture len {:#x} hash {:#018x}, encoder hash {:#018x})",
            captured.len(),
            fnv1a(captured),
            fnv1a(encoded),
        );
    }
}

struct CapturedClk {
    domain: Vec<u8>,
    prog: Vec<u8>,
    adc: Vec<u8>,
    nafll: Vec<u8>,
    vf: Vec<u8>,
    fc: Vec<u8>,
}

fn load_captured_clk(dir: &std::path::Path) -> Option<CapturedClk> {
    if let Ok(surface) = std::fs::read(dir.join("surface_full_207a00.bin")) {
        if surface.len() < 0x20_7a00 {
            panic!("capture surface is shorter than 0x207a00");
        }
        let take = |offset: usize, len: usize| surface[offset..offset + len].to_vec();
        return Some(CapturedClk {
            domain: take(0x07_9d30, CLK_DOMAIN_REGION_BYTES),
            prog: take(0x07_f3f0, CLK_PROG_REGION_BYTES),
            adc: take(0x07_9500, CLK_ADC_VIN_REGION_BYTES),
            nafll: take(0x07_ebc0, CLK_NAFLL_REGION_BYTES),
            vf: take(0x08_a370, CLK_VF_POINT_REGION_BYTES),
            fc: take(0x07_cfa0, CLK_FREQ_CONTROL_REGION_BYTES),
        });
    }
    let read = |name: &str| std::fs::read(dir.join(name)).ok();
    Some(CapturedClk {
        domain: read("clk_domain_079d30_3270.bin")?,
        prog: read("clk_prog_07f3f0_af80.bin")?,
        adc: read("clk_adc_vin_079500_830.bin")?,
        nafll: read("clk_nafll_07ebc0_830.bin")?,
        vf: read("clk_vf_point_08a370_10110.bin")?,
        fc: read("clk_freq_control_07cfa0_1c20.bin")?,
    })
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
    let Some(captured) = load_captured_clk(dir) else {
        println!("skipped: no CLK capture present in NV_RS_P100_PM_CAPTURE_DIR");
        return;
    };
    assert_eq!(captured.domain.len(), CLK_DOMAIN_REGION_BYTES, "0x3270");
    assert_eq!(captured.prog.len(), CLK_PROG_REGION_BYTES, "0xaf80");
    assert_eq!(captured.adc.len(), CLK_ADC_VIN_REGION_BYTES, "0x830");
    assert_eq!(captured.nafll.len(), CLK_NAFLL_REGION_BYTES, "0x830");
    assert_eq!(captured.vf.len(), CLK_VF_POINT_REGION_BYTES, "0x10110");
    assert_eq!(captured.fc.len(), CLK_FREQ_CONTROL_REGION_BYTES, "0x1c20");

    // Captured E32 headers.
    assert_eq!(&captured.domain[..4], &[0x01, 0xff, 0x01, 0x00]);
    assert_eq!(u16_at(&captured.domain, 4), 10);
    assert_eq!(u32_at(&captured.domain, 8), 0x3ff);
    assert_eq!(&captured.prog[..4], &[0x02, 0xff, 0x02, 0x00]);
    assert_eq!(u16_at(&captured.prog, 4), 30);
    assert_eq!(u32_at(&captured.prog, 8), 0x3fff_ffff);
    assert_eq!(&captured.adc[..4], &[0x01, 0x03, 0x03, 0x00]);
    assert_eq!(u16_at(&captured.adc, 4), 8);
    assert_eq!(u32_at(&captured.adc, 8), 0xff);
    assert_eq!(&captured.nafll[..4], &[0x01, 0x01, 0x04, 0x00]);
    assert_eq!(u16_at(&captured.nafll, 4), 9);
    assert_eq!(u32_at(&captured.nafll, 8), 0x1ff);
    assert_eq!(&captured.vf[..4], &[0x05, 0xff, 0x05, 0x00]);
    assert_eq!(u16_at(&captured.vf, 4), 168);
    assert!(captured.vf[0x08..0x1d].iter().all(|&b| b == 0xff));
    assert_eq!(captured.vf[0x1d], 0);
    assert_eq!(&captured.fc[..4], &[0x01, 0xff, 0x06, 0x00]);
    assert_eq!(u16_at(&captured.fc, 4), 9);
    assert_eq!(u32_at(&captured.fc, 8), 0x1ff);

    // Captured VIN calibration words are caller inputs, not VBIOS derived.
    let mut calibration = [AdcCalibration {
        device_id: 0,
        word_18: 0,
        word_1c: 0,
    }; CLK_ADC_VIN_COUNT];
    for (slot, entry) in calibration.iter_mut().enumerate() {
        let at = CLK_ADC_VIN_HEADER_BYTES + slot * CLK_ADC_VIN_ENTRY_BYTES;
        *entry = AdcCalibration {
            device_id: captured.adc[at + 4],
            word_18: u32_at(&captured.adc, at + 0x18),
            word_1c: u32_at(&captured.adc, at + 0x1c),
        };
    }

    // 42-byte controller stride: all six complete windows must match.
    let image42 = clk_image(42);
    let tables42 = parse(&image42);
    let provenance42 = LayoutProvenance::p100(&tables42).expect("42-byte shape token");
    let mut out = vec![0u8; CLK_DOMAIN_REGION_BYTES];
    emit_clk_domain_window(&tables42, provenance42, &mut out).unwrap();
    assert_window_equal("CLK_DOMAIN", &captured.domain, &out);
    let mut out = vec![0u8; CLK_PROG_REGION_BYTES];
    emit_clk_prog_window(&tables42, provenance42, &mut out).unwrap();
    assert_window_equal("CLK_PROG", &captured.prog, &out);
    let mut out = vec![0u8; CLK_ADC_VIN_REGION_BYTES];
    emit_clk_adc_vin_window(&tables42, &calibration, provenance42, &mut out).unwrap();
    assert_window_equal("CLK_ADC_VIN", &captured.adc, &out);
    let mut out = vec![0u8; CLK_NAFLL_REGION_BYTES];
    emit_clk_nafll_window(&tables42, provenance42, &mut out).unwrap();
    assert_window_equal("CLK_NAFLL", &captured.nafll, &out);
    let mut out = vec![0u8; CLK_VF_POINT_REGION_BYTES];
    emit_clk_vf_point_window(&tables42, provenance42, &mut out).unwrap();
    assert_window_equal("CLK_VF_POINT", &captured.vf, &out);
    let mut out = vec![0u8; CLK_FREQ_CONTROL_REGION_BYTES];
    emit_clk_freq_control_window(&tables42, provenance42, &mut out).unwrap();
    assert_window_equal("CLK_FREQ_CONTROL", &captured.fc, &out);

    // Refusal in the oracle path leaves the destination untouched.
    let mut refused = vec![SENTINEL; CLK_DOMAIN_REGION_BYTES];
    assert_eq!(
        emit_clk_domain_window(&tables42, LayoutProvenance::TEMPLATE, &mut refused),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_CLK,
            class: CLASS_CLK_DOMAIN,
        })
    );
    assert_unchanged(&refused);

    // 34-byte controller stride: the clock tables other than controller
    // parameters are identical, so classes 0x01..0x05 must still match the
    // 4D capture; class 0x06 is structurally validated with zero extra tail.
    let image34 = clk_image(34);
    let tables34 = parse(&image34);
    let provenance34 = LayoutProvenance::p100(&tables34).expect("34-byte shape token");
    let mut out = vec![0u8; CLK_DOMAIN_REGION_BYTES];
    emit_clk_domain_window(&tables34, provenance34, &mut out).unwrap();
    assert_window_equal("CLK_DOMAIN(34)", &captured.domain, &out);
    let mut out = vec![0u8; CLK_PROG_REGION_BYTES];
    emit_clk_prog_window(&tables34, provenance34, &mut out).unwrap();
    assert_window_equal("CLK_PROG(34)", &captured.prog, &out);
    let mut out = vec![0u8; CLK_ADC_VIN_REGION_BYTES];
    emit_clk_adc_vin_window(&tables34, &calibration, provenance34, &mut out).unwrap();
    assert_window_equal("CLK_ADC_VIN(34)", &captured.adc, &out);
    let mut out = vec![0u8; CLK_NAFLL_REGION_BYTES];
    emit_clk_nafll_window(&tables34, provenance34, &mut out).unwrap();
    assert_window_equal("CLK_NAFLL(34)", &captured.nafll, &out);
    let mut out = vec![0u8; CLK_VF_POINT_REGION_BYTES];
    emit_clk_vf_point_window(&tables34, provenance34, &mut out).unwrap();
    assert_window_equal("CLK_VF_POINT(34)", &captured.vf, &out);
    let mut fc34 = vec![0u8; CLK_FREQ_CONTROL_REGION_BYTES];
    emit_clk_freq_control_window(&tables34, provenance34, &mut fc34).unwrap();
    assert_eq!(&fc34[..4], &[0x01, 0xff, 0x06, 0x00]);
    assert_eq!(u16_at(&fc34, 4), 9);
    assert_eq!(u32_at(&fc34, 0x0c), 100);
    assert_eq!(u32_at(&fc34, 0x20 + 0x30), (-100_000i32) as u32);
    assert_eq!(u32_at(&fc34, 0x20 + 0x34), 100_000);
    assert_eq!(fc34[0x20 + 0x3a], 0);
    assert_eq!(fc34[0x20 + 0x3e], 0);
    println!(
        "oracle present: lengths 0x3270/0xaf80/0x830/0x830/0x10110/0x1c20 ok; 42-byte full window diff 0"
    );
}
