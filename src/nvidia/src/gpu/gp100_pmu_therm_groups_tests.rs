extern crate std;

use super::*;
use std::println;
use std::vec;
use std::vec::Vec;

use super::super::gp100_pmu_volt_groups::tests::{full_p100_image, full_p100_shape};
use super::super::gp100_vbios_tables::fixture::{table, Image, PERF};
use super::super::gp100_vbios_tables::{Gp100Rom, Gp100Tables};

const DEVICE_ROWS: usize = 4;
const CHANNEL_ROWS: usize = 8;
const THERM_DEVICE_ROW_BYTES: usize = 3;
const THERM_CHANNEL_ROW_BYTES: usize = 5;

/// The captured P100 thermal device and channel tables as field values (no
/// raw ROM or capture bytes). Both supported P100 images carry these tables.
pub(crate) fn install_thermal(image: &mut Image) {
    let devices: [[u8; THERM_DEVICE_ROW_BYTES]; DEVICE_ROWS] =
        [[1, 0, 0], [0, 0x0b, 0], [0, 0, 0], [0, 0, 0]];
    let refs: Vec<&[u8]> = devices.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(&[0x10, 4, 3, DEVICE_ROWS as u8], &refs));
    image.perf_pointer(0x14, at);

    let channels: [[u8; THERM_CHANNEL_ROW_BYTES]; CHANNEL_ROWS] = [
        [1, 0, 0, 0, 0xc1],
        [1, 0, 1, 1, 0x01],
        [0, 1, 1, 0x10, 0x40],
        [0, 1, 1, 0x11, 0x40],
        [0; 5],
        [0; 5],
        [0; 5],
        [0; 5],
    ];
    let refs: Vec<&[u8]> = channels.iter().map(|row| &row[..]).collect();
    let at = image.put(&table(
        &[0x10, 9, 5, CHANNEL_ROWS as u8, 0, 1, 0xff, 0xff, 0xff],
        &refs,
    ));
    image.perf_pointer(0x48, at);
}

/// A synthetic P100 image with the captured thermal table shape and values
/// for both supported controller strides (no vendor bytes embedded).
fn therm_image(stride: u8) -> Image {
    let mut image = full_p100_image(stride);
    install_thermal(&mut image);
    image
}

fn parse(image: &Image) -> Gp100Tables<'_> {
    let rom = Gp100Rom::new(&image.rom).expect("fixture BIT tokens");
    Gp100Tables::from_rom(&rom).expect("synthetic P100 shape parses")
}

fn u16_at(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

fn u32_at(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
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
fn therm_headers_match_captured_layout_on_both_shapes() {
    for (stride, expected_shape) in [(34u8, P100Shape::Image41), (42u8, P100Shape::Image4d)] {
        let image = therm_image(stride);
        let tables = parse(&image);
        assert_eq!(
            LayoutProvenance::p100(&tables)
                .expect("production token")
                .shape(),
            Some(expected_shape)
        );
        let provenance = LayoutProvenance::p100(&tables).unwrap();

        // TEMPLATE refuses every proven header.
        assert_eq!(
            therm_device_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_THERM,
                class: CLASS_THERM_DEVICE,
            })
        );
        assert_eq!(
            therm_channel_header(&tables, LayoutProvenance::TEMPLATE),
            Err(Refusal::UnprovenEncoder {
                unit: UNIT_THERM,
                class: CLASS_THERM_CHANNEL,
            })
        );

        let device = therm_device_header(&tables, provenance).unwrap();
        assert_eq!(
            &device,
            &[
                0x01, 0x01, 0x22, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00,
            ]
        );

        let channel = therm_channel_header(&tables, provenance).unwrap();
        assert_eq!(&channel[..4], &[0x02, 0x01, 0x23, 0x00]);
        assert_eq!(u16_at(&channel, 4), 2);
        assert_eq!(u16_at(&channel, 6), 0);
        assert_eq!(u32_at(&channel, 8), 3);
        assert!(channel[0x0c..].iter().all(|&b| b == 0));
    }
}

// ------------------------------------------------------------------ entries

#[test]
fn therm_device_entry_populates_only_the_gpu_class() {
    let image = therm_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();

    let mut out = [SENTINEL; THERM_DEVICE_ENTRY_BYTES];
    therm_device_entry(&tables, 0, provenance, &mut out).unwrap();
    assert_eq!(out[0], THERM_DEVICE_GPU);
    assert!(
        out[1..].iter().all(|&b| b == 0),
        "stride-three extended device fields are written zero"
    );

    // Disabled device row and out-of-range slots refuse unchanged.
    for index in [1u8, 2, 3, 4, 0xff] {
        let mut refused = [SENTINEL; THERM_DEVICE_ENTRY_BYTES];
        assert_eq!(
            therm_device_entry(&tables, index, provenance, &mut refused),
            Err(Refusal::ThermDeviceRow(index))
        );
        assert_unchanged(&refused);
    }

    // TEMPLATE refuses without writing.
    let mut refused = [SENTINEL; THERM_DEVICE_ENTRY_BYTES];
    assert_eq!(
        therm_device_entry(&tables, 0, LayoutProvenance::TEMPLATE, &mut refused),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_THERM,
            class: CLASS_THERM_DEVICE,
        })
    );
    assert_unchanged(&refused);
}

#[test]
fn therm_channel_entries_match_captured_layout() {
    let image = therm_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();

    let mut slot0 = [SENTINEL; THERM_CHANNEL_ENTRY_BYTES];
    therm_channel_entry(&tables, 0, provenance, &mut slot0).unwrap();
    let mut expected = [0u8; THERM_CHANNEL_ENTRY_BYTES];
    expected[0] = 1;
    expected[4] = 1;
    expected[6..8].copy_from_slice(&0x0100u16.to_le_bytes());
    expected[0x0a] = 1;
    expected[0x0c..0x10].copy_from_slice(&((-40i32 * 256) as u32).to_le_bytes());
    expected[0x10..0x14].copy_from_slice(&(135u32 * 256).to_le_bytes());
    expected[0x1c] = 0;
    expected[0x24] = 0;
    expected[0x25] = 0;
    assert_eq!(slot0, expected);

    let mut slot1 = [SENTINEL; THERM_CHANNEL_ENTRY_BYTES];
    therm_channel_entry(&tables, 1, provenance, &mut slot1).unwrap();
    let mut expected = [0u8; THERM_CHANNEL_ENTRY_BYTES];
    expected[0] = 1;
    expected[4] = 1;
    expected[6..8].copy_from_slice(&0x0100u16.to_le_bytes());
    expected[0x0a] = 1;
    expected[0x0c..0x10].copy_from_slice(&((-256i32 * 256) as u32).to_le_bytes());
    expected[0x10..0x14].copy_from_slice(&((256u32 * 256) - 8).to_le_bytes());
    expected[0x1c] = 1;
    expected[0x24] = 0;
    expected[0x25] = 1;
    assert_eq!(slot1, expected);

    // Disabled and out-of-range channels refuse unchanged.
    for index in [2u8, 3, 4, 7, 8, 0xff] {
        let mut refused = [SENTINEL; THERM_CHANNEL_ENTRY_BYTES];
        assert_eq!(
            therm_channel_entry(&tables, index, provenance, &mut refused),
            Err(Refusal::ThermChannelShape(index))
        );
        assert_unchanged(&refused);
    }

    let mut refused = [SENTINEL; THERM_CHANNEL_ENTRY_BYTES];
    assert_eq!(
        therm_channel_entry(&tables, 0, LayoutProvenance::TEMPLATE, &mut refused),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_THERM,
            class: CLASS_THERM_CHANNEL,
        })
    );
    assert_unchanged(&refused);
}

// ------------------------------------------------------------------ windows

#[test]
fn therm_windows_match_captured_structure_on_both_shapes() {
    for stride in [34u8, 42] {
        let image = therm_image(stride);
        let tables = parse(&image);
        let provenance = LayoutProvenance::p100(&tables).unwrap();

        let mut device = vec![SENTINEL; THERM_DEVICE_REGION_BYTES];
        emit_therm_device_window(&tables, provenance, &mut device).unwrap();
        assert_eq!(
            &device[..THERM_DEVICE_HEADER_BYTES],
            &[
                0x01, 0x01, 0x22, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00,
            ]
        );
        assert_eq!(device[THERM_DEVICE_HEADER_BYTES], 1);
        assert!(
            device[THERM_DEVICE_HEADER_BYTES + 1..]
                .iter()
                .all(|&b| b == 0),
            "only the GPU device class byte is populated"
        );

        let mut channel = vec![SENTINEL; THERM_CHANNEL_REGION_BYTES];
        emit_therm_channel_window(&tables, provenance, &mut channel).unwrap();
        assert_eq!(&channel[..4], &[0x02, 0x01, 0x23, 0x00]);
        assert_eq!(u16_at(&channel, 4), 2);
        assert_eq!(u16_at(&channel, 6), 0);
        assert_eq!(u32_at(&channel, 8), 3);
        assert!(channel[0x0c..0x30].iter().all(|&b| b == 0));
        // Slot 0.
        assert_eq!(channel[0x30], 1);
        assert_eq!(channel[0x30 + 4], 1);
        assert_eq!(u16_at(&channel, 0x30 + 6), 0x0100);
        assert_eq!(channel[0x30 + 0x0a], 1);
        assert_eq!(u32_at(&channel, 0x30 + 0x0c), (-40i32 * 256) as u32);
        assert_eq!(u32_at(&channel, 0x30 + 0x10), 135 * 256);
        assert_eq!(channel[0x30 + 0x1c], 0);
        assert_eq!(channel[0x30 + 0x24], 0);
        assert_eq!(channel[0x30 + 0x25], 0);
        // Slot 1.
        assert_eq!(channel[0x60], 1);
        assert_eq!(channel[0x60 + 4], 1);
        assert_eq!(u16_at(&channel, 0x60 + 6), 0x0100);
        assert_eq!(channel[0x60 + 0x0a], 1);
        assert_eq!(u32_at(&channel, 0x60 + 0x0c), (-256i32 * 256) as u32);
        assert_eq!(u32_at(&channel, 0x60 + 0x10), 256 * 256 - 8);
        assert_eq!(channel[0x60 + 0x1c], 1);
        assert_eq!(channel[0x60 + 0x24], 0);
        assert_eq!(channel[0x60 + 0x25], 1);
        // Unused slots are zero.
        assert!(channel[0x90..].iter().all(|&b| b == 0));

        // Class 0x24 has no proven payload and always refuses unchanged.
        let mut policy = vec![SENTINEL; THERM_POLICY_24_REGION_BYTES];
        assert_eq!(
            emit_therm_policy_24_window(&tables, provenance, &mut policy),
            Err(Refusal::UnsupportedThermClass(CLASS_THERM_POLICY_24))
        );
        assert_unchanged(&policy);
        let mut policy = vec![SENTINEL; THERM_POLICY_24_REGION_BYTES];
        assert_eq!(
            emit_therm_policy_24_window(&tables, LayoutProvenance::TEMPLATE, &mut policy),
            Err(Refusal::UnsupportedThermClass(CLASS_THERM_POLICY_24))
        );
        assert_unchanged(&policy);
    }
}

#[test]
fn therm_window_refusals_leave_output_untouched() {
    let image = therm_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();

    // TEMPLATE refuses complete windows.
    let mut device = vec![SENTINEL; THERM_DEVICE_REGION_BYTES];
    assert_eq!(
        emit_therm_device_window(&tables, LayoutProvenance::TEMPLATE, &mut device),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_THERM,
            class: CLASS_THERM_DEVICE,
        })
    );
    assert_unchanged(&device);

    let mut channel = vec![SENTINEL; THERM_CHANNEL_REGION_BYTES];
    assert_eq!(
        emit_therm_channel_window(&tables, LayoutProvenance::TEMPLATE, &mut channel),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_THERM,
            class: CLASS_THERM_CHANNEL,
        })
    );
    assert_unchanged(&channel);

    // Wrong output lengths refuse before writing.
    let mut short = vec![SENTINEL; THERM_DEVICE_REGION_BYTES - 4];
    assert_eq!(
        emit_therm_device_window(&tables, provenance, &mut short),
        Err(Refusal::BufferLength {
            expected: THERM_DEVICE_REGION_BYTES as u32,
            got: (THERM_DEVICE_REGION_BYTES - 4) as u32,
        })
    );
    assert_unchanged(&short);

    let mut short = vec![SENTINEL; THERM_CHANNEL_REGION_BYTES - 4];
    assert_eq!(
        emit_therm_channel_window(&tables, provenance, &mut short),
        Err(Refusal::BufferLength {
            expected: THERM_CHANNEL_REGION_BYTES as u32,
            got: (THERM_CHANNEL_REGION_BYTES - 4) as u32,
        })
    );
    assert_unchanged(&short);

    let mut short = vec![SENTINEL; THERM_POLICY_24_REGION_BYTES - 4];
    assert_eq!(
        emit_therm_policy_24_window(&tables, provenance, &mut short),
        Err(Refusal::BufferLength {
            expected: THERM_POLICY_24_REGION_BYTES as u32,
            got: (THERM_POLICY_24_REGION_BYTES - 4) as u32,
        })
    );
    assert_unchanged(&short);
}

#[test]
fn both_shapes_share_therm_windows() {
    let image42 = therm_image(42);
    let tables42 = parse(&image42);
    let image34 = therm_image(34);
    let tables34 = parse(&image34);
    let token42 = LayoutProvenance::p100(&tables42).unwrap();
    let token34 = LayoutProvenance::p100(&tables34).unwrap();
    assert_eq!(token42.shape(), Some(P100Shape::Image4d));
    assert_eq!(token34.shape(), Some(P100Shape::Image41));

    let mut a = vec![0u8; THERM_DEVICE_REGION_BYTES];
    let mut b = vec![0u8; THERM_DEVICE_REGION_BYTES];
    emit_therm_device_window(&tables42, token42, &mut a).unwrap();
    emit_therm_device_window(&tables34, token34, &mut b).unwrap();
    assert_eq!(a, b);

    let mut a = vec![0u8; THERM_CHANNEL_REGION_BYTES];
    let mut b = vec![0u8; THERM_CHANNEL_REGION_BYTES];
    emit_therm_channel_window(&tables42, token42, &mut a).unwrap();
    emit_therm_channel_window(&tables34, token34, &mut b).unwrap();
    assert_eq!(a, b);

    // A token minted for one shape is refused against the other shape's
    // tables and leaves the output untouched.
    let mut out = vec![SENTINEL; THERM_CHANNEL_REGION_BYTES];
    assert_eq!(
        emit_therm_channel_window(&tables34, token42, &mut out),
        Err(Refusal::ThermShapeMismatch)
    );
    assert_unchanged(&out);
}

// ------------------------------------------------------------------ refusals

#[test]
fn therm_provenance_refuses_unknown_shapes_and_shape_mismatches() {
    // The plain P100 VOLT/CLK fixture has a 2-row device table and 3-row
    // channel table, outside the captured 4/8-row THERM shape.
    let image = full_p100_image(42);
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::ThermShapeMismatch)
    );
    let mut out = vec![SENTINEL; THERM_CHANNEL_REGION_BYTES];
    assert_eq!(
        emit_therm_channel_window(&tables, LayoutProvenance::TEMPLATE, &mut out),
        Err(Refusal::UnprovenEncoder {
            unit: UNIT_THERM,
            class: CLASS_THERM_CHANNEL,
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

    // A GPU device row with nonzero extra bytes is outside the captured
    // three-byte GPU row shape.
    let mut image = therm_image(42);
    let devices = u32_at(&image.rom, PERF + 0x14) as usize;
    image.rom[devices + 4 + 2] = 1;
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::ThermDeviceRow(0))
    );

    // Channel header must match the captured [0, 1, ff, ff, ff].
    let mut image = therm_image(42);
    let channels = u32_at(&image.rom, PERF + 0x48) as usize;
    image.rom[channels + 8] = 0;
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(Refusal::ThermShapeMismatch)
    );

    // Channel provider/sensor/flags shape must match the P100/GP107 rule.
    for (offset, value) in [(2, 2), (3, 2), (4, 0x02)] {
        let mut image = therm_image(42);
        let channels = u32_at(&image.rom, PERF + 0x48) as usize;
        image.rom[channels + 9 + offset] = value;
        let tables = parse(&image);
        assert_eq!(
            LayoutProvenance::p100(&tables),
            Err(Refusal::ThermChannelShape(0))
        );
    }

    // A caller-built entry index that is not an enabled row refuses without
    // writing.
    let image = therm_image(42);
    let tables = parse(&image);
    let provenance = LayoutProvenance::p100(&tables).unwrap();
    let mut device = [SENTINEL; THERM_DEVICE_ENTRY_BYTES];
    assert_eq!(
        therm_device_entry(&tables, 1, provenance, &mut device),
        Err(Refusal::ThermDeviceRow(1))
    );
    assert_unchanged(&device);
    let mut channel = [SENTINEL; THERM_CHANNEL_ENTRY_BYTES];
    assert_eq!(
        therm_channel_entry(&tables, 2, provenance, &mut channel),
        Err(Refusal::ThermChannelShape(2))
    );
    assert_unchanged(&channel);
}

#[test]
fn therm_refusal_reasons_are_non_empty() {
    for refusal in [
        Refusal::ThermShapeMismatch,
        Refusal::ThermDeviceRow(0),
        Refusal::ThermChannelShape(0),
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

/// The stock GPU device serializer reads the wider provider-object extended
/// fields at entry +0x06..+0x17 without initializing them for the 3-byte
/// P100 device table; everything else in the 0x410 window must match.
fn assert_device_window_matches_except_uninitialized_extended(captured: &[u8], encoded: &[u8]) {
    assert_eq!(captured.len(), encoded.len(), "THERM_DEVICE window length");
    let start = THERM_DEVICE_HEADER_BYTES + 0x06;
    let end = THERM_DEVICE_HEADER_BYTES + 0x17;
    assert!(
        encoded[start..=end].iter().all(|&b| b == 0),
        "encoder must zero the uninitialized extended device fields"
    );
    assert!(
        captured[start..=end].iter().any(|&b| b != 0),
        "expected stock uninitialized extended bytes in the capture"
    );
    for (at, (&left, &right)) in captured.iter().zip(encoded).enumerate() {
        if (start..=end).contains(&at) {
            continue;
        }
        assert_eq!(
            left, right,
            "THERM_DEVICE proven byte differs at +{at:#05x}"
        );
    }
}

struct CapturedTherm {
    device: Vec<u8>,
    channel: Vec<u8>,
    policy: Vec<u8>,
}

fn load_captured_therm(dir: &std::path::Path) -> Option<CapturedTherm> {
    if let Ok(surface) = std::fs::read(dir.join("surface_full_207a00.bin")) {
        if surface.len() < 0x20_7a00 {
            panic!("capture surface is shorter than 0x207a00");
        }
        let take = |offset: usize, len: usize| surface[offset..offset + len].to_vec();
        return Some(CapturedTherm {
            device: take(0x03_c4b0, THERM_DEVICE_REGION_BYTES),
            channel: take(0x03_94b0, THERM_CHANNEL_REGION_BYTES),
            policy: take(0x03_cae0, THERM_POLICY_24_REGION_BYTES),
        });
    }
    let read = |name: &str| std::fs::read(dir.join(name)).ok();
    Some(CapturedTherm {
        device: read("therm_device_03c4b0_410.bin")?,
        channel: read("therm_channel_0394b0_3000.bin")?,
        policy: read("therm_policy_24_03cae0_1250.bin")?,
    })
}

#[test]
fn oracle_capture_windows_match_encoders() {
    let Ok(dir) = std::env::var("NV_RS_P100_PM_CAPTURE_DIR")
        .or_else(|_| std::env::var("P100_PM_CAPTURE_DIR"))
    else {
        println!("skipped: NV_RS_P100_PM_CAPTURE_DIR not set (fail-closed, no oracle)");
        return;
    };
    let dir = std::path::Path::new(&dir);
    let Some(captured) = load_captured_therm(dir) else {
        println!("skipped: no THERM capture present in NV_RS_P100_PM_CAPTURE_DIR");
        return;
    };
    assert_eq!(captured.device.len(), THERM_DEVICE_REGION_BYTES, "0x410");
    assert_eq!(captured.channel.len(), THERM_CHANNEL_REGION_BYTES, "0x3000");
    assert_eq!(
        captured.policy.len(),
        THERM_POLICY_24_REGION_BYTES,
        "0x1250"
    );

    // Captured headers.
    assert_eq!(&captured.device[..4], &[0x01, 0x01, 0x22, 0x00]);
    assert_eq!(u16_at(&captured.device, 4), 1);
    assert_eq!(u32_at(&captured.device, 8), 1);
    assert_eq!(&captured.channel[..4], &[0x02, 0x01, 0x23, 0x00]);
    assert_eq!(u16_at(&captured.channel, 4), 2);
    assert_eq!(u32_at(&captured.channel, 8), 3);
    assert_eq!(&captured.policy[..4], &[0x01, 0xff, 0x24, 0x00]);
    assert_eq!(u16_at(&captured.policy, 4), 1);
    assert_eq!(u32_at(&captured.policy, 8), 1);

    // 42-byte controller stride: complete channel window byte-for-byte and
    // device window on every proven byte.
    let image42 = therm_image(42);
    let tables42 = parse(&image42);
    let provenance42 = LayoutProvenance::p100(&tables42).expect("42-byte shape token");
    let mut out = vec![0u8; THERM_CHANNEL_REGION_BYTES];
    emit_therm_channel_window(&tables42, provenance42, &mut out).unwrap();
    assert_window_equal("THERM_CHANNEL", &captured.channel, &out);
    let mut out = vec![0u8; THERM_DEVICE_REGION_BYTES];
    emit_therm_device_window(&tables42, provenance42, &mut out).unwrap();
    assert_eq!(
        &out[..THERM_DEVICE_HEADER_BYTES],
        &captured.device[..THERM_DEVICE_HEADER_BYTES]
    );
    assert_eq!(
        out[THERM_DEVICE_HEADER_BYTES],
        captured.device[THERM_DEVICE_HEADER_BYTES]
    );
    assert_device_window_matches_except_uninitialized_extended(&captured.device, &out);

    // Class 0x24 stays refused with the destination untouched.
    let mut refused = vec![SENTINEL; THERM_POLICY_24_REGION_BYTES];
    assert_eq!(
        emit_therm_policy_24_window(&tables42, provenance42, &mut refused),
        Err(Refusal::UnsupportedThermClass(CLASS_THERM_POLICY_24))
    );
    assert_unchanged(&refused);

    // 34-byte controller stride: identical thermal tables, so the channel
    // window and device proven bytes must match the 4D capture as well.
    let image34 = therm_image(34);
    let tables34 = parse(&image34);
    let provenance34 = LayoutProvenance::p100(&tables34).expect("34-byte shape token");
    let mut out = vec![0u8; THERM_CHANNEL_REGION_BYTES];
    emit_therm_channel_window(&tables34, provenance34, &mut out).unwrap();
    assert_window_equal("THERM_CHANNEL(34)", &captured.channel, &out);
    let mut out = vec![0u8; THERM_DEVICE_REGION_BYTES];
    emit_therm_device_window(&tables34, provenance34, &mut out).unwrap();
    assert_device_window_matches_except_uninitialized_extended(&captured.device, &out);

    println!(
        "oracle present: lengths 0x410/0x3000/0x1250 ok; channel 0x3000 byte-exact, device proven bytes exact, class 0x24 refused"
    );
}
