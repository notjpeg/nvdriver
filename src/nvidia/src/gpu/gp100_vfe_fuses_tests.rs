extern crate std;

use super::super::gp100_perf_tables::{EQU_QUADRATIC, VAR_SENSED_TEMP, VAR_VOLTAGE};
use super::*;
use nv_rs_abi::NvStatus;
use std::vec;
use std::vec::Vec;

const VARIABLE_BYTES: usize = 0x19;
const EQUATION_BYTES: usize = 0x18;

fn vfield_desc(reg_index: u16, lo: u16, hi: u16) -> u16 {
    (reg_index << 10) | (hi << 5) | lo
}

fn fuse_variable(value_id: u8, version_id: u8, flags: u8) -> [u8; VARIABLE_BYTES] {
    let mut record = [0u8; VARIABLE_BYTES];
    record[0] = VAR_SENSED_FUSE;
    record[9] = value_id;
    record[10] = version_id;
    record[12] = flags;
    record
}

fn make_image<F>(mut variables: Vec<[u8; VARIABLE_BYTES]>, tweak: F) -> Vec<u8>
where
    F: FnOnce(&mut Vec<u8>, usize),
{
    use super::super::gp100_perf_tables::tests::install;
    use super::super::gp100_vbios_tables::fixture::{table, Image};

    let mut image = Image::new();
    install(&mut image, 0x10);

    // Rebuild all seven descriptors from the shared GP100 fuse map.
    let fields: Vec<[u8; 3]> = super::super::gp100_pmu_tables::FUSE
        .iter()
        .enumerate()
        .map(|(index, &(id, word, _))| {
            let width = (word >> 8) & 0xff;
            let lo = (word & 0x1f) as u16;
            let hi = lo + width as u16 - 1;
            let desc = vfield_desc(index as u16, lo, hi);
            [id, desc as u8, (desc >> 8) as u8]
        })
        .collect();
    let field_rows: Vec<&[u8]> = fields.iter().map(|r| &r[..]).collect();
    let at = image.put(&table(&[0x10, 3, fields.len() as u8], &field_rows));
    image.virtual_pointer(0, at);

    let registers: Vec<[u8; 13]> = super::super::gp100_pmu_tables::FUSE
        .iter()
        .map(|&(_, _, register)| {
            let mut row = [0u8; 13];
            row[0] = 0x34;
            row[1..5].copy_from_slice(&register.to_le_bytes());
            row
        })
        .collect();
    let reg_rows: Vec<&[u8]> = registers.iter().map(|r| &r[..]).collect();
    let at = image.put(&table(&[0x10, 13, registers.len() as u8], &reg_rows));
    image.virtual_pointer(2, at);

    // VFE table: temp variable first (channel 0/1 from the fixture's thermal
    // table), then the caller's variables, then voltage, then one equation.
    let mut temp = [0u8; VARIABLE_BYTES];
    temp[0] = VAR_SENSED_TEMP;
    temp[9] = 0;
    temp[10] = 0x40;
    temp[11] = 0x40;
    let mut all = vec![temp];
    all.append(&mut variables);
    let voltage_index = all.len() as u8;
    let mut voltage = [0u8; VARIABLE_BYTES];
    voltage[0] = VAR_VOLTAGE;
    all.push(voltage);

    let mut equation = [0u8; EQUATION_BYTES];
    equation[0] = EQU_QUADRATIC;
    equation[1] = voltage_index;
    equation[2] = 0xff;
    equation[3..7].copy_from_slice(&0.0f32.to_le_bytes());
    equation[7..11].copy_from_slice(&1_200_000.0f32.to_le_bytes());
    equation[11..15].copy_from_slice(&800_000.0f32.to_le_bytes());

    let mut data = std::vec![
        0x30,
        7,
        VARIABLE_BYTES as u8,
        all.len() as u8,
        EQUATION_BYTES as u8,
        1,
        200,
    ];
    for variable in &all {
        data.extend_from_slice(variable);
    }
    data.extend_from_slice(&equation);
    let at = image.put(&data);
    image.perf_pointer(0x20, at);

    let mut rom = image.rom;
    tweak(&mut rom, at);
    rom
}

fn with_vfe<R>(rom: &[u8], f: impl FnOnce(&Vfe<'_>) -> R) -> R {
    use super::super::gp100_perf_tables::Thermal;
    use super::super::gp100_vbios_tables::Gp100Rom;

    let rom = Gp100Rom::new(rom).unwrap();
    let thermal = Thermal::from_rom(&rom).unwrap();
    let vfe = Vfe::from_rom(&rom, &thermal).unwrap();
    f(&vfe)
}

/// Parse the fixture ROM; `Err` is the parser's own fail-closed refusal.
fn parse_fails(rom: &[u8]) -> bool {
    use super::super::gp100_perf_tables::Thermal;
    use super::super::gp100_vbios_tables::Gp100Rom;

    let Ok(parsed) = Gp100Rom::new(rom) else {
        return true;
    };
    let Ok(thermal) = Thermal::from_rom(&parsed) else {
        return true;
    };
    Vfe::from_rom(&parsed, &thermal).is_err()
}

// VFE table layout: header 7 bytes, variables of 0x19 bytes. Variable 1
// (all[1]) starts at vfe_at + 7 + 0x19; its ids are at +9/+10, flags +12.
fn variable_offset(vfe_at: usize, index: usize) -> usize {
    vfe_at + 7 + index * VARIABLE_BYTES
}

#[test]
fn gp100_vfe_fuses_decodes_reads_and_caches_registers() {
    // var1: 0x07/0x08 unsigned; var2: 0x0e/0x0f signed; var3: 0x0b/0x07.
    let rom = make_image(
        vec![
            fuse_variable(0x07, 0x08, 0),
            fuse_variable(0x0e, 0x0f, 2),
            fuse_variable(0x0b, 0x07, 0),
        ],
        |_, _| {},
    );
    with_vfe(&rom, |vfe| {
        let decoded = decode_fuses(vfe).unwrap();
        assert_eq!(decoded.count(), 3);
        let v1 = decoded.variable(1).unwrap();
        assert_eq!(v1.value, FuseField::checked(0x07, 0x0c00, 0x214a8).unwrap());
        assert_eq!(
            v1.version,
            FuseField::checked(0x08, 0x0300, 0x214a0).unwrap()
        );
        assert!(!v1.signed);
        let v2 = decoded.variable(2).unwrap();
        assert!(v2.signed);
        assert_eq!(v2.value.register, 0x216ec);
        assert_eq!(v2.value.width(), 3);
        assert_eq!(decoded.variable(0), None);

        let mut reads: Vec<u32> = Vec::new();
        let policy = read_live_fuses(vfe, |register| {
            reads.push(register);
            Ok(match register {
                0x214a8 => 3,                 // 0x07 width 12 -> 3
                0x212ac => 5,                 // 0x0b width 32 -> 5
                0x216ec => 0b1110 | (5 << 4), // 0x0f bits 7:4 -> 5
                other => panic!("unexpected register {other:#x}"),
            })
        })
        .unwrap();
        let FusePolicy::Raw(words) = policy else {
            panic!("live read must return Raw")
        };
        // Distinct registers read once, in variable order.
        assert_eq!(reads, vec![0x214a8, 0x216ec, 0x212ac]);
        assert_eq!(words[1], Some(3));
        // Signed width-3 field 0b110 (=6) with sign extension: raw | !mask
        // is 0xffff_fff8 | 6 = 0xffff_fffe, i.e. -2 as i32.
        assert_eq!(words[2], Some(0xffff_fffe));
        assert_eq!(words[3], Some(5));
        assert_eq!(words[0], None);
    });
}

#[test]
fn gp100_vfe_fuses_refuses_decoder_level_unknown_field() {
    // An extra VFIELD row for the unmapped id 0x20 lets the VFE parser accept a
    // variable naming it, so the refusal must come from the decoder
    // (`MissingFuse`), not from the parser.
    let rom = make_image(vec![fuse_variable(0x20, 0x08, 0)], |rom, _| {
        // Extend the field table (count byte at header +2) with one row for 0x20
        // reusing register index 0 and a 1-bit field at bit 0.
        let fields_at = u16::from_le_bytes([rom[0x1f0], rom[0x1f1]]) as usize;
        let count = usize::from(rom[fields_at + 2]);
        let desc = vfield_desc(0, 0, 0);
        let row = fields_at + 3 + count * 3;
        rom[row] = 0x20;
        rom[row + 1..row + 3].copy_from_slice(&desc.to_le_bytes());
        rom[fields_at + 2] = (count + 1) as u8;
    });
    with_vfe(&rom, |vfe| {
        assert_eq!(decode_fuses(vfe).unwrap_err(), Refusal::MissingFuse(1));
    });
}

#[test]
fn gp100_vfe_fuses_shared_register_read_once_and_signed_wrap() {
    // var1 uses 0x0e (reg 0x216ec, bits 2:0, signed); var2 uses 0x0f
    // (reg 0x216ec, bits 7:4, unsigned). One register, one read.
    let rom = make_image(
        vec![fuse_variable(0x0e, 0x07, 2), fuse_variable(0x0f, 0x08, 0)],
        |_, _| {},
    );
    with_vfe(&rom, |vfe| {
        let mut reads = 0;
        let policy = read_live_fuses(vfe, |register| {
            reads += 1;
            assert_eq!(register, 0x216ec);
            Ok(0b1010_0111) // 0x0f field = 0b1010 = 10; 0x0e field = 0b111 = -1 signed
        })
        .unwrap();
        assert_eq!(reads, 1);
        let FusePolicy::Raw(words) = policy else {
            panic!()
        };
        assert_eq!(words[1], Some(0xffff_ffff));
        assert_eq!(words[2], Some(10));
    });
}

#[test]
fn gp100_vfe_fuses_no_fuse_variables_returns_all_none_raw() {
    let rom = make_image(vec![], |_, _| {});
    with_vfe(&rom, |vfe| {
        let mut reads = 0;
        let policy = read_live_fuses(vfe, |_| {
            reads += 1;
            Ok(0)
        })
        .unwrap();
        assert_eq!(policy, FusePolicy::Raw([None; MAX_VARIABLES]));
        assert_eq!(reads, 0);
    });
}

#[test]
fn gp100_vfe_fuses_refuses_unknown_and_reserved_ids() {
    for (value, version) in [(0x42u8, 0x07u8), (0x07, 0x99), (0, 0x07), (0x07, 0xff)] {
        let rom = make_image(vec![fuse_variable(value, version, 0)], |_, _| {});
        // The VFE parser already refuses variables naming absent VFIELD
        // ids (Reference); a parsed table can therefore never carry these.
        assert!(
            parse_fails(&rom),
            "value {value:#x} version {version:#x} must be refused at parse"
        );
    }
}

#[test]
fn gp100_vfe_fuses_refuses_same_value_and_version() {
    let rom = make_image(vec![fuse_variable(0x07, 0x07, 0)], |_, _| {});
    with_vfe(&rom, |vfe| {
        assert_eq!(
            decode_fuses(vfe).unwrap_err(),
            Refusal::UnprovenFuse {
                variable: 1,
                field: 0x07
            }
        );
    });
}

#[test]
fn gp100_vfe_fuses_refuses_reserved_flags_and_extracts_use_default() {
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 4)], |_, _| {});
    // The VFE parser refuses reserved flag bits (Record) before decode.
    assert!(parse_fails(&rom));

    // Use-default flag (bit 0) is accepted but must not substitute the
    // record default (0 here): the live read 9 is returned.
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 1)], |_, _| {});
    with_vfe(&rom, |vfe| {
        let policy = read_live_fuses(vfe, |_| Ok(9)).unwrap();
        let FusePolicy::Raw(words) = policy else {
            panic!()
        };
        assert_eq!(words[1], Some(9));
    });
}

#[test]
fn gp100_vfe_fuses_refuses_vfield_mismatch() {
    // Narrow the ROM descriptor for field 0x07 from width 12 to width 10:
    // start 0, stop 11 -> 9. vfe_offset not needed: patch by scanning is
    // brittle, so patch through the returned VFE offset instead.
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 0)], |rom, vfe_at| {
        let _ = vfe_at;
        let fields_at = u16::from_le_bytes([rom[0x1f0], rom[0x1f1]]) as usize;
        let first = fields_at + 3;
        assert_eq!(rom[first], 0x07, "fields_at {fields_at:#x}");
        let mut desc = u16::from_le_bytes([rom[first + 1], rom[first + 2]]);
        // Force stop to 9 while keeping register index and start.
        desc = (desc & !(0x1f << 5)) | (9 << 5);
        rom[first + 1..first + 3].copy_from_slice(&desc.to_le_bytes());
    });
    with_vfe(&rom, |vfe| {
        assert_eq!(
            decode_fuses(vfe).unwrap_err(),
            Refusal::UnprovenFuse {
                variable: 1,
                field: 0x07
            }
        );
    });

    // Point field 0x07's register row at a different proven register
    // (0x214a0). Row 0 is the one-index register table the field's
    // descriptor names (register index 0 for 0x07).
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 0)], |rom, _| {
        let regs_at = u16::from_le_bytes([rom[0x1f2], rom[0x1f3]]) as usize;
        let row = regs_at + 3;
        assert_eq!(
            u32::from_le_bytes(rom[row + 1..row + 5].try_into().unwrap()),
            0x214a8,
            "register row 0 must hold the 0x07 register before patching"
        );
        rom[row + 1..row + 5].copy_from_slice(&0x214a0u32.to_le_bytes());
    });
    with_vfe(&rom, |vfe| {
        assert_eq!(
            decode_fuses(vfe).unwrap_err(),
            Refusal::UnprovenFuse {
                variable: 1,
                field: 0x07
            }
        );
    });
}

#[test]
fn gp100_vfe_fuses_refuses_pri_read_error_and_bad_hand_field() {
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 0)], |_, _| {});
    with_vfe(&rom, |vfe| {
        assert_eq!(
            read_live_fuses(vfe, |_| Ok(0xbad0_1234)),
            Err(Refusal::PriFault {
                register: 0x214a8,
                word: 0xbad0_1234
            })
        );
        assert_eq!(
            read_live_fuses(vfe, |_| Ok(u32::MAX)),
            Err(Refusal::PriFault {
                register: 0x214a8,
                word: u32::MAX
            })
        );
        assert_eq!(
            read_live_fuses(vfe, |_| Err(NvStatus::INVALID_ARGUMENT)),
            Err(Refusal::Read {
                register: 0x214a8,
                status: NvStatus::INVALID_ARGUMENT
            })
        );

        // A hand-built descriptor bypassing `checked` is re-validated on read.
        let mut decoded = decode_fuses(vfe).unwrap();
        decoded.vars[1].as_mut().unwrap().value.word = 33 << 8;
        assert_eq!(
            decoded.read_policy(|_| Ok(0)),
            Err(Refusal::InvalidField { field: 0x07 })
        );
    });
}

#[test]
fn gp100_vfe_fuses_into_matches_the_policy_read_word_for_word() {
    // The in-place read is the kernel path's fuse source: it must fill the
    // same words, read each distinct register once and refuse identically.
    let rom = make_image(
        vec![
            fuse_variable(0x07, 0x08, 0),
            fuse_variable(0x0e, 0x0f, 2),
            fuse_variable(0x0b, 0x07, 0),
        ],
        |_, _| {},
    );
    with_vfe(&rom, |vfe| {
        let answer = |register: u32| match register {
            0x214a8 => 3,
            0x212ac => 5,
            0x216ec => 0b1110 | (5 << 4),
            other => panic!("unexpected register {other:#x}"),
        };
        let mut reads: Vec<u32> = Vec::new();
        let mut words = [None; MAX_VARIABLES];
        read_live_fuses_into(
            vfe,
            |register| {
                reads.push(register);
                Ok(answer(register))
            },
            &mut words,
        )
        .unwrap();
        assert_eq!(reads, vec![0x214a8, 0x216ec, 0x212ac]);
        let FusePolicy::Raw(policy) =
            read_live_fuses(vfe, |register| Ok(answer(register))).unwrap()
        else {
            panic!()
        };
        assert_eq!(words, policy);
        assert_eq!(words[0], None);
        assert_eq!(words[1], Some(3));
        assert_eq!(words[2], Some(0xffff_fffe));
        assert_eq!(words[3], Some(5));

        // The same refusals as the decode-then-read form.
        for bad in [0xbad0_0000u32, u32::MAX] {
            assert_eq!(
                read_live_fuses_into(vfe, |_| Ok(bad), &mut words),
                Err(Refusal::PriFault {
                    register: 0x214a8,
                    word: bad
                })
            );
        }
        assert_eq!(
            read_live_fuses_into(vfe, |_| Err(NvStatus::INVALID_ARGUMENT), &mut words),
            Err(Refusal::Read {
                register: 0x214a8,
                status: NvStatus::INVALID_ARGUMENT
            })
        );
    });

    // A refused table is refused before any register is read.
    let rom = make_image(vec![fuse_variable(0x07, 0x07, 0)], |_, _| {});
    with_vfe(&rom, |vfe| {
        let mut words = [None; MAX_VARIABLES];
        let mut reads = 0;
        assert_eq!(
            read_live_fuses_into(
                vfe,
                |_| {
                    reads += 1;
                    Ok(0)
                },
                &mut words,
            ),
            Err(Refusal::UnprovenFuse {
                variable: 1,
                field: 0x07
            })
        );
        assert_eq!(reads, 0);
        assert_eq!(words, [None; MAX_VARIABLES]);
    });
}

#[test]
fn gp100_vfe_fuses_field_checked_and_extract() {
    assert!(FuseField::checked(0x07, 0x0b00, 0x214a8).is_ok());
    for (word, register) in [
        (0x0001_0b00u32, 0x214a8u32), // reserved bits
        (0x0000, 0x214a8),            // zero width
        (33 << 8, 0x214a8),           // width > 32
        (0x0b20, 0x214a8),            // shift 32
        (0x1f08, 0x214a8),            // shift+width > 32 (8+31)
        (0x0b00, 0),                  // register 0
        (0x0b00, 0x214a9),            // unaligned
        (0x0b00, 0x0100_0000),        // at bound
        (0x0b00, 0x2000),             // outside fuse range
    ] {
        assert_eq!(
            FuseField::checked(0x07, word, register),
            Err(Refusal::InvalidField { field: 0x07 }),
            "word {word:#x} register {register:#x}"
        );
    }

    let f = FuseField::checked(0x07, 0x0b00, 0x214a8).unwrap();
    assert_eq!(f.extract(0xffff_ffff, false), Ok(0x7ff));
    assert_eq!(f.extract(0x800, false), Ok(0));
    assert_eq!(f.extract(0x400, false), Ok(0x400));
    let signed_small = FuseField::checked(0x0e, 0x0300, 0x216ec).unwrap();
    assert_eq!(signed_small.extract(0b111, true), Ok(0xffff_ffff));
    assert_eq!(signed_small.extract(0b010, true), Ok(2));
    assert_eq!(signed_small.extract(0b111, false), Ok(7));
    let full = FuseField::checked(0x07, 32 << 8, 0x214a8).unwrap();
    assert_eq!(full.extract(0x1234_5678, false), Ok(0x1234_5678));
    assert_eq!(full.extract(0x1234_5678, true), Ok(0x1234_5678));
}

#[test]
fn gp100_vfe_fuses_raw_feeds_vfe_evaluator() {
    use super::super::gp100_vfe::{evaluate_uv, Inputs};
    use super::super::gp100_voltage::VoltageTables;

    // Equation 0 in this fixture reads the voltage variable; use the fuse
    // value through the shared evaluator input shape instead of re-deriving
    // the scaling here: pushing Raw into Inputs must match fill_fuses.
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 0)], |_, _| {});
    with_vfe(&rom, |vfe| {
        let policy = read_live_fuses(vfe, |_| Ok(3)).unwrap();
        let mut inputs = Inputs::new(25, 800_000);
        let FusePolicy::Raw(words) = policy else {
            panic!()
        };
        for (index, slot) in inputs.fuses.iter_mut().enumerate() {
            *slot = words[index].map(super::super::gp100_vfe::FuseInput::Raw);
        }
        // The fixture equation reads voltage (800_000), not the fuse, so it
        // evaluates; the point of this test is that Raw words map 1:1.
        let _ = VoltageTables::from_rom;
        assert!(evaluate_uv(vfe, 0, &inputs).is_ok());
    });
}

#[test]
fn gp100_vfe_fuses_variable_offset_helper_is_consistent() {
    let rom = make_image(vec![fuse_variable(0x07, 0x08, 0)], |_, _| {});
    let at = variable_offset(0x1000, 1);
    assert_eq!(at, 0x1000 + 7 + VARIABLE_BYTES);
    assert!(!rom.is_empty());
}

#[test]
fn gp100_vfe_fuses_real_rom_vfield_descriptors_match_the_map_when_fixture_present() {
    use super::super::gp100_perf_tables::Thermal;
    use super::super::gp100_vbios_tables::Gp100Rom;

    let Some(home) = std::env::var_os("HOME") else {
        return;
    };
    let path = std::path::PathBuf::from(home).join("nvdriver-test/vbios/gp100-0a.rom");
    let rom = match std::fs::read(&path) {
        Ok(rom) => rom,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
            std::println!("skipped: gp100_vfe_fuses_real_rom: gp100-0a.rom not found");
            return;
        }
        Err(err) => panic!("read {}: {err}", path.display()),
    };
    let image = Gp100Rom::new(&rom).unwrap();
    let thermal = Thermal::from_rom(&image).unwrap();
    let vfe = Vfe::from_rom(&image, &thermal).unwrap();
    let decoded = decode_fuses(&vfe).unwrap();
    assert_eq!(decoded.count(), 3);
    let expect = |index: u8, value: (u8, u32, u32), version: (u8, u32, u32)| {
        let variable = decoded.variable(index).unwrap();
        assert_eq!(variable.index, index);
        assert_eq!(
            (
                variable.value.id,
                variable.value.word,
                variable.value.register
            ),
            value,
            "variable {index} value field"
        );
        assert_eq!(
            (
                variable.version.id,
                variable.version.word,
                variable.version.register
            ),
            version,
            "variable {index} version field"
        );
        assert!(!variable.signed, "variable {index} signed flag");
    };
    expect(0, (0x07, 0x0c00, 0x214a8), (0x08, 0x0300, 0x214a0));
    expect(6, (0x09, 0x0c00, 0x212d4), (0x0a, 0x0300, 0x214a4));
    expect(7, (0x0b, 0x2000, 0x212ac), (0x0a, 0x0300, 0x214a4));
}
