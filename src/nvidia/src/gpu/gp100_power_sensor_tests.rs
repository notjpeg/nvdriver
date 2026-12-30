extern crate std;

use super::*;
use std::vec::Vec;

// ------------------------------------------------------------------ a VBIOS image with the tables

/// Builds an image with BIT `P` v2 and the DCB, CCB, external device, power sensor and topology
/// tables in the supported P100 shape (the decoded fields of #2277, zero elsewhere).
struct Image {
    rom: Vec<u8>,
}

const PERF: usize = 0x100;
const DCB: usize = 0x200;
const CCB: usize = 0x240;
const EXT: usize = 0x2a0;
const SENSORS: usize = 0x300;
const TOPOLOGY: usize = 0x400;

impl Image {
    fn p100() -> Self {
        let mut rom = std::vec![0u8; 0x800];
        // BIT at 0x40: header 12, token 6, one token P v2, size 0x9c, data at PERF.
        rom[0x40..0x46].copy_from_slice(&[0xff, 0xb8, b'B', b'I', b'T', 0]);
        rom[0x48] = 12;
        rom[0x49] = 6;
        rom[0x4a] = 1;
        rom[0x4c..0x52].copy_from_slice(&[b'P', 2, 0x9c, 0, PERF as u8, (PERF >> 8) as u8]);
        rom[0x36..0x38].copy_from_slice(&(DCB as u16).to_le_bytes());
        // DCB 4.1 with signature; CCB at +4, external devices at +18.
        rom[DCB] = 0x41;
        rom[DCB + 1] = 35;
        rom[DCB + 6..DCB + 10].copy_from_slice(&[0xcb, 0xbd, 0xdc, 0x4e]);
        rom[DCB + 4..DCB + 6].copy_from_slice(&(CCB as u16).to_le_bytes());
        rom[DCB + 18..DCB + 20].copy_from_slice(&(EXT as u16).to_le_bytes());
        // CCB v4.1, header 6, 15 entries of 4; primary entry 2, secondary entry 1; entry i = port i.
        rom[CCB..CCB + 6].copy_from_slice(&[0x41, 6, 15, 4, 0x02, 0x01]);
        for i in 0..15usize {
            let port: u32 = if i < 10 { i as u32 } else { 0x1f };
            rom[CCB + 6 + 4 * i..CCB + 10 + 4 * i].copy_from_slice(&port.to_le_bytes());
        }
        // External devices v4.0: INA3221 at 0x80 and 0x82 (primary bus), one other device.
        rom[EXT..EXT + 5].copy_from_slice(&[0x40, 5, 3, 4, 0]);
        rom[EXT + 5..EXT + 9].copy_from_slice(&[0x4e, 0x80, 0, 0]);
        rom[EXT + 9..EXT + 13].copy_from_slice(&[0x4e, 0x82, 0, 0]);
        rom[EXT + 13..EXT + 17].copy_from_slice(&[0x44, 0x40, 0, 0]);
        // Power sensor table v2.0 at P+0x28: header 8, entries of 21, 3 entries.
        rom[PERF + 0x28..PERF + 0x2c].copy_from_slice(&(SENSORS as u32).to_le_bytes());
        rom[SENSORS..SENSORS + 4].copy_from_slice(&[0x20, 8, 21, 3]);
        let mut img = Self { rom };
        img.rail(0, 1, 0, [0x0200, 0x0200, 0x0200]);
        img.rail(1, 1, 1, [0x0100, 0x0100, 0x0066]);
        // Topology v2.0 at P+0x3c: header 6, entries of 22, 8 entries.
        img.rom[PERF + 0x3c..PERF + 0x40].copy_from_slice(&(TOPOLOGY as u32).to_le_bytes());
        img.rom[TOPOLOGY..TOPOLOGY + 4].copy_from_slice(&[0x20, 6, 22, 8]);
        img.channel(0, 2, 0, 1);
        img.rom[TOPOLOGY + 6 + 10..TOPOLOGY + 6 + 12].copy_from_slice(&400u16.to_le_bytes());
        img.channel(3, 1, 0, 0);
        img.channel(4, 1, 0, 2);
        img
    }

    fn rail(&mut self, i: usize, ty: u8, extdev: u8, shunts: [u16; 3]) {
        let e = SENSORS + 8 + 21 * i;
        self.rom[e] = ty;
        self.rom[e + 1] = extdev;
        // Byte 2 bit 0: shunts are 8.8 fixed point.
        self.rom[e + 2] = 1;
        for (c, s) in shunts.iter().enumerate() {
            self.rom[e + 5 + 2 * c..e + 7 + 2 * c].copy_from_slice(&s.to_le_bytes());
        }
        self.rom[e + 11..e + 13].copy_from_slice(&0x7407u16.to_le_bytes());
    }

    fn channel(&mut self, i: usize, ty: u8, a: u8, b: u8) {
        let e = TOPOLOGY + 6 + 22 * i;
        self.rom[e] = ty;
        self.channel_word(i, 6, IDENTITY_SLOPE);
        self.rom[e + 14] = a;
        self.rom[e + 15] = b;
    }

    fn channel_word(&mut self, i: usize, at: usize, value: u32) {
        let e = TOPOLOGY + 6 + 22 * i + at;
        self.rom[e..e + 4].copy_from_slice(&value.to_le_bytes());
    }

    /// Declares `(header, stride)` in the topology table and moves its eight entries to the
    /// positions those dimensions imply, so only the minimum sizes can reject the table.
    fn repack_topology(&mut self, header: u8, stride: u8) {
        let entries = self.rom[TOPOLOGY + 6..TOPOLOGY + 6 + 22 * 8].to_vec();
        self.rom[TOPOLOGY + 1] = header;
        self.rom[TOPOLOGY + 2] = stride;
        self.rom[TOPOLOGY + 4..TOPOLOGY + 6 + 22 * 8].fill(0);
        for i in 0..8 {
            let src = 22 * i;
            let e = TOPOLOGY + usize::from(header) + usize::from(stride) * i;
            self.rom[e..e + 22].copy_from_slice(&entries[src..src + 22]);
        }
    }

    fn parse(&self) -> Result<Layout, Refusal> {
        let rom = &self.rom;
        parse_layout(&mut |off: u32| rom.get(off as usize).copied())
    }
}

fn p100_layout() -> Layout {
    Image::p100().parse().unwrap()
}

/// The PROM-window reader sees the same little-endian bytes as 32-bit words.
#[test]
fn prom_window_reader_gives_the_same_layout() {
    let img = Image::p100();
    let word = |off: u32| -> Option<u32> {
        let a = (off & !3) as usize;
        let mut b = [0u8; 4];
        for (i, slot) in b.iter_mut().enumerate() {
            *slot = img.rom.get(a + i).copied()?;
        }
        Some(u32::from_le_bytes(b))
    };
    assert_eq!(parse_layout_from_prom(word), Ok(p100_layout()));
    // A dead word is unreadable, not silently zero.
    let dead = |off: u32| -> Option<u32> {
        if off < 0x100 {
            Some(0xbadf_1201)
        } else {
            word(off)
        }
    };
    assert_eq!(parse_layout_from_prom(dead), Err(Refusal::Unreadable));
    let past_window = |off: u32| -> Option<u32> {
        if off >= 0x10_0000 {
            None
        } else {
            word(off)
        }
    };
    assert_eq!(parse_layout_from_prom(past_window), Ok(p100_layout()));
}

#[test]
fn the_p100_tables_give_port_2_two_sensors_and_the_board_inputs() {
    let l = p100_layout();
    assert_eq!(l.port, 2);
    let [s0, s1] = l.sensors;
    assert_eq!((s0.addr, s0.shunt_q8), (0x40, [0x200; 3]));
    assert_eq!((s1.addr, s1.shunt_q8), (0x41, [0x100, 0x100, 0x66]));
    let board = l.board.map(|i| (i.sensor, i.input));
    assert_eq!(board, [(0, 0), (0, 2)]);
    assert_eq!(l.board_offset_ma, 400);
}

#[test]
fn the_secondary_bus_selects_the_secondary_ccb_entry() {
    let mut img = Image::p100();
    // External device byte 2 bit 4 selects the secondary bus (CCB header byte 5 = entry 1).
    img.rom[EXT + 7] = 0x10;
    img.rom[EXT + 11] = 0x10;
    let l = img.parse().unwrap();
    assert_eq!(l.port, 1);
    assert_eq!(l.sensors.map(|s| s.addr), [0x40, 0x41]);
}

#[test]
fn the_absent_default_bus_sentinel_is_refused_even_with_sixteen_entries() {
    let mut img = Image::p100();
    // A 16th CCB entry keeps index 0x0f inside the table, but it is still the absent-bus
    // sentinel rather than entry 15.
    img.rom[CCB + 2] = 16;
    let entry15 = CCB + 6 + 4 * 15;
    img.rom[entry15..entry15 + 4].copy_from_slice(&2u32.to_le_bytes());
    img.rom[CCB + 4] = 0x0f;
    assert_eq!(img.parse(), Err(Refusal::Ccb));
    // The low nibble of a default byte is the selected entry (adjacent reader semantics).
    img.rom[CCB + 4] = 0x1f;
    assert_eq!(img.parse(), Err(Refusal::Ccb));
    img.rom[CCB + 4] = 0x02;
    assert_eq!(img.parse().map(|l| l.port), Ok(2));
    // The secondary default has the same sentinel.
    img.rom[EXT + 7] = 0x10;
    img.rom[EXT + 11] = 0x10;
    img.rom[CCB + 5] = 0x0f;
    assert_eq!(img.parse(), Err(Refusal::Ccb));
    img.rom[CCB + 5] = 0x01;
    assert_eq!(img.parse().map(|l| l.port), Ok(1));
}

#[test]
fn layouts_that_are_not_the_recorded_one_are_refused() {
    let refused = |f: &dyn Fn(&mut Image)| {
        let mut img = Image::p100();
        f(&mut img);
        img.parse().err().unwrap()
    };
    assert_eq!(refused(&|i| i.rom[0x4d] = 1), Refusal::Bit);
    assert_eq!(refused(&|i| i.rom[DCB] = 0x40), Refusal::Dcb);
    // DCB header too short for the CCB (+4) and external devices (+18) pointers.
    assert_eq!(refused(&|i| i.rom[DCB + 1] = 22), Refusal::Dcb);
    assert_eq!(refused(&|i| i.rom[CCB] = 0x42), Refusal::Ccb);
    // CCB v4.1 needs its 6-byte header, and the primary entry must have an I2C port.
    assert_eq!(refused(&|i| i.rom[CCB + 1] = 5), Refusal::Ccb);
    assert_eq!(refused(&|i| i.rom[CCB + 6 + 8] = 0x1f), Refusal::Ccb);
    assert_eq!(refused(&|i| i.rom[EXT] = 0x30), Refusal::Extdev);
    assert_eq!(refused(&|i| i.rom[SENSORS] = 0x10), Refusal::SensorTable);
    // The sensor table header is 4 bytes and its entries must use fixed-point shunts.
    assert_eq!(refused(&|i| i.rom[SENSORS + 1] = 3), Refusal::SensorTable);
    assert_eq!(
        refused(&|i| i.rom[SENSORS + 8 + 2] = 0),
        Refusal::SensorTable
    );
    // A third I2C sensor, or only one.
    assert_eq!(refused(&|i| i.rail(2, 1, 2, [0x100, 0, 0])), Refusal::Rails);
    assert_eq!(refused(&|i| i.rail(1, 2, 1, [0x100, 0, 0])), Refusal::Rails);
    // A sensor pointing at the type-0x44 device.
    let other = refused(&|i| i.rail(1, 1, 2, [0x100, 0, 0]));
    assert_eq!(other, Refusal::NotIna3221);
    // Same address twice, an address outside 0x40..=0x43, sensors on different buses.
    assert_eq!(refused(&|i| i.rom[EXT + 10] = 0x80), Refusal::Address);
    assert_eq!(refused(&|i| i.rom[EXT + 10] = 0x90), Refusal::Address);
    assert_eq!(refused(&|i| i.rom[EXT + 11] = 0x10), Refusal::Address);
    // Topology: too short a header or entry even with the entries at the declared positions,
    // channel 0 not derived, a board channel not a sensor input, or naming a missing one. The
    // recorded dimensions are the passing control for the repacked layout.
    let mut packed = Image::p100();
    packed.repack_topology(6, 22);
    assert_eq!(packed.parse(), Ok(p100_layout()));
    assert_eq!(refused(&|i| i.repack_topology(5, 22)), Refusal::Topology);
    assert_eq!(refused(&|i| i.repack_topology(6, 21)), Refusal::Topology);
    assert_eq!(refused(&|i| i.channel(0, 1, 0, 1)), Refusal::Topology);
    assert_eq!(refused(&|i| i.channel(3, 2, 0, 0)), Refusal::Topology);
    assert_eq!(refused(&|i| i.channel(4, 1, 2, 2)), Refusal::Topology);
    assert_eq!(refused(&|i| i.channel(4, 1, 0, 0)), Refusal::Topology);
    // Channel 3 and 4 current calibration must be the identity: slope 0x1000, offset 0.
    assert_eq!(
        refused(&|i| i.channel_word(3, 6, 0x2000)),
        Refusal::Topology
    );
    assert_eq!(refused(&|i| i.channel_word(4, 6, 0)), Refusal::Topology);
    assert_eq!(refused(&|i| i.channel_word(3, 10, 1)), Refusal::Topology);
    assert_eq!(
        refused(&|i| i.channel_word(4, 10, 0xffff_ffff)),
        Refusal::Topology
    );
    // Channel 0's offset is four bytes; the upper half is not discarded, and it stays <= 2000 mA.
    assert_eq!(
        refused(&|i| i.rom[TOPOLOGY + 6 + 12] = 1),
        Refusal::Topology
    );
    assert_eq!(
        refused(&|i| {
            let e = TOPOLOGY + 6 + 10;
            i.rom[e..e + 2].copy_from_slice(&2001u16.to_le_bytes());
        }),
        Refusal::Topology
    );
    // A board input without a shunt, or a shunt outside 0.25..=16 mOhm.
    assert_eq!(
        refused(&|i| i.rail(0, 1, 0, [0x200, 0x200, 0])),
        Refusal::Shunt
    );
    assert_eq!(
        refused(&|i| i.rail(0, 1, 0, [0x3f, 0x200, 0x200])),
        Refusal::Shunt
    );
    assert_eq!(
        refused(&|i| i.rail(0, 1, 0, [0x1001, 0x200, 0x200])),
        Refusal::Shunt
    );
    // An unreadable byte.
    let img = Image::p100();
    let rom = &img.rom;
    let mut holed = |off: u32| {
        if off == SENSORS as u32 {
            None
        } else {
            rom.get(off as usize).copied()
        }
    };
    assert_eq!(parse_layout(&mut holed), Err(Refusal::Unreadable));
}

// ------------------------------------------------------------------ the arithmetic

/// Register words for a current through a shunt and a bus voltage.
fn reading(ma: u32, mv: u32, q8: u16) -> Reading {
    let steps = ma * u32::from(q8) / 256 / 40;
    raw((steps << 3) as u16, ((mv / 8) << 3) as u16)
}

fn raw(shunt_raw: u16, bus_raw: u16) -> Reading {
    Reading { shunt_raw, bus_raw }
}

#[test]
fn the_conversions_follow_the_ina3221_steps() {
    let r = raw(108 << 3, 1541 << 3);
    assert_eq!(r.shunt_uv(), 4320);
    assert_eq!(r.bus_mv(), 12_328);
    assert_eq!(r.current_ma(0x200), 2160);
    assert_eq!(r.current_ma(0x100), 4320);
    assert_eq!(r.power_mw(0x200), 26_628);
    // Negative shunt voltage and a negative bus word read as 0; an unused input gives 0.
    let neg = raw((-5i16 << 3) as u16, 0x8000);
    assert_eq!((neg.current_ma(0x200), neg.bus_mv()), (0, 0));
    assert_eq!(r.current_ma(0), 0);
}

/// Board power for (mA, mV) on the two board inputs, through 2 mΩ.
fn board(l: &Layout, slot: (u32, u32), pin8: (u32, u32)) -> Option<u32> {
    let r = |(ma, mv)| reading(ma, mv, 0x200);
    board_mw(l, [r(slot), r(pin8)])
}

#[test]
fn board_power_matches_nvidias_channel_0_idle_and_under_load() {
    let l = p100_layout();
    // Idle (NVIDIA: channel 0 34025 mW): slot 200 mA at 12.336 V, 8-pin 2160 mA at 12.328 V.
    let idle = board(&l, (200, 12_336), (2160, 12_328)).unwrap();
    assert!(idle.abs_diff(34_025) <= 2, "{idle}");
    // Under load (NVIDIA: 143664 mW): 2520 mA at 12.304 V, 8780 mA at 12.272 V.
    let load = board(&l, (2520, 12_304), (8780, 12_272)).unwrap();
    assert!(load.abs_diff(143_664) <= 3, "{load}");
    // No current: the offset at the 8-pin input's voltage.
    assert_eq!(board(&l, (0, 12_000), (0, 12_000)), Some(4800));
}

#[test]
fn board_power_needs_12_volts_and_a_believable_total() {
    let l = p100_layout();
    assert_eq!(board(&l, (200, 3_300), (2000, 12_300)), None);
    assert_eq!(board(&l, (200, 12_300), (2000, 0)), None);
    // 40 A on the 8-pin input is past 350 W.
    let big = raw(0x7ff8, 1540 << 3);
    assert_eq!(board_mw(&l, [reading(200, 12_300, 0x200), big]), None);
}

#[test]
fn board_power_refuses_a_malformed_layout() {
    let l = p100_layout();
    let slot = reading(200, 12_336, 0x200);
    let pin8 = reading(2160, 12_328, 0x200);
    let mut bad = l;
    bad.board[0].input = 3;
    assert_eq!(board_mw(&bad, [slot, pin8]), None);
    bad = l;
    bad.board[1].sensor = 2;
    assert_eq!(board_mw(&bad, [slot, pin8]), None);
    bad = l;
    bad.sensors[0].shunt_q8[0] = 0;
    assert_eq!(board_mw(&bad, [slot, pin8]), None);
}

#[test]
fn only_the_listed_pointers_and_a_converting_configuration_pass() {
    for reg in 0u8..=255 {
        assert_eq!(allowed_pointer(reg), reg <= 6 || reg >= 0xfe, "{reg:#x}");
    }
    // Power-on default and the VBIOS value convert on all inputs.
    for cfg in [0x7127u16, 0x7407] {
        assert!((0..3).all(|i| config_converts(cfg, i)));
    }
    assert!(!config_converts(0x7127, 3));
    assert!(!config_converts(0x7120, 0)); // power-down mode
    assert!(!config_converts(0x7125, 0)); // shunt only, continuous
    assert!(!config_converts(0x3127, 0)); // input 1 off
    assert!(config_converts(0x3127, 2));
}
