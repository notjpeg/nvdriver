//! Tesla P100 (GP100) board power sensor layout from the VBIOS and the INA3221 reading
//! conversion.
//!
//! Pure and read-only: this module parses the board's VBIOS table bytes and does the register
//! arithmetic. Nothing here touches a bus or a GPU register; the PMU `RM_PMU_UNIT_I2C` reader in
//! [`super::pmu_i2c`] takes the parsed [`Layout`] to issue read-only register RPCs.
//!
//! [A] Sensor locations in the P100 VBIOS (table formats follow nouveau's
//! `nvkm/subdev/bios/{dcb,i2c,extdev,iccsense}.c`; the P100 field values are the ones decoded in
//! #2277):
//! - DCB 4.1 (image +0x36), header length at +1 at least 23 -> CCB (I2C table, DCB+4) v4.1:
//!   header length at +1 at least 6, byte 4 bits 3:0 names the primary and byte 5 bits 3:0 the
//!   secondary CCB entry (`0x0f` = absent); entry bits 4:0 are the PMGR port. P100: primary =
//!   entry 2 = port 2, secondary = entry 1 = port 1.
//! - DCB+18 -> external device table v4.0: entry type, 8-bit address, bus (byte 2 bit 4: 0
//!   primary, 1 secondary). P100: two INA3221 (`0x4e`) at `0x40` and `0x41` on the primary bus.
//! - BIT `P` v2 +0x28 -> power sensor table v2.0: entry byte 0 type (1 = I2C device), byte 1 the
//!   external device, byte 2 bit 0 set for 8.8 fixed-point shunts, then per INA3221 input a u16
//!   shunt at +5, +7, +9 in mOhm as 8.8 fixed point (`0x0200` = 2.0 mOhm); 0 means the input is
//!   unused.
//! - BIT `P` v2 +0x3c -> power topology table v2.0 (header at least 6 bytes, entries at least
//!   22 bytes; NVIDIA's channels; channel 0 is the board power draw). Mode-0 channels carry a
//!   current-calibration slope at +6 (`0x1000` = 1.0) and offset at +10. Type-1 entries name a
//!   sensor table entry (byte 14) and an input 0..=2 (byte 15). P100: channel 3 = sensor 0
//!   input 0 (PCIe slot 12 V), channel 4 = sensor 0 input 2 (8-pin 12 V input), both with
//!   identity slope and zero offset; channel 0 carries the 400 mA offset as a u32 at +10.
//!
//! [O] Board power equals channel 3 + channel 4 + the 400 mA offset, each at the
//! current-weighted bus voltage of the two inputs (#2277: a measured fit across idle and load,
//! in mA, not a decoded table field). The parser checks every table byte this relies on and
//! refuses any other layout.

use core::ops::RangeInclusive;

/// Accepted 7-bit INA3221 addresses.
const INA3221_ADDR: RangeInclusive<u8> = 0x40..=0x43;
/// GP100 PMGR I2C ports are 0..=9.
const MAX_PORT: u8 = 10;
/// Sensor table entry type of an I2C sensor.
const RAIL_I2C: u8 = 1;
/// External device table type of an INA3221.
const EXTDEV_INA3221: u8 = 0x4e;
/// The topology channels that make up the board power.
const TOPOLOGY_BOARD: [u32; 2] = [3, 4];
/// The topology channel carrying the current offset.
const TOPOLOGY_TOTAL: u32 = 0;
/// CCB default-bus value meaning no bus is selected.
const CCB_DEFAULT_NONE: u8 = 0x0f;
/// Identity current-calibration slope (`SFXP4_12`, 1.0).
const IDENTITY_SLOPE: u32 = 0x1000;

/// One INA3221 as the VBIOS places it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sensor {
    /// 7-bit I2C address.
    pub addr: u8,
    /// Shunt per input in mOhm, 8.8 fixed point; 0 = input not used.
    pub shunt_q8: [u16; 3],
}

/// One INA3221 board input: `sensor` indexes [`Layout::sensors`], `input` is 0..=2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Input {
    pub sensor: u8,
    pub input: u8,
}

/// The P100 board power layout: the PMGR I2C port, its two INA3221s, the two board inputs and
/// the current offset added to their power.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub port: u8,
    pub sensors: [Sensor; 2],
    /// The inputs whose sum is the board power (topology channels 3 and 4).
    pub board: [Input; 2],
    /// The fixed current added to them (topology channel 0, +10), mA.
    pub board_offset_ma: u16,
}

/// Why a VBIOS image is not the supported P100 board power layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// A VBIOS byte could not be read.
    Unreadable,
    /// No BIT `P` v2 token reaching the topology pointer.
    Bit,
    /// DCB is not 4.1 with its signature and a header of at least 23 bytes.
    Dcb,
    /// CCB is not v4.1 with a 6-byte header and 4-byte entries, or a selected default bus is
    /// absent (`0x0f`) or has no I2C port below 10.
    Ccb,
    /// External device table is not v4.0 with 4-byte entries.
    Extdev,
    /// Power sensor table is not v2.0 with a 4-byte header, entries of at least 13 bytes and
    /// 8.8 fixed-point shunts.
    SensorTable,
    /// Not exactly two I2C entries in the power sensor table.
    Rails,
    /// A sensor's external device is not an INA3221 (`0x4e`).
    NotIna3221,
    /// Addresses not two different ones in `0x40..=0x43`, or the sensors on different buses.
    Address,
    /// The topology table is not the supported P100 shape.
    Topology,
    /// A board input has no shunt, or one outside 0.25..=16 mOhm.
    Shunt,
}

/// Reads one VBIOS image byte; `None` when unreadable.
pub trait Rom {
    fn byte(&mut self, offset: u32) -> Option<u8>;
}

impl<F: FnMut(u32) -> Option<u8>> Rom for F {
    fn byte(&mut self, offset: u32) -> Option<u8> {
        self(offset)
    }
}

fn b(rom: &mut impl Rom, at: u32) -> Result<u8, Refusal> {
    rom.byte(at).ok_or(Refusal::Unreadable)
}

/// `base + delta` without wrapping: a table pointer near `u32::MAX` must refuse.
fn next(base: u32, delta: u32, refusal: Refusal) -> Result<u32, Refusal> {
    base.checked_add(delta).ok_or(refusal)
}

fn u16_at(rom: &mut impl Rom, at: u32) -> Result<u16, Refusal> {
    let lo = b(rom, at)?;
    let hi = b(rom, next(at, 1, Refusal::Unreadable)?)?;
    Ok(u16::from_le_bytes([lo, hi]))
}

fn u32_at(rom: &mut impl Rom, at: u32) -> Result<u32, Refusal> {
    let lo = u32::from(u16_at(rom, at)?);
    let hi = u32::from(u16_at(rom, next(at, 2, Refusal::Unreadable)?)?);
    Ok(lo | hi << 16)
}

/// `(version, header, entry size, count)` of a table whose first four bytes are version,
/// header, then entry size and count (`size_first`) or count and entry size.
fn table_head(rom: &mut impl Rom, at: u32, size_first: bool) -> Result<(u8, u8, u8, u8), Refusal> {
    let (v, h) = (b(rom, at)?, b(rom, next(at, 1, Refusal::Unreadable)?)?);
    let (x, y) = (
        b(rom, next(at, 2, Refusal::Unreadable)?)?,
        b(rom, next(at, 3, Refusal::Unreadable)?)?,
    );
    Ok(if size_first {
        (v, h, x, y)
    } else {
        (v, h, y, x)
    })
}

/// Offset of entry `index` in a table with the given header and stride, without wrapping.
fn entry_at(
    base: u32,
    index: u32,
    header: u8,
    stride: u8,
    refusal: Refusal,
) -> Result<u32, Refusal> {
    let delta = index
        .checked_mul(u32::from(stride))
        .and_then(|d| d.checked_add(u32::from(header)))
        .ok_or(refusal)?;
    next(base, delta, refusal)
}

/// The data offset of BIT token `P` version 2 when it is at least `min` bytes long.
fn bit_perf(rom: &mut impl Rom, min: u16) -> Result<u32, Refusal> {
    let mut off = 0u32;
    while off + 12 <= 0x1000 {
        if b(rom, off)? == 0xff
            && b(rom, off + 1)? == 0xb8
            && b(rom, off + 2)? == b'B'
            && b(rom, off + 3)? == b'I'
            && b(rom, off + 4)? == b'T'
            && b(rom, off + 5)? == 0
        {
            let header = u32::from(b(rom, next(off, 8, Refusal::Bit)?)?);
            let token = u32::from(b(rom, next(off, 9, Refusal::Bit)?)?);
            let count = u32::from(b(rom, next(off, 10, Refusal::Bit)?)?);
            if header < 12 || token < 6 || count > 64 {
                return Err(Refusal::Bit);
            }
            for i in 0..count {
                let p = entry_at(off, i, header as u8, token as u8, Refusal::Bit)?;
                if b(rom, p)? == b'P' && b(rom, next(p, 1, Refusal::Bit)?)? == 2 {
                    if u16_at(rom, next(p, 2, Refusal::Bit)?)? < min {
                        return Err(Refusal::Bit);
                    }
                    return Ok(u32::from(u16_at(rom, next(p, 4, Refusal::Bit)?)?));
                }
            }
            return Err(Refusal::Bit);
        }
        off += 1;
    }
    Err(Refusal::Bit)
}

/// Finds the two INA3221s, their port and shunts, and the board inputs from the VBIOS image
/// (image 0 at offset 0, as the PROM window reads it). Reads only.
#[inline(never)]
pub fn parse_layout(rom: &mut impl Rom) -> Result<Layout, Refusal> {
    let perf = bit_perf(rom, 0x40)?;
    // DCB 4.1 with its signature and header covering the CCB (+4) and external devices (+18)
    // pointers.
    let dcb = u32::from(u16_at(rom, 0x36)?);
    if dcb == 0
        || b(rom, dcb)? != 0x41
        || b(rom, next(dcb, 1, Refusal::Dcb)?)? < 23
        || u32_at(rom, next(dcb, 6, Refusal::Dcb)?)? != 0x4edc_bdcb
    {
        return Err(Refusal::Dcb);
    }
    // CCB v4.1, 6-byte header, 4-byte entries.
    let ccb = u32::from(u16_at(rom, next(dcb, 4, Refusal::Dcb)?)?);
    if ccb == 0 {
        return Err(Refusal::Ccb);
    }
    let (ccb_ver, ccb_hdr, ccb_size, ccb_count) = table_head(rom, ccb, false)?;
    if ccb_ver != 0x41 || ccb_hdr < 6 || ccb_size != 4 {
        return Err(Refusal::Ccb);
    }
    let primary_default = b(rom, next(ccb, 4, Refusal::Ccb)?)?;
    let secondary_default = b(rom, next(ccb, 5, Refusal::Ccb)?)?;
    // External devices v4.0, 4-byte entries (header: version, header, count, size).
    let ext = u32::from(u16_at(rom, next(dcb, 18, Refusal::Dcb)?)?);
    if ext == 0 {
        return Err(Refusal::Extdev);
    }
    let (ext_ver, ext_hdr, ext_size, ext_count) = table_head(rom, ext, false)?;
    if ext_ver != 0x40 || ext_hdr < 4 || ext_size != 4 {
        return Err(Refusal::Extdev);
    }
    // Power sensor table v2.0 (header: version, header, size, count).
    let st = u32_at(rom, next(perf, 0x28, Refusal::Bit)?)?;
    if st == 0 {
        return Err(Refusal::SensorTable);
    }
    let (st_ver, st_hdr, st_size, st_count) = table_head(rom, st, true)?;
    if st_ver != 0x20 || st_hdr < 4 || st_size < 13 || st_count == 0 || st_count > 16 {
        return Err(Refusal::SensorTable);
    }
    let entry = |i: u32| entry_at(st, i, st_hdr, st_size, Refusal::SensorTable);
    let mut rails = [0u8; 2];
    let mut n = 0usize;
    for i in 0..st_count {
        if b(rom, entry(u32::from(i))?)? == RAIL_I2C {
            if n == 2 {
                return Err(Refusal::Rails);
            }
            rails[n] = i;
            n += 1;
        }
    }
    if n != 2 {
        return Err(Refusal::Rails);
    }
    let mut sensors = [Sensor::default(); 2];
    let mut bus = [0u8; 2];
    for (k, &rail) in rails.iter().enumerate() {
        let e = entry(u32::from(rail))?;
        if b(rom, next(e, 2, Refusal::SensorTable)?)? & 0x01 == 0 {
            return Err(Refusal::SensorTable);
        }
        let dev = b(rom, next(e, 1, Refusal::SensorTable)?)?;
        if dev >= ext_count {
            return Err(Refusal::NotIna3221);
        }
        let d = entry_at(ext, u32::from(dev), ext_hdr, 4, Refusal::Extdev)?;
        if b(rom, d)? != EXTDEV_INA3221 {
            return Err(Refusal::NotIna3221);
        }
        let addr8 = b(rom, next(d, 1, Refusal::Extdev)?)?;
        bus[k] = (b(rom, next(d, 2, Refusal::Extdev)?)? >> 4) & 1;
        sensors[k].addr = addr8 >> 1;
        for (c, shunt) in sensors[k].shunt_q8.iter_mut().enumerate() {
            *shunt = u16_at(rom, next(e, 5 + 2 * c as u32, Refusal::SensorTable)?)?;
        }
        if addr8 & 1 != 0 || !INA3221_ADDR.contains(&sensors[k].addr) {
            return Err(Refusal::Address);
        }
    }
    if sensors[0].addr == sensors[1].addr || bus[0] != bus[1] {
        return Err(Refusal::Address);
    }
    // The bus names the CCB entry (nouveau `nvkm_i2c_bus_find`); its bits 4:0 are the port.
    let index = if bus[0] == 0 {
        primary_default & 0x0f
    } else {
        secondary_default & 0x0f
    };
    if index == CCB_DEFAULT_NONE || index >= ccb_count {
        return Err(Refusal::Ccb);
    }
    let ccb_entry = entry_at(ccb, u32::from(index), ccb_hdr, ccb_size, Refusal::Ccb)?;
    let port = (u32_at(rom, ccb_entry)? & 0x1f) as u8;
    if port >= MAX_PORT {
        return Err(Refusal::Ccb);
    }
    // Topology v2.0 (header: version, header, size, count).
    let tp = u32_at(rom, next(perf, 0x3c, Refusal::Bit)?)?;
    if tp == 0 {
        return Err(Refusal::Topology);
    }
    let (tp_ver, tp_hdr, tp_size, tp_count) = table_head(rom, tp, true)?;
    if tp_ver != 0x20 || tp_hdr < 6 || tp_size < 22 || u32::from(tp_count) <= TOPOLOGY_BOARD[1] {
        return Err(Refusal::Topology);
    }
    let channel = |i: u32| entry_at(tp, i, tp_hdr, tp_size, Refusal::Topology);
    let total = channel(TOPOLOGY_TOTAL)?;
    let board_offset_ma = u32_at(rom, next(total, 10, Refusal::Topology)?)?;
    if b(rom, total)? != 2 {
        return Err(Refusal::Topology);
    }
    let board_offset_ma = u16::try_from(board_offset_ma).map_err(|_| Refusal::Topology)?;
    if board_offset_ma > 2000 {
        return Err(Refusal::Topology);
    }
    let mut board = [Input::default(); 2];
    for (k, &i) in TOPOLOGY_BOARD.iter().enumerate() {
        let c = channel(i)?;
        let (ty, rail, input) = (
            b(rom, c)?,
            b(rom, next(c, 14, Refusal::Topology)?)?,
            b(rom, next(c, 15, Refusal::Topology)?)?,
        );
        let sensor = rails.iter().position(|&r| r == rail);
        let sensor = sensor.ok_or(Refusal::Topology)?;
        if ty != 1 || input > 2 {
            return Err(Refusal::Topology);
        }
        // Type 1, mode 0 (the whole type byte is 1) uses +6 slope and +10 offset as channel
        // current calibration; only the identity calibration is modelled for the board total.
        if u32_at(rom, next(c, 6, Refusal::Topology)?)? != IDENTITY_SLOPE
            || u32_at(rom, next(c, 10, Refusal::Topology)?)? != 0
        {
            return Err(Refusal::Topology);
        }
        let shunt = sensors[sensor].shunt_q8[usize::from(input)];
        if !(0x40..=0x1000).contains(&shunt) {
            return Err(Refusal::Shunt);
        }
        board[k] = Input {
            sensor: sensor as u8,
            input,
        };
    }
    if board[0] == board[1] {
        return Err(Refusal::Topology);
    }
    Ok(Layout {
        port,
        sensors,
        board,
        board_offset_ma,
    })
}

/// Reads the P100 layout through a 32-bit PROM-window reader: `read32(offset & !3)` returns the
/// little-endian BAR0 word at `0x30_0000 + (offset & !3)`. Reads only; a dead word (`0xbad.....`
/// or all ones) or an offset past the 1 MiB PROM window is unreadable.
#[inline(never)]
pub fn parse_layout_from_prom(
    mut read32: impl FnMut(u32) -> Option<u32>,
) -> Result<Layout, Refusal> {
    let mut rom = |off: u32| -> Option<u8> {
        if off >= 0x10_0000 {
            return None;
        }
        let word = read32(off & !3)?;
        if word == u32::MAX || word >> 20 == 0xbad {
            return None;
        }
        Some((word >> ((off & 3) * 8)) as u8)
    };
    parse_layout(&mut rom)
}

// ----------------------------------------------------------------------------- INA3221

/// Configuration register (read-only in this code; it is never written).
pub const REG_CONFIG: u8 = 0x00;
/// Manufacturer ID register.
pub const REG_MFG_ID: u8 = 0xfe;
/// Die ID register.
pub const REG_DIE_ID: u8 = 0xff;
/// Texas Instruments manufacturer ID.
pub const MFG_ID_TI: u16 = 0x5449;
/// INA3221 die ID.
pub const DIE_ID_INA3221: u16 = 0x3220;

/// Shunt and bus voltage registers of input 0..=2 (`0x01 + 2i`, `0x02 + 2i`).
pub const fn shunt_reg(input: u8) -> u8 {
    1 + 2 * input
}
pub const fn bus_reg(input: u8) -> u8 {
    2 + 2 * input
}

/// The only register pointers this code ever sends: configuration (read here, never written),
/// the six voltage registers and the two ID registers. All are read-only or only read.
pub const fn allowed_pointer(reg: u8) -> bool {
    matches!(reg, 0x00..=0x06 | REG_MFG_ID | REG_DIE_ID)
}

/// A configuration register this code can use: continuous shunt and bus conversion (mode 7)
/// with `input` enabled (bit 14 - input).
pub const fn config_converts(config: u16, input: u8) -> bool {
    input <= 2 && config & 0x7 == 0x7 && config & (1 << (14 - input)) != 0
}

/// One input's raw shunt and bus voltage register words.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reading {
    pub shunt_raw: u16,
    pub bus_raw: u16,
}

impl Reading {
    /// Shunt voltage in µV (signed, bits 15:3, 40 µV per step).
    pub const fn shunt_uv(&self) -> i32 {
        ((self.shunt_raw as i16) >> 3) as i32 * 40
    }
    /// Bus voltage in mV (bits 15:3, 8 mV per step; negative reads as 0).
    pub const fn bus_mv(&self) -> u32 {
        let v = (self.bus_raw as i16) >> 3;
        if v < 0 {
            0
        } else {
            v as u32 * 8
        }
    }
    /// Current in mA through a shunt of `shunt_q8` / 256 mΩ (negative reads as 0).
    pub const fn current_ma(&self, shunt_q8: u16) -> u32 {
        let uv = self.shunt_uv();
        if uv <= 0 || shunt_q8 == 0 {
            0
        } else {
            ((uv as u64 * 256) / shunt_q8 as u64) as u32
        }
    }
    /// Power in mW.
    pub const fn power_mw(&self, shunt_q8: u16) -> u32 {
        ((self.bus_mv() as u64 * self.current_ma(shunt_q8) as u64) / 1000) as u32
    }
}

/// Bus voltage a board input must show to be believed (12 V ± 10 %).
pub const BOARD_BUS_MV: RangeInclusive<u32> = 10_800..=13_200;
/// Largest board power believed (the 250 W limit with margin).
pub const BOARD_MAX_MW: u32 = 350_000;

/// Board power as NVIDIA's channel 0 computes it: both inputs plus `offset_ma` at their
/// current-weighted bus voltage. `None` when an input is malformed or has no shunt, a bus
/// voltage is not 12 V, or the result is above [`BOARD_MAX_MW`].
pub fn board_mw(layout: &Layout, readings: [Reading; 2]) -> Option<u32> {
    let mut mw = 0u64;
    let mut ma = 0u64;
    for (k, r) in readings.iter().enumerate() {
        let input = layout.board.get(k)?;
        let sensor = layout.sensors.get(usize::from(input.sensor))?;
        let q8 = *sensor.shunt_q8.get(usize::from(input.input))?;
        if q8 == 0 || !BOARD_BUS_MV.contains(&r.bus_mv()) {
            return None;
        }
        mw += u64::from(r.power_mw(q8));
        ma += u64::from(r.current_ma(q8));
    }
    // The current-weighted bus voltage; with no current, the second input's.
    let fallback = u64::from(readings[1].bus_mv());
    let mv = (mw * 1000).checked_div(ma).unwrap_or(fallback);
    let total = mw + u64::from(layout.board_offset_ma) * mv / 1000;
    (total <= u64::from(BOARD_MAX_MW)).then_some(total as u32)
}

#[cfg(test)]
#[path = "gp100_power_sensor_tests.rs"]
mod tests;
