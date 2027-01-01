//! Pure GP100 (Tesla P100, `10de:15f8`) ECC state decode for `0x2080012f` and `0xc0e10108`,
//! and the GP100 place rules for `0x2080b402`.
//!
//! [A] Static reading of stock 580.178.04 (`nv-kernel.o_binary`). GP100 does not use the
//! GV100/Turing FECS ECC register `0x409660`; it reads `0x409658`:
//!
//! - `_nv044344rm` / `_nv044316rm` (via `_nv044619rm`) give `FB+0x8cba = fecs[15] | fecs[19]`
//!   and `FB+0x8cbb = fecs[19] & fecs[16]`. `fecs[12]` is read and discarded by `_nv044619rm`.
//! - `_nv044317rm` sets `FB+0x1330 = 1` on a physical GPU when `0x9a050c` bit 4 is set.
//!   `_nv005807rm` hardwires `FB+0x1332 = 1` on GP100.
//! - `_nv044321rm` reads `0x9a0470`: bit 0 becomes `FB+0x8cf2`, bit 6 is unused by
//!   `_nv044618rm`, and bit 0 of the child object field `0x318` becomes `FB+0x8cb9`. That child
//!   field is not identified statically; it is supplied as
//!   [`Gp100EccOverrides::child_318_bit0`].
//! - `_nv044610rm` builds units 0/1: unit 0 = `a && (!c || d)`, unit 1 = `b || (c && d)` with
//!   `a = 0x9a0470[0]`, `b = child_318[0]`, `c = 0x8cba`, `d = 0x8cbb`; supported bytes are
//!   `FB+0x1330` / `FB+0x1332`.
//! - `_nv031925rm` / `_nv031929rm` / `_nv031931rm` build units 3/7/8 from FECS bits 3&0, 7&4
//!   and 11&8, falling back to GPU config bytes `0x28b` / `0x29f` / `0x2a1` only when the
//!   primary FECS bit is clear. Supported bytes are config bytes `0x28c` / `0x2a0` / `0x2a2`.
//! - `_nv029290rm` (`0xc0e10108`) is independent of FECS: bit 0 = `FB+0x1330`, bit 1 =
//!   `FB+0x1332`.
//!
//! `0x9a050c` bit 0 is **not** a GP100 ECC state input: fail closed rather than falling back to
//! it (no `ecc_enabled` / `ecc_raw_enabled` fallback for GP100).
//!
//! Caveats:
//! - The commit path of `_nv044618rm` is not modelled. Its early exits leave the previous
//!   `FB+0x8cf2`/`FB+0x8cb9` values in place, and its registry keys `RMEnableL1ECC`,
//!   `RMEnableSMECC`, `RMEnableSHMECC` and `RMNoECCFuseCheck` plus the VBIOS gate (config
//!   `0x2c2`, `0x53c`) decide whether GPU config bytes `0x288..0x2a2` are copied and whether
//!   the overrides are set. [`Gp100EccOverrides`] takes those derived bytes as inputs.
//! - [`Gp100EccConfigBytes`] decodes the six GPU config bytes `0x28b`/`0x28c`/`0x29f`/`0x2a0`/
//!   `0x2a1`/`0x2a2` into [`Gp100EccOverrides`]. Stock's GraphicsManager property binder
//!   `_nv005783rm` selects the source bytes from the chip HAL selector: GP100's selector
//!   `0x1d` sets `0x28c`/`0x2a0`/`0x2a2`, and `_nv044618rm` copies them into the override
//!   bytes `0x28b`/`0x29f`/`0x2a1`. These are per-chip constants, not VBIOS or fuse data;
//!   [`Gp100EccConfigBytes::for_chip`] is the read-only provider and returns `None` for chips
//!   whose bytes are not modelled. With the GP100 bytes, [`read_gp100_ecc_activation`] still
//!   needs `0x8cba && 0x8cbb` for unit 1 because child field `0x318` is unknown, and without
//!   the bytes it keeps the exact-zero rule ([`gp100_zero_overrides_exact`]); otherwise the
//!   unit state is unknown (`None`) rather than guessed, while the independent `0xc0e10108`
//!   mask still answers from `0x9a050c` bit 4 and the hardwired `FB+0x1332`. The `0x2080012f`
//!   reply uses the observed `0x0001_0101` word for enabled GP100 records, and only the
//!   recorded Tesla P100 PCIe 16 GB (`10de:15f8`) falls back to the observed five records
//!   when the decode is unknown but ECC is on and the VBIOS gate is open.
//! - Child object field `0x318` semantics are unknown; [`Gp100EccOverrides::child_318_bit0`] is
//!   still supplied by callers, and an override decode whose FECS flags leave unit 1 dependent
//!   on it stays unknown.
//! - The formulas are static; the runtime values on a P100 were not captured in this slice and
//!   no live BAR0 access happens here.
//! - [`read_gp100_ecc_activation`] retries each failed or PRI-fault read once, like
//!   `refresh_ecc_enabled_with`, and can reuse an already-read valid `0x9a050c` word.
//!
//! `0x2080b402` on GP100 (`_nv057610rm`): units 0, 5 and 6 go to `_nv031951rm` and are
//! GPC/TPC-bounded (`_nv033002rm` gives the TPC count of a GPC). Units 8 and 9 go to
//! `_nv044862rm`, which gates unit 8 on the unit 1 record (`FB+0x1820`) and unit 9 on the unit 0
//! record (`FB+0x17f8`), answering `NV_ERR_NOT_SUPPORTED` when the record is disabled. Unit 8
//! bounds its LTC location to an active partition and its sublocation to one of the two LTC
//! slices; unit 9's FB-method bounds are not modelled. All other units that reach
//! `_nv031951rm` answer `NV_ERR_INVALID_ARGUMENT`. nvdriver has no GP100 SRAM count source, so
//! `0x2080b402` replies for units 0/5/6 keep `flags = 0`; unit 8 fills the live per-partition/
//! slice LTC counts when the live sample is valid and unit 9 fills the live FBPA DRAM counts.
//!
//! Follow-ups for `0x2080b402` outside this slice:
//! - Unit 9 also checks FB-method location/sublocation bounds (`FB+0xb10`, `0xb28`, `0xb30`,
//!   `FB+0x1348`) and reads records (`FB+0x18c0`); those need a wider FB topology/record model,
//!   so an enabled unit 9 answers `OK` here.
//! - Unit 6 checks its request word `+0xc` against FB method `0x9e8`; only its GPC/TPC bounds
//!   are checked here.
//! - Units `0x19`/`0x1a` and the Nvlink dispatch for `0x20..0x23` are not modelled.

use super::bar0_poll::is_pri_fault_word;
use crate::rmapi::gpu::GrFloorsweeping;
use crate::rmapi::status;

/// FECS ECC readout register on GP100 (`_nv044344rm`, `_nv044316rm`, `_nv031925rm`,
/// `_nv031929rm`, `_nv031931rm`). Not the GV100/Turing `0x409660`.
pub const FECS_ECC_READOUT: u64 = 0x40_9658;
/// FBPA register read by `_nv044321rm` (through the `0x9a0000 + 0x470` broadcast mapping).
pub const FBPA_ECC_STATE: u64 = 0x9a_0470;
/// FBPA ECC control read by `_nv044317rm`; bit 4 sets `FB+0x1330` on a physical GPU.
pub const FBPA_ECC_CONTROL: u64 = 0x9a_050c;

/// GPU config bytes, child field and virtual-GPU inputs the pure decode needs beyond the three
/// registers and the two FB flags.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Gp100EccOverrides {
    /// GPU config byte `+0x1fb8+0x28b` (`_nv031925rm`): unit 3 enabled when FECS bit 3 is clear.
    pub unit3_override_28b: bool,
    /// GPU config byte `+0x1fb8+0x29f` (`_nv031929rm`): unit 7 enabled when FECS bit 7 is clear.
    pub unit7_override_29f: bool,
    /// GPU config byte `+0x1fb8+0x2a1` (`_nv031931rm`): unit 8 enabled when FECS bit 11 is clear.
    pub unit8_override_2a1: bool,
    /// GPU config byte `+0x1fb8+0x28c`: unit 3 record supported byte (`!= 0`).
    pub unit3_supported_28c: bool,
    /// GPU config byte `+0x1fb8+0x2a0`: unit 7 record supported byte (`!= 0`).
    pub unit7_supported_2a0: bool,
    /// GPU config byte `+0x1fb8+0x2a2`: unit 8 record supported byte (`!= 0`).
    pub unit8_supported_2a2: bool,
    /// `FB+0x8cb9`: bit 0 of the child object field `0x318` read by `_nv044321rm`. Semantics of
    /// field `0x318` are not identified statically.
    pub child_318_bit0: bool,
    /// Virtual GPU (`GPU+0x916 != 0`): `_nv044317rm` skips the `0x9a050c` bit-4 read.
    pub virtual_gpu: bool,
}

/// The six GPU config bytes `0x28b`/`0x28c`/`0x29f`/`0x2a0`/`0x2a1`/`0x2a2` that stock's
/// ECC config object holds after `_nv044618rm` copies the source bytes (`0x28c`, `0x2a0`,
/// `0x2a2`) into the override bytes (`0x28b`, `0x29f`, `0x2a1`). A byte enables its field when
/// non-zero, as stock tests `!= 0` on each char.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Gp100EccConfigBytes {
    /// GPU config byte `0x28b`: unit 3 override when FECS bit 3 is clear.
    pub config_28b: u8,
    /// GPU config byte `0x28c`: unit 3 record supported byte.
    pub config_28c: u8,
    /// GPU config byte `0x29f`: unit 7 override when FECS bit 7 is clear.
    pub config_29f: u8,
    /// GPU config byte `0x2a0`: unit 7 record supported byte.
    pub config_2a0: u8,
    /// GPU config byte `0x2a1`: unit 8 override when FECS bit 11 is clear.
    pub config_2a1: u8,
    /// GPU config byte `0x2a2`: unit 8 record supported byte.
    pub config_2a2: u8,
}

impl Gp100EccConfigBytes {
    /// The GPU config bytes for a chip, from the static GraphicsManager HAL properties that
    /// `_nv005783rm` selects by chip HAL selector. GP100 (`0x130:0`, selector `0x1d`) has
    /// `0x28c`/`0x2a0`/`0x2a2` set and the remaining modelled bytes clear; `_nv044618rm` copies
    /// the three source bytes into `0x28b`/`0x29f`/`0x2a1`, so all six are set. Returns `None`
    /// for a chip whose bytes are not modelled (fail closed).
    pub const fn for_chip(architecture: u32, implementation: u32) -> Option<Self> {
        match (architecture, implementation) {
            (0x130, 0) => Some(Self {
                config_28b: 1,
                config_28c: 1,
                config_29f: 1,
                config_2a0: 1,
                config_2a1: 1,
                config_2a2: 1,
            }),
            _ => None,
        }
    }

    /// Decodes the six bytes into [`Gp100EccOverrides`]; child field `0x318` and `virtual_gpu`
    /// stay at their defaults.
    pub const fn overrides(self) -> Gp100EccOverrides {
        Gp100EccOverrides {
            unit3_override_28b: self.config_28b != 0,
            unit7_override_29f: self.config_29f != 0,
            unit8_override_2a1: self.config_2a1 != 0,
            unit3_supported_28c: self.config_28c != 0,
            unit7_supported_2a0: self.config_2a0 != 0,
            unit8_supported_2a2: self.config_2a2 != 0,
            child_318_bit0: false,
            virtual_gpu: false,
        }
    }
}

/// The unit enable/supported state and `0xc0e10108` mask derived by stock's GP100 paths.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Gp100EccDecoded {
    /// `FB+0x8cba = fecs[15] | fecs[19]`.
    pub flag_8cba: bool,
    /// `FB+0x8cbb = fecs[19] & fecs[16]`.
    pub flag_8cbb: bool,
    /// Effective `FB+0x1330` after `_nv044317rm` (DRAM ECC enabled).
    pub fb_1330: bool,
    /// `FB+0x1332` (LTC ECC enabled; hardwired 1 on GP100 by `_nv005807rm`).
    pub fb_1332: bool,
    /// Unit 0 record enabled (`_nv044610rm`).
    pub unit0_enabled: bool,
    /// Unit 1 record enabled (`_nv044610rm`).
    pub unit1_enabled: bool,
    /// Unit 3 record enabled (`_nv031925rm`).
    pub unit3_enabled: bool,
    /// Unit 7 record enabled (`_nv031929rm`).
    pub unit7_enabled: bool,
    /// Unit 8 record enabled (`_nv031931rm`).
    pub unit8_enabled: bool,
    /// Unit 0 supported byte (`FB+0x1330`).
    pub unit0_supported: bool,
    /// Unit 1 supported byte (`FB+0x1332`).
    pub unit1_supported: bool,
    /// Unit 3 supported byte (`GPU config +0x28c`).
    pub unit3_supported: bool,
    /// Unit 7 supported byte (`GPU config +0x2a0`).
    pub unit7_supported: bool,
    /// Unit 8 supported byte (`GPU config +0x2a2`).
    pub unit8_supported: bool,
    /// `0xc0e10108` (`_nv029290rm`): bit 0 `FB+0x1330`, bit 1 `FB+0x1332`.
    pub mask_0xc0e1_0108: u32,
}

/// GP100 ECC state read at activation: the decoded units (when the zero config overrides are exact)
/// and the independent `0xc0e10108` mask (`FB+0x1330` / hardwired `FB+0x1332`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gp100EccState {
    /// Unit 0/1/3/7/8 decode. `None` when no config override input is available and the FECS
    /// word leaves a unit dependent on GPU config bytes `0x28b`/`0x29f`/`0x2a1`, or when the
    /// FECS word leaves unit 1 dependent on the unknown child field `0x318`.
    pub decoded: Option<Gp100EccDecoded>,
    /// `0xc0e10108` mask: bit 0 `FB+0x1330`, bit 1 `FB+0x1332`.
    pub enabled_mask: u32,
}

/// Whether the zero [`Gp100EccOverrides`] give the same unit enables as stock for `fecs`.
///
/// Units 3/7/8 consult config override bytes `0x28b`/`0x29f`/`0x2a1` only when FECS bits
/// 3/7/11 are clear, and unit 1 consults child field `0x318` only when `FB+0x8cba &&
/// FB+0x8cbb` is clear. With FECS bits 3, 7 and 11 set and both `0x8cba` and `0x8cbb` set,
/// the unit enables are exact without those inputs. Unit 0 never depends on the child field.
pub fn gp100_zero_overrides_exact(fecs: u32) -> bool {
    let bit = |b: u32| (fecs >> b) & 1 != 0;
    bit(3) && bit(7) && bit(11) && gp100_child_field_exact(fecs)
}

/// Whether unit 1's child field `0x318` does not affect the decode because `FB+0x8cba &&
/// FB+0x8cbb` holds.
fn gp100_child_field_exact(fecs: u32) -> bool {
    let bit = |b: u32| (fecs >> b) & 1 != 0;
    (bit(15) || bit(19)) && (bit(19) && bit(16))
}

/// Reads `0x409658`, `0x9a0470` and `0x9a050c` for GP100 runtime activation, retrying each
/// failed or PRI-fault read once (matching `refresh_ecc_enabled_with`).
///
/// Returns `None` when a word still fails, is all-ones (`0xffff_ffff`) or a PRI fault word after
/// its retry, matching the fail-closed policy: stock would decode arbitrary bits. `decoded` is
/// `Some` only when [`gp100_zero_overrides_exact`] holds; otherwise the unit state is unknown
/// (`None`) rather than guessed from the unavailable GPU config bytes. `enabled_mask` is the
/// stock `0xc0e10108` answer from `0x9a050c` bit 4 (physical only) and the hardwired `FB+0x1332`.
pub fn read_gp100_ecc_activation(
    rd32: impl FnMut(u64) -> Option<u32>,
    virtual_gpu: bool,
) -> Option<Gp100EccState> {
    read_gp100_ecc_activation_with_control(rd32, virtual_gpu, None)
}

/// As [`read_gp100_ecc_activation`], reusing `control` as the valid `0x9a050c` word when the
/// caller already read it for `ecc_enabled` (the legacy activation path reads that register
/// first). A missing or faulted `control` falls back to the same two-try read.
pub fn read_gp100_ecc_activation_with_control(
    rd32: impl FnMut(u64) -> Option<u32>,
    virtual_gpu: bool,
    control: Option<u32>,
) -> Option<Gp100EccState> {
    read_gp100_ecc_activation_with_overrides(rd32, virtual_gpu, control, None)
}

/// As [`read_gp100_ecc_activation_with_control`], with caller-supplied GPU config overrides
/// decoded from [`Gp100EccConfigBytes`]. `overrides` is `None` when the config bytes are
/// unreadable: the decode then stays exact-zero-only via [`gp100_zero_overrides_exact`].
/// With config overrides, the unit enables no longer depend on FECS bits 3/7/11, but unit 1
/// still depends on the unknown child field `0x318` unless `0x8cba && 0x8cbb` holds, so the
/// decoded state stays `None` when that check fails.
pub fn read_gp100_ecc_activation_with_overrides(
    mut rd32: impl FnMut(u64) -> Option<u32>,
    virtual_gpu: bool,
    control: Option<u32>,
    overrides: Option<Gp100EccOverrides>,
) -> Option<Gp100EccState> {
    let mut read = |addr: u64| -> Option<u32> {
        for _ in 0..2 {
            if let Some(word) = rd32(addr).filter(|&word| !is_pri_fault_word(word)) {
                return Some(word);
            }
        }
        None
    };
    let fecs = read(FECS_ECC_READOUT)?;
    let reg_9a0470 = read(FBPA_ECC_STATE)?;
    let reg_9a050c = match control {
        Some(word) if !is_pri_fault_word(word) => word,
        _ => read(FBPA_ECC_CONTROL)?,
    };
    let decoded = gp100_ecc_decode(
        fecs,
        reg_9a0470,
        reg_9a050c,
        false,
        true,
        Gp100EccOverrides {
            virtual_gpu,
            ..overrides.unwrap_or_default()
        },
    );
    let exact = match overrides {
        Some(_) => gp100_child_field_exact(fecs),
        None => gp100_zero_overrides_exact(fecs),
    };
    Some(Gp100EccState {
        decoded: exact.then_some(decoded),
        enabled_mask: decoded.mask_0xc0e1_0108,
    })
}

/// Decodes GP100 ECC state from the three words and the two FB flags.
///
/// `fb_1330` is the value of `FB+0x1330` before `_nv044317rm`; on a physical GPU with bit 4 of
/// `reg_9a050c` set it becomes 1 (set-only, as stock does). `reg_9a050c` bit 0 is ignored.
pub fn gp100_ecc_decode(
    fecs: u32,
    reg_9a0470: u32,
    reg_9a050c: u32,
    fb_1330: bool,
    fb_1332: bool,
    overrides: Gp100EccOverrides,
) -> Gp100EccDecoded {
    let fecs = |bit: u32| (fecs >> bit) & 1 != 0;
    let flag_8cba = fecs(15) || fecs(19);
    let flag_8cbb = fecs(19) && fecs(16);

    // `_nv044317rm`: only a physical GPU sets `FB+0x1330` from bit 4 of `0x9a050c`.
    let fb_1330 = fb_1330 || (!overrides.virtual_gpu && (reg_9a050c & 0x10) != 0);

    // `FB+0x8cf2` (a) and `FB+0x8cb9` (b) feed `_nv044610rm`; 0x9a0470 bit 6 is unused.
    let a = (reg_9a0470 & 1) != 0;
    let b = overrides.child_318_bit0;
    let unit0_enabled = a && (!flag_8cba || flag_8cbb);
    let unit1_enabled = b || (flag_8cba && flag_8cbb);

    // `_nv031925rm`, `_nv031929rm`, `_nv031931rm`: the FECS primary bit wins and the override
    // byte is consulted only when that bit is clear.
    let unit3_enabled = if fecs(3) {
        fecs(0)
    } else {
        overrides.unit3_override_28b
    };
    let unit7_enabled = if fecs(7) {
        fecs(4)
    } else {
        overrides.unit7_override_29f
    };
    let unit8_enabled = if fecs(11) {
        fecs(8)
    } else {
        overrides.unit8_override_2a1
    };

    let mask_0xc0e1_0108 = u32::from(fb_1330) | (u32::from(fb_1332) << 1);
    Gp100EccDecoded {
        flag_8cba,
        flag_8cbb,
        fb_1330,
        fb_1332,
        unit0_enabled,
        unit1_enabled,
        unit3_enabled,
        unit7_enabled,
        unit8_enabled,
        unit0_supported: fb_1330,
        unit1_supported: fb_1332,
        unit3_supported: overrides.unit3_supported_28c,
        unit7_supported: overrides.unit7_supported_2a0,
        unit8_supported: overrides.unit8_supported_2a2,
        mask_0xc0e1_0108,
    }
}

/// Reads `0x409658`, `0x9a0470` and `0x9a050c` through `rd32` and decodes them as GP100 state
/// with default [`Gp100EccOverrides`].
pub fn read_gp100_ecc_state(rd32: impl FnMut(u64) -> Option<u32>) -> Option<Gp100EccDecoded> {
    read_gp100_ecc_state_with_overrides(rd32, Gp100EccOverrides::default())
}

/// Reads `0x409658`, `0x9a0470` and `0x9a050c` through `rd32` and decodes them as GP100 state
/// with caller-supplied GPU config / child-field / virtual inputs.
///
/// Refuses the whole state (`None`) on a failed read, all-ones (`0xffff_ffff`) or a PRI fault
/// word (`0xbad0_0000..=0xbadf_ffff`) in any of the three words: stock does not test for PRI
/// fault words and would decode arbitrary bits, while nvdriver fails closed and never falls
/// back to bit 0 of `0x9a050c`. The initial `FB+0x1330` is 0 and `FB+0x1332` is 1
/// (`_nv005807rm`).
pub fn read_gp100_ecc_state_with_overrides(
    mut rd32: impl FnMut(u64) -> Option<u32>,
    overrides: Gp100EccOverrides,
) -> Option<Gp100EccDecoded> {
    let mut read = |addr: u64| rd32(addr).filter(|&word| !is_pri_fault_word(word));
    let fecs = read(FECS_ECC_READOUT)?;
    let reg_9a0470 = read(FBPA_ECC_STATE)?;
    let reg_9a050c = read(FBPA_ECC_CONTROL)?;
    Some(gp100_ecc_decode(
        fecs, reg_9a0470, reg_9a050c, false, true, overrides,
    ))
}

/// GP100 `0x2080b402` place rule for the units `_nv031951rm` and `_nv044862rm` handle.
///
/// `decoded` supplies the unit 0/1 record enables that gate units 9/8. `gr` is the active
/// GPC/TPC floorsweeping; without it no graphics place exists. `partitions` is the active FBPA
/// partition mask: unit 8's location is an active partition (LTC) and its sublocation one of
/// the two LTC slices. Returns `OK` when the place exists, `NOT_SUPPORTED` (`0x56`) for a
/// disabled unit 8 or 9, and `INVALID_ARGUMENT` (`0x1f`) for an unsupported unit or an
/// out-of-range location/sublocation.
pub fn gp100_ecc_place(
    decoded: &Gp100EccDecoded,
    gr: Option<&GrFloorsweeping>,
    partitions: u32,
    unit: u32,
    loc: u32,
    subloc: u32,
) -> nv_rs_abi::NvStatus {
    let exists = match unit {
        0 | 5 | 6 => gr.is_some_and(|gr| {
            loc < gr.gpc_mask.count_ones()
                && gr
                    .tpc_masks
                    .get(loc as usize)
                    .is_some_and(|tpcs| subloc < tpcs.count_ones())
        }),
        8 => {
            if !decoded.unit1_enabled {
                return status::NOT_SUPPORTED;
            }
            // `_nv044862rm` LTC bounds: an active partition and one of its two slices.
            crate::gpu::gr_init::nth_set_bit(partitions, loc).is_some()
                && (subloc as usize) < crate::gpu::gp100_ltc_ecc::LTC_MAX_SLICES
        }
        9 => {
            if !decoded.unit0_enabled {
                return status::NOT_SUPPORTED;
            }
            // Follow-up: `_nv044862rm` also checks `FB+0x1348` and method `0x218` bounds and
            // reads `FB+0x18c0` records; not modelled here.
            true
        }
        _ => false,
    };
    if exists {
        status::OK
    } else {
        status::INVALID_ARGUMENT
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::vec;

    fn overrides() -> Gp100EccOverrides {
        Gp100EccOverrides::default()
    }

    #[test]
    fn vector1_all_zero_fecs_has_no_enabled_units() {
        let d = gp100_ecc_decode(0, 0, 0, false, false, overrides());
        assert!(!d.flag_8cba);
        assert!(!d.flag_8cbb);
        assert!(!d.unit3_enabled);
        assert!(!d.unit7_enabled);
        assert!(!d.unit8_enabled);
        assert!(!d.unit0_enabled);
        assert!(!d.unit1_enabled);
        assert_eq!(d.mask_0xc0e1_0108, 0);
    }

    #[test]
    fn vector2_bit15_needs_both_0x8cba_and_0x8cbb_for_units_0_and_1() {
        // fecs = 0x8000: bit 15 only -> 8cba = 1, 8cbb = 0.
        let off = gp100_ecc_decode(0x8000, 1, 0, false, false, overrides());
        assert!(off.flag_8cba);
        assert!(!off.flag_8cbb);
        assert!(!off.unit1_enabled);
        assert!(!off.unit0_enabled);

        // 8cb9 (child 0x318 bit 0) = 1 turns unit 1 on; unit 0 still needs !c || d.
        let on = gp100_ecc_decode(
            0x8000,
            1,
            0,
            false,
            false,
            Gp100EccOverrides {
                child_318_bit0: true,
                ..overrides()
            },
        );
        assert!(on.unit1_enabled);
        assert!(!on.unit0_enabled);
    }

    #[test]
    fn vector3_bits_15_16_19_enable_units_0_and_1() {
        // fecs = 0x98000: bits 15, 16, 19 -> 8cba = 1, 8cbb = 1.
        let d = gp100_ecc_decode(0x0009_8000, 1, 0, false, false, overrides());
        assert!(d.flag_8cba);
        assert!(d.flag_8cbb);
        assert!(d.unit0_enabled);
        assert!(d.unit1_enabled);
        assert!(d.unit0_supported == d.fb_1330);
        assert!(d.unit1_supported == d.fb_1332);
    }

    #[test]
    fn vector4_unit3_primary_fecs_bit_wins_over_override_28b() {
        let ov = Gp100EccOverrides {
            unit3_override_28b: true,
            ..overrides()
        };
        // bit 3 = 1, bit 0 = 0: FECS primary says off, override is ignored.
        assert!(!gp100_ecc_decode(1 << 3, 0, 0, false, false, ov).unit3_enabled);
        // bit 3 = 0, bit 0 = 1: primary clear so override decides.
        assert!(gp100_ecc_decode(1 << 0, 0, 0, false, false, ov).unit3_enabled);
        // bit 3 = 1, bit 0 = 1: enabled.
        assert!(gp100_ecc_decode((1 << 3) | 1, 0, 0, false, false, ov).unit3_enabled);
    }

    #[test]
    fn vector5_unit7_primary_fecs_bit_wins_over_override_29f() {
        let ov = Gp100EccOverrides {
            unit7_override_29f: true,
            ..overrides()
        };
        assert!(!gp100_ecc_decode(1 << 7, 0, 0, false, false, ov).unit7_enabled);
        assert!(gp100_ecc_decode(1 << 4, 0, 0, false, false, ov).unit7_enabled);
        assert!(gp100_ecc_decode((1 << 7) | (1 << 4), 0, 0, false, false, ov).unit7_enabled);
    }

    #[test]
    fn vector6_unit8_primary_fecs_bit_wins_over_override_2a1() {
        let ov = Gp100EccOverrides {
            unit8_override_2a1: true,
            ..overrides()
        };
        assert!(!gp100_ecc_decode(1 << 11, 0, 0, false, false, ov).unit8_enabled);
        assert!(gp100_ecc_decode(1 << 8, 0, 0, false, false, ov).unit8_enabled);
        assert!(gp100_ecc_decode((1 << 11) | (1 << 8), 0, 0, false, false, ov).unit8_enabled);
    }

    #[test]
    fn vector7_enabled_mask_uses_fb_1330_and_hardwired_fb_1332() {
        // Physical P100: 0x9a050c bit 4 sets FB+0x1330, FB+0x1332 is 1.
        let both = gp100_ecc_decode(0, 0, 0x10, false, true, overrides());
        assert!(both.fb_1330);
        assert!(both.fb_1332);
        assert_eq!(both.mask_0xc0e1_0108, 3);

        // Bit 4 clear, FB+0x1332 remains 1.
        let ltc_only = gp100_ecc_decode(0, 0, 0, false, true, overrides());
        assert!(!ltc_only.fb_1330);
        assert_eq!(ltc_only.mask_0xc0e1_0108, 2);

        // Virtual GPU: _nv044317rm is skipped even with bit 4 set.
        let virt = gp100_ecc_decode(
            0,
            0,
            0x10,
            false,
            true,
            Gp100EccOverrides {
                virtual_gpu: true,
                ..overrides()
            },
        );
        assert!(!virt.fb_1330);
        assert_eq!(virt.mask_0xc0e1_0108, 2);
    }

    #[test]
    fn bit0_of_0x9a050c_is_not_a_gp100_state_fallback() {
        // Bit 0 set, bit 4 clear: stock GP100 reads neither as unit/mask state.
        let d = gp100_ecc_decode(0, 0, 1, false, false, overrides());
        assert!(!d.unit0_enabled);
        assert!(!d.unit1_enabled);
        assert!(!d.unit3_enabled);
        assert!(!d.unit7_enabled);
        assert!(!d.unit8_enabled);
        assert_eq!(d.mask_0xc0e1_0108, 0);
    }

    #[test]
    fn supported_bytes_follow_fb_flags_and_config_bytes() {
        let ov = Gp100EccOverrides {
            unit3_supported_28c: true,
            unit7_supported_2a0: false,
            unit8_supported_2a2: true,
            ..overrides()
        };
        let d = gp100_ecc_decode(0, 0, 0x10, false, true, ov);
        assert!(d.unit0_supported);
        assert!(d.unit1_supported);
        assert!(d.unit3_supported);
        assert!(!d.unit7_supported);
        assert!(d.unit8_supported);
    }

    #[test]
    fn config_bytes_decode_every_override_and_supported_field() {
        for bits in 0u8..64 {
            let cfg = Gp100EccConfigBytes {
                config_28b: bits & 1,
                config_28c: (bits >> 1) & 1,
                config_29f: (bits >> 2) & 1,
                config_2a0: (bits >> 3) & 1,
                config_2a1: (bits >> 4) & 1,
                config_2a2: (bits >> 5) & 1,
            };
            let ov = cfg.overrides();
            assert_eq!(ov.unit3_override_28b, bits & 1 != 0, "{bits:#04x}");
            assert_eq!(ov.unit3_supported_28c, (bits >> 1) & 1 != 0, "{bits:#04x}");
            assert_eq!(ov.unit7_override_29f, (bits >> 2) & 1 != 0, "{bits:#04x}");
            assert_eq!(ov.unit7_supported_2a0, (bits >> 3) & 1 != 0, "{bits:#04x}");
            assert_eq!(ov.unit8_override_2a1, (bits >> 4) & 1 != 0, "{bits:#04x}");
            assert_eq!(ov.unit8_supported_2a2, (bits >> 5) & 1 != 0, "{bits:#04x}");
            assert!(!ov.child_318_bit0);
            assert!(!ov.virtual_gpu);
            let d = gp100_ecc_decode(0x0009_8000, 1, 0, false, true, ov);
            assert_eq!(d.unit3_enabled, ov.unit3_override_28b);
            assert_eq!(d.unit7_enabled, ov.unit7_override_29f);
            assert_eq!(d.unit8_enabled, ov.unit8_override_2a1);
            assert_eq!(d.unit3_supported, ov.unit3_supported_28c);
            assert_eq!(d.unit7_supported, ov.unit7_supported_2a0);
            assert_eq!(d.unit8_supported, ov.unit8_supported_2a2);
        }
    }

    #[test]
    fn gp100_config_bytes_provider_matches_the_static_chip_properties() {
        let bytes = Gp100EccConfigBytes::for_chip(0x130, 0).expect("GP100 has GPU config bytes");
        assert_eq!(
            bytes,
            Gp100EccConfigBytes {
                config_28b: 1,
                config_28c: 1,
                config_29f: 1,
                config_2a0: 1,
                config_2a1: 1,
                config_2a2: 1,
            }
        );
        assert_eq!(
            bytes.overrides(),
            Gp100EccOverrides {
                unit3_override_28b: true,
                unit7_override_29f: true,
                unit8_override_2a1: true,
                unit3_supported_28c: true,
                unit7_supported_2a0: true,
                unit8_supported_2a2: true,
                child_318_bit0: false,
                virtual_gpu: false,
            }
        );
        // Every chip other than GP100 returns None so callers keep the exact-zero
        // decode instead of guessing unmodelled GPU config bytes.
        for (architecture, implementation) in
            [(0x130, 2), (0x130, 4), (0x130, 6), (0x140, 0), (0, 0)]
        {
            assert_eq!(
                Gp100EccConfigBytes::for_chip(architecture, implementation),
                None,
                "{architecture:#x}/{implementation:#x}"
            );
        }
    }

    #[test]
    fn activation_with_config_overrides_decodes_units_without_fecs_primary_bits() {
        let fecs = 0x0009_8000;
        let overrides = Gp100EccConfigBytes::for_chip(0x130, 0)
            .expect("GP100 has GPU config bytes")
            .overrides();
        let state = read_gp100_ecc_activation_with_overrides(
            |a| {
                Some(match a {
                    FECS_ECC_READOUT => fecs,
                    FBPA_ECC_STATE => 1,
                    FBPA_ECC_CONTROL => 0x10,
                    _ => 0,
                })
            },
            false,
            None,
            Some(overrides),
        )
        .expect("valid words decode");
        let d = state
            .decoded
            .expect("config overrides make the decode exact");
        assert!(d.unit3_enabled && d.unit7_enabled && d.unit8_enabled);
        assert!(d.unit3_supported && d.unit7_supported && d.unit8_supported);
        assert_eq!(state.enabled_mask, 3);
    }

    #[test]
    fn activation_with_config_overrides_stays_unknown_without_child_318_exactness() {
        let overrides = Gp100EccConfigBytes {
            config_28b: 1,
            config_28c: 1,
            config_29f: 1,
            config_2a0: 1,
            config_2a1: 1,
            config_2a2: 1,
        }
        .overrides();
        // 0x0009_8000 sets FECS bits 15,16,19; bit 16 alone without 19 leaves 0x8cbb clear.
        let fecs = 0x0008_0000;
        let state = read_gp100_ecc_activation_with_overrides(
            |a| {
                Some(match a {
                    FECS_ECC_READOUT => fecs,
                    FBPA_ECC_STATE => 1,
                    FBPA_ECC_CONTROL => 0x10,
                    _ => 0,
                })
            },
            false,
            None,
            Some(overrides),
        )
        .expect("valid words still answer the FB mask");
        assert!(state.decoded.is_none());
        assert_eq!(state.enabled_mask, 3);
    }

    #[test]
    fn activation_without_config_overrides_keeps_unknown_fallback() {
        let state = read_gp100_ecc_activation_with_overrides(
            |a| {
                Some(match a {
                    FECS_ECC_READOUT => 0x0009_8000,
                    FBPA_ECC_STATE => 1,
                    FBPA_ECC_CONTROL => 0x10,
                    _ => 0,
                })
            },
            false,
            None,
            None,
        )
        .expect("valid words still answer the FB mask");
        assert!(state.decoded.is_none());
        assert_eq!(state.enabled_mask, 3);
    }

    #[test]
    fn reader_rejects_failed_reads_at_each_gp100_register() {
        for (addr, name) in [
            (FECS_ECC_READOUT, "0x409658"),
            (FBPA_ECC_STATE, "0x9a0470"),
            (FBPA_ECC_CONTROL, "0x9a050c"),
        ] {
            let res = read_gp100_ecc_state(|a| if a == addr { None } else { Some(0) });
            assert!(res.is_none(), "{name} failed read must refuse");
        }
    }

    #[test]
    fn reader_rejects_pri_and_all_ones_words_before_decoding() {
        for fault in [u32::MAX, 0xbad0_0000, 0xbadf_5040, 0xbadf_ffff] {
            for bad_addr in [FECS_ECC_READOUT, FBPA_ECC_STATE, FBPA_ECC_CONTROL] {
                let res =
                    read_gp100_ecc_state(|a| if a == bad_addr { Some(fault) } else { Some(0) });
                assert!(
                    res.is_none(),
                    "fault {fault:#010x} at {bad_addr:#x} must refuse"
                );
            }
        }
    }

    #[test]
    fn reader_decodes_valid_words_and_ignores_bit0_fallback() {
        let mut seen = vec::Vec::new();
        let d = read_gp100_ecc_state(|a| {
            seen.push(a);
            Some(match a {
                FECS_ECC_READOUT => {
                    0x0009_8000 | (1 << 3) | 1 | (1 << 7) | (1 << 4) | (1 << 11) | (1 << 8)
                }
                FBPA_ECC_STATE => 1,
                FBPA_ECC_CONTROL => 0x10 | 1,
                _ => 0,
            })
        })
        .expect("valid words decode");
        assert_eq!(
            seen,
            vec![FECS_ECC_READOUT, FBPA_ECC_STATE, FBPA_ECC_CONTROL]
        );
        assert!(d.unit0_enabled);
        assert!(d.unit1_enabled);
        assert!(d.unit3_enabled);
        assert!(d.unit7_enabled);
        assert!(d.unit8_enabled);
        assert_eq!(d.mask_0xc0e1_0108, 3);
    }

    #[test]
    fn reader_with_overrides_passes_config_child_and_virtual_inputs() {
        let d = read_gp100_ecc_state_with_overrides(
            |a| {
                Some(match a {
                    FECS_ECC_READOUT => 1 << 3,
                    FBPA_ECC_STATE => 1,
                    FBPA_ECC_CONTROL => 0x10,
                    _ => 0,
                })
            },
            Gp100EccOverrides {
                unit3_override_28b: true,
                unit3_supported_28c: true,
                child_318_bit0: true,
                virtual_gpu: true,
                ..overrides()
            },
        )
        .expect("valid words decode");
        assert!(!d.unit3_enabled);
        assert!(d.unit3_supported);
        assert!(d.unit1_enabled);
        assert!(!d.fb_1330);
        assert_eq!(d.mask_0xc0e1_0108, 2);
    }

    #[test]
    fn place_units_0_5_6_follow_gpc_and_tpc_bounds() {
        let gr = GrFloorsweeping {
            gpc_mask: 0b11_1111,
            tpc_masks: [0x7f, 0x7f, 0x7f, 0x7f, 0x3f, 0x3f, 0, 0],
        };
        let d = gp100_ecc_decode(0, 0, 0, false, false, overrides());
        for unit in [0, 5, 6] {
            assert_eq!(
                gp100_ecc_place(&d, Some(&gr), 0xffff, unit, 0, 6),
                status::OK,
                "unit {unit} valid place"
            );
            assert_eq!(
                gp100_ecc_place(&d, Some(&gr), 0xffff, unit, 0, 7),
                status::INVALID_ARGUMENT,
                "unit {unit} subloc past TPC count"
            );
            assert_eq!(
                gp100_ecc_place(&d, Some(&gr), 0xffff, unit, 4, 5),
                status::OK,
                "unit {unit} GPC with 6 TPCs"
            );
            assert_eq!(
                gp100_ecc_place(&d, Some(&gr), 0xffff, unit, 4, 6),
                status::INVALID_ARGUMENT,
                "unit {unit} subloc past that GPC's TPC count"
            );
            assert_eq!(
                gp100_ecc_place(&d, Some(&gr), 0xffff, unit, 6, 0),
                status::INVALID_ARGUMENT,
                "unit {unit} inactive GPC"
            );
            assert_eq!(
                gp100_ecc_place(&d, None, 0xffff, unit, 0, 0),
                status::INVALID_ARGUMENT,
                "unit {unit} without topology"
            );
        }
    }

    #[test]
    fn place_other_graphics_units_answer_invalid_argument() {
        let gr = GrFloorsweeping {
            gpc_mask: 0x3f,
            tpc_masks: [0x7f; 8],
        };
        let d = gp100_ecc_decode(0, 0, 0, false, false, overrides());
        for unit in [1, 2, 3, 4, 7, 0xa, 0xb] {
            assert_eq!(
                gp100_ecc_place(&d, Some(&gr), 0xffff, unit, 0, 0),
                status::INVALID_ARGUMENT,
                "unit {unit}"
            );
        }
    }

    #[test]
    fn place_units_8_and_9_gate_on_unit1_and_unit0_records() {
        let gr = GrFloorsweeping {
            gpc_mask: 0x3f,
            tpc_masks: [0x7f; 8],
        };
        let disabled = gp100_ecc_decode(0, 0, 0, false, false, overrides());
        assert_eq!(
            gp100_ecc_place(&disabled, Some(&gr), 0xffff, 8, 0, 0),
            status::NOT_SUPPORTED
        );
        assert_eq!(
            gp100_ecc_place(&disabled, Some(&gr), 0xffff, 9, 0, 0),
            status::NOT_SUPPORTED
        );

        // fecs 0x98000 with 0x9a0470 bit 0 enables units 0 and 1.
        let enabled = gp100_ecc_decode(0x0009_8000, 1, 0, false, false, overrides());
        assert!(enabled.unit0_enabled && enabled.unit1_enabled);
        assert_eq!(
            gp100_ecc_place(&enabled, Some(&gr), 0xffff, 8, 0, 0),
            status::OK
        );
        assert_eq!(
            gp100_ecc_place(&enabled, Some(&gr), 0xffff, 8, 15, 1),
            status::OK
        );
        // Unit 8 bounds: location must be an active partition, sublocation one of two slices.
        assert_eq!(
            gp100_ecc_place(&enabled, Some(&gr), 0x0fff, 8, 12, 0),
            status::INVALID_ARGUMENT
        );
        assert_eq!(
            gp100_ecc_place(&enabled, Some(&gr), 0xffff, 8, 0, 2),
            status::INVALID_ARGUMENT
        );
        // Unit 9's FB-method bounds are not modelled: record gating only.
        assert_eq!(
            gp100_ecc_place(&enabled, Some(&gr), 0xffff, 9, 0, 0),
            status::OK
        );
    }

    #[test]
    fn zero_overrides_are_exact_only_when_fecs_primary_bits_and_cd_hold() {
        // Units 3/7/8 need FECS bits 3/7/11; unit 1 needs 0x8cba && 0x8cbb (bits 15/16/19).
        assert!(!gp100_zero_overrides_exact(0));
        assert!(!gp100_zero_overrides_exact((1 << 3) | (1 << 7) | (1 << 11)));
        assert!(gp100_zero_overrides_exact(
            (1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000
        ));
        // A missing primary bit leaves that unit dependent on config byte 0x28b/0x29f/0x2a1.
        for bit in [3u32, 7, 11] {
            let fecs = (1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000;
            assert!(!gp100_zero_overrides_exact(fecs & !(1 << bit)), "bit {bit}");
        }
        // 0x8cba only (bit 15) leaves unit 1 dependent on child field 0x318.
        assert!(!gp100_zero_overrides_exact(
            (1 << 3) | (1 << 7) | (1 << 11) | (1 << 15)
        ));
    }

    #[test]
    fn activation_reader_refuses_failed_and_pri_reads_at_each_register() {
        let valid = |addr: u64| match addr {
            FECS_ECC_READOUT => Some((1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000),
            FBPA_ECC_STATE => Some(1),
            FBPA_ECC_CONTROL => Some(0x10),
            _ => Some(0),
        };
        let state = read_gp100_ecc_activation(valid, false).expect("valid words decode");
        assert!(state.decoded.is_some());
        assert_eq!(state.enabled_mask, 3);

        for (addr, name) in [
            (FECS_ECC_READOUT, "0x409658"),
            (FBPA_ECC_STATE, "0x9a0470"),
            (FBPA_ECC_CONTROL, "0x9a050c"),
        ] {
            let failed =
                read_gp100_ecc_activation(|a| if a == addr { None } else { valid(a) }, false);
            assert!(failed.is_none(), "{name} failed read must refuse");
            for fault in [u32::MAX, 0xbad0_0000, 0xbadf_5040] {
                let pri = read_gp100_ecc_activation(
                    |a| if a == addr { Some(fault) } else { valid(a) },
                    false,
                );
                assert!(pri.is_none(), "{name} fault {fault:#010x} must refuse");
            }
        }
    }

    #[test]
    fn activation_reader_refuses_decode_without_exact_zero_overrides() {
        // FECS primary bits 3/7/11 clear (ECC off) or 0x8cba/0x8cbb not both set: the unit
        // state would depend on config bytes / child field that nvdriver does not read.
        for fecs in [0u32, (1 << 3) | (1 << 7) | (1 << 11), 0x0009_8000] {
            let state = read_gp100_ecc_activation(
                |a| {
                    Some(match a {
                        FECS_ECC_READOUT => fecs,
                        FBPA_ECC_STATE => 1,
                        FBPA_ECC_CONTROL => 0x10,
                        _ => 0,
                    })
                },
                false,
            )
            .expect("valid words still answer the FB mask");
            assert!(state.decoded.is_none(), "fecs {fecs:#x}");
            assert_eq!(state.enabled_mask, 3, "fecs {fecs:#x}");
        }
    }

    #[test]
    fn activation_reader_retries_transient_failed_and_pri_reads_once() {
        let valid = |addr: u64| match addr {
            FECS_ECC_READOUT => Some((1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000),
            FBPA_ECC_STATE => Some(1),
            FBPA_ECC_CONTROL => Some(0x10),
            _ => Some(0),
        };
        for fault in [None, Some(u32::MAX), Some(0xbadf_5040)] {
            for target in [FECS_ECC_READOUT, FBPA_ECC_STATE, FBPA_ECC_CONTROL] {
                let mut first = true;
                let state = read_gp100_ecc_activation(
                    |addr| {
                        if addr == target && first {
                            first = false;
                            fault
                        } else {
                            valid(addr)
                        }
                    },
                    false,
                )
                .expect("second read decodes");
                assert!(state.decoded.is_some(), "{target:#x} {fault:x?}");
                assert_eq!(state.enabled_mask, 3, "{target:#x} {fault:x?}");
            }
        }
        // A word that stays bad through both tries still fails closed.
        for fault in [None, Some(u32::MAX), Some(0xbad0_0000)] {
            for target in [FECS_ECC_READOUT, FBPA_ECC_STATE, FBPA_ECC_CONTROL] {
                let mut reads = vec::Vec::new();
                let state = read_gp100_ecc_activation(
                    |addr| {
                        reads.push(addr);
                        if addr == target {
                            fault
                        } else {
                            valid(addr)
                        }
                    },
                    false,
                );
                assert!(state.is_none(), "{target:#x} {fault:x?}");
                assert_eq!(
                    reads.iter().filter(|&&addr| addr == target).count(),
                    2,
                    "{target:#x} {fault:x?}"
                );
            }
        }
    }

    #[test]
    fn activation_reader_reuses_pre_read_0x9a050c_word() {
        let mut reads = vec::Vec::new();
        let state = read_gp100_ecc_activation_with_control(
            |addr| {
                reads.push(addr);
                Some(match addr {
                    FECS_ECC_READOUT => (1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000,
                    FBPA_ECC_STATE => 1,
                    _ => panic!("0x9a050c must be reused, not read"),
                })
            },
            false,
            Some(0x10),
        )
        .expect("valid words decode");
        assert_eq!(reads, vec![FECS_ECC_READOUT, FBPA_ECC_STATE]);
        assert_eq!(state.enabled_mask, 3);
        // A faulted pre-read word is not reused.
        let mut reads = vec::Vec::new();
        let state = read_gp100_ecc_activation_with_control(
            |addr| {
                reads.push(addr);
                Some(match addr {
                    FECS_ECC_READOUT => (1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000,
                    FBPA_ECC_STATE => 1,
                    FBPA_ECC_CONTROL => 0x10,
                    _ => 0,
                })
            },
            false,
            Some(0xbadf_5040),
        )
        .expect("valid words decode");
        assert_eq!(
            reads,
            vec![FECS_ECC_READOUT, FBPA_ECC_STATE, FBPA_ECC_CONTROL]
        );
        assert_eq!(state.enabled_mask, 3);
    }

    #[test]
    fn activation_reader_virtual_mask_ignores_0x9a050c_bit4() {
        let state = read_gp100_ecc_activation(
            |a| {
                Some(match a {
                    FECS_ECC_READOUT => (1 << 3) | (1 << 7) | (1 << 11) | 0x0009_8000,
                    FBPA_ECC_STATE => 1,
                    FBPA_ECC_CONTROL => 0x10,
                    _ => 0,
                })
            },
            true,
        )
        .expect("valid words decode");
        assert_eq!(state.enabled_mask, 2);
        let decoded = state.decoded.expect("units decode");
        assert!(!decoded.fb_1330);
        assert!(decoded.fb_1332);
    }
}
