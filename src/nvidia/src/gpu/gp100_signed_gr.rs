//! Tesla P100 (GP100): whether the signed graphics start runs on this board.
//!
//! Pure mode logic for the module parameter `gp100_signed_gr`
//! (`kernel-open/nvidia/gpu_owner.c`); the kernel supplies the parameter value and runs
//! the firmware start (`src/nvidia/kernel/gp100_signed_gr.rs`, stock divergence SD-262).
//! Without the signed start a GP100 gets no FECS/GPCCS channels, so the normal boot
//! path of the one tested board needs it by default: `2` (auto, the default) starts
//! only an exact Tesla P100 PCIe 16 GB (`10de:15f8`); every other GP100 board is
//! untouched and starts exactly as with `0` (off). `1` (force) keeps the historical
//! opt-in check on any GP100 (the kernel's `board_tested` gate still admits `15f8`
//! only, logging on any other board); `0` (off) never starts. The bare name and the
//! bool spellings (`y`/`on` = `1`, `n`/`off` = `0`) keep working in the C setter;
//! any other value is refused at load, and an out-of-range value seen at start
//! fails closed, never treated as on.

/// Tesla P100 PCIe 16 GB PCI device id (`10de:15f8`); the only board the auto mode
/// admits (see [`super::gp100_board_ids::Board::Pcie16Gb`]).
pub const P100_DEVICE_ID: u16 = 0x15f8;

/// Module parameter `gp100_signed_gr`: `2` auto (default), `1` force, `0` off. Any
/// other value is refused at module load / start (fail closed), never treated as on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SignedGrMode {
    /// `gp100_signed_gr=0`: never start FECS/GPCCS with the signed firmware.
    Off,
    /// `gp100_signed_gr=1` (historical opt-in): the caller runs its board check on
    /// any GP100; only the exact `10de:15f8` board has ever run the start.
    Force,
    /// `gp100_signed_gr=2` (default, unset): start only an exact `10de:15f8`;
    /// every other GP100 board skips the signed start entirely (no firmware
    /// request, no register write), so its start is byte-for-byte the `Off` path.
    Auto,
}

impl SignedGrMode {
    pub const fn from_param(value: u32) -> Option<Self> {
        match value {
            0 => Some(Self::Off),
            1 => Some(Self::Force),
            2 => Some(Self::Auto),
            _ => None,
        }
    }

    /// True when this open should consider the signed start at all. `Off` never;
    /// `Force` always (the caller then applies its board check); `Auto` only for
    /// the exact `10de:15f8` board.
    pub const fn admits(self, pci_device: u16) -> bool {
        match self {
            Self::Off => false,
            Self::Force => true,
            Self::Auto => pci_device == P100_DEVICE_ID,
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::gpu::gp100_board_ids::Board;

    #[test]
    fn signed_gr_mode_from_param_is_tri_state_and_fail_closed() {
        assert_eq!(SignedGrMode::from_param(0), Some(SignedGrMode::Off));
        assert_eq!(SignedGrMode::from_param(1), Some(SignedGrMode::Force));
        assert_eq!(SignedGrMode::from_param(2), Some(SignedGrMode::Auto));
        for value in [3u32, 4, u32::MAX] {
            assert_eq!(SignedGrMode::from_param(value), None, "{value:#x}");
        }
    }

    #[test]
    fn signed_gr_mode_auto_admits_only_exact_p100_pcie_16gb() {
        assert_eq!(P100_DEVICE_ID, Board::Pcie16Gb.pci_device_id());
        assert!(!SignedGrMode::Off.admits(P100_DEVICE_ID));
        assert!(SignedGrMode::Force.admits(P100_DEVICE_ID));
        assert!(SignedGrMode::Force.admits(0x15f7));
        assert!(SignedGrMode::Force.admits(0x15f9));
        assert!(SignedGrMode::Auto.admits(P100_DEVICE_ID));
        assert!(SignedGrMode::Auto.admits(0x15f8));
        for device in [0x15f7u16, 0x15f9, 0x15f0, 0x1b06, 0] {
            assert!(!SignedGrMode::Auto.admits(device), "{device:#x}");
            assert!(!SignedGrMode::Off.admits(device), "{device:#x}");
        }
    }
}
