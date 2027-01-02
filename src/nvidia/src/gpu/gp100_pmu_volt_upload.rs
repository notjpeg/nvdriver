//! Guarded, default-off Tesla P100 (GP100) board-table upload experiment
//! (`gp100_volt_upload=1`) for the `VOLT_RAIL_GET_VOLTAGE` rail read and the
//! `CLK_MEASURE` boot snapshot.
//!
//! Scope: pure sequence metadata plus a driver over an already-started signed
//! session's write handle ([`Session::post_start_write`]). The caller supplies
//! the parsed tables, the bounded PROM copy and one heap buffer of at least
//! [`BUFFER_BYTES`]; nothing here reads a register directly, writes a clock
//! or voltage register, or fabricates table bytes. Every payload is validated
//! twice before the write handle is opened and again into the buffer before
//! its surface write, so a table/provenance refusal sends no request.
//!
//! Evidence:
//! - `[O]`/`[A]` Stock sends the PERF `#1..#4` SETs, PMU GPIO `#16`, VOLT
//!   `#17..#19` SETs, `VOLT_LOAD` `#20`, the rail reads `#21/#22`, THERM
//!   `#23..#29`, the CLK class SETs `#30..#34`, `CLK_LOAD` `#35/#36`, the
//!   class-6 SET `#37` and PERF LOAD/VFE active `#38`; this experiment sends
//!   `#1..#4`, `#16`, `#17..#20`, `#23`, `#25/#26`, `#28/#29`, `#30..#38`.
//!   THERM `#24` (payload layout missing) and `#27` (class `0x24` refused)
//!   and optional PMGR/extras are skipped. The metadata (unit, class,
//!   request length, scratch, surface window) is [`gp100_pmu_upload`]'s stock
//!   plan.
//! - `[O]` The VOLT windows come from the two-card capture and oracle in
//!   [`gp100_pmu_volt_groups`] (both supported P100 shapes; complete
//!   0x810/0xa20/0x410 windows byte-for-byte). The PERF `#1..#4` windows come
//!   from [`gp100_pmu_tables::emit`].
//! - `[O]` The CLK `#30..#34`/`#37` windows (`0x3270/0xaf80/0x830/0x830/
//!   0x10110/0x1c20`) come from [`gp100_pmu_clk_groups`], byte-exact on the
//!   captured 86.00.4D.00.01 super-surface and structurally validated on the
//!   86.00.41.00.06 shape. The `#35/#36` `CLK_LOAD` requests come from
//!   [`gp100_pmu_upload::build_clk_load_vin_rpc`] and
//!   [`gp100_pmu_upload::build_clk_load_average_rpc`].
//! - `[O]` The THERM `#25`/`#26` windows (`0x410`/`0x3000`) come from
//!   [`gp100_pmu_therm_groups`] (the class `0x22` device and class `0x23`
//!   channel encoders behind its `LayoutProvenance::p100` token). The `#23`
//!   (`0x1c` bytes, header only), `#28`/`#29` (`0x14` bytes, `+0x10 = 1`) and
//!   `#38` PERF LOAD/VFE active (`0x14` bytes, `+0x10 = 1`) requests are
//!   observed built RPCs from the stock replay and
//!   [`gp100_pmu_upload::build_perf_load_vfe_active_rpc`].
//! - `[U]` The CLK ADC/VIN calibration words (`+0x18/+0x1c`) are per-card fuse
//!   calibration absent from the VBIOS; this experiment supplies zero words
//!   as a placeholder (device IDs come from the parsed VIN table).
//! - `[A]` The `#16` PMU GPIO pin-table body (`unit 0x18`, `fn 0x04`,
//!   0xd4 B) is the 16-byte RPC header, count 32 at `+0x10` and one 3-byte
//!   record per DCB 4.1 pin column, encoded by
//!   [`gp100_voltage::encode_gpio_pin_table`]. It is not known whether the
//!   P100 PMU firmware requires it before `VOLT_LOAD`; a firmware refusal
//!   fails closed and is reported, not retried.
//! - `[U]` The upload writes only the captured table surfaces and sends the
//!   allowlisted PERF/THERM/VOLT/CLK SET, `#16` GPIO pin-table, `#20`
//!   `VOLT_LOAD`, `#23`/`#28`/`#29` THERM, `#35/#36` `CLK_LOAD` and `#38`
//!   PERF LOAD/VFE active requests through the existing write handle; it is
//!   not production validated. A default-off module parameter gates it.
//!
//! Fail-closed: any precondition, payload, surface-write or request error
//! returns an error (the caller records a bring-up note and refuses plan
//! readiness). A property error before the write handle is opened sends
//! nothing; a request failure marks/shuts the session through the `PostStart` handle
//! and no later request is sent. No voltage or clock register is written.

use super::{
    gp100_pmu_clk_groups::{
        self, AdcCalibration, CLK_ADC_VIN_COUNT, CLK_ADC_VIN_REGION_BYTES, CLK_DOMAIN_REGION_BYTES,
        CLK_FREQ_CONTROL_REGION_BYTES, CLK_NAFLL_REGION_BYTES, CLK_PROG_REGION_BYTES,
        CLK_VF_POINT_REGION_BYTES,
    },
    gp100_pmu_tables::{self, Vbios},
    gp100_pmu_therm_groups::{self, THERM_CHANNEL_REGION_BYTES, THERM_DEVICE_REGION_BYTES},
    gp100_pmu_upload::{
        self, UploadKind, FUNC_PERF_VFE_LOAD, FUNC_THERM_0X04, FUNC_THERM_0X06, FUNC_THERM_0X0A,
        THERM_0X06_BYTES, UNIT_PERF,
    },
    gp100_pmu_volt_groups::{self, LayoutProvenance},
    gp100_pmu_volt_therm_clk::{self, group_request, REQUEST_BYTES, UNIT_THERM},
    gp100_secure_boot::{Error as PostStartError, Host, Session, VoltageGuard},
    gp100_vbios_tables::{Gp100Rom, Gp100TableSource},
    gp100_voltage::{encode_gpio_pin_table, DOMAIN_LOGIC, DOMAIN_SRAM},
    pmu_fbq::Transport,
    pmu_volt::build_volt_load_rpc,
    rom_bit,
};
use crate::le;

/// The exact stock-order decisions this experiment sends: PERF `#1..#4`, the
/// `#16` PMU GPIO pin table, VOLT `#17..#19`, `VOLT_LOAD` `#20`, THERM `#23`,
/// `#25/#26`, `#28/#29`, the CLK class SETs `#30..#34`, `CLK_LOAD` `#35/#36`,
/// the class-6 CLK SET `#37` and PERF LOAD/VFE active `#38`. Optional
/// PMGR/extras and THERM `#24`/`#27` are not sent.
pub const STEPS: [u8; 23] = [
    1, 2, 3, 4, 16, 17, 18, 19, 20, 23, 25, 26, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38,
];

/// The stock `#16` PMU GPIO pin-table RPC (`unit 0x18`, `fn 0x04`, `0xd4` B).
pub const GPIO_PIN_STOCK: u8 = 16;
/// Full request length of the `#16` PMU GPIO pin-table RPC.
pub const GPIO_PIN_REQUEST_BYTES: usize = super::gp100_voltage::GPIO_PIN_REQUEST_BYTES;

/// Largest super-surface region this path writes: PERF `#4` (`0x4_8110`).
pub const BUFFER_BYTES: usize = 0x4_8110;

const _: () = assert!(gp100_pmu_tables::GROUPS[3].region as usize == BUFFER_BYTES);
const _: () = assert!(gp100_pmu_volt_groups::VOLT_DEVICE_REGION_BYTES <= BUFFER_BYTES);
const _: () = assert!(gp100_pmu_volt_groups::VOLT_RAIL_REGION_BYTES <= BUFFER_BYTES);
const _: () = assert!(gp100_pmu_volt_groups::VOLT_POLICY_REGION_BYTES <= BUFFER_BYTES);
const _: () = assert!(THERM_DEVICE_REGION_BYTES <= BUFFER_BYTES);
const _: () = assert!(THERM_CHANNEL_REGION_BYTES <= BUFFER_BYTES);

/// Why the guarded upload experiment refused or failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UploadError {
    /// The parsed tables are not one of the proven P100 shapes, or a
    /// VOLT/THERM/CLK window encoder refused a shape value. `stock` is the
    /// step that refused, or `0` before the first step.
    Provenance {
        stock: u8,
        refusal: gp100_pmu_volt_therm_clk::Refusal,
    },
    /// The ROM has no usable BIT 'P' v2 PERF/PMGR view.
    Vbios,
    /// The DCB 4.1 GPIO pin table cannot be encoded as the `#16` request
    /// (header, row count, duplicate or out-of-range pin).
    GpioPins,
    /// A stock upload step's metadata, envelope or payload refused.
    Plan {
        stock: u8,
        refusal: gp100_pmu_upload::Refusal,
    },
    /// The caller's buffer is shorter than the step's super-surface region.
    Buffer { stock: u8, need: usize, got: usize },
    /// No `VoltageGuard` window could be built from the parsed tables.
    Guard,
    /// The write session refused to open or failed a surface write.
    Surface { stock: u8, error: PostStartError },
    /// The write session failed a stock SET/RPC request (`BOARDOBJ_GRP_CMD`
    /// SET, `#16` GPIO pin table, `#23`/`#28`/`#29` THERM RPC or `#38` PERF
    /// LOAD/VFE active).
    GroupSet { stock: u8, error: PostStartError },
    /// The write session failed the `VOLT_LOAD` request.
    VoltLoad { error: PostStartError },
    /// The write session failed a `CLK_LOAD` request (`#35`/`#36`); `stock` is
    /// the failing request (`35` or `36`).
    ClkLoad { stock: u8, error: PostStartError },
}

impl UploadError {
    /// Low-byte reason code for plan refusal `4c470029` and upload note
    /// `4c47002e`.
    pub const fn code(self) -> u8 {
        match self {
            Self::Provenance { .. } | Self::Vbios | Self::GpioPins => 1,
            Self::Plan { .. } => 2,
            Self::Buffer { .. } => 3,
            Self::Guard => 4,
            Self::Surface { .. } => 5,
            Self::GroupSet { .. } => 6,
            Self::VoltLoad { .. } => 7,
            Self::ClkLoad { .. } => 8,
        }
    }

    /// Stock step that failed, or `0` before the first step.
    pub const fn stock(self) -> u8 {
        match self {
            Self::Provenance { stock, .. }
            | Self::Plan { stock, .. }
            | Self::Buffer { stock, .. }
            | Self::Surface { stock, .. }
            | Self::GroupSet { stock, .. } => stock,
            Self::Vbios | Self::Guard => 0,
            Self::GpioPins => GPIO_PIN_STOCK,
            Self::VoltLoad { .. } => 20,
            Self::ClkLoad { stock, .. } => stock,
        }
    }

    /// Value for bring-up note `4c47002e`: `(stock << 8) | reason`.
    pub const fn note(self) -> u32 {
        (self.stock() as u32) << 8 | self.code() as u32
    }
}

/// Build one step's super-surface payload into `buffer[..region]`, validating
/// every metadata entry, table shape and encoder before returning. `stock 20`,
/// the THERM RPCs `#23/#28/#29`, the `CLK_LOAD` requests `#35/#36` and the
/// PERF LOAD/VFE active request `#38` have no surface payload and only validate
/// their metadata.
fn build_step_payload<'r, T: Gp100TableSource<'r> + ?Sized>(
    tables: &T,
    provenance: LayoutProvenance,
    vb: &Vbios<'_>,
    gpio_rom: &Gp100Rom<'_>,
    therm_provenance: gp100_pmu_therm_groups::LayoutProvenance,
    clk_provenance: gp100_pmu_clk_groups::LayoutProvenance,
    calibration: &[AdcCalibration; CLK_ADC_VIN_COUNT],
    stock: u8,
    buffer: &mut [u8],
) -> Result<(), UploadError> {
    let spec = gp100_pmu_upload::plan_for(stock)
        .map_err(|refusal| UploadError::Plan { stock, refusal })?;
    match stock {
        GPIO_PIN_STOCK => {
            if spec.kind != UploadKind::GpioPins
                || spec.unit != 0x18
                || spec.function != 0x04
                || usize::from(spec.bytes) != GPIO_PIN_REQUEST_BYTES
                || spec.scratch != 0
                || spec.class.is_some()
                || spec.set_surface.is_some()
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            if buffer.len() < GPIO_PIN_REQUEST_BYTES {
                return Err(UploadError::Buffer {
                    stock,
                    need: GPIO_PIN_REQUEST_BYTES,
                    got: buffer.len(),
                });
            }
            encode_gpio_pin_table(gpio_rom, &mut buffer[..GPIO_PIN_REQUEST_BYTES])
                .map_err(|_| UploadError::GpioPins)
        }
        1..=4 => {
            let (Some(_surface), Some(region)) = (spec.set_surface, spec.set_region) else {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            };
            if spec.kind != UploadKind::BoardObjectSet {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            }
            let region = region as usize;
            if buffer.len() < region {
                return Err(UploadError::Buffer {
                    stock,
                    need: region,
                    got: buffer.len(),
                });
            }
            let out = &mut buffer[..region];
            le::idx::zero(out);
            let mut overflow = false;
            gp100_pmu_upload::emit_set_payload(vb, stock, &mut |at, byte| match out
                .get_mut(at as usize)
            {
                Some(slot) => *slot = byte,
                None => overflow = true,
            })
            .map_err(|refusal| UploadError::Plan { stock, refusal })?;
            if overflow {
                return Err(UploadError::Buffer {
                    stock,
                    need: region,
                    got: out.len(),
                });
            }
            Ok(())
        }
        17..=19 => {
            let (Some(_surface), Some(region)) = (spec.set_surface, spec.set_region) else {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            };
            if spec.kind != UploadKind::BoardObjectSet {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            }
            let region = region as usize;
            if buffer.len() < region {
                return Err(UploadError::Buffer {
                    stock,
                    need: region,
                    got: buffer.len(),
                });
            }
            let out = &mut buffer[..region];
            let refusal = |refusal| UploadError::Provenance { stock, refusal };
            match stock {
                17 => {
                    if region != gp100_pmu_volt_groups::VOLT_DEVICE_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: gp100_pmu_volt_groups::VOLT_DEVICE_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_volt_groups::emit_volt_device_window(tables, provenance, out)
                        .map_err(refusal)
                }
                18 => {
                    if region != gp100_pmu_volt_groups::VOLT_RAIL_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: gp100_pmu_volt_groups::VOLT_RAIL_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_volt_groups::emit_volt_rail_window(tables, provenance, out)
                        .map_err(refusal)
                }
                19 => {
                    if region != gp100_pmu_volt_groups::VOLT_POLICY_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: gp100_pmu_volt_groups::VOLT_POLICY_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_volt_groups::emit_volt_policy_window(tables, provenance, out)
                        .map_err(refusal)
                }
                _ => unreachable!(),
            }
        }
        20 => {
            if spec.kind != UploadKind::BuiltRpc
                || spec.unit != 0x0e
                || spec.function != 0x03
                || spec.bytes != 0x10
                || spec.scratch != 0
                || spec.set_surface.is_some()
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            Ok(())
        }
        23 => {
            if spec.kind != UploadKind::BuiltRpc
                || spec.unit != UNIT_THERM
                || spec.function != FUNC_THERM_0X06
                || usize::from(spec.bytes) != THERM_0X06_BYTES
                || spec.scratch != 0
                || spec.class.is_some()
                || spec.set_surface.is_some()
                || spec.copy_out_surface.is_some()
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            Ok(())
        }
        25 | 26 => {
            let (Some(_surface), Some(region)) = (spec.set_surface, spec.set_region) else {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            };
            let (class, expected) = if stock == 25 {
                (0x22, THERM_DEVICE_REGION_BYTES)
            } else {
                (0x23, THERM_CHANNEL_REGION_BYTES)
            };
            if spec.kind != UploadKind::BoardObjectSet
                || spec.unit != UNIT_THERM
                || spec.function != 0
                || spec.class != Some(class)
                || spec.bytes != REQUEST_BYTES as u16
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            }
            let region = region as usize;
            if region != expected {
                return Err(UploadError::Buffer {
                    stock,
                    need: expected,
                    got: region,
                });
            }
            if buffer.len() < region {
                return Err(UploadError::Buffer {
                    stock,
                    need: region,
                    got: buffer.len(),
                });
            }
            let out = &mut buffer[..region];
            let refusal = |refusal| UploadError::Provenance { stock, refusal };
            match stock {
                25 => {
                    gp100_pmu_therm_groups::emit_therm_device_window(tables, therm_provenance, out)
                        .map_err(refusal)
                }
                26 => {
                    gp100_pmu_therm_groups::emit_therm_channel_window(tables, therm_provenance, out)
                        .map_err(refusal)
                }
                _ => unreachable!(),
            }
        }
        28 | 29 => {
            let function = if stock == 28 {
                FUNC_THERM_0X0A
            } else {
                FUNC_THERM_0X04
            };
            if spec.kind != UploadKind::BuiltRpc
                || spec.unit != UNIT_THERM
                || spec.function != function
                || spec.bytes != REQUEST_BYTES as u16
                || spec.scratch != 0
                || spec.class.is_some()
                || spec.set_surface.is_some()
                || spec.copy_out_surface.is_some()
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            Ok(())
        }
        35 | 36 => {
            if spec.kind != UploadKind::BuiltRpc
                || spec.unit != 0x0d
                || spec.function != 0x0a
                || spec.bytes != 0x20
                || spec.scratch != 0
                || spec.class.is_some()
                || spec.set_surface.is_some()
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            Ok(())
        }
        38 => {
            if spec.kind != UploadKind::BuiltRpc
                || spec.unit != UNIT_PERF
                || spec.function != FUNC_PERF_VFE_LOAD
                || spec.bytes != REQUEST_BYTES as u16
                || spec.scratch != 0
                || spec.class.is_some()
                || spec.set_surface.is_some()
                || spec.copy_out_surface.is_some()
            {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            Ok(())
        }
        30..=34 | 37 => {
            let (Some(_surface), Some(region)) = (spec.set_surface, spec.set_region) else {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            };
            if spec.kind != UploadKind::BoardObjectSet {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
                });
            }
            let region = region as usize;
            if buffer.len() < region {
                return Err(UploadError::Buffer {
                    stock,
                    need: region,
                    got: buffer.len(),
                });
            }
            let out = &mut buffer[..region];
            let refusal = |refusal| UploadError::Provenance { stock, refusal };
            match stock {
                30 => {
                    if region != CLK_DOMAIN_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: CLK_DOMAIN_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_clk_groups::emit_clk_domain_window(tables, clk_provenance, out)
                        .map_err(refusal)
                }
                31 => {
                    if region != CLK_PROG_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: CLK_PROG_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_clk_groups::emit_clk_prog_window(tables, clk_provenance, out)
                        .map_err(refusal)
                }
                32 => {
                    if region != CLK_ADC_VIN_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: CLK_ADC_VIN_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_clk_groups::emit_clk_adc_vin_window(
                        tables,
                        calibration,
                        clk_provenance,
                        out,
                    )
                    .map_err(refusal)
                }
                33 => {
                    if region != CLK_NAFLL_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: CLK_NAFLL_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_clk_groups::emit_clk_nafll_window(tables, clk_provenance, out)
                        .map_err(refusal)
                }
                34 => {
                    if region != CLK_VF_POINT_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: CLK_VF_POINT_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_clk_groups::emit_clk_vf_point_window(tables, clk_provenance, out)
                        .map_err(refusal)
                }
                37 => {
                    if region != CLK_FREQ_CONTROL_REGION_BYTES {
                        return Err(UploadError::Buffer {
                            stock,
                            need: CLK_FREQ_CONTROL_REGION_BYTES,
                            got: region,
                        });
                    }
                    gp100_pmu_clk_groups::emit_clk_freq_control_window(tables, clk_provenance, out)
                        .map_err(refusal)
                }
                _ => unreachable!(),
            }
        }
        _ => Err(UploadError::Plan {
            stock,
            refusal: gp100_pmu_upload::Refusal::UnknownRequest { stock },
        }),
    }
}

/// Builds the voltage guard window from the parsed tables: the rails' boot
/// voltages as baseline, inside each device's own `[min_uv, max_uv]`.
fn guard_for<'r, T: Gp100TableSource<'r> + ?Sized>(tables: &T) -> Option<VoltageGuard> {
    let rails = tables.voltage().rails();
    let logic = tables.voltage().device_for_domain(DOMAIN_LOGIC)?;
    let sram = tables.voltage().device_for_domain(DOMAIN_SRAM)?;
    VoltageGuard::new(
        [rails[0].boot_uv, rails[1].boot_uv],
        [logic.min_uv, sram.min_uv],
        [logic.max_uv, sram.max_uv],
    )
}

/// Uploads the PERF `#1..#4`, PMU GPIO `#16`, VOLT `#17..#19`, THERM
/// `#25/#26` and CLK `#30..#34`/`#37` super-surface SETs plus `#20 VOLT_LOAD`,
/// the `#23/#28/#29` THERM RPCs, `#35/#36` `CLK_LOAD` and `#38` PERF LOAD/VFE
/// active through the signed session's guarded write handle.
///
/// `tables` is the card's parsed P100 table set, `rom` its bounded PROM copy
/// (for the PERF VBIOS encoder) and `buffer` a heap buffer of at least
/// [`BUFFER_BYTES`]. Every table, payload and metadata check runs before the
/// write handle is opened; then each step writes its pre-encoded region with
/// [`Session::post_start_write`] write handle's `write_surface` and sends the allowlisted `BOARDOBJ_GRP_CMD`
/// SET (or the bare `#16` GPIO pin-table RPC, `#20` `VOLT_LOAD` RPC and
/// `#35/#36` `CLK_LOAD`, `#23/#28/#29` THERM and `#38` PERF LOAD/VFE active
/// RPCs) with the stock scratch size. The CLK ADC/VIN calibration words are
/// supplied as zero words in this experiment. Clock/voltage registers are not
/// touched. Any error fails closed:
/// a payload/provenance error sends nothing, and a post-start error shuts the
/// transport down and marks the session.
#[inline(never)]
pub fn upload_volt_tables<'r, T: Gp100TableSource<'r> + ?Sized, H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
    rom: &[u8],
    tables: &T,
    buffer: &mut [u8],
) -> Result<(), UploadError> {
    if buffer.len() < BUFFER_BYTES {
        return Err(UploadError::Buffer {
            stock: 0,
            need: BUFFER_BYTES,
            got: buffer.len(),
        });
    }
    let provenance = LayoutProvenance::p100(tables)
        .map_err(|refusal| UploadError::Provenance { stock: 0, refusal })?;
    let therm_provenance = gp100_pmu_therm_groups::LayoutProvenance::p100(tables)
        .map_err(|refusal| UploadError::Provenance { stock: 0, refusal })?;
    let clk_provenance = gp100_pmu_clk_groups::LayoutProvenance::p100(tables)
        .map_err(|refusal| UploadError::Provenance { stock: 0, refusal })?;
    let mut calibration = [AdcCalibration {
        device_id: 0,
        word_18: 0,
        word_1c: 0,
    }; CLK_ADC_VIN_COUNT];
    for (slot, vin) in tables.clocks().vins.vins().enumerate() {
        let Some(entry) = calibration.get_mut(slot) else {
            return Err(UploadError::Provenance {
                stock: 32,
                refusal: gp100_pmu_volt_therm_clk::Refusal::ClkAdcCalibration,
            });
        };
        entry.device_id = vin.device_id;
    }
    let bit = rom_bit::locate_validated(rom).ok_or(UploadError::Vbios)?;
    let vb = Vbios::new(rom, bit as u32, 0, 0).ok_or(UploadError::Vbios)?;
    let gp100rom = Gp100Rom::new(rom).map_err(|_| UploadError::Vbios)?;
    let mut guard = guard_for(tables).ok_or(UploadError::Guard)?;

    // Validate every step's payload before opening the write handle or
    // writing any surface; a refusal here sends nothing.
    for &stock in &STEPS {
        build_step_payload(
            tables,
            provenance,
            &vb,
            &gp100rom,
            therm_provenance,
            clk_provenance,
            &calibration,
            stock,
            buffer,
        )?;
    }

    let mut post = session
        .post_start_write(transport, &mut guard)
        .map_err(|error| UploadError::Surface { stock: 0, error })?;
    for &stock in &STEPS {
        let spec = gp100_pmu_upload::plan_for(stock)
            .map_err(|refusal| UploadError::Plan { stock, refusal })?;
        if stock == GPIO_PIN_STOCK {
            build_step_payload(
                tables,
                provenance,
                &vb,
                &gp100rom,
                therm_provenance,
                clk_provenance,
                &calibration,
                stock,
                buffer,
            )?;
            post.call(host, &mut buffer[..GPIO_PIN_REQUEST_BYTES], 0)
                .map_err(|error| UploadError::GroupSet { stock, error })?;
            continue;
        }
        if stock == 20 {
            let mut request = build_volt_load_rpc();
            if request.len() != usize::from(spec.bytes) {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            post.call(host, &mut request, usize::from(spec.scratch))
                .map_err(|error| UploadError::VoltLoad { error })?;
            continue;
        }
        if stock == 35 || stock == 36 {
            let mut request = if stock == 35 {
                gp100_pmu_upload::build_clk_load_vin_rpc()
            } else {
                gp100_pmu_upload::build_clk_load_average_rpc()
            };
            if request.len() != usize::from(spec.bytes) {
                return Err(UploadError::Plan {
                    stock,
                    refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                });
            }
            post.call(host, &mut request, usize::from(spec.scratch))
                .map_err(|error| UploadError::ClkLoad { stock, error })?;
            continue;
        }
        match stock {
            23 => {
                let mut request = gp100_pmu_upload::build_therm_0x06_rpc();
                if request.len() != usize::from(spec.bytes) {
                    return Err(UploadError::Plan {
                        stock,
                        refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                    });
                }
                post.call(host, &mut request, usize::from(spec.scratch))
                    .map_err(|error| UploadError::GroupSet { stock, error })?;
                continue;
            }
            28 => {
                let mut request = gp100_pmu_upload::build_therm_0x0a_rpc();
                if request.len() != usize::from(spec.bytes) {
                    return Err(UploadError::Plan {
                        stock,
                        refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                    });
                }
                post.call(host, &mut request, usize::from(spec.scratch))
                    .map_err(|error| UploadError::GroupSet { stock, error })?;
                continue;
            }
            29 => {
                let mut request = gp100_pmu_upload::build_therm_0x04_rpc();
                if request.len() != usize::from(spec.bytes) {
                    return Err(UploadError::Plan {
                        stock,
                        refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                    });
                }
                post.call(host, &mut request, usize::from(spec.scratch))
                    .map_err(|error| UploadError::GroupSet { stock, error })?;
                continue;
            }
            38 => {
                let mut request = gp100_pmu_upload::build_perf_load_vfe_active_rpc();
                if request.len() != usize::from(spec.bytes) {
                    return Err(UploadError::Plan {
                        stock,
                        refusal: gp100_pmu_upload::Refusal::UnprovenBody { stock },
                    });
                }
                post.call(host, &mut request, usize::from(spec.scratch))
                    .map_err(|error| UploadError::GroupSet { stock, error })?;
                continue;
            }
            _ => {}
        }
        let (Some(surface), Some(region)) = (spec.set_surface, spec.set_region) else {
            return Err(UploadError::Plan {
                stock,
                refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
            });
        };
        let Some(class) = spec.class else {
            return Err(UploadError::Plan {
                stock,
                refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
            });
        };
        let region = region as usize;
        build_step_payload(
            tables,
            provenance,
            &vb,
            &gp100rom,
            therm_provenance,
            clk_provenance,
            &calibration,
            stock,
            buffer,
        )?;
        let out = &buffer[..region];
        post.write_surface(host, surface, out)
            .map_err(|error| UploadError::Surface { stock, error })?;
        let mut request = group_request(spec.unit, class, false);
        if request.len() != REQUEST_BYTES || spec.bytes != REQUEST_BYTES as u16 {
            return Err(UploadError::Plan {
                stock,
                refusal: gp100_pmu_upload::Refusal::UnprovenPayload { stock },
            });
        }
        post.call(host, &mut request, usize::from(spec.scratch))
            .map_err(|error| UploadError::GroupSet { stock, error })?;
    }
    Ok(())
}

#[cfg(test)]
#[path = "gp100_pmu_volt_upload_tests.rs"]
pub(super) mod tests;
