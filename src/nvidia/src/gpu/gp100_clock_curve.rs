//! Pure clock-curve evaluation and target-rail grid search for the split-rail
//! Tesla P100 (GP100).
//!
//! The clock programming table's master programs carry two VF entries whose
//! `vfe_equation` roots name VFE curves. `[O]` Recorded stock P100 runs
//! evaluate VFE curves and select a rail target per clock point; `[A]` the
//! GV100 rail path evaluates one GPC curve over a voltage grid the same way.
//! This module is the pure P100 CPU side: it evaluates a caller-supplied VFE
//! clock curve over a regulator's exact voltage grid, chooses the lowest grid
//! voltage that reaches a requested GPC2CLK on each rail, searches the small
//! LOGIC/SRAM grid pairs for one that passes [`gp100_rail_target::validate`],
//! and returns the chosen target. It reads no register, sends no PMU message,
//! writes no voltage. The opt-in `gp100_plan_rails` kernel plan path calls the
//! proof helpers and `target_rails_raw`; the default `gp100_plan` path keeps
//! its measured boot rails and boot-rung clamp.
//!
//! Caller-supplied and refused rather than guessed:
//! - The VF-entry-to-rail mapping: the two P100 VF entries are not proven to be
//!   the LOGIC and SRAM clock curves (`[I]`; see `gp100_clock_tables.rs`), and
//!   `gain_equation` is not a rail voltage curve. The caller supplies one
//!   [`ClockCurve`] per rail in a [`CurveMap`]; [`CurveMap::from_gpc_program`]
//!   refuses as [`Refusal::VfRailMappingUnproven`].
//! - The curve output units: it is not established whether a curve returns
//!   the card's 1x MHz or the plan's doubled (2x) MHz. The caller states the
//!   units with [`CurveUnits`]; [`ClockCurve::evaluate`] returns the predicted
//!   plan clock in 2x kHz, rounded down.
//! - Temperature and fuses: evaluation takes a validated [`Temperature`]
//!   (1..=125 C, as `gp100_rail_target` defines it) and an explicit
//!   [`FusePolicy`]. `Defaults` chooses the VBIOS default fuse words; `Raw`
//!   supplies per-variable words and a missing reached fuse is refused through
//!   `gp100_vfe`.
//! - Unsupported tables: a LOGIC device that is not the type-1 GPIO VID
//!   regulator, an SRAM device that is not PSV, a missing device, an invalid
//!   rail index, an unreachable target, or a root that reaches a refused VFE
//!   equation (`EQU_QUADRATIC_FXP`, for example) all return [`Refusal`].
//!
//! Grid and policy search:
//! - Each rail's grid is the exact set of voltages its regulator can make
//!   inside `device.min_uv..=min(device.max_uv, rails.limit_uv)` in ascending
//!   order: LOGIC through the type-1 `gpio_vid_uv` codes (descending codes
//!   for the P100's negative scale), SRAM through the PSV `pwm_uv` duties.
//!   Duplicate voltages and values outside the device or caller range are
//!   skipped.
//! - The whole checked grid is evaluated; a curve that decreases as voltage
//!   rises is refused as [`Refusal::NotMonotonic`]. The first exact grid
//!   voltage whose predicted clock reaches the target is that rail's curve
//!   minimum.
//! - Pairs `(logic >= logic_min, sram >= sram_min)` are tried in ascending
//!   LOGIC order and then ascending SRAM order, so the first pair that passes
//!   [`gp100_rail_target::validate`] is the lowest LOGIC voltage that admits a
//!   policy-valid SRAM voltage, with the lowest such SRAM voltage. Validation
//!   keeps device minimum/maximum, the caller rail cap, exact grid, VFE Vmin,
//!   reliability and over-voltage limits and the policy delta enforced by the
//!   existing helper. When no pair passes, the first validator refusal is
//!   returned as [`Refusal::Validation`], keeping its device, limit, delta and
//!   VFE diagnostics.
//! - An optional [`BootCheck`] hook requires every curve to predict the measured
//!   boot GPC2CLK at the measured boot rail within an explicit two-sided
//!   tolerance before a target is derived (a short prediction and a 2x-vs-1x
//!   unit over-prediction both fail). It is explicit (`None` skips it; `Some`
//!   checks it) and does not guess the measured point.
//! - Checked-live entry: [`target_rails_checked_live`] is the only entry a
//!   live caller may use. It requires [`FusePolicy::Raw`] words read through
//!   the proven `gp100_vfe_fuses` descriptors (the caller passes that
//!   provider's [`DecodedFuses`]; the entry re-decodes and compares it),
//!   every fuse variable present, a mandatory two-sided [`BootCheck`] with an
//!   explicit tolerance, and a validated [`Temperature`] (1..=125 C).
//!   `FusePolicy::Defaults` refuses as [`Refusal::DefaultFuses`], a missing
//!   raw word as [`Refusal::MissingRawFuse`]. The permissive [`target_rails`]
//!   (`Defaults` allowed, boot check optional) remains for synthetic tests
//!   and real-ROM diagnostics only.
//!
//! Pure proof helpers (no live caller, no hardware):
//! - [`CurveMap::prove_equal_gpc_program`] evaluates a master program's two VF
//!   roots at every exact LOGIC and SRAM device grid voltage and returns the
//!   explicit LOGIC/SRAM map only when both roots agree everywhere; the
//!   equality makes the VF-entry-to-rail mapping unobservable for that program.
//! - [`curve_output_range`] measures a curve root's output range over every
//!   exact grid voltage of both rail devices (refusing a curve that falls as
//!   voltage rises), and [`units_from_range`] accepts [`CurveUnits::Mhz2x`]
//!   only when that measured range matches the plan's GPC2CLK point range in
//!   2x kHz. The P100 fixture's plan range is 810_000..2_657_000 kHz, so 2x
//!   output is 810..=2657 MHz; read as 1x it would be 1620..=5314 MHz in 2x
//!   units, above the 2657 MHz 2x (1328.5 MHz real) maximum the VBIOS names.
//!   [`CurveUnits::Mhz1x`] is accepted only for an exact half-rate range
//!   (405..=1328.5 MHz here); any other range is refused as
//!   [`Refusal::UnitsUnproven`].
//!
//! These helpers prove only what they measure for the caller's tables and
//! inputs; the live path still requires an explicit [`CurveMap`], raw fuses
//! and a boot check. `EQU_QUADRATIC_FXP` and stock's exact target-selection
//! rule remain unestablished. Do not wire a derived target into a live move
//! without that evidence and hardware validation.

use super::{
    gp100_clock_plan::ClockPlan,
    gp100_clock_tables::ClockProgram,
    gp100_operating_point::{Point, Rails, RAILS},
    gp100_perf_tables::{Vfe, MAX_VARIABLES, VAR_SENSED_FUSE},
    gp100_rail_target::{self, fill_fuses, FusePolicy, Target, Temperature, Validated},
    gp100_vfe::{self, Inputs, Limits, Refusal as VfeRefusal},
    gp100_vfe_fuses::{decode_fuses, DecodedFuses},
    gp100_voltage::{
        VoltageDevice, VoltageTables, DEVICE_PSV, DEVICE_TYPE_1, DOMAIN_LOGIC, DOMAIN_SRAM,
    },
};

/// LOGIC rail index in [`RAILS`] order.
pub const RAIL_LOGIC: u8 = 0;
/// SRAM rail index in [`RAILS`] order.
pub const RAIL_SRAM: u8 = 1;

const RAIL_DOMAINS: [u8; RAILS] = [DOMAIN_LOGIC, DOMAIN_SRAM];

/// Output units of a VFE clock curve. Neither nvgpu nor the P100 tables
/// establish them, so the caller must state them; this module never detects
/// or guesses them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurveUnits {
    /// The equation returns the card's 1x clock in MHz.
    Mhz1x,
    /// The equation returns the plan's doubled (2x) clock in MHz, the value
    /// `gp100_clock_plan::point_khz` reports in kHz.
    Mhz2x,
}

impl CurveUnits {
    /// Convert a Q16.16 curve value in MHz to whole 2x kHz, rounded down.
    fn to_khz(self, q16: i64) -> i64 {
        let scale = match self {
            Self::Mhz1x => 2_000i128,
            Self::Mhz2x => 1_000i128,
        };
        let khz = (i128::from(q16) * scale).div_euclid(i128::from(1u32 << 16));
        // gp100_vfe bounds q16 to +/- 2^50, so q16 * 2_000 fits i64.
        khz as i64
    }
}

/// One rail's VFE clock curve root and the units of its output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockCurve {
    /// VFE equation index of the clock curve.
    pub root: u8,
    /// Rail index in [`RAILS`] order; see [`RAIL_LOGIC`] and [`RAIL_SRAM`].
    pub rail: u8,
    /// Units the caller states for the equation's output.
    pub units: CurveUnits,
}

impl ClockCurve {
    /// Builds a curve for `rail` (0 LOGIC, 1 SRAM).
    pub fn new(root: u8, rail: u8, units: CurveUnits) -> Result<Self, Refusal> {
        if usize::from(rail) < RAILS {
            Ok(Self { root, rail, units })
        } else {
            Err(Refusal::Rail(rail))
        }
    }

    /// Evaluate the curve from prepared [`Inputs`] and return the predicted
    /// 2x clock in kHz, rounded down.
    pub fn evaluate_inputs(&self, vfe: &Vfe<'_>, inputs: &Inputs) -> Result<i64, Refusal> {
        rail_index(self.rail)?;
        let q16 = gp100_vfe::evaluate_q16(vfe, self.root, inputs).map_err(Refusal::Vfe)?;
        Ok(self.units.to_khz(q16))
    }

    /// Build [`Inputs`] from `temperature`, `fuses` and `volt_uv`, then
    /// evaluate the curve to the predicted 2x clock in kHz, rounded down.
    pub fn evaluate(
        &self,
        vfe: &Vfe<'_>,
        temperature: Temperature,
        fuses: FusePolicy,
        volt_uv: u32,
    ) -> Result<i64, Refusal> {
        let mut inputs = Inputs::new(temperature.celsius(), volt_uv);
        fill_fuses(&mut inputs, vfe, &fuses);
        self.evaluate_inputs(vfe, &inputs)
    }
}

/// Output bounds one curve root reaches over the exact LOGIC and SRAM device
/// grids, in Q16.16 MHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CurveRange {
    /// Lowest curve value over both grids, in Q16.16.
    pub low_q16: i64,
    /// Highest curve value over both grids, in Q16.16.
    pub high_q16: i64,
}

/// Measure the output range of one curve root over every exact grid voltage of
/// both rail devices (inside the device limits and the caller rail cap), at
/// `temperature` and `fuses`. Each rail's values must rise with voltage, else
/// the scan refuses as [`Refusal::NotMonotonic`]; an evaluation error is
/// [`Refusal::Vfe`].
pub fn curve_output_range(
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    root: u8,
) -> Result<CurveRange, Refusal> {
    let mut bounds: Option<(i64, i64)> = None;
    for rail in [RAIL_LOGIC, RAIL_SRAM] {
        let device = rail_device(voltage, rail)?;
        let high = rail_high_uv(device, rails, rail)?;
        let mut grid = RailGrid::new(device, rail)?;
        let mut inputs = Inputs::new(temperature.celsius(), device.min_uv);
        fill_fuses(&mut inputs, vfe, &fuses);
        let mut previous = None;
        let mut points = false;
        while let Some(uv) = grid.next_uv(device.min_uv, high) {
            inputs.volt_uv = uv;
            let value = gp100_vfe::evaluate_q16(vfe, root, &inputs).map_err(Refusal::Vfe)?;
            if previous.is_some_and(|last| value < last) {
                return Err(Refusal::NotMonotonic { rail });
            }
            previous = Some(value);
            points = true;
            bounds = Some(match bounds {
                Some((low, high)) => (low.min(value), high.max(value)),
                None => (value, value),
            });
        }
        if !points {
            return Err(Refusal::EmptyGrid(rail));
        }
    }
    let (low_q16, high_q16) = bounds.ok_or(Refusal::EmptyGrid(RAIL_LOGIC))?;
    Ok(CurveRange { low_q16, high_q16 })
}

/// Prove a curve's output units by matching its measured output range to the
/// clock plan's GPC2CLK range in 2x kHz.
///
/// A [`CurveUnits::Mhz2x`] curve returns the plan's doubled clock, so its MHz
/// output range must equal `expected_khz / 1000`; a [`CurveUnits::Mhz1x`]
/// curve returns the card's 1x clock, half that, so its MHz output range must
/// equal `expected_khz / 2000`. The 2x interpretation is accepted only for the
/// exact first mapping, the 1x interpretation only for the exact second, and a
/// range matching neither (or both) is refused as
/// [`Refusal::UnitsUnproven`].
pub fn units_from_range(
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    root: u8,
    expected_min_khz: u32,
    expected_max_khz: u32,
) -> Result<CurveUnits, Refusal> {
    let range = curve_output_range(vfe, voltage, rails, temperature, fuses, root)?;
    let refuse = Refusal::UnitsUnproven {
        root,
        low_q16: range.low_q16,
        high_q16: range.high_q16,
    };
    if expected_min_khz > expected_max_khz {
        return Err(refuse);
    }
    let expected_min = i128::from(expected_min_khz) << 16;
    let expected_max = i128::from(expected_max_khz) << 16;
    let matches = |khz_per_mhz: i128| {
        i128::from(range.low_q16) * khz_per_mhz == expected_min
            && i128::from(range.high_q16) * khz_per_mhz == expected_max
    };
    match (matches(1_000), matches(2_000)) {
        (true, false) => Ok(CurveUnits::Mhz2x),
        (false, true) => Ok(CurveUnits::Mhz1x),
        _ => Err(refuse),
    }
}

/// Explicit mapping of both split rails to their VFE clock curves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CurveMap {
    curves: [ClockCurve; RAILS],
}

impl CurveMap {
    /// Map LOGIC and SRAM to their own curve roots and units. A curve whose
    /// rail field does not match its position is refused.
    pub fn new(logic: ClockCurve, sram: ClockCurve) -> Result<Self, Refusal> {
        if logic.rail != RAIL_LOGIC {
            return Err(Refusal::Rail(logic.rail));
        }
        if sram.rail != RAIL_SRAM {
            return Err(Refusal::Rail(sram.rail));
        }
        Ok(Self {
            curves: [logic, sram],
        })
    }

    /// The two curves in [`RAILS`] order.
    pub const fn curves(&self) -> [ClockCurve; RAILS] {
        self.curves
    }

    /// Refused: a P100 master clock program's two VF entries are not proven to
    /// map to LOGIC and SRAM (and its `gain_equation` is not a rail curve). A
    /// caller must supply the roots and units with [`CurveMap::new`].
    pub fn from_gpc_program(_program: &ClockProgram) -> Result<Self, Refusal> {
        Err(Refusal::VfRailMappingUnproven)
    }

    /// Prove that a clock program's two VF roots are the same clock curve and
    /// return the explicit LOGIC/SRAM mapping for `units`.
    ///
    /// Both roots are evaluated at every exact grid voltage of the LOGIC and
    /// SRAM regulator devices inside the device limits and the caller rail
    /// cap, at `temperature` and `fuses`. Any evaluation error is returned as
    /// [`Refusal::Vfe`]; the first voltage where the two roots differ is
    /// [`Refusal::CurveMismatch`]. On success the roots are returned in VF
    /// order with `units`: the proven equality makes the VF-entry-to-rail
    /// mapping unobservable for this program, so the map carries no mapping
    /// guess.
    pub fn prove_equal_gpc_program(
        program: &ClockProgram,
        vfe: &Vfe<'_>,
        voltage: &VoltageTables,
        rails: &Rails,
        temperature: Temperature,
        fuses: FusePolicy,
        units: CurveUnits,
    ) -> Result<Self, Refusal> {
        let roots = [program.vf[0].vfe_equation, program.vf[1].vfe_equation];
        for rail in [RAIL_LOGIC, RAIL_SRAM] {
            let device = rail_device(voltage, rail)?;
            let high = rail_high_uv(device, rails, rail)?;
            let mut grid = RailGrid::new(device, rail)?;
            let mut inputs = Inputs::new(temperature.celsius(), device.min_uv);
            fill_fuses(&mut inputs, vfe, &fuses);
            while let Some(uv) = grid.next_uv(device.min_uv, high) {
                inputs.volt_uv = uv;
                let first =
                    gp100_vfe::evaluate_q16(vfe, roots[0], &inputs).map_err(Refusal::Vfe)?;
                let second =
                    gp100_vfe::evaluate_q16(vfe, roots[1], &inputs).map_err(Refusal::Vfe)?;
                if first != second {
                    return Err(Refusal::CurveMismatch {
                        rail,
                        volt_uv: uv,
                        first_root: roots[0],
                        second_root: roots[1],
                        first_q16: first,
                        second_q16: second,
                    });
                }
            }
        }
        CurveMap::new(
            ClockCurve::new(roots[0], RAIL_LOGIC, units)?,
            ClockCurve::new(roots[1], RAIL_SRAM, units)?,
        )
    }

    /// Check that both curves predict the measured boot GPC2CLK at the measured
    /// boot rail voltages within [`BootCheck::tolerance_khz`] on both sides.
    /// `None` skips this hook; a caller that has the measured boot point can
    /// make the check explicit before trusting derived targets.
    pub fn check_boot(
        &self,
        vfe: &Vfe<'_>,
        temperature: Temperature,
        fuses: FusePolicy,
        boot: BootCheck,
    ) -> Result<(), Refusal> {
        let low = i64::from(boot.gpc2_khz) - i64::from(boot.tolerance_khz);
        let high = i64::from(boot.gpc2_khz) + i64::from(boot.tolerance_khz);
        for curve in self.curves {
            let rail = rail_index(curve.rail)?;
            let predicted_khz = curve.evaluate(vfe, temperature, fuses, boot.rails_uv[rail])?;
            if predicted_khz < low || predicted_khz > high {
                return Err(Refusal::BootCurve {
                    rail: curve.rail,
                    predicted_khz,
                    boot_khz: boot.gpc2_khz,
                });
            }
        }
        Ok(())
    }
}

/// Measured boot point for the optional curve self-check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootCheck {
    /// Measured LOGIC and SRAM rail voltages in microvolts, in [`RAILS`] order.
    pub rails_uv: [u32; RAILS],
    /// Measured boot GPC2CLK in 2x kHz, the plan's unit.
    pub gpc2_khz: u32,
    /// Allowed absolute difference (2x kHz) between each curve's prediction at
    /// the measured boot rail and `gpc2_khz`; the check refuses a prediction
    /// below or above that band.
    pub tolerance_khz: u32,
}

/// A derived target that passed [`gp100_rail_target::validate`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DerivedTarget {
    /// The chosen P0 clock point and split-rail voltages.
    target: Target,
    /// Lowest exact grid voltage of each rail whose curve reaches the point's
    /// GPC2CLK, in [`RAILS`] order.
    pub curve_min_uv: [u32; RAILS],
    /// The curve mapping used to derive the target.
    pub curves: CurveMap,
    validated: Validated,
}

impl DerivedTarget {
    /// The chosen P0 clock point and split-rail voltages.
    pub fn target(&self) -> &Target {
        &self.target
    }

    /// The validated point, whose clocks are the plan's point for the target.
    pub fn point(&self) -> &Point {
        self.validated.point()
    }

    /// The VFE rail limits and policy deltas evaluated at the target.
    pub fn limits(&self) -> &Limits {
        self.validated.limits()
    }

    /// The existing validator's result.
    pub fn validated(&self) -> &Validated {
        &self.validated
    }
}

/// Why a curve or target was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// A VFE curve or limit equation failed to evaluate (`QuadraticFxp`,
    /// `MissingFuse`, `Range`, `Overflow`, an absent equation, ...).
    Vfe(VfeRefusal),
    /// Rail index is not in [`RAILS`] order (0 LOGIC, 1 SRAM).
    Rail(u8),
    /// The voltage tables have no regulator device for this rail.
    MissingDevice(u8),
    /// The rail device is not the P100 regulator shape this module can grid:
    /// type-1 GPIO VID for LOGIC, PSV for SRAM.
    UnsupportedDevice { rail: u8, kind: u8 },
    /// The rail's curve decreases as voltage rises over the checked grid.
    NotMonotonic { rail: u8 },
    /// No exact grid voltage inside the rail device and caller limits reaches
    /// the requested clock.
    Unreachable { rail: u8, target_khz: u32 },
    /// The two VF entries of a clock program are not proven to map to LOGIC
    /// and SRAM.
    VfRailMappingUnproven,
    /// The two VF roots of a clock program evaluated differently at an exact
    /// grid voltage of `rail`.
    CurveMismatch {
        rail: u8,
        volt_uv: u32,
        first_root: u8,
        second_root: u8,
        first_q16: i64,
        second_q16: i64,
    },
    /// A rail device produced no exact grid voltage inside the device and
    /// caller rail limits, so no curve output range could be measured.
    EmptyGrid(u8),
    /// The curve's measured output range matches neither the 2x nor the 1x
    /// interpretation of the expected plan GPC2CLK range.
    UnitsUnproven {
        root: u8,
        low_q16: i64,
        high_q16: i64,
    },
    /// The two VF roots of a clock program proved different output units, so
    /// no single [`CurveUnits`] can describe the map.
    UnitsDisagree { first_root: u8, second_root: u8 },
    /// The boot self-check found a curve outside the tolerance around the
    /// measured boot clock at the measured boot rail.
    BootCurve {
        rail: u8,
        predicted_khz: i64,
        boot_khz: u32,
    },
    /// The plan gave a zero GPC2CLK for the requested target.
    Clock,
    /// A LOGIC/SRAM grid pair was refused by [`gp100_rail_target::validate`]:
    /// the first refusal of the search, kept for its device, limit, delta and
    /// VFE diagnostics.
    Validation(gp100_rail_target::Refusal),
    /// No LOGIC/SRAM grid pair existed to validate.
    NoFeasiblePair,
    /// The checked-live entry was given [`FusePolicy::Defaults`] (VBIOS
    /// default fuse words); live derivation requires raw words read through
    /// the proven fuse descriptors.
    DefaultFuses,
    /// A `VAR_SENSED_FUSE` variable has no raw word in the checked-live
    /// `FusePolicy::Raw` (VFE variable index).
    MissingRawFuse(u8),
    /// The plan has more distinct rungs than the fixed per-rung plan cap
    /// ([`crate::gpu::gp100_rail_plan::MAX_PLAN_RUNGS`]).
    TooManyRungs,
    /// The plan's rung table was empty, so no target could be derived.
    NoRungs,
    /// The caller-supplied fuse descriptors disagree with a fresh
    /// `gp100_vfe_fuses` decode of this VFE table (first differing variable).
    UnprovenFuse(u8),
    /// The VFE fuse variables could not be decoded to proven descriptors.
    Fuses(crate::gpu::gp100_vfe_fuses::Refusal),
}

fn rail_index(rail: u8) -> Result<usize, Refusal> {
    let index = usize::from(rail);
    if index < RAILS {
        Ok(index)
    } else {
        Err(Refusal::Rail(rail))
    }
}

fn rail_device(voltage: &VoltageTables, rail: u8) -> Result<&VoltageDevice, Refusal> {
    let index = rail_index(rail)?;
    voltage
        .device_for_domain(RAIL_DOMAINS[index])
        .ok_or(Refusal::MissingDevice(rail))
}

fn rail_high_uv(device: &VoltageDevice, rails: &Rails, rail: u8) -> Result<u32, Refusal> {
    let limit = rails
        .limit_uv(usize::from(rail))
        .ok_or(Refusal::MissingDevice(rail))?;
    Ok(device.max_uv.min(limit))
}

#[derive(Clone, Copy)]
enum GridKind {
    Gpio { mask: u8, descending: bool },
    Psv { period: u32 },
}

/// Ascending exact voltages one rail's regulator can make, skipping duplicate
/// values and values outside the requested window.
struct RailGrid<'a> {
    device: &'a VoltageDevice,
    kind: GridKind,
    count: u32,
    index: u32,
    last: Option<u32>,
}

impl<'a> RailGrid<'a> {
    fn new(device: &'a VoltageDevice, rail: u8) -> Result<Self, Refusal> {
        let index = rail_index(rail)?;
        let unsupported = Refusal::UnsupportedDevice {
            rail,
            kind: device.kind,
        };
        let (kind, count) = if index == 0 {
            if device.kind != DEVICE_TYPE_1 {
                return Err(unsupported);
            }
            let mask = device.vid_mask().ok_or(unsupported)?;
            let descending = device.scale_uv < 0;
            let count = if device.scale_uv == 0 {
                1
            } else {
                u32::from(mask) + 1
            };
            (GridKind::Gpio { mask, descending }, count)
        } else {
            if device.kind != DEVICE_PSV {
                return Err(unsupported);
            }
            let period = device.pwm_period().ok_or(unsupported)?;
            (
                GridKind::Psv { period },
                period.checked_add(1).ok_or(unsupported)?,
            )
        };
        Ok(Self {
            device,
            kind,
            count,
            index: 0,
            last: None,
        })
    }

    fn uv_at(&self, index: u32) -> Option<u32> {
        let raw = match self.kind {
            GridKind::Gpio { mask, descending } => {
                let code = if descending {
                    u32::from(mask) - index
                } else {
                    index
                };
                self.device.gpio_vid_uv(u8::try_from(code).ok()?)?
            }
            GridKind::Psv { period } => self.device.pwm_uv(index, period)?,
        };
        u32::try_from(raw).ok()
    }

    fn next_uv(&mut self, low: u32, high: u32) -> Option<u32> {
        while self.index < self.count {
            let index = self.index;
            self.index += 1;
            let Some(uv) = self.uv_at(index) else {
                continue;
            };
            if uv < low || uv > high || self.last == Some(uv) {
                continue;
            }
            self.last = Some(uv);
            return Some(uv);
        }
        None
    }
}

fn scan_curve(
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    curve: ClockCurve,
    target_khz: u32,
) -> Result<u32, Refusal> {
    rail_index(curve.rail)?;
    let device = rail_device(voltage, curve.rail)?;
    let high = rail_high_uv(device, rails, curve.rail)?;
    let mut grid = RailGrid::new(device, curve.rail)?;
    let mut inputs = Inputs::new(temperature.celsius(), device.min_uv);
    fill_fuses(&mut inputs, vfe, &fuses);
    let mut previous = None;
    let mut minimum = None;
    while let Some(uv) = grid.next_uv(device.min_uv, high) {
        inputs.volt_uv = uv;
        let predicted_khz = curve.evaluate_inputs(vfe, &inputs)?;
        if previous.is_some_and(|last| predicted_khz < last) {
            return Err(Refusal::NotMonotonic { rail: curve.rail });
        }
        previous = Some(predicted_khz);
        if minimum.is_none() && predicted_khz >= i64::from(target_khz) {
            minimum = Some(uv);
        }
    }
    minimum.ok_or(Refusal::Unreachable {
        rail: curve.rail,
        target_khz,
    })
}

/// The lowest exact grid voltage on `curve`'s rail, inside its regulator
/// device and caller `rails` limits, whose predicted clock reaches
/// `target_khz` (2x kHz). The whole checked grid is evaluated for monotonicity
/// first. `target_khz` is not mapped through a clock plan; see
/// [`target_rails`] for a target in plan units.
pub fn curve_grid_uv(
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    curve: ClockCurve,
    target_khz: u32,
) -> Result<u32, Refusal> {
    scan_curve(vfe, voltage, rails, temperature, fuses, curve, target_khz)
}

/// Derive the split-rail target for a requested P0 GPC2CLK, in the plan's 2x
/// kHz units, at `temperature` and `fuses`, and return it only after
/// [`gp100_rail_target::validate`] accepts it.
///
/// Diagnostic/synthetic entry: [`FusePolicy::Defaults`] and `boot: None` are
/// accepted here for tests and ROM diagnostics. Live derivation must use
/// [`target_rails_checked_live`].
///
/// The curves are evaluated for the plan's GPC2CLK for `gpc2_khz`
/// (`plan.point_khz(gpc2_khz)[0]`), so `0` and `u32::MAX` select the plan's
/// lowest and highest rungs as in [`gp100_rail_target::validate`].
///
/// `boot` is the optional explicit self-check: when `Some`, both curves must
/// first reach the measured boot GPC2CLK at the measured boot rail voltages.
/// The curve root mapping and output units come only from `curves`.
pub fn target_rails(
    plan: &ClockPlan,
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    curves: CurveMap,
    gpc2_khz: u32,
    boot: Option<BootCheck>,
) -> Result<DerivedTarget, Refusal> {
    if let Some(boot) = boot {
        curves.check_boot(vfe, temperature, fuses, boot)?;
    }
    let [clock_khz, ..] = plan.point_khz(gpc2_khz);
    if clock_khz == 0 {
        return Err(Refusal::Clock);
    }
    let [logic, sram] = curves.curves();
    let logic_min = scan_curve(vfe, voltage, rails, temperature, fuses, logic, clock_khz)?;
    let sram_min = scan_curve(vfe, voltage, rails, temperature, fuses, sram, clock_khz)?;
    let (target, validated) = search_pairs(
        voltage,
        rails,
        curves,
        logic_min,
        sram_min,
        gpc2_khz,
        |target| gp100_rail_target::validate(plan, vfe, voltage, rails, temperature, fuses, target),
    )?;
    Ok(DerivedTarget {
        target,
        curve_min_uv: [logic_min, sram_min],
        curves,
        validated,
    })
}

/// Search the LOGIC/SRAM grid pairs `(logic >= logic_min, sram >= sram_min)`
/// in ascending LOGIC then SRAM order and return the first pair whose `check`
/// accepts it, together with the check's value. The first validator refusal is
/// kept as [`Refusal::Validation`] when no pair passes, else
/// [`Refusal::NoFeasiblePair`].
fn search_pairs<V>(
    voltage: &VoltageTables,
    rails: &Rails,
    curves: CurveMap,
    logic_min: u32,
    sram_min: u32,
    gpc2_khz: u32,
    mut check: impl FnMut(Target) -> Result<V, gp100_rail_target::Refusal>,
) -> Result<(Target, V), Refusal> {
    let [logic, sram] = curves.curves();
    let logic_device = rail_device(voltage, logic.rail)?;
    let sram_device = rail_device(voltage, sram.rail)?;
    let logic_high = rail_high_uv(logic_device, rails, logic.rail)?;
    let sram_high = rail_high_uv(sram_device, rails, sram.rail)?;
    let mut first_refusal = None;
    let mut logic_grid = RailGrid::new(logic_device, logic.rail)?;
    while let Some(logic_uv) = logic_grid.next_uv(logic_min, logic_high) {
        let mut sram_grid = RailGrid::new(sram_device, sram.rail)?;
        while let Some(sram_uv) = sram_grid.next_uv(sram_min, sram_high) {
            let target = Target {
                gpc2_khz,
                rails_uv: [logic_uv, sram_uv],
            };
            match check(target) {
                Ok(value) => return Ok((target, value)),
                Err(refusal) => {
                    if first_refusal.is_none() {
                        first_refusal = Some(refusal);
                    }
                }
            }
        }
    }
    Err(first_refusal.map_or(Refusal::NoFeasiblePair, Refusal::Validation))
}

/// Refuse a raw fuse set unless every `VAR_SENSED_FUSE` variable in the table
/// has a raw word.
fn require_raw_fuses(
    vfe: &Vfe<'_>,
    raw_fuses: &[Option<u32>; MAX_VARIABLES],
) -> Result<(), Refusal> {
    for index in 0..vfe.variable_count() as u8 {
        if vfe
            .variable(index)
            .is_some_and(|variable| variable[0] == VAR_SENSED_FUSE)
            && raw_fuses[usize::from(index)].is_none()
        {
            return Err(Refusal::MissingRawFuse(index));
        }
    }
    Ok(())
}

/// Derive the split-rail target for a requested P0 GPC2CLK from raw fuse words
/// only and validate it through [`gp100_rail_target::validate_point_raw`].
///
/// Preconditions, refused rather than guessed:
/// - Every `VAR_SENSED_FUSE` variable in the table must carry a raw word
///   ([`Refusal::MissingRawFuse`]); [`FusePolicy::Defaults`] is never used or
///   constructed here.
/// - `curves` is an explicit proven [`CurveMap`]; this entry never derives a
///   mapping from a clock program ([`CurveMap::from_gpc_program`] still
///   refuses) and never checks a boot point.
///
/// The curve scan, pair search and rail/policy validation are [`target_rails`]'s
/// with the raw words; only the validated [`Target`] is returned so no
/// [`Validated`] limit table is materialised.
pub fn target_rails_raw(
    plan: &ClockPlan,
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    raw_fuses: &[Option<u32>; MAX_VARIABLES],
    curves: CurveMap,
    gpc2_khz: u32,
) -> Result<Target, Refusal> {
    require_raw_fuses(vfe, raw_fuses)?;
    let [clock_khz, ..] = plan.point_khz(gpc2_khz);
    if clock_khz == 0 {
        return Err(Refusal::Clock);
    }
    let fuses = FusePolicy::Raw(*raw_fuses);
    let [logic, sram] = curves.curves();
    let logic_min = scan_curve(vfe, voltage, rails, temperature, fuses, logic, clock_khz)?;
    let sram_min = scan_curve(vfe, voltage, rails, temperature, fuses, sram, clock_khz)?;
    let (target, ()) = search_pairs(
        voltage,
        rails,
        curves,
        logic_min,
        sram_min,
        gpc2_khz,
        |target| {
            gp100_rail_target::validate_point_raw(
                plan,
                vfe,
                voltage,
                rails,
                temperature,
                raw_fuses,
                target,
            )
            .map(|_| ())
        },
    )?;
    Ok(target)
}

/// Checked-live derivation of the split-rail target for a requested P0
/// GPC2CLK: the only entry a live caller may use. Pure: it reads no register,
/// sends no PMU message and writes no voltage, and it has no live caller yet;
/// the `gp100_plan` hold loop keeps its measured boot-rung clamp.
///
/// Preconditions, refused rather than guessed:
///
/// - `fuses` must be [`FusePolicy::Raw`]; [`FusePolicy::Defaults`] refuses as
///   [`Refusal::DefaultFuses`] (VBIOS default words reproduce the reference
///   card, not this one).
/// - `decoded` must be the `gp100_vfe_fuses` decode of this same `vfe` table:
///   a fresh [`decode_fuses`] must succeed and equal it, else
///   [`Refusal::UnprovenFuse`] / [`Refusal::Fuses`]. Every `VAR_SENSED_FUSE`
///   variable in the table must carry a raw word, else
///   [`Refusal::MissingRawFuse`]; no default substitution is made, so a fuse
///   no reached equation uses is still refused (strict live presence).
/// - `boot` is mandatory and two-sided: both curves must predict the measured
///   boot GPC2CLK at the measured boot rails within `boot.tolerance_khz`
///   (an under- and an over-prediction both refuse as
///   [`Refusal::BootCurve`]). `temperature` is the validated 1..=125 C input.
/// - `curves` is an explicit proven [`CurveMap`]; this entry never derives a
///   mapping from a clock program ([`CurveMap::from_gpc_program`] still
///   refuses) and never uses a `gain_equation` fallback.
///
/// Derivation, monotonicity, grid and [`gp100_rail_target::validate`] are then
/// exactly [`target_rails`]'s.
pub fn target_rails_checked_live(
    plan: &ClockPlan,
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    fuses: FusePolicy,
    decoded: DecodedFuses,
    curves: CurveMap,
    gpc2_khz: u32,
    boot: BootCheck,
) -> Result<DerivedTarget, Refusal> {
    let FusePolicy::Raw(words) = fuses else {
        return Err(Refusal::DefaultFuses);
    };
    let fresh = decode_fuses(vfe).map_err(Refusal::Fuses)?;
    if fresh != decoded {
        let variable = (0..MAX_VARIABLES as u8)
            .find(|&index| fresh.variable(index) != decoded.variable(index));
        return Err(match variable {
            Some(variable) => Refusal::UnprovenFuse(variable),
            None => Refusal::UnprovenFuse(u8::MAX),
        });
    }
    for variable in fresh.iter() {
        if words[usize::from(variable.index)].is_none() {
            return Err(Refusal::MissingRawFuse(variable.index));
        }
    }
    curves.check_boot(vfe, temperature, fuses, boot)?;
    target_rails(
        plan,
        vfe,
        voltage,
        rails,
        temperature,
        fuses,
        curves,
        gpc2_khz,
        Some(boot),
    )
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::super::gp100_clock_plan::tests::p100_plan;
    use super::super::gp100_clock_tables::{ClockProgram, SlaveEntry, VfEntry, MASTER_RATIO};
    use super::super::gp100_perf_tables::MAX_VARIABLES;
    use super::super::gp100_rail_target::{Limit as TargetLimit, Refusal as TargetRefusal};
    use super::super::gp100_vbios_tables::fixture::{table, Image, PERF};
    use super::super::gp100_vbios_tables::{Gp100Rom, Gp100Tables};
    use super::super::gp100_vfe::tests::{equation_at, fixture_image, quadratic, with_tables};
    use super::super::gp100_vfe_fuses::decode_fuses;
    use super::super::gp100_voltage::tests::{remove_device, set_device_kind};
    use super::*;
    use std::vec::Vec;

    const LOGIC_ROOT: u8 = 8;
    const SRAM_ROOT: u8 = 10;
    const TEST_KC: i32 = 25;
    const TEST_GPC2_KHZ: u32 = 810_000;
    /// The fixture's `VAR_VOLTAGE` variable index.
    const VOLTAGE_VARIABLE: u8 = 2;
    /// The fixture's fused product variable (fuse * voltage).
    const PRODUCT_VARIABLE: u8 = 3;

    fn temp(temp_c: i32) -> Temperature {
        Temperature::from_celsius(temp_c).unwrap()
    }

    fn curve_equation(slope: f32, offset: f32, variable: u8) -> [u8; 24] {
        quadratic(variable, 0xff, [0.0, 100_000.0], [offset, slope, 0.0], 2)
    }

    fn set_equation(image: &mut Image, index: u8, equation: &[u8; 24]) {
        let at = equation_at(image, usize::from(index));
        image.rom[at..at + 24].copy_from_slice(equation);
    }

    /// Synthetic fixture with made-up linear curves:
    /// `logic = offset + slope * uV`, `sram = offset + slope * uV`.
    fn curve_image(logic: (f32, f32), sram: (f32, f32)) -> Image {
        let mut image = fixture_image();
        set_equation(
            &mut image,
            LOGIC_ROOT,
            &curve_equation(logic.0, logic.1, VOLTAGE_VARIABLE),
        );
        set_equation(
            &mut image,
            SRAM_ROOT,
            &curve_equation(sram.0, sram.1, VOLTAGE_VARIABLE),
        );
        image
    }

    fn curves(units: CurveUnits) -> CurveMap {
        CurveMap::new(
            ClockCurve::new(LOGIC_ROOT, RAIL_LOGIC, units).unwrap(),
            ClockCurve::new(SRAM_ROOT, RAIL_SRAM, units).unwrap(),
        )
        .unwrap()
    }

    fn call(
        image: &Image,
        fuses: FusePolicy,
        curve_map: CurveMap,
        rails_uv: [u32; RAILS],
        gpc2_khz: u32,
        boot: Option<BootCheck>,
    ) -> Result<DerivedTarget, Refusal> {
        with_tables(image, |vfe, voltage| {
            let rails = Rails::new(voltage, rails_uv).unwrap();
            target_rails(
                &p100_plan(),
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                fuses,
                curve_map,
                gpc2_khz,
                boot,
            )
        })
    }

    fn grid_uv(
        image: &Image,
        curve: ClockCurve,
        rails_uv: [u32; RAILS],
        target_khz: u32,
    ) -> Result<u32, Refusal> {
        with_tables(image, |vfe, voltage| {
            let rails = Rails::new(voltage, rails_uv).unwrap();
            curve_grid_uv(
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                FusePolicy::Defaults,
                curve,
                target_khz,
            )
        })
    }

    fn on_grid(device: &VoltageDevice, uv: u32) -> bool {
        match device.kind {
            DEVICE_TYPE_1 => (0..=device.vid_mask().unwrap())
                .any(|code| device.gpio_vid_uv(code) == Some(i64::from(uv))),
            DEVICE_PSV => {
                let period = device.pwm_period().unwrap();
                (0..=period).any(|duty| device.pwm_uv(duty, period) == Some(i64::from(uv)))
            }
            _ => false,
        }
    }

    #[test]
    fn gp100_clock_curve_evaluates_units_and_fuses() {
        // 800 mV with +5 MHz offset gives 805 MHz 2x, or 1610 MHz 1x.
        let image = curve_image((0.001, 5.0), (0.001, 5.0));
        with_tables(&image, |vfe, _| {
            let logic = ClockCurve::new(LOGIC_ROOT, RAIL_LOGIC, CurveUnits::Mhz2x).unwrap();
            let one_x = ClockCurve::new(LOGIC_ROOT, RAIL_LOGIC, CurveUnits::Mhz1x).unwrap();
            assert_eq!(
                logic.evaluate(vfe, temp(TEST_KC), FusePolicy::Defaults, 800_000),
                Ok(805_000)
            );
            assert_eq!(
                one_x.evaluate(vfe, temp(TEST_KC), FusePolicy::Defaults, 800_000),
                Ok(1_610_000)
            );

            // The Q16.16 output is floored to whole kHz: 800_000 uV with
            // offset 5.0 is 805.00003 MHz 2x in f32 and stays 805_000 kHz.
            let inputs = Inputs::new(TEST_KC, 800_000).with_vbios_defaults(vfe);
            assert_eq!(logic.evaluate_inputs(vfe, &inputs), Ok(805_000));

            // Raw fuse value equal to the fixture default behaves like Defaults.
            let mut same_as_default = [None; MAX_VARIABLES];
            same_as_default[1] = Some(2);
            assert_eq!(
                logic.evaluate(
                    vfe,
                    temp(TEST_KC),
                    FusePolicy::Raw(same_as_default),
                    800_000
                ),
                Ok(805_000)
            );

            // Refused roots surface the VFE refusal.
            let fxp = ClockCurve::new(9, RAIL_LOGIC, CurveUnits::Mhz2x).unwrap();
            assert_eq!(
                fxp.evaluate(vfe, temp(TEST_KC), FusePolicy::Defaults, 800_000),
                Err(Refusal::Vfe(VfeRefusal::QuadraticFxp(9)))
            );
            let missing = ClockCurve::new(200, RAIL_LOGIC, CurveUnits::Mhz2x).unwrap();
            assert_eq!(
                missing.evaluate(vfe, temp(TEST_KC), FusePolicy::Defaults, 800_000),
                Err(Refusal::Vfe(VfeRefusal::Equation(200)))
            );
        });
    }

    #[test]
    fn gp100_clock_curve_grid_selects_first_voltage_above_request() {
        // Curve 2x MHz = uV / 1000, so the predicted 2x kHz equals uV.
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        let logic = ClockCurve::new(LOGIC_ROOT, RAIL_LOGIC, CurveUnits::Mhz2x).unwrap();
        let sram = ClockCurve::new(SRAM_ROOT, RAIL_SRAM, CurveUnits::Mhz2x).unwrap();
        let unlimited = [u32::MAX; RAILS];

        // First exact grid voltage at or above the request, including when the
        // request falls between two grid points.
        assert_eq!(grid_uv(&image, logic, unlimited, 800_000), Ok(800_000));
        assert_eq!(grid_uv(&image, logic, unlimited, 800_001), Ok(806_250));
        assert_eq!(grid_uv(&image, logic, unlimited, 806_000), Ok(806_250));
        assert_eq!(grid_uv(&image, logic, unlimited, 810_000), Ok(812_500));
        assert_eq!(grid_uv(&image, sram, unlimited, 800_001), Ok(806_250));

        // Device minimum and maximum grid boundaries.
        assert_eq!(grid_uv(&image, logic, unlimited, 487_500), Ok(487_500));
        assert_eq!(grid_uv(&image, logic, unlimited, 1_200_000), Ok(1_200_000));
        assert_eq!(grid_uv(&image, sram, unlimited, 300_000), Ok(300_000));
        assert_eq!(grid_uv(&image, sram, unlimited, 1_300_000), Ok(1_300_000));
        assert_eq!(
            grid_uv(&image, logic, unlimited, 1_206_000),
            Err(Refusal::Unreachable {
                rail: RAIL_LOGIC,
                target_khz: 1_206_000,
            })
        );
        assert_eq!(
            grid_uv(&image, sram, unlimited, 1_306_250),
            Err(Refusal::Unreachable {
                rail: RAIL_SRAM,
                target_khz: 1_306_250,
            })
        );

        // A caller rail cap is part of the checked grid; outside the device
        // limits no voltage is returned.
        assert_eq!(
            grid_uv(&image, logic, [800_000, u32::MAX], 806_000),
            Err(Refusal::Unreachable {
                rail: RAIL_LOGIC,
                target_khz: 806_000,
            })
        );
    }

    #[test]
    fn gp100_clock_curve_target_rails_picks_lowest_policy_pair() {
        // LOGIC reaches 810_000 kHz at 812_500 uV; SRAM already reaches it at
        // 806_250 uV. With delta min 0 the SRAM rail must rise to LOGIC.
        let image = curve_image((0.001, 0.0), (0.001, 5.0));
        let derived = call(
            &image,
            FusePolicy::Defaults,
            curves(CurveUnits::Mhz2x),
            [u32::MAX; RAILS],
            TEST_GPC2_KHZ,
            None,
        )
        .unwrap();
        assert_eq!(derived.curve_min_uv, [812_500, 806_250]);
        assert_eq!(derived.target().gpc2_khz, TEST_GPC2_KHZ);
        assert_eq!(derived.target().rails_uv, [812_500, 812_500]);
        assert_eq!(
            derived.point().clocks_khz(),
            [810_000, 1_544_000, 1_544_000, 1_670_000]
        );
        with_tables(&image, |_, voltage| {
            for (rail, &uv) in derived.target().rails_uv.iter().enumerate() {
                let device = rail_target_device(voltage, rail);
                assert!(on_grid(device, uv), "rail {rail} {uv}");
                assert!((device.min_uv..=device.max_uv).contains(&uv));
            }
        });

        // A higher LOGIC pair is needed when SRAM's curve forces a delta above
        // the policy maximum at the lowest LOGIC voltage: 1_000_000 - logic
        // exceeds delta_max until LOGIC reaches 818_750 uV.
        let image = curve_image((0.001, 10.0), (0.001, -189.5));
        let derived = call(
            &image,
            FusePolicy::Defaults,
            curves(CurveUnits::Mhz2x),
            [u32::MAX; RAILS],
            TEST_GPC2_KHZ,
            None,
        )
        .unwrap();
        assert_eq!(derived.curve_min_uv, [800_000, 1_000_000]);
        assert_eq!(derived.target().rails_uv, [818_750, 1_000_000]);
    }

    /// Raw words matching the fixture fuse defaults (variable 1 = 2,
    /// variable 4 = -2 as u32 words): same value as `Defaults`, but live.
    fn live_words() -> [Option<u32>; MAX_VARIABLES] {
        let mut words = [None; MAX_VARIABLES];
        words[1] = Some(2);
        words[4] = Some(0xffff_fffe);
        words
    }

    /// Install the proven GP100 VFIELD descriptors (field ids 7/8 with their
    /// registers) on a fixture ROM, so `decode_fuses` succeeds on its fuse
    /// variables (ids 7/8 at variables 1 and 4).
    fn install_proven_fields(image: &mut Image) {
        let mut fields = Vec::new();
        for (index, &(id, word, _)) in super::super::gp100_pmu_tables::FUSE.iter().enumerate() {
            let width = ((word >> 8) & 0xff) as u16;
            let lo = (word & 0xff) as u16;
            let desc = ((index as u16) << 10) | ((width - 1) << 5) | lo;
            let mut row = [0u8; 3];
            row[0] = id;
            row[1..3].copy_from_slice(&desc.to_le_bytes());
            fields.push(row);
        }
        let field_rows: Vec<&[u8]> = fields.iter().map(|r| &r[..]).collect();
        let at = image.put(&table(&[0x10, 3, fields.len() as u8], &field_rows));
        image.virtual_pointer(0, at);
        let mut registers = Vec::new();
        for &(_, _, register) in super::super::gp100_pmu_tables::FUSE.iter() {
            let mut row = [0u8; 13];
            row[0] = 0x34;
            row[1..5].copy_from_slice(&register.to_le_bytes());
            registers.push(row);
        }
        let reg_rows: Vec<&[u8]> = registers.iter().map(|r| &r[..]).collect();
        let at = image.put(&table(&[0x10, 13, registers.len() as u8], &reg_rows));
        image.virtual_pointer(2, at);
    }

    fn rail_target_device(voltage: &VoltageTables, rail: usize) -> &VoltageDevice {
        voltage
            .device_for_domain(RAIL_DOMAINS[rail])
            .expect("rail device")
    }

    fn gpc_program(roots: [u8; 2]) -> ClockProgram {
        ClockProgram {
            index: 0,
            kind: MASTER_RATIO,
            source: 0,
            ovoc: false,
            max_mhz: 2_000,
            param0: 0,
            param1: 0,
            reserved: [0; 8],
            slaves: [SlaveEntry {
                domain: 0,
                param: 0,
            }; 4],
            vf: [
                VfEntry {
                    vfe_equation: roots[0],
                    gain_equation: 0,
                },
                VfEntry {
                    vfe_equation: roots[1],
                    gain_equation: 1,
                },
            ],
        }
    }

    #[test]
    fn gp100_clock_curve_proves_equal_gpc_program_roots() {
        // Identical linear equations on both VF roots: the map is proven and
        // the equality makes the rail assignment unobservable.
        let equal = curve_image((0.001, 5.0), (0.001, 5.0));
        with_tables(&equal, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let program = gpc_program([LOGIC_ROOT, SRAM_ROOT]);
            let map = CurveMap::prove_equal_gpc_program(
                &program,
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                FusePolicy::Defaults,
                CurveUnits::Mhz2x,
            )
            .unwrap();
            assert_eq!(
                map.curves().map(|curve| curve.root),
                [LOGIC_ROOT, SRAM_ROOT]
            );
            assert!(map
                .curves()
                .iter()
                .all(|curve| curve.units == CurveUnits::Mhz2x));
        });

        // A different offset on the second root refuses at the first LOGIC
        // device grid voltage.
        let different = curve_image((0.001, 0.0), (0.001, 5.0));
        with_tables(&different, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let result = CurveMap::prove_equal_gpc_program(
                &gpc_program([LOGIC_ROOT, SRAM_ROOT]),
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                FusePolicy::Defaults,
                CurveUnits::Mhz2x,
            );
            assert!(matches!(
                result,
                Err(Refusal::CurveMismatch {
                    rail: RAIL_LOGIC,
                    volt_uv: 487_500,
                    first_root: LOGIC_ROOT,
                    second_root: SRAM_ROOT,
                    ..
                })
            ));
        });

        // An evaluation error on either root propagates unchanged.
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        with_tables(&image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            assert_eq!(
                CurveMap::prove_equal_gpc_program(
                    &gpc_program([9, SRAM_ROOT]),
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Defaults,
                    CurveUnits::Mhz2x,
                ),
                Err(Refusal::Vfe(VfeRefusal::QuadraticFxp(9)))
            );
        });
    }

    #[test]
    fn gp100_clock_curve_units_from_range_matches_plan_range() {
        // A steep rising curve clamped to `range` reaches both clamp limits on
        // the SRAM device grid (300_000..=1_300_000 uV) and on the LOGIC grid.
        let ranged = |range: [f32; 2], slope: f32| {
            let mut image = fixture_image();
            set_equation(
                &mut image,
                LOGIC_ROOT,
                &quadratic(VOLTAGE_VARIABLE, 0xff, range, [0.0, slope, 0.0], 2),
            );
            image
        };
        let measure = |image: &Image, expected: (u32, u32)| {
            with_tables(image, |vfe, voltage| {
                let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
                curve_output_range(
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Defaults,
                    LOGIC_ROOT,
                )
                .and_then(|range| {
                    units_from_range(
                        vfe,
                        voltage,
                        &rails,
                        temp(TEST_KC),
                        FusePolicy::Defaults,
                        LOGIC_ROOT,
                        expected.0,
                        expected.1,
                    )
                    .map(|units| (range, units))
                })
            })
        };

        // The plan's GPC2CLK range is [810, 2657] in 2x MHz: the measured
        // output range matches Mhz2x exactly.
        let two_x = ranged([810.0, 2657.0], 0.0025);
        assert_eq!(
            measure(&two_x, (810_000, 2_657_000)),
            Ok((
                CurveRange {
                    low_q16: 810 << 16,
                    high_q16: 2657 << 16,
                },
                CurveUnits::Mhz2x,
            ))
        );

        // The same shape in 1x MHz is [405, 1328.5], matching Mhz1x.
        let one_x = ranged([405.0, 1328.5], 0.0012);
        assert_eq!(
            measure(&one_x, (810_000, 2_657_000)),
            Ok((
                CurveRange {
                    low_q16: 405 << 16,
                    high_q16: 1328 << 16 | (1 << 15),
                },
                CurveUnits::Mhz1x,
            ))
        );

        // A measured range matching neither interpretation is refused.
        let unknown = ranged([0.0, 100_000.0], 0.0025);
        assert!(matches!(
            measure(&unknown, (810_000, 2_657_000)),
            Err(Refusal::UnitsUnproven {
                root: LOGIC_ROOT,
                ..
            })
        ));
        // An inverted expected range is refused too.
        assert!(matches!(
            measure(&unknown, (2_657_000, 810_000)),
            Err(Refusal::UnitsUnproven {
                root: LOGIC_ROOT,
                ..
            })
        ));

        // A falling curve refuses the range measurement on the first rail.
        let mut falling = fixture_image();
        set_equation(
            &mut falling,
            LOGIC_ROOT,
            &quadratic(
                VOLTAGE_VARIABLE,
                0xff,
                [0.0, 100_000.0],
                [2_000.0, -0.001, 0.0],
                2,
            ),
        );
        assert!(matches!(
            measure(&falling, (810_000, 2_657_000)),
            Err(Refusal::NotMonotonic { rail: RAIL_LOGIC })
        ));

        // An EQU_QUADRATIC_FXP root is refused by the evaluation.
        let fxp = fixture_image();
        assert!(matches!(
            measure_fxp(&fxp),
            Err(Refusal::Vfe(VfeRefusal::QuadraticFxp(9)))
        ));
        fn measure_fxp(image: &Image) -> Result<CurveUnits, Refusal> {
            with_tables(image, |vfe, voltage| {
                let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
                units_from_range(
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Defaults,
                    9,
                    810_000,
                    2_657_000,
                )
            })
        }
    }

    #[test]
    fn gp100_clock_curve_refuses_impossible_delta_max_and_limits() {
        // Raw fuse 0 makes the policy delta maximum 0 and the minimum is 0, so
        // SRAM must equal LOGIC. The caller caps LOGIC below SRAM's curve
        // minimum (1_000_000), so no pair exists.
        let image = curve_image((0.001, 10.0), (0.001, -189.5));
        let mut words = [None; MAX_VARIABLES];
        words[1] = Some(0);
        assert_eq!(
            call(
                &image,
                FusePolicy::Raw(words),
                curves(CurveUnits::Mhz2x),
                [900_000, u32::MAX],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Validation(TargetRefusal::DeltaAbove {
                delta_uv: 200_000,
                max_uv: 0,
            }))
        );

        // The curve reaches inside the device grid but above the VFE
        // reliability limit (1_068_750 uV at 25 C).
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        assert_eq!(
            call(
                &image,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                1_189_000,
                None,
            ),
            Err(Refusal::Validation(TargetRefusal::AboveLimit {
                rail: RAIL_LOGIC,
                uv: 1_193_750,
                limit: TargetLimit::Reliability,
                limit_uv: 1_068_750,
            }))
        );

        // The curve never reaches the requested clock inside the device grid.
        let image = curve_image((0.0005, 0.0), (0.0005, 0.0));
        assert_eq!(
            call(
                &image,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Unreachable {
                rail: RAIL_LOGIC,
                target_khz: TEST_GPC2_KHZ,
            })
        );

        // Only the SRAM curve falls short of the request.
        let image = curve_image((0.001, 0.0), (0.0005, 0.0));
        assert_eq!(
            call(
                &image,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Unreachable {
                rail: RAIL_SRAM,
                target_khz: TEST_GPC2_KHZ,
            })
        );

        // A caller cap on LOGIC below the curve minimum refuses on that rail.
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        assert_eq!(
            call(
                &image,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [800_000, u32::MAX],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Unreachable {
                rail: RAIL_LOGIC,
                target_khz: TEST_GPC2_KHZ,
            })
        );
    }

    #[test]
    fn gp100_clock_curve_refuses_fxp_missing_fuse_and_non_monotonic() {
        // A curve root that reaches EQU_QUADRATIC_FXP refuses through gp100_vfe.
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        let fxp_curve = CurveMap::new(
            ClockCurve::new(9, RAIL_LOGIC, CurveUnits::Mhz2x).unwrap(),
            ClockCurve::new(SRAM_ROOT, RAIL_SRAM, CurveUnits::Mhz2x).unwrap(),
        )
        .unwrap();
        assert_eq!(
            call(
                &image,
                FusePolicy::Defaults,
                fxp_curve,
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Vfe(VfeRefusal::QuadraticFxp(9)))
        );

        // A clock curve using the fused product refuses a missing raw fuse.
        let mut fused = fixture_image();
        set_equation(
            &mut fused,
            LOGIC_ROOT,
            &curve_equation(0.001, 0.0, PRODUCT_VARIABLE),
        );
        set_equation(
            &mut fused,
            SRAM_ROOT,
            &curve_equation(0.001, 0.0, VOLTAGE_VARIABLE),
        );
        assert_eq!(
            call(
                &fused,
                FusePolicy::Raw([None; MAX_VARIABLES]),
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Vfe(VfeRefusal::MissingFuse(1)))
        );

        // A curve that falls as voltage rises is non-monotonic over the grid.
        let mut falling = fixture_image();
        set_equation(
            &mut falling,
            LOGIC_ROOT,
            &curve_equation(-0.001, 2_000.0, VOLTAGE_VARIABLE),
        );
        set_equation(
            &mut falling,
            SRAM_ROOT,
            &curve_equation(0.001, 0.0, VOLTAGE_VARIABLE),
        );
        assert_eq!(
            call(
                &falling,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::NotMonotonic { rail: RAIL_LOGIC })
        );

        // The same fall on the SRAM curve is refused on that rail.
        let mut falling_sram = fixture_image();
        set_equation(
            &mut falling_sram,
            LOGIC_ROOT,
            &curve_equation(0.001, 0.0, VOLTAGE_VARIABLE),
        );
        set_equation(
            &mut falling_sram,
            SRAM_ROOT,
            &curve_equation(-0.001, 2_000.0, VOLTAGE_VARIABLE),
        );
        assert_eq!(
            call(
                &falling_sram,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::NotMonotonic { rail: RAIL_SRAM })
        );
    }

    #[test]
    fn gp100_clock_curve_keeps_the_validator_refusal() {
        // The curves read only the voltage variable, so their scan succeeds; the
        // rail limit equations reach the missing raw fuse and the validator's
        // refusal is kept instead of collapsing to `NoFeasiblePair`.
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        assert_eq!(
            call(
                &image,
                FusePolicy::Raw([None; MAX_VARIABLES]),
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                None,
            ),
            Err(Refusal::Validation(TargetRefusal::Vfe(
                VfeRefusal::MissingFuse(1)
            )))
        );
    }

    #[test]
    fn gp100_clock_curve_refuses_missing_and_unsupported_devices() {
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        with_tables(&image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            for (rail, domain) in [(RAIL_LOGIC, DOMAIN_LOGIC), (RAIL_SRAM, DOMAIN_SRAM)] {
                let mut missing = *voltage;
                remove_device(&mut missing, domain);
                assert_eq!(
                    target_rails(
                        &p100_plan(),
                        vfe,
                        &missing,
                        &rails,
                        temp(TEST_KC),
                        FusePolicy::Defaults,
                        curves(CurveUnits::Mhz2x),
                        TEST_GPC2_KHZ,
                        None,
                    ),
                    Err(Refusal::MissingDevice(rail))
                );
            }
            for (rail, domain, kind) in [
                (RAIL_LOGIC, DOMAIN_LOGIC, DEVICE_PSV),
                (RAIL_SRAM, DOMAIN_SRAM, DEVICE_TYPE_1),
            ] {
                let mut unsupported = *voltage;
                set_device_kind(&mut unsupported, domain, kind);
                assert_eq!(
                    target_rails(
                        &p100_plan(),
                        vfe,
                        &unsupported,
                        &rails,
                        temp(TEST_KC),
                        FusePolicy::Defaults,
                        curves(CurveUnits::Mhz2x),
                        TEST_GPC2_KHZ,
                        None,
                    ),
                    Err(Refusal::UnsupportedDevice { rail, kind })
                );
            }
        });
    }

    #[test]
    fn gp100_clock_curve_psv_grid_deduplicates_repeated_voltages() {
        // A 160-count period with a 1 uV full-scale step: duties 0..=159 all give
        // the base voltage and only duty 160 gives base + 1 uV.
        let device = VoltageDevice {
            index: 1,
            kind: DEVICE_PSV,
            volt_domain: DOMAIN_SRAM,
            settle_time_us: 0,
            frequency_hz: 675_000,
            min_uv: 300_000,
            max_uv: 300_001,
            base_uv: 300_000,
            steps: 1,
            scale_uv: 1,
        };
        let mut grid = RailGrid::new(&device, RAIL_SRAM).unwrap();
        let mut voltages = Vec::new();
        while let Some(uv) = grid.next_uv(300_000, 300_001) {
            voltages.push(uv);
        }
        assert_eq!(voltages, [300_000, 300_001]);
    }

    #[test]
    fn gp100_clock_curve_boot_self_check_is_two_sided() {
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        with_tables(&image, |vfe, _| {
            let mapped = curves(CurveUnits::Mhz2x);
            let matching = BootCheck {
                rails_uv: [812_500, 812_500],
                gpc2_khz: TEST_GPC2_KHZ,
                tolerance_khz: 2_500,
            };
            assert_eq!(
                mapped.check_boot(vfe, temp(TEST_KC), FusePolicy::Defaults, matching),
                Ok(())
            );

            // The measured boot rail is below the curve for the boot clock.
            let mismatch = BootCheck {
                rails_uv: [800_000, 800_000],
                gpc2_khz: TEST_GPC2_KHZ,
                tolerance_khz: 5_000,
            };
            assert_eq!(
                mapped.check_boot(vfe, temp(TEST_KC), FusePolicy::Defaults, mismatch),
                Err(Refusal::BootCurve {
                    rail: RAIL_LOGIC,
                    predicted_khz: 800_000,
                    boot_khz: TEST_GPC2_KHZ,
                })
            );

            // A curve stated as 1x while it returns 2x MHz predicts nearly twice
            // the measured boot clock: the upper bound refuses it.
            let wrong_units = curves(CurveUnits::Mhz1x);
            assert_eq!(
                wrong_units.check_boot(vfe, temp(TEST_KC), FusePolicy::Defaults, matching),
                Err(Refusal::BootCurve {
                    rail: RAIL_LOGIC,
                    predicted_khz: 1_625_000,
                    boot_khz: TEST_GPC2_KHZ,
                })
            );

            // One kHz outside the band is refused on the high side too.
            let tight = BootCheck {
                tolerance_khz: 2_499,
                ..matching
            };
            assert_eq!(
                mapped.check_boot(vfe, temp(TEST_KC), FusePolicy::Defaults, tight),
                Err(Refusal::BootCurve {
                    rail: RAIL_LOGIC,
                    predicted_khz: 812_500,
                    boot_khz: TEST_GPC2_KHZ,
                })
            );
        });

        // The optional hook runs before any derived target is returned.
        assert_eq!(
            call(
                &image,
                FusePolicy::Defaults,
                curves(CurveUnits::Mhz2x),
                [u32::MAX; RAILS],
                TEST_GPC2_KHZ,
                Some(BootCheck {
                    rails_uv: [800_000, 800_000],
                    gpc2_khz: TEST_GPC2_KHZ,
                    tolerance_khz: 5_000,
                }),
            ),
            Err(Refusal::BootCurve {
                rail: RAIL_LOGIC,
                predicted_khz: 800_000,
                boot_khz: TEST_GPC2_KHZ,
            })
        );
        assert!(call(
            &image,
            FusePolicy::Defaults,
            curves(CurveUnits::Mhz2x),
            [u32::MAX; RAILS],
            TEST_GPC2_KHZ,
            Some(BootCheck {
                rails_uv: [812_500, 812_500],
                gpc2_khz: TEST_GPC2_KHZ,
                tolerance_khz: 2_500,
            }),
        )
        .is_ok());
    }

    #[test]
    fn gp100_clock_curve_refuses_bad_temperature_rail_and_unproven_mapping() {
        for temp_c in [0, 126, -1, i32::MAX] {
            assert_eq!(
                Temperature::from_celsius(temp_c),
                Err(TargetRefusal::Temperature),
                "{temp_c}"
            );
        }
        assert_eq!(
            ClockCurve::new(8, 2, CurveUnits::Mhz2x),
            Err(Refusal::Rail(2))
        );
        let invalid = ClockCurve {
            root: 8,
            rail: 2,
            units: CurveUnits::Mhz2x,
        };
        let image = curve_image((0.001, 0.0), (0.001, 0.0));
        assert_eq!(
            grid_uv(&image, invalid, [u32::MAX; RAILS], 800_000),
            Err(Refusal::Rail(2))
        );
        assert_eq!(
            CurveMap::new(
                ClockCurve::new(8, RAIL_SRAM, CurveUnits::Mhz2x).unwrap(),
                ClockCurve::new(10, RAIL_SRAM, CurveUnits::Mhz2x).unwrap(),
            ),
            Err(Refusal::Rail(RAIL_SRAM))
        );

        let program = ClockProgram {
            index: 0,
            kind: MASTER_RATIO,
            source: 0,
            ovoc: false,
            max_mhz: 2_000,
            param0: 0,
            param1: 0,
            reserved: [0; 8],
            slaves: [SlaveEntry {
                domain: 0,
                param: 0,
            }; 4],
            vf: [
                VfEntry {
                    vfe_equation: 8,
                    gain_equation: 0,
                },
                VfEntry {
                    vfe_equation: 10,
                    gain_equation: 1,
                },
            ],
        };
        assert_eq!(
            CurveMap::from_gpc_program(&program),
            Err(Refusal::VfRailMappingUnproven)
        );
    }

    #[test]
    fn gp100_clock_curve_checked_live_happy_paths() {
        // Curves 2x MHz = uV / 1000: predicted 2x kHz equals the rail voltage.
        let mut image = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut image);
        let boot = BootCheck {
            rails_uv: [812_500, 812_500],
            gpc2_khz: TEST_GPC2_KHZ,
            tolerance_khz: 2_500,
        };
        let raw_live = FusePolicy::Raw(live_words());

        // Mhz2x happy path: same target as the synthetic `target_rails` test.
        let derived = with_tables(&image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            target_rails_checked_live(
                &p100_plan(),
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                raw_live,
                decoded,
                curves(CurveUnits::Mhz2x),
                TEST_GPC2_KHZ,
                boot,
            )
        })
        .unwrap();
        assert_eq!(derived.curve_min_uv, [812_500, 812_500]);
        assert_eq!(derived.target().rails_uv, [812_500, 812_500]);
        assert_eq!(derived.target().gpc2_khz, TEST_GPC2_KHZ);
        assert_eq!(
            derived.point().clocks_khz(),
            [810_000, 1_544_000, 1_544_000, 1_670_000]
        );

        // Mhz1x happy path: curves return uV/2000 (1x MHz of half the rate),
        // so over the wider grid the same 810_000 kHz target is reached at
        // 810_000 uV on each rail (predicted 2x kHz = uV).
        let mut one_x = curve_image((0.0005, 0.0), (0.0005, 0.0));
        install_proven_fields(&mut one_x);
        let boot_one_x = BootCheck {
            rails_uv: [812_500, 812_500],
            gpc2_khz: TEST_GPC2_KHZ,
            tolerance_khz: 2_500,
        };
        let derived = with_tables(&one_x, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            target_rails_checked_live(
                &p100_plan(),
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                raw_live,
                decoded,
                curves(CurveUnits::Mhz1x),
                TEST_GPC2_KHZ,
                boot_one_x,
            )
        })
        .unwrap();
        assert_eq!(derived.curve_min_uv, [812_500, 812_500]);
        assert_eq!(derived.target().rails_uv, [812_500, 812_500]);
    }

    #[test]
    fn gp100_clock_curve_checked_live_refuses_defaults_and_missing_raw() {
        let mut image = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut image);
        let boot = BootCheck {
            rails_uv: [812_500, 812_500],
            gpc2_khz: TEST_GPC2_KHZ,
            tolerance_khz: 2_500,
        };
        with_tables(&image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            let call_live = |fuses, decoded| {
                target_rails_checked_live(
                    &p100_plan(),
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    fuses,
                    decoded,
                    curves(CurveUnits::Mhz2x),
                    TEST_GPC2_KHZ,
                    boot,
                )
            };
            assert_eq!(
                call_live(FusePolicy::Defaults, decoded),
                Err(Refusal::DefaultFuses)
            );
            assert_eq!(
                call_live(FusePolicy::Raw([None; MAX_VARIABLES]), decoded),
                Err(Refusal::MissingRawFuse(1))
            );
            let mut partial = [None; MAX_VARIABLES];
            partial[1] = Some(2);
            assert_eq!(
                call_live(FusePolicy::Raw(partial), decoded),
                Err(Refusal::MissingRawFuse(4))
            );
        });
        let mut patched = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut patched);
        let stale = with_tables(&patched, |vfe, _| decode_fuses(vfe).unwrap());
        let vfe_at = PERF + 0x20;
        let table_at =
            u32::from_le_bytes(patched.rom[vfe_at..vfe_at + 4].try_into().unwrap()) as usize;
        patched.rom[table_at + 7 + 4 * 0x19 + 10] = 0x07;
        with_tables(&patched, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let result = target_rails_checked_live(
                &p100_plan(),
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                FusePolicy::Raw(live_words()),
                stale,
                curves(CurveUnits::Mhz2x),
                TEST_GPC2_KHZ,
                boot,
            );
            assert!(
                matches!(
                    result,
                    Err(Refusal::UnprovenFuse(_)) | Err(Refusal::Fuses(_))
                ),
                "{result:?}"
            );
        });
    }
    #[test]
    fn gp100_clock_curve_checked_live_boot_check_is_mandatory_and_two_sided() {
        let mut image = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut image);
        with_tables(&image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            let call_live = |curve_map, boot| {
                target_rails_checked_live(
                    &p100_plan(),
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Raw(live_words()),
                    decoded,
                    curve_map,
                    TEST_GPC2_KHZ,
                    boot,
                )
            };
            // Under-prediction: boot rails below the curve for the boot clock.
            assert_eq!(
                call_live(
                    curves(CurveUnits::Mhz2x),
                    BootCheck {
                        rails_uv: [800_000, 800_000],
                        gpc2_khz: TEST_GPC2_KHZ,
                        tolerance_khz: 5_000,
                    },
                ),
                Err(Refusal::BootCurve {
                    rail: RAIL_LOGIC,
                    predicted_khz: 800_000,
                    boot_khz: TEST_GPC2_KHZ,
                })
            );
            // Over-prediction: a 2x curve stated as 1x predicts nearly twice
            // the measured boot clock.
            assert_eq!(
                call_live(
                    curves(CurveUnits::Mhz1x),
                    BootCheck {
                        rails_uv: [812_500, 812_500],
                        gpc2_khz: TEST_GPC2_KHZ,
                        tolerance_khz: 2_500,
                    },
                ),
                Err(Refusal::BootCurve {
                    rail: RAIL_LOGIC,
                    predicted_khz: 1_625_000,
                    boot_khz: TEST_GPC2_KHZ,
                })
            );
            // Mandatory: the mandatory parameter has no `None` form; the
            // permissive entry's `None` refusal is the type-level contrast
            // (see `target_rails` tests). A zero-tolerance boot check on the
            // exact point still passes.
            assert!(call_live(
                curves(CurveUnits::Mhz2x),
                BootCheck {
                    rails_uv: [810_000, 810_000],
                    gpc2_khz: TEST_GPC2_KHZ,
                    tolerance_khz: 0,
                },
            )
            .is_ok());
        });
    }

    #[test]
    fn gp100_clock_curve_checked_live_propagates_vfe_and_no_feasible_pair() {
        // EQU_QUADRATIC_FXP root propagates through the checked-live entry.
        let mut fxp_image = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut fxp_image);
        let fxp_curve = CurveMap::new(
            ClockCurve::new(9, RAIL_LOGIC, CurveUnits::Mhz2x).unwrap(),
            ClockCurve::new(SRAM_ROOT, RAIL_SRAM, CurveUnits::Mhz2x).unwrap(),
        )
        .unwrap();
        let boot = BootCheck {
            rails_uv: [812_500, 812_500],
            gpc2_khz: TEST_GPC2_KHZ,
            tolerance_khz: 2_500,
        };
        with_tables(&fxp_image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            assert_eq!(
                target_rails_checked_live(
                    &p100_plan(),
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Raw(live_words()),
                    decoded,
                    fxp_curve,
                    TEST_GPC2_KHZ,
                    boot,
                ),
                Err(Refusal::Vfe(VfeRefusal::QuadraticFxp(9)))
            );
        });

        // Fused-product curve: both words present, strict check passes, curve evaluates (raw 0 fused is 0) -> Unreachable LOGIC.
        let mut fused = fixture_image();
        set_equation(
            &mut fused,
            LOGIC_ROOT,
            &curve_equation(0.001, 0.0, PRODUCT_VARIABLE),
        );
        set_equation(
            &mut fused,
            SRAM_ROOT,
            &curve_equation(0.001, 0.0, VOLTAGE_VARIABLE),
        );
        install_proven_fields(&mut fused);
        let mut words = [None; MAX_VARIABLES];
        words[1] = Some(0);
        words[4] = Some(0);
        with_tables(&fused, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            let boot = BootCheck {
                rails_uv: [800_000, 800_000],
                gpc2_khz: TEST_GPC2_KHZ,
                tolerance_khz: 900_000,
            };
            let refusal = target_rails_checked_live(
                &p100_plan(),
                vfe,
                voltage,
                &rails,
                temp(TEST_KC),
                FusePolicy::Raw(words),
                decoded,
                curves(CurveUnits::Mhz2x),
                TEST_GPC2_KHZ,
                boot,
            );
            assert_eq!(
                refusal,
                Err(Refusal::Unreachable {
                    rail: RAIL_LOGIC,
                    target_khz: TEST_GPC2_KHZ
                })
            );
        });
        // No pair at all (caller LOGIC cap below both curve minima): the
        // NoFeasiblePair diagnostic is preserved through the checked entry.
        let mut capped = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut capped);
        with_tables(&capped, |vfe, voltage| {
            let rails = Rails::new(voltage, [800_000, u32::MAX]).unwrap();
            let decoded = decode_fuses(vfe).unwrap();
            assert_eq!(
                target_rails_checked_live(
                    &p100_plan(),
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Raw(live_words()),
                    decoded,
                    curves(CurveUnits::Mhz2x),
                    TEST_GPC2_KHZ,
                    boot,
                ),
                Err(Refusal::Unreachable {
                    rail: RAIL_LOGIC,
                    target_khz: TEST_GPC2_KHZ,
                })
            );
        });
    }

    #[test]
    fn gp100_clock_curve_checked_live_unproven_decode_refuses() {
        let mut image = curve_image((0.001, 0.0), (0.001, 0.0));
        install_proven_fields(&mut image);
        let token = with_tables(&image, |vfe, _| decode_fuses(vfe).unwrap());
        let base = u16::from_le_bytes([image.rom[0x1f0], image.rom[0x1f1]]) as usize;
        let first = base + 3;
        assert_eq!(image.rom[first], 0x07);
        let mut desc = u16::from_le_bytes([image.rom[first + 1], image.rom[first + 2]]);
        desc = (desc & !(0x1f << 5)) | (9 << 5);
        image.rom[first + 1..first + 3].copy_from_slice(&desc.to_le_bytes());
        with_tables(&image, |vfe, voltage| {
            let rails = Rails::new(voltage, [u32::MAX; RAILS]).unwrap();
            let boot = BootCheck {
                rails_uv: [812_500, 812_500],
                gpc2_khz: TEST_GPC2_KHZ,
                tolerance_khz: 2_500,
            };
            assert_eq!(
                target_rails_checked_live(
                    &p100_plan(),
                    vfe,
                    voltage,
                    &rails,
                    temp(TEST_KC),
                    FusePolicy::Raw(live_words()),
                    token,
                    curves(CurveUnits::Mhz2x),
                    TEST_GPC2_KHZ,
                    boot
                ),
                Err(Refusal::Fuses(
                    super::super::gp100_vfe_fuses::Refusal::UnprovenFuse {
                        variable: 1,
                        field: 0x07
                    }
                ))
            );
        });
    }
    /// Assert no equation reachable from a used root is EQU_QUADRATIC_FXP
    /// (walk next/MINMAX/COMPARE successors with a visited set).
    fn assert_no_quadratic_fxp(card: &str, vfe: &Vfe<'_>, roots: &[u8]) {
        use super::super::gp100_perf_tables::{EQU_COMPARE, EQU_MINMAX};
        let mut visited = [false; 256];
        let mut stack: Vec<u8> = roots.to_vec();
        while let Some(index) = stack.pop() {
            if index == 0xff || visited[usize::from(index)] {
                continue;
            }
            visited[usize::from(index)] = true;
            let Some(equation) = vfe.equation(index) else {
                continue;
            };
            assert_ne!(
                equation[0],
                super::super::gp100_perf_tables::EQU_QUADRATIC_FXP,
                "{card} used root reaches EQU_QUADRATIC_FXP at equation {index}"
            );
            stack.push(equation[2]);
            if equation[0] == EQU_MINMAX {
                stack.push(equation[0x0b]);
                stack.push(equation[0x0c]);
            }
            if equation[0] == EQU_COMPARE {
                stack.push(equation[0x0f]);
                stack.push(equation[0x10]);
            }
        }
    }
    // Real-ROM diagnostic tests. They skip cleanly when the P100 fixtures
    // are absent and never assert the unproven VF-entry-to-rail mapping or
    // curve units; they only print what each hypothesis gives.
    fn read_rom(card: &str) -> Option<Vec<u8>> {
        let home =
            std::env::var_os("HOME").expect("HOME must be set to locate the GP100 ROM fixtures");
        let path = std::path::PathBuf::from(home)
            .join(std::format!("nvdriver-test/vbios/gp100-{card}.rom"));
        match std::fs::read(&path) {
            Ok(rom) => Some(rom),
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => None,
            Err(err) => panic!("{card}: read {}: {err}", path.display()),
        }
    }

    fn diagnose_rom(card: &str, rom: &[u8]) {
        let image = Gp100Rom::new(rom).unwrap();
        let tables = Gp100Tables::from_rom(&image).unwrap();
        let plan = ClockPlan::from_tables(&tables.clocks, &tables.pstates).unwrap();
        assert_eq!(tables.clocks.flls.count(), 9, "{card}");
        for fll in tables.clocks.flls.flls() {
            let root = fll.min_freq_vfe_equation;
            assert_ne!(root, 0xff, "{card} fll {}", fll.index);
            assert!(
                tables
                    .vfe
                    .equation(root)
                    .is_some_and(|equation| equation[0] != 0),
                "{card} fll {} root {root}",
                fll.index
            );
        }
        // The GPC domain is the one with an FLL whose nvgpu ID is a GPC ID
        // (3 or above); its plan program is a single master-ratio program.
        let gpc_domain = tables
            .clocks
            .flls
            .flls()
            .find(|fll| fll.device_id >= 3)
            .map(|fll| fll.domain)
            .expect("a GPC FLL");
        let (first, last) = tables
            .clocks
            .domains
            .get(gpc_domain)
            .and_then(|domain| domain.programs)
            .expect("GPC program range");
        assert_eq!(first, last, "{card}");
        let program = tables
            .clocks
            .programs
            .programs()
            .get(usize::from(first))
            .expect("GPC program");
        assert_eq!(program.kind, MASTER_RATIO, "{card}");
        let roots = [program.vf[0].vfe_equation, program.vf[1].vfe_equation];
        assert!(roots.iter().all(|&root| root != 0xff), "{card}");
        assert_no_quadratic_fxp(card, &tables.vfe, &roots);
        let fll_roots: Vec<u8> = tables
            .clocks
            .flls
            .flls()
            .map(|fll| fll.min_freq_vfe_equation)
            .collect();
        assert_no_quadratic_fxp(card, &tables.vfe, &fll_roots);
        let boot = [
            tables.voltage.rails()[0].boot_uv,
            tables.voltage.rails()[1].boot_uv,
        ];
        std::println!(
            "{card}: GPC program e{first} VF roots {roots:?}, boot rails {boot:?}, plan points {}..{}, {:?}..{:?}",
            plan.point_khz(0)[0],
            plan.point_khz(u32::MAX)[0],
            plan.point_khz(0),
            plan.point_khz(u32::MAX),
        );
        let temperature = temp(TEST_KC);
        let fuses = FusePolicy::Defaults;
        let rails = Rails::new(&tables.voltage, [u32::MAX; RAILS]).unwrap();
        for (n, &root) in roots.iter().enumerate() {
            for units in [CurveUnits::Mhz1x, CurveUnits::Mhz2x] {
                let curve = ClockCurve::new(root, RAIL_LOGIC, units).unwrap();
                let rail_values: Vec<_> = boot
                    .iter()
                    .map(|&uv| (uv, curve.evaluate(&tables.vfe, temperature, fuses, uv)))
                    .collect();
                std::println!("  VF{n} e{root} {units:?} boot {rail_values:?}");
            }
        }
        // Print what each unpublished mapping/units hypothesis derives, without
        // asserting it: the mapping and units are not established by this tree.
        for swap in [false, true] {
            let [logic_root, sram_root] = if swap { [roots[1], roots[0]] } else { roots };
            for units in [CurveUnits::Mhz1x, CurveUnits::Mhz2x] {
                let Ok(map) = CurveMap::new(
                    ClockCurve::new(logic_root, RAIL_LOGIC, units).unwrap(),
                    ClockCurve::new(sram_root, RAIL_SRAM, units).unwrap(),
                ) else {
                    continue;
                };
                for gpc2_khz in [0, TEST_GPC2_KHZ, u32::MAX] {
                    let derived = target_rails(
                        &plan,
                        &tables.vfe,
                        &tables.voltage,
                        &rails,
                        temperature,
                        fuses,
                        map,
                        gpc2_khz,
                        None,
                    );
                    std::println!(
                        "  hypothesis roots {logic_root}/{sram_root} {units:?} gpc2 {gpc2_khz} -> {derived:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn gp100_rom_clock_curves_0a() {
        match read_rom("0a") {
            Some(rom) => diagnose_rom("0a", &rom),
            None => std::println!(
                "skipped: gp100_rom_clock_curves_0a: $HOME/nvdriver-test/vbios/gp100-0a.rom not found"
            ),
        }
    }

    /// Real-ROM proof diagnostic: on the P100 0a fixture the GPC master
    /// program's two VF roots must evaluate identically over both rail grids
    /// at 25 C and 85 C, and their output range must match the plan's 2x range.
    #[test]
    fn gp100_rom_clock_curves_0a_proof() {
        let Some(rom) = read_rom("0a") else {
            std::println!(
                "skipped: gp100_rom_clock_curves_0a_proof: $HOME/nvdriver-test/vbios/gp100-0a.rom not found"
            );
            return;
        };
        let image = Gp100Rom::new(&rom).unwrap();
        let tables = Gp100Tables::from_rom(&image).unwrap();
        let plan = ClockPlan::from_tables(&tables.clocks, &tables.pstates).unwrap();
        let gpc_domain = tables
            .clocks
            .flls
            .flls()
            .find(|fll| fll.device_id >= 3)
            .map(|fll| fll.domain)
            .expect("a GPC FLL");
        let (first, last) = tables
            .clocks
            .domains
            .get(gpc_domain)
            .and_then(|domain| domain.programs)
            .expect("GPC program range");
        assert_eq!(first, last);
        let program = tables
            .clocks
            .programs
            .programs()
            .get(usize::from(first))
            .expect("GPC program");
        let roots = [program.vf[0].vfe_equation, program.vf[1].vfe_equation];
        let rails = Rails::new(&tables.voltage, [u32::MAX; RAILS]).unwrap();
        for temp_c in [25, 85] {
            let proof = CurveMap::prove_equal_gpc_program(
                program,
                &tables.vfe,
                &tables.voltage,
                &rails,
                temp(temp_c),
                FusePolicy::Defaults,
                CurveUnits::Mhz2x,
            );
            std::println!("0a: {temp_c} C equal-root proof roots {roots:?} -> {proof:?}");
            assert!(proof.is_ok());
        }
        let min_khz = plan.point_khz(0)[0];
        let max_khz = plan.point_khz(u32::MAX)[0];
        for &root in &roots {
            let range = curve_output_range(
                &tables.vfe,
                &tables.voltage,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                root,
            );
            let units = units_from_range(
                &tables.vfe,
                &tables.voltage,
                &rails,
                temp(25),
                FusePolicy::Defaults,
                root,
                min_khz,
                max_khz,
            );
            std::println!(
                "0a: VF root e{root} output range {range:?} over plan {min_khz}..{max_khz} kHz -> units {units:?}"
            );
            assert_eq!(
                range,
                Ok(CurveRange {
                    low_q16: 810 << 16,
                    high_q16: 2657 << 16,
                })
            );
            assert_eq!(units, Ok(CurveUnits::Mhz2x));
        }
    }

    #[test]
    fn gp100_rom_clock_curves_09() {
        match read_rom("09") {
            Some(rom) => diagnose_rom("09", &rom),
            None => std::println!(
                "skipped: gp100_rom_clock_curves_09: $HOME/nvdriver-test/vbios/gp100-09.rom not found"
            ),
        }
    }
}
