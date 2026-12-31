//! Pure per-rung target-rail plan derivation for the split-rail Tesla P100
//! (GP100).
//!
//! `[O]` Recorded stock P100 operation evaluates VFE curves and selects a
//! rail target per clock point; `[A]` the GPC master clock program's two VF
//! roots evaluate identically over the LOGIC and SRAM regulator grids and
//! their output range matches the plan's 2x GPC2CLK range. This module
//! composes the pure proof helpers in `gp100_clock_curve` instead of assuming
//! either the VF-entry-to-rail mapping or the curve output units:
//! `units_from_range` must accept both roots with the same units, and
//! `CurveMap::prove_equal_gpc_program` must prove the roots equal at every
//! exact grid voltage. `[A]` The VBIOS `0x2080901a` frequency list maps to the
//! plan's ascending rung table; the recorded P100 plan has 74 distinct rungs.
//!
//! For every rung of the plan's rung table (`fill_rungs`), the module derives
//! the lowest LOGIC/SRAM grid pair whose curve reaches the rung's GPC2CLK and
//! passes `gp100_rail_target::validate_point_raw`. Only raw fuse words are
//! accepted: every `VAR_SENSED_FUSE` variable must have a raw word, so
//! [`gp100_rail_target::FusePolicy::Defaults`] is never used. Every refusal
//! fails closed: an unproven unit or mapping, a missing fuse word, a
//! non-monotonic or unreachable curve, a rail limit violation, an empty grid,
//! a VFE refusal or a plan with more rungs than [`MAX_PLAN_RUNGS`] returns the
//! first [`Refusal`] and no partial plan. `[U]` Stock's exact target-selection
//! rule and `EQU_QUADRATIC_FXP` remain unestablished.
//!
//! The module reads no register, sends no PMU request and writes no voltage.
//! [`derive_rung_target`] is the opt-in kernel plan path's single-rung entry
//! (`gp100_plan_rails=1`); with that parameter off the `gp100_plan` hold loop
//! keeps its measured boot rails and boot-rung clamp. A derived target is not
//! hardware-validated yet.

use super::{
    gp100_clock_curve::{target_rails_raw, units_from_range, CurveMap, Refusal},
    gp100_clock_plan::ClockPlan,
    gp100_clock_tables::ClockProgram,
    gp100_operating_point::{Rails, RAILS},
    gp100_perf_tables::{Vfe, MAX_VARIABLES, VAR_SENSED_FUSE},
    gp100_plan::fill_rungs,
    gp100_rail_target::{FusePolicy, Target, Temperature},
    gp100_voltage::VoltageTables,
};

/// Fixed cap on the number of distinct rungs a derived plan holds.
///
/// `[A]` The recorded P100 plan's `0x2080901a` frequency list maps to 74
/// distinct four-clock rungs; the cap keeps the fixed-size result small while
/// covering that table. A plan that needs more rungs is refused as
/// [`Refusal::TooManyRungs`], never truncated.
pub const MAX_PLAN_RUNGS: usize = 80;

/// One rung's derived rail target: the rung index in the plan's ascending
/// rung table and the validated target (`target.gpc2_khz` is the rung's
/// original GPC2CLK, in 2x kHz).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RungTarget {
    /// Rung index in the plan's ascending rung table (`0` is the lowest rung).
    pub rung: u16,
    /// The validated split-rail target for the rung.
    pub target: Target,
}

impl RungTarget {
    /// The rung's original GPC2CLK in 2x kHz.
    pub const fn gpc2_khz(&self) -> u32 {
        self.target.gpc2_khz
    }
}

const EMPTY_TARGET: Target = Target {
    gpc2_khz: 0,
    rails_uv: [0; RAILS],
};
const EMPTY_RUNG: RungTarget = RungTarget {
    rung: 0,
    target: EMPTY_TARGET,
};

/// A full derived per-rung rail plan, at most [`MAX_PLAN_RUNGS`] rungs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlanTargets {
    entries: [RungTarget; MAX_PLAN_RUNGS],
    count: u16,
}

impl PlanTargets {
    /// Number of derived rungs.
    pub fn len(&self) -> usize {
        usize::from(self.count)
    }

    /// Whether no rung was derived (never true for a plan with at least one
    /// rung; an empty rung table is refused as [`Refusal::NoRungs`]).
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// The derived rungs in ascending GPC2CLK order.
    pub fn as_slice(&self) -> &[RungTarget] {
        &self.entries[..usize::from(self.count)]
    }
}

/// Prove the clock program's curve units and VF-root equality over the plan's
/// GPC2CLK range from raw fuse words only; any refusal fails closed.
fn prove_gpc_program(
    plan: &ClockPlan,
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    raw_fuses: &[Option<u32>; MAX_VARIABLES],
    program: &ClockProgram,
) -> Result<CurveMap, Refusal> {
    for index in 0..vfe.variable_count() as u8 {
        if vfe
            .variable(index)
            .is_some_and(|variable| variable[0] == VAR_SENSED_FUSE)
            && raw_fuses[usize::from(index)].is_none()
        {
            return Err(Refusal::MissingRawFuse(index));
        }
    }
    let fuses = FusePolicy::Raw(*raw_fuses);
    let roots = [program.vf[0].vfe_equation, program.vf[1].vfe_equation];
    let min_khz = plan.point_khz(0)[0];
    let max_khz = plan.point_khz(u32::MAX)[0];
    let units = [
        units_from_range(
            vfe,
            voltage,
            rails,
            temperature,
            fuses,
            roots[0],
            min_khz,
            max_khz,
        )?,
        units_from_range(
            vfe,
            voltage,
            rails,
            temperature,
            fuses,
            roots[1],
            min_khz,
            max_khz,
        )?,
    ];
    if units[0] != units[1] {
        return Err(Refusal::UnitsDisagree {
            first_root: roots[0],
            second_root: roots[1],
        });
    }
    CurveMap::prove_equal_gpc_program(program, vfe, voltage, rails, temperature, fuses, units[0])
}

/// Derive the validated split-rail target for one plan rung `gpc2_khz` from
/// raw fuse words and the card's GPC master program. The unit range, root
/// equality and target validation are [`derive_plan_targets`]'s; only the one
/// target is materialised, so no per-rung plan is built.
pub fn derive_rung_target(
    plan: &ClockPlan,
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    raw_fuses: &[Option<u32>; MAX_VARIABLES],
    program: &ClockProgram,
    gpc2_khz: u32,
) -> Result<Target, Refusal> {
    let curves = prove_gpc_program(plan, vfe, voltage, rails, temperature, raw_fuses, program)?;
    target_rails_raw(
        plan,
        vfe,
        voltage,
        rails,
        temperature,
        raw_fuses,
        curves,
        gpc2_khz,
    )
}

/// Derive the full per-rung target rail plan for `plan` from the clock
/// program's two VF roots and raw fuse words.
///
/// The curve units are proved with [`units_from_range`] for both VF roots
/// against the plan's own GPC2CLK range (lowest and highest plan point) and
/// must agree; the mapping is then proved with
/// [`CurveMap::prove_equal_gpc_program`]. Every distinct rung of the plan's
/// rung table gets one target from [`target_rails_raw`], so the whole plan is
/// refused if any rung fails the VFE curve, rail-limit or policy checks or a
/// fuse variable is missing.
pub fn derive_plan_targets(
    plan: &ClockPlan,
    vfe: &Vfe<'_>,
    voltage: &VoltageTables,
    rails: &Rails,
    temperature: Temperature,
    raw_fuses: &[Option<u32>; MAX_VARIABLES],
    program: &ClockProgram,
) -> Result<PlanTargets, Refusal> {
    let mut rungs = [[0u32; 4]; MAX_PLAN_RUNGS + 1];
    let count = fill_rungs(plan, &mut rungs);
    if count == 0 {
        return Err(Refusal::NoRungs);
    }
    if count > MAX_PLAN_RUNGS {
        return Err(Refusal::TooManyRungs);
    }
    let curves = prove_gpc_program(plan, vfe, voltage, rails, temperature, raw_fuses, program)?;
    let mut entries = [EMPTY_RUNG; MAX_PLAN_RUNGS];
    for (index, rung) in rungs[..count].iter().enumerate() {
        let target = target_rails_raw(
            plan,
            vfe,
            voltage,
            rails,
            temperature,
            raw_fuses,
            curves,
            rung[0],
        )?;
        entries[index] = RungTarget {
            rung: index as u16,
            target,
        };
    }
    Ok(PlanTargets {
        entries,
        count: count as u16,
    })
}

#[cfg(test)]
#[path = "gp100_rail_plan_tests.rs"]
mod tests;
