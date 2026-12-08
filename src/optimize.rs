//! Optimal distribution of a total delta-v between stages.
//!
//! For a fixed total delta-v and fixed stage parameters `(c_i,
//! epsilon_i)`, the vehicle payload fraction is the product of the
//! stage payload fractions `pi_i(dv_i)`. Maximising `sum ln pi_i`
//! subject to `sum dv_i = D` gives, from
//! `d(ln pi_i)/d(dv_i) = -1 / (c_i * (1 - epsilon_i * R_i))`, the
//! Lagrange condition
//!
//! ```text
//! c_i * (1 - epsilon_i * R_i) = k   for every active stage
//! ```
//!
//! with one common multiplier `k`. Hence
//! `R_i = (1 - k / c_i) / epsilon_i` and `dv_i = c_i * ln R_i`. The
//! total delta-v decreases monotonically as `k` grows, so `k` is found
//! by bisection. A stage whose formula would give `R_i < 1` is clamped
//! to `dv_i = 0` (inactive); this is the KKT boundary case and happens
//! when a stage is too weak to be worth using at small total delta-v.
//!
//! When all stages share the same `c` and `epsilon`, the condition
//! forces equal `R_i`, i.e. an equal delta-v split — the classical
//! result. The equal split is always computed alongside the optimum
//! for comparison. The optimiser requires `epsilon > 0` (a real stage
//! always has structure); sizing itself also accepts `epsilon = 0`.

use crate::error::{ensure_positive_finite, PlannerError, Result};
use crate::stage::{equal_allocations, size_vehicle, stage_payload_fraction, StageSpec};

/// Vehicle payload fraction for a given allocation (product of the
/// stage payload fractions).
pub fn payload_fraction_for_allocations(
    specs: &[StageSpec],
    allocations_mps: &[f64],
) -> Result<f64> {
    if specs.len() != allocations_mps.len() {
        return Err(PlannerError::InvalidInput(format!(
            "got {} stage specifications but {} delta-v allocations",
            specs.len(),
            allocations_mps.len()
        )));
    }
    let mut product = 1.0;
    for (spec, &dv) in specs.iter().zip(allocations_mps.iter()) {
        product *= stage_payload_fraction(spec, dv)?;
    }
    Ok(product)
}

/// Delta-v of one stage at Lagrange multiplier `k`, clamped at zero
/// for inactive stages.
fn allocation_at_multiplier(spec: &StageSpec, k: f64) -> f64 {
    let c = spec.exhaust_velocity_mps();
    let eps = spec.structural_coefficient;
    if k >= c * (1.0 - eps) {
        0.0
    } else {
        let ratio = (1.0 - k / c) / eps;
        c * ratio.ln()
    }
}

/// Optimal per-stage delta-v allocations for `total_delta_v_mps`.
pub fn optimal_allocations(specs: &[StageSpec], total_delta_v_mps: f64) -> Result<Vec<f64>> {
    if specs.is_empty() {
        return Err(PlannerError::InvalidInput(
            "at least one stage is required".to_string(),
        ));
    }
    ensure_positive_finite("total delta-v", total_delta_v_mps)?;
    for spec in specs {
        spec.validate()?;
        if spec.structural_coefficient == 0.0 {
            return Err(PlannerError::InvalidInput(format!(
                "optimiser requires a positive structural coefficient; {} has epsilon = 0",
                spec.name
            )));
        }
    }
    let max_total: f64 = specs.iter().map(|s| s.max_delta_v_mps()).sum();
    if total_delta_v_mps >= max_total {
        return Err(PlannerError::Infeasible(format!(
            "total delta-v {total_delta_v_mps:.1} m/s meets or exceeds the combined zero-payload limit {max_total:.1} m/s of these stages"
        )));
    }
    if specs.len() == 1 {
        return Ok(vec![total_delta_v_mps]);
    }

    // Bisection on k: sum(k) decreases from max_total (k -> 0) to 0
    // (k = max_i c_i (1 - epsilon_i)).
    let mut lo = 0.0_f64;
    let mut hi = specs
        .iter()
        .map(|s| s.exhaust_velocity_mps() * (1.0 - s.structural_coefficient))
        .fold(0.0_f64, f64::max);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        let sum: f64 = specs.iter().map(|s| allocation_at_multiplier(s, mid)).sum();
        if sum > total_delta_v_mps {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let k = 0.5 * (lo + hi);
    let mut allocations: Vec<f64> = specs
        .iter()
        .map(|s| allocation_at_multiplier(s, k))
        .collect();

    // Absorb the (tiny) bisection residual into the largest active
    // allocation so the allocations sum exactly to the total.
    let residual = total_delta_v_mps - allocations.iter().sum::<f64>();
    if residual.abs() > 0.0 {
        if let Some((idx, _)) = allocations
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.partial_cmp(b.1).unwrap_or(std::cmp::Ordering::Equal))
        {
            let adjusted = allocations[idx] + residual;
            if adjusted >= 0.0 {
                allocations[idx] = adjusted;
            }
        }
    }
    Ok(allocations)
}

/// Result of an optimisation run, including the equal-split baseline.
#[derive(Debug, Clone, PartialEq)]
pub struct OptimizationResult {
    pub total_delta_v_mps: f64,
    pub allocations_mps: Vec<f64>,
    pub payload_fraction: f64,
    pub gross_mass_kg: f64,
    pub equal_allocations_mps: Vec<f64>,
    /// `None` when the equal split is infeasible for some stage.
    pub equal_payload_fraction: Option<f64>,
    pub equal_gross_mass_kg: Option<f64>,
    /// Relative payload-fraction gain of the optimum over the equal
    /// split, when the equal split is feasible.
    pub improvement_fraction: Option<f64>,
}

/// Optimise the staging for a payload and total delta-v, and compare
/// against the equal split.
pub fn optimize_staging(
    payload_kg: f64,
    specs: &[StageSpec],
    total_delta_v_mps: f64,
) -> Result<OptimizationResult> {
    let allocations = optimal_allocations(specs, total_delta_v_mps)?;
    let design = size_vehicle(payload_kg, specs, &allocations)?;

    let equal = equal_allocations(specs.len(), total_delta_v_mps);
    let (equal_payload_fraction, equal_gross_mass_kg, improvement_fraction) =
        match size_vehicle(payload_kg, specs, &equal) {
            Ok(equal_design) => {
                let improvement =
                    design.payload_fraction / equal_design.payload_fraction - 1.0;
                (
                    Some(equal_design.payload_fraction),
                    Some(equal_design.gross_mass_kg),
                    Some(improvement),
                )
            }
            Err(PlannerError::Infeasible(_)) => (None, None, None),
            Err(err) => return Err(err),
        };

    Ok(OptimizationResult {
        total_delta_v_mps,
        allocations_mps: allocations,
        payload_fraction: design.payload_fraction,
        gross_mass_kg: design.gross_mass_kg,
        equal_allocations_mps: equal,
        equal_payload_fraction,
        equal_gross_mass_kg,
        improvement_fraction,
    })
}
