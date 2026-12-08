//! Multistage vehicles: sizing from a payload and delta-v allocations,
//! and evaluating an explicit stack of stage masses.
//!
//! A stage is described by its specific impulse and its structural
//! coefficient
//!
//! ```text
//! epsilon = ms / (ms + mp)
//! ```
//!
//! where `ms` is structural (dry) mass and `mp` propellant mass. With
//! payload ratio `lambda = m_payload_above / (ms + mp)` the stage mass
//! ratio is
//!
//! ```text
//! R = m0 / mf = (1 + lambda) / (epsilon + lambda)
//! ```
//!
//! and the stage payload fraction `pi = m_payload_above / m0` is
//!
//! ```text
//! pi = (1 - epsilon * R) / (R * (1 - epsilon))
//! ```
//!
//! The vehicle payload fraction is the product of the stage payload
//! fractions. A stage can only deliver `delta-v < c * ln(1 / epsilon)`;
//! at that limit its payload fraction reaches zero. Stages are always
//! listed in firing order (stage 1 = first to burn, at the bottom);
//! sizing walks from the top stage down because each stage's initial
//! mass becomes the "payload above" of the stage below it.

use crate::error::{ensure_nonnegative_finite, ensure_positive_finite, PlannerError, Result};
use crate::rocket::exhaust_velocity;

/// Design parameters of one stage.
#[derive(Debug, Clone, PartialEq)]
pub struct StageSpec {
    pub name: String,
    pub isp_s: f64,
    /// Structural coefficient epsilon = ms / (ms + mp), in [0, 1).
    pub structural_coefficient: f64,
}

impl StageSpec {
    pub fn new(name: impl Into<String>, isp_s: f64, structural_coefficient: f64) -> Result<Self> {
        let spec = StageSpec {
            name: name.into(),
            isp_s,
            structural_coefficient,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> Result<()> {
        ensure_positive_finite("stage specific impulse", self.isp_s)?;
        if !self.structural_coefficient.is_finite()
            || self.structural_coefficient < 0.0
            || self.structural_coefficient >= 1.0
        {
            return Err(PlannerError::InvalidInput(format!(
                "structural coefficient of {} must be in [0, 1), got {}",
                self.name, self.structural_coefficient
            )));
        }
        Ok(())
    }

    /// Effective exhaust velocity in m/s.
    pub fn exhaust_velocity_mps(&self) -> f64 {
        // isp was validated at construction; recompute without Result.
        self.isp_s * crate::constants::G0_MPS2
    }

    /// Largest delta-v this stage can deliver, reached at zero payload:
    /// `c * ln(1 / epsilon)`. Infinite for an ideal zero-mass structure.
    pub fn max_delta_v_mps(&self) -> f64 {
        if self.structural_coefficient == 0.0 {
            f64::INFINITY
        } else {
            self.exhaust_velocity_mps() * (1.0 / self.structural_coefficient).ln()
        }
    }
}

/// Payload fraction of one stage delivering `delta_v_mps`:
/// `pi = (1 - epsilon*R) / (R*(1 - epsilon))` with `R = exp(dv / c)`.
/// A zero delta-v allocation gives `pi = 1` (a zero-size stage).
pub fn stage_payload_fraction(spec: &StageSpec, delta_v_mps: f64) -> Result<f64> {
    spec.validate()?;
    ensure_nonnegative_finite("stage delta-v", delta_v_mps)?;
    if delta_v_mps == 0.0 {
        return Ok(1.0);
    }
    let c = exhaust_velocity(spec.isp_s)?;
    let ratio = (delta_v_mps / c).exp();
    let eps = spec.structural_coefficient;
    if eps * ratio >= 1.0 {
        return Err(PlannerError::Infeasible(format!(
            "{} cannot deliver {delta_v_mps:.1} m/s: structural coefficient {eps} limits it to {:.1} m/s at zero payload",
            spec.name,
            spec.max_delta_v_mps()
        )));
    }
    Ok((1.0 - eps * ratio) / (ratio * (1.0 - eps)))
}

/// Payload ratio lambda of one stage delivering `delta_v_mps`:
/// `lambda = (1 - epsilon*R) / (R - 1)`. Returns `None` for a zero
/// delta-v allocation, where the stage has zero size and lambda is
/// unbounded.
pub fn stage_payload_ratio(spec: &StageSpec, delta_v_mps: f64) -> Result<Option<f64>> {
    spec.validate()?;
    ensure_nonnegative_finite("stage delta-v", delta_v_mps)?;
    if delta_v_mps == 0.0 {
        return Ok(None);
    }
    let c = exhaust_velocity(spec.isp_s)?;
    let ratio = (delta_v_mps / c).exp();
    let eps = spec.structural_coefficient;
    if eps * ratio >= 1.0 {
        return Err(PlannerError::Infeasible(format!(
            "{} cannot deliver {delta_v_mps:.1} m/s: structural coefficient {eps} limits it to {:.1} m/s at zero payload",
            spec.name,
            spec.max_delta_v_mps()
        )));
    }
    Ok(Some((1.0 - eps * ratio) / (ratio - 1.0)))
}

/// One sized stage of a vehicle design.
#[derive(Debug, Clone, PartialEq)]
pub struct SizedStage {
    pub name: String,
    pub isp_s: f64,
    pub structural_coefficient: f64,
    pub delta_v_mps: f64,
    pub mass_ratio: f64,
    /// Payload ratio lambda; `None` for a zero-size (zero delta-v) stage.
    pub payload_ratio_lambda: Option<f64>,
    pub payload_fraction: f64,
    /// Mass carried above this stage (upper stages + final payload).
    pub payload_above_kg: f64,
    pub structural_mass_kg: f64,
    pub propellant_mass_kg: f64,
    /// Structural + propellant mass of this stage alone.
    pub stage_mass_kg: f64,
    /// Mass at ignition of this stage (stage + everything above).
    pub initial_mass_kg: f64,
    /// Mass at burnout of this stage (structure + everything above).
    pub final_mass_kg: f64,
}

/// A fully sized vehicle.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleDesign {
    pub payload_kg: f64,
    pub total_delta_v_mps: f64,
    pub gross_mass_kg: f64,
    pub payload_fraction: f64,
    /// Stages in firing order (stage 1 first).
    pub stages: Vec<SizedStage>,
}

/// Size a vehicle: given the final payload, stage specifications, and
/// a delta-v allocation per stage, compute every stage mass.
pub fn size_vehicle(
    payload_kg: f64,
    specs: &[StageSpec],
    allocations_mps: &[f64],
) -> Result<VehicleDesign> {
    ensure_positive_finite("payload mass", payload_kg)?;
    if specs.is_empty() {
        return Err(PlannerError::InvalidInput(
            "at least one stage is required".to_string(),
        ));
    }
    if specs.len() != allocations_mps.len() {
        return Err(PlannerError::InvalidInput(format!(
            "got {} stage specifications but {} delta-v allocations",
            specs.len(),
            allocations_mps.len()
        )));
    }
    for spec in specs {
        spec.validate()?;
    }
    for allocation in allocations_mps {
        ensure_nonnegative_finite("stage delta-v allocation", *allocation)?;
    }

    let mut sized_top_down: Vec<SizedStage> = Vec::with_capacity(specs.len());
    let mut payload_above = payload_kg;
    for (spec, &dv) in specs.iter().zip(allocations_mps.iter()).rev() {
        let c = exhaust_velocity(spec.isp_s)?;
        let eps = spec.structural_coefficient;
        if dv == 0.0 {
            sized_top_down.push(SizedStage {
                name: spec.name.clone(),
                isp_s: spec.isp_s,
                structural_coefficient: eps,
                delta_v_mps: 0.0,
                mass_ratio: 1.0,
                payload_ratio_lambda: None,
                payload_fraction: 1.0,
                payload_above_kg: payload_above,
                structural_mass_kg: 0.0,
                propellant_mass_kg: 0.0,
                stage_mass_kg: 0.0,
                initial_mass_kg: payload_above,
                final_mass_kg: payload_above,
            });
            continue;
        }
        let ratio = (dv / c).exp();
        if eps * ratio >= 1.0 {
            return Err(PlannerError::Infeasible(format!(
                "{} cannot deliver {dv:.1} m/s: structural coefficient {eps} limits it to {:.1} m/s at zero payload",
                spec.name,
                spec.max_delta_v_mps()
            )));
        }
        let lambda = (1.0 - eps * ratio) / (ratio - 1.0);
        let stage_mass = payload_above / lambda;
        let structural = eps * stage_mass;
        let propellant = stage_mass - structural;
        let initial = payload_above + stage_mass;
        let final_mass = payload_above + structural;
        sized_top_down.push(SizedStage {
            name: spec.name.clone(),
            isp_s: spec.isp_s,
            structural_coefficient: eps,
            delta_v_mps: dv,
            mass_ratio: initial / final_mass,
            payload_ratio_lambda: Some(lambda),
            payload_fraction: payload_above / initial,
            payload_above_kg: payload_above,
            structural_mass_kg: structural,
            propellant_mass_kg: propellant,
            stage_mass_kg: stage_mass,
            initial_mass_kg: initial,
            final_mass_kg: final_mass,
        });
        payload_above = initial;
    }
    sized_top_down.reverse();
    let gross = payload_above;
    Ok(VehicleDesign {
        payload_kg,
        total_delta_v_mps: allocations_mps.iter().sum(),
        gross_mass_kg: gross,
        payload_fraction: payload_kg / gross,
        stages: sized_top_down,
    })
}

/// Equal delta-v split across `stage_count` stages.
pub fn equal_allocations(stage_count: usize, total_delta_v_mps: f64) -> Vec<f64> {
    if stage_count == 0 {
        return Vec::new();
    }
    vec![total_delta_v_mps / stage_count as f64; stage_count]
}

/// Explicit masses of one stage, for evaluating an existing stack.
#[derive(Debug, Clone, PartialEq)]
pub struct StageMasses {
    pub name: String,
    pub isp_s: f64,
    pub structural_mass_kg: f64,
    pub propellant_mass_kg: f64,
}

/// One evaluated stage of an explicit stack.
#[derive(Debug, Clone, PartialEq)]
pub struct EvaluatedStage {
    pub name: String,
    pub isp_s: f64,
    pub structural_coefficient: f64,
    pub payload_ratio_lambda: f64,
    pub payload_fraction: f64,
    pub payload_above_kg: f64,
    pub structural_mass_kg: f64,
    pub propellant_mass_kg: f64,
    pub initial_mass_kg: f64,
    pub final_mass_kg: f64,
    pub mass_ratio: f64,
    pub delta_v_mps: f64,
}

/// Evaluation of an explicit stack.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleEvaluation {
    pub payload_kg: f64,
    pub gross_mass_kg: f64,
    pub payload_fraction: f64,
    pub total_delta_v_mps: f64,
    /// Stages in firing order (stage 1 first).
    pub stages: Vec<EvaluatedStage>,
}

/// Evaluate an explicit stack: given the payload and each stage's
/// structural and propellant masses, compute the delta-v of every
/// stage and of the whole vehicle.
pub fn evaluate_vehicle(
    payload_kg: f64,
    stages: &[StageMasses],
) -> Result<VehicleEvaluation> {
    ensure_positive_finite("payload mass", payload_kg)?;
    if stages.is_empty() {
        return Err(PlannerError::InvalidInput(
            "at least one stage is required".to_string(),
        ));
    }
    let mut evaluated_top_down: Vec<EvaluatedStage> = Vec::with_capacity(stages.len());
    let mut payload_above = payload_kg;
    for stage in stages.iter().rev() {
        ensure_positive_finite("stage specific impulse", stage.isp_s)?;
        ensure_nonnegative_finite("structural mass", stage.structural_mass_kg)?;
        ensure_nonnegative_finite("propellant mass", stage.propellant_mass_kg)?;
        let stage_mass = stage.structural_mass_kg + stage.propellant_mass_kg;
        ensure_positive_finite("stage mass", stage_mass)?;
        let c = exhaust_velocity(stage.isp_s)?;
        let initial = payload_above + stage_mass;
        let final_mass = payload_above + stage.structural_mass_kg;
        let ratio = initial / final_mass;
        evaluated_top_down.push(EvaluatedStage {
            name: stage.name.clone(),
            isp_s: stage.isp_s,
            structural_coefficient: stage.structural_mass_kg / stage_mass,
            payload_ratio_lambda: payload_above / stage_mass,
            payload_fraction: payload_above / initial,
            payload_above_kg: payload_above,
            structural_mass_kg: stage.structural_mass_kg,
            propellant_mass_kg: stage.propellant_mass_kg,
            initial_mass_kg: initial,
            final_mass_kg: final_mass,
            mass_ratio: ratio,
            delta_v_mps: c * ratio.ln(),
        });
        payload_above = initial;
    }
    evaluated_top_down.reverse();
    let total: f64 = evaluated_top_down.iter().map(|s| s.delta_v_mps).sum();
    Ok(VehicleEvaluation {
        payload_kg,
        gross_mass_kg: payload_above,
        payload_fraction: payload_kg / payload_above,
        total_delta_v_mps: total,
        stages: evaluated_top_down,
    })
}
