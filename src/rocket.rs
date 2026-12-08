//! The Tsiolkovsky rocket equation for a single stage.
//!
//! For a rocket with effective exhaust velocity `c = Isp * g0` burning
//! from initial mass `m0` to final mass `mf` in the absence of gravity
//! and drag:
//!
//! ```text
//! delta-v = c * ln(m0 / mf)
//! ```
//!
//! Every function here is either that equation or an exact algebraic
//! inversion of it. Losses are deliberately not modelled in this
//! module; mission budgets add them explicitly (see [`crate::mission`]).

use crate::constants::G0_MPS2;
use crate::error::{ensure_nonnegative_finite, ensure_positive_finite, PlannerError, Result};

/// Effective exhaust velocity `c = Isp * g0` in m/s.
pub fn exhaust_velocity(isp_s: f64) -> Result<f64> {
    ensure_positive_finite("specific impulse", isp_s)?;
    Ok(isp_s * G0_MPS2)
}

/// Mass ratio `m0 / mf` (dimensionless, >= 1 for a burn).
pub fn mass_ratio(initial_mass_kg: f64, final_mass_kg: f64) -> Result<f64> {
    ensure_positive_finite("initial mass", initial_mass_kg)?;
    ensure_positive_finite("final mass", final_mass_kg)?;
    if initial_mass_kg < final_mass_kg {
        return Err(PlannerError::InvalidInput(format!(
            "initial mass {initial_mass_kg} kg is less than final mass {final_mass_kg} kg"
        )));
    }
    Ok(initial_mass_kg / final_mass_kg)
}

/// Ideal delta-v in m/s from the rocket equation.
pub fn delta_v(isp_s: f64, initial_mass_kg: f64, final_mass_kg: f64) -> Result<f64> {
    let c = exhaust_velocity(isp_s)?;
    let ratio = mass_ratio(initial_mass_kg, final_mass_kg)?;
    Ok(c * ratio.ln())
}

/// Mass ratio required to achieve `target_delta_v_mps`:
/// `R = exp(delta-v / c)`.
pub fn required_mass_ratio(isp_s: f64, target_delta_v_mps: f64) -> Result<f64> {
    let c = exhaust_velocity(isp_s)?;
    ensure_nonnegative_finite("target delta-v", target_delta_v_mps)?;
    Ok((target_delta_v_mps / c).exp())
}

/// Initial mass needed so that burning down to `final_mass_kg`
/// delivers `target_delta_v_mps`: `m0 = mf * exp(delta-v / c)`.
pub fn initial_mass_for_delta_v(
    final_mass_kg: f64,
    isp_s: f64,
    target_delta_v_mps: f64,
) -> Result<f64> {
    ensure_positive_finite("final mass", final_mass_kg)?;
    Ok(final_mass_kg * required_mass_ratio(isp_s, target_delta_v_mps)?)
}

/// Final mass remaining after delivering `target_delta_v_mps` from
/// `initial_mass_kg`: `mf = m0 * exp(-delta-v / c)`.
pub fn final_mass_for_delta_v(
    initial_mass_kg: f64,
    isp_s: f64,
    target_delta_v_mps: f64,
) -> Result<f64> {
    ensure_positive_finite("initial mass", initial_mass_kg)?;
    Ok(initial_mass_kg / required_mass_ratio(isp_s, target_delta_v_mps)?)
}

/// Propellant mass `m0 - mf` in kg.
pub fn propellant_mass(initial_mass_kg: f64, final_mass_kg: f64) -> Result<f64> {
    mass_ratio(initial_mass_kg, final_mass_kg)?;
    Ok(initial_mass_kg - final_mass_kg)
}

/// Propellant mass fraction `mp / m0 = 1 - mf / m0`.
pub fn propellant_mass_fraction(initial_mass_kg: f64, final_mass_kg: f64) -> Result<f64> {
    let ratio = mass_ratio(initial_mass_kg, final_mass_kg)?;
    Ok(1.0 - 1.0 / ratio)
}

/// Payload fraction `payload / m0`.
pub fn payload_fraction(payload_kg: f64, initial_mass_kg: f64) -> Result<f64> {
    ensure_positive_finite("payload mass", payload_kg)?;
    ensure_positive_finite("initial mass", initial_mass_kg)?;
    if payload_kg > initial_mass_kg {
        return Err(PlannerError::InvalidInput(format!(
            "payload {payload_kg} kg exceeds initial mass {initial_mass_kg} kg"
        )));
    }
    Ok(payload_kg / initial_mass_kg)
}

/// A complete single-stage evaluation.
#[derive(Debug, Clone, PartialEq)]
pub struct SingleStageResult {
    pub isp_s: f64,
    pub exhaust_velocity_mps: f64,
    pub initial_mass_kg: f64,
    pub final_mass_kg: f64,
    pub propellant_mass_kg: f64,
    pub mass_ratio: f64,
    pub propellant_mass_fraction: f64,
    pub delta_v_mps: f64,
    /// Payload fraction, present only when a payload mass was given.
    pub payload_fraction: Option<f64>,
}

/// Evaluate a stage from its initial and final masses.
pub fn evaluate_single_stage(
    isp_s: f64,
    initial_mass_kg: f64,
    final_mass_kg: f64,
    payload_kg: Option<f64>,
) -> Result<SingleStageResult> {
    let c = exhaust_velocity(isp_s)?;
    let ratio = mass_ratio(initial_mass_kg, final_mass_kg)?;
    let payload_fraction = match payload_kg {
        Some(payload) => Some(payload_fraction(payload, initial_mass_kg)?),
        None => None,
    };
    Ok(SingleStageResult {
        isp_s,
        exhaust_velocity_mps: c,
        initial_mass_kg,
        final_mass_kg,
        propellant_mass_kg: initial_mass_kg - final_mass_kg,
        mass_ratio: ratio,
        propellant_mass_fraction: 1.0 - 1.0 / ratio,
        delta_v_mps: c * ratio.ln(),
        payload_fraction,
    })
}

/// Size a stage: given the final (dry + payload) mass and a target
/// delta-v, compute the required initial and propellant masses.
pub fn size_single_stage(
    final_mass_kg: f64,
    isp_s: f64,
    target_delta_v_mps: f64,
    payload_kg: Option<f64>,
) -> Result<SingleStageResult> {
    let initial = initial_mass_for_delta_v(final_mass_kg, isp_s, target_delta_v_mps)?;
    evaluate_single_stage(isp_s, initial, final_mass_kg, payload_kg)
}
