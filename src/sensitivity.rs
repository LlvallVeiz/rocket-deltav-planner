//! Sensitivity sweeps: how specific impulse, structural coefficient,
//! and payload mass move the delta-v or the required gross mass.
//!
//! Two sweep families are provided:
//!
//! * [`sweep_single_stage_delta_v`] — fixed masses, varying Isp.
//! * [`sweep_vehicle_mass`] — a sized vehicle at fixed total delta-v
//!   with optimal staging; one parameter varies while the rest stay at
//!   their base values. Isp and epsilon sweeps apply the swept value
//!   uniformly to every stage (documented behaviour: it isolates the
//!   parameter's effect), while a payload sweep scales the payload.

use crate::error::{ensure_positive_finite, PlannerError, Result};
use crate::optimize::optimize_staging;
use crate::rocket::delta_v;
use crate::stage::StageSpec;

/// Parameter varied by a vehicle-mass sweep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensitivityParameter {
    Isp,
    Epsilon,
    Payload,
}

impl SensitivityParameter {
    pub fn parse(text: &str) -> Result<Self> {
        match text.to_ascii_lowercase().as_str() {
            "isp" => Ok(SensitivityParameter::Isp),
            "epsilon" => Ok(SensitivityParameter::Epsilon),
            "payload" => Ok(SensitivityParameter::Payload),
            other => Err(PlannerError::InvalidInput(format!(
                "unknown sensitivity parameter '{other}'; expected isp, epsilon, or payload"
            ))),
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            SensitivityParameter::Isp => "isp_s",
            SensitivityParameter::Epsilon => "epsilon",
            SensitivityParameter::Payload => "payload_kg",
        }
    }
}

/// One row of a vehicle-mass sweep.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleSensitivityRow {
    pub parameter_value: f64,
    pub gross_mass_kg: f64,
    pub payload_fraction: f64,
}

/// Sweep the gross mass of an optimally staged vehicle at fixed total
/// delta-v. Infeasible sweep points abort the sweep with the
/// underlying error so no silently wrong row is produced.
pub fn sweep_vehicle_mass(
    parameter: SensitivityParameter,
    values: &[f64],
    payload_kg: f64,
    specs: &[StageSpec],
    total_delta_v_mps: f64,
) -> Result<Vec<VehicleSensitivityRow>> {
    if values.is_empty() {
        return Err(PlannerError::InvalidInput(
            "at least one sweep value is required".to_string(),
        ));
    }
    let mut rows = Vec::with_capacity(values.len());
    for &value in values {
        let (row_payload, row_specs) = match parameter {
            SensitivityParameter::Isp => {
                ensure_positive_finite("sweep specific impulse", value)?;
                let mut adjusted = specs.to_vec();
                for spec in &mut adjusted {
                    spec.isp_s = value;
                }
                (payload_kg, adjusted)
            }
            SensitivityParameter::Epsilon => {
                let mut adjusted = specs.to_vec();
                for spec in &mut adjusted {
                    spec.structural_coefficient = value;
                    spec.validate()?;
                }
                (payload_kg, adjusted)
            }
            SensitivityParameter::Payload => {
                ensure_positive_finite("sweep payload", value)?;
                (value, specs.to_vec())
            }
        };
        let result = optimize_staging(row_payload, &row_specs, total_delta_v_mps)?;
        rows.push(VehicleSensitivityRow {
            parameter_value: value,
            gross_mass_kg: result.gross_mass_kg,
            payload_fraction: result.payload_fraction,
        });
    }
    Ok(rows)
}

/// Sweep the delta-v of a single stage with fixed masses over Isp
/// values. Returns `(isp_s, delta_v_mps)` pairs.
pub fn sweep_single_stage_delta_v(
    initial_mass_kg: f64,
    final_mass_kg: f64,
    isp_values: &[f64],
) -> Result<Vec<(f64, f64)>> {
    if isp_values.is_empty() {
        return Err(PlannerError::InvalidInput(
            "at least one sweep value is required".to_string(),
        ));
    }
    let mut rows = Vec::with_capacity(isp_values.len());
    for &isp in isp_values {
        rows.push((isp, delta_v(isp, initial_mass_kg, final_mass_kg)?));
    }
    Ok(rows)
}
