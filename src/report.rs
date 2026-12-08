//! Plain-text formatting for CLI output. Every formatter returns a
//! string so the CLI, the examples, and the tests share one layout.

use crate::mission::MissionBudget;
use crate::optimize::OptimizationResult;
use crate::rocket::SingleStageResult;
use crate::sensitivity::VehicleSensitivityRow;
use crate::stage::{StageSpec, VehicleDesign, VehicleEvaluation};
use crate::validate::ValidationCheck;

/// Format a single-stage result.
pub fn format_single_stage(result: &SingleStageResult) -> String {
    let mut out = String::new();
    out.push_str(&format!("isp_s = {:.3}\n", result.isp_s));
    out.push_str(&format!(
        "exhaust_velocity_mps = {:.3}\n",
        result.exhaust_velocity_mps
    ));
    out.push_str(&format!(
        "initial_mass_kg = {:.3}\n",
        result.initial_mass_kg
    ));
    out.push_str(&format!("final_mass_kg = {:.3}\n", result.final_mass_kg));
    out.push_str(&format!(
        "propellant_mass_kg = {:.3}\n",
        result.propellant_mass_kg
    ));
    out.push_str(&format!("mass_ratio = {:.6}\n", result.mass_ratio));
    out.push_str(&format!(
        "propellant_mass_fraction = {:.6}\n",
        result.propellant_mass_fraction
    ));
    out.push_str(&format!("delta_v_mps = {:.3}\n", result.delta_v_mps));
    out.push_str(&format!(
        "delta_v_km_s = {:.6}\n",
        result.delta_v_mps / 1000.0
    ));
    if let Some(payload_fraction) = result.payload_fraction {
        out.push_str(&format!("payload_fraction = {payload_fraction:.6}\n"));
    }
    out
}

/// Format a sized vehicle design.
pub fn format_vehicle_design(design: &VehicleDesign) -> String {
    let mut out = String::new();
    out.push_str(&format!("payload_kg = {:.3}\n", design.payload_kg));
    out.push_str(&format!(
        "total_delta_v_mps = {:.3}\n",
        design.total_delta_v_mps
    ));
    out.push_str(&format!("gross_mass_kg = {:.3}\n", design.gross_mass_kg));
    out.push_str(&format!(
        "payload_fraction = {:.6}\n",
        design.payload_fraction
    ));
    for stage in &design.stages {
        out.push_str(&format!(
            "{}: isp_s={:.1} epsilon={:.4} dv_mps={:.3} mass_ratio={:.6} lambda={} pi={:.6} payload_above_kg={:.3} structural_kg={:.3} propellant_kg={:.3} initial_kg={:.3} final_kg={:.3}\n",
            stage.name,
            stage.isp_s,
            stage.structural_coefficient,
            stage.delta_v_mps,
            stage.mass_ratio,
            stage
                .payload_ratio_lambda
                .map(|lambda| format!("{lambda:.6}"))
                .unwrap_or_else(|| "inf".to_string()),
            stage.payload_fraction,
            stage.payload_above_kg,
            stage.structural_mass_kg,
            stage.propellant_mass_kg,
            stage.initial_mass_kg,
            stage.final_mass_kg,
        ));
    }
    out
}

/// Format an explicit-stack evaluation.
pub fn format_vehicle_evaluation(evaluation: &VehicleEvaluation) -> String {
    let mut out = String::new();
    out.push_str(&format!("payload_kg = {:.3}\n", evaluation.payload_kg));
    out.push_str(&format!(
        "total_delta_v_mps = {:.3}\n",
        evaluation.total_delta_v_mps
    ));
    out.push_str(&format!(
        "gross_mass_kg = {:.3}\n",
        evaluation.gross_mass_kg
    ));
    out.push_str(&format!(
        "payload_fraction = {:.6}\n",
        evaluation.payload_fraction
    ));
    for stage in &evaluation.stages {
        out.push_str(&format!(
            "{}: isp_s={:.1} epsilon={:.4} dv_mps={:.3} mass_ratio={:.6} lambda={:.6} pi={:.6} payload_above_kg={:.3} structural_kg={:.3} propellant_kg={:.3} initial_kg={:.3} final_kg={:.3}\n",
            stage.name,
            stage.isp_s,
            stage.structural_coefficient,
            stage.delta_v_mps,
            stage.mass_ratio,
            stage.payload_ratio_lambda,
            stage.payload_fraction,
            stage.payload_above_kg,
            stage.structural_mass_kg,
            stage.propellant_mass_kg,
            stage.initial_mass_kg,
            stage.final_mass_kg,
        ));
    }
    out
}

/// Format an optimisation result with its equal-split baseline.
pub fn format_optimization(result: &OptimizationResult, specs: &[StageSpec]) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "total_delta_v_mps = {:.3}\n",
        result.total_delta_v_mps
    ));
    out.push_str("method = Lagrange condition c_i*(1-epsilon_i*R_i)=k, bisection on k\n");
    for (spec, allocation) in specs.iter().zip(result.allocations_mps.iter()) {
        out.push_str(&format!(
            "{}: isp_s={:.1} epsilon={:.4} optimal_dv_mps={:.3}\n",
            spec.name, spec.isp_s, spec.structural_coefficient, allocation
        ));
    }
    out.push_str(&format!(
        "optimal_payload_fraction = {:.6}\n",
        result.payload_fraction
    ));
    out.push_str(&format!(
        "optimal_gross_mass_kg = {:.3}\n",
        result.gross_mass_kg
    ));
    for (spec, allocation) in specs.iter().zip(result.equal_allocations_mps.iter()) {
        out.push_str(&format!(
            "{}: equal_dv_mps={:.3}\n",
            spec.name, allocation
        ));
    }
    match (
        result.equal_payload_fraction,
        result.equal_gross_mass_kg,
        result.improvement_fraction,
    ) {
        (Some(equal_pf), Some(equal_gross), Some(improvement)) => {
            out.push_str(&format!("equal_payload_fraction = {equal_pf:.6}\n"));
            out.push_str(&format!("equal_gross_mass_kg = {equal_gross:.3}\n"));
            out.push_str(&format!(
                "improvement_percent = {:.4}\n",
                improvement * 100.0
            ));
        }
        _ => {
            out.push_str("equal_split = infeasible for at least one stage\n");
        }
    }
    out
}

/// Format a mission budget.
pub fn format_mission(budget: &MissionBudget) -> String {
    let mut out = String::new();
    out.push_str(&format!("mission = {} ({})\n", budget.key, budget.name));
    out.push_str(&format!("from = {}\n", budget.from));
    out.push_str(&format!("to = {}\n", budget.to));
    for component in &budget.components {
        out.push_str(&format!(
            "component: {} = {:.3} m/s\n",
            component.label, component.delta_v_mps
        ));
    }
    out.push_str(&format!("ideal_dv_mps = {:.3}\n", budget.ideal_dv_mps));
    out.push_str(&format!(
        "loss_allowance_mps = {:.3}\n",
        budget.loss_allowance_mps
    ));
    out.push_str(&format!("total_dv_mps = {:.3}\n", budget.total_dv_mps));
    out.push_str(&format!(
        "total_dv_km_s = {:.6}\n",
        budget.total_dv_mps / 1000.0
    ));
    out.push_str(&format!("notes = {}\n", budget.notes));
    out
}

/// Format a vehicle-mass sensitivity sweep as a table.
pub fn format_sensitivity_mass(parameter_label: &str, rows: &[VehicleSensitivityRow]) -> String {
    let mut out = format!("{parameter_label},gross_mass_kg,payload_fraction\n");
    for row in rows {
        out.push_str(&format!(
            "{:.6},{:.3},{:.6}\n",
            row.parameter_value, row.gross_mass_kg, row.payload_fraction
        ));
    }
    out
}

/// Format a single-stage delta-v sensitivity sweep as a table.
pub fn format_sensitivity_dv(rows: &[(f64, f64)]) -> String {
    let mut out = String::from("isp_s,delta_v_mps\n");
    for (isp, dv) in rows {
        out.push_str(&format!("{isp:.3},{dv:.3}\n"));
    }
    out
}

/// Format validation checks, one PASS/FAIL line each plus a summary.
pub fn format_validation(checks: &[ValidationCheck]) -> String {
    let mut out = String::new();
    let mut passed = 0usize;
    for check in checks {
        if check.passed {
            passed += 1;
        }
        out.push_str(&format!(
            "{} {:<58} got={:.6} want={:.6} tol={:.1e} {}\n",
            if check.passed { "PASS" } else { "FAIL" },
            check.name,
            check.got,
            check.want,
            check.tolerance,
            check.unit
        ));
    }
    out.push_str(&format!("{passed}/{} checks passed\n", checks.len()));
    out
}
