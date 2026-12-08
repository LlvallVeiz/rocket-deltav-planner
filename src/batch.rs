//! Batch processing of CSV scenario files.
//!
//! Input columns (header row required, simple comma-separated values
//! without quoting):
//!
//! ```text
//! name,mode,isp_s,initial_mass_kg,final_mass_kg,payload_kg,target_delta_v_mps,stages,strategy
//! ```
//!
//! Two modes are supported:
//!
//! * `single` — one stage from `isp_s`, `initial_mass_kg`,
//!   `final_mass_kg`, and optional `payload_kg`.
//! * `staged` — a sized vehicle from `payload_kg`,
//!   `target_delta_v_mps`, `stages` (semicolon-separated
//!   `isp:epsilon` pairs), and `strategy` (`optimal` or `equal`,
//!   default `optimal`).
//!
//! Empty fields are allowed where a mode does not use them. Output
//! columns:
//!
//! ```text
//! name,mode,total_delta_v_mps,gross_mass_kg,propellant_mass_kg,payload_fraction
//! ```

use crate::error::{PlannerError, Result};
use crate::optimize::optimal_allocations;
use crate::rocket::evaluate_single_stage;
use crate::stage::{equal_allocations, size_vehicle, StageSpec};

/// Parse a stage specification string such as `311:0.08;348:0.10`
/// (semicolons, as used in CSV) or `311:0.08,348:0.10` (commas, as
/// used on the command line) into stage specifications named
/// `Stage 1`, `Stage 2`, ... in firing order.
pub fn parse_stage_specs(text: &str) -> Result<Vec<StageSpec>> {
    let separator = if text.contains(';') { ';' } else { ',' };
    let mut specs = Vec::new();
    for (index, part) in text.split(separator).enumerate() {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let mut fields = part.split(':');
        let isp_text = fields.next().unwrap_or("");
        let eps_text = fields.next().unwrap_or("");
        if fields.next().is_some() || isp_text.is_empty() || eps_text.is_empty() {
            return Err(PlannerError::Parse(format!(
                "stage specification '{part}' must have the form isp:epsilon"
            )));
        }
        let isp: f64 = isp_text.trim().parse().map_err(|_| {
            PlannerError::Parse(format!("invalid specific impulse '{isp_text}'"))
        })?;
        let epsilon: f64 = eps_text.trim().parse().map_err(|_| {
            PlannerError::Parse(format!("invalid structural coefficient '{eps_text}'"))
        })?;
        specs.push(StageSpec::new(format!("Stage {}", index + 1), isp, epsilon)?);
    }
    if specs.is_empty() {
        return Err(PlannerError::Parse(
            "stage specification is empty".to_string(),
        ));
    }
    Ok(specs)
}

fn parse_optional_f64(text: &str, column: &str, line: usize) -> Result<Option<f64>> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    trimmed.parse::<f64>().map(Some).map_err(|_| {
        PlannerError::Parse(format!(
            "line {line}: invalid number '{trimmed}' in column {column}"
        ))
    })
}

fn require_f64(value: Option<f64>, column: &str, line: usize) -> Result<f64> {
    value.ok_or_else(|| {
        PlannerError::Parse(format!("line {line}: missing required column {column}"))
    })
}

struct BatchRow {
    name: String,
    mode: String,
    total_delta_v_mps: f64,
    gross_mass_kg: f64,
    propellant_mass_kg: f64,
    payload_fraction: Option<f64>,
}

fn process_row(fields: &[&str], columns: &dyn Fn(&str) -> Option<usize>, line: usize) -> Result<BatchRow> {
    let get = |name: &str| -> &str {
        columns(name)
            .and_then(|idx| fields.get(idx))
            .copied()
            .unwrap_or("")
    };
    let name = get("name").trim().to_string();
    if name.is_empty() {
        return Err(PlannerError::Parse(format!("line {line}: missing name")));
    }
    let mode = get("mode").trim().to_ascii_lowercase();
    match mode.as_str() {
        "single" => {
            let isp = require_f64(parse_optional_f64(get("isp_s"), "isp_s", line)?, "isp_s", line)?;
            let m0 = require_f64(
                parse_optional_f64(get("initial_mass_kg"), "initial_mass_kg", line)?,
                "initial_mass_kg",
                line,
            )?;
            let mf = require_f64(
                parse_optional_f64(get("final_mass_kg"), "final_mass_kg", line)?,
                "final_mass_kg",
                line,
            )?;
            let payload = parse_optional_f64(get("payload_kg"), "payload_kg", line)?;
            let result = evaluate_single_stage(isp, m0, mf, payload)?;
            Ok(BatchRow {
                name,
                mode,
                total_delta_v_mps: result.delta_v_mps,
                gross_mass_kg: result.initial_mass_kg,
                propellant_mass_kg: result.propellant_mass_kg,
                payload_fraction: result.payload_fraction,
            })
        }
        "staged" => {
            let payload = require_f64(
                parse_optional_f64(get("payload_kg"), "payload_kg", line)?,
                "payload_kg",
                line,
            )?;
            let target = require_f64(
                parse_optional_f64(get("target_delta_v_mps"), "target_delta_v_mps", line)?,
                "target_delta_v_mps",
                line,
            )?;
            let specs = parse_stage_specs(get("stages"))?;
            let strategy = get("strategy").trim().to_ascii_lowercase();
            let allocations = match strategy.as_str() {
                "" | "optimal" => optimal_allocations(&specs, target)?,
                "equal" => equal_allocations(specs.len(), target),
                other => {
                    return Err(PlannerError::Parse(format!(
                        "line {line}: unknown strategy '{other}'"
                    )))
                }
            };
            let design = size_vehicle(payload, &specs, &allocations)?;
            let propellant: f64 = design.stages.iter().map(|s| s.propellant_mass_kg).sum();
            Ok(BatchRow {
                name,
                mode,
                total_delta_v_mps: design.total_delta_v_mps,
                gross_mass_kg: design.gross_mass_kg,
                propellant_mass_kg: propellant,
                payload_fraction: Some(design.payload_fraction),
            })
        }
        other => Err(PlannerError::Parse(format!(
            "line {line}: unknown mode '{other}'; expected single or staged"
        ))),
    }
}

/// Process a whole CSV document and return the output CSV document.
pub fn process_batch_csv(input: &str) -> Result<String> {
    let mut lines = input.lines();
    let header = lines
        .next()
        .ok_or_else(|| PlannerError::Parse("batch input is empty".to_string()))?;
    let header_fields: Vec<String> = header
        .split(',')
        .map(|field| field.trim().to_ascii_lowercase())
        .collect();
    for required in ["name", "mode"] {
        if !header_fields.iter().any(|field| field == required) {
            return Err(PlannerError::Parse(format!(
                "batch header is missing the '{required}' column"
            )));
        }
    }
    let column_index = |name: &str| header_fields.iter().position(|field| field == name);

    let mut output =
        String::from("name,mode,total_delta_v_mps,gross_mass_kg,propellant_mass_kg,payload_fraction\n");
    for (offset, raw_line) in lines.enumerate() {
        let line_number = offset + 2;
        if raw_line.trim().is_empty() {
            continue;
        }
        let fields: Vec<&str> = raw_line.split(',').collect();
        let row = process_row(&fields, &column_index, line_number)?;
        let payload_fraction = row
            .payload_fraction
            .map(|value| format!("{value:.6}"))
            .unwrap_or_default();
        output.push_str(&format!(
            "{},{},{:.3},{:.3},{:.3},{}\n",
            row.name, row.mode, row.total_delta_v_mps, row.gross_mass_kg,
            row.propellant_mass_kg, payload_fraction
        ));
    }
    Ok(output)
}
