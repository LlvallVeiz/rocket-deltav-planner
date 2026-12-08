//! Command-line interface.
//!
//! Subcommands: `deltav`, `stage`, `optimize`, `mission`,
//! `sensitivity`, `validate`, `batch`. Options use `--key value` or
//! `--key=value`. Stage specifications use comma-separated
//! `isp:epsilon` pairs in firing order, e.g. `--stages 311:0.08,348:0.10`.

use std::collections::HashMap;
use std::fs;

use crate::batch::{parse_stage_specs, process_batch_csv};
use crate::error::{PlannerError, Result};
use crate::mission::{all_missions, mission_budget};
use crate::optimize::{optimal_allocations, optimize_staging};
use crate::report::{
    format_mission, format_optimization, format_sensitivity_dv, format_sensitivity_mass,
    format_single_stage, format_validation, format_vehicle_design, format_vehicle_evaluation,
};
use crate::rocket::{evaluate_single_stage, final_mass_for_delta_v, size_single_stage};
use crate::sensitivity::{sweep_single_stage_delta_v, sweep_vehicle_mass, SensitivityParameter};
use crate::stage::{equal_allocations, evaluate_vehicle, size_vehicle, StageMasses};
use crate::validate::run_validation;

const USAGE: &str = "\
rocket-deltav-planner — Tsiolkovsky rocket-equation and staging planner

USAGE:
  rocket-deltav-planner <subcommand> [options]

SUBCOMMANDS:
  deltav       Single-stage rocket equation (evaluate or size)
                 --isp S --m0 KG --mf KG [--payload KG]
                 --isp S --mf KG --dv MPS   (size initial mass)
                 --isp S --m0 KG --dv MPS   (size final mass)
  stage        Size or evaluate a multistage vehicle
                 --payload KG --dv MPS --stages ISP:EPS,... [--strategy optimal|equal]
                 --payload KG --dv MPS --stages ISP:EPS,... --allocations MPS,...
                 --payload KG --masses ISP:MS:MP,...   (evaluate explicit stack)
  optimize     Optimal delta-v distribution vs equal split
                 --payload KG --dv MPS --stages ISP:EPS,...
  mission      Reference delta-v budget, optionally with a sized vehicle
                 --name leo|gto|geo|tli|mars|all [--payload KG --stages ISP:EPS,...]
  sensitivity  Parameter sweep table
                 --parameter isp|epsilon|payload --values V,... --payload KG --dv MPS --stages ISP:EPS,...
                 --parameter isp --values V,... --m0 KG --mf KG   (delta-v sweep)
  validate     Check the library against hand-computed values
  batch        Process a CSV scenario file
                 --in scenarios.csv [--out results.csv]
  help         Show this text

All masses are kg, delta-v values are m/s, specific impulse is seconds.
Stage specifications list stages in firing order (stage 1 first).
";

struct CommandOutput {
    text: String,
    exit_code: i32,
}

/// Run the CLI and return a process exit code.
pub fn run(args: Vec<String>) -> i32 {
    match run_inner(args) {
        Ok(output) => {
            print!("{}", output.text);
            output.exit_code
        }
        Err(err) => {
            eprintln!("error: {err}");
            1
        }
    }
}

fn run_inner(args: Vec<String>) -> Result<CommandOutput> {
    let Some(subcommand) = args.first() else {
        return Ok(CommandOutput {
            text: USAGE.to_string(),
            exit_code: 0,
        });
    };
    let rest = &args[1..];
    match subcommand.as_str() {
        "help" | "--help" | "-h" => Ok(CommandOutput {
            text: USAGE.to_string(),
            exit_code: 0,
        }),
        "deltav" => cmd_deltav(rest),
        "stage" => cmd_stage(rest),
        "optimize" => cmd_optimize(rest),
        "mission" => cmd_mission(rest),
        "sensitivity" => cmd_sensitivity(rest),
        "validate" => cmd_validate(rest),
        "batch" => cmd_batch(rest),
        other => Err(PlannerError::InvalidInput(format!(
            "unknown subcommand '{other}'; run with 'help' for usage"
        ))),
    }
}

fn ok(text: String) -> Result<CommandOutput> {
    Ok(CommandOutput {
        text,
        exit_code: 0,
    })
}

fn parse_options(args: &[String], allowed: &[&str]) -> Result<HashMap<String, String>> {
    let mut options = HashMap::new();
    let mut index = 0;
    while index < args.len() {
        let arg = &args[index];
        let Some(stripped) = arg.strip_prefix("--") else {
            return Err(PlannerError::Parse(format!(
                "unexpected argument '{arg}'; options must use --key value"
            )));
        };
        let (key, inline_value) = match stripped.split_once('=') {
            Some((key, value)) => (key.to_string(), Some(value.to_string())),
            None => (stripped.to_string(), None),
        };
        if !allowed.contains(&key.as_str()) {
            return Err(PlannerError::Parse(format!("unknown option --{key}")));
        }
        let value = match inline_value {
            Some(value) => value,
            None => {
                index += 1;
                args.get(index)
                    .cloned()
                    .ok_or_else(|| PlannerError::Parse(format!("option --{key} needs a value")))?
            }
        };
        options.insert(key, value);
        index += 1;
    }
    Ok(options)
}

fn opt_f64(options: &HashMap<String, String>, key: &str) -> Result<Option<f64>> {
    match options.get(key) {
        Some(text) => text
            .parse::<f64>()
            .map(Some)
            .map_err(|_| PlannerError::Parse(format!("invalid number '{text}' for --{key}"))),
        None => Ok(None),
    }
}

fn req_f64(options: &HashMap<String, String>, key: &str) -> Result<f64> {
    opt_f64(options, key)?
        .ok_or_else(|| PlannerError::Parse(format!("missing required option --{key}")))
}

fn req_str<'a>(options: &'a HashMap<String, String>, key: &str) -> Result<&'a str> {
    options
        .get(key)
        .map(|value| value.as_str())
        .ok_or_else(|| PlannerError::Parse(format!("missing required option --{key}")))
}

fn parse_f64_list(text: &str, key: &str) -> Result<Vec<f64>> {
    let mut values = Vec::new();
    for part in text.split(',') {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        values.push(
            part.parse::<f64>()
                .map_err(|_| PlannerError::Parse(format!("invalid number '{part}' in --{key}")))?,
        );
    }
    if values.is_empty() {
        return Err(PlannerError::Parse(format!("--{key} must not be empty")));
    }
    Ok(values)
}

fn strategy_allocations(
    options: &HashMap<String, String>,
    specs: &[crate::stage::StageSpec],
    total_dv: f64,
) -> Result<(String, Vec<f64>)> {
    if let Some(text) = options.get("allocations") {
        return Ok(("custom".to_string(), parse_f64_list(text, "allocations")?));
    }
    match options
        .get("strategy")
        .map(|value| value.to_ascii_lowercase())
        .as_deref()
    {
        None | Some("optimal") => Ok(("optimal".to_string(), optimal_allocations(specs, total_dv)?)),
        Some("equal") => Ok((
            "equal".to_string(),
            equal_allocations(specs.len(), total_dv),
        )),
        Some(other) => Err(PlannerError::InvalidInput(format!(
            "unknown strategy '{other}'; expected optimal or equal"
        ))),
    }
}

fn cmd_deltav(args: &[String]) -> Result<CommandOutput> {
    let options = parse_options(args, &["isp", "m0", "mf", "dv", "payload"])?;
    let isp = req_f64(&options, "isp")?;
    let m0 = opt_f64(&options, "m0")?;
    let mf = opt_f64(&options, "mf")?;
    let dv = opt_f64(&options, "dv")?;
    let payload = opt_f64(&options, "payload")?;
    let result = match (dv, m0, mf) {
        (Some(target), None, Some(final_mass)) => {
            size_single_stage(final_mass, isp, target, payload)?
        }
        (Some(target), Some(initial_mass), None) => {
            let final_mass = final_mass_for_delta_v(initial_mass, isp, target)?;
            evaluate_single_stage(isp, initial_mass, final_mass, payload)?
        }
        (None, Some(initial_mass), Some(final_mass)) => {
            evaluate_single_stage(isp, initial_mass, final_mass, payload)?
        }
        (Some(_), _, _) => {
            return Err(PlannerError::Parse(
                "with --dv, give exactly one of --m0 or --mf".to_string(),
            ))
        }
        _ => {
            return Err(PlannerError::Parse(
                "give --m0 and --mf, or --dv with one of them".to_string(),
            ))
        }
    };
    ok(format_single_stage(&result))
}

fn parse_masses(text: &str) -> Result<Vec<StageMasses>> {
    let mut stages = Vec::new();
    for (index, part) in text.split(',').enumerate() {
        let fields: Vec<&str> = part.split(':').collect();
        if fields.len() != 3 {
            return Err(PlannerError::Parse(format!(
                "mass specification '{part}' must have the form isp:structural:propellant"
            )));
        }
        let parse = |value: &str, what: &str| {
            value.trim().parse::<f64>().map_err(|_| {
                PlannerError::Parse(format!("invalid {what} '{value}' in --masses"))
            })
        };
        stages.push(StageMasses {
            name: format!("Stage {}", index + 1),
            isp_s: parse(fields[0], "specific impulse")?,
            structural_mass_kg: parse(fields[1], "structural mass")?,
            propellant_mass_kg: parse(fields[2], "propellant mass")?,
        });
    }
    if stages.is_empty() {
        return Err(PlannerError::Parse("--masses must not be empty".to_string()));
    }
    Ok(stages)
}

fn cmd_stage(args: &[String]) -> Result<CommandOutput> {
    let options = parse_options(
        args,
        &["payload", "dv", "stages", "strategy", "allocations", "masses"],
    )?;
    let payload = req_f64(&options, "payload")?;
    if let Some(masses_text) = options.get("masses") {
        let stages = parse_masses(masses_text)?;
        let evaluation = evaluate_vehicle(payload, &stages)?;
        return ok(format_vehicle_evaluation(&evaluation));
    }
    let total_dv = req_f64(&options, "dv")?;
    let specs = parse_stage_specs(req_str(&options, "stages")?)?;
    let (strategy, allocations) = strategy_allocations(&options, &specs, total_dv)?;
    let design = size_vehicle(payload, &specs, &allocations)?;
    ok(format!(
        "strategy = {strategy}\n{}",
        format_vehicle_design(&design)
    ))
}

fn cmd_optimize(args: &[String]) -> Result<CommandOutput> {
    let options = parse_options(args, &["payload", "dv", "stages"])?;
    let payload = req_f64(&options, "payload")?;
    let total_dv = req_f64(&options, "dv")?;
    let specs = parse_stage_specs(req_str(&options, "stages")?)?;
    let result = optimize_staging(payload, &specs, total_dv)?;
    let design = size_vehicle(payload, &specs, &result.allocations_mps)?;
    ok(format!(
        "{}\n{}",
        format_optimization(&result, &specs),
        format_vehicle_design(&design)
    ))
}

fn cmd_mission(args: &[String]) -> Result<CommandOutput> {
    let options = parse_options(args, &["name", "payload", "stages", "strategy"])?;
    let name = req_str(&options, "name")?;
    if name.eq_ignore_ascii_case("all") {
        if options.contains_key("payload") {
            return Err(PlannerError::Parse(
                "vehicle sizing needs a single mission, not --name all".to_string(),
            ));
        }
        let text = all_missions()
            .iter()
            .map(format_mission)
            .collect::<Vec<_>>()
            .join("\n");
        return ok(text);
    }
    let budget = mission_budget(name)?;
    let mut text = format_mission(&budget);
    if let Some(payload) = opt_f64(&options, "payload")? {
        let specs = parse_stage_specs(req_str(&options, "stages")?)?;
        let (strategy, allocations) =
            strategy_allocations(&options, &specs, budget.total_dv_mps)?;
        let design = size_vehicle(payload, &specs, &allocations)?;
        text.push_str(&format!(
            "\nvehicle sized for total_dv_mps = {:.3} (strategy = {strategy})\n{}",
            budget.total_dv_mps,
            format_vehicle_design(&design)
        ));
    }
    ok(text)
}

fn cmd_sensitivity(args: &[String]) -> Result<CommandOutput> {
    let options = parse_options(
        args,
        &["parameter", "values", "m0", "mf", "payload", "dv", "stages"],
    )?;
    let parameter = SensitivityParameter::parse(req_str(&options, "parameter")?)?;
    let values = parse_f64_list(req_str(&options, "values")?, "values")?;
    let m0 = opt_f64(&options, "m0")?;
    let mf = opt_f64(&options, "mf")?;
    if m0.is_some() || mf.is_some() {
        if parameter != SensitivityParameter::Isp {
            return Err(PlannerError::Parse(
                "the --m0/--mf delta-v sweep varies --parameter isp only".to_string(),
            ));
        }
        let (Some(initial), Some(final_mass)) = (m0, mf) else {
            return Err(PlannerError::Parse(
                "the delta-v sweep needs both --m0 and --mf".to_string(),
            ));
        };
        let rows = sweep_single_stage_delta_v(initial, final_mass, &values)?;
        return ok(format_sensitivity_dv(&rows));
    }
    let payload = req_f64(&options, "payload")?;
    let total_dv = req_f64(&options, "dv")?;
    let specs = parse_stage_specs(req_str(&options, "stages")?)?;
    let rows = sweep_vehicle_mass(parameter, &values, payload, &specs, total_dv)?;
    ok(format_sensitivity_mass(parameter.label(), &rows))
}

fn cmd_validate(args: &[String]) -> Result<CommandOutput> {
    let _options = parse_options(args, &[])?;
    let checks = run_validation()?;
    let all_passed = checks.iter().all(|check| check.passed);
    Ok(CommandOutput {
        text: format_validation(&checks),
        exit_code: if all_passed { 0 } else { 1 },
    })
}

fn cmd_batch(args: &[String]) -> Result<CommandOutput> {
    let options = parse_options(args, &["in", "out"])?;
    let input_path = req_str(&options, "in")?;
    let input = fs::read_to_string(input_path)?;
    let output_csv = process_batch_csv(&input)?;
    match options.get("out") {
        Some(output_path) => {
            fs::write(output_path, &output_csv)?;
            let rows = output_csv.lines().count().saturating_sub(1);
            ok(format!("wrote {rows} rows to {output_path}\n"))
        }
        None => ok(output_csv),
    }
}
