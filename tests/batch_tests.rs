use rocket_deltav_planner::batch::{parse_stage_specs, process_batch_csv};
use rocket_deltav_planner::sensitivity::{
    sweep_single_stage_delta_v, sweep_vehicle_mass, SensitivityParameter,
};
use rocket_deltav_planner::stage::StageSpec;

fn assert_close(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "got {got}, want {want}, tol {tol}"
    );
}

const HEADER: &str =
    "name,mode,isp_s,initial_mass_kg,final_mass_kg,payload_kg,target_delta_v_mps,stages,strategy";

#[test]
fn batch_single_stage_row() {
    let input = format!("{HEADER}\nhand,single,300,1000,200,50,,,\n");
    let output = process_batch_csv(&input).unwrap();
    let row = output.lines().nth(1).unwrap();
    let fields: Vec<&str> = row.split(',').collect();
    assert_eq!(fields[0], "hand");
    assert_eq!(fields[1], "single");
    assert_close(fields[2].parse().unwrap(), 4734.958, 0.001);
    assert_close(fields[3].parse().unwrap(), 1000.0, 0.001);
    assert_close(fields[4].parse().unwrap(), 800.0, 0.001);
    assert_close(fields[5].parse().unwrap(), 0.05, 1e-6);
}

#[test]
fn batch_staged_row_optimal_and_equal() {
    let input = format!(
        "{HEADER}\n\
         opt,staged,,,,1000,9400,311:0.08;348:0.10,optimal\n\
         eq,staged,,,,1000,9400,311:0.08;348:0.10,equal\n"
    );
    let output = process_batch_csv(&input).unwrap();
    let rows: Vec<Vec<&str>> = output
        .lines()
        .skip(1)
        .map(|line| line.split(',').collect())
        .collect();
    assert_eq!(rows.len(), 2);
    let opt_gross: f64 = rows[0][3].parse().unwrap();
    let eq_gross: f64 = rows[1][3].parse().unwrap();
    assert!(opt_gross < eq_gross);
    assert_close(rows[0][2].parse().unwrap(), 9400.0, 0.001);
}

#[test]
fn batch_rejects_bad_rows() {
    assert!(process_batch_csv("").is_err());
    assert!(process_batch_csv("mode\nsingle\n").is_err());
    let bad_mode = format!("{HEADER}\nx,warp,300,1000,200,,,,\n");
    let err = process_batch_csv(&bad_mode).unwrap_err();
    assert!(err.to_string().contains("line 2"), "err: {err}");
    let bad_number = format!("{HEADER}\nx,single,fast,1000,200,,,,\n");
    assert!(process_batch_csv(&bad_number).is_err());
    let missing = format!("{HEADER}\nx,single,,1000,200,,,,\n");
    assert!(process_batch_csv(&missing).is_err());
}

#[test]
fn parse_stage_specs_accepts_both_separators() {
    let comma = parse_stage_specs("311:0.08,348:0.10").unwrap();
    let semicolon = parse_stage_specs("311:0.08;348:0.10").unwrap();
    assert_eq!(comma, semicolon);
    assert_eq!(comma[0].name, "Stage 1");
    assert_eq!(comma[1].name, "Stage 2");
    assert!(parse_stage_specs("311").is_err());
    assert!(parse_stage_specs("").is_err());
    assert!(parse_stage_specs("311:1.5").is_err());
}

#[test]
fn sensitivity_isp_sweep_reduces_gross_mass() {
    let specs = vec![
        StageSpec::new("Stage 1", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 348.0, 0.10).unwrap(),
    ];
    let rows = sweep_vehicle_mass(
        SensitivityParameter::Isp,
        &[280.0, 311.0, 350.0],
        1000.0,
        &specs,
        9400.0,
    )
    .unwrap();
    assert!(rows[0].gross_mass_kg > rows[1].gross_mass_kg);
    assert!(rows[1].gross_mass_kg > rows[2].gross_mass_kg);
    assert!(rows[0].payload_fraction < rows[2].payload_fraction);
}

#[test]
fn sensitivity_epsilon_sweep_increases_gross_mass() {
    let specs = vec![
        StageSpec::new("Stage 1", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 348.0, 0.10).unwrap(),
    ];
    let rows = sweep_vehicle_mass(
        SensitivityParameter::Epsilon,
        &[0.05, 0.08, 0.12],
        1000.0,
        &specs,
        9400.0,
    )
    .unwrap();
    assert!(rows[0].gross_mass_kg < rows[1].gross_mass_kg);
    assert!(rows[1].gross_mass_kg < rows[2].gross_mass_kg);
}

#[test]
fn sensitivity_payload_sweep_scales_linearly() {
    let specs = vec![
        StageSpec::new("Stage 1", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 348.0, 0.10).unwrap(),
    ];
    let rows = sweep_vehicle_mass(
        SensitivityParameter::Payload,
        &[500.0, 1000.0, 2000.0],
        1000.0,
        &specs,
        9400.0,
    )
    .unwrap();
    assert_close(rows[1].gross_mass_kg / rows[0].gross_mass_kg, 2.0, 1e-9);
    assert_close(rows[2].gross_mass_kg / rows[1].gross_mass_kg, 2.0, 1e-9);
    assert_close(rows[0].payload_fraction, rows[2].payload_fraction, 1e-12);
}

#[test]
fn sensitivity_single_stage_delta_v_sweep() {
    let rows = sweep_single_stage_delta_v(1000.0, 200.0, &[250.0, 300.0, 350.0]).unwrap();
    assert_close(rows[1].1, 4734.95829119156, 1e-6);
    assert!(rows[0].1 < rows[1].1 && rows[1].1 < rows[2].1);
    assert_close(rows[2].1 / rows[0].1, 350.0 / 250.0, 1e-9);
}

#[test]
fn sensitivity_rejects_empty_values() {
    let specs = vec![StageSpec::new("Stage 1", 311.0, 0.08).unwrap()];
    assert!(sweep_vehicle_mass(SensitivityParameter::Isp, &[], 1000.0, &specs, 5000.0).is_err());
    assert!(sweep_single_stage_delta_v(1000.0, 200.0, &[]).is_err());
    assert!(SensitivityParameter::parse("thrust").is_err());
}
