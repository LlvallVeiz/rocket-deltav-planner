use std::process::Command;

fn run_cli(args: &[&str]) -> (bool, String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_rocket-deltav-planner"))
        .args(args)
        .output()
        .expect("failed to run binary");
    (
        output.status.success(),
        String::from_utf8_lossy(&output.stdout).to_string(),
        String::from_utf8_lossy(&output.stderr).to_string(),
    )
}

#[test]
fn cli_deltav_hand_example() {
    let (success, stdout, _) = run_cli(&["deltav", "--isp", "300", "--m0", "1000", "--mf", "200"]);
    assert!(success);
    assert!(stdout.contains("delta_v_mps = 4734.958"), "stdout: {stdout}");
    assert!(stdout.contains("mass_ratio = 5.000000"), "stdout: {stdout}");
}

#[test]
fn cli_deltav_sizing_mode() {
    let (success, stdout, _) =
        run_cli(&["deltav", "--isp", "300", "--mf", "200", "--dv", "4734.95829119156"]);
    assert!(success);
    assert!(stdout.contains("initial_mass_kg = 1000.000"), "stdout: {stdout}");
}

#[test]
fn cli_validate_passes() {
    let (success, stdout, _) = run_cli(&["validate"]);
    assert!(success);
    assert!(stdout.contains("checks passed"), "stdout: {stdout}");
    assert!(!stdout.contains("FAIL"), "stdout: {stdout}");
}

#[test]
fn cli_mission_leo_and_gto() {
    let (success, stdout, _) = run_cli(&["mission", "--name", "leo"]);
    assert!(success);
    assert!(stdout.contains("total_dv_mps = 9400.000"), "stdout: {stdout}");
    let (success, stdout, _) = run_cli(&["mission", "--name", "gto"]);
    assert!(success);
    assert!(stdout.contains("total_dv_mps = 11825.730"), "stdout: {stdout}");
}

#[test]
fn cli_optimize_reports_improvement() {
    let (success, stdout, _) = run_cli(&[
        "optimize",
        "--payload",
        "1000",
        "--dv",
        "9400",
        "--stages",
        "311:0.08,348:0.10",
    ]);
    assert!(success);
    assert!(stdout.contains("optimal_payload_fraction"), "stdout: {stdout}");
    assert!(stdout.contains("improvement_percent"), "stdout: {stdout}");
}

#[test]
fn cli_stage_explicit_evaluation() {
    let (success, stdout, _) = run_cli(&[
        "stage",
        "--payload",
        "100",
        "--masses",
        "300:80:920",
    ]);
    assert!(success);
    assert!(stdout.contains("total_delta_v_mps = 5325.330"), "stdout: {stdout}");
}

#[test]
fn cli_sensitivity_tables() {
    let (success, stdout, _) = run_cli(&[
        "sensitivity",
        "--parameter",
        "isp",
        "--values",
        "250,300,350",
        "--m0",
        "1000",
        "--mf",
        "200",
    ]);
    assert!(success);
    assert!(stdout.contains("isp_s,delta_v_mps"), "stdout: {stdout}");
    assert!(stdout.contains("300.000,4734.958"), "stdout: {stdout}");
}

#[test]
fn cli_batch_writes_output_file() {
    let dir = std::env::temp_dir().join("rocket-deltav-planner-cli-test");
    std::fs::create_dir_all(&dir).unwrap();
    let input = dir.join("scenarios.csv");
    let output = dir.join("results.csv");
    std::fs::write(
        &input,
        "name,mode,isp_s,initial_mass_kg,final_mass_kg,payload_kg,target_delta_v_mps,stages,strategy\n\
         hand,single,300,1000,200,50,,,\n",
    )
    .unwrap();
    let (success, stdout, _) = run_cli(&[
        "batch",
        "--in",
        input.to_str().unwrap(),
        "--out",
        output.to_str().unwrap(),
    ]);
    assert!(success);
    assert!(stdout.contains("wrote 1 rows"), "stdout: {stdout}");
    let results = std::fs::read_to_string(&output).unwrap();
    assert!(results.contains("hand,single,4734.958"), "results: {results}");
}

#[test]
fn cli_errors_exit_nonzero() {
    let (success, _, stderr) = run_cli(&["deltav", "--isp", "300", "--m0", "200", "--mf", "1000"]);
    assert!(!success);
    assert!(stderr.contains("error:"), "stderr: {stderr}");
    let (success, _, _) = run_cli(&["nonsense"]);
    assert!(!success);
    let (success, _, _) = run_cli(&["mission", "--name", "pluto"]);
    assert!(!success);
}
