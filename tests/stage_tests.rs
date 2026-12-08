use rocket_deltav_planner::error::PlannerError;
use rocket_deltav_planner::stage::{
    equal_allocations, evaluate_vehicle, size_vehicle, stage_payload_fraction,
    stage_payload_ratio, StageMasses, StageSpec,
};

fn assert_close(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "got {got}, want {want}, tol {tol}"
    );
}

fn spec(isp: f64, epsilon: f64) -> StageSpec {
    StageSpec::new("Stage", isp, epsilon).unwrap()
}

#[test]
fn stage_payload_fraction_hand_value() {
    // R = exp(3000/3052.06715) = 2.674196817288
    // pi = (1 - 0.08 R) / (R * 0.92) = 0.3195044069075996
    assert_close(
        stage_payload_fraction(&spec(311.0, 0.08), 3000.0).unwrap(),
        0.3195044069075996,
        1e-9,
    );
}

#[test]
fn stage_payload_ratio_hand_value() {
    // lambda = (1 - 0.08 R) / (R - 1) = 0.46951723148663504
    let lambda = stage_payload_ratio(&spec(311.0, 0.08), 3000.0)
        .unwrap()
        .unwrap();
    assert_close(lambda, 0.46951723148663504, 1e-9);
    assert_close(lambda / (1.0 + lambda), 0.3195044069075996, 1e-9);
}

#[test]
fn zero_delta_v_stage_has_unit_payload_fraction() {
    assert_close(stage_payload_fraction(&spec(311.0, 0.08), 0.0).unwrap(), 1.0, 1e-12);
    assert!(stage_payload_ratio(&spec(311.0, 0.08), 0.0).unwrap().is_none());
}

#[test]
fn max_delta_v_matches_structural_limit() {
    // c * ln(1/0.08) = 3052.06715 * 2.5257286443082556
    assert_close(spec(311.0, 0.08).max_delta_v_mps(), 7703.139347818427, 1e-6);
    assert!(spec(311.0, 0.0).max_delta_v_mps().is_infinite());
}

#[test]
fn infeasible_stage_delta_v_is_rejected() {
    let err = stage_payload_fraction(&spec(311.0, 0.08), 8000.0).unwrap_err();
    assert!(matches!(err, PlannerError::Infeasible(_)));
    let err = size_vehicle(1000.0, &[spec(311.0, 0.08)], &[8000.0]).unwrap_err();
    assert!(matches!(err, PlannerError::Infeasible(_)));
}

#[test]
fn sized_vehicle_mass_balance_and_ratios() {
    let specs = vec![
        StageSpec::new("Stage 1", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 348.0, 0.10).unwrap(),
    ];
    let design = size_vehicle(1000.0, &specs, &[4500.0, 4900.0]).unwrap();
    assert_close(design.total_delta_v_mps, 9400.0, 1e-12);
    let stage_mass_sum: f64 = design.stages.iter().map(|s| s.stage_mass_kg).sum();
    assert_close(design.gross_mass_kg, 1000.0 + stage_mass_sum, 1e-6);
    assert_close(design.payload_fraction, 1000.0 / design.gross_mass_kg, 1e-12);
    // Product of stage payload fractions equals vehicle payload fraction.
    let product: f64 = design.stages.iter().map(|s| s.payload_fraction).product();
    assert_close(product, design.payload_fraction, 1e-9);
    // Firing order: stage 1 initial mass is the gross mass.
    assert_close(design.stages[0].initial_mass_kg, design.gross_mass_kg, 1e-9);
    assert_close(design.stages[1].payload_above_kg, 1000.0, 1e-12);
    for stage in &design.stages {
        assert_close(
            stage.structural_mass_kg,
            stage.structural_coefficient * stage.stage_mass_kg,
            1e-6,
        );
        assert_close(
            stage.initial_mass_kg - stage.final_mass_kg,
            stage.propellant_mass_kg,
            1e-6,
        );
    }
}

#[test]
fn staging_beats_single_stage_for_same_payload() {
    // Same Isp/epsilon, total dv 6000 m/s: hand values
    // one stage pi = 0.065037125856, two stages pi = 0.102083066033.
    let one = size_vehicle(1000.0, &[spec(311.0, 0.08)], &[6000.0]).unwrap();
    let two = size_vehicle(
        1000.0,
        &[spec(311.0, 0.08), spec(311.0, 0.08)],
        &[3000.0, 3000.0],
    )
    .unwrap();
    assert_close(one.payload_fraction, 0.065037125856, 1e-9);
    assert_close(two.payload_fraction, 0.102083066033, 1e-9);
    assert!(two.payload_fraction > one.payload_fraction);
    assert!(two.gross_mass_kg < one.gross_mass_kg);
}

#[test]
fn more_stages_help_at_leo_delta_v() {
    let specs2 = vec![spec(311.0, 0.08), spec(311.0, 0.08)];
    let specs3 = vec![spec(311.0, 0.08), spec(311.0, 0.08), spec(311.0, 0.08)];
    let two = size_vehicle(1000.0, &specs2, &equal_allocations(2, 9400.0)).unwrap();
    let three = size_vehicle(1000.0, &specs3, &equal_allocations(3, 9400.0)).unwrap();
    assert!(three.payload_fraction > two.payload_fraction);
}

#[test]
fn explicit_stack_evaluation_hand_value() {
    // payload 100, ms 80, mp 920, Isp 300: m0 1100, mf 180.
    let evaluation = evaluate_vehicle(
        100.0,
        &[StageMasses {
            name: "Stage 1".to_string(),
            isp_s: 300.0,
            structural_mass_kg: 80.0,
            propellant_mass_kg: 920.0,
        }],
    )
    .unwrap();
    assert_close(evaluation.total_delta_v_mps, 5325.330473887732, 1e-6);
    assert_close(evaluation.gross_mass_kg, 1100.0, 1e-12);
    assert_close(evaluation.stages[0].structural_coefficient, 0.08, 1e-12);
    assert_close(evaluation.stages[0].payload_ratio_lambda, 0.1, 1e-12);
}

#[test]
fn sized_then_evaluated_round_trip() {
    let specs = vec![
        StageSpec::new("Stage 1", 300.0, 0.09).unwrap(),
        StageSpec::new("Stage 2", 450.0, 0.12).unwrap(),
    ];
    let design = size_vehicle(500.0, &specs, &[4000.0, 5400.0]).unwrap();
    let masses: Vec<StageMasses> = design
        .stages
        .iter()
        .map(|s| StageMasses {
            name: s.name.clone(),
            isp_s: s.isp_s,
            structural_mass_kg: s.structural_mass_kg,
            propellant_mass_kg: s.propellant_mass_kg,
        })
        .collect();
    let evaluation = evaluate_vehicle(500.0, &masses).unwrap();
    assert_close(evaluation.total_delta_v_mps, 9400.0, 1e-6);
    assert_close(evaluation.gross_mass_kg, design.gross_mass_kg, 1e-6);
}

#[test]
fn zero_delta_v_stage_is_zero_size() {
    let specs = vec![spec(311.0, 0.08), spec(348.0, 0.10)];
    let design = size_vehicle(1000.0, &specs, &[6000.0, 0.0]).unwrap();
    assert_close(design.stages[1].stage_mass_kg, 0.0, 1e-12);
    assert_close(design.stages[1].payload_fraction, 1.0, 1e-12);
    assert!(design.stages[1].payload_ratio_lambda.is_none());
}

#[test]
fn invalid_stage_inputs_are_rejected() {
    assert!(StageSpec::new("Bad", 311.0, 1.0).is_err());
    assert!(StageSpec::new("Bad", 311.0, -0.1).is_err());
    assert!(StageSpec::new("Bad", 0.0, 0.08).is_err());
    assert!(size_vehicle(1000.0, &[], &[]).is_err());
    assert!(size_vehicle(1000.0, &[spec(311.0, 0.08)], &[1000.0, 2000.0]).is_err());
    assert!(size_vehicle(-1.0, &[spec(311.0, 0.08)], &[1000.0]).is_err());
    assert!(evaluate_vehicle(100.0, &[]).is_err());
}
