use rocket_deltav_planner::error::PlannerError;
use rocket_deltav_planner::optimize::{
    optimal_allocations, optimize_staging, payload_fraction_for_allocations,
};
use rocket_deltav_planner::stage::{equal_allocations, StageSpec};

fn assert_close(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "got {got}, want {want}, tol {tol}"
    );
}

fn mixed_specs() -> Vec<StageSpec> {
    vec![
        StageSpec::new("Stage 1", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 348.0, 0.10).unwrap(),
    ]
}

#[test]
fn equal_isp_and_epsilon_give_equal_split() {
    let specs = vec![
        StageSpec::new("Stage 1", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 311.0, 0.08).unwrap(),
        StageSpec::new("Stage 3", 311.0, 0.08).unwrap(),
    ];
    let allocations = optimal_allocations(&specs, 9000.0).unwrap();
    for allocation in &allocations {
        assert_close(*allocation, 3000.0, 1e-6);
    }
}

#[test]
fn allocations_sum_to_total() {
    let allocations = optimal_allocations(&mixed_specs(), 9400.0).unwrap();
    assert_close(allocations.iter().sum(), 9400.0, 1e-6);
    assert!(allocations.iter().all(|a| *a >= 0.0));
}

#[test]
fn higher_isp_stage_gets_more_delta_v() {
    // Stage 2 has the better Isp, so the optimum loads it more
    // heavily than the equal split does.
    let allocations = optimal_allocations(&mixed_specs(), 9400.0).unwrap();
    assert!(allocations[1] > 4700.0);
    assert!(allocations[0] < 4700.0);
}

#[test]
fn optimum_beats_or_matches_equal_split() {
    let specs = mixed_specs();
    let result = optimize_staging(1000.0, &specs, 9400.0).unwrap();
    let equal_pf = result.equal_payload_fraction.unwrap();
    assert!(result.payload_fraction >= equal_pf);
    assert!(result.gross_mass_kg <= result.equal_gross_mass_kg.unwrap());
    assert!(result.improvement_fraction.unwrap() > 0.0);
    // Cross-check the reported payload fractions independently.
    assert_close(
        payload_fraction_for_allocations(&specs, &result.allocations_mps).unwrap(),
        result.payload_fraction,
        1e-9,
    );
    assert_close(
        payload_fraction_for_allocations(&specs, &equal_allocations(2, 9400.0)).unwrap(),
        equal_pf,
        1e-9,
    );
}

#[test]
fn optimum_beats_grid_search() {
    let specs = mixed_specs();
    let optimal = optimal_allocations(&specs, 9400.0).unwrap();
    let optimal_pf = payload_fraction_for_allocations(&specs, &optimal).unwrap();
    let mut grid_best = 0.0_f64;
    let mut dv1 = 0.0;
    while dv1 <= 9400.0 {
        if let Ok(pf) = payload_fraction_for_allocations(&specs, &[dv1, 9400.0 - dv1]) {
            grid_best = grid_best.max(pf);
        }
        dv1 += 10.0;
    }
    assert!(optimal_pf >= grid_best);
}

#[test]
fn three_stage_optimum_beats_equal_split() {
    let specs = vec![
        StageSpec::new("Stage 1", 300.0, 0.09).unwrap(),
        StageSpec::new("Stage 2", 320.0, 0.08).unwrap(),
        StageSpec::new("Stage 3", 450.0, 0.12).unwrap(),
    ];
    let result = optimize_staging(500.0, &specs, 9400.0).unwrap();
    assert!(result.payload_fraction >= result.equal_payload_fraction.unwrap());
    assert_close(result.allocations_mps.iter().sum(), 9400.0, 1e-6);
}

#[test]
fn single_stage_gets_everything() {
    let specs = vec![StageSpec::new("Only", 311.0, 0.08).unwrap()];
    assert_eq!(optimal_allocations(&specs, 5000.0).unwrap(), vec![5000.0]);
}

#[test]
fn infeasible_total_is_rejected() {
    // Combined zero-payload limit of the mixed pair is below 20000 m/s.
    let err = optimal_allocations(&mixed_specs(), 20_000.0).unwrap_err();
    assert!(matches!(err, PlannerError::Infeasible(_)));
}

#[test]
fn zero_epsilon_is_rejected_by_optimiser() {
    let specs = vec![
        StageSpec::new("Stage 1", 311.0, 0.0).unwrap(),
        StageSpec::new("Stage 2", 348.0, 0.10).unwrap(),
    ];
    assert!(optimal_allocations(&specs, 9400.0).is_err());
}

#[test]
fn equal_split_can_be_infeasible_while_optimum_works() {
    // Stage 2 (Isp 250, eps 0.20) caps at ~3946 m/s, so an equal
    // 4700/4700 split fails, but the optimum shifts work to stage 1.
    let specs = vec![
        StageSpec::new("Stage 1", 450.0, 0.08).unwrap(),
        StageSpec::new("Stage 2", 250.0, 0.20).unwrap(),
    ];
    let result = optimize_staging(1000.0, &specs, 9400.0).unwrap();
    assert!(result.equal_payload_fraction.is_none());
    assert!(result.allocations_mps[1] < 3946.0);
    assert_close(result.allocations_mps.iter().sum(), 9400.0, 1e-6);
}
