//! Validation against hand-computed reference values.
//!
//! Every `want` value below is derived by hand (the derivations are
//! reproduced in `docs/RESEARCH.md`), not captured from program
//! output, so a passing run is an independent check of the library.

use crate::error::Result;
use crate::mission::{circular_speed_mps, hohmann_leo_to_geo_mps, mission_budget};
use crate::optimize::{optimal_allocations, optimize_staging, payload_fraction_for_allocations};
use crate::rocket::{
    delta_v, initial_mass_for_delta_v, propellant_mass_fraction, required_mass_ratio,
};
use crate::stage::{
    equal_allocations, evaluate_vehicle, size_vehicle, stage_payload_fraction,
    stage_payload_ratio, StageMasses, StageSpec,
};

/// One validation check.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidationCheck {
    pub name: String,
    pub got: f64,
    pub want: f64,
    pub tolerance: f64,
    pub unit: &'static str,
    pub passed: bool,
}

fn approx(name: &str, got: f64, want: f64, tolerance: f64, unit: &'static str) -> ValidationCheck {
    ValidationCheck {
        name: name.to_string(),
        got,
        want,
        tolerance,
        unit,
        passed: (got - want).abs() <= tolerance,
    }
}

fn at_least(name: &str, got: f64, want: f64, unit: &'static str) -> ValidationCheck {
    ValidationCheck {
        name: name.to_string(),
        got,
        want,
        tolerance: 0.0,
        unit,
        passed: got >= want,
    }
}

/// Run all validation checks.
pub fn run_validation() -> Result<Vec<ValidationCheck>> {
    let mut checks = Vec::new();

    // Hand value: 300 * 9.80665 * ln(5) = 2941.995 * 1.6094379124341003.
    let hand_dv = 4734.95829119156;
    checks.push(approx(
        "rocket equation Isp=300 m0=1000 mf=200",
        delta_v(300.0, 1000.0, 200.0)?,
        hand_dv,
        1e-6,
        "m/s",
    ));
    checks.push(approx(
        "mass ratio round-trip for hand delta-v",
        required_mass_ratio(300.0, hand_dv)?,
        5.0,
        1e-9,
        "ratio",
    ));
    checks.push(approx(
        "sizing inverse mf=200 to hand delta-v",
        initial_mass_for_delta_v(200.0, 300.0, hand_dv)?,
        1000.0,
        1e-6,
        "kg",
    ));
    checks.push(approx(
        "propellant mass fraction 1000/200",
        propellant_mass_fraction(1000.0, 200.0)?,
        0.8,
        1e-12,
        "fraction",
    ));

    // Hand values at Isp=311 s, epsilon=0.08, dv=3000 m/s:
    // R = exp(3000 / 3052.06715) = 2.674196817288,
    // lambda = (1 - 0.08 R) / (R - 1), pi = lambda / (1 + lambda).
    let spec = StageSpec::new("Stage 1", 311.0, 0.08)?;
    checks.push(approx(
        "stage payload fraction Isp=311 eps=0.08 dv=3000",
        stage_payload_fraction(&spec, 3000.0)?,
        0.3195044069075996,
        1e-9,
        "fraction",
    ));
    checks.push(approx(
        "stage payload ratio lambda Isp=311 eps=0.08 dv=3000",
        stage_payload_ratio(&spec, 3000.0)?.unwrap_or(f64::NAN),
        0.46951723148663504,
        1e-9,
        "ratio",
    ));

    // Staging benefit at total dv=6000 m/s, same Isp/epsilon:
    // one stage pi = 0.065037125856; two equal stages pi^2 with the
    // dv=3000 value above gives 0.102083066033; ratio 1.569612197494.
    let one_stage = size_vehicle(1000.0, std::slice::from_ref(&spec), &[6000.0])?;
    let two_specs = vec![spec.clone(), StageSpec::new("Stage 2", 311.0, 0.08)?];
    let two_stage = size_vehicle(1000.0, &two_specs, &[3000.0, 3000.0])?;
    checks.push(approx(
        "staging benefit ratio two-stage/one-stage dv=6000",
        two_stage.payload_fraction / one_stage.payload_fraction,
        1.5696121974935107,
        1e-9,
        "ratio",
    ));

    // Equal Isp and epsilon: the optimum is the equal split.
    let optimal_equal = optimal_allocations(&two_specs, 6000.0)?;
    let max_diff = optimal_equal
        .iter()
        .zip(equal_allocations(2, 6000.0).iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);
    checks.push(approx(
        "equal Isp/epsilon optimum equals equal split",
        max_diff,
        0.0,
        1e-6,
        "m/s",
    ));

    // Mixed stages: optimum must beat or match the equal split and a
    // brute-force grid search (25 m/s steps).
    let mixed = vec![
        StageSpec::new("Stage 1", 311.0, 0.08)?,
        StageSpec::new("Stage 2", 348.0, 0.10)?,
    ];
    let optimized = optimize_staging(1000.0, &mixed, 9400.0)?;
    let equal_pf = optimized.equal_payload_fraction.unwrap_or(f64::NAN);
    checks.push(at_least(
        "optimum payload fraction >= equal split (mixed stages)",
        optimized.payload_fraction,
        equal_pf,
        "fraction",
    ));
    let mut grid_best = 0.0_f64;
    let mut dv1 = 0.0;
    while dv1 <= 9400.0 {
        if let Ok(pf) = payload_fraction_for_allocations(&mixed, &[dv1, 9400.0 - dv1]) {
            grid_best = grid_best.max(pf);
        }
        dv1 += 25.0;
    }
    checks.push(at_least(
        "optimum payload fraction >= grid search best (25 m/s steps)",
        optimized.payload_fraction,
        grid_best,
        "fraction",
    ));

    // Mass balance of a sized vehicle: gross = payload + stage masses.
    let design = size_vehicle(1000.0, &mixed, &optimized.allocations_mps)?;
    let stage_mass_sum: f64 = design.stages.iter().map(|s| s.stage_mass_kg).sum();
    checks.push(approx(
        "sized vehicle mass balance",
        design.gross_mass_kg - (design.payload_kg + stage_mass_sum),
        0.0,
        1e-6,
        "kg",
    ));

    // Explicit stack hand value: payload 100 kg, one stage ms=80 kg,
    // mp=920 kg, Isp=300 s: m0=1100, mf=180, dv = 2941.995*ln(1100/180).
    let evaluation = evaluate_vehicle(
        100.0,
        &[StageMasses {
            name: "Stage 1".to_string(),
            isp_s: 300.0,
            structural_mass_kg: 80.0,
            propellant_mass_kg: 920.0,
        }],
    )?;
    checks.push(approx(
        "explicit stack delta-v ms=80 mp=920 payload=100",
        evaluation.total_delta_v_mps,
        5325.330473887732,
        1e-6,
        "m/s",
    ));
    checks.push(approx(
        "explicit stack epsilon ms=80 mp=920",
        evaluation.stages[0].structural_coefficient,
        0.08,
        1e-12,
        "fraction",
    ));

    // Orbital hand values (vis-viva, mu=398600.4418 km^3/s^2):
    // circular speed at 300 km and the LEO300 -> GEO Hohmann total.
    checks.push(approx(
        "LEO 300 km circular speed",
        circular_speed_mps(300.0),
        7725.760232077136,
        1e-6,
        "m/s",
    ));
    let (_, _, hohmann_total) = hohmann_leo_to_geo_mps();
    checks.push(approx(
        "Hohmann LEO300 to GEO total delta-v",
        hohmann_total,
        3892.554386890899,
        1e-6,
        "m/s",
    ));
    let leo = mission_budget("leo")?;
    checks.push(approx(
        "LEO loss allowance (9400 - circular speed)",
        leo.loss_allowance_mps,
        1674.2397679228634,
        1e-6,
        "m/s",
    ));

    Ok(checks)
}
