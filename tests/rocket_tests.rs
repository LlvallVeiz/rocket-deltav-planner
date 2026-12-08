use rocket_deltav_planner::rocket::{
    delta_v, evaluate_single_stage, exhaust_velocity, final_mass_for_delta_v,
    initial_mass_for_delta_v, mass_ratio, payload_fraction, propellant_mass,
    propellant_mass_fraction, required_mass_ratio, size_single_stage,
};

fn assert_close(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "got {got}, want {want}, tol {tol}"
    );
}

#[test]
fn exhaust_velocity_uses_standard_gravity() {
    assert_close(exhaust_velocity(300.0).unwrap(), 2941.995, 1e-9);
    assert_close(exhaust_velocity(1.0).unwrap(), 9.80665, 1e-12);
}

#[test]
fn hand_computed_delta_v() {
    // 300 * 9.80665 * ln(5) = 2941.995 * 1.6094379124341003
    assert_close(
        delta_v(300.0, 1000.0, 200.0).unwrap(),
        4734.95829119156,
        1e-6,
    );
}

#[test]
fn delta_v_scales_linearly_with_isp() {
    let dv300 = delta_v(300.0, 1000.0, 200.0).unwrap();
    let dv450 = delta_v(450.0, 1000.0, 200.0).unwrap();
    assert_close(dv450 / dv300, 1.5, 1e-12);
}

#[test]
fn mass_ratio_and_fractions() {
    assert_close(mass_ratio(1000.0, 200.0).unwrap(), 5.0, 1e-12);
    assert_close(propellant_mass(1000.0, 200.0).unwrap(), 800.0, 1e-12);
    assert_close(
        propellant_mass_fraction(1000.0, 200.0).unwrap(),
        0.8,
        1e-12,
    );
    assert_close(payload_fraction(50.0, 1000.0).unwrap(), 0.05, 1e-12);
}

#[test]
fn required_mass_ratio_round_trip() {
    let dv = delta_v(311.0, 5000.0, 900.0).unwrap();
    assert_close(required_mass_ratio(311.0, dv).unwrap(), 5000.0 / 900.0, 1e-9);
    assert_close(required_mass_ratio(300.0, 4734.95829119156).unwrap(), 5.0, 1e-9);
}

#[test]
fn sizing_inversions_are_consistent() {
    let initial = initial_mass_for_delta_v(200.0, 300.0, 4734.95829119156).unwrap();
    assert_close(initial, 1000.0, 1e-6);
    let final_mass = final_mass_for_delta_v(1000.0, 300.0, 4734.95829119156).unwrap();
    assert_close(final_mass, 200.0, 1e-6);
    let sized = size_single_stage(200.0, 300.0, 4734.95829119156, Some(50.0)).unwrap();
    assert_close(sized.delta_v_mps, 4734.95829119156, 1e-6);
    assert_close(sized.payload_fraction.unwrap(), 0.05, 1e-9);
}

#[test]
fn evaluate_single_stage_reports_all_quantities() {
    let result = evaluate_single_stage(300.0, 1000.0, 200.0, None).unwrap();
    assert_close(result.exhaust_velocity_mps, 2941.995, 1e-9);
    assert_close(result.propellant_mass_kg, 800.0, 1e-12);
    assert_close(result.mass_ratio, 5.0, 1e-12);
    assert!(result.payload_fraction.is_none());
}

#[test]
fn zero_delta_v_needs_no_propellant() {
    assert_close(delta_v(300.0, 500.0, 500.0).unwrap(), 0.0, 1e-12);
    assert_close(required_mass_ratio(300.0, 0.0).unwrap(), 1.0, 1e-12);
}

#[test]
fn invalid_inputs_are_rejected() {
    assert!(delta_v(0.0, 1000.0, 200.0).is_err());
    assert!(delta_v(-300.0, 1000.0, 200.0).is_err());
    assert!(delta_v(300.0, 200.0, 1000.0).is_err());
    assert!(delta_v(300.0, 1000.0, 0.0).is_err());
    assert!(delta_v(f64::NAN, 1000.0, 200.0).is_err());
    assert!(required_mass_ratio(300.0, -1.0).is_err());
    assert!(payload_fraction(2000.0, 1000.0).is_err());
}
