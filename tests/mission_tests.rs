use rocket_deltav_planner::mission::{
    all_missions, circular_speed_mps, hohmann_leo_to_geo_mps, mission_budget,
};

fn assert_close(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "got {got}, want {want}, tol {tol}"
    );
}

#[test]
fn leo_circular_speed_hand_value() {
    // sqrt(398600.4418 / 6678.137) km/s
    assert_close(circular_speed_mps(300.0), 7725.760232077136, 1e-6);
}

#[test]
fn hohmann_leo_to_geo_hand_values() {
    let (dv1, dv2, total) = hohmann_leo_to_geo_mps();
    assert_close(dv1, 2425.7299089463063, 1e-6);
    assert_close(dv2, 1466.8244779445922, 1e-6);
    assert_close(total, 3892.554386890899, 1e-6);
}

#[test]
fn leo_budget_anchors_to_reference_total() {
    let leo = mission_budget("leo").unwrap();
    assert_close(leo.total_dv_mps, 9400.0, 1e-9);
    assert_close(leo.ideal_dv_mps, 7725.760232077136, 1e-6);
    // Loss allowance inside the commonly cited 1.5-2.0 km/s band.
    assert!(leo.loss_allowance_mps >= 1500.0 && leo.loss_allowance_mps <= 2000.0);
    assert_close(leo.ideal_dv_mps + leo.loss_allowance_mps, leo.total_dv_mps, 1e-9);
    let component_sum: f64 = leo.components.iter().map(|c| c.delta_v_mps).sum();
    assert_close(component_sum, leo.total_dv_mps, 1e-9);
}

#[test]
fn gto_budget_is_leo_plus_insertion_burn() {
    let gto = mission_budget("gto").unwrap();
    let (dv1, _, _) = hohmann_leo_to_geo_mps();
    assert_close(gto.total_dv_mps, 9400.0 + dv1, 1e-9);
    assert_close(gto.ideal_dv_mps + gto.loss_allowance_mps, gto.total_dv_mps, 1e-9);
}

#[test]
fn geo_budget_adds_both_hohmann_burns() {
    let geo = mission_budget("geo").unwrap();
    let (_, _, total) = hohmann_leo_to_geo_mps();
    assert_close(geo.total_dv_mps, 9400.0 + total, 1e-9);
    // LEO-to-GEO increment matches the ~3.9 km/s equatorial reference.
    assert_close(geo.total_dv_mps - 9400.0, 3900.0, 10.0);
}

#[test]
fn tli_and_mars_reference_increments() {
    let tli = mission_budget("tli").unwrap();
    assert_close(tli.total_dv_mps, 9400.0 + 3200.0, 1e-9);
    let mars = mission_budget("mars").unwrap();
    assert_close(mars.total_dv_mps, 9400.0 + 3600.0, 1e-9);
}

#[test]
fn all_missions_are_consistent() {
    let missions = all_missions();
    assert_eq!(missions.len(), 5);
    for mission in &missions {
        assert_close(
            mission.ideal_dv_mps + mission.loss_allowance_mps,
            mission.total_dv_mps,
            1e-9,
        );
        assert!(mission.total_dv_mps > 9400.0 || mission.key == "leo");
    }
    // Ordering by cost: leo < gto < tli < mars < geo is not required,
    // but every beyond-LEO mission must exceed the LEO budget.
    let leo_total = missions[0].total_dv_mps;
    assert!(missions[1..].iter().all(|m| m.total_dv_mps > leo_total));
}

#[test]
fn unknown_mission_is_rejected() {
    assert!(mission_budget("pluto").is_err());
    assert!(mission_budget("").is_err());
    assert!(mission_budget("LEO").is_ok());
}
