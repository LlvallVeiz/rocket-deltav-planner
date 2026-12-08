//! Reference mission delta-v budgets.
//!
//! A budget separates the *ideal* delta-v (orbital mechanics: circular
//! speeds and impulsive transfer burns) from an explicit *loss
//! allowance* for gravity, drag, and steering losses during ascent.
//! The surface-to-LEO total is anchored to the widely used planning
//! value of about 9.4 km/s; the loss allowance is whatever remains
//! after subtracting the computed 300 km circular speed, and it falls
//! inside the commonly cited 1.5-2.0 km/s range (see
//! `docs/RESEARCH.md`). Transfer increments beyond LEO are ideal
//! impulsive values: the LEO-to-GEO figure is computed here with the
//! vis-viva equation, while TLI and Mars-transfer increments are
//! reference values for impulsive, coplanar, minimum-energy
//! transfers. Plane changes are excluded everywhere.

use crate::constants::{EARTH_MU_KM3_S2, EARTH_RADIUS_KM, GEO_RADIUS_KM, LEO_REFERENCE_ALT_KM};
use crate::error::{PlannerError, Result};

/// Surface-to-LEO planning total in m/s (reference value, incl. losses).
pub const LEO_TOTAL_DV_MPS: f64 = 9_400.0;
/// LEO to trans-lunar injection, impulsive reference increment in m/s.
pub const TLI_DV_MPS: f64 = 3_200.0;
/// LEO to Mars transfer (minimum-energy Hohmann), reference increment.
pub const MARS_TRANSFER_DV_MPS: f64 = 3_600.0;

/// Circular-orbit speed in m/s at `altitude_km` above Earth's surface.
pub fn circular_speed_mps(altitude_km: f64) -> f64 {
    let r = EARTH_RADIUS_KM + altitude_km;
    (EARTH_MU_KM3_S2 / r).sqrt() * 1_000.0
}

/// Hohmann transfer burns from the 300 km reference LEO to GEO.
/// Returns `(dv1, dv2, total)` in m/s; `dv1` alone is the GTO
/// insertion burn.
pub fn hohmann_leo_to_geo_mps() -> (f64, f64, f64) {
    let r1 = EARTH_RADIUS_KM + LEO_REFERENCE_ALT_KM;
    let r2 = GEO_RADIUS_KM;
    let a = 0.5 * (r1 + r2);
    let v_circ1 = (EARTH_MU_KM3_S2 / r1).sqrt();
    let v_trans1 = (EARTH_MU_KM3_S2 * (2.0 / r1 - 1.0 / a)).sqrt();
    let v_trans2 = (EARTH_MU_KM3_S2 * (2.0 / r2 - 1.0 / a)).sqrt();
    let v_circ2 = (EARTH_MU_KM3_S2 / r2).sqrt();
    let dv1 = (v_trans1 - v_circ1) * 1_000.0;
    let dv2 = (v_circ2 - v_trans2) * 1_000.0;
    (dv1, dv2, dv1 + dv2)
}

/// One named component of a mission budget.
#[derive(Debug, Clone, PartialEq)]
pub struct BudgetComponent {
    pub label: &'static str,
    pub delta_v_mps: f64,
}

/// A reference mission budget with ideal and loss parts separated.
#[derive(Debug, Clone, PartialEq)]
pub struct MissionBudget {
    pub key: &'static str,
    pub name: &'static str,
    pub from: &'static str,
    pub to: &'static str,
    /// Ideal (orbital-mechanics) part: speeds and impulsive burns.
    pub ideal_dv_mps: f64,
    /// Explicit gravity/drag/steering loss allowance for ascent.
    pub loss_allowance_mps: f64,
    /// Total propulsive delta-v the vehicle must provide.
    pub total_dv_mps: f64,
    pub components: Vec<BudgetComponent>,
    pub notes: &'static str,
}

fn leo_components() -> (f64, f64) {
    let orbital = circular_speed_mps(LEO_REFERENCE_ALT_KM);
    let losses = LEO_TOTAL_DV_MPS - orbital;
    (orbital, losses)
}

/// Look up a mission budget by key: `leo`, `gto`, `geo`, `tli`, `mars`.
pub fn mission_budget(key: &str) -> Result<MissionBudget> {
    let (orbital, losses) = leo_components();
    let (dv1, dv2, hohmann_total) = hohmann_leo_to_geo_mps();
    let leo_component = BudgetComponent {
        label: "surface to LEO (incl. losses)",
        delta_v_mps: LEO_TOTAL_DV_MPS,
    };
    match key.to_ascii_lowercase().as_str() {
        "leo" => Ok(MissionBudget {
            key: "leo",
            name: "Low Earth orbit",
            from: "Earth surface",
            to: "LEO (300 km reference)",
            ideal_dv_mps: orbital,
            loss_allowance_mps: losses,
            total_dv_mps: LEO_TOTAL_DV_MPS,
            components: vec![
                BudgetComponent {
                    label: "LEO circular speed (300 km)",
                    delta_v_mps: orbital,
                },
                BudgetComponent {
                    label: "gravity + drag + steering losses (allowance)",
                    delta_v_mps: losses,
                },
            ],
            notes: "Total is the standard ~9.4 km/s planning value; the loss allowance is the remainder after the computed circular speed and lies in the commonly cited 1.5-2.0 km/s band. The split between gravity, drag, and steering losses is not modelled.",
        }),
        "gto" => Ok(MissionBudget {
            key: "gto",
            name: "Geostationary transfer orbit",
            from: "Earth surface",
            to: "GTO (apogee at GEO radius)",
            ideal_dv_mps: orbital + dv1,
            loss_allowance_mps: losses,
            total_dv_mps: LEO_TOTAL_DV_MPS + dv1,
            components: vec![
                leo_component,
                BudgetComponent {
                    label: "LEO to GTO insertion burn (Hohmann dv1)",
                    delta_v_mps: dv1,
                },
            ],
            notes: "GTO insertion is the first Hohmann burn only; the apogee circularisation burn is performed by the payload and is counted in the geo budget, not here. Coplanar equatorial geometry; plane change excluded.",
        }),
        "geo" => Ok(MissionBudget {
            key: "geo",
            name: "Geostationary orbit",
            from: "Earth surface",
            to: "GEO",
            ideal_dv_mps: orbital + hohmann_total,
            loss_allowance_mps: losses,
            total_dv_mps: LEO_TOTAL_DV_MPS + hohmann_total,
            components: vec![
                leo_component,
                BudgetComponent {
                    label: "LEO to GTO insertion burn (Hohmann dv1)",
                    delta_v_mps: dv1,
                },
                BudgetComponent {
                    label: "apogee circularisation burn (Hohmann dv2)",
                    delta_v_mps: dv2,
                },
            ],
            notes: "Computed LEO-to-GEO total matches the equatorial reference value of about 3.9 km/s. Launches to inclined parking orbits pay an additional plane-change cost that is excluded here.",
        }),
        "tli" => Ok(MissionBudget {
            key: "tli",
            name: "Trans-lunar injection",
            from: "Earth surface",
            to: "trans-lunar trajectory",
            ideal_dv_mps: orbital + TLI_DV_MPS,
            loss_allowance_mps: losses,
            total_dv_mps: LEO_TOTAL_DV_MPS + TLI_DV_MPS,
            components: vec![
                leo_component,
                BudgetComponent {
                    label: "LEO to trans-lunar injection",
                    delta_v_mps: TLI_DV_MPS,
                },
            ],
            notes: "Reference impulsive increment from LEO. Lunar orbit insertion, descent, and return are separate budget items and are not included.",
        }),
        "mars" => Ok(MissionBudget {
            key: "mars",
            name: "Mars transfer orbit",
            from: "Earth surface",
            to: "Mars transfer trajectory",
            ideal_dv_mps: orbital + MARS_TRANSFER_DV_MPS,
            loss_allowance_mps: losses,
            total_dv_mps: LEO_TOTAL_DV_MPS + MARS_TRANSFER_DV_MPS,
            components: vec![
                leo_component,
                BudgetComponent {
                    label: "LEO to Mars transfer (Hohmann)",
                    delta_v_mps: MARS_TRANSFER_DV_MPS,
                },
            ],
            notes: "Minimum-energy Hohmann approximation from LEO (about 8.5 months transit). Real launch windows and non-minimal trajectories typically cost more; Mars capture and landing are not included.",
        }),
        other => Err(PlannerError::InvalidInput(format!(
            "unknown mission '{other}'; expected one of: leo, gto, geo, tli, mars"
        ))),
    }
}

/// All reference mission budgets, in display order.
pub fn all_missions() -> Vec<MissionBudget> {
    ["leo", "gto", "geo", "tli", "mars"]
        .iter()
        .filter_map(|key| mission_budget(key).ok())
        .collect()
}
