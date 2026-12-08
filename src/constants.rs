//! Physical constants used by the planner.
//!
//! Sources for every value are listed in `docs/RESEARCH.md`.

/// Standard gravity g0 in m/s^2. Specific impulse in seconds is defined
/// through `c = Isp * g0`, where `c` is the effective exhaust velocity.
pub const G0_MPS2: f64 = 9.80665;

/// Earth standard gravitational parameter mu = GM in km^3/s^2.
pub const EARTH_MU_KM3_S2: f64 = 398600.4418;

/// Earth equatorial radius in km, used to turn altitudes into radii.
pub const EARTH_RADIUS_KM: f64 = 6_378.137;

/// Geostationary orbit radius in km (semi-major axis of a GEO).
pub const GEO_RADIUS_KM: f64 = 42_164.0;

/// Reference low Earth orbit altitude in km for mission budgets.
pub const LEO_REFERENCE_ALT_KM: f64 = 300.0;
