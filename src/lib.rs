//! rocket-deltav-planner: Tsiolkovsky rocket-equation and multistage
//! delta-v planning.
//!
//! The library is organised in layers:
//!
//! * [`rocket`] — the single-stage rocket equation and its inversions.
//! * [`stage`] — multistage bookkeeping with structural coefficient
//!   `epsilon` and payload ratio `lambda`: sizing a vehicle from a payload
//!   and per-stage delta-v allocations, and evaluating an explicit stack.
//! * [`optimize`] — the delta-v distribution between stages that maximises
//!   payload fraction (Lagrange condition solved by bisection).
//! * [`mission`] — reference delta-v budgets (LEO, GTO, GEO, TLI, Mars
//!   transfer) with ideal and loss components kept separate.
//! * [`sensitivity`] — sweeps over specific impulse, structural
//!   coefficient, and payload.
//! * [`batch`] — CSV scenario processing.
//! * [`validate`] — checks against hand-computed reference values.
//! * [`report`] — plain-text formatting shared by the CLI.
//! * [`cli`] — the command-line interface used by the binary.
//!
//! All quantities are SI: masses in kg, velocities and delta-v in m/s,
//! specific impulse in seconds. The ideal rocket equation neglects
//! gravity, drag, and steering losses; mission budgets add those as an
//! explicit, separately reported allowance.

pub mod batch;
pub mod cli;
pub mod constants;
pub mod error;
pub mod mission;
pub mod optimize;
pub mod report;
pub mod rocket;
pub mod sensitivity;
pub mod stage;
pub mod validate;

pub use error::{PlannerError, Result};
