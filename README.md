# rocket-deltav-planner

A Tsiolkovsky rocket-equation and multistage delta-v planner in Rust
(standard library only, no external dependencies): single-stage
evaluation and sizing, multistage vehicle sizing with structural
coefficient `epsilon` and payload ratio `lambda`, optimal delta-v
distribution between stages, reference mission budgets (LEO, GTO,
GEO, trans-lunar injection, Mars transfer), sensitivity sweeps, CSV
batch scenarios, and validation against hand-computed values.

All quantities are SI: masses in kg, delta-v in m/s, specific
impulse in seconds.

## Background

A rocket burning from initial mass `m0` to final mass `mf` with
effective exhaust velocity `c = Isp * g0` gains, in the absence of
gravity and drag,

```text
delta-v = Isp * g0 * ln(m0 / mf)
```

The logarithm makes orbit expensive: delta-v grows only
logarithmically with mass ratio, so propellant dominates the
vehicle. A single stage also has a hard ceiling,
`delta-v < c * ln(1 / epsilon)`, set by its structural coefficient
`epsilon = ms / (ms + mp)` — at Isp 311 s and epsilon 0.08 the
ceiling is 7703 m/s, below the ~9400 m/s needed for LEO. Staging
escapes the ceiling by dropping burnt-out structure; the total
delta-v is the sum of the stage contributions and the payload
fraction is the product of the stage payload fractions. For a
fixed total delta-v, the payload fraction is maximised when
`c_i * (1 - epsilon_i * R_i)` is equal across stages (the Lagrange
condition), which reduces to an equal delta-v split when all
stages share the same Isp and epsilon.

Mission budgets keep ideal orbital-mechanics delta-v and ascent
losses separate: the LEO total is the standard ~9.4 km/s planning
value (computed 300 km circular speed 7725.760 m/s plus an explicit
1674.240 m/s gravity/drag/steering loss allowance), and transfers
beyond LEO use impulsive Hohmann/reference increments.

The full theory, constants, hand calculations, and checked sources
are in [docs/RESEARCH.md](docs/RESEARCH.md).

## Project structure

```text
src/rocket.rs       rocket equation and its inversions
src/stage.rs        epsilon/lambda/pi staging: sizing + explicit-stack evaluation
src/optimize.rs     optimal delta-v distribution (Lagrange condition, bisection)
src/mission.rs      LEO/GTO/GEO/TLI/Mars reference budgets, Hohmann burns
src/sensitivity.rs  Isp / epsilon / payload sweeps
src/batch.rs        CSV scenario processing
src/validate.rs     checks against hand-computed reference values
src/report.rs       plain-text output formatting
src/cli.rs          subcommands: deltav, stage, optimize, mission, sensitivity, validate, batch
src/constants.rs    g0, Earth mu, radii
src/error.rs        shared error type
tests/              integration tests (rocket, stage, optimize, mission, batch, CLI)
examples/           scenario inputs + output/ with real run outputs
docs/RESEARCH.md    theory, constants, hand calculations, references
```

## Build and run

Requires a stable Rust toolchain; no external dependencies, so the
build works offline.

```sh
cargo build --release
cargo test
cargo clippy --all-targets
```

The binary is `target/release/rocket-deltav-planner` (or use
`cargo run --release -- <subcommand> ...`).

## Examples

All outputs below are real program output, saved under
`examples/output/`.

### Single stage: the hand-check example

```sh
rocket-deltav-planner deltav --isp 300 --m0 1000 --mf 200
```

```text
isp_s = 300.000
exhaust_velocity_mps = 2941.995
initial_mass_kg = 1000.000
final_mass_kg = 200.000
propellant_mass_kg = 800.000
mass_ratio = 5.000000
propellant_mass_fraction = 0.800000
delta_v_mps = 4734.958
delta_v_km_s = 4.734958
```

`300 * 9.80665 * ln(5) = 4734.958 m/s`. Sizing runs the equation
backwards: `deltav --isp 300 --mf 200 --dv 4734.95829119156`
returns `initial_mass_kg = 1000.000`.

### Two-stage kerosene launcher to LEO

```sh
rocket-deltav-planner stage --payload 1000 --dv 9400 --stages 311:0.08,311:0.08 --strategy optimal
```

```text
strategy = optimal
payload_kg = 1000.000
total_delta_v_mps = 9400.000
gross_mass_kg = 47027.836
payload_fraction = 0.021264
Stage 1: isp_s=311.0 epsilon=0.0800 dv_mps=4700.000 mass_ratio=4.669492 lambda=0.170716 pi=0.145822 payload_above_kg=6857.684 structural_kg=3213.612 propellant_kg=36956.539 initial_kg=47027.836 final_kg=10071.297
Stage 2: isp_s=311.0 epsilon=0.0800 dv_mps=4700.000 mass_ratio=4.669492 lambda=0.170716 pi=0.145822 payload_above_kg=1000.000 structural_kg=468.615 propellant_kg=5389.070 initial_kg=6857.684 final_kg=1468.615
```

Equal Isp and epsilon make the optimal split the equal split
(4700 m/s per stage), as the Lagrange condition requires. A 1000 kg
payload needs a 47.0 t vehicle: a 2.13% payload fraction.

### Optimal distribution with a vacuum upper stage

```sh
rocket-deltav-planner optimize --payload 1000 --dv 9400 --stages 311:0.08,348:0.10
```

```text
total_delta_v_mps = 9400.000
method = Lagrange condition c_i*(1-epsilon_i*R_i)=k, bisection on k
Stage 1: isp_s=311.0 epsilon=0.0800 optimal_dv_mps=4505.893
Stage 2: isp_s=348.0 epsilon=0.1000 optimal_dv_mps=4894.107
optimal_payload_fraction = 0.024765
optimal_gross_mass_kg = 40380.064
Stage 1: equal_dv_mps=4700.000
Stage 2: equal_dv_mps=4700.000
equal_payload_fraction = 0.024674
equal_gross_mass_kg = 40529.193
improvement_percent = 0.3693
```

The optimiser loads the higher-Isp stage with 4894.107 m/s instead
of 4700 m/s, lifting the payload fraction from 0.024674 to 0.024765
(gross mass 40529.193 kg down to 40380.064 kg).

### Mission budgets: LEO and GTO

```sh
rocket-deltav-planner mission --name leo --payload 1000 --stages 311:0.08,348:0.10
rocket-deltav-planner mission --name gto --payload 1000 --stages 311:0.08,348:0.10
```

LEO (excerpt):

```text
component: LEO circular speed (300 km) = 7725.760 m/s
component: gravity + drag + steering losses (allowance) = 1674.240 m/s
ideal_dv_mps = 7725.760
loss_allowance_mps = 1674.240
total_dv_mps = 9400.000
```

GTO adds the computed Hohmann insertion burn of 2425.730 m/s for a
total of 11825.730 m/s; the same 1000 kg payload then needs a
168084.285 kg vehicle (payload fraction 0.005949) instead of
40380.064 kg — the exponential cost of the extra 2.43 km/s. GEO,
TLI, and Mars budgets are available with `--name geo|tli|mars`, or
all five with `--name all`.

### Sensitivity: Isp sweep

```sh
rocket-deltav-planner sensitivity --parameter isp --values 260,280,300,311,330,350 --payload 1000 --dv 9400 --stages 311:0.08,348:0.10
```

```text
isp_s,gross_mass_kg,payload_fraction
260.000000,174690.814,0.005724
280.000000,99720.556,0.010028
300.000000,64904.314,0.015407
311.000000,53235.879,0.018784
330.000000,39609.032,0.025247
350.000000,30474.609,0.032814
```

The sweep sets both stages to the swept Isp (epsilons unchanged)
and re-optimises the staging: raising Isp from 260 s to 350 s cuts
the gross mass from 174690.814 kg to 30474.609 kg. `--parameter
epsilon` and `--parameter payload` sweep the other two variables,
and `--m0/--mf` switches to a single-stage delta-v sweep.

### Batch scenarios

```sh
rocket-deltav-planner batch --in examples/scenarios.csv --out examples/output/batch-results.csv
```

```text
name,mode,total_delta_v_mps,gross_mass_kg,propellant_mass_kg,payload_fraction
hand-check,single,4734.958,1000.000,800.000,0.050000
kerosene-single,single,5229.909,5000.000,4100.000,0.020000
two-stage-kerosene,staged,9400.000,47027.836,42345.609,0.021264
two-stage-mixed,staged,9400.000,40380.064,36119.539,0.024765
two-stage-mixed-equal,staged,9400.000,40529.193,36268.656,0.024674
three-stage,staged,9400.000,11144.412,9665.490,0.044866
falcon9-like,staged,9400.000,522744.698,475646.655,0.028695
gto-two-stage,staged,11825.730,168084.296,153483.961,0.005949
```

The three-stage row (500 kg payload, hydrogen upper stage) reaches
a 4.49% payload fraction at 11144.412 kg gross mass. The
`falcon9-like` row is a public-data approximation with assumed
structural coefficients — see `examples/falcon9-like.txt` for its
assumptions and limits.

### Validation

```sh
rocket-deltav-planner validate
```

```text
PASS rocket equation Isp=300 m0=1000 mf=200                     got=4734.958291 want=4734.958291 tol=1.0e-6 m/s
PASS mass ratio round-trip for hand delta-v                     got=5.000000 want=5.000000 tol=1.0e-9 ratio
PASS sizing inverse mf=200 to hand delta-v                      got=1000.000000 want=1000.000000 tol=1.0e-6 kg
PASS propellant mass fraction 1000/200                          got=0.800000 want=0.800000 tol=1.0e-12 fraction
PASS stage payload fraction Isp=311 eps=0.08 dv=3000            got=0.319504 want=0.319504 tol=1.0e-9 fraction
PASS stage payload ratio lambda Isp=311 eps=0.08 dv=3000        got=0.469517 want=0.469517 tol=1.0e-9 ratio
PASS staging benefit ratio two-stage/one-stage dv=6000          got=1.569612 want=1.569612 tol=1.0e-9 ratio
PASS equal Isp/epsilon optimum equals equal split               got=0.000000 want=0.000000 tol=1.0e-6 m/s
PASS optimum payload fraction >= equal split (mixed stages)     got=0.024765 want=0.024674 tol=0.0e0 fraction
PASS optimum payload fraction >= grid search best (25 m/s steps) got=0.024765 want=0.024765 tol=0.0e0 fraction
PASS sized vehicle mass balance                                 got=0.000000 want=0.000000 tol=1.0e-6 kg
PASS explicit stack delta-v ms=80 mp=920 payload=100            got=5325.330474 want=5325.330474 tol=1.0e-6 m/s
PASS explicit stack epsilon ms=80 mp=920                        got=0.080000 want=0.080000 tol=1.0e-12 fraction
PASS LEO 300 km circular speed                                  got=7725.760232 want=7725.760232 tol=1.0e-6 m/s
PASS Hohmann LEO300 to GEO total delta-v                        got=3892.554387 want=3892.554387 tol=1.0e-6 m/s
PASS LEO loss allowance (9400 - circular speed)                 got=1674.239768 want=1674.239768 tol=1.0e-6 m/s
16/16 checks passed
```

Every `want` value is hand-derived in docs/RESEARCH.md, not
captured from program output.

## Design decisions

- **Standard library only.** The mathematics needs nothing beyond
  `f64` arithmetic; CSV and CLI parsing are small hand-rolled
  parsers, so the build cannot break on a dependency.
- **Ideal and loss delta-v never mix.** Rocket/stage functions
  compute ideal delta-v; only mission budgets add the explicit
  loss allowance, and they report it as its own line.
- **Sizing walks top-down.** Each stage's initial mass becomes
  the payload above the stage below, which is exactly how the
  epsilon/lambda algebra composes; results are reported back in
  firing order.
- **Analytic optimum, numerically solved.** The Lagrange
  condition reduces staging optimisation to a monotone
  one-dimensional root find, solved by bisection with KKT
  clamping for stages that should stay unused. Tests cross-check
  it against brute-force grid search.
- **Infeasibility is an error, not a negative mass.** A stage
  asked beyond `c * ln(1 / epsilon)` returns a named
  `Infeasible` error stating its ceiling.
- **Hand-computed tests.** Expected values come from the
  derivations in docs/RESEARCH.md, including the staging-benefit
  ratio 1.569612 at 6000 m/s.

## Limitations and future work

- Ideal rocket equation only: no gravity-turn trajectory, drag
  integration, thrust-to-weight or burn-time modelling. Ascent
  losses enter solely as the mission budget allowance.
- Constant Isp per stage: sea-level-to-vacuum Isp variation,
  throttling, and mixture-ratio shifts are not modelled.
- Epsilon is scale-independent: real structural coefficients vary
  with stage size, tank pressure, and engine count.
- No propellant residuals, reserves, ullage, or recovery
  penalties; sized masses are idealised lower bounds.
- Mission budgets assume coplanar equatorial geometry; plane
  changes and launch-window effects are excluded.
- The optimiser requires epsilon > 0 (real stages have
  structure); sizing itself also accepts the idealised
  epsilon = 0.
- Batch CSV is simple comma-separated text without quoted
  fields; names must not contain commas.

## License

MIT — see [LICENSE](LICENSE).
