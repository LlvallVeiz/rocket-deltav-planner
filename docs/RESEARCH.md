# Research notes: rocket equation, staging, and delta-v budgets

This document collects the theory behind `rocket-deltav-planner`,
the constants it uses, the hand calculations its validation checks
against, and the sources those facts come from.

## 1. The Tsiolkovsky rocket equation

A rocket expels propellant at effective exhaust velocity `c`
relative to itself. Conservation of momentum for the rocket plus
exhaust, integrated over a burn from initial mass `m0` to final
mass `mf` with gravity and drag neglected, gives the ideal rocket
equation published by Konstantin Tsiolkovsky in 1903:

```text
delta-v = c * ln(m0 / mf)
```

NASA Glenn's derivation starts from the momentum change of the
rocket and of the exhausted mass element and arrives at the same
result, including the pressure-thrust term folded into the
equivalent velocity [1]. Specific impulse is defined through the
thrust equation as `Isp = F / (mdot * g0) = c / g0`, so
`c = Isp * g0` with `g0 = 9.80665 m/s^2` [2]. In Isp form:

```text
delta-v = Isp * g0 * ln(m0 / mf)
```

Useful exact inversions implemented in `src/rocket.rs`:

- mass ratio `R = m0 / mf = exp(delta-v / c)`
- initial mass `m0 = mf * exp(delta-v / c)`
- final mass `mf = m0 * exp(-delta-v / c)`
- propellant mass fraction `mp / m0 = 1 - 1 / R`
- payload fraction `m_payload / m0`

The logarithm is the whole difficulty of launch vehicles: delta-v
grows only logarithmically with mass ratio, so each additional
increment of velocity costs exponentially more propellant. NASA's
worked example (Isp 350 s to a 200-mile orbit) gives a mass ratio
of about 10, i.e. roughly 90% propellant by mass [1].

The ideal equation neglects gravity, drag, and steering losses.
This project never hides that: the rocket/stage modules compute
ideal delta-v only, and mission budgets (section 4) add ascent
losses as a separate, explicit allowance.

## 2. Staging: epsilon, lambda, pi

For one stage let `ms` be structural (dry) mass, `mp` propellant
mass, and `mL` the mass carried above the stage (upper stages plus
payload). Three dimensionless ratios describe the stage [3][4]:

```text
epsilon = ms / (ms + mp)        structural coefficient
lambda  = mL / (ms + mp)        payload ratio
pi      = mL / m0               payload fraction, m0 = ms + mp + mL
```

The stage mass ratio and payload fraction follow algebraically:

```text
R  = m0 / mf = (1 + lambda) / (epsilon + lambda)
pi = lambda / (1 + lambda) = (1 - epsilon * R) / (R * (1 - epsilon))
lambda = (1 - epsilon * R) / (R - 1)
```

A stage therefore has a hard ceiling: positive payload requires
`epsilon * R < 1`, i.e.

```text
delta-v < c * ln(1 / epsilon)
```

For Isp 311 s (`c = 3052.06715 m/s`) and epsilon 0.08 the ceiling
is `3052.06715 * ln(12.5) = 7703.139 m/s` — a single kerosene
stage cannot reach LEO's ~9400 m/s budget at any size. Staging
exists precisely to escape this ceiling: when a stage burns out
and separates, its structure stops being carried, and the total
delta-v is the sum of the stage contributions,

```text
delta-v_total = sum_i c_i * ln(m0_i / mf_i)
```

with each stage's masses including everything above it. The
vehicle payload fraction is the product of the stage payload
fractions, `pi_total = prod_i pi_i` [3][4]. Sizing walks from the
top stage down: given the payload above a stage and its delta-v
allocation, `lambda` fixes the stage mass `ms + mp = mL / lambda`,
split by epsilon into structure and propellant; the stage's
initial mass then becomes the payload above the next stage down.

## 3. Optimal delta-v distribution

For fixed stage parameters `(c_i, epsilon_i)` and fixed total
delta-v `D`, maximising the payload fraction means maximising
`sum_i ln pi_i(dv_i)` subject to `sum_i dv_i = D`. From
`pi = (1 - epsilon R) / (R (1 - epsilon))` with `R = exp(dv / c)`:

```text
d(ln pi) / d(dv) = -1 / (c * (1 - epsilon * R))
```

The Lagrange condition for an interior optimum is therefore

```text
c_i * (1 - epsilon_i * R_i) = k     for every stage
```

with one common multiplier `k`. Then
`R_i = (1 - k / c_i) / epsilon_i` and `dv_i = c_i ln R_i`. The
total `sum dv_i(k)` decreases monotonically in `k`, so `k` is
found by bisection (200 iterations, far past f64 resolution). If
the formula would give `R_i < 1` for some stage, that stage is
clamped to `dv_i = 0`: the KKT boundary case, where a weak stage
is not worth using at small total delta-v. When all stages share
the same `c` and epsilon, the condition forces equal `R_i`, hence
an equal delta-v split — the classical result [4]. The validation
suite cross-checks the optimiser against a brute-force grid
search and against the equal split.

## 4. Mission delta-v budgets

Budgets separate ideal orbital-mechanics delta-v from an explicit
ascent loss allowance. The surface-to-LEO total uses the standard
planning value of about 9.4 km/s: reaching a 300-400 km orbit
takes roughly 9.4 km/s in total, of which about 1.5-2.0 km/s is
atmospheric drag and gravity losses on top of the ~7.8 km/s
orbital speed [5]. Here the orbital part is computed (circular
speed at 300 km, section 5) and the loss allowance is the
remainder, 1674.240 m/s, inside the cited band. The split of
that allowance between gravity, drag, and steering losses is not
modelled and is labelled an allowance everywhere it appears.

Beyond LEO the increments are ideal impulsive values:

| Mission | Increment beyond LEO | Basis |
| --- | ---: | --- |
| GTO insertion | 2425.730 m/s | Hohmann first burn, computed (section 5) |
| GEO (both burns) | 3892.554 m/s | Hohmann total, computed; matches the ~3.9 km/s equatorial reference [5] |
| Trans-lunar injection | 3200 m/s | reference impulsive value [5] |
| Mars transfer | 3600 m/s | minimum-energy Hohmann from LEO [5]; real windows typically cost more (a "typical" figure of 4.3 km/s is also tabulated [5]) |

Surface totals add the 9400 m/s LEO budget: GTO 11825.730 m/s,
GEO 13292.554 m/s, TLI 12600 m/s, Mars transfer 13000 m/s. All
figures assume coplanar, equatorial geometry; plane changes
(e.g. launching to an inclined parking orbit before GEO) add
further cost that is excluded here [5].

## 5. Constants and hand calculations

Constants used by the code (`src/constants.rs`):

| Constant | Value | Source |
| --- | --- | --- |
| `g0` | 9.80665 m/s^2 | definition of Isp in seconds [2] |
| Earth `mu = GM` | 398600.4418 km^3/s^2 | standard gravitational parameter [6] |
| Earth equatorial radius | 6378.137 km | altitude-to-radius conversion |
| GEO radius | 42164 km | geostationary semi-major axis |
| LEO reference altitude | 300 km | budget reference orbit |

Hand calculations checked by `validate` and the test suite
(derived here independently of the code):

- Rocket equation: `300 * 9.80665 * ln(5) = 2941.995 *
  1.6094379124341003 = 4734.958291 m/s`.
- Stage fractions at Isp 311 s, epsilon 0.08, dv 3000 m/s:
  `R = exp(3000 / 3052.06715) = 2.674196817288`;
  `lambda = (1 - 0.08 R) / (R - 1) = 0.469517231487`;
  `pi = lambda / (1 + lambda) = 0.319504406908`.
- Staging benefit at total dv 6000 m/s (same Isp/epsilon): one
  stage `R = exp(6000 / 3052.06715) = 7.151328617595`,
  `pi = 0.065037125856`; two equal stages `pi^2 = 0.102083066033`;
  ratio `1.569612197494`.
- Explicit stack: payload 100 kg, `ms = 80`, `mp = 920`,
  Isp 300 s: `m0 = 1100`, `mf = 180`,
  `dv = 2941.995 * ln(1100 / 180) = 5325.330474 m/s`.
- Circular speed at 300 km: `sqrt(398600.4418 / 6678.137) =
  7.725760232 km/s`.
- Hohmann LEO 300 km to GEO (`a = (6678.137 + 42164) / 2 =
  24421.0685 km`, vis-viva): `dv1 = 2425.729909 m/s`,
  `dv2 = 1466.824478 m/s`, total `3892.554387 m/s`.

## 6. Example scenario assumptions

Example Isp values are scenario inputs, not measurements. The
kerosene/LOX figures are anchored to publicly quoted Merlin 1D
values: 282 s at sea level and 311 s in vacuum for the first
stage, 348 s for the vacuum upper-stage engine [7]. Structural
coefficients in the examples (0.06-0.12) are assumed for
illustration; the Falcon-9-like scenario states its assumptions
in `examples/falcon9-like.txt` and is not a reconstruction of
the real vehicle.

## References

1. NASA Glenn Research Center, "Ideal Rocket Equation",
   Beginner's Guide to Aeronautics.
   https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/ideal-rocket-equation/
2. NASA Glenn Research Center, "Specific Impulse".
   https://www.grc.nasa.gov/www/k-12/airplane/specimp.html
3. G. P. Sutton and O. Biblarz, *Rocket Propulsion Elements*,
   9th edition, Wiley, 2016 (rocket equation, staging, structural
   coefficient). https://books.google.com/books?id=uKihDQAAQBAJ
4. "Ascent requirements and the rocket equation for multistage
   vehicles" (epsilon/lambda/pi relations and staging
   optimisation summary).
   https://university2u.com/space-aerospace/launch-vehicles/ascent-requirements-and-multistage-rockets/
5. "Delta-v budget" (LEO ~9.4 km/s, 1.5-2.0 km/s losses,
   LEO-to-GEO 3.90 km/s equatorial, TLI 3.20 km/s, Mars Hohmann
   3.6 km/s from LEO).
   https://en.wikipedia.org/wiki/Delta-v_budget
6. "Standard gravitational parameter" (Earth mu =
   3.986004418e14 m^3/s^2).
   https://en.wikipedia.org/wiki/Standard_gravitational_parameter
7. "Falcon 9" (Merlin 1D specific impulse 282 s sea level /
   311 s vacuum; Merlin Vacuum 348 s).
   https://en.wikipedia.org/wiki/Falcon_9
