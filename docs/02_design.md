# 2. Design calculations

Every filter setting here starts as a number computed from the problem, not from trial and error. `design/problem_statement.json` holds the inputs; `design/design_calculations.m` turns them into `reports/design/design_table.csv` (one row per quantity, with its unit, formula and a note). Once E01 has read the noise of the TUM VI static recording, the same function runs again on the measured noise and writes `reports/design/design_table_measured.csv`. Tuning on the BROAD tuning trials is reported next to these values, never in place of them.

## Inputs

| Group | Inputs | Source |
|---|---|---|
| IMU noise | gyro noise density, gyro bias instability, gyro turn-on bias, accelerometer noise density | assumed consumer MEMS orders of magnitude until the Allan analysis measures them |
| Allan | longest averaging time `τ_max`, largest relative error `e` | chosen for this study |
| Attitude | evaluation time | chosen |
| Robot | number of states, speed, run length, wheel yaw-rate scale error, landmark rate, range and bearing noise, maximum range | chosen to resemble a small indoor robot |
| Validation | number of runs, band probability, attitude error and filter states | chosen |

## Quantities

| Quantity | Formula | Used for |
|---|---|---|
| Allan clusters at `τ_max` | `K = 1 + 1/(2 e²)` | how long the static log must be |
| Static log length | `T = K τ_max` | recording plan |
| Complementary time constant | `τ = N_a / (g N_g)` | complementary filter gain (`k = dt/(τ + dt)`) |
| Crossover frequency | `f_c = 1/(2π τ)` | reading the filter as low-pass plus high-pass |
| Gyro noise per sample | `σ = N_g √fs` | Madgwick gain, EKF process noise |
| Madgwick gain | `β = √(3/4) σ` | starting value before tuning |
| Gyro-only heading drift after `t` | `N_g √t` (white noise), `B t` (residual bias), `b_0 t` (no calibration) | what the baseline should do |
| Lateral drift of odometry with gyro heading | `v b T² / 2` | why the robot needs landmarks |
| Odometry heading error per loop | `s × 360°` | why wheel yaw rate alone drifts |
| NEES per-step band | `[χ²((1−p)/2, nM), χ²((1+p)/2, nM)] / M` | share of steps inside, expected `p` |
| NEES overall test | `x̄ ± t((1+p)/2, M−1) s/√M` over the run means must contain `n` | pass test for consistency |

The derivations are in [01_theory.md](01_theory.md). The values are in the CSV files above after a run; this page does not copy them, so it cannot fall out of date.

## Checks the design implies

- If the measured `τ` differs from the BROAD-tuned complementary `τ` by a large factor, the white-noise model is missing motion disturbance (linear acceleration), which `σ_extra` in the EKF is meant to cover.
- If gyro-only drift on BROAD is far above `N_g √t + B t`, the bias was not removed well at the start.
- If the robot EKF with correctly set noise fails the NEES test, the filter or the simulator has a bug; it is a test of the code before it is a test of the method.
