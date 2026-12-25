# Decisions

Each entry gives the choice, the reason, and what was rejected.

## D1. Base MATLAB only

Every block (quaternion algebra, Allan variance, the three attitude filters, both EKFs, chi-square and t quantiles, percentiles, figures) is written in base MATLAB. Chi-square quantiles come from `gammaincinv` (the quantile with k degrees of freedom is `2 gammaincinv(p, k/2)`) and t quantiles from `betaincinv`, so no toolbox is needed and CI can run every test.

Rejected: the Navigation and Sensor Fusion toolboxes (`allanvar`, `imufilter`, `ahrsfilter`, `quaternion`). They would hide the parts this project is about.

## D2. Data: TUM VI, BROAD and simulation

| Option | Gives | Misses |
| --- | --- | --- |
| A. TUM VI + BROAD + simulation | One IMU with a 111 h static recording and motion-capture truth in handheld motion, so noise measured at rest is tested in motion on the same sensor; continuous optical truth with published reference results (BROAD, 6 and 9 axes); exact truth for the NEES test; all public | No magnetometer in TUM VI; downloads need byte ranges (D18) |
| B. Own phone recordings + BROAD + simulation | An own sensor | A 2 h static log at most; phone truth only at rest poses of known angle, so no NEES of that sensor in motion; results others cannot rerun |
| C. BROAD + simulation only | No extra source | No long static log, so no bias instability or rate random walk from a real Allan curve |

Chosen: A. Option B was the first plan; it was replaced because TUM VI gives a far longer static recording and continuous truth for the same IMU, and anyone can rerun every number.

## D3. Attitude EKF: multiplicative (error-state) form

State: unit quaternion `q` and gyro bias `b`; covariance on the 6-dimensional error (small rotation, bias error). The quaternion is corrected by a small rotation after each update and stays unit length.

Measurements: the accelerometer as a gravity direction; in the 9-axis variant, the heading of the magnetic field. The heading update uses its full Jacobian (`fuse.att.heading_update`): with a dipping field, a tilt error also moves the measured heading, and a Jacobian that ignores this makes the filter overconfident. Heading is unobservable in the 6-axis variant, so 6-axis results score inclination only.

Rejected: an additive EKF on the four quaternion numbers (its covariance is singular along the unit-norm constraint); Euler angles (singular at 90 degrees of pitch, which BROAD reaches); a full 3D magnetometer update (needs the local field magnitude and dip, and lets magnitude disturbances act on the estimate).

## D4. Complementary filter

Tilt from the accelerometer blended with gyro integration through a first-order filter with time constant `τ`. Design value: the `τ` where the gyro's angle random walk over `τ` equals the accelerometer's tilt noise averaged over `τ`, `τ = N_a/(g N_g)`. Heading comes from gyro integration (6-axis) or a pull towards magnetic north about the vertical only (9-axis).

## D5. Madgwick filter

Written from the equations of the 2010 report (gravity and field errors, their Jacobians, normalised gradient step). Design gain `β = √(3/4) σ_g`, the relation in the report's example code, with `σ_g` the per-sample gyro white noise.

The report evaluates the error of each new sample at the previous estimate, which makes the filter lead the truth by about `|ω| Δt` in fast rotation. The report's order is kept for every Madgwick result; an ablation with the gyro step applied first (`'predict_first'`) shows how much of the error that order causes.

The BROAD benchmark's published Madgwick results come from the later open-source C code, whose magnetic reference is half the size the report's equations give (BROAD issue 1 reports the same factor). `fuse.att.madgwick` has an `'original_code'` option used only to reproduce those published numbers; every other result uses the report's equations.

## D6. Robot EKF state and inputs

State `x = [p_x, p_y, θ, b_g]` (n = 4). Prediction uses the wheel forward speed and the gyro yaw rate minus the bias. Updates: range and bearing to landmarks of known identity, with NIS gating for real data.

Rejected: unknown data association and SLAM (the landmarks are surveyed), a UKF or particle filter (the EKF and its consistency are the subject).

## D7. Baselines

- Attitude: gyro-only integration. It starts from the same orientation and the same gyro bias as the filters (D12), so it shows pure integration drift, not a bad start.
- Robot: odometry-only dead reckoning (speed and yaw rate from the wheels), and odometry plus gyro without landmarks. Both start at the true pose.
- Implementation check: the benchmark's published Madgwick result, reproduced with its own setup (D16).

## D8. Metrics

- Attitude: BROAD's heading, inclination and total errors (RMSE per trial during motion, degrees). Reported as mean, median and interquartile range over the test trials, per trial group, and as paired per-trial differences with bootstrap 95 % intervals.
- Robot: position RMSE (m) and heading RMSE (degrees) against truth.
- Consistency: D9. NIS where truth is missing.

## D9. What "consistent" means

The NEES test runs on independent Monte Carlo runs (`fuse.eval.nees_test`):

1. Each run's time-averaged NEES is one independent sample. The filter passes when the 95 % t-interval of their mean over runs contains the state dimension n.
2. At every time step, the NEES averaged over the M runs, times M, is chi-square with nM degrees of freedom. The share of steps inside that two-sided 95 % band is reported next to its expected 0.95.

A band for the NEES averaged over runs and time together is not used: it treats correlated time steps as independent and is far too narrow.

Cases for the robot EKF: noise set correctly; process noise 4 times too small and too large; measurement noise 4 times too small; a realistic mismatch (wheel and gyro scale errors, wheel slip) with the filter unchanged; and a grid of separate process and measurement scales. For the attitude EKF: correctly set noise in simulation (6 and 9 axes), then the inclination NEES on BROAD and on the TUM VI rooms against its expected value 2. The failures are reported next to the passes.

## D10. Splits that prevent leakage

- BROAD: every tuned gain (complementary `τ`, Madgwick `β`, EKF extra accelerometer noise) is tuned on trials 01, 04, 06, 08, 10, 13, 15, 17 only (the first of each repeated undisturbed motion). Every other trial, including all combined and disturbed trials, is test only, and the code checks that the two sets do not overlap. The benchmark reproduction (D16) uses the benchmark's own published gain and tunes nothing.
- TUM VI: the static recording sets the noise; rooms 1 and 2 tune the three gains; rooms 3 to 6 are test only.
- UTIAS: two noise scales tuned on dataset 1; datasets 2 and 3 are test only.
- Simulation: nothing is tuned; the test seeds start at 1001.

## D11. Names

- Repository: `imu-ekf-localization`.
- Title: "IMU Attitude and EKF Robot Localization, Tuned from Measured Sensor Noise".
- Package: `+fuse`, one subpackage per block of the diagram.

## D12. Same start for every attitude method

On BROAD, every method starts from the orientation given by the accelerometer and magnetometer averaged over the rest at the start of the trial (at most 5 s), and the gyro bias is the mean gyro over that rest. The EKF starts its bias state from the same value.

Rejected: starting the baseline from the optical truth while the filters start from the sensors (an unequal comparison), and leaving the bias in for the baseline only (a straw man).

## D13. UTIAS recordings: cite, never redistribute

The dataset page states no licence. The data is used on these terms: the IJRR paper is cited wherever a result from it appears, the files are downloaded inside the run, and neither the files nor any copy of them goes into the repository or a release. Only derived numbers and figures are published. If the dataset owners object, the UTIAS results are removed and the robot filter stands on simulation.

## D14. Run time

The quick mode runs every step on short data in a few minutes and catches errors before the full run. The full run's time per step is logged in `reports/logs/progress_full.csv`.

## D15. Own code only

Nothing is reused from other repositories. The filters are written for this project; the benchmark's example code was read only to reproduce its published numbers.

## D16. Comparison with the benchmark's published numbers

Before any own protocol, the benchmark's published Madgwick result (mean over all 39 trials of the total RMSE during motion, `β = 0.12`) is reproduced with the benchmark's own setup: its initial-state formula on the first sample, raw gyro, 9 axes, and the C code's field reference. The same run with the report's field reference shows what that difference changes. Only then are the held-out results of D10 computed.

## D17. Simulations use the measured IMU noise

The robot and attitude simulations, and the filters run on them, take their gyro white noise, gyro bias random walk and accelerometer white noise from the measured results: the Allan analysis of the TUM VI static recording first, then the BROAD rest phases, and the config values only when neither exists (`fuse.sim.measured_noise`). Every report says which source was used. So "tuned from measured sensor noise" holds for every IMU value in the project. Wheel, landmark and magnetometer noise stay set in the configs, because no such sensor is measured here.

A filter set to its simulator's own noise is consistent by construction, so the simulation results check the code and show what mis-set noise and unmodelled effects do; whether static noise values hold in real motion is tested on BROAD and on the TUM VI rooms, whose IMU is the one measured at rest.

Rejected: hand-set simulation noise (it would make the title claim untrue for the robot), and fitting the simulation noise to the filter's results (circular).

## D18. Download only the bytes needed

The TUM VI static recording is 4.8 GB and each room sequence about 1.6 GB, almost all of it data this project does not use. The static file is a plain `.npy` (fixed header, then rows of 8 doubles), so the reader fetches the header and then one byte range of whole rows: 12 h after a 10 min warm-up, about 560 MB. In the room tars the IMU log and the truth sit in the last megabytes, so the reader fetches the last 16 MiB, lists the tar members in it (`fuse.data.tar_members`) and keeps three text files. The download is about 0.7 GB in place of about 14 GB.

Twelve hours give Allan readings up to a few thousand seconds, enough for the rate random walk, and E01 compares them with TUM VI's own values from all 111 h. Rejected: the full file (time and space for no gain in the quick and full runs), and the ROS bags (28 GB, and they need ROS tools to read).
