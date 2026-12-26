# 5. Verification

Known-truth checks first: each block is tested against an answer that does not come from the code under test. The tests are in `tests/` (`matlab.unittest`). They run in every `run_all` and on every push, all on simulated or built-in data, so none needs a download.

| Test class | Test | Known truth it checks |
| --- | --- | --- |
| TestQuat | exp_log_round_trip | rotation vector to quaternion and back |
| | known_rotation | a 90° turn about the vertical maps x onto y, with the quaternion and with its matrix |
| | rotm_round_trip | quaternion to matrix and back |
| | product_matches_matrices | the quaternion product equals the product of the rotation matrices |
| | acc_mag_gives_east_north_up | the orientation from an accelerometer and magnetometer reading made from a known orientation |
| | tilt_only_from_acc | the tilt from one accelerometer reading puts gravity on the vertical axis |
| TestAllan | white_noise_slope_and_level | the Allan deviation of simulated white noise follows `N / √τ`, and the fit recovers N within 5 % |
| | random_walk_slope | the fit recovers a simulated rate random walk K within 30 % |
| | constant_offset_has_no_effect | a constant bias does not change the Allan deviation |
| TestAtt | noise_free_filters_stay_exact | every filter on noise-free motion stays within a stated bound of the truth (Madgwick within the lag its update order allows, exact with the gyro step first) |
| | filters_correct_a_tilt_error | the complementary filter, Madgwick and the EKF, started 8° off in tilt, end below 0.5° |
| | madgwick_jacobians | the Madgwick gradient's Jacobians against finite differences |
| | heading_jacobian | the heading update's Jacobian against finite differences, including the coupling through the magnetic dip |
| | heading_innovation_zero_at_truth | the heading innovation is zero at the true orientation |
| | madgwick_gravity_error_is_zero_at_truth | the gravity error of Madgwick's cost is zero at the true orientation |
| | ekf_nees_near_three | the attitude EKF with correctly set noise has a mean NEES between 1.5 and 6 (expected 3) on simulated runs |
| TestRobot | motion_jacobians | the motion model's Jacobians against finite differences |
| | range_bearing_jacobian | the range and bearing Jacobian against finite differences |
| | noise_free_dead_reckoning_follows_truth | odometry without noise reproduces the true path within 1 cm |
| | ekf_beats_odometry_and_is_consistent | over four full-length simulated runs the EKF's mean error is below odometry's and its mean NEES lies between 2.5 and 6.5 (expected 4) |
| | gate_rejects_outlier | a sighting far outside its expected value is rejected and leaves the state and covariance unchanged |
| TestEval | chi2_table_values, t_table_values, percentile_values | quantiles against tabulated values |
| | band_contains_n | the 95 % NEES band contains the number of states |
| | nees_of_gaussian_errors | the NEES of Gaussian errors with a known covariance averages to the dimension |
| | heading_and_inclination | a pure heading error and a pure tilt error are each reported in the right term |
| | missing_reference_gives_nan | a missing truth sample gives NaN errors, not zero |
| | attitude_nees_of_known_error | the attitude NEES of a known small rotation equals the quadratic form |
| | nees_test_on_optimal_linear_filter | a linear Kalman filter that matches its simulator exactly passes the NEES test, and a badly set one fails |
| | allan_reading_is_nan_without_slope | the reading returns NaN for a term whose slope the curve does not show |
| | measured_noise_sources | the simulations take the TUM VI values first, then BROAD, then the assumed values, and record which |
| | design_table_runs | the design calculations run and give the cluster count of the stated relative error |
| TestData | npy_header_is_parsed, npy_rejects_other_files | the NumPy header of the TUM VI static recording, and rejection of other files |
| | tar_members_found_after_a_cut | the IMU and truth files are found and cut out exactly from the tail of a tar file |
| | quaternion_interpolation_and_gaps | truth interpolated to the IMU times, with no value outside the reference or inside a gap |

The results of the full run's test step are in `reports/tests/test_results.csv`.

## Checks on real data before any result

- **Allan reading on known truth.** Before reading the real IMU, `e01` recovers white noise and rate random walk from simulated rate data in three cases with five seeds each (`reports/allan/sim_recovery.csv`, largest errors in `sim_recovery_summary.csv`).
- **Against TUM VI's own values.** The noise read from 12 h of the static recording is compared with the values TUM VI publishes from all 111 h (`reports/allan/tumvi_reference.csv`).
- **Against BROAD's published result.** `e02` first reproduces the benchmark's published Madgwick result on all 39 trials with the benchmark's own start and gain, and the same run with the report's form of the magnetometer term (`reports/attitude/broad_reproduction.csv`, [DECISIONS](DECISIONS.md) D16).
- **Consistency on simulation first.** The NEES test is run on simulated runs with correctly set noise before any real data (`e05`, `e06`).

## Smoke runs

Before the full run, `run_all('quick')` ran every step on short pieces of the data: BROAD trials 01, 02 and 24 (first 120 s), TUM VI rooms 1 and 3 (first 60 s), one robot of UTIAS dataset 1, and fewer simulated runs. These runs found a Madgwick test tolerance that ignored the filter's update order, BROAD crops with no motion, and tuned values at the end of their grids, which led to wider grids (see [EXPERIMENTS](EXPERIMENTS.md)). Smoke-run numbers are not results and are not reported.

## Run check

Every run ends with `reports/logs/run_check_<mode>.txt` and a last log line `RUN CHECK: PASS` or `RUN CHECK: FAIL`. It checks that every step passed (or was unchanged since a passing run), every test passed, every table and picture the README uses exists, and that no study left a note saying it was skipped.
