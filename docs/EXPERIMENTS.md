# Experiments

Each study is a function in `experiments/` that `run_all.m` calls with the mode (`quick` or `full`) and the output folder. Results of a full run go to `reports/`; quick runs go to `reports/quick/` and are never quoted. Every entry below lists its config, seeds and metrics, then its results once a full run has produced them.

## Quick run 1 (bundle 1, commit 031dbef)

Code check only; quick numbers are never quoted. 30 of 32 tests passed. The two failures were Madgwick tests whose tolerance ignored the report's update order (see `docs/01_theory.md`, Madgwick filter); the tests now bound that lag, and a `'predict_first'` ablation was added. The 40 s BROAD crops held no motion on two trials, so the quick crop is now 120 s. Tuned values at the edge of their grid led to wider grids (complementary up to 100 s, EKF extra accelerometer noise up to 10 m/s^2, UTIAS process scale up to 256 and measurement scale up to 64) and an edge flag in the tuning tables.

## Quick run 2 (bundle 2, commit 4f54e5d)

Code check only. All 32 tests passed and every study ran (the two studies on own phone recordings skipped without logs; they were later replaced by TUM VI data, D2). The BROAD quick metrics are defined on every trial now. Only one tuned value sat at a grid end: the 9-axis EKF chose no extra accelerometer noise, which is the natural lower bound of that setting, so the edge flag now ignores a zero first value. Points for the full run: the UTIAS filter at its lowest-error setting gave a mean NEES well below 3 on the quick crop (conservative), and the 6-axis attitude NEES test needs its 20 runs before it can say anything.

## Quick run 3 (bundle 3, commit a8d2589)

Code check only. All 36 tests passed and all nine steps ran, including the two TUM VI studies: the byte-range downloads worked in MATLAB Online, the white-noise readings from 15 min of the static recording were already close to TUM VI's values from all 111 h, and the room tails held the IMU and truth files. On the one quick tuning room every tuned gain sat at the end of its grid, on the side that trusts the gyro, so the TUM VI grids were widened to end close to gyro only.

## First full run attempt (commit 39b3f5c)

Stopped before the first step: MATLAB Online (R2026b Update 2) now starts without Java, and the checksum that marks finished steps used Java's MD5. It was replaced by a base-MATLAB checksum; no results were produced.

## E01 Allan deviation of a real IMU at rest (TUM VI)

- Script: `experiments/e01_allan_tumvi.m`. Config: `config/tumvi.json`.
- Known-truth check first: simulated white noise plus rate random walk (three cases, 100 Hz, 2 h, seeds 1 to 5; quick mode 15 min, seeds 1 and 2); recovered against true values in `reports/allan/sim_recovery.csv`.
- Data: the TUM VI static recording of a BMI160, the first 12 h after a 10 min warm-up (quick mode 15 min), fetched by byte range (D18).
- Implementation check: the median over axes against TUM VI's own Allan values from all 111 h.
- Metrics: white noise density, bias instability and rate random walk per axis of gyro and accelerometer; sample rate, time-step jitter, temperature range.
- Outputs: `reports/allan/sim_recovery.csv`, `tumvi_noise.csv`, `tumvi_adev.csv`, `tumvi_reference.csv`, `figures/f01_allan_tumvi.png` (with the fitted white-noise and random-walk lines and TUM VI's values), `reports/design/design_table_measured.csv`.
- Results: not run yet.

## E02 Attitude filters on BROAD

- Script: `experiments/e02_broad.m`. Config: `config/broad.json` (data pinned to one commit of the BROAD repository).
- Implementation check first: the benchmark's published Madgwick result (all 39 trials, `β = 0.12`, its own start and C code) reproduced, and the same run with the report's field reference.
- Split: tuning trials 01, 04, 06, 08, 10, 13, 15, 17; every other trial is test only (checked in the code).
- Same start for every method: orientation and gyro bias from the rest at the start of each trial.
- Methods: gyro only; complementary, Madgwick and attitude EKF with design settings (from the noise of the longest rest phases of the tuning trials) and with settings tuned on the tuning trials; each with 6 axes (no magnetometer) and 9 axes. EKF ablations: no bias state; accelerometer gate. Madgwick ablation: gyro step before the correction (`'predict_first'`), at the tuned gain.
- Metrics: heading, inclination and total RMSE during movement; mean, median and interquartile range over test trials, per group and subgroup; paired per-trial differences with bootstrap 95 % intervals (2000 resamples, seed 7); EKF NEES in motion and at rest (inclination, and full for 9 axes).
- Outputs: `reports/attitude/broad_reproduction.csv`, `broad_noise.csv`, `broad_tuning.csv`, `broad_trials.csv`, `broad_summary.csv`, `broad_groups.csv`, `broad_paired.csv`, `figures/f03_broad_trial.png`, `f04_broad_rmse.png`.
- Results: not run yet.

## E03 Attitude filters on the TUM VI rooms (same IMU, handheld motion)

- Script: `experiments/e03_tumvi_rooms.m`. Config: `config/tumvi.json`.
- Data: rooms 1 to 6, IMU and motion-capture truth from the last 16 MiB of each tar (D18); quick mode rooms 1 and 3, first 60 s.
- Split: rooms 1 and 2 tune; rooms 3 to 6 are test only.
- Same start for every method: the truth at the first sample, zero gyro bias (the sequences start in motion).
- Methods (6 axes; no magnetometer in the data): gyro only; complementary and Madgwick with design settings from E01's measured noise and with tuned gains; EKF with the measured noise (design), with TUM VI's inflated noise (white x2, random walk x10) and with tuned extra accelerometer noise.
- Metrics: inclination RMSE and maximum on samples with truth; EKF inclination NEES (expected 2) and the share of samples inside its 95 % band; mean, median and worst over the test rooms.
- Outputs: `reports/attitude/tumvi_noise_used.csv`, `tumvi_tuning.csv`, `tumvi_rooms.csv`, `tumvi_summary.csv`, `figures/f05_tumvi_room.png`.
- Results: not run yet.

## E04 Robot demo run

- Script: `experiments/e04_robot_demo.m`. Config: `config/robot_sim.json`, test seed 1001, with the realistic mismatch (wheel and gyro scale errors, slip) and the filter unchanged. Gyro noise measured (`docs/DECISIONS.md`, D17); the source is a column of `demo_summary.csv`.
- Metrics: position RMSE of odometry only and of the EKF; final position error.
- Outputs: `reports/robot/demo_run.csv`, `demo_summary.csv`, `figures/f06_hero_path.png`.
- Results: not run yet.

## E05 Robot EKF consistency

- Script: `experiments/e05_consistency.m`. Config: `config/robot_sim.json`.
- Seeds: test seeds from 1001 (filter starting-error streams separate); 50 runs in full mode, 4 in quick mode.
- Cases: noise set correctly; process variances 4 times too small and too large; measurement variances 4 times too small; realistic mismatch (wheel scale, gyro scale, slip bursts) with the filter unchanged. Grid of process and measurement scales, each from 1/16 to 16.
- Metrics: NEES test (4 states, `docs/DECISIONS.md` D9): mean over run means with its 95 % t-interval, and the share of steps inside the per-step band; share of steps with the true position inside the 95 % ellipse; position and heading RMSE of the EKF and both baselines; RMS error against the filter's RMS sigma.
- Noise: gyro white noise and bias walk measured (D17), source in `reports/robot/sim_noise.csv`.
- Outputs: `reports/robot/consistency_cases.csv`, `nees_time.csv`, `nees_grid.csv`, `error_bound.csv`, `sim_noise.csv`, `figures/f07_error_bound.png`, `f08_nees_cases.png`, `f09_nees_grid.png`.
- Results: not run yet.

## E06 Attitude EKF consistency

- Script: `experiments/e06_attitude_nees.m`. Config: `config/attitude_sim.json`, seeds from 5001.
- Initial gyro bias drawn from the filter's prior in every run. Gyro and accelerometer noise measured (D17), source in `reports/attitude/sim_noise.csv`.
- Metrics: NEES test (3 degrees of freedom) with 6 and 9 axes; total orientation RMSE. Figure of the BROAD inclination NEES from E02.
- Note on BROAD NEES: the optical reference has its own error, which the filter's covariance does not include, so NEES on BROAD is an upper estimate.
- Outputs: `reports/attitude/sim_nees.csv`, `figures/f10_broad_nees.png`.
- Results: not run yet.

## E07 Robot EKF on the UTIAS recordings

- Script: `experiments/e07_utias.m`. Config: `config/utias.json`.
- Split: tuning on dataset 1, test on datasets 2 and 3, robots 1 to 5. The tuning table also gives the mean NEES of every setting and flags a choice at the edge of the grid. The files are downloaded inside the run and never copied into this repository.
- Note: this dataset has velocity commands instead of measured wheel odometry and no gyro, so the yaw rate comes from the commands and the bias state is not used.
- Metrics: EKF position and heading RMSE, mean NEES over the three pose states, odometry-only position RMSE, share of landmark measurements that pass the gate.
- Outputs: `reports/robot/utias_tuning.csv`, `utias_test.csv`.
- Results: not run yet.
