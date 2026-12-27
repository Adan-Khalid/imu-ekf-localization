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

## First full run (code of commit 7327b28)

Run in MATLAB Online (R2026b) over four sessions on 26 December 2026, resuming from the checkpoint after each finished step; `reports/logs/progress_full.csv` lists every step of every session with its status and time. All 36 tests passed. The studies E01 to E06 ran first; later sessions redid only the steps whose scripts changed (the room study for its animation, the UTIAS study for its figure and the preview). `run_all` reruns a step whenever its code or config changes, and between those sessions only the three scripts that draw the visuals changed, so every file in `reports/` is what commit 7327b28 produces. Commit 1969718 only clears an old skip note before the UTIAS figure is drawn.

## Scoring fix after the first full run (commit 5257d65)

While the README was being written from the first full run, the BROAD trial figure showed the error dropping to exactly zero at single samples. Those are samples where the motion-capture truth is missing (NaN). `fuse.eval.attitude_errors` clamped with `min(x, 1)`, and MATLAB's `min` skips NaN, so a missing sample became `acos(1) = 0`: an error of zero inside every BROAD RMSE (reproduction, tuning and test) and in the figures. The TUM VI scoring already kept only samples with truth (`d.valid`), so its numbers were not affected; its time-series figure was. The clamp now keeps NaN (`'includenan'`), a test (`missing_reference_gives_nan`) covers it, and the same flag went into `fuse.quat.angle`. Before the final run, `run_all` also gained an output check, and `e01` and `e07` write summary tables (`sim_recovery_summary.csv`, `utias_summary.csv`) so that every README number is read from a table. The results below are from the final full run.

## Final full run (code of commit fd57143)

Run in MATLAB Online (R2026b) on 27 December 2026 from a git archive of commit fd57143 without `reports/` and `assets/`, into a fresh checkpoint folder. The design, test (37 of 37 passed), Allan and BROAD steps finished; then MATLAB Online disconnected during the TUM VI room step. The same command on a fresh copy of the archive restored those four steps from this run's own checkpoint and ran the other six. `reports/logs/progress_full.csv` lists every step once with its time (about 26 minutes in all), and the output check ended with `RUN CHECK: PASS` (`reports/logs/run_check_full.txt`). Compared with the first full run, the BROAD tables changed and the figures were redrawn; the Allan, TUM VI, robot and simulation tables are byte for byte the same, and so is the animation. The BROAD reproduction now matches the published total RMSE to within 0.0001°.

## E01 Allan deviation of a real IMU at rest (TUM VI)

- Script: `experiments/e01_allan_tumvi.m`. Config: `config/tumvi.json`.
- Known-truth check first: simulated white noise plus rate random walk (three cases, 100 Hz, 2 h, seeds 1 to 5; quick mode 15 min, seeds 1 and 2); recovered against true values in `reports/allan/sim_recovery.csv`.
- Data: the TUM VI static recording of a BMI160, the first 12 h after a 10 min warm-up (quick mode 15 min), fetched by byte range (D18).
- Implementation check: the median over axes against TUM VI's own Allan values from all 111 h.
- Metrics: white noise density, bias instability and rate random walk per axis of gyro and accelerometer; sample rate, time-step jitter, temperature range.
- Outputs: `reports/allan/sim_recovery.csv`, `tumvi_noise.csv`, `tumvi_adev.csv`, `tumvi_reference.csv`, `figures/f01_allan_tumvi.png` (with the fitted white-noise and random-walk lines and TUM VI's values), `reports/design/design_table_measured.csv`.
- Results (full run): the known-truth check recovered the white-noise density within 0.9 % in all 15 simulated runs and the rate random walk in 9 of the 10 runs that had one, within 18 % (`sim_recovery.csv`). On TUM VI (12 h, 199.37 Hz, 30.8 to 33.5 °C) the medians over axes were, against TUM VI's values from all 111 h (`tumvi_reference.csv`): gyro white noise 7.87e-5 rad/s/√Hz (8.0e-5, ratio 0.98), accelerometer white noise 1.33e-3 m/s²/√Hz (1.4e-3, 0.95), gyro rate random walk 1.57e-6 rad/s/√s (2.2e-6, 0.71), accelerometer random walk 3.75e-5 m/s²/√s (8.6e-5, 0.44). White noise agrees within 5 %. The random-walk terms come out lower: they are read at the longest averaging times, where 12 h holds few clusters. From these values the design settings are a complementary time constant of 1.73 s and a Madgwick gain of 0.00096 rad/s (`design_table_measured.csv`).

## E02 Attitude filters on BROAD

- Script: `experiments/e02_broad.m`. Config: `config/broad.json` (data pinned to one commit of the BROAD repository).
- Implementation check first: the benchmark's published Madgwick result (all 39 trials, `β = 0.12`, its own start and C code) reproduced, and the same run with the report's field reference.
- Split: tuning trials 01, 04, 06, 08, 10, 13, 15, 17; every other trial is test only (checked in the code).
- Same start for every method: orientation and gyro bias from the rest at the start of each trial.
- Methods: gyro only; complementary, Madgwick and attitude EKF with design settings (from the noise of the longest rest phases of the tuning trials) and with settings tuned on the tuning trials; each with 6 axes (no magnetometer) and 9 axes. EKF ablations: no bias state; accelerometer gate. Madgwick ablation: gyro step before the correction (`'predict_first'`), at the tuned gain.
- Metrics: heading, inclination and total RMSE during movement; mean, median and interquartile range over test trials, per group and subgroup; paired per-trial differences with bootstrap 95 % intervals (2000 resamples, seed 7); EKF NEES in motion and at rest (inclination, and full for 9 axes).
- Outputs: `reports/attitude/broad_reproduction.csv`, `broad_noise.csv`, `broad_tuning.csv`, `broad_trials.csv`, `broad_summary.csv`, `broad_groups.csv`, `broad_paired.csv`, `figures/f03_broad_trial.png`, `f04_broad_rmse.png`.
- Results (full run, 31 test trials): the benchmark's published Madgwick result was reproduced on all 39 trials, total RMSE 4.959° against 4.959° published (difference −0.00001°); with the report's field reference it is 4.966° (`broad_reproduction.csv`). With 6 axes, mean (median) RMSE during movement: gyro only 3.39° (2.21°); complementary 4.81° (1.67°) with design settings and 2.97° (1.08°) tuned; Madgwick 2.08° (1.13°) and 1.34° (0.80°); EKF 4.26° (2.55°) and 2.53° (1.20°) (`broad_summary.csv`). Tuned Madgwick beat the tuned EKF here: the EKF was lower on 4 of 31 trials, median difference 0.54° (bootstrap 95 % interval 0.21° to 0.71°, `broad_paired.csv`). With 9 axes the paired difference is not resolved (median difference 0.04°, interval −0.16° to 0.57°); tuned mean errors are 5.16° (EKF), 4.33° (Madgwick) and 5.91° (complementary). Ablations, 6 axes: EKF without the bias state 2.78°, EKF with the accelerometer gate 2.51°, Madgwick with the gyro step first 1.36°. The 6-axis EKF chose the largest extra accelerometer noise in its grid (10 m/s², flagged at the grid edge in `broad_tuning.csv`); the grid was not widened after the test results were seen. EKF inclination NEES in motion (expected 2; an upper estimate on BROAD, see E06): 55820 with design settings, 4.7 tuned.

## E03 Attitude filters on the TUM VI rooms (same IMU, handheld motion)

- Script: `experiments/e03_tumvi_rooms.m`. Config: `config/tumvi.json`.
- Data: rooms 1 to 6, IMU and motion-capture truth from the last 16 MiB of each tar (D18); quick mode rooms 1 and 3, first 60 s.
- Split: rooms 1 and 2 tune; rooms 3 to 6 are test only.
- Same start for every method: the truth at the first sample, zero gyro bias (the sequences start in motion).
- Methods (6 axes; no magnetometer in the data): gyro only; complementary and Madgwick with design settings from E01's measured noise and with tuned gains; EKF with the measured noise (design), with TUM VI's inflated noise (white x2, random walk x10) and with tuned extra accelerometer noise.
- Metrics: inclination RMSE and maximum on samples with truth; EKF inclination NEES (expected 2) and the share of samples inside its 95 % band; mean, median and worst over the test rooms.
- Outputs: `reports/attitude/tumvi_noise_used.csv`, `tumvi_tuning.csv`, `tumvi_rooms.csv`, `tumvi_summary.csv`, `figures/f05_tumvi_room.png`.
- Results (full run, test rooms 3 to 6): tuned on rooms 1 and 2, the choices were a complementary time constant of 50 s, a Madgwick gain of 0.0005 rad/s and 100 m/s² of extra accelerometer noise for the EKF, none at a grid edge (`tumvi_tuning.csv`). Mean (worst) inclination RMSE over the four rooms (`tumvi_summary.csv`): gyro only 0.71° (1.02°); complementary 2.22° (3.00°) with design settings and 0.49° (0.56°) tuned; Madgwick 0.50° (0.56°) and 0.53° (0.67°); EKF 5.01° (6.42°) with the noise measured at rest, 4.97° (6.30°) with TUM VI's inflated noise and 0.44° (0.52°) tuned. The EKF with the noise measured at rest is far overconfident (median inclination NEES 1.05e6 against 2, 0.02 % of samples in the band): noise measured at rest leaves out the motion accelerations a handheld IMU sees, so the filter trusts the accelerometer far too much. The tuned EKF has the lowest error but is far too conservative (median NEES 0.012, 6 % in the band). The same gap shows in the complementary filter: 1.73 s from the measured noise against 50 s tuned. Nothing was retuned on the test rooms.

## E04 Robot demo run

- Script: `experiments/e04_robot_demo.m`. Config: `config/robot_sim.json`, test seed 1001, with the realistic mismatch (wheel and gyro scale errors, slip) and the filter unchanged. Gyro noise measured (`docs/DECISIONS.md`, D17); the source is a column of `demo_summary.csv`.
- Metrics: position RMSE of odometry only and of the EKF; final position error.
- Outputs: `reports/robot/demo_run.csv`, `demo_summary.csv`, `figures/f06_hero_path.png`.
- Results (full run, 300 s, seed 1001, gyro noise from TUM VI): position RMSE 2.81 m for odometry only (final error 4.71 m), 0.82 m for odometry with the gyro (1.39 m) and 0.173 m for the EKF with landmarks (0.170 m) (`demo_summary.csv`).

## E05 Robot EKF consistency

- Script: `experiments/e05_consistency.m`. Config: `config/robot_sim.json`.
- Seeds: test seeds from 1001 (filter starting-error streams separate); 50 runs in full mode, 4 in quick mode.
- Cases: noise set correctly; process variances 4 times too small and too large; measurement variances 4 times too small; realistic mismatch (wheel scale, gyro scale, slip bursts) with the filter unchanged. Grid of process and measurement scales, each from 1/16 to 16.
- Metrics: NEES test (4 states, `docs/DECISIONS.md` D9): mean over run means with its 95 % t-interval, and the share of steps inside the per-step band; share of steps with the true position inside the 95 % ellipse; position and heading RMSE of the EKF and both baselines; RMS error against the filter's RMS sigma.
- Noise: gyro white noise and bias walk measured (D17), source in `reports/robot/sim_noise.csv`.
- Outputs: `reports/robot/consistency_cases.csv`, `nees_time.csv`, `nees_grid.csv`, `error_bound.csv`, `sim_noise.csv`, `figures/f07_error_bound.png`, `f08_nees_cases.png`, `f09_nees_grid.png`.
- Results (full run, 50 runs of 300 s per case, `consistency_cases.csv`): with the noise set correctly the mean NEES is 4.04 (95 % interval 3.70 to 4.39) against 4, so the filter is consistent; 97 % of steps lie inside the per-step band and the true position lies inside the 95 % ellipse on 94.8 % of steps. Process variances 4 times too small give 8.27 and 4 times too large give 2.62 (both outside the interval); measurement variances 4 times too small give 10.2. With the realistic mismatch and the filter unchanged the NEES is 475 (overconfident), while the position RMSE stays at 0.166 m against 2.75 m for odometry only.

## E06 Attitude EKF consistency

- Script: `experiments/e06_attitude_nees.m`. Config: `config/attitude_sim.json`, seeds from 5001.
- Initial gyro bias drawn from the filter's prior in every run. Gyro and accelerometer noise measured (D17), source in `reports/attitude/sim_noise.csv`.
- Metrics: NEES test (3 degrees of freedom) with 6 and 9 axes; total orientation RMSE. Figure of the BROAD inclination NEES from E02.
- Note on BROAD NEES: the optical reference has its own error, which the filter's covariance does not include, so NEES on BROAD is an upper estimate.
- Outputs: `reports/attitude/sim_nees.csv`, `figures/f10_broad_nees.png`.
- Results (full run, 20 runs of 60 s, `sim_nees.csv`): mean NEES 3.14 (95 % interval 2.40 to 3.88) with 6 axes and 3.23 (2.63 to 3.84) with 9 axes, against 3: consistent in both cases, with 97 % and 88 % of steps inside the per-step band.

## E07 Robot EKF on the UTIAS recordings

- Script: `experiments/e07_utias.m`. Config: `config/utias.json`.
- Split: tuning on dataset 1, test on datasets 2 and 3, robots 1 to 5. The tuning table also gives the mean NEES of every setting and flags a choice at the edge of the grid. The files are downloaded inside the run and never copied into this repository.
- Note: this dataset has velocity commands instead of measured wheel odometry and no gyro, so the yaw rate comes from the commands and the bias state is not used.
- Metrics: EKF position and heading RMSE, mean NEES over the three pose states, odometry-only position RMSE, share of landmark measurements that pass the gate.
- Outputs: `reports/robot/utias_tuning.csv`, `utias_test.csv`.
- Results (full run): tuning on dataset 1 chose process and measurement scales of 1, not at a grid edge (`utias_tuning.csv`). On the 10 test runs (`utias_test.csv`) the EKF's position RMSE has a median of 0.143 m (0.086 m to 0.176 m) and its heading RMSE 4.97° (4.07° to 9.60°), against 3.75 m (1.56 m to 7.38 m) for odometry from the velocity commands alone; 94 % to 99 % of landmark measurements passed the gate. The filter is overconfident on this real data: median mean NEES 39.2 (11.9 to 80.6) against 3. The tuning chose the lowest error, not consistency: on dataset 1 a measurement scale of 16 lowers the mean NEES from 40.2 to 13.4 at 0.174 m instead of 0.161 m.

## E08 Visuals

- Scripts: the animation in `experiments/e03_tumvi_rooms.m`, the robot figure and preview art in `experiments/e07_utias.m`, the preview in `experiments/e08_media.m`.
- Animation `reports/media/tumvi_attitude.gif` (96 frames, 800 x 498, 2.9 MB, still `tumvi_attitude.png`): the first test room (room 3), the 12 s with the most rotation where truth is present, the EKF with the noise measured at rest beside the tuned EKF, each over the motion-capture orientation, with both inclination errors below. Frames are grabbed from a visible figure window.
- Robot figure `reports/figures/f11_utias_path.png`: dataset 2, robot 1, first 180 s, odometry only beside the EKF with 95 % ellipses every 5 s, against the motion-capture path and the landmarks.
- Preview `reports/media/social_preview.png` (1280 x 640): the EKF panel of that figure beside the title and the median EKF position error of the 10 UTIAS test runs (0.14 m) with odometry alone (3.8 m), both read from `utias_test.csv` by the script.
