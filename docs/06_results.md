# 6. Results

Every number on this page is read from a table in `reports/`, written by the full run (`run_all('full')`). Test data only, unless a row says otherwise. The settings and seeds of each study are in [EXPERIMENTS](EXPERIMENTS.md).

## 6.1 Noise of the IMU at rest (TUM VI static recording)

<p align="center"><img src="../reports/figures/f01_allan_tumvi.png" alt="Allan deviation of the BMI160 gyro and accelerometer, three axes each, with fitted lines of slope -1/2 and +1/2 and TUM VI's values from 111 h" width="760"></p>

From 12.0 h at 199.37 Hz, 30.8 to 33.5 °C. Median over the three axes against TUM VI's values from all 111 h (`reports/allan/tumvi_reference.csv`):

| Quantity | Unit | This repository | TUM VI | Ratio |
| --- | --- | --- | --- | --- |
| gyro white noise | rad/s/sqrt(Hz) | 7.87e-5 | 8.0e-5 | 0.98 |
| gyro rate random walk | rad/s/sqrt(s) | 1.57e-6 | 2.2e-6 | 0.71 |
| accelerometer white noise | m/s^2/sqrt(Hz) | 1.33e-3 | 1.4e-3 | 0.95 |
| accelerometer random walk | m/s^2/sqrt(s) | 3.75e-5 | 8.6e-5 | 0.44 |

Per axis, with bias instability and its averaging time: `reports/allan/tumvi_noise.csv`. The random-walk terms are read at the longest averaging times, where 12 h holds few independent clusters, so they are less certain than the white noise.

## 6.2 Handheld attitude (TUM VI rooms)

<p align="center"><img src="../reports/figures/f05_tumvi_room.png" alt="Inclination error over time in TUM VI room 3 for four methods with tuned settings, and the inclination NEES of the EKF with the measured and with TUM VI's inflated noise, far above its 95 % band" width="760"></p>

Tuned on rooms 1 and 2: complementary time constant 50 s, Madgwick gain 0.0005 rad/s, EKF extra accelerometer noise 100 m/s² (`reports/attitude/tumvi_tuning.csv`). Rooms 3 to 6 (`reports/attitude/tumvi_summary.csv`):

| Method | Setting | Mean inclination RMSE | Worst room | Median NEES (expected 2) | Share of samples in the 95 % band |
| --- | --- | --- | --- | --- | --- |
| complementary | from the noise at rest | 2.22° | 3.00° |  |  |
| complementary | tuned | 0.49° | 0.56° |  |  |
| EKF | from the noise at rest | 5.01° | 6.42° | 1.05e6 | 0.018 % |
| EKF | TUM VI's inflated noise | 4.97° | 6.30° | 2.55e5 | 0.011 % |
| EKF | tuned | 0.44° | 0.52° | 0.0124 | 5.6 % |
| gyro only |  | 0.71° | 1.02° |  |  |
| Madgwick | from the noise at rest | 0.50° | 0.56° |  |  |
| Madgwick | tuned | 0.53° | 0.67° |  |  |

Per room: `reports/attitude/tumvi_rooms.csv`. The animation `reports/media/tumvi_attitude.gif` shows both EKF settings over 12 s of room 3.

## 6.3 Attitude on BROAD

Reproduction of the published Madgwick result (all 39 trials, gain 0.12, the benchmark's own start): 4.959° total RMSE against 4.959° published; with the report's form of the magnetometer term 4.966° (`reports/attitude/broad_reproduction.csv`).

<p align="center"><img src="../reports/figures/f03_broad_trial.png" alt="Inclination error over time on BROAD trial 21 for gyro only, complementary, Madgwick and the EKF with tuned settings" width="760"></p>

<p align="center"><img src="../reports/figures/f04_broad_rmse.png" alt="Inclination RMSE per BROAD test trial for four methods with tuned settings" width="760"></p>

31 test trials (`reports/attitude/broad_summary.csv`). For 6 axes the error is the inclination RMSE during movement, for 9 axes the total RMSE.

| Method | Axes | Setting | Mean | Median | Interquartile range | Median NEES in motion (expected 2) |
| --- | --- | --- | --- | --- | --- | --- |
| complementary | 6 | from the noise at rest | 4.81° | 1.67° | 0.94° to 4.82° |  |
| complementary | 6 | tuned | 2.97° | 1.08° | 0.71° to 3.20° |  |
| complementary | 9 | from the noise at rest | 11.02° | 5.38° | 2.34° to 15.04° |  |
| complementary | 9 | tuned | 5.91° | 3.98° | 1.77° to 8.08° |  |
| EKF | 6 | tuned, accelerometer gate | 2.51° | 1.30° | 0.94° to 3.31° | 3.68 |
| EKF | 6 | from the noise at rest | 4.26° | 2.55° | 1.57° to 6.36° | 5.58e4 |
| EKF | 6 | tuned, no bias state | 2.78° | 1.67° | 1.08° to 3.12° | 27.3 |
| EKF | 6 | tuned | 2.53° | 1.20° | 0.81° to 3.20° | 4.7 |
| EKF | 9 | tuned, accelerometer gate | 4.94° | 3.93° | 1.91° to 6.89° | 3.13e3 |
| EKF | 9 | from the noise at rest | 28.88° | 14.30° | 3.25° to 49.55° | 2.25e4 |
| EKF | 9 | tuned, no bias state | 4.41° | 2.38° | 1.67° to 7.87° | 3.14e3 |
| EKF | 9 | tuned | 5.16° | 3.89° | 1.74° to 7.13° | 2.55e3 |
| gyro only | 6 |  | 3.39° | 2.21° | 1.47° to 4.39° |  |
| Madgwick | 6 | from the noise at rest | 2.08° | 1.13° | 0.72° to 2.10° |  |
| Madgwick | 6 | tuned, gyro step first | 1.36° | 0.79° | 0.55° to 1.29° |  |
| Madgwick | 6 | tuned | 1.34° | 0.80° | 0.55° to 1.29° |  |
| Madgwick | 9 | from the noise at rest | 6.57° | 4.16° | 2.03° to 8.52° |  |
| Madgwick | 9 | tuned, gyro step first | 4.35° | 2.78° | 1.38° to 6.82° |  |
| Madgwick | 9 | tuned | 4.33° | 2.57° | 1.33° to 6.80° |  |

Paired differences per trial, tuned settings (first minus second; bootstrap 95 % interval, 2000 resamples; `reports/attitude/broad_paired.csv`):

| First | Second | Axes | Median difference | 95 % interval | Share of trials where the first is lower |
| --- | --- | --- | --- | --- | --- |
| EKF | Madgwick | 6 | 0.54° | 0.21° to 0.71° | 13 % |
| EKF | complementary | 6 | 0.07° | -0.06° to 0.14° | 35 % |
| Madgwick | complementary | 6 | -0.24° | -0.61° to -0.07° | 81 % |
| EKF | gyro only | 6 | -0.49° | -1.25° to -0.13° | 68 % |
| EKF | Madgwick | 9 | 0.04° | -0.16° to 0.57° | 48 % |
| EKF | complementary | 9 | -0.15° | -0.47° to 0.10° | 58 % |
| Madgwick | complementary | 9 | -0.31° | -0.48° to -0.04° | 71 % |
| EKF | gyro only | 9 | -2.52° | -3.77° to -1.28° | 81 % |

Median inclination RMSE per kind of trial, 6 axes, tuned settings (`reports/attitude/broad_groups.csv`):

| Group | Kind | Trials | Gyro only | Complementary | Madgwick | EKF |
| --- | --- | --- | --- | --- | --- | --- |
| undisturbed | combined | 5 | 1.92° | 2.17° | 1.01° | 1.99° |
| undisturbed | rotation | 5 | 2.21° | 0.70° | 0.47° | 0.90° |
| undisturbed | translation | 5 | 3.61° | 0.90° | 0.88° | 0.73° |
| disturbed | attached magnet | 5 | 1.03° | 1.00° | 0.64° | 1.05° |
| disturbed | mixed | 1 | 5.06° | 3.94° | 1.04° | 2.37° |
| disturbed | office | 2 | 4.98° | 1.40° | 0.91° | 1.57° |
| disturbed | stationary magnet | 4 | 7.19° | 5.55° | 3.20° | 6.11° |
| disturbed | tapping | 2 | 1.39° | 0.69° | 0.66° | 0.83° |
| disturbed | vibration | 2 | 1.63° | 1.15° | 0.59° | 1.30° |

<p align="center"><img src="../reports/figures/f10_broad_nees.png" alt="Mean inclination NEES in motion per BROAD test trial for the EKF with settings from the measured noise and tuned, 6 and 9 axes, on a log scale" width="760"></p>

The NEES on BROAD includes the optical reference's own error, which the filter does not model, so it is an upper estimate.

## 6.4 Simulated robot

<p align="center"><img src="../reports/figures/f06_hero_path.png" alt="Simulated figure-of-eight path with four landmarks: odometry alone drifts in loops, the EKF follows the true path" width="760"></p>

One run of 300 s with unmodelled wheel and gyro errors, seed 1001 (`reports/robot/demo_summary.csv`):

| Method | Position RMSE | Final position error |
| --- | --- | --- |
| odometry only | 2.81 m | 4.71 m |
| odometry + gyro | 0.82 m | 1.39 m |
| EKF with landmarks | 0.173 m | 0.17 m |

<p align="center"><img src="../reports/figures/f07_error_bound.png" alt="RMS position error over 50 runs against the filter's own RMS sigma over 300 s, the two curves lying on top of each other" width="680"></p>

<p align="center"><img src="../reports/figures/f08_nees_cases.png" alt="NEES averaged over runs against time for five cases on a log scale" width="680"></p>

50 runs of 300 s per case (`reports/robot/consistency_cases.csv`):

| Case | Process scale | Measurement scale | Mean NEES (expected 4) | 95 % interval | Steps in the per-step band | Steps with the truth in the 95 % ellipse | EKF position RMSE |
| --- | --- | --- | --- | --- | --- | --- | --- |
| noise set correctly | 1 | 1 | 4.04 | 3.70 to 4.39 | 97.1 % | 94.8 % | 0.0249 m |
| process noise 4 times too small | 0.25 | 1 | 8.27 | 7.48 to 9.06 | 7.8 % | 77.7 % | 0.0262 m |
| process noise 4 times too large | 4 | 1 | 2.62 | 2.42 to 2.82 | 6.9 % | 98.3 % | 0.0271 m |
| measurement noise 4 times too small | 1 | 0.25 | 10.23 | 9.49 to 10.96 | 0.2 % | 66.7 % | 0.0274 m |
| unmodelled wheel and gyro errors | 1 | 1 | 475 | 468 to 482 | 1.0 % | 2.0 % | 0.166 m |

The scales multiply the filter's variances. Odometry alone has a position RMSE of 0.21 m in the first four cases and 2.75 m with the unmodelled errors.

<p align="center"><img src="../reports/figures/f09_nees_grid.png" alt="Mean NEES on a 5 by 5 grid of process and measurement noise scales from 1/16 to 16" width="560"></p>

The grid (10 runs per cell, `reports/robot/nees_grid.csv`) shows how far each kind of wrong setting moves the NEES.

## 6.5 Attitude EKF in simulation

20 runs of 60 s with the measured noise and the initial gyro bias drawn from the filter's prior (`reports/attitude/sim_nees.csv`):

| Axes | Mean NEES (expected 3) | 95 % interval | Steps in the per-step band | Total orientation RMSE |
| --- | --- | --- | --- | --- |
| 6 | 3.14 | 2.40 to 3.88 | 97 % | 0.62° |
| 9 | 3.23 | 2.63 to 3.84 | 88 % | 0.058° |

## 6.6 Real robots (UTIAS)

<p align="center"><img src="../reports/figures/f11_utias_path.png" alt="UTIAS dataset 2, robot 1: odometry alone drifting from the motion-capture path, and the EKF on the path with 95 % ellipses" width="760"></p>

Tuned on dataset 1: process scale 1 and measurement scale 1, mean position RMSE 0.161 m, mean NEES 40.2 (`reports/robot/utias_tuning.csv`). Test runs (`reports/robot/utias_test.csv`):

| Dataset | Robot | Duration | EKF position RMSE | EKF heading RMSE | Mean NEES (expected 3) | Odometry position RMSE | Sightings used |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2 | 1 | 1894 s | 0.160 m | 5.99° | 39.2 | 4.05 m | 97.4 % |
| 2 | 2 | 1854 s | 0.176 m | 4.64° | 43.2 | 2.94 m | 95.0 % |
| 2 | 3 | 1892 s | 0.142 m | 4.75° | 48.2 | 5.36 m | 95.7 % |
| 2 | 4 | 1886 s | 0.162 m | 9.60° | 31.2 | 6.13 m | 94.3 % |
| 2 | 5 | 1891 s | 0.149 m | 4.34° | 80.6 | 3.05 m | 94.8 % |
| 3 | 1 | 1792 s | 0.089 m | 4.97° | 17.9 | 1.56 m | 98.9 % |
| 3 | 2 | 1791 s | 0.107 m | 4.07° | 21.5 | 3.45 m | 98.6 % |
| 3 | 3 | 1790 s | 0.144 m | 6.45° | 46.7 | 7.38 m | 95.9 % |
| 3 | 4 | 1505 s | 0.086 m | 5.63° | 11.9 | 2.91 m | 99.0 % |
| 3 | 5 | 1795 s | 0.127 m | 4.96° | 39.2 | 4.63 m | 96.4 % |

Medians and ranges over the 10 runs: `reports/robot/utias_summary.csv`.

## 6.7 What this does not show

- The IMU part of the robot filter is tested in simulation only; the UTIAS robots have no IMU.
- The noise comes from one IMU model and 12 of the 111 hours of its static recording.
- Wheel, landmark and magnetometer noise in the simulations are set by hand.
- Every tuned setting is the one with the lowest error on the tuning data; none was chosen for consistency.
