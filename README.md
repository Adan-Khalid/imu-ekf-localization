# IMU Attitude and EKF Robot Localization, Tuned from Measured Sensor Noise

**I read the noise of a real IMU from a public recording of it lying still, set three attitude filters and a robot Kalman filter from it, and checked on recordings with motion-capture truth whether each Kalman filter's own uncertainty matches its real error. The white noise read at rest matches the sensor's published values, but a filter set from it alone is far too sure of itself once the sensor moves.**

![MATLAB](https://img.shields.io/badge/MATLAB-R2026b-orange)
![License](https://img.shields.io/badge/license-MIT-green)
![CI](https://github.com/Adan-Khalid/imu-ekf-localization/actions/workflows/ci.yml/badge.svg)
[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=Adan-Khalid/imu-ekf-localization)

<p align="center">
  <img src="assets/hero.gif" alt="Animation of two shaded boxes turning as a handheld IMU moves through a room. Each box is the orientation estimated by an EKF, drawn over a wire outline of the motion-capture orientation. Left: the EKF set from the noise measured at rest, often tilted well away from the outline. Right: the EKF with tuned accelerometer noise, on top of the outline. Below, the inclination error of both over the 12 s clip." width="760">
</p>
<p align="center"><em>TUM VI room 3, a test room never used for tuning; the clip is the 12 s with the most rotation. The same EKF with the IMU noise measured at rest (left) and with the accelerometer noise tuned on two other rooms (right), each over the motion-capture orientation (outline). The left one trusts the accelerometer too much and tilts whenever the hand accelerates the sensor.</em></p>

## In plain words

Phones, drones and robots work out which way they point and where they are from cheap sensors: a gyroscope that drifts, an accelerometer that is noisy and also feels every push, wheels that slip. A Kalman filter combines them and also says how sure it is. A planner relies on that number, so a filter that is wrong and confident is worse than one that knows it is unsure.

I measured the noise of a real IMU (the BMI160 of the TUM VI benchmark) with Allan deviation, from 12 hours of the benchmark's public recording of it lying still. From those numbers I set a complementary filter, a Madgwick filter and an attitude Kalman filter (EKF), plus a robot EKF that combines odometry with landmark sightings. BROAD uses a different IMU, so there the starting settings come from that IMU's own rest phases in the tuning trials. Then I tested them on public recordings with motion-capture truth: the same IMU carried by hand through a room (TUM VI), 39 attitude trials from the BROAD benchmark, and five real robots from the UTIAS dataset. Everything is my own code in base MATLAB.

## Results at a glance

Test data only: TUM VI rooms 3 to 6, BROAD's 31 test trials and UTIAS datasets 2 and 3 played no part in any tuning.

| Question | Baseline or reference | This repository | Source |
| --- | --- | --- | --- |
| Does the noise measured at rest match TUM VI's own values from all 111 h? | TUM VI: gyro 8.0e-5 rad/s/√Hz, accelerometer 1.4e-3 m/s²/√Hz | medians over the 3 axes: gyro 7.87e-5, accelerometer 1.33e-3 (within 5 %; single axes 0.85 to 1.10 times TUM VI's) | `reports/allan/tumvi_reference.csv`, `tumvi_noise.csv` |
| Handheld IMU, inclination error (mean RMSE over 4 test rooms) | gyro only 0.71° | EKF set from the noise measured at rest 5.01°; EKF with accelerometer noise tuned on 2 other rooms 0.44° | `reports/attitude/tumvi_summary.csv` |
| Real robots, position error (median RMSE over 10 test runs) | odometry alone 3.75 m | EKF with landmark sightings 0.143 m | `reports/robot/utias_summary.csv` |
| Does the robot EKF know its own error? (mean NEES; its expected value is the number of states) | simulation, noise set correctly: 4.04 against 4, consistent | real robots: median over 10 runs 39.2 against 3, overconfident | `reports/robot/consistency_cases.csv`, `utias_summary.csv` |
| Weak case: BROAD with 6 axes, inclination error (median RMSE over 31 test trials) | tuned Madgwick 0.80° | tuned EKF 1.20°, lower than Madgwick on 4 of 31 trials | `reports/attitude/broad_summary.csv`, `broad_paired.csv` |

**What the numbers say**

- **White noise measured at rest is right for the sensor but far too small for a moving filter.** The white noise read from the still IMU (median over its three axes) agrees with TUM VI's values within 5 %. An EKF set from those values alone is far too confident when the IMU is carried by hand: its median inclination NEES is 1.05e6 where 2 is expected, most likely because every push of the hand accelerates the sensor and the filter reads that as tilt. With extra accelerometer noise tuned on two rooms (100 m/s², about 10 g, so it leans almost entirely on the gyro) it has the lowest error of all methods (0.44°), but now it is far too cautious (median NEES 0.012). The complementary filter shows the same gap: a time constant of 1.73 s from the measured noise, 50 s after tuning.
- **The robot EKF passes the consistency test when its noise is right and fails when one noise alone is off, but passing does not prove the noise is right.** In simulation with the noise set correctly the mean NEES is 4.04 (95 % interval 3.70 to 4.39) against 4. A process variance 4 times too small or too large, or a measurement variance 4 times too small, moves it outside that interval (8.27, 2.62 and 10.2), and unmodelled wheel and gyro errors push it to 475. Errors can also cancel: a process variance 16 times too small with a measurement variance 16 times too large still passes (4.85, interval 2.78 to 6.93, `reports/robot/nees_grid.csv`). On the real robots it is overconfident (median 39.2), even though its position error is a small fraction of odometry's.
- **The EKF does not win everywhere.** On BROAD without the magnetometer, tuned Madgwick beats the tuned EKF by a median of 0.54° per trial (bootstrap 95 % interval 0.21° to 0.71°). With the magnetometer the paired difference is not resolved (median 0.04°, interval −0.16° to 0.57°), although Madgwick's mean and median errors are lower.

## The problem

Filter noise values usually come from a datasheet or an Allan plot and are then adjusted until the estimate looks right. In the public code I looked at, no one takes a filter set from Allan values and then checks on real motion whether its stated uncertainty is honest. Allan deviation tools such as [rpng/kalibr_allan](https://github.com/rpng/kalibr_allan) and [ori-drs/allan_variance_ros](https://github.com/ori-drs/allan_variance_ros) stop at the noise values. Teaching repositories that run a consistency (NEES) test set the noise by hand in simulation, where it matches the simulator by construction. Attitude benchmarks with truth, such as [BROAD](https://github.com/dlaidig/broad), score accuracy but not uncertainty. The closest public code I found, [elyarenom3/SLAM](https://github.com/elyarenom3/SLAM), runs a NEES test on the UTIAS robots with noise fitted on one dataset and frozen, but has no IMU. Closest in method is tuning the noise from NEES itself (Chen et al., FUSION 2018); here NEES checks noise read from Allan deviation instead.

The candidate research question here: does a Kalman filter set only from Allan values measured on a still sensor stay consistent once the sensor moves, and if not, how far off is it? The search and its limits are in [docs/RESEARCH_LOG.md](docs/RESEARCH_LOG.md).

## Approach

```mermaid
flowchart LR
    S["TUM VI static recording<br/>BMI160 at rest, 12 h"] --> A["Allan deviation<br/>white noise, bias random walk"]
    A --> D["Design calculations<br/>filter settings from the noise"]
    D --> F["Attitude filters<br/>complementary, Madgwick, EKF"]
    D --> R["Robot EKF<br/>x, y, heading, gyro bias"]
    A --> SIM["Simulated robot and IMU<br/>with the measured noise"]
    H["TUM VI rooms, BROAD trials<br/>IMU with motion-capture truth"] --> F
    SIM --> R
    U["UTIAS robots<br/>velocity commands, landmark sightings"] --> R
    F --> E["Scores<br/>error against truth, NEES test"]
    R --> E
```

- The noise comes from the overlapping Allan deviation of each axis: white noise where the curve has slope -1/2, rate random walk where it has slope +1/2. The reading is first checked on simulated noise with known values.
- The attitude filters are a complementary filter (time constant `Na / (g Ng)` from the measured noise), the Madgwick filter (gain `√(3/4) Ng √fs`) and a multiplicative EKF with a gyro bias state and a Joseph-form update. Gyro integration alone is the baseline. Every method gets the same start: on BROAD the orientation and gyro bias from the rest at the start of each trial, on TUM VI the motion-capture orientation at the first sample and zero bias. Only the EKF keeps estimating the bias after that.
- The robot EKF estimates `x`, `y`, heading and gyro bias. Wheel odometry and the gyro drive the prediction; range and bearing to known landmarks correct it, and a 95 % ellipse shows the position uncertainty. In simulation the gyro and accelerometer noise are the measured values, while wheel and landmark noise are set by hand.
- A Kalman filter is called consistent when it passes the NEES test: the 95 % interval of the mean NEES over runs must contain the number of states. The test itself is checked first on an exact linear Kalman filter, where the answer is known.

The equations are in [docs/01_theory.md](docs/01_theory.md), the settings computed from the noise in [docs/02_design.md](docs/02_design.md), the blocks in [docs/03_block_diagram.md](docs/03_block_diagram.md), and the reasoning behind each module in [docs/LEARNING.md](docs/LEARNING.md).

## Keeping the comparison fair

- BROAD trials 01, 04, 06, 08, 10, 13, 15 and 17 tune, the other 31 are test only (checked in the code); TUM VI rooms 1 and 2 tune, rooms 3 to 6 are test only; UTIAS dataset 1 tunes, datasets 2 and 3 are test only. Each setting is the one with the lowest error on the tuning data, and the tuning tables flag a choice at the edge of its grid.
- Before scoring my own filters I reproduced BROAD's published Madgwick result with its own start and gain: 4.959° total RMSE over all 39 trials, the same as the published 4.959° to within 0.0001° (`reports/attitude/broad_reproduction.csv`).
- Each block is checked against a known answer first: the Allan reading on simulated noise (in the Allan study, white noise within 0.9 % in all 15 runs, and in a unit test), every filter on noise-free motion, the Jacobians against finite differences, and the NEES test on an exact linear filter.
- Results come with their spread: paired per-trial differences with bootstrap intervals on BROAD, the range over the 10 UTIAS runs, 50 runs per simulated robot case and 20 per attitude case.
- Two differences remain. Only the EKF has a gyro bias state, and the UTIAS robots have no IMU and log velocity commands instead of wheel odometry, so the real-robot check tests the landmark update, not the IMU part.

## Results

<p align="center">
  <img src="reports/figures/f05_tumvi_room.png" alt="Top: inclination error over time in TUM VI room 3 for gyro only, complementary, Madgwick and the EKF with tuned settings: the three filters mostly below 1 degree with short spikes, gyro only higher at about 1 to 1.5 degrees. Bottom: inclination NEES of the EKF with the measured noise and with TUM VI's inflated noise on a log scale, mostly between 1e4 and 1e6, far above the 95 % band around 2." width="760">
</p>
<p align="center"><em>TUM VI room 3 (test). With tuned settings the three filters stay mostly below 1°, while gyro integration alone drifts to about 1.5°. The EKF's NEES with the noise measured at rest, and even with TUM VI's own inflated noise, sits far above the band it should be in (log scale).</em></p>

<p align="center">
  <img src="reports/figures/f11_utias_path.png" alt="Two top views of the UTIAS room with surveyed landmarks. Left: the motion-capture path of robot 1 and the odometry estimate, which drifts away. Right: the EKF estimate on top of the motion-capture path, with 95 % ellipses that grow between landmark sightings and shrink after them." width="760">
</p>
<p align="center"><em>UTIAS dataset 2, robot 1, first 180 s. Odometry from the velocity commands drifts; the EKF stays on the motion-capture path. Its ellipses are too small for its real error: over the whole run its mean NEES is 39.2 against 3.</em></p>

<p align="center">
  <img src="reports/figures/f08_nees_cases.png" alt="NEES averaged over 50 simulated runs against time on a log scale for five cases: correct noise inside the 95 % band around 4, process noise too low and measurement noise too low above it, process noise too high below it, and unmodelled errors far above at 100 to 1000." width="680">
</p>
<p align="center"><em>Simulated robot, 50 runs per case. Only the filter whose noise matches the simulator stays in the band; unmodelled wheel and gyro errors are the worst case.</em></p>

<p align="center">
  <img src="reports/figures/f04_broad_rmse.png" alt="Inclination RMSE per BROAD test trial on a log scale for gyro only, complementary, Madgwick and the EKF, all with tuned settings. Madgwick is lowest on most trials." width="760">
</p>
<p align="center"><em>BROAD, 31 test trials, 6 axes, tuned settings. Madgwick is lowest on most trials. The fast translation trials 16 and 18 push the complementary filter and the EKF to 6 to 16° while Madgwick stays at or below 1.6°; trial 21 is hard for every method.</em></p>

<p align="center">
  <img src="reports/figures/f01_allan_tumvi.png" alt="Allan deviation of the BMI160 gyro and accelerometer, three axes each, against averaging time on log scales, with fitted lines of slope -1/2 and +1/2 and TUM VI's values from 111 h as grey lines." width="760">
</p>
<p align="center"><em>The still BMI160 over 12 h. The white-noise lines agree with TUM VI's values; the random-walk lines come out lower on five of the six axes (gyro X matches), read at averaging times where 12 h holds few independent clusters.</em></p>

**Accuracy** (test data; inclination RMSE for attitude, position RMSE for the robots)

| Study | Metric | Gyro only or odometry | Complementary | Madgwick | EKF | Source |
| --- | --- | --- | --- | --- | --- | --- |
| TUM VI rooms 3 to 6, settings from the measured noise | mean (worst room) | 0.71° (1.02°) | 2.22° (3.00°) | 0.50° (0.56°) | 5.01° (6.42°) | `reports/attitude/tumvi_summary.csv` |
| TUM VI rooms 3 to 6, tuned on rooms 1 and 2 | mean (worst room) | 0.71° (1.02°) | 0.49° (0.56°) | 0.53° (0.67°) | **0.44°** (0.52°) | same |
| BROAD, 31 trials, 6 axes, settings from the noise | mean (median) | 3.39° (2.21°) | 4.81° (1.67°) | 2.08° (1.13°) | 4.26° (2.55°) | `reports/attitude/broad_summary.csv` |
| BROAD, 31 trials, 6 axes, tuned | mean (median) | 3.39° (2.21°) | 2.97° (1.08°) | **1.34°** (0.80°) | 2.53° (1.20°) | same |
| BROAD, 31 trials, 9 axes, tuned, total error | mean (median) | | 5.91° (3.98°) | **4.33°** (2.57°) | 5.16° (3.89°) | same |
| Simulated robot with unmodelled wheel and gyro errors, 300 s, seed 1001 | position RMSE | 2.81 m (0.82 m with the gyro) | | | **0.173 m** | `reports/robot/demo_summary.csv` |
| UTIAS datasets 2 and 3, 10 runs | median position RMSE (range) | 3.75 m (1.56 to 7.38 m) | | | **0.143 m** (0.086 to 0.176 m) | `reports/robot/utias_summary.csv` |

**Consistency** (mean NEES; a consistent filter gives the number of states)

| Case | Expected | Mean NEES | Reading | Source |
| --- | --- | --- | --- | --- |
| Simulated robot, noise set correctly (50 runs) | 4 | 4.04 (95 % interval 3.70 to 4.39) | consistent | `reports/robot/consistency_cases.csv` |
| Simulated robot, process variance 4 times too small | 4 | 8.27 (7.48 to 9.06) | overconfident | same |
| Simulated robot, process variance 4 times too large | 4 | 2.62 (2.42 to 2.82) | too cautious | same |
| Simulated robot, measurement variance 4 times too small | 4 | 10.2 (9.49 to 11.0) | overconfident | same |
| Simulated robot, unmodelled wheel and gyro errors | 4 | 475 (468 to 482) | overconfident | same |
| Simulated attitude EKF, 6 and 9 axes (20 runs) | 3 | 3.14 and 3.23 | consistent | `reports/attitude/sim_nees.csv` |
| TUM VI rooms, EKF from the noise measured at rest | 2 | median 1.05e6 | overconfident | `reports/attitude/tumvi_summary.csv` |
| TUM VI rooms, tuned EKF | 2 | median 0.012 | too cautious | same |
| BROAD, tuned EKF with 6 axes, in motion | 2 | median 4.7 | upper estimate: the optical truth's own error is not in the filter | `reports/attitude/broad_summary.csv` |
| UTIAS robots, tuned EKF | 3 | median 39.2 (range 11.9 to 80.6) | overconfident | `reports/robot/utias_summary.csv` |

**Ablations** (BROAD, 6 axes, mean inclination RMSE): the EKF without its bias state 2.78° and with an accelerometer gate 2.51°, against 2.53° tuned; Madgwick with the gyro step first 1.36°, against 1.34°.

**Weak cases:** Madgwick beats the EKF on BROAD with 6 axes. The 6-axis BROAD EKF chose the largest extra accelerometer noise in its grid (10 m/s²), and the grid was not widened after the test results were seen. Its tuning error is not smooth in that setting (2.21° at 1 m/s², 3.24° at 3, 2.07° at 10, `broad_tuning.csv`), so the choice is fragile. The UTIAS tuning picks the lowest error, not consistency: on dataset 1, measurement variances 16 times larger lower the mean NEES from 40.2 to 13.4 at 0.174 m instead of 0.161 m (`reports/robot/utias_tuning.csv`).

All tables and figures: [docs/06_results.md](docs/06_results.md). Every run, its settings and seeds: [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md).

## What changed along the way

- The first plan was a static log and rotation tests on my phone. Before any result I switched to TUM VI: its 111 h static recording and its room sequences with motion capture come from the same BMI160, so the noise and the motion belong to one sensor and anyone can rerun the study ([D2](docs/DECISIONS.md)).
- Short smoke runs (BROAD trials 01, 02 and 24, first 120 s; TUM VI rooms 1 and 3, first 60 s; one robot of UTIAS dataset 1) checked the code before the full run. Several tuned values sat at the end of their grid on the tuning data, so the grids were widened. Those smoke runs also scored short pieces of test trials 02 and 24 and of test room 3.
- I found a scoring bug while writing this page. Where the motion-capture truth has gaps, the attitude scoring counted the error as zero: MATLAB's `min(NaN, 1)` returns 1, and `acos(1)` is 0. This made the BROAD errors slightly too low; the TUM VI scoring already skipped those samples. It is fixed, a test covers it, and every number here comes from the run after the fix. The fix also closed the small gap that was left in the BROAD reproduction.

## Quickstart

Tested in MATLAB R2026b (MATLAB Online). Base MATLAB only, no toolbox. The run downloads its data with `curl`, which MATLAB Online has.

```matlab
% in MATLAB, from the repository folder
run_all('quick')   % a few minutes: short pieces of every dataset, all tests, figures in reports/quick
run_all('full')    % everything, into reports/: about 26 minutes in MATLAB Online, most of it downloads and BROAD
```

Both end with `RUN CHECK: PASS` or `RUN CHECK: FAIL` (also in `reports/logs/run_check_<mode>.txt`): every step finished, every test passed, every table and picture this page uses exists, and no step left a skip note. `run_all` is resumable: each finished step leaves a marker and is skipped next time unless its code, config or inputs changed. The tests alone:

```matlab
addpath('src'); results = runtests('tests')
```

In MATLAB Online, use the button at the top, or upload a zip of the repository to MATLAB Drive, unzip it into `tempdir`, change to it and run the same commands.

## Data

| Dataset | Used for | Downloaded by the run | Licence | Citation |
| --- | --- | --- | --- | --- |
| [TUM VI](https://cvg.cit.tum.de/data/datasets/vi-dataset) | noise of the BMI160 (static recording); handheld attitude with motion capture (rooms 1 to 6) | about 560 MB of the static recording and the last 16 MiB of each room file, by byte range | CC BY 4.0 | Schubert et al., IROS 2018 |
| [BROAD](https://github.com/dlaidig/broad) | attitude truth, 39 trials | 166 MB, pinned to one commit | CC BY 4.0 | Laidig et al., Data 6(7), 2021 |
| [UTIAS MRCLAM](https://asrl.utias.utoronto.ca/datasets/mrclam/) | real robots: velocity commands, landmark sightings, motion capture | datasets 1 to 3 (4 to 17 MB each) | none stated; cited and never redistributed | Leung et al., IJRR 30(8), 2011 |

Raw data is not in this repository. Sources, versions, sizes and licences are in [docs/DATA_CARD.md](docs/DATA_CARD.md) and the download steps in [data/README.md](data/README.md).

## Limitations and next steps

- The robot study with the IMU is simulation only. The real robots (UTIAS) have no IMU, so on real data only the landmark part of the robot EKF is tested.
- The noise comes from one IMU model and 12 of the 111 hours. The random-walk terms, read at the longest averaging times, come out at 0.71 (gyro) and 0.44 (accelerometer) of TUM VI's values from all 111 h.
- The handheld result rests on 4 test rooms of 111 to 142 s each, too few for an interval.
- BROAD tuning used only undisturbed rotation and translation trials; all combined-motion and magnetically disturbed trials are in the test set.
- In the simulations the wheel, landmark and magnetometer noise are set by hand, not measured.
- The NEES on BROAD includes the optical reference's own error, which the filter does not model, so it is an upper estimate.
- Tuning picks the lowest error, not consistency, and the tuned EKFs end up either too cautious (TUM VI) or overconfident (UTIAS).
- **Next:** tuning for consistency instead of error; accelerometer noise that grows with the measured acceleration; a measured wheel and landmark noise model on a robot with an IMU.

## Tool experience summary

- MATLAB (base): overlapping Allan deviation, quaternion algebra, complementary and Madgwick filters, two EKFs, chi-square and t quantiles, readers that fetch byte ranges of NumPy and tar files, every figure and the animation ([`src/+fuse`](src/+fuse), [`run_all.m`](run_all.m))
- matlab.unittest: 37 tests, most of them against a known answer, including Jacobians against finite differences and the NEES test on an exact linear Kalman filter ([`tests/`](tests))
- MISS_HIT: style, lint and metrics rules for every MATLAB file, checked on every push ([`miss_hit.cfg`](miss_hit.cfg))
- GitHub Actions with MathWorks' MATLAB actions: the tests on every push ([`ci.yml`](.github/workflows/ci.yml))

## Repository layout

```
config/       dataset, filter, simulation and tuning settings (JSON)
data/         download steps only
design/       problem statement and design calculations
docs/         theory, design, block diagram, implementation, verification, results,
              decisions, experiments log, research log, data card, learning notes
src/+fuse     one subpackage per block: quat, allan, att, robot, sim, data, eval, report, util
experiments/  one function per study, e01 to e08
tests/        matlab.unittest classes, one per block
reports/      generated tables, figures and run logs
assets/       README animation and social preview
run_all.m     the whole pipeline, 'quick' or 'full'
```

## Citation

If this helps your work, please cite the repository (see [`CITATION.cff`](CITATION.cff)) and the TUM VI, BROAD and UTIAS papers listed in the data card.

## Licence

Code: MIT. The datasets keep their own licences (see the Data section).

**Author:** Adan Khalid · [LinkedIn](https://www.linkedin.com/in/adan-khalid)
