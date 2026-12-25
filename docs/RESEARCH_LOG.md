# Research log

Literature and prior-work check for this repository. Every source below was opened on the date given. "Record checked" means the publisher record (title, authors, venue, year) was confirmed through its DOI; it does not mean the full text was read. Facts taken from a full text are marked "text read".

## 2026-12-25: first check

### Papers and standards

| Source | Checked | Why it matters here |
| --- | --- | --- |
| Madgwick, Harrison, Vaidyanathan, "Estimation of IMU and MARG orientation using a gradient descent algorithm", IEEE ICORR 2011, doi:10.1109/ICORR.2011.5975346 | Record checked | The Madgwick filter, conference version. |
| Madgwick, "An efficient orientation filter for inertial and inertial/magnetic sensor arrays", internal report, 2010 (x-io.co.uk/downloads/madgwick_internal_report.pdf) | Example code in the report read (2026-12-25); the body text could not be extracted | The code sets `beta = sqrt(3/4) * gyroMeasError` (its example uses 5 deg/s), builds the field reference as `b_x = sqrt(h_x^2 + h_y^2)`, `b_z = h_z`, and uses the field error `2 b_x (0.5 - q3^2 - q4^2) + 2 b_z (q2 q4 - q1 q3) - m_x` (and the other two rows). `fuse.att.madgwick` follows this. |
| Mahony, Hamel, Pflimlin, "Nonlinear complementary filters on the special orthogonal group", IEEE Trans. Automatic Control, 2008, doi:10.1109/TAC.2008.923738 | Record checked | The complementary filter family on rotations; the baseline complementary filter here is the simple tilt form, with this paper as its general version. |
| El-Sheimy, Hou, Niu, "Analysis and modeling of inertial sensors using Allan variance", IEEE Trans. Instrumentation and Measurement, 2008, doi:10.1109/TIM.2007.908635 | Record checked | Allan variance method for MEMS gyros and accelerometers: angle random walk, bias instability, rate random walk read from slopes of the Allan deviation. |
| IEEE Std 952-1997, test procedure for single-axis interferometric fiber optic gyros, doi:10.1109/IEEESTD.1998.86153 | Record checked | The standard that defines the Allan variance noise terms and their slopes. |
| Farrell, Silva, Rahman, Wendel, "Inertial measurement unit error modeling tutorial", IEEE Control Systems Magazine 42(6), 2022 | Record checked, doi:10.1109/MCS.2022.3209059; repo README read (jaffarrell/AV-Matlab-SW, below) | Turns Allan variance parameters into a state-space noise model for a Kalman filter. Closest to the tuning step here. |
| Laidig, Caruso, Cereatti, Seel, "BROAD: a benchmark for robust inertial orientation estimation", Data 6(7), 2021, doi:10.3390/data6070072 | Record checked; dataset README read | Public IMU recordings with optical motion capture truth and agreed error metrics. Candidate truth data for the attitude filters (see `DATA_CARD.md`). |
| Laidig, Seel, "VQF: highly accurate IMU orientation estimation with bias estimation and magnetic disturbance rejection", Information Fusion, 2023, doi:10.1016/j.inffus.2022.10.014 | Record checked | A modern orientation filter evaluated on BROAD. Not reimplemented; cited as the state of the art the classic filters here sit below. |
| Kok, Hol, Schon, "Using inertial sensors for position and orientation estimation", Foundations and Trends in Signal Processing, 2017, doi:10.1561/2000000094 | Record checked | Tutorial reference for the multiplicative attitude EKF and the inertial noise models. |
| Leung, Halpern, Barfoot, Liu, "The UTIAS multi-robot cooperative localization and mapping dataset", IJRR 30(8), 2011, doi:10.1177/0278364911398404 | Record checked; dataset page read | Real wheel-odometry commands, range-bearing to landmarks and motion capture truth. Optional real-data check for the robot filter (licence not stated, see `DATA_CARD.md`). |
| Bailey, Nieto, Guivant, Stevens, Nebot, "Consistency of the EKF-SLAM algorithm", IEEE/RSJ IROS 2006, doi:10.1109/IROS.2006.281644 | Record checked | Shows that an EKF can become overconfident (NEES above its chi-square band) through linearisation alone, before any noise is mis-set. |
| Huang, Mourikis, Roumeliotis, "Observability-based rules for designing consistent EKF SLAM estimators", IJRR, 2010 (online 2009), doi:10.1177/0278364909353640 | Record checked | Cause of EKF inconsistency through spurious information in the Jacobians; background for reading our NEES results. |
| Chen, Heckman, Julier, Ahmed, "Weak in the NEES?: Auto-tuning Kalman filters with Bayesian optimization", FUSION 2018, doi:10.23919/ICIF.2018.8454982 | Record checked | Tunes Kalman noise settings by driving NEES and NIS towards their expected values. The closest prior work to the candidate question below: it tunes from consistency statistics, where this repository tunes from a static noise measurement and then tests consistency. |

Cited for definitions only, not opened: the Bar-Shalom, Li, Kirubarajan textbook (NEES and NIS) and Markley's multiplicative quaternion filter paper. Nothing here depends on their text: the NEES test is derived from the chi-square distribution in `docs/01_theory.md` and checked by a test on an optimal linear Kalman filter, and the error-state Jacobians are derived in `docs/01_theory.md` and checked against finite differences.

BROAD issue 1 (dlaidig/broad, read 2026-12-25) reports that the Madgwick C code behind the published example results builds a magnetic reference half the size the paper's equations give; the maintainer agrees at first look. The same factor is visible in that code (`_2bx = sqrt(hx*hx + hy*hy)` multiplies `(0.5 - q2q2 - q3q3)`).

### Public repositories

Opened through the GitHub API (metadata and README) on 2026-12-25. Stars and dates as shown then.

| Repository | Language, licence | What it does | What it does not test |
| --- | --- | --- | --- |
| xioTechnologies/Fusion (1.8k stars) | C, MIT | Embedded AHRS library based on the revised algorithm in Madgwick's thesis, with acceleration and magnetic rejection. | No noise measurement, no truth comparison or consistency in the repo. |
| Mayitzin/ahrs (741) | Python, MIT | Collection of attitude estimators (complementary, Madgwick, Mahony, EKF and more) for prototyping and teaching. | Library only; no Allan analysis feeding the filters, no NEES. |
| dlaidig/broad (51) | Python, CC BY 4.0 | The BROAD data and example scripts that score two orientation filters with the benchmark metrics. | No Kalman filter, no uncertainty or consistency. |
| rpng/kalibr_allan (665) | MATLAB, no licence file | Allan deviation charts of IMU logs to set noise values for a camera-IMU calibration tool. | Stops at the noise values; does not check whether a filter tuned with them is consistent. |
| ori-drs/allan_variance_ros (705) | C++, BSD-3 | Allan deviation from ROS bag recordings. | Same: noise values only. |
| jaffarrell/AV-Matlab-SW (43) | MATLAB, MIT | Code of the Farrell et al. tutorial: Allan variance to state-space IMU error model. | Simulation of the error model; no attitude benchmark with truth. |
| liviobisogni/quaternion-kalman-filter (62) | MATLAB, MIT | Quaternion indirect Kalman filter with adaptive external-acceleration handling. | No consistency test; noise covariances not taken from a measured Allan curve. |
| AtsushiSakai/PythonRobotics (31k) | Python, custom licence | Teaching code, including EKF localization with landmarks. | No NEES test, no real IMU. |
| rlabbe/Kalman-and-Bayesian-Filters-in-Python (19.6k) | Notebooks, custom licence | Textbook with an EKF robot localization example using range-bearing landmarks. | Teaching examples; no consistency study against measured noise. |
| AnkiiitPawar/robot-localization (0) | Python | EKF, UKF and particle filter on a simulated figure of eight with range-bearing landmarks, NEES over 20 Monte Carlo runs. | Simulation only, noise set by hand, no IMU. |
| applycoding/ekf-gnss-localization (0) | C++, Apache-2.0 | Simulation-only 8-state EKF fusing wheel odometry, z-gyro and simulated GNSS; NEES shows the white-noise model is overconfident under correlated GNSS error. | Simulation only; noise values not measured on a real sensor. |
| doclorenzo/SLAM-Project (7) | MATLAB, no licence | EKF-SLAM and FastSLAM on the UTIAS dataset with trajectory and landmark errors. | No consistency test, no IMU. |
| dlaidig/vqf (338) | C++, Python and MATLAB, MIT | Orientation filter by the BROAD authors; CI checks every implementation against reference outputs. | No consistency (NEES) results in the repository. |
| tyrex-team/benchmarks-attitude-smartphones (43) | MATLAB, CeCILL | Benchmark of attitude filters on smartphone data, with save and resume. | Results are in the paper, not the repository; no NEES. |
| elyarenom3/SLAM (0) | Python, no licence | EKF and graph SLAM on simulation and the UTIAS data, NEES over Monte Carlo runs with a 95 % band, noise fitted on dataset 1 and frozen before testing. | README states that no method is consistent on the real data; no IMU. |

### What the closest work leaves open

1. Allan-variance tools stop at the noise values. The consistency check of a filter tuned with them is left to the user.
2. Student and teaching repos with NEES tests set the filter noise by hand in simulation, so the tuning matches the simulator by construction.
3. Benchmarks with truth (BROAD) score accuracy, not whether the filter's own uncertainty is right. The BROAD example code tunes one gain on all 39 trials and reports means only, with no held-out split or spread.

### Candidate research question

Does a Kalman filter tuned only from Allan-variance noise values measured on a static log stay consistent (passing the NEES test of `docs/DECISIONS.md`, D9) once the sensor moves, and if not, how much must the process noise be inflated, and which part of the error (sensor noise, linearisation, unmodelled acceleration) explains the gap?

This is a candidate research question, not a claim of novelty. The Chen et al. paper above tunes from NEES itself, and textbooks already warn that sensor noise alone does not cover model error. Before any wording stronger than "candidate", a wider search (Google Scholar on "Allan variance" with "NEES" or "filter consistency") goes in this log.

### Decisions this check supports

- Allan variance, all three attitude filters and both EKFs are written from scratch in base MATLAB. Nothing is copied from the repositories above.
- Attitude results use the BROAD error definitions (heading and inclination error) so they can be read against the BROAD paper's case study.
- The robot filter is tested first on simulated runs with known noise (NEES must sit inside its band), then with deliberately wrong noise and unmodelled errors, then on the UTIAS recordings (cited, never redistributed).

## 2026-12-25: public data for the sensor itself

The own phone recordings of the first plan were replaced by the TUM VI benchmark (`docs/DECISIONS.md`, D2). Facts checked on the dataset page and in the files:

- One BMI160 IMU is used throughout: a 111 h static recording (published for noise and random walk parameters) and room sequences with motion-capture truth.
- TUM VI's own configuration lists its Allan values from that recording and then inflates them for camera-IMU calibration: white noise times 2 and bias random walk times 10, "to account for unmodelled effects" (`dso/imu_config.yaml`). This is a practitioner's answer to the second half of the candidate question (how much inflation), given without a consistency test.
- So the candidate question can be tested on the very sensor that was measured: E03 runs the attitude EKF on the rooms with the measured values and with TUM VI's inflated values, and reports the inclination NEES of both against its expected value.
