# Data card

Used: TUM VI, BROAD and simulated runs (`docs/DECISIONS.md`, D2). UTIAS is used as a real check for the robot filter, cited and never redistributed (D13). Raw data never goes into git; `data/README.md` gives the download steps.

## 1. TUM VI benchmark: static recording and room sequences of one BMI160 IMU

- **Source:** cvg.cit.tum.de/data/datasets/vi-dataset (read 2026-12-25); paper arXiv:1804.06120 (Schubert, Goll, Demmel, Usenko, Stueckler, Cremers, "The TUM VI Benchmark for Evaluating Visual-Inertial Odometry", IROS 2018).
- **Licence:** the dataset page puts all data under CC BY 4.0 and the accompanying code under BSD-2-Clause. Files are still not copied into this repository; they are downloaded inside the run.
- **Static recording:** `dataset-calib-imu-static2.npy` in `cdn2.vision.in.tum.de/tumvi/imu_static/` (folder listed 2026-12-25, file dated 2018-04-03, a ROS bag of the same data is 28 GB). The dataset page describes it as IMU data only, for the noise and random walk parameters, with the rig standing still for 111 hours. Checked from its header and first rows: NumPy `.npy` version 1, little-endian float64, C order, shape 79,964,381 x 8, 5,117,720,464 bytes; columns time (s from the start), gyro x y z (rad/s), accelerometer x y z (m/s^2), temperature (deg C); time step about 5.016 ms (199.4 Hz). The values are raw: at rest the gyro offsets are about 0.03 rad/s and the accelerometer magnitude about 10.6 m/s^2. Offsets and scale do not change the white-noise and random-walk readings beyond the scale error.
- **Used:** the first 12 h after a 10 min warm-up (quick run: 15 min), about 560 MB by one HTTP range request. An `.md5` is published for the whole file only, so a range cannot be checked against it; the reader checks the header, the row size and increasing time stamps, and the report records the byte range read.
- **Reference values:** every exported sequence carries `dso/imu_config.yaml` with TUM VI's Allan values from the full recording (gyro white noise 8.0e-5 rad/s/sqrt(Hz), gyro random walk 2.2e-6 rad/s^2/sqrt(Hz), accelerometer white noise 1.4e-3 m/s^2/sqrt(Hz), accelerometer random walk 8.6e-5 m/s^3/sqrt(Hz)) and the inflated values it uses for camera-IMU calibration (white noise x2, random walk x10). E01 compares its readings with these.
- **Room sequences:** `dataset-room1_512_16.tar` to `dataset-room6_512_16.tar` in `cdn2.vision.in.tum.de/tumvi/exported/euroc/512_16/` (1.3 to 1.6 GB each, listed 2026-12-25): handheld motion in a room with motion capture. Checked on room 1: the last 16 MiB of the tar hold `dso/imu.txt` (time in ns, gyro rad/s, accelerometer m/s^2, calibrated), `dso/gt_imu.csv` (time in ns, position, quaternion w x y z: pose of the IMU in the motion-capture frame, about 117 Hz, gaps up to about 1 s) and `dso/cam0/times.txt`. `dso/imu.txt` holds one extra interpolated sample at each camera time (20 Hz); without them the rate is 199.4 Hz. The quaternion maps the IMU frame to the motion-capture frame (its rate matches the gyro), and that frame's z axis is within about 0.14 degrees of the gravity direction measured on room 1. Room 1 is 141 s long. There is no magnetometer, so only 6-axis filters run here.
- **Used:** the last 16 MiB of each room tar (about 100 MB for all six). Rooms 1 and 2 tune the gains; rooms 3 to 6 are test only.
- **Limits:** the room sequences are short and start in motion (no rest to measure the gyro bias); samples without truth are not scored. The room data are calibrated and the static recording is raw, which matters only through the scale error.

## 2. BROAD: Berlin Robust Orientation Estimation Assessment Dataset (truth for attitude)

- **Source:** github.com/dlaidig/broad (README read 2026-12-25); paper doi:10.3390/data6070072.
- **Licence:** Creative Commons BY 4.0 (stated in the repository README and the GitHub licence field). Attribution: cite the paper above.
- **Content:** 39 trials of IMU data (accelerometer, gyroscope, magnetometer) with optical motion capture orientation as truth. 23 undisturbed trials (slow and fast rotation, translation, combined motion, some with rest breaks) and 16 disturbed trials (tapping, phone vibration, magnets near and on the sensor, office movement).
- **Format and size:** identical copies in HDF5 (`data_hdf5/`) and MATLAB (`data_mat/`). The `data_mat` folder has 39 `.mat` files plus `trials.json`, 166,382,201 bytes in total (GitHub API listing, 2026-12-25). Only `data_mat/` is needed.
- **Access:** public, no sign-in. Downloaded inside MATLAB Online by the run itself.
- **Version:** commit `7e2f8189bb4a3ac91eae32c69b6bc87f08a6e2ad` of the repository, pinned in `config/broad.json`; every file is downloaded from that commit.
- **Known issue:** repository issue 1 (read 2026-12-25) reports that the C implementation of Madgwick's algorithm used for the published example results has a magnetic reference half the size the paper's equations give; the maintainer agrees at first look. The comparison with the published numbers reproduces that code's behaviour and also reports the report's version (`docs/DECISIONS.md`, D16).
- **Published reference results:** `example_code/out/results_madgwick_average_rmse.json` at the pinned commit: Madgwick with magnetometer, best common `β = 0.12`, mean total RMSE over all 39 trials 4.96 degrees (inclination 2.71, heading 3.92).
- **Read from the files by the run:** the sample rate (`sampling_rate`) and the rest phases (`movement` flag). The length of the rest used for the white-noise estimate is written to `reports/attitude/broad_noise.csv`, and the rest at the start of each trial to `broad_trials.csv`.
- **Reference error:** the optical reference has its own small error, so the errors and NEES measured against it include that error. It is not modelled here.

## 3. UTIAS Multi-Robot Cooperative Localization and Mapping dataset (real check for the robot filter)

- **Source:** asrl.utias.utoronto.ca/datasets/mrclam (page read 2026-12-25); paper doi:10.1177/0278364911398404.
- **Content:** 9 datasets, 5 differential-drive robots, 15 landmarks in a 15 m x 8 m room. Per robot: forward and angular velocity commands at about 67 Hz (commands, not measured wheel odometry), range and bearing to landmarks and robots from a camera, and motion capture truth at 100 Hz (stated accuracy about 1 mm). No IMU or gyroscope.
- **Size:** about 74 MB compressed for all 9 datasets (4 to 17 MB each), plain-text `.dat` files.
- **Files:** `MRCLAM1.zip` to `MRCLAM9.zip` in `ftp://asrl3.utias.utoronto.ca/MRCLAM/` (folder listed 2026-12-25).
- **Licence:** **none stated** on the page; it asks users to cite the IJRR paper. It is used with citation, downloaded inside the run, and the files are never redistributed (`docs/DECISIONS.md`, D13).
- **Limit for this project:** with no IMU and velocity commands in place of wheel odometry, it tests the landmark update, not the IMU part.

## 4. Simulated robot runs (always used)

- Generated by `src/+fuse/+sim` with fixed seeds. The gyro noise (white noise and bias random walk) and the accelerometer white noise are the measured values: the Allan analysis of the TUM VI static recording, or the BROAD rest phases if that is missing (`fuse.sim.measured_noise`). The source used is written to `reports/robot/sim_noise.csv` and `reports/attitude/sim_noise.csv`. Wheel, landmark and magnetometer noise are set in the configs, since no measured sensor of those kinds is in this project.
- Truth is exact, which is what the NEES test needs. A filter set to the simulator's own noise is consistent by construction, so the simulation checks the code and shows what wrongly set noise and unmodelled errors do; the question of measured noise in real motion is answered on BROAD and on the TUM VI rooms.
