# Data card

Used: the phone, BROAD and simulated runs (`docs/DECISIONS.md`, D2). UTIAS is used as a real check for the robot filter, cited and never redistributed (D13). Raw data never goes into git; `data/README.md` gives the download and recording steps.

## 1. Own phone IMU, logged with MATLAB Mobile

- **What:** accelerometer (m/s^2), gyroscope (rad/s) and magnetometer (microtesla) of one phone, logged by the MATLAB Mobile app and saved as `.mat` files to `MATLAB Drive/MobileSensorData` (default name `sensorlog_<date>_<time>`). Device axes: z points out of the screen when the phone lies face up.
- **Source checked (2026-12-25):** MathWorks documentation pages "Sensor Data Collection with MATLAB Mobile", "Log Sensor Data Locally" and "Use Logged Sensor Data" (mathworks.com/help/matlabmobile). Logging works with or without a network connection; logs upload to MATLAB Drive.
- **Not stated in the documentation, to check with a 10 s test log:** the allowed sample rates and the maximum, any limit on log length or file size, the variable names and layout inside the `.mat` file, and timestamp jitter. On iOS, background logging covers position only, so the screen must stay on during a log.
- **Licence:** recordings made by the author; released with the code under the repository licence only if the author decides to publish them (they contain no personal data beyond sensor readings; position logging stays off).
- **Planned recordings:** one static log of about 2 hours (Allan variance; length derived in `design/design_calculations.m`) and a set of short rotation logs with rest poses of known angle (attitude check). Steps in `data/README.md`.
- **Truth:** only at rest, from the known geometry of the poses (faces of a rectangular box), about 1 degree, set by how square the box and table edge are.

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

- Generated by `src/+fuse/+sim` with fixed seeds. The gyro noise (white noise and bias random walk) and the accelerometer white noise are the measured values: the phone's Allan analysis, or the BROAD rest phases when there is no phone log (`fuse.sim.measured_noise`). The source used is written to `reports/robot/sim_noise.csv` and `reports/attitude/sim_noise.csv`. Wheel, landmark and magnetometer noise are set in the configs, since no measured sensor of those kinds is in this project.
- Truth is exact, which is what the NEES test needs. A filter set to the simulator's own noise is consistent by construction, so the simulation checks the code and shows what wrongly set noise and unmodelled errors do; the question of measured noise in real motion is answered on BROAD.
