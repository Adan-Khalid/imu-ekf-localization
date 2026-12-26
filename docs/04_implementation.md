# 4. Implementation

Each block of the [block diagram](03_block_diagram.md) is one subpackage of `src/+fuse`. Everything is base MATLAB, with no toolbox ([DECISIONS](DECISIONS.md) D1).

| Block | Files | Notes |
| --- | --- | --- |
| Quaternions | `+quat/multiply.m`, `conjugate.m`, `unit.m`, `rotate.m`, `to_rotm.m`, `from_rotm.m`, `from_rotvec.m`, `to_rotvec.m`, `from_acc.m`, `from_acc_mag.m`, `interp.m`, `angle.m` | scalar first, sensor to earth (east, north, up); `interp` leaves gaps in the reference as NaN |
| Allan deviation | `+allan/adev.m`, `tau_grid.m`, `fit_noise.m` | overlapping Allan deviation on a logarithmic grid of averaging times; `fit_noise` reads N, B and K and returns NaN for a term whose slope the curve does not show |
| Attitude filters | `+att/gyro_only.m`, `complementary.m`, `madgwick.m`, `madgwick_gravity_error.m`, `madgwick_field_error.m`, `ekf.m`, `heading_update.m` | one call filters a whole recording; the EKF also returns the 3 x 3 attitude covariance of every sample for the NEES |
| Robot filters | `+robot/motion.m`, `range_bearing.m`, `ekf_update.m`, `make_filter.m`, `run_ekf.m`, `dead_reckon.m` | motion and measurement models with their Jacobians; `dead_reckon` gives both baselines (odometry alone, odometry with the gyro) |
| Simulation | `+sim/white_noise.m`, `attitude_motion.m`, `robot_run.m`, `measured_noise.m` | `measured_noise` takes the IMU noise from the TUM VI Allan results, else from the BROAD rest phases, and says which (D17) |
| Data readers | `+data/npy_header.m`, `read_tumvi_static.m`, `tar_members.m`, `read_tumvi_room.m`, `read_broad.m`, `read_utias.m` | each returns the same structure the filters take |
| Evaluation | `+eval/attitude_errors.m`, `rmse.m`, `nees.m`, `attitude_nees.m`, `nees_test.m`, `chi2_quantile.m`, `chi2_band.m`, `t_quantile.m`, `percentile.m` | BROAD's error definitions; the NEES test of D9 |
| Report | `+report/style.m`, `save_figure.m`, `ellipse.m`, `fit_image.m` | one style for every figure, 150 dpi PNGs |
| Utilities | `+util/download.m`, `read_config.m`, `write_csv.m`, `wrap.m`, `root.m` | `download` fetches a whole file or a byte range with `curl` |

## Choices in the code

- **Quantiles without a toolbox.** The chi-square quantile with k degrees of freedom is `2 gammaincinv(p, k/2)` and Student's t comes from `betaincinv`, both base MATLAB. Tests compare them with tabulated values.
- **Attitude EKF.** The state is the orientation quaternion and the gyro bias; the filter works on a 3-element attitude error and resets it into the quaternion after every update. Covariance updates use the Joseph form, which keeps the covariance symmetric and positive. The accelerometer measurement variance is `(Na² fs + accExtra²) / g²` per axis, where `accExtra` is the extra term tuned on real motion.
- **Robot EKF.** The state is `x`, `y`, heading and gyro bias. On the UTIAS recordings a landmark sighting is used only when its normalised innovation is below 13.8, the 99.9 % point of the chi-square distribution with 2 degrees of freedom (`config/utias.json`); the simulated runs use every sighting. `run_ekf` logs the value of every sighting.
- **Missing truth.** Samples where the motion-capture truth is missing give NaN errors and are left out of every score. `attitude_errors` clamps with `min(x, 1, 'includenan')` because a plain `min(NaN, 1)` returns 1, which would turn a missing sample into an error of zero (fixed after the first full run, see [EXPERIMENTS](EXPERIMENTS.md)).
- **Only the bytes needed.** The TUM VI files are large (the static recording is 4.8 GB, each room file 1.3 to 1.6 GB, almost all camera images). The readers fetch byte ranges: the `.npy` header and then a block of rows for the static recording, and the last 16 MiB of each room tar, where `tar_members` finds the IMU and truth files by their tar headers (D18).
- **Seeds.** Every random draw comes from its own `RandStream` with a fixed seed: Allan check seeds 1 to 5, robot test runs from 1001, attitude simulation from 5001, bootstrap seed 7.
- **Studies.** One function per study in `experiments/` (`e01` to `e08`). Each writes its tables to `reports/<area>/` and its figures to `reports/figures/`, and returns nothing with a note file when its data cannot be downloaded, so the step is reported as skipped instead of passing.
- **Pipeline.** `run_all` runs the design table, the tests and the eight studies in order. Each finished step writes a marker with a hash of the code, the settings and its input files; a later run skips a step whose marker matches. In MATLAB Online the reports are copied to MATLAB Drive after every step, so a new session continues where the last one stopped. The run ends with an output check (`reports/logs/run_check_<mode>.txt`).
- **Animation.** The frames of the TUM VI animation are grabbed from a visible figure window with `getframe`, then scaled to 800 pixels wide, because grabbing frames of a hidden figure stalled in MATLAB Online.
