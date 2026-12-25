# Learning notes

One section per core module: the maths in short (full derivations in [01_theory.md](01_theory.md)), the design choice, the alternatives I set aside and why, and three questions with short answers.

## 1. Allan deviation (`src/+fuse/+allan/`)

**Maths.** Integrate the rate samples to an angle `θ`, take second differences over clusters of `m` samples, `σ²(τ) = Σ(θ_(k+2m) − 2θ_(k+m) + θ_k)² / (2τ²L)`. White noise falls as `τ^(−1/2)`, rate random walk rises as `τ^(1/2)`, bias instability is the flat floor. Read N at τ = 1 s, K at τ = 3 s, B = σ_min / 0.664.

**Design choice.** Overlapping estimator on a log-spaced grid of cluster sizes. Each noise term is read from every segment whose local slope is within 0.15 of the expected slope, and the median of those readings is kept; if no segment has that slope, the term is reported as missing (NaN) instead of a number read from the wrong part of the curve. Points with fewer than 9 independent clusters are left out of the reading, since their error is above about 25 %. The method is first run on simulated white noise plus rate random walk of known size, and the recovery error is written to `reports/allan/sim_recovery.csv`. Data is analysed on its own time stamps, never interpolated to a new grid, because interpolation would smooth the noise and lower the reading.

**Set aside.**
- Non-overlapping clusters: simpler but wastes data, so the error at long τ is larger.
- A least-squares fit of all noise terms at once: it couples the terms, and a poorly modelled region (such as temperature drift) pulls every term.
- Reading the value at a single point of the curve: one noisy segment can then set the result.

### Questions and short answers

1. *Why integrate first instead of averaging the rate directly?* The cumulative sum makes every cluster average a difference of two integrated values, which gives all overlapping clusters in one vectorised step.
2. *Why does a 2 h log only support τ up to about 800 s?* The relative error is about `1/√(2(K − 1))`; at 800 s a 2 h log holds 9 independent clusters, which gives about 25 %.
3. *What does a slope of +1 at long τ mean?* Rate ramp, usually temperature drift during warm-up, which is why the static log starts after a 10 min warm-up.

## 2. Complementary filter (`src/+fuse/+att/complementary.m`)

**Maths.** Integrate the gyro, then rotate the estimate by the fraction `k = dt/(τ + dt)` of the angle between the measured and predicted gravity directions. This is a first-order low-pass on accelerometer tilt plus a high-pass on the gyro, crossing at `1/(2πτ)`. The design `τ = N_a/(g N_g)` makes the two noise contributions equal.

**Design choice.** The correction is a rotation about the horizontal axis that takes the measured gravity direction towards up, applied on the earth side of the quaternion. Tilt and heading are corrected separately, so a magnetic disturbance cannot tilt the estimate.

**Set aside.**
- Blending Euler angles: breaks near 90 degrees of pitch and mixes axes.
- Mahony's filter (a PI correction): the integral term estimates the bias, but adds a second gain to tune. The bias estimate is left to the EKF here.

### Questions and short answers

1. *What happens if τ is much too small?* The output follows the accelerometer, so linear acceleration shows up as tilt error.
2. *What happens if τ is much too large?* Gyro bias drift is corrected slowly, so the tilt error is about bias × τ.
3. *Why is heading corrected towards +y?* The earth frame is east-north-up, and magnetic north is taken as the y axis (declination is not modelled).

## 3. Madgwick filter (`src/+fuse/+att/madgwick*.m`)

**Maths.** One normalised gradient step per sample on `‖f(q)‖²`, with `f_g = R(q)'e_z − â` and `f_b = R(q)'[b_x 0 b_z]' − m̂`. The gradient is `J'f`; the step is `β ∇f/‖∇f‖` subtracted from the quaternion rate.

**Design choice.** The gravity and field Jacobians are written out and checked against finite differences in `tests/TestAtt.m`. The reference field is rebuilt every sample from the measured field rotated into the earth frame, so only its horizontal direction matters. The paper's north-west-up frame is used inside, and input and output are rotated by 90 degrees about up to stay in east-north-up.

The update order follows the report: the error of the new sample is evaluated at the previous estimate. The first quick run showed what that costs: on noise-free simulated rotation the filter leads the truth by about `|ω| Δt` (0.6 degrees at 1 rad/s and 100 Hz), while every other filter stays exact. A `'predict_first'` option (gyro step, then correction) removes it and is reported as an ablation, so the comparison uses the published filter and still shows how much of its error comes from the order.

**Set aside.**
- A Gauss-Newton step: faster convergence, but needs a matrix inverse per sample and loses the filter's simplicity.
- A fixed reference field: wrong wherever the local dip angle differs.

### Questions and short answers

1. *Why normalise the gradient?* So that β alone sets the correction rate, independent of how large the error is. β is a quaternion rate (1/s); the angle corrected per second is about 2β, because a rotation by angle `α` changes the quaternion by about `α/2`.
2. *What does β trade?* Large β follows the accelerometer and rejects gyro drift faster but lets in motion noise; small β trusts the gyro.
3. *Can the magnetometer tilt the estimate?* Only a little. Rebuilding the reference from the measured field removes the dip mismatch, but when heading is wrong and the field dips, the field error's gradient has a small tilt part, so a magnetic disturbance can still move the tilt.
4. *Why does the report's Madgwick lag in fast rotation, even without noise?* The error of sample `k` is computed at the estimate of step `k − 1`, which is one gyro step behind the measurement, so the correction always pushes towards an orientation one sample ahead. The steady error is about `|ω| Δt`; a higher sample rate or applying the gyro step first removes it.

## 4. Attitude EKF (`src/+fuse/+att/ekf.m`)

**Maths.** Nominal quaternion and bias, with an error state `[δθ; δb]` where the truth is `q ⊗ exp(δθ)`. Prediction `Φ = [R(Δq)', −I dt; 0, I]`, `Q = diag(N_g² dt I, K_b² dt I)`. Accelerometer update `H = [[h]× 0]` with `h = R(q)(3,:)'`, the predicted gravity direction in the sensor frame. Heading update with `m_e = R(q) m`: `H = [[m_e,y, −m_e,x, 0] R(q) [m]× / (m_e,x² + m_e,y²), 0]`, which reduces to `[R(q)(3,:) 0]` only for a level sensor in a horizontal field. Joseph form for the covariance; after each update the error is folded into the nominal state and reset to zero.

**Design choice.** The error-state form keeps the quaternion unit length and the covariance 6×6 and full rank. The accelerometer is used as a unit gravity direction with noise `(N_a² fs + σ_extra²)/g²`, where `σ_extra` covers linear acceleration. Using only the heading of the field keeps a change in field strength from acting on the estimate. The full heading Jacobian keeps the tilt coupling a dipping field creates; dropping it would make the filter overconfident in tilt.

**Set aside.**
- A full-quaternion EKF with a 4×4 attitude covariance: the unit-norm constraint makes that covariance singular.
- An unscented filter: no gain in accuracy at these small errors for more computation.
- A full 3D magnetometer update: lets magnetic disturbance tilt the estimate.

### Questions and short answers

1. *Why is the attitude error defined on the right, `q ⊗ exp(δθ)`?* The gyro measures in the sensor frame, so the error then has the simple transition `R(Δq)'` and the bias enters as `−I dt`.
2. *Why Joseph form?* It keeps `P` symmetric and positive definite with any gain, which a plain `(I − KH)P` does not guarantee in floating point.
3. *Is the bias about the vertical observable without the magnetometer?* Not while the sensor keeps one orientation: gravity says nothing about rotation about the vertical. Once the sensor rotates, the vertical axis moves through different sensor axes, so each sensor-frame bias component becomes observable over time; only rotation about the earth's vertical itself stays unobservable.

## 5. Robot EKF: prediction and update (`src/+fuse/+robot/`)

**Maths.** State `[p_x, p_y, θ, b_g]`. Midpoint motion `p' = p + v dt [cos θ_m, sin θ_m]`, `θ_m = θ + (ω − b_g)dt/2`. `F` and `G` are the Jacobians with respect to the state and to `[v, ω]`; `P ← FPF' + G Q_u G' + Q_b`. The range-bearing model gives a 2×4 `H`; the update uses the innovation with its bearing wrapped to `[−π, π)`, and NIS gating for real data.

**Design choice.** The gyro gives the heading rate and the filter estimates its bias; the wheels give the speed. Input noise enters through `G`, so it is set in sensor units (m/s, rad/s/√Hz), and the gyro values are read from the Allan analysis (`fuse.sim.measured_noise`). Since the simulator uses the same measured values, the correctly set case is consistent by construction; the useful results are the mis-set and mismatch cases. Landmarks are known (localization, not mapping).

**Set aside.**
- Euler integration at the start heading: the heading itself is still exact, but the position moves along the start heading instead of the mean heading of the step, a chord error of about `v ω dt²/2` per step on a turn, which the midpoint form removes to first order.
- EKF-SLAM: the landmarks are surveyed in both the simulation and the UTIAS data, so estimating them adds states without a question to answer here.
- A particle filter: handles non-Gaussian errors but its consistency is harder to test, and NEES is the question.

### Questions and short answers

1. *Why does the gyro bias appear in `F`?* The heading rate is `ω − b_g`, so the bias moves the heading by `−dt` and the position through the midpoint heading.
2. *Why wrap only the bearing part of the innovation?* Range has no wrap-around; a bearing innovation of 359 degrees is really −1 degree.
3. *What does the NIS gate protect against?* A landmark matched to the wrong label gives a large innovation, which would pull the estimate far away; the gate skips it.

## 6. The NEES test (`src/+fuse/+eval/`)

**Maths.** `NEES = e'P⁻¹e` is chi-square with `n` degrees of freedom for a consistent filter. At one step, `M ×` the mean over `M` independent runs is chi-square with `nM` degrees of freedom, so the per-step 95 % band is `[χ²(0.025, nM), χ²(0.975, nM)]/M`, and about 95 % of the steps should be inside it. The overall test takes each run's time-averaged NEES as one independent sample and passes when the 95 % t-interval of their mean contains `n`. Quantiles: `2 gammaincinv(p, k/2)` and `t` from `betaincinv`.

**Design choice.** NEES is reported for correctly set noise (a code check), for process noise set too small and too large, for measurement noise set too small, and for a realistic mismatch the filter does not model. A grid of separate process and measurement scales shows which of the two matters more. In simulation the true initial gyro bias is drawn from the filter's own prior in every run, so the start is consistent too. The attitude test uses the inclination part (2 degrees of freedom) for real data, so a heading offset in the reference does not dominate. The test itself is checked on an exact linear Kalman filter in `tests/TestEval.m`.

**Set aside.**
- RMSE alone: says how large the error is but not whether the filter knows it.
- NIS only: needs no truth but mixes estimation and measurement error; it is kept for the real data, where the reference is not perfect.

### Questions and short answers

1. *What does a mean NEES of 3n tell you?* The real errors are about √3 times larger than the filter believes, so it is overconfident and will reject good measurements or trust bad ones.
2. *Why not use one chi-square band for the mean over all steps and runs?* Errors at nearby time steps are correlated, so that band treats thousands of dependent values as independent and is far too narrow: a correct filter fails it most of the time. Run means are independent, so the t-interval on them is valid.
3. *Why use `gammaincinv`?* A chi-square variable with `k` degrees of freedom is a gamma variable with shape `k/2` and scale 2, and `gammaincinv` is in base MATLAB, so no toolbox is needed.

## 7. Reading only the bytes needed (`src/+fuse/+data/`)

**Format.** A `.npy` file is a 6-byte magic string, a version, a header length and a short text header (`descr`, `fortran_order`, `shape`), then the raw array. For `'<f8'`, C order and shape `N x 8`, row `i` starts at byte `offset + 64 (i - 1)`, so the first `n` rows are the byte range `offset` to `offset + 64n - 1`. A tar file is a sequence of 512-byte headers (name, size in octal, the magic `ustar` at byte 258), each followed by its data padded to whole 512-byte blocks.

**Design choice.** `fuse.util.download` passes a byte range to curl (`-r A-B`, or `-r -N` for the last N bytes) and checks the size it got. The static reader fetches the header, checks the layout, then one range of whole rows, and reads it in blocks of a million rows to limit memory. The room reader fetches the last 16 MiB of a tar; tar files are a whole number of blocks, so that cut falls on a block boundary and `fuse.data.tar_members` can step block by block until it meets a header. In TUM VI's `dso/imu.txt` one sample per camera frame is interpolated; those time stamps are listed in `dso/cam0/times.txt` and are removed, so the filters see only real samples. The truth is interpolated to the IMU times and left empty across its gaps.

**Set aside.**
- Downloading whole files: about 14 GB for data the studies never read.
- The ROS bags: larger again, and they need ROS tools.
- Interpolating the IMU to the truth times: it would smooth the noise the filters are set from.

### Questions and short answers

1. *Why can the reader not check the md5 of the static file?* The published md5 covers all 4.8 GB; a part has no published checksum. The reader checks the header, the row size and increasing time stamps instead, and the report records the byte range.
2. *What goes wrong if the extra camera-time samples stay in?* The time step is no longer constant (some steps are under 1 ms), so a filter that uses a fixed `dt` integrates the gyro over the wrong time, and the Allan reading of that stream would be wrong too.
3. *Why is a 16 MiB cut of the tar safe?* The archive length is a multiple of 512 bytes, so a cut a multiple of 512 bytes from the end starts on a block boundary; any partial member at the start is skipped until the first header.
