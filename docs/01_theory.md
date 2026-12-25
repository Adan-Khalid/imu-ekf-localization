# 1. Theory

This page sets out the models every block uses. Symbols match the code.

## 1.1 Frames and quaternions

- Earth frame: east, north, up (ENU). Gravity is `[0 0 -g]`, so a resting accelerometer reads `+g` along up.
- Sensor frame: the axes of the IMU.
- A unit quaternion `q = [w x y z]` (scalar first, Hamilton product) maps sensor to earth: `v_e = R(q) v_s`.
- Kinematics: `q_dot = 1/2 q ⊗ [0, ω]`, with `ω` the body rate in the sensor frame. One sample step uses the exact rotation `q_k = q_(k-1) ⊗ exp(ω_k dt)`, where `exp` turns a rotation vector into a quaternion.

Code: `src/+fuse/+quat/`. Tests: `tests/TestQuat.m`.

## 1.2 Sensor models

| Sensor | Model | Noise terms |
|---|---|---|
| Gyro | `ω_m = ω + b + n_g`, `b_dot = n_b` | white `n_g` with density `N_g` (rad/s/√Hz), bias random walk `n_b` with density `K_b` (rad/s/√s) |
| Accelerometer | `a_m = R(q)' ([0 0 g]' + a_lin) + n_a` | white `n_a` with density `N_a` (m/s²/√Hz); `a_lin` is the linear acceleration in the earth frame, which the filter does not model |
| Magnetometer | `m_m = R(q)' m_e + d + n_m` | `d` is local disturbance; only the heading of `m_m` is used |
| Wheels | `v_m = v (1 + s_v) + n_v` | `s_v` is scale error and slip |
| Landmark sensor | `r = ‖l − p‖ + n_r`, `φ = atan2(l_y − p_y, l_x − p_x) − θ + n_φ` | `σ_r`, `σ_φ` |

A white noise density `N` becomes a per-sample standard deviation `N √fs`.

## 1.3 Allan deviation

For rate samples `x_k` at `fs`, let `θ` be their running integral divided by `fs` (starting at zero). For a cluster of `m` samples, `τ = m/fs` and

```
σ²(τ) = Σ (θ_(k+2m) − 2 θ_(k+m) + θ_k)² / (2 τ² L)
```

with `L` the number of terms (overlapping form). On a log-log plot each noise has its own slope:

| Noise | Slope | Read at | Value |
|---|---|---|---|
| White (angle random walk for a gyro) | −1/2 | τ = 1 s | `N = σ(1)` |
| Bias instability | 0 | the flat minimum | `B = σ_min / 0.664` |
| Rate random walk | +1/2 | τ = 3 s | `K = σ(3)` |

The relative error of `σ(τ)` from a log of `K_c` independent clusters is about `1/√(2(K_c − 1))`. A 25 % error needs `K_c = 9`, so reading out to `τ = 800 s` needs `9 × 800 s = 2 h` of static data.

Code: `src/+fuse/+allan/`. Tests: `tests/TestAllan.m` (white noise and random walk of known size).

## 1.4 Complementary filter

The gyro is good at high frequency and drifts slowly. The accelerometer gives tilt without drift but is noisy and is disturbed by motion. A first-order complementary filter integrates the gyro and, at each sample, turns the estimate a fraction `k = dt/(τ + dt)` of the way to the accelerometer tilt. The tilt error then follows a low-pass on the accelerometer and a high-pass on the gyro, crossing over at `f_c = 1/(2π τ)`.

Choosing `τ` from the noise: the gyro adds angle noise `N_g √τ` over one time constant, and averaging the accelerometer over `τ` leaves `(N_a/g)/√τ`. They are equal at

```
τ* = N_a / (g N_g)
```

With a magnetometer, heading is pulled towards magnetic north (+y in ENU) in the same way.

Code: `src/+fuse/+att/complementary.m`.

## 1.5 Madgwick filter

Madgwick (2010 report; 2011 conference paper) writes the mismatch between predicted and measured directions as a function of the quaternion and takes one normalised gradient step per sample:

```
f_g(q) = R(q)' e_z − â                 (gravity)
f_b(q) = R(q)' [b_x 0 b_z]' − m̂         (field, north-west-up frame)
q_dot = 1/2 q ⊗ [0, ω] − β ∇f / ‖∇f‖,   ∇f = J' f
```

`J` is the 3×4 Jacobian of `f` with respect to `q`. The reference field `[b_x 0 b_z]` is the measured field rotated into the earth frame with its horizontal part put on the north axis (`b_x = √(h_x² + h_y²)`, `b_z = h_z`). This removes most of the magnetometer's effect on tilt, but not all of it: with a dipping field, a heading error leaves a residual whose gradient also has a tilt component, so a magnetic disturbance can still tilt the estimate a little.

`β` is a quaternion rate (1/s); the angle it corrects per second is about `2β`. The report's example code sets `β = √(3/4) ω_β`, with `ω_β` the gyro measurement error in rad/s on each axis (its example uses 5 deg/s). Here `ω_β` is the per-sample gyro white noise `N_g √fs` from the Allan curve. This design value is small for a consumer IMU, so it trusts the gyro almost fully; the BROAD tuning trials show how far the best `β` is from it, and the gap is a result, not a fault of either value.

**Update order.** In the report, the error of sample `k` is evaluated at the estimate of step `k − 1`, before the gyro step of sample `k` is applied. That estimate is one sample old, so in fast rotation the filter leads the truth by up to `|ω| Δt` even with perfect sensors: about 0.6 degrees at 1 rad/s and 100 Hz, about 0.2 degrees at BROAD's 286 Hz. `tests/TestAtt.m` checks this bound on noise-free motion. `fuse.att.madgwick(..., 'predict_first')` applies the gyro step first and evaluates the error at that prediction, which removes the lag; it is reported on BROAD as an ablation, and every other Madgwick result keeps the report's order.

The open-source C code of the filter, used for the BROAD benchmark's published numbers, builds a reference field half as large as these equations (`_2bx = √(h_x² + h_y²)` multiplies `(0.5 − q_y² − q_z²)`). `fuse.att.madgwick(..., 'original_code')` reproduces it for that comparison only.

Code: `src/+fuse/+att/madgwick*.m`. The Jacobians are checked against finite differences in `tests/TestAtt.m`.

## 1.6 Attitude EKF (multiplicative error state)

The nominal state is `q` and the gyro bias `b`. The filter keeps the covariance of a small error `δx = [δθ; δb]`, with the true attitude `q ⊗ exp(δθ)`. This keeps the quaternion unit length and the covariance 6×6.

Prediction over one sample, with `Δq = exp((ω_m − b) dt)`:

```
Φ = [ R(Δq)'   −I dt ]       Q = diag(N_g² dt I, K_b² dt I)
    [ 0          I   ]
P ← Φ P Φ' + Q
```

Accelerometer update: the predicted unit gravity in the sensor frame is `h = R(q)(3,:)`, and to first order `h(δθ) = h + [h]× δθ`, so

```
H_a = [ [h]×  0 ],   R_a = (N_a² fs + σ_extra²) / g² I
```

`σ_extra` covers linear acceleration the model does not include.

Magnetometer heading update: rotate the measured field into the earth frame, `m_e = R(q) m_m`, and use only its heading:

```
ν = wrap(π/2 − atan2(m_e,y, m_e,x))
H_m = [ [m_e,y  −m_e,x  0] R(q) [m_m]× / (m_e,x² + m_e,y²)   0 ]
```

The first block follows from `m_e(q ⊗ exp(δθ)) ≈ m_e − R(q) [m_m]× δθ` and the derivative of `atan2`. With a level sensor and a horizontal field it reduces to `R(q)(3,:)`, a pure heading row. With a dipping field it also has tilt terms: a tilt error moves the measured heading, and a filter that ignores this is overconfident. `fuse.att.heading_update` computes it; `tests/TestAtt.m` checks it against finite differences.

Each update uses `K = P H' S⁻¹`, folds `δθ` into `q` and `δb` into `b`, and updates `P` in Joseph form, `(I − KH) P (I − KH)' + K R K'`, which stays symmetric and positive.

Code: `src/+fuse/+att/ekf.m`.

## 1.7 Robot EKF

State `x = [p_x, p_y, θ, b_g]`. Inputs: wheel speed `v` and gyro rate `ω`. Midpoint motion model with `u = ω − b_g` and `θ_m = θ + u dt/2`:

```
p_x' = p_x + v dt cos θ_m
p_y' = p_y + v dt sin θ_m
θ'   = θ + u dt
b_g' = b_g
```

`F = ∂x'/∂x` and `G = ∂x'/∂[v, ω]` are written out in `src/+fuse/+robot/motion.m`. The input noise is `Q_u = diag(σ_v², N_g²/dt)` and the bias walk adds `K_g² dt` to the bias variance:

```
P ← F P F' + G Q_u G' + Q_b
```

Landmark update (range and bearing to a known landmark `l`), with `d = l − p` and `q = ‖d‖²`:

```
H = [ −d_x/√q   −d_y/√q    0   0 ]
    [  d_y/q    −d_x/q    −1   0 ]
```

A measurement whose innovation test `NIS = ν' S⁻¹ ν` exceeds a gate is skipped (used for the real data, where wrong landmark labels occur).

Code: `src/+fuse/+robot/`. Jacobians checked against finite differences in `tests/TestRobot.m`.

## 1.8 Consistency: the NEES test

A filter is consistent when its covariance matches its real error. With the error `e_k` (truth minus estimate) and the filter's `P_k`,

```
NEES_k = e_k' P_k⁻¹ e_k
```

is chi-square with `n` degrees of freedom when the filter is consistent (and the errors are Gaussian), so its mean is `n`. Two tests use `M` independent Monte Carlo runs:

1. **Per step.** At one step the runs are independent, so `M × (mean NEES over runs)` is chi-square with `nM` degrees of freedom, with the two-sided 95 % band `[χ²(0.025, nM), χ²(0.975, nM)] / M`. About 95 % of the steps should lie inside it.
2. **Overall.** Steps within one run are correlated, so the band above cannot be applied to the mean over all steps and runs (it would treat thousands of correlated values as independent and be far too narrow). Instead, each run's time-averaged NEES is one independent sample. The filter passes when the 95 % t-interval of their mean, `x̄ ± t(0.975, M−1) s / √M`, contains `n`.

`tests/TestEval.m` checks both on an exact linear Kalman filter: it must pass, and the same errors scaled by 4 must fail. A mean above `n` means the filter is overconfident (its covariance is too small); below means it is too cautious. For attitude the error is `δθ = log(conj(q_est) ⊗ q_true)`, three degrees of freedom; the inclination part alone (heading removed) has two.

Quantiles use base MATLAB: `χ²(p, k) = 2 gammaincinv(p, k/2)`, and the t quantile from the inverse incomplete beta function, `t(p, k) = √(k (1/I⁻¹(2(1−p); k/2, 1/2) − 1))`.

Code: `src/+fuse/+eval/`. Tests: `tests/TestEval.m`.

## 1.9 Error metrics for real orientation data

The orientation error in the earth frame is `q_d = q_est ⊗ conj(q_ref)`. Following the BROAD benchmark (Laidig et al., 2021):

- heading error `2 atan(|z_d / w_d|)`
- inclination error `2 acos(√(w_d² + z_d²))`
- total error `2 acos(|w_d|)`

All three are computed only during the movement phases of each trial.
