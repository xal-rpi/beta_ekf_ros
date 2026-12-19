# beta_ekf_ros

ROS 2 wrapper around the existing PX4-Drive `BetaEKF`. The estimator and
CasADi-generated model are compiled directly from
`src/modules/simple_sub_pub`; this package does not copy or modify them.

## Build

From the PX4-Drive repository root:

```sh
source /opt/ros/humble/setup.bash
colcon build \
  --packages-select beta_ekf_ros \
  --cmake-args \
    -DBETA_EKF_CORE_DIR="$PWD/src/modules/simple_sub_pub"
source install/setup.bash
```

The CMake option can be omitted when the package remains under
`PX4-Drive/ros2/beta_ekf_ros`.

## Run

```sh
ros2 run beta_ekf_ros beta_ekf_node
```

All topics are private and can be remapped. The default interfaces are:

- Input `/EGO/sensors/control_state/control_state` (`bng_msgs/BngVehicleStateMsg`), representing the live BeamNG vehicle plant state.
- Output `~/state` (`beta_ekf_ros/BetaEkfState`).
- Output `~/odometry` (`nav_msgs/Odometry`).
- Output `~/beta` (`std_msgs/Float32`).
- Output `casadi_ekf/debug` (`beta_ekf_ros/BetaEkfDebug`), debug outputs with the same stamp as `~/state`.
- Service `~/reset` (`std_srvs/Trigger`).

The node initializes from the first valid vehicle-state sample. Its timer calls
the EKF predict step at `loop_rate_hz`, which defaults to 200 Hz. Until a valid
vehicle-state message arrives, the process-model inputs remain at their zeroed
initial values.

## Loop and measurement rate

`measurement_fuse_ratio` uses the same accumulator approach as PX4's
`SimpleSubPub::shouldFuseSensor()`:

- `1.0`: fuse every newly received measurement set.
- `0.5`: fuse approximately every second measurement set.
- `0.1`: fuse approximately every tenth measurement set.
- `0.0`: disable measurement fusion while prediction continues.

With fresh measurements available on every 200 Hz loop, ratios `1.0`, `0.5`,
and `0.1` correspond to approximately 200, 100, and 20 Hz. If a sensor publishes
more slowly than the loop, the effective fusion rate is its publish rate
multiplied by the ratio. A skipped sample is discarded rather than fused later.

The ratio can be changed while the node is running:

```sh
ros2 param set /beta_ekf measurement_fuse_ratio 0.5
```

Changing `loop_rate_hz` or a topic-name parameter requires restarting the node.

GPS velocity and gyro fusion can also be enabled independently with
`fuse_gps_velocity` and `fuse_gyro`. These are re-read every loop, so they can
be switched with `ros2 param set` while the node runs. (The rear wheel speed is
a process-model input, not a fused measurement; see below.)

## Changing topics or message types

The following startup parameters select topic names:

- `vehicle_state_topic`
- `state_topic`
- `odometry_output_topic`
- `beta_topic`

For example:

```sh
ros2 run beta_ekf_ros beta_ekf_node --ros-args \
  -p loop_rate_hz:=200.0 \
  -p measurement_fuse_ratio:=0.5 \
  -p vehicle_state_topic:=/EGO/sensors/control_state/control_state
```

ROS topic types are fixed at compile time. If the eventual inputs use different
message types, edit only the clearly marked subscription-adapter section and
its callbacks in `beta_ekf_node.cpp`; the fixed-rate estimator loop can remain
unchanged.

## Frames and units

ROS messages use ENU world and FLU body axes. The wrapper converts those data
to the EKF API's NED world and FRD body convention. The live BeamNG state is
provided as body-frame velocity and orientation quaternion. Inputs use SI units:
rear wheel speed in m/s, steering in radians, and normalized brake in the
inclusive range `[0, 1]`.

## Rear wheel speed as process-model input

The process model takes the **measured rear wheel speed** (mean of `w_rl`,
`w_rr`) as an input, `u = [rear_wheelspeed_ms, roadwheel_angle, brake]`. The
rear wheel torque estimate is not used, and the state has no wheel speed
(9 states: `[pos_e, pos_n, psi, vx, vy, yaw_rate, fcog_x, fcog_y, mu_scale]`).
The wheel speed sets the rear slip ratio, which drives the rear tire forces and
from there `vx`, `vy`, `yaw_rate` and `fcog_x/y`. This removes the effect of
torque-input errors on the estimate. The export switch is `WHEEL_SPEED_INPUT`
in `process_model_and_jacobians_export.ipynb` (`XAL_WHEEL_SPEED_INPUT` in
`generated/xal_ekf_dimensions.h`). Equations and the reasoning are in
[docs/reports/2026-11-12_wheel_speed_input_plan.md](docs/reports/2026-11-12_wheel_speed_input_plan.md).

| Parameter | Default | Meaning |
|---|---|---|
| `wheel_speed_scale` | 1.019 | Radius correction `s_w` applied to the measured wheel speed before predict (live). |
| `tuning.sigma_wheel_speed_input` | 0.1 m/s | Wheel-speed input noise, added to the covariance as `G·σ²·Gᵀ` |
| `tuning.sigma_steer_input` | 0.005 rad | Steering input noise, same treatment |

**Calibrate `wheel_speed_scale`** on every vehicle / tire change. A wheel
speed that reads 1.9 % low (as on the BeamNG UTV) is a constant −1.9 % slip,
which the model turns into a false braking force of about 1–1.5 kN in straight
driving:

```sh
python3 docs/analysis/calibrate_wheel_speed_scale.py <bag_dir>
ros2 param set /beta_ekf wheel_speed_scale 1.0194
```

The script takes the median of `vx / w_rear` over straight, near-constant-speed,
low-throttle samples. Run 004: 1.0194.

Every `BetaEKFTuning` member is available under the `tuning.*` parameter
namespace. The `tuning.*` parameters are re-read on every estimator loop, so
they can be changed live with `ros2 param set`. Topic names and `loop_rate_hz`
still require a restart.

## Tuning

### Process noise (`tuning.q_*`)

Continuous noise intensities, multiplied by `dt` internally. Larger values make
the state follow the measurements faster and trust the model less.

| Parameter | Default | State |
|---|---|---|
| `tuning.q_pos_e`, `tuning.q_pos_n` | 0.01 | position |
| `tuning.q_psi` | 0.01 | heading |
| `tuning.q_vx`, `tuning.q_vy` | 0.5 | body velocity |
| `tuning.q_yaw_rate` | 0.1 | yaw rate |
| `tuning.q_delta_fx`, `tuning.q_delta_fy` | 1.0 | filtered specific forces (`fcog_x`/`fcog_y`) |

The `mu_scale` process noise is fixed in code at `1e-4 * dt`.

### Measurement noise (`tuning.r_*`)

Measurement variances. Smaller values mean the sensor is trusted more.

| Parameter | Default | Measurement |
|---|---|---|
| `tuning.r_vx`, `tuning.r_vy` | 0.8 (m/s)² | GPS body velocity |
| `tuning.r_yaw_rate` | 0.01 (rad/s)² | gyro z |
| `tuning.r_accel_x`, `tuning.r_accel_y` | 1.0 (m/s²)² | accelerometer |
| `tuning.r_beta` | (10°)² | sideslip (when fused) |

`tuning.gate_gamma_max` (default 1600) is the Mahalanobis innovation gate, and
`tuning.v_min` (default 0.3 m/s) is the minimum speed for beta fusion.
Accelerometer fusion is always on; GPS velocity and gyro are switched with the
`fuse_*` parameters.

> **Note:** `I_mu` (below) scales with `1/R`. After changing any `r_*` value or
> `measurement_fuse_ratio`, re-check `I_mu_low` / `I_mu_high`.

### Observability-aware `mu_scale` update

`mu_scale` is the tire-road friction scale. It multiplies both the lateral
(`fiala_mu`) and the longitudinal (`fiala_mu_x`) friction of the exported model,
so one state represents the whole friction ellipse. This is selected at export
time with `SCALE_LONGITUDINAL_FRICTION` in `process_model_and_jacobians_export.ipynb`
and recorded as `XAL_MU_SCALE_LONGITUDINAL` in `generated/xal_ekf_dimensions.h`
(and `mu_scale_targets` in the metadata). Friction is only observable when the
tires work hard, so the `mu_scale` correction is weighted by how much friction
information the measurements carry.

> **History / caution:** scaling both directions was tried before the
> model-validity domain existed. Hard braking and full-throttle launches then
> biased `mu_scale` to about 1.4 on asphalt (front brake force under-predicted
> when the front wheels lock; torque estimate at `torque_max`; rear tire
> saturating early). Those phases are now blocked by the validity domain (γ >
> `mu_domain_gamma_max` or front lock), so enable `tuning.mu_domain_enable`
> together with `tuning.mu_obs_enable`. Whether the longitudinal information
> *inside* the domain points to the right friction has **not yet been
> validated**. A launch-specific failure (torque input too high → saturated
> rear tire → `mu_scale` pulled down) and its fixes are analysed in
> [docs/reports/2026-11-06_mu_x_launch_issue.md](docs/reports/2026-11-06_mu_x_launch_issue.md).
Once per loop:

1. The friction sensitivity `ξ = ∂x/∂mu_scale` is propagated with the model
   Jacobian and corrected by `(I − K H)` after each accepted fusion.
2. The information `I_mu = Σ (Hξ)ᵀ R⁻¹ (Hξ)` is summed over the accepted
   fusions, then low-pass filtered: `Ī = λ·Ī + (1 − λ)·I_mu`.
3. The confidence is
   `q_mu = clip((Ī − I_mu_low) / (I_mu_high − I_mu_low), 0, 1)` and
   `c_mu = 1 / (1 + exp(−a·(q_mu − 0.5)))`.
4. When enabled, only the `mu_scale` row of the Kalman gain is multiplied by
   `c_mu`; the existing Joseph covariance update keeps state and covariance
   consistent. P_mu is then floored at
   `P_min = p_high − c_mu·(p_high − p_low)`.

| Parameter | Default | Meaning |
|---|---|---|
| `tuning.mu_obs_enable` | false | Turns on gain scaling and the P_mu floor. `i_mu`, `i_mu_filt` and `c_mu` are always computed and published. |
| `tuning.mu_obs_lambda` | 0.99 | Low-pass factor; time constant ≈ `dt / (1 − λ)` ≈ 0.5 s at 200 Hz |
| `tuning.I_mu_low` | 0.0 | `i_mu_filt` level of low-information driving (c_mu ≈ 0) |
| `tuning.I_mu_high` | 1.0 | `i_mu_filt` level of informative maneuvers (c_mu ≈ 1). Must be > `I_mu_low`. |
| `tuning.mu_confidence_sigmoid_a` | 10.0 | Sharpness of the transition. Must be > 0. With a = 10, c_mu goes from 0.007 to 0.993; with a = 4, from 0.12 to 0.88. |
| `tuning.mu_obs_p_high` | 0.25 | P_mu floor at c_mu = 0 |
| `tuning.mu_obs_p_low` | 1e-3 | P_mu floor at c_mu = 1 |
| `tuning.mu_initial_value` | 1.0 | `mu_scale` at every (re)initialization, applied at the next reset. Together with a frozen confidence (see the fixed-friction replays) it holds a chosen friction. |
| `tuning.mu_initial_variance` | 0.25 | P_mu at every (re)initialization, applied at the next reset. 0.25 (σ = 0.5) lets the first informative maneuver move `mu_scale` a lot; a value near the settled P_mu (e.g. 0.002) avoids that. |
| `tuning.mu_update_min_speed` | 2.0 m/s (`XAL_LOW_SPEED_V_HI`) | No `mu_scale` update at or below this planar speed: `c_mu` is multiplied by `w_speed` = 0. Below it the slip ratio is ill-conditioned and the low-speed blend is active. 3.0 removes the launch transient seen in the donut runs. |

Invalid values are clamped (`I_mu_high` to `I_mu_low + 1e-9`, `a` to `1e-3`),
and the node prints a throttled warning.

Recommended procedure:

1. Keep `tuning.mu_obs_enable` false. Record `/casadi_ekf/state` while driving
   straight, mild cornering, aggressive cornering, and hard acceleration and
   braking.
2. Plot `i_mu_filt` on a log scale. Set `I_mu_low` to the straight-driving
   level and `I_mu_high` to the level held during clearly informative maneuvers.
3. Read the settled `variance[8]` (P_mu) from the same run; call it P_base.
4. Set `tuning.mu_obs_p_high ≈ P_base` and `tuning.mu_obs_p_low ≈ 0.1·P_base`.
   **Do not leave `p_high` at 0.25.** That keeps P_mu large, which makes
   `mu_scale` jumpy and lets it absorb model mismatch (observed: `mu_scale`
   ≈ 2.0 on asphalt). Setting both to 0 disables the floor.
5. Enable `tuning.mu_obs_enable`, reset the filter, and compare `mu_scale` with
   the disabled run.

Because `mu_scale` also scales longitudinal friction, rear wheel slip during
acceleration and braking carries friction information as well as cornering
(the front axle contributes under braking only when it reaches its friction
circle, since its brake law uses `mu_y`). Re-check `I_mu_low` / `I_mu_high`
whenever the export switch changes; the lateral-only levels measured in
run 089 (`i_mu_filt` ≈ 0.03 in the valid window) are a lower bound. With the
wheel speed as an input there is no wheel-speed channel: in the run 004 donut
`i_mu_filt` is ≈ 6 in the steady slide (≈ 9.5 with the torque input), carried
mostly by accel x (78 %).

```sh
ros2 param set /beta_ekf tuning.I_mu_low 0.0
ros2 param set /beta_ekf tuning.I_mu_high 0.8
ros2 param set /beta_ekf tuning.mu_confidence_sigmoid_a 10.0
ros2 param set /beta_ekf tuning.mu_obs_enable true
ros2 service call /casadi_ekf/reset std_srvs/srv/Trigger
```

### Model-validity domain (`tuning.mu_domain_*`)

`I_mu` measures how strongly friction affects the model, not whether the model
is right. Friction matters most when tires slide (spins, lock-ups, hard braking
in a turn), and that is exactly where the vehicle model is wrong. Without a
validity check these maneuvers dominate the `mu_scale` update.

The domain check sets a weight `w_domain` that multiplies `c_mu` (the gain
only; the P_mu floor keeps using the information-based confidence, so frozen
periods do not inflate P_mu). `w_domain = 0` while any of these holds, and for
`mu_domain_hold_s` afterwards:

- either axle's tire utilization `gamma_domain` > `mu_domain_gamma_max`.
  γ is evaluated at a cautious `mu_scale − 2·√P_mu`, so an over-estimated
  `mu_scale` cannot hide saturation;
- the front wheels lock: measured front slip `kappa_front` <
  `−mu_domain_kappa_lock` (the model has no front wheel-speed state);
- the vehicle is not moving forward (`vx ≤ 0.5 m/s`).

γ is normalized by friction (γ = 0.8 means 80 % of the available grip on any
surface), so these limits are not specific to asphalt.

| Parameter | Default | Meaning |
|---|---|---|
| `tuning.mu_domain_enable` | false | Turns the domain check on |
| `tuning.mu_domain_gamma_max` | 0.85 | Upper tire-utilization limit |
| `tuning.mu_domain_kappa_lock` | 0.3 | Front-lock slip threshold |
| `tuning.mu_domain_hold_s` | 0.5 s | Hold time after leaving the domain |

The defaults come from validation run 089 (techground asphalt, `mu_scale` held
at 1.0). Up to γ ≈ 0.8 the model fits well (normalized fit error 0.3, best-fit
`mu_scale` 1.10 [1.05–1.15]). At saturation (γ ≈ 1) the fit error is about
6× larger and the best-fit `mu_scale` is wrong (0.75). After saturation the fit
recovers within 0.3 s. Below γ ≈ 0.6 friction has no measurable effect on the
model, so `I_mu` is low there anyway.

```sh
ros2 param set /beta_ekf tuning.mu_domain_enable true
```

The scripted validation sequence that produced these numbers is in
`python_src/beamng_open_loop_control.ipynb` (last cell). The full analysis,
with figures, is in [docs/reports/2026-11-05_mu_domain_validation.md](docs/reports/2026-11-05_mu_domain_validation.md).

### Slip-dependent tire-force process noise (`tuning.q_force_*`)

The Fiala specific-force prediction has an error whose size depends on the rear
normalised combined slip ρ and is similar across asphalt, sand and snow
([docs/reports/2026-12-03_fiala_sigma_vs_rho.md](docs/reports/2026-12-03_fiala_sigma_vs_rho.md)).
This option tells the filter about that error at its source, a 2-D specific-force
disturbance `w_f = [δf_x, δf_y]` (body FLU), instead of leaving it to `mu_scale`.
`Q_μ` is not changed. Each loop:

1. ρ = z_r/3, z_r = √((C_x κ_r / (μ̂ μ_x F_zr))² + (C_y tan α_r / (μ̂ μ_y F_zr))²), at the EKF state.
2. Model specific force f = [(F_xf cos δ − F_yf sin δ + F_xr)/m, (F_xf sin δ + F_yf cos δ + F_yr)/m],
   u = f/|f|, v = [−u_y, u_x].
3. σ(ρ) = max(Σ_k c_k x^k, σ_min), x = ln(1 + min(ρ, ρ_max)); fitted to the
   cross-surface RMS error ([docs/analysis/fit_sigma_rho.py](docs/analysis/fit_sigma_rho.py)).
4. Σ_f = σ∥² uuᵀ + σ⊥² vvᵀ, white-noise intensity S_f = scale · 2τ_c · Σ_f.
5. Q += L_f S_f L_fᵀ dt, where L_f = ∂ẋ/∂w_f has 1 at (v_x, δf_x), (v_y, δf_y) and
   k_x, k_y (`XAL_INV_TIME_FCOG_X/Y`) at (fcog_x, δf_x), (fcog_y, δf_y).

Below `v_min` (EKF v_x) or `f_min` (|f|), or if anything is non-finite, the nominal Q is used.

| Parameter | Default | Meaning |
|---|---|---|
| `tuning.q_force_enable` | false | |
| `tuning.q_force_scale` | 1.0 | multiplier on S_f |
| `tuning.q_force_tau_c` | 0.138 | error correlation time [s] |
| `tuning.q_force_v_min` | 3.0 | [m/s] |
| `tuning.q_force_f_min` | 1.0 | [m/s²] |
| `tuning.q_force_rho_max` | 7.5 | ρ clamp (end of fitted data) |
| `tuning.q_force_sigma_min` | 0.1 | σ floor [m/s²] |
| `tuning.q_force_coef_par` | [0.75977, 2.63385, −2.60511, 0.61849] | c_0..c_3 of σ∥ |
| `tuning.q_force_coef_perp` | [0.39134, 1.03642, −0.92107, 0.18992] | c_0..c_3 of σ⊥ |
| `tuning.q_force_mass`, `q_force_rear_{c_x,c_y,mu_x,mu_y}` | export metadata | |

Outputs in `BetaEkfDebug`: `rho_r`, `force_sigma` [σ∥, σ⊥], `q_force_diag`
(added Q for v_x, v_y, fcog_x, fcog_y). Derivation and evaluation:
[docs/reports/2026-12-04_fiala_force_q.md](docs/reports/2026-12-04_fiala_force_q.md).

### Friction-consistency gate (`tuning.mu_xy_gate_*`)

A real friction change needs the same μ in every direction; a model mismatch
usually does not (at slip ramps the longitudinal force wants a higher μ than
the lateral force, see
[docs/reports/2026-11-23_mu_change_vs_mismatch.md](docs/reports/2026-11-23_mu_change_vs_mismatch.md)).
The gate estimates the friction separately from the longitudinal and lateral
specific force and lets the `mu_scale` update through only while they agree.

Each new accel sample:

1. The continuous model is evaluated at the EKF state, with fcog replaced by
   the measured specific force (correct load transfer) and μ = `mu_scale`. This
   gives the instantaneous model force `f = a + d(fcog)/dt / k` and its
   friction sensitivity `g = df/dμ = A[fcog, μ] / k`, where k is the fcog filter
   rate (`XAL_INV_TIME_FCOG_X/Y`).
2. Recursive least squares (window `mu_xy_gate_tau`) for the μ that makes
   `f` match the measured `a`: `mu_star = [μ_x*, μ_y*]`. A direction counts
   only while its window-RMS `g` is at least `mu_xy_gate_min_sensitivity`
   (tire saturated in that direction).
3. `w_xy` = 1 for `|μ_x* − μ_y*| ≤ d_ok`, 0 for `≥ d_bad`, linear in between,
   held at its minimum for `hold_s` after a disagreement. If only one
   direction is identifiable, `w_xy` = 0 when `require_both` is set (else 1).

`w_xy` multiplies `c_mu` (gain only), like `w_domain`; the P_mu floor keeps
using the information-based confidence.

| Parameter | Default | Meaning |
|---|---|---|
| `tuning.mu_xy_gate_enable` | false | Turns the gate on |
| `tuning.mu_xy_gate_tau` | 0.3 s | Least-squares window |
| `tuning.mu_xy_gate_min_sensitivity` | 1.0 m/s² per unit μ | Identifiability threshold |
| `tuning.mu_xy_gate_d_ok` | 0.10 | Disagreement for full weight |
| `tuning.mu_xy_gate_d_bad` | 0.20 | Disagreement for zero weight |
| `tuning.mu_xy_gate_hold_s` | 0.3 s | Hold after a disagreement |
| `tuning.mu_xy_gate_require_both` | true | Block when only one direction is identifiable |
| `debug_mu_star_enable` | false | Compute and publish `mu_star` without gating |

Outputs: `w_xy` in `BetaEkfState`; `mu_star` and `mu_star_sensitivity` in
`BetaEkfDebug`. To tune `d_ok` / `d_bad`, record `mu_star` with
`debug_mu_star_enable` on a constant surface and look at `|μ_x* − μ_y*|` in
steady sliding (should pass) and at slip ramps (should block).

## Debug features

All debug outputs are in `BetaEkfDebug` on `casadi_ekf/debug` (parameter
`debug_topic`, restart to change). It is published every loop with the same
header stamp as `BetaEkfState`, so the two topics can be matched by stamp.

| Field | Meaning |
|---|---|
| `j_mu`, `mu_scale_ref` | Process-model friction sensitivity (NaN unless `debug_j_mu_enable`) |
| `tire_forces`, `gamma` | Model tire forces and utilization (NaN unless `debug_tire_util_enable`) |
| `kappa` | Model longitudinal slip ratio `[front, rear]` (NaN unless `debug_tire_util_enable`) |
| `alpha` | Model slip angle `[front, rear]` [rad] (NaN unless `debug_tire_util_enable`) |
| `i_mu_by_channel` | `i_mu` split by measurement channel; the wheel-speed entry is always 0 (always published) |
| `xi` | Friction sensitivity ξ = ∂x/∂mu_scale (always published) |

The two switched diagnostics are off by default, because each adds one extra
CasADi model evaluation per loop. They can be toggled while the node runs and
do not change the EKF state, covariance or gain.

### Process-model friction sensitivity (`debug_j_mu`)

`debug_j_mu = ‖F[3..7, mu_scale]‖₂` is the `mu_scale` column of the discrete
process Jacobian over the vehicle rows (`vx`, `vy`, `yaw_rate`, `fcog_x`,
`fcog_y`), excluding the `mu_scale → mu_scale` self-term. It is
evaluated at the current EKF state, but with `mu_scale` replaced by
`debug_mu_scale_ref` and with a fixed `dt = 1 / loop_rate_hz`, so it reflects
the maneuver rather than the estimate. It is near 0 when cruising, rises with
lateral tire saturation (and front-axle saturation under braking), and is ≈ 0
below 0.5 m/s.

| Parameter | Default |
|---|---|
| `debug_j_mu_enable` | false |
| `debug_mu_scale_ref` | 1.0 (live) |

Outputs: `j_mu` and `mu_scale_ref` in `BetaEkfDebug` (NaN when disabled).

### Tire forces and utilization (`debug_tire_util`)

Model tire forces at the current EKF state, using the estimated `mu_scale`:

- `tire_forces = [Fx_f, Fy_f, Fz_f, Fx_r, Fy_r, Fz_r]`, tire frame [N].
- `gamma = [front, rear]`, the utilization of each axle's friction limit:
  - front (friction circle): `√(Fx² + Fy²) / (mu_y·Fz)`
  - rear (Fiala ellipse): `√((Fx / (mu_x·Fz))² + (Fy / (mu_y·Fz))²)`

γ ≈ 1 means the axle is at its friction limit. γ is a model value, so an error
in `mu_scale` shows up directly in it (too high a `mu_scale` gives too low a
γ). `gamma` is NaN below `debug_tire_util_min_speed`, where slip is
ill-defined.

The same call gives the wheel slip the tire model uses, from the contact-patch
velocity `(u_x, u_y)` in the tire frame (XAL convention):

- `kappa = (ω_u − u_x) / max(|u_x|, 0.1)`, `[front, rear]`. Rear: `ω_u` is
  `rear_wheel_speed_input` and `u_x = vx`. κ > 0 means the wheel is faster than
  the ground (drive). The front is always 0, since the model has no front wheel
  speed.
- `alpha = atan(u_y / max(|u_x|, 0.1))` [rad], `[front, rear]`. Rear:
  `atan((vy − l_r·r) / vx)` with `l_r` = 1.136 m. α > 0 means the contact
  patch moves to the left of the wheel heading, which gives a **negative**
  (rightward) lateral force. This is the opposite sign to SAE.

`kappa` and `alpha` are not gated by speed.

| Parameter | Default |
|---|---|
| `debug_tire_util_enable` | false |
| `debug_tire_util_min_speed` | 2.0 m/s (live) |

```sh
ros2 param set /beta_ekf debug_j_mu_enable true
ros2 topic echo /casadi_ekf/debug --field j_mu

ros2 param set /beta_ekf debug_tire_util_enable true
ros2 topic echo /casadi_ekf/debug --field gamma
ros2 topic echo /casadi_ekf/debug --field kappa
ros2 topic echo /casadi_ekf/debug --field alpha
```

## Friction fields in `BetaEkfState`

| Field | Meaning |
|---|---|
| `state[8]`, `variance[8]` | `mu_scale` and its variance P_mu |
| `i_mu`, `i_mu_filt` | Raw and filtered friction information |
| `c_mu` | Confidence used to scale the `mu_scale` gain (when enabled); includes `w_domain` and `w_speed` |
| `w_domain`, `gamma_domain`, `kappa_front` | Model-validity weight and the cautious tire utilization / front slip it is based on |
| `w_speed` | 1 above `tuning.mu_update_min_speed`, else 0 |
| `rear_wheel_speed_input` | Wheel speed fed to the model (measured × `wheel_speed_scale`) |


The debug fields (`j_mu`, tire forces, γ, slip, `i_mu_by_channel`, ξ) are in
`BetaEkfDebug` on `casadi_ekf/debug` (see "Debug features"). The analysis
scripts in `docs/analysis/extract_*.py` read bags recorded with the earlier
message layouts (debug fields in `BetaEkfState`) and do not read new bags.
