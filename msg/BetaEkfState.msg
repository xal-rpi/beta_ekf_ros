std_msgs/Header header
# Debug outputs (tire forces, slip, j_mu, I_mu by channel, xi) are published
# separately as BetaEkfDebug on casadi_ekf/debug with the same stamp.

bool initialized
bool vehicle_input_stale

# State and diagonal covariance order:
# [pos_e, pos_n, psi, vel_x, vel_y, yaw_rate,
#  deltaFx_hat, deltaFy_hat, mu_scale]
# The rear wheel speed is a process-model input, not a state.
float32[9] state
float32[9] variance

# Process-model input: measured rear wheel speed (mean of rl/rr) times
# wheel_speed_scale [m/s].
float32 rear_wheel_speed_input

float32 beta_rad

# Friction information from this cycle's accepted fusions:
# I_mu = sum (H xi)^T R^-1 (H xi), with xi = dx/d(mu_scale).
# c_mu = sigmoid(a (q_mu - 0.5)), q_mu = clip((I_mu_filt - I_mu_low) / (I_mu_high - I_mu_low), 0, 1),
# scales the mu_scale Kalman-gain row when tuning.mu_obs_enable is true.
# mu_scale and P_mu are state[8] and variance[8].
float32 i_mu
float32 i_mu_filt
float32 c_mu

# Model-validity domain for the mu_scale update (tuning.mu_domain_enable).
# c_mu above already includes w_domain. w_domain = 0 while either axle's tire
# utilization gamma_domain (evaluated at mu_scale - 2*sqrt(P_mu)) exceeds
# tuning.mu_domain_gamma_max, the front wheels lock (kappa_front <
# -tuning.mu_domain_kappa_lock), or vx <= 0.5 m/s, and for tuning.mu_domain_hold_s
# afterwards. w_domain is 1 and the other two NaN when the domain check is off.
float32 w_domain
float32 gamma_domain
float32 kappa_front

# 1 while the planar speed is above tuning.mu_update_min_speed, else 0.
# c_mu above already includes w_speed.
float32 w_speed

# Friction-consistency weight (tuning.mu_xy_gate_enable): 1 while the
# longitudinal and lateral friction estimates agree (debug mu_star), 0 when
# they disagree by more than tuning.mu_xy_gate_d_bad. c_mu above includes it.
# Always 1 when the gate is off.
float32 w_xy

bool gps_velocity_accepted
bool gyro_accepted
bool accel_accepted
float32 fuse_freq
