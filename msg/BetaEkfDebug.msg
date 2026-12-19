# Debug outputs of the CasADi beta EKF, published on casadi_ekf/debug every
# estimator loop with the same header stamp as the BetaEkfState of that loop.
std_msgs/Header header

# Process-model friction sensitivity ||F[3..7, mu_scale]||_2 of the discrete
# process Jacobian (vehicle rows vx, vy, yaw_rate, fcog_x, fcog_y), evaluated at
# the current EKF state with mu_scale replaced by mu_scale_ref and a fixed
# nominal dt = 1 / loop_rate_hz. NaN when debug_j_mu_enable is false.
float32 j_mu
float32 mu_scale_ref

# Model tire forces, utilization and wheel slip at the current EKF state
# (estimated mu_scale) and inputs, from xal_tire_forces.
# NaN when debug_tire_util_enable is false.
# tire_forces: [Fx_f, Fy_f, Fz_f, Fx_r, Fy_r, Fz_r], tire/wheel frame [N]
# gamma: [front, rear] utilization of each axle's friction limit
#   (mu_y includes mu_scale, and so does mu_x when the model was exported with
#   SCALE_LONGITUDINAL_FRICTION, see XAL_MU_SCALE_LONGITUDINAL):
#   front (friction circle): gamma_f = sqrt(Fx_f^2 + Fy_f^2) / (mu_y_f Fz_f)
#   rear  (Fiala ellipse):   gamma_r = sqrt((Fx_r/(mu_x_r Fz_r))^2 + (Fy_r/(mu_y_r Fz_r))^2)
#   also NaN below debug_tire_util_min_speed, where slip is ill-defined.
float32[6] tire_forces
float32[2] gamma
# Wheel slip used by the tire model, from the contact-patch velocity (u_x, u_y)
# in the tire frame (XAL convention):
# kappa: [front, rear] longitudinal slip ratio (omega_u - u_x) / max(|u_x|, 0.1),
#   omega_u = wheel speed used for slip (rear: rear_wheel_speed_input).
#   kappa > 0: wheel faster than the ground (drive). Front is always 0 (the
#   model has no front wheel speed).
# alpha: [front, rear] slip angle atan(u_y / max(|u_x|, 0.1)) [rad].
#   alpha > 0: contact patch moves to the left of the wheel heading, which gives
#   a negative (rightward) lateral force. Rear: atan((vy - l_r r) / vx).
float32[2] kappa
float32[2] alpha

# i_mu of the same cycle split by measurement channel (sums to i_mu):
# [gps_vx, gps_vy, gyro, accel_x, accel_y, rear_wheel_speed, beta]
# rear_wheel_speed is always 0: the wheel speed is an input, not a measurement.
float32[7] i_mu_by_channel
# Friction sensitivity xi = d(state)/d(mu_scale), same order as state[]
# (xi[8] = 1). s = H xi is what each measurement sees of a mu_scale change.
float32[9] xi

# Innovation z - h(x_prior) of the measurements fused this loop, in state order
# [pos_e, pos_n, psi, vx, vy, yaw_rate, fcog_x, fcog_y, mu_scale], body FLU.
# vx, vy: GPS velocity; yaw_rate: gyro; fcog_x, fcog_y: accelerometer.
# Includes samples rejected by the gate. NaN when that measurement was not
# fused this loop; pos_e, pos_n, psi and mu_scale are never measured (always NaN).
float32[9] innovations

# Friction estimate per direction (tuning.mu_xy_gate_enable or
# debug_mu_star_enable): the mu that makes the model's instantaneous specific
# force match the measured one, longitudinal [0] and lateral [1], by recursive
# least squares over tuning.mu_xy_gate_tau. NaN while that direction is not
# identifiable (window-RMS sensitivity < tuning.mu_xy_gate_min_sensitivity).
float32[2] mu_star
# Window-RMS friction sensitivity d f / d mu of each direction [m/s^2 per unit mu].
float32[2] mu_star_sensitivity

# Normalised innovation squared y^T S^-1 y of this loop's fusions (the gating
# statistic, also for rejected ones): [gps_velocity (2 dof), gyro (1), accel (2)].
# NaN if that sensor was not fused in this loop.
float32[3] nis

# Slip-dependent tire-force process noise (tuning.q_force_*, see README):
# rear normalised combined slip rho_r = z_r / 3 at the EKF state, the force-error
# standard deviations [sigma_par, sigma_perp] (m/s^2) along / across the model
# specific force, and the diagonal of the added Q term L_f S_f L_f^T dt of this
# loop's last prediction, [vel_x, vel_y, fcog_x, fcog_y]. NaN / 0 when inactive.
float32 rho_r
float32[2] force_sigma
float32[4] q_force_diag
