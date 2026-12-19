#include "beta_ekf_ros/frame_conversions.hpp"

#include "beta_ekf_casadi.hpp"
#include "beta_ekf_ros/msg/beta_ekf_debug.hpp"
#include "beta_ekf_ros/msg/beta_ekf_state.hpp"

extern "C" {
#include "generated/xal_ekf_model.h"
}
#include "generated/xal_ekf_dimensions.h"
#include "bng_msgs/msg/bng_vehicle_state_msg.hpp"

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

namespace beta_ekf_ros
{

namespace
{

constexpr double kMaximumEkfStepSeconds = 0.05;
constexpr double kUnsupportedVariance = 1e6;

bool finite(double value)
{
	return std::isfinite(value);
}

const char *stateName(int index)
{
	static constexpr const char *names[] {
		"pos_e", "pos_n", "psi", "vx", "vy", "yaw_rate",
		"delta_fx_hat", "delta_fy_hat", "mu_scale"
	};

	return index >= 0 && index < static_cast<int>(std::size(names))
		? names[index]
		: "unknown";
}

}  // namespace

class BetaEkfNode : public rclcpp::Node
{
public:
	BetaEkfNode()
	: Node("beta_ekf")
	{
		loadParameters();
		createRosInterfaces();

		const auto loop_period = std::chrono::duration<double>(1.0 / loop_rate_hz_);
		estimator_timer_ = create_wall_timer(
			std::chrono::duration_cast<std::chrono::nanoseconds>(loop_period),
			std::bind(&BetaEkfNode::runEstimator, this));

		RCLCPP_INFO(
			get_logger(),
			"Beta EKF loop %.1f Hz, measurement fuse ratio %.3f",
			loop_rate_hz_, measurement_fuse_ratio_);
	}

private:
	// -------------------------------------------------------------------------
	// Internal data used by the EKF.
	//
	// ROS callbacks below are only adapters: they translate whatever ROS
	// messages are subscribed to into these small structs. If the input message
	// types change later, keep runEstimator() unchanged and edit only the
	// subscriptions and adapter callbacks.
	// -------------------------------------------------------------------------
	struct ProcessInputs
	{
		// Measured rear wheel circumferential speed [m/s] (mean of rl/rr), raw:
		// wheel_speed_scale is applied in rearWheelSpeedInput().
		float rear_wheel_speed_mps{0.0F};
		float roadwheel_angle_rad{0.0F};  // Scalar [rad], model steering convention.
		float brake{0.0F};                // Scalar normalized brake command.
		bool received{false};
	};

	struct GpsVelocityMeasurement
	{
		float pos_e{0.0F};        // World ENU east [m].
		float pos_n{0.0F};        // World ENU north [m].
		float yaw{0.0F};          // World ENU yaw: CCW from east [rad].
		float body_vx{0.0F};      // Body FLU forward [m/s].
		float body_vy{0.0F};      // Body FLU left [m/s].
		float yaw_rate{0.0F};     // Body FLU +z/up [rad/s].
		float velocity_ned[3]{};  // World NED [m/s], for BetaEKF::fuseGpsVelNED().
		float q_nb[4]{};          // Body FRD -> world NED, [w, x, y, z].
		bool valid{false};
		bool updated{false};
	};

	struct GyroMeasurement
	{
		float gyro_frd[3]{};  // Body FRD angular rate [rad/s].
		bool valid{false};
		bool updated{false};
	};

	struct AccelMeasurement
	{
		float accel_frd[3]{};  // Body FRD linear acceleration [m/s^2].
		bool valid{false};
		bool updated{false};
	};

	void loadParameters()
	{
		loop_rate_hz_ = declare_parameter("loop_rate_hz", 200.0);
		measurement_fuse_ratio_ = declare_parameter("measurement_fuse_ratio", 1.0);
		reset_gap_s_ = declare_parameter("reset_gap_s", 0.5);

		loop_rate_hz_ = std::max(loop_rate_hz_, 1.0);
		measurement_fuse_ratio_ = std::clamp(measurement_fuse_ratio_, 0.0, 1.0);
		reset_gap_s_ = std::max(reset_gap_s_, kMaximumEkfStepSeconds);

		fuse_gps_velocity_ = declare_parameter("fuse_gps_velocity", true);
		fuse_gyro_ = declare_parameter("fuse_gyro", true);

		// The measured rear wheel speed is a process-model input (it replaces the
		// rear wheel torque). It is multiplied by this radius correction before
		// predict: s_w = median(v_x / w_rear) on straight, near-constant-speed
		// driving (docs/analysis/calibrate_wheel_speed_scale.py). Runtime-settable.
		wheel_speed_scale_ = declare_parameter("wheel_speed_scale", 1.019);

		odom_frame_ = declare_parameter("odom_frame", "odom");
		base_frame_ = declare_parameter("base_frame", "base_link");

		// Topic names are startup parameters. They may be relative, private, or
		// absolute ROS topic names, and can also be changed with ROS remapping.
		vehicle_state_topic_ = declare_parameter("vehicle_state_topic", "/EGO/sensors/control_state/control_state");
		state_topic_ = declare_parameter("state_topic", "casadi_ekf/state");
		odometry_output_topic_ = declare_parameter("odometry_output_topic", "casadi_ekf/odometry");
		beta_topic_ = declare_parameter("beta_topic", "casadi_ekf/beta");
		// Debug outputs (BetaEkfDebug), published every loop with the state stamp.
		debug_topic_ = declare_parameter("debug_topic", "casadi_ekf/debug");

		// Debug j_mu diagnostic: off by default because it re-evaluates the CasADi
		// model every loop. Both values can be changed at runtime with `ros2 param set`.
		debug_j_mu_enable_ = declare_parameter("debug_j_mu_enable", false);
		// Fixed mu_scale at which the diagnostic Jacobian column is evaluated.
		debug_mu_scale_ref_ = static_cast<float>(declare_parameter("debug_mu_scale_ref", 1.0));

		// Debug tire forces / utilization: off by default (extra CasADi call per loop).
		debug_tire_util_enable_ = declare_parameter("debug_tire_util_enable", false);
		// Below this planar speed [m/s] gamma is published as NaN (slip ill-defined).
		debug_tire_util_min_speed_ = declare_parameter("debug_tire_util_min_speed", 2.0);

		// Model-validity domain for the mu_scale update (see updateMuDomain()).
		// Defaults from validation run 089: the model fits well up to gamma 0.8
		// and fails at saturation; the fit recovers < 0.3 s after gamma drops.
		mu_domain_enable_ = declare_parameter("tuning.mu_domain_enable", false);
		declare_parameter("tuning.mu_domain_gamma_max", 0.85);
		declare_parameter("tuning.mu_domain_kappa_lock", 0.3);
		declare_parameter("tuning.mu_domain_hold_s", 0.5);

		// Friction-consistency gate (see updateMuConsistency()): the mu_scale update
		// is let through only while the longitudinal and lateral friction estimates
		// mu_x*, mu_y* agree. All values can be changed at runtime.
		declare_parameter("tuning.mu_xy_gate_enable", false);
		declare_parameter("tuning.mu_xy_gate_tau", 0.3);              // LS window [s]
		declare_parameter("tuning.mu_xy_gate_min_sensitivity", 1.0);  // RMS d f / d mu [m/s^2 per unit mu]
		declare_parameter("tuning.mu_xy_gate_d_ok", 0.10);            // |mu_x* - mu_y*| for full weight
		declare_parameter("tuning.mu_xy_gate_d_bad", 0.20);           // |mu_x* - mu_y*| for zero weight
		declare_parameter("tuning.mu_xy_gate_hold_s", 0.3);           // hold after a disagreement [s]
		declare_parameter("tuning.mu_xy_gate_require_both", true);    // block if only one direction is identifiable
		// Compute and publish mu_x*, mu_y* without gating (diagnostic).
		declare_parameter("debug_mu_star_enable", false);

		// Slip-dependent tire-force process noise (see updateForceNoise()). Defaults:
		// docs/data/fiala_sigma_rho_poly.yaml (fit_sigma_rho.py, runs 009-014) and the
		// rear Fiala parameters / mass of the model export. Runtime-settable.
		declare_parameter("tuning.q_force_enable", false);
		declare_parameter("tuning.q_force_scale", 1.0);        // multiplier on S_f
		declare_parameter("tuning.q_force_tau_c", 0.138);      // [s] error correlation time
		declare_parameter("tuning.q_force_v_min", 3.0);        // [m/s] min EKF vx
		declare_parameter("tuning.q_force_f_min", 1.0);        // [m/s^2] min |f_model|
		declare_parameter("tuning.q_force_rho_max", 7.5);      // rho clamp (end of fitted data)
		declare_parameter("tuning.q_force_sigma_min", 0.1);    // [m/s^2] sigma floor
		// sigma(rho) = sum_k c_k x^k, x = ln(1 + min(rho, rho_max)) [m/s^2]
		declare_parameter("tuning.q_force_coef_par", std::vector<double>{0.75977, 2.63385, -2.60511, 0.61849});
		declare_parameter("tuning.q_force_coef_perp", std::vector<double>{0.39134, 1.03642, -0.92107, 0.18992});
		declare_parameter("tuning.q_force_mass", 851.18);              // [kg]
		declare_parameter("tuning.q_force_rear_c_x", 115970.02983);    // [N]
		declare_parameter("tuning.q_force_rear_c_y", 110202.71301);    // [N/rad]
		declare_parameter("tuning.q_force_rear_mu_x", 0.88992);        // nominal, before mu_scale
		declare_parameter("tuning.q_force_rear_mu_y", 0.97560);

		BetaEKFTuning tuning{};
		tuning.q_pos_e = tuningParameter("tuning.q_pos_e", tuning.q_pos_e);
		tuning.q_pos_n = tuningParameter("tuning.q_pos_n", tuning.q_pos_n);
		tuning.q_psi = tuningParameter("tuning.q_psi", tuning.q_psi);
		tuning.q_vx = tuningParameter("tuning.q_vx", tuning.q_vx);
		tuning.q_vy = tuningParameter("tuning.q_vy", tuning.q_vy);
		tuning.q_yaw_rate = tuningParameter("tuning.q_yaw_rate", tuning.q_yaw_rate);
		tuning.q_delta_fx = tuningParameter("tuning.q_delta_fx", tuning.q_delta_fx);
		tuning.q_delta_fy = tuningParameter("tuning.q_delta_fy", tuning.q_delta_fy);
		tuning.R_vx = tuningParameter("tuning.r_vx", tuning.R_vx);
		tuning.R_vy = tuningParameter("tuning.r_vy", tuning.R_vy);
		tuning.R_accel_x = tuningParameter("tuning.r_accel_x", tuning.R_accel_x);
		tuning.R_accel_y = tuningParameter("tuning.r_accel_y", tuning.R_accel_y);
		tuning.R_beta = tuningParameter("tuning.r_beta", tuning.R_beta);
		tuning.R_yaw_rate = tuningParameter("tuning.r_yaw_rate", tuning.R_yaw_rate);
		tuning.sigma_wheel_speed_input = tuningParameter(
			"tuning.sigma_wheel_speed_input", tuning.sigma_wheel_speed_input);
		tuning.sigma_steer_input = tuningParameter("tuning.sigma_steer_input", tuning.sigma_steer_input);
		tuning.v_min = tuningParameter("tuning.v_min", tuning.v_min);
		tuning.gate_gamma_max = tuningParameter("tuning.gate_gamma_max", tuning.gate_gamma_max);
		tuning.mu_obs_enable = declare_parameter("tuning.mu_obs_enable", tuning.mu_obs_enable);
		tuning.mu_obs_lambda = tuningParameter("tuning.mu_obs_lambda", tuning.mu_obs_lambda);
		tuning.mu_obs_i_low = tuningParameter("tuning.I_mu_low", tuning.mu_obs_i_low);
		tuning.mu_obs_i_high = tuningParameter("tuning.I_mu_high", tuning.mu_obs_i_high);
		tuning.mu_obs_sigmoid_a = tuningParameter(
			"tuning.mu_confidence_sigmoid_a", tuning.mu_obs_sigmoid_a);
		tuning.mu_obs_p_high = tuningParameter("tuning.mu_obs_p_high", tuning.mu_obs_p_high);
		tuning.mu_obs_p_low = tuningParameter("tuning.mu_obs_p_low", tuning.mu_obs_p_low);
		// mu_scale is not updated at or below this planar speed [m/s]. Default:
		// XAL_LOW_SPEED_V_HI, where the full XAL dynamics take over.
		tuning.mu_update_min_speed = tuningParameter(
			"tuning.mu_update_min_speed", tuning.mu_update_min_speed);
		ekf_.setTuning(tuning);

		// Initial mu_scale variance used on every (re)initialization. The old
		// hard-coded 0.25 (sigma 0.5) lets the first informative maneuver move
		// mu_scale by a large amount.
		declare_parameter("tuning.mu_initial_variance", 0.25);
		// Initial mu_scale on every (re)initialization (e.g. to hold a fixed
		// friction for replays).
		declare_parameter("tuning.mu_initial_value", 1.0);
	}

	float tuningParameter(const std::string &name, float default_value)
	{
		return static_cast<float>(declare_parameter(name, static_cast<double>(default_value)));
	}

	void updateTuningFromParameters()
	{
		BetaEKFTuning tuning{};
		tuning.q_pos_e = static_cast<float>(get_parameter("tuning.q_pos_e").as_double());
		tuning.q_pos_n = static_cast<float>(get_parameter("tuning.q_pos_n").as_double());
		tuning.q_psi = static_cast<float>(get_parameter("tuning.q_psi").as_double());
		tuning.q_vx = static_cast<float>(get_parameter("tuning.q_vx").as_double());
		tuning.q_vy = static_cast<float>(get_parameter("tuning.q_vy").as_double());
		tuning.q_yaw_rate = static_cast<float>(get_parameter("tuning.q_yaw_rate").as_double());
		tuning.q_delta_fx = static_cast<float>(get_parameter("tuning.q_delta_fx").as_double());
		tuning.q_delta_fy = static_cast<float>(get_parameter("tuning.q_delta_fy").as_double());
		tuning.R_vx = static_cast<float>(get_parameter("tuning.r_vx").as_double());
		tuning.R_vy = static_cast<float>(get_parameter("tuning.r_vy").as_double());
		tuning.R_accel_x = static_cast<float>(get_parameter("tuning.r_accel_x").as_double());
		tuning.R_accel_y = static_cast<float>(get_parameter("tuning.r_accel_y").as_double());
		tuning.R_beta = static_cast<float>(get_parameter("tuning.r_beta").as_double());
		tuning.R_yaw_rate = static_cast<float>(get_parameter("tuning.r_yaw_rate").as_double());
		tuning.sigma_wheel_speed_input = static_cast<float>(
			get_parameter("tuning.sigma_wheel_speed_input").as_double());
		tuning.sigma_steer_input = static_cast<float>(get_parameter("tuning.sigma_steer_input").as_double());
		tuning.v_min = static_cast<float>(get_parameter("tuning.v_min").as_double());
		tuning.gate_gamma_max = static_cast<float>(
			get_parameter("tuning.gate_gamma_max").as_double());
		tuning.mu_obs_enable = get_parameter("tuning.mu_obs_enable").as_bool();
		tuning.mu_obs_lambda = static_cast<float>(get_parameter("tuning.mu_obs_lambda").as_double());
		tuning.mu_obs_i_low = static_cast<float>(get_parameter("tuning.I_mu_low").as_double());
		tuning.mu_obs_i_high = static_cast<float>(get_parameter("tuning.I_mu_high").as_double());
		tuning.mu_obs_sigmoid_a = static_cast<float>(
			get_parameter("tuning.mu_confidence_sigmoid_a").as_double());

		// BetaEKF::setTuning() clamps invalid values; warn so the user knows.
		if (!(tuning.mu_obs_i_high > tuning.mu_obs_i_low)) {
			RCLCPP_WARN_THROTTLE(
				get_logger(), *get_clock(), 5000,
				"tuning.I_mu_high (%.6g) must be > tuning.I_mu_low (%.6g); "
				"using I_mu_high = I_mu_low + 1e-9",
				tuning.mu_obs_i_high, tuning.mu_obs_i_low);
		}

		if (!(tuning.mu_obs_sigmoid_a > 0.0F)) {
			RCLCPP_WARN_THROTTLE(
				get_logger(), *get_clock(), 5000,
				"tuning.mu_confidence_sigmoid_a (%.6g) must be > 0; using 1e-3",
				tuning.mu_obs_sigmoid_a);
		}
		tuning.mu_obs_p_high = static_cast<float>(get_parameter("tuning.mu_obs_p_high").as_double());
		tuning.mu_obs_p_low = static_cast<float>(get_parameter("tuning.mu_obs_p_low").as_double());
		tuning.mu_update_min_speed = static_cast<float>(
			get_parameter("tuning.mu_update_min_speed").as_double());
		ekf_.setTuning(tuning);

		// Fusion switches and the wheel-speed scale can be changed at runtime
		// with `ros2 param set`.
		fuse_gps_velocity_ = get_parameter("fuse_gps_velocity").as_bool();
		fuse_gyro_ = get_parameter("fuse_gyro").as_bool();
		wheel_speed_scale_ = get_parameter("wheel_speed_scale").as_double();
	}

	// Radius-corrected rear wheel speed fed to the process model [m/s].
	float rearWheelSpeedInput() const
	{
		return static_cast<float>(wheel_speed_scale_) * process_inputs_.rear_wheel_speed_mps;
	}

	void createRosInterfaces()
	{
		const auto sensor_qos = rclcpp::SensorDataQoS();

		state_publisher_ = create_publisher<msg::BetaEkfState>(state_topic_, sensor_qos);
		odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(odometry_output_topic_, sensor_qos);
		beta_publisher_ = create_publisher<std_msgs::msg::Float32>(beta_topic_, sensor_qos);
		// Published every loop; j_mu and the tire fields are NaN while their
		// debug_*_enable flags are off.
		debug_publisher_ = create_publisher<msg::BetaEkfDebug>(debug_topic_, sensor_qos);

		// ---------------------------------------------------------------------
		// ROS SUBSCRIPTION ADAPTERS
		//
		// Subscribe to the live vehicle state message and adapt it for the
		// existing EKF measurement fusion logic.
		// ---------------------------------------------------------------------
		vehicle_state_subscription_ = create_subscription<bng_msgs::msg::BngVehicleStateMsg>(
			vehicle_state_topic_, sensor_qos,
			std::bind(&BetaEkfNode::vehicleStateCallback, this, std::placeholders::_1));

		reset_service_ = create_service<std_srvs::srv::Trigger>(
			"casadi_ekf/reset",
			std::bind(
				&BetaEkfNode::resetCallback, this,
				std::placeholders::_1, std::placeholders::_2));
	}

	// -------------------------------------------------------------------------
	// ROS MESSAGE ADAPTER CALLBACKS
	// -------------------------------------------------------------------------
	void vehicleStateCallback(const bng_msgs::msg::BngVehicleStateMsg::SharedPtr message)
	{
		if (!finite(message->position.x) || !finite(message->position.y) ||
		    !finite(message->orientation.w) || !finite(message->orientation.x) ||
		    !finite(message->orientation.y) || !finite(message->orientation.z) ||
		    !finite(message->linear_velocity.x) || !finite(message->linear_velocity.y) ||
		    !finite(message->angular_velocity.z) ||
		    !finite(message->delta_l) || !finite(message->delta_r) ||
		    !finite(message->brake)) {
			return;
		}

		frames::Quaternion ros_quaternion{
			message->orientation.w,
			message->orientation.x,
			message->orientation.y,
			message->orientation.z
		};

		if (!frames::normalize(ros_quaternion)) {
			return;
		}

		const frames::Vector3 velocity_ned = frames::bodyFluToWorldNed(
			ros_quaternion,
			{message->linear_velocity.x, message->linear_velocity.y, message->linear_velocity.z});
		const frames::Quaternion q_nb = frames::rosFluEnuToCoreFrdNed(ros_quaternion);

		// BngVehicleStateMsg uses world ENU position/orientation and body FLU
		// velocity/rates. These assignments preserve the EKF state convention.
		gps_measurement_.pos_e = static_cast<float>(message->position.x);  // ENU east.
		gps_measurement_.pos_n = static_cast<float>(message->position.y);  // ENU north.
		gps_measurement_.yaw = static_cast<float>(frames::yawFromRosQuaternion(ros_quaternion));
		gps_measurement_.body_vx = static_cast<float>(message->linear_velocity.x);  // FLU x.
		gps_measurement_.body_vy = static_cast<float>(message->linear_velocity.y);  // FLU y.
		gps_measurement_.yaw_rate = static_cast<float>(message->angular_velocity.z);  // FLU z.

		for (int index = 0; index < 3; ++index) {
			gps_measurement_.velocity_ned[index] = static_cast<float>(velocity_ned[index]);
		}

		for (int index = 0; index < 4; ++index) {
			gps_measurement_.q_nb[index] = static_cast<float>(q_nb[index]);
		}

		gps_measurement_.valid = true;
		gps_measurement_.updated = true;

		const frames::Vector3 gyro_frd = frames::fluToFrd({
			message->angular_velocity.x,
			message->angular_velocity.y,
			message->angular_velocity.z
		});

		for (int index = 0; index < 3; ++index) {
			gyro_measurement_.gyro_frd[index] = static_cast<float>(gyro_frd[index]);
		}

		gyro_measurement_.valid = true;
		gyro_measurement_.updated = true;

		if (finite(message->linear_acceleration.x) && finite(message->linear_acceleration.y) &&
		    finite(message->linear_acceleration.z)) {
			const frames::Vector3 accel_frd = frames::fluToFrd({
				message->linear_acceleration.x,
				message->linear_acceleration.y,
				message->linear_acceleration.z
			});

			for (int index = 0; index < 3; ++index) {
				accel_measurement_.accel_frd[index] = static_cast<float>(accel_frd[index]);
			}

			accel_measurement_.valid = true;
			accel_measurement_.updated = true;
		}

		float rear_speed = std::numeric_limits<float>::quiet_NaN();
		const bool rr_ok = finite(message->w_rr);
		const bool rl_ok = finite(message->w_rl);

		if (rr_ok && rl_ok) {
			rear_speed = static_cast<float>(0.5 * (message->w_rr + message->w_rl));
		} else if (rr_ok) {
			rear_speed = static_cast<float>(message->w_rr);
		} else if (rl_ok) {
			rear_speed = static_cast<float>(message->w_rl);
		}

		// Rear wheel speed is a process-model input; the last finite value is held.
		if (std::isfinite(rear_speed)) {
			process_inputs_.rear_wheel_speed_mps = rear_speed;
		}

		// Front wheel speed is not fused; it is only used to detect front lock
		// for the mu_scale validity domain.
		const bool fl_ok = finite(message->w_fl);
		const bool fr_ok = finite(message->w_fr);

		if (fl_ok && fr_ok) {
			front_wheel_speed_mps_ = static_cast<float>(0.5 * (message->w_fl + message->w_fr));
		} else if (fl_ok) {
			front_wheel_speed_mps_ = static_cast<float>(message->w_fl);
		} else if (fr_ok) {
			front_wheel_speed_mps_ = static_cast<float>(message->w_fr);
		}

		front_wheel_speed_valid_ = fl_ok || fr_ok;

		process_inputs_.roadwheel_angle_rad = static_cast<float>(0.5 * (message->delta_l + message->delta_r));
		process_inputs_.brake = static_cast<float>(message->brake);
		process_inputs_.received = true;
	}

	// Same accumulator logic used by SimpleSubPub::shouldFuseSensor().
	bool shouldFuseMeasurements(double ratio)
	{
		ratio = std::clamp(ratio, 0.0, 1.0);

		if (ratio <= 0.0) {
			measurement_fuse_accumulator_ = 0.0;
			return false;
		}

		if (ratio >= 1.0) {
			measurement_fuse_accumulator_ = 0.0;
			return true;
		}

		measurement_fuse_accumulator_ += ratio;

		if (measurement_fuse_accumulator_ >= 1.0) {
			measurement_fuse_accumulator_ -= 1.0;
			return true;
		}

		return false;
	}

	void initializeFromLatestOdometry()
	{
		// All values below already use the EKF convention: ENU position/yaw and
		// FLU body velocity/yaw rate. This path intentionally does not use the
		// NED/FRD reset helper in BetaEKF.
		float initial_state[BetaEKF::NX] {
			gps_measurement_.pos_e,
			gps_measurement_.pos_n,
			gps_measurement_.yaw,
			gps_measurement_.body_vx,
			gps_measurement_.body_vy,
			gps_measurement_.yaw_rate,
			0.0F,
			0.0F,
			static_cast<float>(std::max(get_parameter("tuning.mu_initial_value").as_double(), 0.01))
		};
		const float mu_initial_variance = static_cast<float>(
			std::max(get_parameter("tuning.mu_initial_variance").as_double(), 1e-9));
		float initial_variance[BetaEKF::NX] {
			25.0F, 25.0F, 1.0F, 0.10F, 0.10F, 0.25F, 4.0F, 4.0F, mu_initial_variance
		};

		ekf_.init(initial_state, initial_variance);
		estimator_initialized_ = true;
		reset_requested_ = false;
		last_gps_accepted_ = false;
		last_gyro_accepted_ = false;
		last_loop_time_ = std::chrono::steady_clock::now();
		debug_j_mu_ = std::numeric_limits<float>::quiet_NaN();
		debug_tire_forces_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_gamma_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_slip_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_innovations_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_nis_.fill(std::numeric_limits<float>::quiet_NaN());
		resetMuConsistency();
		gps_measurement_.updated = false;
		gyro_measurement_.updated = false;

		RCLCPP_INFO(get_logger(), "Beta EKF initialized from the latest odometry sample");
	}

	void handleEkfHealthFailure()
	{
		const BetaEKFDiagnostics &diagnostics = ekf_.diagnostics();
		RCLCPP_WARN(
			get_logger(),
			"Beta EKF reset: state=%s index=%d reason=%s max_abs_F=%.6g "
			"max_active_state=%.6g max_active_variance=%.6g dt=%.6g "
			"rear_wheel_speed=%.6g steering=%.6g brake=%.6g",
			stateName(diagnostics.failed_state), diagnostics.failed_state,
			diagnostics.failure_kind, diagnostics.maximum_f_abs,
			diagnostics.maximum_active_state_abs,
			diagnostics.maximum_active_variance,
			diagnostics.prediction_dt, diagnostics.rear_wheel_speed,
			diagnostics.roadwheel_angle, diagnostics.brake);

		estimator_initialized_ = false;
		reset_requested_ = true;
		last_gps_accepted_ = false;
		last_gyro_accepted_ = false;

		if (gps_measurement_.valid) {
			initializeFromLatestOdometry();
		}
	}

	// Copies the innovation of the fuse*() call just made into debug_innovations_
	// (state order), if that call reached the EKF update. count_before is
	// ekf_.updateCount() read before the call; rows are the measured states in
	// measurement-row order.
	void recordInnovation(unsigned count_before, std::initializer_list<int> rows, int nis_channel)
	{
		if (ekf_.updateCount() == count_before) {
			return;  // Returned before the update; diagnostics belong to an earlier fusion.
		}

		const auto &diagnostics = ekf_.lastUpdateDiagnostics();

		if (diagnostics.failure == ekf::UpdateFailureReason::InvalidMeasurement) {
			return;
		}

		int i = 0;

		for (const int row : rows) {
			debug_innovations_[row] = diagnostics.innovation[i++];
		}

		if (diagnostics.has_gamma) {
			debug_nis_[nis_channel] = diagnostics.gamma;
		}
	}

	void warnFusionRejected(const char *sensor_name)
	{
		const auto &diagnostics = ekf_.lastUpdateDiagnostics();
		RCLCPP_WARN(
			get_logger(),
			"%s fusion rejected: reason=%s innovation=[%.6g %.6g %.6g] "
			"gamma=%s%.6g gate=%.6g",
			sensor_name,
			ekf::updateFailureReasonName(diagnostics.failure),
			diagnostics.innovation[0], diagnostics.innovation[1], diagnostics.innovation[2],
			diagnostics.has_gamma ? "" : "unavailable ",
			diagnostics.gamma, diagnostics.gate_gamma_max);
	}

	// -------------------------------------------------------------------------
	// FIXED-RATE ESTIMATOR LOOP
	//
	// This is intentionally laid out like SimpleSubPub::Run(): compute dt,
	// predict once every loop, then optionally fuse newly received measurements.
	// -------------------------------------------------------------------------
	void runEstimator()
	{
		const auto loop_time = std::chrono::steady_clock::now();
		// Read this inexpensive parameter every loop so the fusion rate can be
		// changed at runtime with `ros2 param set`.
		measurement_fuse_ratio_ = std::clamp(
			get_parameter("measurement_fuse_ratio").as_double(), 0.0, 1.0);
		updateTuningFromParameters();

		if ((!estimator_initialized_ || reset_requested_) && gps_measurement_.valid) {
			initializeFromLatestOdometry();
			publishEstimate();
			return;
		}

		if (!estimator_initialized_) {
			return;
		}

		const double dt = std::chrono::duration<double>(loop_time - last_loop_time_).count();
		last_loop_time_ = loop_time;

		if (!finite(dt) || dt <= 0.0) {
			return;
		}

		if (dt > reset_gap_s_) {
			estimator_initialized_ = false;
			reset_requested_ = true;
			RCLCPP_WARN(get_logger(), "Estimator loop gap %.3f s; reinitializing from odometry", dt);
			return;
		}

		// =====================================================================
		// 1. PREDICT -- called every timer tick (default: 200 Hz)
		updateForceNoise();
		// =====================================================================
		const int prediction_steps = std::max(
			1, static_cast<int>(std::ceil(dt / kMaximumEkfStepSeconds)));
		const float prediction_dt = static_cast<float>(dt / prediction_steps);

		for (int step = 0; step < prediction_steps; ++step) {
			const bool prediction_ok = ekf_.predictFromWheelSpeed(
				rearWheelSpeedInput(),
				process_inputs_.roadwheel_angle_rad,
				process_inputs_.brake,
				prediction_dt);

			if (!prediction_ok || !ekf_.checkHealth()) {
				handleEkfHealthFailure();
				publishEstimate();
				return;
			}
		}

		// =====================================================================
		// 2. FUSE MEASUREMENTS -- rate controlled by measurement_fuse_ratio
		// =====================================================================
		const bool measurement_updated =
			gps_measurement_.updated ||
			gyro_measurement_.updated ||
			accel_measurement_.updated;

		debug_innovations_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_nis_.fill(std::numeric_limits<float>::quiet_NaN());

		if (measurement_updated && shouldFuseMeasurements(measurement_fuse_ratio_)) {
			if (fuse_gps_velocity_ && gps_measurement_.updated && gps_measurement_.valid) {
				const unsigned count = ekf_.updateCount();
				last_gps_accepted_ = ekf_.fuseGpsVelNED(
					gps_measurement_.velocity_ned[0],
					gps_measurement_.velocity_ned[1],
					gps_measurement_.velocity_ned[2],
					gps_measurement_.q_nb);
				recordInnovation(count, {BetaEKF::VX, BetaEKF::VY}, 0);
				if (!last_gps_accepted_) {
					warnFusionRejected("GPS velocity");
				}
			}
		}

			if (fuse_gyro_ && gyro_measurement_.updated && gyro_measurement_.valid) {
				const unsigned count = ekf_.updateCount();
				last_gyro_accepted_ = ekf_.fuseGyro(gyro_measurement_.gyro_frd);
				recordInnovation(count, {BetaEKF::YAW_RATE}, 1);
				if (!last_gyro_accepted_) {
					warnFusionRejected("Gyro");
				}
			}

			if (accel_measurement_.updated && accel_measurement_.valid) {
				const unsigned count = ekf_.updateCount();
				last_accel_accepted_ = ekf_.fuseAccel(accel_measurement_.accel_frd);
				recordInnovation(count, {BetaEKF::DELTA_FX, BetaEKF::DELTA_FY}, 2);
				// if (!last_accel_accepted_) {
				// 	warnFusionRejected("Acceleration");
				// }
			}

		// Match the PX4 update semantics: a sample skipped by the ratio is not
		// fused later. A future callback must provide a new sample.
		const bool accel_new = accel_measurement_.updated && accel_measurement_.valid;
		gps_measurement_.updated = false;
		gyro_measurement_.updated = false;
		accel_measurement_.updated = false;

		// Model-validity and friction-consistency weights, then friction
		// information -> c_mu and the P_mu floor.
		updateMuDomain(loop_time);
		updateMuConsistency(loop_time, accel_new);
		ekf_.finalizeMuCycle();

		if (!ekf_.checkHealth()) {
			handleEkfHealthFailure();
			publishEstimate();
			return;
		}

		// Debug j_mu diagnostic; skipped entirely (no extra CasADi call) when disabled.
		debug_j_mu_enable_ = get_parameter("debug_j_mu_enable").as_bool();

		if (debug_j_mu_enable_) {
			debug_mu_scale_ref_ = static_cast<float>(get_parameter("debug_mu_scale_ref").as_double());
			debug_j_mu_ = computeDebugMuSensitivity();
		} else {
			debug_j_mu_ = std::numeric_limits<float>::quiet_NaN();
		}

		// Debug tire forces / utilization; skipped entirely when disabled.
		debug_tire_util_enable_ = get_parameter("debug_tire_util_enable").as_bool();
		debug_tire_forces_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_gamma_.fill(std::numeric_limits<float>::quiet_NaN());
		debug_slip_.fill(std::numeric_limits<float>::quiet_NaN());

		if (debug_tire_util_enable_) {
			debug_tire_util_min_speed_ = get_parameter("debug_tire_util_min_speed").as_double();
			computeDebugTireUtilization();
		}

		publishEstimate();
	}

	// -------------------------------------------------------------------------
	// DEBUG DIAGNOSTIC: model tire forces and friction-ellipse utilization
	//
	// Evaluates xal_tire_forces on local copies at the current EKF state (with
	// the estimated mu_scale) and inputs. Fills debug_tire_forces_, the model
	// wheel slip debug_slip_ = [kappa_f, kappa_r, alpha_f, alpha_r] and, above
	// debug_tire_util_min_speed_, debug_gamma_. The EKF is not touched.
	// -------------------------------------------------------------------------
	void computeDebugTireUtilization()
	{
		std::array<float, XAL_TIRE_N_FORCES> forces{};
		std::array<float, XAL_TIRE_N_GAMMA> gamma{};
		std::array<float, XAL_TIRE_N_SLIP> slip{};

		if (!evaluateTireModel(ekf_.muScale(), forces, gamma, &slip)) {
			return;  // Leave the outputs NaN.
		}

		debug_tire_forces_ = forces;
		debug_slip_ = slip;

		const double speed = std::hypot(ekf_.vx(), ekf_.vy());

		if (speed >= debug_tire_util_min_speed_) {
			debug_gamma_ = gamma;
		}
	}

	// Evaluates xal_tire_forces on local copies at the current EKF state and
	// inputs, with mu_scale replaced by the given value. slip (optional) receives
	// [kappa_f, kappa_r, alpha_f, alpha_r]. Returns false if the CasADi call
	// fails or any requested output is non-finite.
	bool evaluateTireModel(
		float mu_scale,
		std::array<float, XAL_TIRE_N_FORCES> &forces,
		std::array<float, XAL_TIRE_N_GAMMA> &gamma,
		std::array<float, XAL_TIRE_N_SLIP> *slip = nullptr) const
	{
		casadi_real x_in[BetaEKF::NX] {
			ekf_.posE(), ekf_.posN(), ekf_.psi(), ekf_.vx(), ekf_.vy(), ekf_.yawRate(),
			ekf_.deltaFxHat(), ekf_.deltaFyHat(), mu_scale
		};
		casadi_real u_in[XAL_EKF_NU] {
			rearWheelSpeedInput(),
			process_inputs_.roadwheel_angle_rad,
			process_inputs_.brake
		};

		casadi_real forces_raw[XAL_TIRE_N_FORCES] {};
		casadi_real gamma_raw[XAL_TIRE_N_GAMMA] {};
		casadi_real slip_raw[XAL_TIRE_N_SLIP] {};

		const casadi_real *arg[XAL_TIRE_SZ_ARG] {};
		casadi_real *res[XAL_TIRE_SZ_RES] {};
		casadi_int iw[XAL_TIRE_SZ_IW] {};
		casadi_real w[XAL_TIRE_SZ_W] {};

		arg[0] = x_in;
		arg[1] = u_in;
		res[0] = forces_raw;
		res[1] = gamma_raw;
		res[2] = slip_raw;

		if (xal_tire_forces(arg, res, iw, w, 0) != 0) {
			return false;
		}

		for (int i = 0; i < XAL_TIRE_N_FORCES; ++i) {
			forces[i] = static_cast<float>(forces_raw[i]);
			if (!std::isfinite(forces[i])) {
				return false;
			}
		}

		for (int i = 0; i < XAL_TIRE_N_GAMMA; ++i) {
			gamma[i] = static_cast<float>(gamma_raw[i]);
			if (!std::isfinite(gamma[i])) {
				return false;
			}
		}

		if (slip != nullptr) {
			for (int i = 0; i < XAL_TIRE_N_SLIP; ++i) {
				(*slip)[i] = static_cast<float>(slip_raw[i]);
				if (!std::isfinite((*slip)[i])) {
					return false;
				}
			}
		}

		return true;
	}

	// -------------------------------------------------------------------------
	// FRICTION-CONSISTENCY GATE for the mu_scale update
	//
	// A true friction change needs the same mu in every direction; a model
	// mismatch usually does not (e.g. at slip ramps the longitudinal force wants
	// a higher mu than the lateral force). Per new accel sample:
	//   - evaluate the continuous model at the EKF state with fcog replaced by
	//     the measured specific force (correct load transfer) and mu = mu_hat;
	//   - instantaneous model specific force f = a + d(fcog)/dt / k and its
	//     friction sensitivity g = d f / d mu = A[fcog, mu] / k (k = fcog filter rate);
	//   - recursive least squares with forgetting (window tau) for the mu that
	//     makes f match the measured a, using f(mu) ~ f + g (mu - mu_hat):
	//       N <- lambda N + g (a - f + g mu_hat),  G <- lambda G + g^2,  mu* = N / G
	//   - a direction is identifiable when its window-RMS g >= min_sensitivity
	//     (tire saturated in that direction);
	//   - w_xy = 1 for |mu_x* - mu_y*| <= d_ok, 0 for >= d_bad, linear between,
	//     held at its minimum for hold_s after any w_xy < 1.
	// w_xy multiplies c_mu (gain only), like w_domain.
	// -------------------------------------------------------------------------
	// -------------------------------------------------------------------------
	// SLIP-DEPENDENT TIRE-FORCE PROCESS NOISE
	//
	// The Fiala tire-force prediction has an error w_f = [df_x, df_y] (body FLU
	// specific force) whose size depends on the rear normalised combined slip
	//   rho = z_r / 3,  z_r = sqrt((C_x kappa_r / (mu mu_x F_zr))^2
	//                            + (C_y tan(alpha_r) / (mu mu_y F_zr))^2),
	// mu = estimated mu_scale. With the model specific force
	//   f = [(F_xf cos d - F_yf sin d + F_xr) / m, (F_xf sin d + F_yf cos d + F_yr) / m],
	// u = f / |f|, v = [-u_y, u_x]:
	//   Sigma_f = sigma_par(rho)^2 u u^T + sigma_perp(rho)^2 v v^T     [(m/s^2)^2]
	//   S_f     = scale * 2 tau_c * Sigma_f                           [(m/s^2)^2 s]
	// and the core adds Q += L_f S_f L_f^T dt (BetaEKF::setForceNoiseIntensity()).
	// S_f = 0 (nominal Q) when disabled, below v_min / f_min, or on any failure.
	// -------------------------------------------------------------------------
	void updateForceNoise()
	{
		const float nan = std::numeric_limits<float>::quiet_NaN();
		float S[2][2] {};
		force_rho_ = nan;
		force_sigma_ = {{nan, nan}};

		if (get_parameter("tuning.q_force_enable").as_bool() && evaluateForceNoise(S)) {
			ekf_.setForceNoiseIntensity(S);
			return;
		}

		const float zero[2][2] {};
		ekf_.setForceNoiseIntensity(zero);
	}

	static double polyval(const std::vector<double> &c, double x)
	{
		double y = 0.0;
		for (auto it = c.rbegin(); it != c.rend(); ++it) {
			y = y * x + *it;
		}
		return y;
	}

	bool evaluateForceNoise(float S[2][2])
	{
		if (ekf_.vx() <= get_parameter("tuning.q_force_v_min").as_double()) {
			return false;
		}

		const float mu = ekf_.muScale();
		std::array<float, XAL_TIRE_N_FORCES> forces{};
		std::array<float, XAL_TIRE_N_GAMMA> gamma{};
		std::array<float, XAL_TIRE_N_SLIP> slip{};

		if (!(mu > 0.F) || !evaluateTireModel(mu, forces, gamma, &slip)) {
			return false;
		}

		const double m = get_parameter("tuning.q_force_mass").as_double();
		const double d = process_inputs_.roadwheel_angle_rad;
		const double fx = (forces[0] * std::cos(d) - forces[1] * std::sin(d) + forces[3]) / m;
		const double fy = (forces[0] * std::sin(d) + forces[1] * std::cos(d) + forces[4]) / m;
		const double F = std::hypot(fx, fy);

		const double fz_r = std::max(static_cast<double>(forces[5]), 1.0);
		const double zx = get_parameter("tuning.q_force_rear_c_x").as_double() * slip[1]
			/ (mu * get_parameter("tuning.q_force_rear_mu_x").as_double() * fz_r);
		const double zy = get_parameter("tuning.q_force_rear_c_y").as_double() * std::tan(slip[3])
			/ (mu * get_parameter("tuning.q_force_rear_mu_y").as_double() * fz_r);
		const double rho = std::hypot(zx, zy) / 3.0;

		if (!std::isfinite(F) || !std::isfinite(rho)) {
			return false;
		}

		force_rho_ = static_cast<float>(rho);
		const double rho_max = get_parameter("tuning.q_force_rho_max").as_double();
		const double sigma_min = get_parameter("tuning.q_force_sigma_min").as_double();
		const double x = std::log1p(std::clamp(rho, 0.0, std::max(rho_max, 0.0)));
		const double s_par = std::max(polyval(get_parameter("tuning.q_force_coef_par").as_double_array(), x), sigma_min);
		const double s_perp = std::max(polyval(get_parameter("tuning.q_force_coef_perp").as_double_array(), x), sigma_min);
		force_sigma_ = {{static_cast<float>(s_par), static_cast<float>(s_perp)}};

		if (F < get_parameter("tuning.q_force_f_min").as_double()) {
			return false;  // force direction undefined: nominal Q
		}

		const double ux = fx / F, uy = fy / F;
		const double vx = -uy, vy = ux;
		const double k = std::max(get_parameter("tuning.q_force_scale").as_double(), 0.0)
			* 2.0 * std::max(get_parameter("tuning.q_force_tau_c").as_double(), 0.0);
		const double a = s_par * s_par, b = s_perp * s_perp;
		S[0][0] = static_cast<float>(k * (a * ux * ux + b * vx * vx));
		S[1][1] = static_cast<float>(k * (a * uy * uy + b * vy * vy));
		S[0][1] = S[1][0] = static_cast<float>(k * (a * ux * uy + b * vx * vy));
		return std::isfinite(S[0][0]) && std::isfinite(S[1][1]) && std::isfinite(S[0][1]);
	}

	void resetMuConsistency()
	{
		mu_xy_num_.fill(0.0); mu_xy_den_.fill(0.0); mu_xy_wsum_ = 0.0;
		mu_star_.fill(std::numeric_limits<float>::quiet_NaN());
		mu_star_sensitivity_.fill(std::numeric_limits<float>::quiet_NaN());
		mu_xy_weight_ = 1.0F; mu_xy_hold_value_ = 1.0F;
		mu_xy_hold_until_ = std::chrono::steady_clock::time_point{};
		mu_xy_last_time_ = std::chrono::steady_clock::time_point{};
		ekf_.setMuConsistencyWeight(1.0F);
	}

	void updateMuConsistency(std::chrono::steady_clock::time_point now, bool accel_new)
	{
		const bool gate = get_parameter("tuning.mu_xy_gate_enable").as_bool();
		const bool debug = get_parameter("debug_mu_star_enable").as_bool();

		if (!gate && !debug) {
			resetMuConsistency();
			return;
		}

		if (accel_new) {
			const double tau = std::max(get_parameter("tuning.mu_xy_gate_tau").as_double(), 1e-3);
			const double dt = mu_xy_last_time_ == std::chrono::steady_clock::time_point{}
				? 1.0 / loop_rate_hz_
				: std::chrono::duration<double>(now - mu_xy_last_time_).count();
			mu_xy_last_time_ = now;
			const double lambda = std::exp(-std::clamp(dt, 0.0, 1.0) / tau);

			// Measured specific force in body FLU (accel is stored FRD).
			const float a_x = accel_measurement_.accel_frd[0];
			const float a_y = -accel_measurement_.accel_frd[1];
			const float mu_hat = ekf_.muScale();

			casadi_real x_in[BetaEKF::NX] {
				ekf_.posE(), ekf_.posN(), ekf_.psi(), ekf_.vx(), ekf_.vy(), ekf_.yawRate(),
				a_x, a_y, mu_hat
			};
			casadi_real u_in[XAL_EKF_NU] {
				rearWheelSpeedInput(),
				process_inputs_.roadwheel_angle_rad,
				process_inputs_.brake
			};
			casadi_real xdot[BetaEKF::NX] {};
			casadi_real A_raw[BetaEKF::NX * BetaEKF::NX] {};
			casadi_real B_raw[BetaEKF::NX * XAL_EKF_NU] {};
			const casadi_real *arg[xal_continuous_model_SZ_ARG] {};
			casadi_real *res[xal_continuous_model_SZ_RES] {};
			casadi_int iw[xal_continuous_model_SZ_IW] {};
			casadi_real w[xal_continuous_model_SZ_W] {};
			arg[0] = x_in; arg[1] = u_in;
			res[0] = xdot; res[1] = A_raw; res[2] = B_raw;

			if (xal_continuous_model(arg, res, iw, w, 0) == 0) {
				const double k[2] {XAL_INV_TIME_FCOG_X, XAL_INV_TIME_FCOG_Y};
				const double a[2] {a_x, a_y};
				const int row[2] {BetaEKF::DELTA_FX, BetaEKF::DELTA_FY};
				double f[2], g[2];
				bool finite_ok = true;

				for (int i = 0; i < 2; ++i) {
					// CasADi dense output is column-major: A[row][col] = A_raw[row + col * NX].
					f[i] = a[i] + xdot[row[i]] / k[i];
					g[i] = A_raw[row[i] + BetaEKF::MU_SCALE * BetaEKF::NX] / k[i];
					finite_ok = finite_ok && std::isfinite(f[i]) && std::isfinite(g[i]);
				}

				if (finite_ok) {
					mu_xy_wsum_ = lambda * mu_xy_wsum_ + 1.0;

					for (int i = 0; i < 2; ++i) {
						mu_xy_num_[i] = lambda * mu_xy_num_[i] + g[i] * (a[i] - f[i] + g[i] * mu_hat);
						mu_xy_den_[i] = lambda * mu_xy_den_[i] + g[i] * g[i];
					}
				}
			}
		}

		const double min_sens = get_parameter("tuning.mu_xy_gate_min_sensitivity").as_double();
		bool identifiable[2] {false, false};

		for (int i = 0; i < 2; ++i) {
			const double rms = mu_xy_wsum_ > 0.0 ? std::sqrt(mu_xy_den_[i] / mu_xy_wsum_) : 0.0;
			mu_star_sensitivity_[i] = static_cast<float>(rms);
			identifiable[i] = rms >= min_sens && mu_xy_den_[i] > 0.0;
			mu_star_[i] = identifiable[i]
				? static_cast<float>(mu_xy_num_[i] / mu_xy_den_[i])
				: std::numeric_limits<float>::quiet_NaN();
		}

		if (!gate) {
			mu_xy_weight_ = 1.0F;
			ekf_.setMuConsistencyWeight(1.0F);
			return;
		}

		const double d_ok = get_parameter("tuning.mu_xy_gate_d_ok").as_double();
		const double d_bad = std::max(get_parameter("tuning.mu_xy_gate_d_bad").as_double(), d_ok + 1e-6);
		float weight = 1.0F;

		if (identifiable[0] && identifiable[1]) {
			const double d = std::fabs(mu_star_[0] - mu_star_[1]);
			weight = static_cast<float>(std::clamp((d_bad - d) / (d_bad - d_ok), 0.0, 1.0));
		} else if (identifiable[0] || identifiable[1]) {
			weight = get_parameter("tuning.mu_xy_gate_require_both").as_bool() ? 0.0F : 1.0F;
		}

		const double hold_s = std::max(get_parameter("tuning.mu_xy_gate_hold_s").as_double(), 0.0);

		if (weight < 1.0F) {
			mu_xy_hold_value_ = now < mu_xy_hold_until_ ? std::min(mu_xy_hold_value_, weight) : weight;
			mu_xy_hold_until_ = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
				std::chrono::duration<double>(hold_s));
		}

		if (now < mu_xy_hold_until_) {
			weight = std::min(weight, mu_xy_hold_value_);
		}

		mu_xy_weight_ = weight;
		ekf_.setMuConsistencyWeight(weight);
	}

	// -------------------------------------------------------------------------
	// MODEL-VALIDITY DOMAIN for the mu_scale update
	//
	// The vehicle model is only trusted below the friction limit. The domain is
	// left (weight 0, held for mu_domain_hold_s afterwards) when:
	//   - either axle's tire utilization exceeds mu_domain_gamma_max, with
	//     gamma evaluated at a cautious mu_scale - 2*sqrt(P_mu) so that an
	//     over-estimated mu_scale cannot hide saturation;
	//   - the front wheels lock (measured slip ratio < -mu_domain_kappa_lock),
	//     which the model cannot represent (no front wheel speed in the model);
	//   - the vehicle is not moving forward (vx <= 0.5 m/s).
	// gamma is normalized by friction, so the limits carry over between surfaces.
	// -------------------------------------------------------------------------
	void updateMuDomain(std::chrono::steady_clock::time_point now)
	{
		mu_domain_enable_ = get_parameter("tuning.mu_domain_enable").as_bool();
		const double gamma_max = get_parameter("tuning.mu_domain_gamma_max").as_double();
		const double kappa_lock = get_parameter("tuning.mu_domain_kappa_lock").as_double();
		const double hold_s = get_parameter("tuning.mu_domain_hold_s").as_double();

		mu_domain_gamma_ = std::numeric_limits<float>::quiet_NaN();
		mu_domain_kappa_front_ = std::numeric_limits<float>::quiet_NaN();

		if (!mu_domain_enable_) {
			mu_domain_weight_ = 1.0F;
			ekf_.setMuDomainWeight(mu_domain_weight_);
			return;
		}

		const float vx = ekf_.vx();
		const float sigma_mu = std::sqrt(std::max(ekf_.varMuScale(), 0.0F));
		const float mu_cautious = std::max(ekf_.muScale() - 2.0F * sigma_mu, 0.05F);

		std::array<float, XAL_TIRE_N_FORCES> forces{};
		std::array<float, XAL_TIRE_N_GAMMA> gamma{};
		const bool tire_ok = evaluateTireModel(mu_cautious, forces, gamma);

		if (tire_ok) {
			mu_domain_gamma_ = std::max(gamma[0], gamma[1]);
		}

		if (front_wheel_speed_valid_ && std::fabs(vx) > 3.0F) {
			mu_domain_kappa_front_ = (front_wheel_speed_mps_ - vx) / std::fabs(vx);
		}

		const bool invalid =
			!tire_ok ||
			mu_domain_gamma_ > gamma_max ||
			(std::isfinite(mu_domain_kappa_front_) && mu_domain_kappa_front_ < -kappa_lock) ||
			vx <= 0.5F;

		if (invalid) {
			mu_domain_last_invalid_ = now;
		}

		const double since_invalid =
			std::chrono::duration<double>(now - mu_domain_last_invalid_).count();
		mu_domain_weight_ = since_invalid < hold_s ? 0.0F : 1.0F;
		ekf_.setMuDomainWeight(mu_domain_weight_);
	}

	// -------------------------------------------------------------------------
	// DEBUG DIAGNOSTIC: process-model sensitivity to mu_scale
	//
	// Re-evaluates the generated discrete model on local copies only, at the
	// current EKF state but with mu_scale = debug_mu_scale_ref_ and a fixed
	// nominal dt, and returns ||F[3..7][MU_SCALE]||_2 (vehicle rows, self-term
	// excluded). The EKF state, covariance, and update logic are not touched.
	// -------------------------------------------------------------------------
	float computeDebugMuSensitivity() const
	{
		casadi_real x_in[BetaEKF::NX] {
			ekf_.posE(), ekf_.posN(), ekf_.psi(), ekf_.vx(), ekf_.vy(), ekf_.yawRate(),
			ekf_.deltaFxHat(), ekf_.deltaFyHat(), debug_mu_scale_ref_
		};
		casadi_real u_in[XAL_EKF_NU] {
			rearWheelSpeedInput(),
			process_inputs_.roadwheel_angle_rad,
			process_inputs_.brake
		};
		// F_mu = dt * A_mu with forward Euler, so a fixed dt keeps loop jitter out of J_mu.
		casadi_real dt_in = static_cast<casadi_real>(1.0 / loop_rate_hz_);

		casadi_real x_next_raw[BetaEKF::NX] {};
		casadi_real F_raw[BetaEKF::NX * BetaEKF::NX] {};
		casadi_real G_raw[BetaEKF::NX * XAL_EKF_NU] {};

		const casadi_real *arg[XAL_PREDICT_SZ_ARG] {};
		casadi_real *res[XAL_PREDICT_SZ_RES] {};
		casadi_int iw[XAL_PREDICT_SZ_IW] {};
		casadi_real w[XAL_PREDICT_SZ_W] {};

		arg[0] = x_in;
		arg[1] = u_in;
		arg[2] = &dt_in;
		res[0] = x_next_raw;
		res[1] = F_raw;
		res[2] = G_raw;

		if (xal_discrete_predict(arg, res, iw, w, 0) != 0) {
			return std::numeric_limits<float>::quiet_NaN();
		}

		// CasADi dense output is column-major: F[row][col] = F_raw[row + col * NX].
		// Rows 0..2 (pos_e, pos_n, psi) are exactly zero for one Euler step;
		// row MU_SCALE is the trivial self-transition and is excluded.
		float j2 = 0.0F;

		for (int row = BetaEKF::VX; row <= BetaEKF::DELTA_FY; ++row) {
			const float value = static_cast<float>(F_raw[row + BetaEKF::MU_SCALE * BetaEKF::NX]);
			j2 += value * value;
		}

		return std::isfinite(j2) ? std::sqrt(j2) : std::numeric_limits<float>::quiet_NaN();
	}

	void publishEstimate()
	{
		if (!ekf_.initialized() || !estimator_initialized_ || !ekf_.healthy()) {
			return;
		}

		const auto stamp = now();
		msg::BetaEkfState state;
		state.header.stamp = static_cast<builtin_interfaces::msg::Time>(stamp);
		state.header.frame_id = odom_frame_;
		// State frame convention: position/yaw are world ENU; velocity and rate
		// are body FLU. odom_frame_ must name the corresponding world frame.
		state.initialized = estimator_initialized_;
		state.vehicle_input_stale = !process_inputs_.received;
		state.gps_velocity_accepted = last_gps_accepted_;
		state.gyro_accepted = last_gyro_accepted_;
		state.fuse_freq = static_cast<float>(measurement_fuse_ratio_ * loop_rate_hz_);
		state.accel_accepted = last_accel_accepted_;
		state.state = {{
			ekf_.posE(), ekf_.posN(), ekf_.psi(), ekf_.vx(), ekf_.vy(), ekf_.yawRate(),
			ekf_.deltaFxHat(), ekf_.deltaFyHat(), ekf_.muScale()
		}};
		// state[0:2] and state[2] are world ENU; state[3:5] are body FLU;
		// state[6:7] are body FLU force estimates; state[8] is the global
		// friction scale factor.
		state.variance = {{
			ekf_.varPosE(), ekf_.varPosN(), ekf_.varPsi(), ekf_.varVx(), ekf_.varVy(),
			ekf_.varYawRate(), ekf_.varDeltaFxHat(), ekf_.varDeltaFyHat(),
			ekf_.varMuScale()
		}};
		state.rear_wheel_speed_input = rearWheelSpeedInput();
		state.beta_rad = ekf_.beta();
		state.w_domain = mu_domain_weight_;
		state.w_speed = ekf_.muSpeedWeight();
		state.w_xy = mu_xy_weight_;
		state.gamma_domain = mu_domain_gamma_;
		state.kappa_front = mu_domain_kappa_front_;
		state.i_mu = ekf_.muInformation();
		state.i_mu_filt = ekf_.muInformationFiltered();
		state.c_mu = ekf_.muConfidence();
		state_publisher_->publish(state);

		// Debug outputs with the same header, so both topics match by stamp.
		msg::BetaEkfDebug debug;
		debug.header = state.header;
		debug.j_mu = debug_j_mu_;
		debug.mu_scale_ref = debug_j_mu_enable_
			? debug_mu_scale_ref_
			: std::numeric_limits<float>::quiet_NaN();
		debug.tire_forces = debug_tire_forces_;
		debug.gamma = debug_gamma_;
		debug.kappa = {{debug_slip_[0], debug_slip_[1]}};
		debug.alpha = {{debug_slip_[2], debug_slip_[3]}};
		for (int channel = 0; channel < BetaEKF::MU_CH_COUNT; ++channel) {
			debug.i_mu_by_channel[channel] = ekf_.muInformationByChannel()[channel];
		}
		for (int i = 0; i < BetaEKF::NX; ++i) {
			debug.xi[i] = ekf_.muSensitivityVector()[i];
			debug.innovations[i] = debug_innovations_[i];
		}
		debug.mu_star = {{mu_star_[0], mu_star_[1]}};
		debug.mu_star_sensitivity = {{mu_star_sensitivity_[0], mu_star_sensitivity_[1]}};
		debug.nis = debug_nis_;
		debug.rho_r = force_rho_;
		debug.force_sigma = {{force_sigma_[0], force_sigma_[1]}};
		for (int i = 0; i < 4; ++i) {
			debug.q_force_diag[i] = ekf_.diagnostics().q_force_diag[i];
		}
		debug_publisher_->publish(debug);

		nav_msgs::msg::Odometry odometry;
		odometry.header = state.header;
		odometry.child_frame_id = base_frame_;
		odometry.pose.pose.position.x = ekf_.posE();
		odometry.pose.pose.position.y = ekf_.posN();
		odometry.pose.pose.orientation.w = std::cos(0.5 * ekf_.psi());
		odometry.pose.pose.orientation.z = std::sin(0.5 * ekf_.psi());
		odometry.twist.twist.linear.x = ekf_.vx();
		odometry.twist.twist.linear.y = ekf_.vy();
		odometry.twist.twist.angular.z = ekf_.yawRate();
		odometry.pose.covariance[0] = ekf_.varPosE();
		odometry.pose.covariance[7] = ekf_.varPosN();
		odometry.pose.covariance[14] = kUnsupportedVariance;
		odometry.pose.covariance[21] = kUnsupportedVariance;
		odometry.pose.covariance[28] = kUnsupportedVariance;
		odometry.pose.covariance[35] = ekf_.varPsi();
		odometry.twist.covariance[0] = ekf_.varVx();
		odometry.twist.covariance[7] = ekf_.varVy();
		odometry.twist.covariance[14] = kUnsupportedVariance;
		odometry.twist.covariance[21] = kUnsupportedVariance;
		odometry.twist.covariance[28] = kUnsupportedVariance;
		odometry.twist.covariance[35] = ekf_.varYawRate();
		odometry_publisher_->publish(odometry);

		std_msgs::msg::Float32 beta;
		beta.data = ekf_.beta();
		beta_publisher_->publish(beta);
	}

	void resetCallback(
		const std::shared_ptr<std_srvs::srv::Trigger::Request>,
		std::shared_ptr<std_srvs::srv::Trigger::Response> response)
	{
		reset_requested_ = true;
		response->success = true;
		response->message = gps_measurement_.valid
			? "EKF will reset from the latest odometry sample"
			: "Reset queued; waiting for the first odometry sample";
	}

	BetaEKF ekf_;
	ProcessInputs process_inputs_{};
	GpsVelocityMeasurement gps_measurement_{};
	GyroMeasurement gyro_measurement_{};
	AccelMeasurement accel_measurement_{};

	double loop_rate_hz_{200.0};
	double measurement_fuse_ratio_{1.0};
	double measurement_fuse_accumulator_{0.0};
	double reset_gap_s_{0.5};
	bool fuse_gps_velocity_{true};
	bool fuse_gyro_{true};
	double wheel_speed_scale_{1.019};
	bool estimator_initialized_{false};
	bool reset_requested_{false};
	bool last_gps_accepted_{false};
	bool last_gyro_accepted_{false};
	bool last_accel_accepted_{false};
	bool debug_j_mu_enable_{false};
	float debug_mu_scale_ref_{1.0F};
	float debug_j_mu_{std::numeric_limits<float>::quiet_NaN()};
	bool debug_tire_util_enable_{false};
	double debug_tire_util_min_speed_{2.0};
	bool mu_domain_enable_{false};
	float mu_domain_weight_{1.0F};
	float mu_domain_gamma_{std::numeric_limits<float>::quiet_NaN()};
	float mu_domain_kappa_front_{std::numeric_limits<float>::quiet_NaN()};
	std::chrono::steady_clock::time_point mu_domain_last_invalid_{};
	float front_wheel_speed_mps_{0.0F};
	bool front_wheel_speed_valid_{false};
	std::array<float, XAL_TIRE_N_FORCES> debug_tire_forces_{{
		std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN(),
		std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN(),
		std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()
	}};
	std::array<float, XAL_TIRE_N_GAMMA> debug_gamma_{{
		std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()
	}};
	// [kappa_f, kappa_r, alpha_f, alpha_r]
	// Innovation z - h(x_prior) of this loop's fusions, state order; NaN if not fused.
	std::array<float, BetaEKF::NX> debug_innovations_{};
	// NIS y^T S^-1 y of this loop's fusions [gps_vel (2), gyro (1), accel (2)]; NaN if not fused.
	std::array<float, 3> debug_nis_{};
	// Friction-consistency gate state (updateMuConsistency()).
	std::array<double, 2> mu_xy_num_{};
	std::array<double, 2> mu_xy_den_{};
	double mu_xy_wsum_{0.0};
	std::array<float, 2> mu_star_{{std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()}};
	std::array<float, 2> mu_star_sensitivity_{{std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()}};
	float mu_xy_weight_{1.0F};
	float force_rho_{std::numeric_limits<float>::quiet_NaN()};
	std::array<float, 2> force_sigma_{{std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()}};
	float mu_xy_hold_value_{1.0F};
	std::chrono::steady_clock::time_point mu_xy_hold_until_{};
	std::chrono::steady_clock::time_point mu_xy_last_time_{};
	std::array<float, XAL_TIRE_N_SLIP> debug_slip_{{
		std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN(),
		std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()
	}};
	std::string odom_frame_;
	std::string base_frame_;
	std::string vehicle_state_topic_;
	std::string state_topic_;
	std::string odometry_output_topic_;
	std::string beta_topic_;
	std::string debug_topic_;

	std::chrono::steady_clock::time_point last_loop_time_{std::chrono::steady_clock::now()};

	rclcpp::Publisher<msg::BetaEkfState>::SharedPtr state_publisher_;
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
	rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr beta_publisher_;
	rclcpp::Publisher<msg::BetaEkfDebug>::SharedPtr debug_publisher_;
	rclcpp::Subscription<bng_msgs::msg::BngVehicleStateMsg>::SharedPtr vehicle_state_subscription_;
	rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
	rclcpp::TimerBase::SharedPtr estimator_timer_;
};

}  // namespace beta_ekf_ros

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<beta_ekf_ros::BetaEkfNode>());
	rclcpp::shutdown();
	return 0;
}
