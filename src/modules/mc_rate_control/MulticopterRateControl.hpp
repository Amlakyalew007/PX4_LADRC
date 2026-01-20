/****************************************************************************
 *
 *   Copyright (c) 2013-2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <lib/rate_control/rate_control.hpp>
#include <lib/rate_ladrc/RateLADRC.hpp>

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <lib/systemlib/mavlink_log.h>

#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_controls_status.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/ladrc_status.h>
#include <uORB/topics/landing_gear.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rate_ctrl_status.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

using namespace time_literals;

/**
 * Rate control method selection
 */
enum class RateControlMethod : uint8_t {
	PID = 0,
	LADRC = 1
};

class MulticopterRateControl : public ModuleBase<MulticopterRateControl>, public ModuleParams, public px4::WorkItem
{
public:
	MulticopterRateControl(bool vtol = false);
	~MulticopterRateControl() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	/**
	 * Initialize vectors/matrices from parameters
	 */
	void parameters_updated();

	/**
	 * Initialize LADRC status publishers (multi-instance)
	 */
	void initLadrcStatusPublishers();

	/**
	 * Publish LADRC status for all axes (multi-instance)
	 */
	void publishLadrcStatus();

	/**
	 * Update actuator controls status for logging
	 */
	void updateActuatorControlsStatus(const matrix::Vector3f &torque, float dt);

	/**
	 * Publish torque setpoint to control allocator
	 */
	void publishTorqueSetpoint(const matrix::Vector3f &torque_sp, const hrt_abstime &timestamp_sample);

	/**
	 * Publish thrust setpoint to control allocator
	 */
	void publishThrustSetpoint(const hrt_abstime &timestamp_sample);

	// Controllers
	RateControl _rate_control;   ///< PID rate controller
	RateLADRC _rate_ladrc;       ///< LADRC rate controller

	// Subscriptions
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};
	uORB::Subscription _control_allocator_status_sub{ORB_ID(control_allocator_status)};
	uORB::Subscription _landing_gear_sub{ORB_ID(landing_gear)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _v_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _v_rates_sp_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};

	// Publications
	uORB::Publication<actuator_controls_status_s> _actuator_controls_status_pub{ORB_ID(actuator_controls_status_0)};
	uORB::PublicationMulti<rate_ctrl_status_s> _controller_status_pub{ORB_ID(rate_ctrl_status)};
	uORB::Publication<vehicle_rates_setpoint_s> _vehicle_rates_setpoint_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s> _vehicle_thrust_setpoint_pub;
	uORB::Publication<vehicle_torque_setpoint_s> _vehicle_torque_setpoint_pub;

	// LADRC status publishers (multi-instance with guaranteed IDs)
	orb_advert_t _ladrc_status_pub[3]{nullptr, nullptr, nullptr};
	int _ladrc_status_instance[3]{-1, -1, -1};

	// Mavlink logging
	orb_advert_t _mavlink_log_pub{nullptr};

	// State
	vehicle_control_mode_s _v_control_mode{};
	vehicle_status_s _vehicle_status{};

	bool _actuators_0_circuit_breaker_enabled{false};
	bool _landed{true};
	bool _maybe_landed{true};

	float _battery_status_scale{1.0f};

	perf_counter_t _loop_perf;

	matrix::Vector3f _rates_sp{};
	matrix::Vector3f _acro_rate_max{};
	matrix::Vector3f _thrust_sp{};

	// Low-pass filter for yaw torque
	AlphaFilter<float> _output_lpf_yaw{};

	hrt_abstime _last_run{0};

	int8_t _landing_gear{landing_gear_s::GEAR_DOWN};

	float _energy_integration_time{0.0f};
	float _control_energy[4]{0.0f, 0.0f, 0.0f, 0.0f};

	RateControlMethod _rate_method{RateControlMethod::PID};

	DEFINE_PARAMETERS(
		// ========== PID Roll Rate ==========
		(ParamFloat<px4::params::MC_ROLLRATE_P>) _param_mc_rollrate_p,
		(ParamFloat<px4::params::MC_ROLLRATE_I>) _param_mc_rollrate_i,
		(ParamFloat<px4::params::MC_RR_INT_LIM>) _param_mc_rr_int_lim,
		(ParamFloat<px4::params::MC_ROLLRATE_D>) _param_mc_rollrate_d,
		(ParamFloat<px4::params::MC_ROLLRATE_FF>) _param_mc_rollrate_ff,
		(ParamFloat<px4::params::MC_ROLLRATE_K>) _param_mc_rollrate_k,

		// ========== PID Pitch Rate ==========
		(ParamFloat<px4::params::MC_PITCHRATE_P>) _param_mc_pitchrate_p,
		(ParamFloat<px4::params::MC_PITCHRATE_I>) _param_mc_pitchrate_i,
		(ParamFloat<px4::params::MC_PR_INT_LIM>) _param_mc_pr_int_lim,
		(ParamFloat<px4::params::MC_PITCHRATE_D>) _param_mc_pitchrate_d,
		(ParamFloat<px4::params::MC_PITCHRATE_FF>) _param_mc_pitchrate_ff,
		(ParamFloat<px4::params::MC_PITCHRATE_K>) _param_mc_pitchrate_k,

		// ========== PID Yaw Rate ==========
		(ParamFloat<px4::params::MC_YAWRATE_P>) _param_mc_yawrate_p,
		(ParamFloat<px4::params::MC_YAWRATE_I>) _param_mc_yawrate_i,
		(ParamFloat<px4::params::MC_YR_INT_LIM>) _param_mc_yr_int_lim,
		(ParamFloat<px4::params::MC_YAWRATE_D>) _param_mc_yawrate_d,
		(ParamFloat<px4::params::MC_YAWRATE_FF>) _param_mc_yawrate_ff,
		(ParamFloat<px4::params::MC_YAWRATE_K>) _param_mc_yawrate_k,

		// ========== Acro Mode ==========
		(ParamFloat<px4::params::MC_ACRO_R_MAX>) _param_mc_acro_r_max,
		(ParamFloat<px4::params::MC_ACRO_P_MAX>) _param_mc_acro_p_max,
		(ParamFloat<px4::params::MC_ACRO_Y_MAX>) _param_mc_acro_y_max,
		(ParamFloat<px4::params::MC_ACRO_EXPO>) _param_mc_acro_expo,
		(ParamFloat<px4::params::MC_ACRO_EXPO_Y>) _param_mc_acro_expo_y,
		(ParamFloat<px4::params::MC_ACRO_SUPEXPO>) _param_mc_acro_supexpo,
		(ParamFloat<px4::params::MC_ACRO_SUPEXPOY>) _param_mc_acro_supexpoy,

		// ========== System ==========
		(ParamBool<px4::params::MC_BAT_SCALE_EN>) _param_mc_bat_scale_en,
		(ParamInt<px4::params::CBRK_RATE_CTRL>) _param_cbrk_rate_ctrl,
		(ParamFloat<px4::params::MC_YAW_TQ_CUTOFF>) _param_mc_yaw_tq_cutoff,

		// ========== Rate Control Method ==========
		(ParamInt<px4::params::MC_RATE_METHOD>) _param_mc_rate_method,

		// ========== LADRC Roll ==========
		(ParamFloat<px4::params::ADRC_R_TD_XI>) _param_adrc_roll_td_xi,
		(ParamFloat<px4::params::ADRC_R_TD_FREQ>) _param_adrc_roll_td_freq,
		(ParamFloat<px4::params::ADRC_R_ERR_K1>) _param_adrc_roll_err_k1,
		(ParamFloat<px4::params::ADRC_R_ERR_K2>) _param_adrc_roll_err_k2,
		(ParamFloat<px4::params::ADRC_R_DMAX>) _param_adrc_roll_dmax,
		(ParamFloat<px4::params::ADRC_R_DGAIN>) _param_adrc_roll_dgain,
		(ParamFloat<px4::params::ADRC_R_UMAX>) _param_adrc_roll_umax,
		(ParamFloat<px4::params::ADRC_R_ESO_G>) _param_adrc_roll_eso_g,
		(ParamFloat<px4::params::ADRC_R_ESO_BW>) _param_adrc_roll_eso_bw,

		// ========== LADRC Pitch ==========
		(ParamFloat<px4::params::ADRC_P_TD_XI>) _param_adrc_pitch_td_xi,
		(ParamFloat<px4::params::ADRC_P_TD_FREQ>) _param_adrc_pitch_td_freq,
		(ParamFloat<px4::params::ADRC_P_ERR_K1>) _param_adrc_pitch_err_k1,
		(ParamFloat<px4::params::ADRC_P_ERR_K2>) _param_adrc_pitch_err_k2,
		(ParamFloat<px4::params::ADRC_P_DMAX>) _param_adrc_pitch_dmax,
		(ParamFloat<px4::params::ADRC_P_DGAIN>) _param_adrc_pitch_dgain,
		(ParamFloat<px4::params::ADRC_P_UMAX>) _param_adrc_pitch_umax,
		(ParamFloat<px4::params::ADRC_P_ESO_G>) _param_adrc_pitch_eso_g,
		(ParamFloat<px4::params::ADRC_P_ESO_BW>) _param_adrc_pitch_eso_bw,

		// ========== LADRC Yaw ==========
		(ParamFloat<px4::params::ADRC_Y_TD_XI>) _param_adrc_yaw_td_xi,
		(ParamFloat<px4::params::ADRC_Y_TD_FREQ>) _param_adrc_yaw_td_freq,
		(ParamFloat<px4::params::ADRC_Y_ERR_K1>) _param_adrc_yaw_err_k1,
		(ParamFloat<px4::params::ADRC_Y_ERR_K2>) _param_adrc_yaw_err_k2,
		(ParamFloat<px4::params::ADRC_Y_DMAX>) _param_adrc_yaw_dmax,
		(ParamFloat<px4::params::ADRC_Y_DGAIN>) _param_adrc_yaw_dgain,
		(ParamFloat<px4::params::ADRC_Y_UMAX>) _param_adrc_yaw_umax,
		(ParamFloat<px4::params::ADRC_Y_ESO_G>) _param_adrc_yaw_eso_g,
		(ParamFloat<px4::params::ADRC_Y_ESO_BW>) _param_adrc_yaw_eso_bw
	)
};
