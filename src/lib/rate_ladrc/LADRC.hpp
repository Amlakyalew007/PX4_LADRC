/****************************************************************************
 *
 * Copyright (c) 2019-2024 PX4 Development
 *
 ****************************************************************************/

/**
 * @file LADRC.hpp
 *
 * Linear Active Disturbance Rejection Control (LADRC) implementation
 * for angular rate control.
 *
 * Components:
 *  - Tracking Differentiator (TD): Smooths setpoint and provides derivative
 *  - Extended State Observer (ESO): Estimates states and total disturbance
 *  - Error Combiner (EC): Linear State Error Feedback with disturbance compensation
 */

#pragma once

#include <float.h>
#include <mathlib/mathlib.h>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/defines.h>

/**
 * @class TrackingDifferentiator
 *
 * Second-order linear tracking differentiator.
 * Provides smooth transition for setpoint and its derivative estimate.
 *
 * Transfer function: G(s) = ω_n² / (s² + 2ξω_n·s + ω_n²)
 */
class TrackingDifferentiator
{
public:
	TrackingDifferentiator() { reset(); }
	~TrackingDifferentiator() = default;

	/**
	 * Set TD coefficients directly
	 * @param a0 ω_n² (natural frequency squared)
	 * @param a1 2ξω_n (damping term)
	 */
	void setCoefficients(const float a0, const float a1)
	{
		_a0 = math::max(a0, 0.0f);
		_a1 = math::max(a1, 0.0f);
	}

	/**
	 * Set TD parameters using damping ratio and natural frequency
	 * @param xi Damping ratio
	 * @param wn Natural frequency in rad/s
	 */
	void setParameters(const float xi, const float wn)
	{
		const float wn_safe = math::max(wn, 0.0f);
		const float xi_safe = math::max(xi, 0.0f);
		_a0 = wn_safe * wn_safe;
		_a1 = 2.0f * xi_safe * wn_safe;
	}

	/**
	 * Set state limits for safety
	 * @param v1_limit Maximum absolute value for tracking signal
	 * @param v2_limit Maximum absolute value for differential signal
	 */
	void setLimits(const float v1_limit, const float v2_limit)
	{
		_v1_limit = math::max(v1_limit, 0.0f);
		_v2_limit = math::max(v2_limit, 0.0f);
	}

	/**
	 * Update TD states
	 * @param input Setpoint input signal
	 * @param dt Time step in seconds
	 */
	void update(const float input, const float dt)
	{
		if (dt < FLT_EPSILON || !PX4_ISFINITE(input)) {
			return;
		}

		_v = input;

		// Semi-implicit Euler
		const float v2_new = _v2 + dt * (_a0 * (_v - _v1) - _a1 * _v2);
		_v1 += dt * v2_new;
		_v2 = v2_new;

		// Constrain outputs if limits are set
		if (_v1_limit > 0.0f) {
			_v1 = math::constrain(_v1, -_v1_limit, _v1_limit);
		}

		if (_v2_limit > 0.0f) {
			_v2 = math::constrain(_v2, -_v2_limit, _v2_limit);
		}

		// Safety check for NaN
		if (!PX4_ISFINITE(_v1) || !PX4_ISFINITE(_v2)) {
			reset();
		}
	}

	/**
	 * Initialize TD state to a specific value (for bumpless transfer)
	 * @param v1_init Initial tracking signal value
	 */
	void initializeState(const float v1_init)
	{
		_v = v1_init;
		_v1 = v1_init;
		_v2 = 0.0f;
	}

	float getInputSignal() const { return _v; }
	float getTrackingSignal() const { return _v1; }
	float getDifferentialSignal() const { return _v2; }

	void reset()
	{
		_v = 0.0f;
		_v1 = 0.0f;
		_v2 = 0.0f;
	}

private:
	float _v{0.0f};    ///< Input signal
	float _v1{0.0f};   ///< Tracking signal (smoothed input)
	float _v2{0.0f};   ///< Differential signal (derivative estimate)

	float _a0{0.0f};   ///< ω_n²
	float _a1{0.0f};   ///< 2ξω_n

	float _v1_limit{0.0f}; ///< Tracking signal limit
	float _v2_limit{0.0f}; ///< Differential signal limit
};

/**
 * @class ExtendedStateObserver
 *
 * Third-order linear Extended State Observer (ESO).
 * Estimates system output, its derivative, and total disturbance.
 *
 * State equations:
 * ż₁ = z₂ - β₀₁(z₁ - y)
 * ż₂ = z₃ + b₀u - β₀₂(z₁ - y)
 * ż₃ = -β₀₃(z₁ - y)
 *
 * Disturbance estimate: d = z₃ / b₀
 */
class ExtendedStateObserver
{
public:
	ExtendedStateObserver() = default;
	~ExtendedStateObserver() = default;

	/**
	 * Set ESO coefficients directly
	 * @param b0 Control gain (model parameter)
	 * @param beta01 Observer gain 1
	 * @param beta02 Observer gain 2
	 * @param beta03 Observer gain 3
	 */
	void setCoefficients(const float b0, const float beta01, const float beta02, const float beta03)
	{
		_b0 = math::max(b0, 0.0f);
		_beta01 = math::max(beta01, 0.0f);
		_beta02 = math::max(beta02, 0.0f);
		_beta03 = math::max(beta03, 0.0f);
	}

	/**
	 * Set ESO parameters using bandwidth tuning method
	 * Places all observer poles at -ωc
	 *
	 * @param b0 Control gain
	 * @param wc Observer bandwidth in rad/s
	 */
	void setGainAndBandwidth(const float b0, const float wc)
	{
		_b0 = math::max(b0, 0.0f);
		const float wc_safe = math::max(wc, 0.0f);

		_beta01 = 3.0f * wc_safe;
		_beta02 = 3.0f * wc_safe * wc_safe;
		_beta03 = wc_safe * wc_safe * wc_safe;
	}

	/**
	 * Set disturbance estimate limits
	 * @param disturb_limit Symmetric disturbance limit (±limit)
	 */
	void setDisturbanceLimit(const float disturb_limit)
	{
		_disturb_limit = math::max(disturb_limit, 0.0f);
	}

	/**
	 * Set state limits for safety
	 * @param z1_limit Maximum absolute value for z1
	 * @param z2_limit Maximum absolute value for z2
	 */
	void setStateLimits(const float z1_limit, const float z2_limit)
	{
		_z1_limit = math::max(z1_limit, 0.0f);
		_z2_limit = math::max(z2_limit, 0.0f);
	}

	/**
	 * Update ESO states
	 * @param u Control input
	 * @param y Current measurement (actual rate)
	 * @param dt Time step in seconds
	 */
	void update(const float u, const float y, const float dt)
	{
		if (dt < FLT_EPSILON || !PX4_ISFINITE(y) || !PX4_ISFINITE(u)) {
			return;
		}

		// Initialize on first valid measurement
		if (!_initialized) {
			initializeStates(y);
			return;
		}

		_y = y;
		const float ey = _z1 - y;

		// Semi-implicit Euler
		const float z3_new = _z3 - dt * _beta03 * ey;
		const float z2_new = _z2 + dt * (z3_new + _b0 * u - _beta02 * ey);
		const float z1_new = _z1 + dt * (z2_new - _beta01 * ey);

		// Apply limits if set
		if (_z1_limit > 0.0f) {
			_z1 = math::constrain(z1_new, -_z1_limit, _z1_limit);
		} else {
			_z1 = z1_new;
		}

		if (_z2_limit > 0.0f) {
			_z2 = math::constrain(z2_new, -_z2_limit, _z2_limit);
		} else {
			_z2 = z2_new;
		}

		if (_disturb_limit > 0.0f) {
			_z3 = math::constrain(z3_new, -_disturb_limit * _b0, _disturb_limit * _b0);
		} else {
			_z3 = z3_new;
		}

		// Safety check
		if (!PX4_ISFINITE(_z1) || !PX4_ISFINITE(_z2) || !PX4_ISFINITE(_z3)) {
			reset();
			initializeStates(y);
		}
	}

	/**
	 * Initialize ESO states from current measurement
	 * @param y Current measurement
	 */
	void initializeStates(const float y)
	{
		_y = y;
		_z1 = y;
		_z2 = 0.0f;
		_z3 = 0.0f;
		_initialized = true;
	}

	float getB0() const { return _b0; }
	float getReference() const { return _y; }
	float getState1() const { return _z1; }
	float getState2() const { return _z2; }
	float getState3() const { return _z3; }

	/**
	 * Get estimated total disturbance (z₃/b₀)
	 */
	float getDisturbance() const
	{
		const float b0_safe = (_b0 > 1e-6f) ? _b0 : 1e-6f;
		return _z3 / b0_safe;
	}

	bool isInitialized() const { return _initialized; }

	void reset()
	{
		_y = 0.0f;
		_z1 = 0.0f;
		_z2 = 0.0f;
		_z3 = 0.0f;
		_initialized = false;
	}

private:
	float _y{0.0f};    ///< Measurement (reference)
	float _z1{0.0f};   ///< Estimated output
	float _z2{0.0f};   ///< Estimated derivative
	float _z3{0.0f};   ///< Extended state (~ disturbance * b0)

	float _disturb_limit{0.0f};
	float _z1_limit{0.0f};
	float _z2_limit{0.0f};

	float _b0{100.0f};      ///< Control gain
	float _beta01{0.0f};  ///< Observer gain 1
	float _beta02{0.0f};  ///< Observer gain 2
	float _beta03{0.0f};  ///< Observer gain 3

	bool _initialized{false};
};

/**
 * @class ErrorCombiner
 *
 * Linear State Error Feedback (LSEF) controller with disturbance compensation.
 *
 * Control law: u = (β₁·e₁ + β₂·e₂ - gain·z₃) / b₀
 *
 * Where:
 *  e₁ = v₁ - z₁ (position error)
 *  e₂ = v₂ - z₂ (velocity error)
 *  z₃ = extended state (≈ disturbance * b₀)
 */
class ErrorCombiner
{
public:
	ErrorCombiner() = default;
	~ErrorCombiner() = default;

	/**
	 * Set error feedback gains
	 * @param beta1 Position error gain
	 * @param beta2 Velocity error gain
	 */
	void setGains(const float beta1, const float beta2)
	{
		_beta1 = math::max(beta1, 0.0f);
		_beta2 = math::max(beta2, 0.0f);
	}

	/**
	 * Set output limits
	 * @param u_limit Symmetric output limit (applied as ±limit)
	 */
	void setOutputLimit(const float u_limit)
	{
		_u_limit = math::max(u_limit, 0.0f);
	}

	/**
	 * Set disturbance compensation gain
	 * @param gain Disturbance rejection gain
	 */
	void setDisturbanceGain(const float gain)
	{
		_disturb_gain = math::max(gain, 0.0f);
	}

	/**
	 * Compute control output with disturbance rejection
	 */
	float update(const float v1, const float v2, const float z1, const float z2,
		     const float z3, const float b0)
	{
		_e1 = v1 - z1;
		_e2 = v2 - z2;

		// Linear state error feedback
		_u0 = _beta1 * _e1 + _beta2 * _e2;

		// Disturbance rejection: u = (u0 - gain * z3) / b0
		const float b0_safe = (b0 > 1e-6f) ? b0 : 1.0f;
		_u = (_u0 - _disturb_gain * z3) / b0_safe;

		// Output limits
		if (_u_limit > 0.0f) {
			_u = math::constrain(_u, -_u_limit, _u_limit);
		}

		if (!PX4_ISFINITE(_u)) {
			_u = 0.0f;
		}

		return _u;
	}

	void reset()
	{
		_u0 = 0.0f;
		_u = 0.0f;
		_e1 = 0.0f;
		_e2 = 0.0f;
	}

	float getError1() const { return _e1; }
	float getError2() const { return _e2; }
	float getErrorCombined() const { return _u0; }
	float getOutput() const { return _u; }

private:
	float _u0{0.0f};
	float _u{0.0f};
	float _e1{0.0f};
	float _e2{0.0f};

	float _u_limit{0.0f};
	float _beta1{0.0f};
	float _beta2{0.0f};
	float _disturb_gain{0.0f};
};

/**
 * @class LADRC
 *
 * Complete Linear ADRC controller combining TD, ESO, and EC.
 * Provides disturbance-rejection rate control for a single axis.
 */
class LADRC
{
public:
	LADRC() = default;
	~LADRC() = default;

	TrackingDifferentiator td;   ///< Tracking differentiator
	ErrorCombiner ec;           ///< Error combiner / LSEF
	ExtendedStateObserver eso;  ///< Extended state observer

	/**
	 * Initialize LADRC from current rate (for bumpless start)
	 * @param current_rate Current measured rate
	 */
	void initialize(const float current_rate)
	{
		td.initializeState(current_rate);
		eso.reset();
		eso.initializeStates(current_rate);
		_u_prev = 0.0f;
	}

	/**
	 * Update LADRC controller
	 *
	 * @param v Rate setpoint
	 * @param y Measured rate
	 * @param dt Time step in seconds
	 * @return Control output (torque command)
	 */
	float update(const float v, const float y, const float dt)
	{
		if (dt < FLT_EPSILON) {
			return _u_prev;
		}

		const float v_safe = PX4_ISFINITE(v) ? v : 0.0f;
		const float y_safe = PX4_ISFINITE(y) ? y : 0.0f;

		// 1. Update ESO with previous control
		eso.update(_u_prev, y_safe, dt);

		// 2. Update TD
		td.update(v_safe, dt);

		// 3. Get TD outputs
		const float v1 = td.getTrackingSignal();
		const float v2 = td.getDifferentialSignal();

		// 4. Get ESO states
		const float z1 = eso.getState1();
		const float z2 = eso.getState2();
		const float z3 = eso.getState3();
		const float b0 = eso.getB0();

		// 5. Compute control
		const float u = ec.update(v1, v2, z1, z2, z3, b0);

		_u_prev = u;
		return u;
	}

	float getLastOutput() const { return _u_prev; }

	void reset()
	{
		td.reset();
		ec.reset();
		eso.reset();
		_u_prev = 0.0f;
	}

private:
	float _u_prev{0.0f};
};
