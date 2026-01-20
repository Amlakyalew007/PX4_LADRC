/****************************************************************************
 *
 *   Copyright (c) 2013-2019 PX4 Development Team. All rights reserved.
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

/**
 * @file mc_rate_control_params.c
 *
 * Parameters for multicopter rate controller
 */

/**
 * Roll rate P gain
 *
 * Roll rate proportional gain, i.e. control output for angular speed error 1 rad/s.
 *
 * @min 0.01
 * @max 0.5
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_P, 0.15f);

/**
 * Roll rate I gain
 *
 * Roll rate integral gain. Can be set to compensate static thrust difference or gravity center offset.
 *
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_I, 0.2f);

/**
 * Roll rate integrator limit
 *
 * Roll rate integrator limit. Can be set to increase the amount of integrator available to counteract disturbances or reduced to improve settling time after large roll moment trim changes.
 *
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_RR_INT_LIM, 0.30f);

/**
 * Roll rate D gain
 *
 * Roll rate differential gain. Small values help reduce fast oscillations. If value is too big oscillations will appear again.
 *
 * @min 0.0
 * @max 0.01
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_D, 0.003f);

/**
 * Roll rate feedforward
 *
 * Improves tracking performance.
 *
 * @min 0.0
 * @decimal 4
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_FF, 0.0f);

/**
 * Roll rate controller gain
 *
 * Global gain of the controller.
 *
 * This gain scales the P, I and D terms of the controller:
 * output = MC_ROLLRATE_K * (MC_ROLLRATE_P * error
 * 			     + MC_ROLLRATE_I * error_integral
 * 			     + MC_ROLLRATE_D * error_derivative)
 * Set MC_ROLLRATE_P=1 to implement a PID in the ideal form.
 * Set MC_ROLLRATE_K=1 to implement a PID in the parallel form.
 *
 * @min 0.01
 * @max 5.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_K, 1.0f);

/**
 * Pitch rate P gain
 *
 * Pitch rate proportional gain, i.e. control output for angular speed error 1 rad/s.
 *
 * @min 0.01
 * @max 0.6
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_P, 0.15f);

/**
 * Pitch rate I gain
 *
 * Pitch rate integral gain. Can be set to compensate static thrust difference or gravity center offset.
 *
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_I, 0.2f);

/**
 * Pitch rate integrator limit
 *
 * Pitch rate integrator limit. Can be set to increase the amount of integrator available to counteract disturbances or reduced to improve settling time after large pitch moment trim changes.
 *
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PR_INT_LIM, 0.30f);

/**
 * Pitch rate D gain
 *
 * Pitch rate differential gain. Small values help reduce fast oscillations. If value is too big oscillations will appear again.
 *
 * @min 0.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_D, 0.003f);

/**
 * Pitch rate feedforward
 *
 * Improves tracking performance.
 *
 * @min 0.0
 * @decimal 4
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_FF, 0.0f);

/**
 * Pitch rate controller gain
 *
 * Global gain of the controller.
 *
 * This gain scales the P, I and D terms of the controller:
 * output = MC_PITCHRATE_K * (MC_PITCHRATE_P * error
 * 			     + MC_PITCHRATE_I * error_integral
 * 			     + MC_PITCHRATE_D * error_derivative)
 * Set MC_PITCHRATE_P=1 to implement a PID in the ideal form.
 * Set MC_PITCHRATE_K=1 to implement a PID in the parallel form.
 *
 * @min 0.01
 * @max 5.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_K, 1.0f);

/**
 * Yaw rate P gain
 *
 * Yaw rate proportional gain, i.e. control output for angular speed error 1 rad/s.
 *
 * @min 0.0
 * @max 0.6
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_P, 0.2f);

/**
 * Yaw rate I gain
 *
 * Yaw rate integral gain. Can be set to compensate static thrust difference or gravity center offset.
 *
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_I, 0.1f);

/**
 * Yaw rate integrator limit
 *
 * Yaw rate integrator limit. Can be set to increase the amount of integrator available to counteract disturbances or reduced to improve settling time after large yaw moment trim changes.
 *
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YR_INT_LIM, 0.30f);

/**
 * Yaw rate D gain
 *
 * Yaw rate differential gain. Small values help reduce fast oscillations. If value is too big oscillations will appear again.
 *
 * @min 0.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_D, 0.0f);

/**
 * Yaw rate feedforward
 *
 * Improves tracking performance.
 *
 * @min 0.0
 * @decimal 4
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_FF, 0.0f);

/**
 * Yaw rate controller gain
 *
 * Global gain of the controller.
 *
 * This gain scales the P, I and D terms of the controller:
 * output = MC_YAWRATE_K * (MC_YAWRATE_P * error
 * 			     + MC_YAWRATE_I * error_integral
 * 			     + MC_YAWRATE_D * error_derivative)
 * Set MC_YAWRATE_P=1 to implement a PID in the ideal form.
 * Set MC_YAWRATE_K=1 to implement a PID in the parallel form.
 *
 * @min 0.01
 * @max 5.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_K, 1.0f);

/**
 * Battery power level scaler
 *
 * This compensates for voltage drop of the battery over time by attempting to
 * normalize performance across the operating range of the battery. The copter
 * should constantly behave as if it was fully charged with reduced max acceleration
 * at lower battery percentages. i.e. if hover is at 0.5 throttle at 100% battery,
 * it will still be 0.5 at 60% battery.
 *
 * @boolean
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_INT32(MC_BAT_SCALE_EN, 0);

/**
 * Low pass filter cutoff frequency for yaw torque setpoint
 *
 * Reduces vibrations by lowering high frequency torque caused by rotor acceleration.
 * 0 disables the filter
 *
 * @min 0
 * @max 10
 * @unit Hz
 * @decimal 3
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAW_TQ_CUTOFF, 2.f);

// ============================================================================
// RATE CONTROL METHOD SELECTION
// ============================================================================

/**
 * Rate control method
 *
 * Select the rate controller algorithm:
 * - 0: PID (traditional cascaded PID control)
 * - 1: LADRC (Linear Active Disturbance Rejection Control)
 *
 * LADRC provides better disturbance rejection and is less sensitive
 * to model uncertainties, but requires proper tuning.
 *
 * @value 0 PID
 * @value 1 LADRC
 * @min 0
 * @max 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_INT32(MC_RATE_METHOD, 1);

/**
 * Circuit breaker for rate controller output
 *
 * Setting this parameter to 140253 will disable the rate controller uORB
 * publication. WARNING: ENABLING THIS CIRCUIT BREAKER IS AT OWN RISK
 *
 * @min 0
 * @max 140253
 * @category Developer
 * @group Circuit Breaker
 */
PARAM_DEFINE_INT32(CBRK_RATE_CTRL, 0);

// ============================================================================
// LADRC ROLL PARAMETERS
// ============================================================================

/**
 * Roll LADRC TD damping ratio
 *
 * Damping ratio for the tracking differentiator.
 * Higher values reduce overshoot but slow response.
 * 1.0 = critically damped (recommended starting point)
 *
 * @min 0.5
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_TD_XI, 1.0f);

/**
 * Roll LADRC TD frequency
 *
 * Natural frequency of the tracking differentiator in rad/s.
 * Higher values = faster tracking but more noise sensitivity.
 *
 * @min 10.0
 * @max 200.0
 * @decimal 1
 * @increment 5.0
 * @unit rad/s
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_TD_FREQ, 25.0f);

/**
 * Roll LADRC error gain K1 (position)
 *
 * Proportional-like gain for tracking error.
 * Increase for faster response, decrease if oscillating.
 *
 * @min 0.01
 * @max 500.0
 * @decimal 1
 * @increment 10.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_ERR_K1, 10.0f);

/**
 * Roll LADRC error gain K2 (velocity)
 *
 * Derivative-like gain for error rate.
 * Provides damping. Increase to reduce overshoot.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 1
 * @increment 2.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_ERR_K2, 0.005f);

/**
 * Roll LADRC disturbance limit
 *
 * Maximum estimated disturbance magnitude.
 * Should be set based on expected disturbance levels.
 *
 * @min 0.01
 * @max 100.0
 * @decimal 1
 * @increment 1.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_DMAX, 0.05f);

/**
 * Roll LADRC disturbance compensation gain
 *
 * Gain for disturbance rejection (0 = no compensation, 1 = full).
 * Reduce if system becomes unstable or noisy.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_DGAIN, 0.30f);

/**
 * Roll LADRC output limit
 *
 * Maximum control output magnitude (normalized).
 *
 * @min 0.1
 * @max 1.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_UMAX, 0.80f);

/**
 * Roll LADRC ESO gain (b0)
 *
 * Control gain parameter for the extended state observer.
 * Represents the plant input gain. Start with a moderate value
 * and increase if tracking is slow.
 *
 * @min 1.0
 * @max 5000.0
 * @decimal 1
 * @increment 10.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_ESO_G, 100.0f);

/**
 * Roll LADRC ESO bandwidth
 *
 * Observer bandwidth in rad/s. Should be 3-10x the controller bandwidth.
 * Higher values = faster estimation but more noise sensitivity.
 *
 * @min 10.0
 * @max 500.0
 * @decimal 1
 * @increment 10.0
 * @unit rad/s
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_R_ESO_BW, 60.0f);

// ============================================================================
// LADRC PITCH PARAMETERS
// ============================================================================

/**
 * Pitch LADRC TD damping ratio
 *
 * @min 0.5
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_TD_XI, 1.0f);

/**
 * Pitch LADRC TD frequency
 *
 * @min 10.0
 * @max 200.0
 * @decimal 1
 * @increment 5.0
 * @unit rad/s
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_TD_FREQ, 25.0f);

/**
 * Pitch LADRC error gain K1 (position)
 *
 * @min 0.001
 * @max 500.0
 * @decimal 1
 * @increment 10.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_ERR_K1, 10.0f);

/**
 * Pitch LADRC error gain K2 (velocity)
 *
 * @min 0.0
 * @max 100.0
 * @decimal 1
 * @increment 2.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_ERR_K2, 0.0005f);

/**
 * Pitch LADRC disturbance limit
 *
 * @min 0.01
 * @max 100.0
 * @decimal 1
 * @increment 1.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_DMAX, 0.050f);

/**
 * Pitch LADRC disturbance compensation gain
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_DGAIN, 0.30f);

/**
 * Pitch LADRC output limit
 *
 * @min 0.1
 * @max 1.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_UMAX, 0.80f);

/**
 * Pitch LADRC ESO gain (b0)
 *
 * @min 1.0
 * @max 5000.0
 * @decimal 1
 * @increment 10.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_ESO_G, 100.0f);

/**
 * Pitch LADRC ESO bandwidth
 *
 * @min 10.0
 * @max 500.0
 * @decimal 1
 * @increment 10.0
 * @unit rad/s
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_P_ESO_BW, 60.0f);

// ============================================================================
// LADRC YAW PARAMETERS
// ============================================================================

/**
 * Yaw LADRC TD damping ratio
 *
 * @min 0.5
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_TD_XI, 1.0f);

/**
 * Yaw LADRC TD frequency
 *
 * Yaw typically uses lower frequency than roll/pitch.
 *
 * @min 10.0
 * @max 200.0
 * @decimal 1
 * @increment 5.0
 * @unit rad/s
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_TD_FREQ, 15.0f);

/**
 * Yaw LADRC error gain K1 (position)
 *
 * Yaw typically uses lower gains than roll/pitch.
 *
 * @min 0.01
 * @max 500.0
 * @decimal 1
 * @increment 10.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_ERR_K1, 10.0f);

/**
 * Yaw LADRC error gain K2 (velocity)
 *
 * @min 0.0
 * @max 100.0
 * @decimal 1
 * @increment 2.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_ERR_K2, 0.05f);

/**
 * Yaw LADRC disturbance limit
 *
 * Yaw disturbances are typically smaller than roll/pitch.
 *
 * @min 0.1
 * @max 100.0
 * @decimal 1
 * @increment 1.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_DMAX, 0.1f);

/**
 * Yaw LADRC disturbance compensation gain
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_DGAIN, 1.20f);

/**
 * Yaw LADRC output limit
 *
 * @min 0.1
 * @max 1.0
 * @decimal 2
 * @increment 0.1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_UMAX, 0.7f);

/**
 * Yaw LADRC ESO gain (b0)
 *
 * Yaw typically uses lower gain than roll/pitch.
 *
 * @min 1.0
 * @max 5000.0
 * @decimal 1
 * @increment 10.0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_ESO_G, 150.0f);

/**
 * Yaw LADRC ESO bandwidth
 *
 * @min 10.0
 * @max 500.0
 * @decimal 1
 * @increment 10.0
 * @unit rad/s
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(ADRC_Y_ESO_BW, 40.0f);
