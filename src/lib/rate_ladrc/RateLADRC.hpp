/****************************************************************************
 *
 * Copyright (c) 2019-2024 PX4 Development Team. All rights reserved.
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
 * @file RateLADRC.hpp
 *
 * LADRC-based 3-axis angular rate controller for multicopters.
 * Provides independent LADRC control for roll, pitch, and yaw axes.
 */

#pragma once

#include "LADRC.hpp"
#include <matrix/matrix/math.hpp>
#include <uORB/topics/ladrc_status.h>

class RateLADRC
{
public:
	// Axis indices for array access
	static constexpr uint8_t AXIS_ROLL  = 0;
	static constexpr uint8_t AXIS_PITCH = 1;
	static constexpr uint8_t AXIS_YAW   = 2;
	static constexpr uint8_t NUM_AXES   = 3;

	RateLADRC() = default;
	~RateLADRC() = default;

	LADRC ratex;   ///< Roll axis LADRC controller
	LADRC ratey;   ///< Pitch axis LADRC controller
	LADRC ratez;   ///< Yaw axis LADRC controller

	/**
	 * Update all three axis controllers
	 *
	 * @param rate Current angular rates (roll, pitch, yaw) in rad/s
	 * @param rate_sp Rate setpoints (roll, pitch, yaw) in rad/s
	 * @param dt Time step in seconds
	 * @param landed True if vehicle is landed (resets controllers)
	 * @return Torque commands (roll, pitch, yaw)
	 */
	matrix::Vector3f update(const matrix::Vector3f &rate,
				const matrix::Vector3f &rate_sp,
				const float dt,
				const bool landed);

	/**
	 * Reset all controller states
	 */
	void reset()
	{
		ratex.reset();
		ratey.reset();
		ratez.reset();
	}

	/**
	 * Get last control outputs
	 * @return Vector of last control outputs (roll, pitch, yaw)
	 */
	matrix::Vector3f getLastOutput() const
	{
		return matrix::Vector3f(ratex.getLastOutput(),
					ratey.getLastOutput(),
					ratez.getLastOutput());
	}

	/**
	 * Get LADRC controller by axis index
	 * @param axis Axis index (0=roll, 1=pitch, 2=yaw)
	 * @return Reference to LADRC controller
	 */
	LADRC &getAxis(uint8_t axis)
	{
		switch (axis) {
		case AXIS_PITCH: return ratey;
		case AXIS_YAW:   return ratez;
		default:         return ratex;
		}
	}

	const LADRC &getAxis(uint8_t axis) const
	{
		switch (axis) {
		case AXIS_PITCH: return ratey;
		case AXIS_YAW:   return ratez;
		default:         return ratex;
		}
	}

	/**
	 * Get status for a single axis
	 *
	 * @param axis Axis index (0=roll, 1=pitch, 2=yaw)
	 * @param status Output status message
	 */
	void getAxisStatus(uint8_t axis, ladrc_status_s &status) const;

	/**
	 * Get status for all axes
	 *
	 * @param status_roll Output status for roll axis
	 * @param status_pitch Output status for pitch axis
	 * @param status_yaw Output status for yaw axis
	 */
	void getAllAxisStatus(ladrc_status_s &status_roll,
			      ladrc_status_s &status_pitch,
			      ladrc_status_s &status_yaw) const;
};
