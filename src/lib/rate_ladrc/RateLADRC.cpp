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
 * @file RateLADRC.cpp
 */

#include "RateLADRC.hpp"
#include <drivers/drv_hrt.h>
#include <px4_platform_common/defines.h>

using namespace matrix;

Vector3f RateLADRC::update(const Vector3f &rate, const Vector3f &rate_sp,
			   const float dt, const bool landed)
{
	// Reset states when landed to prevent integrator-like windup in ESO
	if (landed) {
		reset();
		return Vector3f();
	}

	// Validate dt
	if (dt < FLT_EPSILON) {
		return getLastOutput();
	}

	Vector3f torque;

	// Update each axis: setpoint first, then measurement
	torque(0) = ratex.update(rate_sp(0), rate(0), dt);
	torque(1) = ratey.update(rate_sp(1), rate(1), dt);
	torque(2) = ratez.update(rate_sp(2), rate(2), dt);

	// Final safety check
	for (int i = 0; i < 3; i++) {
		if (!PX4_ISFINITE(torque(i))) {
			torque(i) = 0.0f;
		}
	}

	return torque;
}

void RateLADRC::getAxisStatus(uint8_t axis, ladrc_status_s &status) const
{
	const LADRC &ladrc = getAxis(axis);

	status.timestamp = hrt_absolute_time();
	status.axis = axis;

	// TD states
	status.v  = ladrc.td.getInputSignal();
	status.v1 = ladrc.td.getTrackingSignal();
	status.v2 = ladrc.td.getDifferentialSignal();

	// Error combiner states
	status.e1 = ladrc.ec.getError1();
	status.e2 = ladrc.ec.getError2();
	status.u0 = ladrc.ec.getErrorCombined();
	status.u  = ladrc.ec.getOutput();

	// ESO states
	status.y       = ladrc.eso.getReference();
	status.z1      = ladrc.eso.getState1();
	status.z2      = ladrc.eso.getState2();
	status.z3      = ladrc.eso.getState3();
	status.disturb = ladrc.eso.getDisturbance();
}

void RateLADRC::getAllAxisStatus(ladrc_status_s &status_roll,
				 ladrc_status_s &status_pitch,
				 ladrc_status_s &status_yaw) const
{
	getAxisStatus(AXIS_ROLL, status_roll);
	getAxisStatus(AXIS_PITCH, status_pitch);
	getAxisStatus(AXIS_YAW, status_yaw);
}
