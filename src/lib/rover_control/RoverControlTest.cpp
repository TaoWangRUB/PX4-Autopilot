/****************************************************************************
 *
 *   Copyright (C) 2025 PX4 Development Team. All rights reserved.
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

/******************************************************************
 * Test code for the Pure Pursuit algorithm
 * Run this test only using "make tests TESTFILTER=RoverControl"
******************************************************************/

#include <gtest/gtest.h>
#include "RoverControl.hpp"

TEST(calcWaypointTransitionAngle, invalidInputs)
{
	Vector2f prev_wp_ned(NAN, NAN);
	Vector2f curr_wp_ned(10.f, 10.f);
	Vector2f next_wp_ned(10.f, 10.f);
	float prevInvalid = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	prev_wp_ned = Vector2f(10.f, 10.f);
	curr_wp_ned = Vector2f(NAN, NAN);
	float currInvalid = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	curr_wp_ned = Vector2f(10.f, 10.f);
	next_wp_ned = Vector2f(NAN, NAN);
	float nextInvalid = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FALSE(PX4_ISFINITE(prevInvalid));
	EXPECT_FALSE(PX4_ISFINITE(currInvalid));
	EXPECT_FALSE(PX4_ISFINITE(nextInvalid));

}

TEST(calcWaypointTransitionAngle, validInputs)
{
	// P -- C -- N
	Vector2f prev_wp_ned(0.f, 0.f);
	Vector2f curr_wp_ned(10.f, 0.f);
	Vector2f next_wp_ned(20.f, 0.f);
	const float angle1 = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FLOAT_EQ(angle1, M_PI_F);

	/**
	 *	    N
	 *	  /
	 * P -- C
	 */
	prev_wp_ned = Vector2f(0.f, 0.f);
	curr_wp_ned = Vector2f(10.f, 0.f);
	next_wp_ned = Vector2f(20.f, 10.f);
	const float angle2 = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FLOAT_EQ(angle2, M_PI_F - M_PI_4_F);

	/**
	 *	N
	 *	|
	 * P -- C
	 */
	prev_wp_ned = Vector2f(0.f, 0.f);
	curr_wp_ned = Vector2f(10.f, 0.f);
	next_wp_ned = Vector2f(10.f, 10.f);
	const float angle3 = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FLOAT_EQ(angle3, M_PI_2_F);

	/**
	 * N
	 *    \
	 * P -- C
	 */
	prev_wp_ned = Vector2f(0.f, 0.f);
	curr_wp_ned = Vector2f(10.f, 0.f);
	next_wp_ned = Vector2f(0.f, 10.f);
	const float angle4 = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FLOAT_EQ(angle4, M_PI_4_F);

	// P/C -- N
	prev_wp_ned = Vector2f(0.f, 0.f);
	curr_wp_ned = Vector2f(0.f, 0.f);
	next_wp_ned = Vector2f(10.f, 0.f);
	const float angle5 = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FALSE(PX4_ISFINITE(angle5));

	// P -- C/N
	prev_wp_ned = Vector2f(0.f, 0.f);
	curr_wp_ned = Vector2f(10.f, 0.f);
	next_wp_ned = Vector2f(10.f, 0.f);
	const float angle6 = RoverControl::calcWaypointTransitionAngle(prev_wp_ned, curr_wp_ned, next_wp_ned);
	EXPECT_FALSE(PX4_ISFINITE(angle6));
}

TEST(steeringSpeed, throttleEstimateWhenMeasuredSpeedIsNotUsed)
{
	// Source throttle: the throttle based estimate whatever the measured speed
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(false, 1.5f, 0.4f, true, 0.2f, 0.03f), 1.5f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(false, -0.5f, 0.4f, true, 0.2f, 0.03f), -0.5f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(false, 0.f, 0.4f, true, 0.2f, 0.03f), 0.f);
	// Measured speed not valid or not finite: fall back to the throttle based estimate
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 1.5f, 0.4f, false, 0.2f, 0.03f), 1.5f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 1.5f, NAN, true, 0.2f, 0.03f), 1.5f);
}

TEST(steeringSpeed, measuredSpeedWhileDriving)
{
	// Accelerating: the throttle leads the speed
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 2.45f, 1.f, true, 0.2f, 0.03f), 1.f);
	// Braking: the throttle is behind the speed
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.55f, 2.f, true, 0.2f, 0.03f), 2.f);
	// Braking with a reversed throttle while rolling forwards: still forwards
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, -0.45f, 1.f, true, 0.2f, 0.03f), 1.f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, -0.45f, 0.1f, true, 0.2f, 0.03f), 0.2f);
	// Coasting without throttle
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.f, 0.8f, true, 0.2f, 0.03f), 0.8f);
	// Driving backwards, also while braking with a forward throttle
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, -0.9f, -0.5f, true, 0.2f, 0.03f), -0.5f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.3f, -0.5f, true, 0.2f, 0.03f), -0.5f);
}

TEST(steeringSpeed, minimumSpeedAndStandstill)
{
	// Slower than the minimum speed: the minimum speed with the direction of the motion
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.5f, 0.1f, true, 0.2f, 0.03f), 0.2f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, -0.5f, -0.1f, true, 0.2f, 0.03f), -0.2f);
	// Starting from standstill: the throttle gives the direction
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.9f, 0.f, true, 0.2f, 0.03f), 0.2f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, -0.9f, 0.01f, true, 0.2f, 0.03f), -0.2f);
	// Standstill: no throttle and no measurable motion
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.f, 0.f, true, 0.2f, 0.03f), 0.f);
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.f, -0.02f, true, 0.2f, 0.03f), 0.f);
	// A negative minimum speed is ignored
	EXPECT_FLOAT_EQ(RoverControl::steeringSpeed(true, 0.5f, 0.1f, true, -1.f, 0.03f), 0.1f);
}
