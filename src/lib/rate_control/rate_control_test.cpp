/****************************************************************************
 *
 *   Copyright (C) 2019 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>
#include <lib/rate_control/rate_control.hpp>

using namespace matrix;

TEST(RateControlTest, AllZeroCase)
{
	RateControl rate_control;
	Vector3f torque = rate_control.update(Vector3f(), Vector3f(), Vector3f(), 0.f, false);
	EXPECT_EQ(torque, Vector3f());
}

// D term from v1.13 PR #26, see docs/sees/121_rate_controller.md

static constexpr float kDt = 0.0025f; // [s] 400 Hz
static constexpr float kTol = 1e-5f;

// Only the D term, with unit gain, so update() returns the (filtered) D error
static RateControl dTermOnly(bool use_setpoint, float cutoff)
{
	RateControl rate_control;
	rate_control.setPidGains(Vector3f(), Vector3f(), Vector3f(1.f, 1.f, 1.f));
	rate_control.setDTermToUseSetpoint(use_setpoint);
	rate_control.setDTermFilterCutoff(cutoff);
	return rate_control;
}

// With the default params the controller is stock PX4: P * e + I - D * angular_accel + FF * rate_sp
TEST(RateControlTest, DefaultIsStock)
{
	const Vector3f P(0.1f, 0.2f, 0.3f), I(0.f, 0.f, 0.f), D(0.003f, 0.004f, 0.f), FF(0.01f, 0.02f, 0.03f);
	RateControl rate_control;
	rate_control.setPidGains(P, I, D);
	rate_control.setFeedForwardGain(FF);

	for (int i = 0; i < 10; i++) {
		const Vector3f rate(0.1f * i, -0.2f * i, 0.05f);
		const Vector3f rate_sp(1.f - 0.3f * i, 0.4f * i, -0.2f);
		const Vector3f angular_accel(2.f * i, -i, 0.5f);
		const Vector3f expected = P.emult(rate_sp - rate) - D.emult(angular_accel) + FF.emult(rate_sp);
		EXPECT_LT((rate_control.update(rate, rate_sp, angular_accel, kDt, true) - expected).norm(), kTol);
	}
}

// With the setpoint and no filter, the D error is the setpoint's derivative minus the angular acceleration
TEST(RateControlTest, DTermUsesSetpointDerivative)
{
	RateControl rate_control = dTermOnly(true, 0.f);
	const Vector3f angular_accel(0.5f, -0.25f, 1.f);
	rate_control.update(Vector3f(), Vector3f(), Vector3f(), kDt, true);

	for (int i = 1; i < 10; i++) {
		const Vector3f rate_sp_prev(0.1f * (i - 1), -0.2f * (i - 1) * (i - 1), 0.f);
		const Vector3f rate_sp(0.1f * i, -0.2f * i * i, 0.f);
		const Vector3f expected = (rate_sp - rate_sp_prev) / kDt - angular_accel;
		EXPECT_LT((rate_control.update(Vector3f(), rate_sp, angular_accel, kDt, true) - expected).norm(), kTol);
	}
}

// The D filter is first order: after a setpoint step delta the D error is delta / dt * a * (1 - a)^k,
// with a = dt / (tau + dt)
TEST(RateControlTest, DTermFilterIsFirstOrder)
{
	const float cutoff = 20.f;
	RateControl rate_control = dTermOnly(true, cutoff);
	const Vector3f delta(0.3f, -0.6f, 0.f);
	const float a = kDt / (1.f / (M_TWOPI_F * cutoff) + kDt);
	Vector3f expected = delta / kDt * a;
	rate_control.update(Vector3f(), Vector3f(), Vector3f(), kDt, true);

	for (int k = 0; k < 20; k++) {
		EXPECT_LT((rate_control.update(Vector3f(), delta, Vector3f(), kDt, true) - expected).norm(), kTol * expected.norm());
		expected *= 1.f - a;
	}
}
