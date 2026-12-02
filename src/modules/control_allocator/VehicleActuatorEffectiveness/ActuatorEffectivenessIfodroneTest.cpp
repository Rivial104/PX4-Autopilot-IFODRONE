/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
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
 * @file ActuatorEffectivenessIfodroneTest.cpp
 *
 * Functional tests for the IFODRONE allocation: the vertical booster (IFO_BST_ROTOR: booster carries
 * Fz, coax pair yaw only, one coax motor at a time with its Fz taken off the booster; IFO_DEVEL), and
 * the side-EDF pair desaturation + tilt-servo re-solve (IFO_CA_PAIR).
 */

#include <gtest/gtest.h>
#include <parameters/param.h>

#include <cmath>

#include <lib/mathlib/mathlib.h>

#include "ActuatorEffectivenessIfodrone.hpp"

using namespace matrix;

using EffMatrix = ActuatorEffectiveness::EffectivenessMatrix;
using ActuatorVector = ActuatorEffectiveness::ActuatorVector;

static constexpr int NUM_AXES = ActuatorEffectiveness::NUM_AXES;
static constexpr int NUM_ACTUATORS = ActuatorEffectiveness::NUM_ACTUATORS;
static constexpr int BOOSTER = 6;
static constexpr int NUM_ROTORS = 7;
static constexpr int NUM_SERVOS = 4;
static constexpr float TOL = 1e-5f;

class ActuatorEffectivenessIfodroneTest : public ::testing::Test
{
protected:
	static void setF(const char *name, float value)
	{
		const param_t h = param_find(name);
		ASSERT_NE(h, PARAM_INVALID) << name;
		ASSERT_EQ(param_set(h, &value), 0) << name;
	}

	static void setI(const char *name, int32_t value)
	{
		const param_t h = param_find(name);
		ASSERT_NE(h, PARAM_INVALID) << name;
		ASSERT_EQ(param_set(h, &value), 0) << name;
	}

	static void setRotor(int i, Vector3f p, Vector3f a, float km, float ct, int32_t tilt)
	{
		char buf[24];
		const char *suffix_f[] = {"PX", "PY", "PZ", "AX", "AY", "AZ"};
		const float values[] = {p(0), p(1), p(2), a(0), a(1), a(2)};

		for (int k = 0; k < 6; ++k) {
			snprintf(buf, sizeof(buf), "CA_ROTOR%d_%s", i, suffix_f[k]);
			setF(buf, values[k]);
		}

		snprintf(buf, sizeof(buf), "CA_ROTOR%d_KM", i);
		setF(buf, km);
		snprintf(buf, sizeof(buf), "CA_ROTOR%d_CT", i);
		setF(buf, ct);
		snprintf(buf, sizeof(buf), "CA_ROTOR%d_TILT", i);
		setI(buf, tilt);
	}

	void SetUp() override
	{
		// Disable autosaving parameters to avoid busy loop in param_set()
		param_control_autosave(false);

		setI("CA_ROTOR_COUNT", NUM_ROTORS);
		setRotor(0, {0.f, 0.f, -0.1f}, {0.f, 0.f, -1.f}, 0.4f, 0.6f, 0);
		setRotor(1, {0.f, 0.f, 0.1f}, {0.f, 0.f, -1.f}, -0.4f, 0.6f, 0);
		setRotor(2, {0.535f, 0.f, 0.045f}, {1.f, 0.f, 0.f}, 0.f, 0.1f, 1);
		setRotor(3, {0.f, 0.535f, 0.045f}, {0.f, 1.f, 0.f}, 0.f, 0.1f, 2);
		setRotor(4, {-0.535f, 0.f, 0.045f}, {-1.f, 0.f, 0.f}, 0.f, 0.1f, 3);
		setRotor(5, {0.f, -0.535f, 0.045f}, {0.f, -1.f, 0.f}, 0.f, 0.1f, 4);
		setRotor(6, {0.f, 0.f, 0.045f}, {0.f, 0.f, -1.f}, 0.f, 1.4f, 0);

		setI("CA_SV_TL_COUNT", NUM_SERVOS);
		const int32_t td[NUM_SERVOS] = {0, 90, 180, 270};
		char buf[24];

		for (int i = 0; i < NUM_SERVOS; ++i) {
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_MINA", i);
			setF(buf, -35.f);
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_MAXA", i);
			setF(buf, 35.f);
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_TD", i);
			setI(buf, td[i]);
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_CT", i);
			setI(buf, 0);
		}

		setF("IFO_TILT_HOVER", 0.f);
		setF("IFO_EDF_TRIM", 0.2f);
		setF("IFO_EDF_GAIN", 1.f);
		setF("IFO_TILT_GAIN", 1.f);
		setF("IFO_CA_LIN_TAU", 0.05f);
		setI("IFO_BST_ROTOR", -1);
		setF("IFO_BST_TMF", 0.f);
		setF("IFO_CX_TMF", 0.f);
		setI("IFO_DEVEL", 0);
		setI("IFO_COAX_EN", 1);
		setI("IFO_CA_PAIR", 1);
		setF("IFO_EDF_MIN", 0.2f);
		setF("IFO_TILT_THR_W", 1.f);
		setF("IFO_EDF_SLEW", 0.f);
	}

	// Params are read at construction: construct a fresh instance after setting them
	static EffMatrix computeMatrix(ActuatorEffectivenessIfodrone &ifo, int *num_actuators = nullptr)
	{
		ActuatorEffectiveness::Configuration config{};
		EXPECT_TRUE(ifo.getEffectivenessMatrix(config, EffectivenessUpdateReason::CONFIGURATION_UPDATE));

		if (num_actuators) {
			*num_actuators = config.num_actuators_matrix[0];
		}

		return config.effectiveness_matrices[0];
	}

	static EffMatrix matrixWithBooster(int32_t bst_rotor, int *num_actuators = nullptr)
	{
		setI("IFO_BST_ROTOR", bst_rotor);
		ActuatorEffectivenessIfodrone ifo(nullptr);
		return computeMatrix(ifo, num_actuators);
	}

	static void expectColumnsEqual(const EffMatrix &a, int col_a, const EffMatrix &b, int col_b, const char *what)
	{
		for (int axis = 0; axis < NUM_AXES; ++axis) {
			EXPECT_NEAR(a(axis, col_a), b(axis, col_b), TOL) << what << " axis " << axis
					<< " col " << col_a << "/" << col_b;
		}
	}

	static void expectMatricesEqual(const EffMatrix &a, const EffMatrix &b, const char *what)
	{
		for (int col = 0; col < NUM_ACTUATORS; ++col) {
			expectColumnsEqual(a, col, b, col, what);
		}
	}

	static void defaultLimits(ActuatorVector &min, ActuatorVector &max)
	{
		for (int i = 0; i < NUM_ACTUATORS; ++i) {
			const bool servo = i >= NUM_ROTORS && i < NUM_ROTORS + NUM_SERVOS;
			min(i) = servo ? -1.f : 0.f;
			max(i) = 1.f;
		}
	}

	struct SpResult { float coax0, coax1, booster; };

	// Runs updateSetpoint() on an instance whose matrix was already computed; returns coax + booster setpoints
	static SpResult runSp(ActuatorEffectivenessIfodrone &ifo, float sp0, float sp1, float sp_boost_in = 0.f)
	{
		ActuatorVector sp{}, min{}, max{};
		defaultLimits(min, max);

		for (int i = 2; i < NUM_ROTORS - 1; ++i) {
			sp(i) = 0.2f;
		}

		sp(0) = sp0;
		sp(1) = sp1;
		sp(BOOSTER) = sp_boost_in;
		ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
		return {sp(0), sp(1), sp(BOOSTER)};
	}

	// Booster disabled: coax setpoints must pass through untouched
	static float boosterSpUntouchedCoax(ActuatorEffectivenessIfodrone &ifo, float sp0, float sp1, float sp_boost_in)
	{
		const SpResult r = runSp(ifo, sp0, sp1, sp_boost_in);
		EXPECT_FLOAT_EQ(r.coax0, sp0);
		EXPECT_FLOAT_EQ(r.coax1, sp1);
		return r.booster;
	}

	static void expectCoax(ActuatorEffectivenessIfodrone &ifo, float sp0, float sp1,
			       float e0, float e1, float eb, float sp_boost_in = 0.f)
	{
		const SpResult r = runSp(ifo, sp0, sp1, sp_boost_in);
		EXPECT_NEAR(r.coax0, e0, TOL) << "in (" << sp0 << ", " << sp1 << ")";
		EXPECT_NEAR(r.coax1, e1, TOL) << "in (" << sp0 << ", " << sp1 << ")";
		EXPECT_NEAR(r.booster, eb, TOL) << "in (" << sp0 << ", " << sp1 << ")";
	}
};

TEST_F(ActuatorEffectivenessIfodroneTest, DisabledMatchesPlainRotors)
{
	int num_act = 0;
	const EffMatrix m = matrixWithBooster(-1, &num_act);
	EXPECT_EQ(num_act, NUM_ROTORS + NUM_SERVOS);

	// Booster column is the plain rotor column: only Fz = -CT, no torque (on the Z axis, KM 0)
	for (int axis = 0; axis < NUM_AXES; ++axis) {
		const float expected = (axis == ActuatorEffectiveness::ControlAxis::THRUST_Z) ? -1.4f : 0.f;
		EXPECT_NEAR(m(axis, BOOSTER), expected, TOL) << "axis " << axis;
	}

	// Coax columns: Fz = -0.6, yaw = -ct*km*az = +/-0.24
	EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::THRUST_Z, 0), -0.6f, TOL);
	EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::THRUST_Z, 1), -0.6f, TOL);
	EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::YAW, 0), 0.24f, TOL);
	EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::YAW, 1), -0.24f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, DisabledEqualsConfigWithoutBoosterRotor)
{
	const EffMatrix with_rotor = matrixWithBooster(-1);

	setI("CA_ROTOR_COUNT", NUM_ROTORS - 1);
	int num_act = 0;
	const EffMatrix without_rotor = matrixWithBooster(-1, &num_act);
	EXPECT_EQ(num_act, NUM_ROTORS - 1 + NUM_SERVOS);

	// Motors 0..5 identical
	for (int col = 0; col < NUM_ROTORS - 1; ++col) {
		expectColumnsEqual(with_rotor, col, without_rotor, col, "motor");
	}

	// Servo columns shifted by one
	for (int s = 0; s < NUM_SERVOS; ++s) {
		expectColumnsEqual(with_rotor, NUM_ROTORS + s, without_rotor, NUM_ROTORS - 1 + s, "servo");
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, BoosterCarriesFzCoaxYawOnly)
{
	const EffMatrix off = matrixWithBooster(-1);
	int num_act = 0;
	const EffMatrix on = matrixWithBooster(BOOSTER, &num_act);

	// Actuator count/indexing unchanged
	EXPECT_EQ(num_act, NUM_ROTORS + NUM_SERVOS);

	// Booster column is the physical one: the pseudo-inverse allocates Fz to it
	expectColumnsEqual(on, BOOSTER, off, BOOSTER, "booster");
	EXPECT_NEAR(on(ActuatorEffectiveness::ControlAxis::THRUST_Z, BOOSTER), -1.4f, TOL);

	// Coax columns: reaction torque (yaw) only, no force
	for (int col = 0; col < 2; ++col) {
		for (int axis = 0; axis < NUM_AXES; ++axis) {
			if (axis != ActuatorEffectiveness::ControlAxis::YAW) {
				EXPECT_NEAR(on(axis, col), 0.f, TOL) << "coax " << col << " axis " << axis;
			}
		}
	}

	EXPECT_NEAR(on(ActuatorEffectiveness::ControlAxis::YAW, 0), 0.24f, TOL);
	EXPECT_NEAR(on(ActuatorEffectiveness::ControlAxis::YAW, 1), -0.24f, TOL);

	// Side EDFs and servos identical to the disabled case
	for (int col = 2; col < NUM_ACTUATORS; ++col) {
		expectColumnsEqual(on, col, off, col, "non-coax");
	}
}

// Full chain as in ControlAllocator: pseudo-inverse of the booster-mode matrix, then updateSetpoint()
struct ChainResult {
	ActuatorVector sp;
	Vector<float, NUM_AXES> physical;   ///< wrench actually produced (physical columns, booster disabled matrix)
	Vector<float, NUM_AXES> unallocated; ///< allocator status after getUnallocatedControl()
};

static ChainResult allocateChain(float yaw, float fz)
{
	ActuatorEffectiveness::Configuration config_off{};
	{
		const param_t h = param_find("IFO_BST_ROTOR");
		int32_t v = -1;
		param_set(h, &v);
		ActuatorEffectivenessIfodrone ifo_off(nullptr);
		ifo_off.getEffectivenessMatrix(config_off, EffectivenessUpdateReason::CONFIGURATION_UPDATE);
		v = BOOSTER;
		param_set(h, &v);
	}

	ActuatorEffectivenessIfodrone ifo(nullptr);
	ActuatorEffectiveness::Configuration config{};
	ifo.getEffectivenessMatrix(config, EffectivenessUpdateReason::CONFIGURATION_UPDATE);
	const EffMatrix &b = config.effectiveness_matrices[0];
	const ActuatorVector &trim = config.trim[0];

	Matrix<float, NUM_ACTUATORS, NUM_AXES> mix{};
	geninv(b, mix);

	Vector<float, NUM_AXES> demand{};
	demand(ActuatorEffectiveness::ControlAxis::YAW) = yaw;
	demand(ActuatorEffectiveness::ControlAxis::THRUST_Z) = fz;

	ActuatorVector min{}, max{};

	for (int i = 0; i < NUM_ACTUATORS; ++i) {
		const bool servo = i >= NUM_ROTORS && i < NUM_ROTORS + NUM_SERVOS;
		min(i) = servo ? -1.f : 0.f;
		max(i) = 1.f;
	}

	ChainResult r{};
	r.sp = trim + mix * demand;
	ifo.updateSetpoint(demand, 0, r.sp, min, max);

	for (int i = 0; i < NUM_ACTUATORS; ++i) {
		r.sp(i) = math::constrain(r.sp(i), min(i), max(i));
	}

	r.physical = config_off.effectiveness_matrices[0] * (r.sp - config_off.trim[0]);

	// As ControlAllocator::publish_control_allocator_status(): B * (u - trim), then the effectiveness hook
	const Vector<float, NUM_AXES> unallocated = demand - b * (r.sp - trim);
	control_allocator_status_s status{};

	for (int k = 0; k < 3; ++k) {
		status.unallocated_torque[k] = unallocated(k);
		status.unallocated_thrust[k] = unallocated(3 + k);
	}

	ifo.getUnallocatedControl(0, status);

	for (int k = 0; k < 3; ++k) {
		r.unallocated(k) = status.unallocated_torque[k];
		r.unallocated(3 + k) = status.unallocated_thrust[k];
	}

	return r;
}

TEST_F(ActuatorEffectivenessIfodroneTest, ThrustGoesToBoosterOnly)
{
	setI("IFO_BST_ROTOR", BOOSTER);
	const ChainResult r = allocateChain(0.f, -0.8f);

	EXPECT_NEAR(r.sp(BOOSTER), 0.8f / 1.4f, TOL);
	EXPECT_NEAR(r.sp(0), 0.f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::THRUST_Z), -0.8f, TOL);
	EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::YAW), 0.f, TOL);
	EXPECT_NEAR(r.unallocated.norm(), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, YawRunsOneCoaxMotorAndBoosterCompensatesItsFz)
{
	setI("IFO_BST_ROTOR", BOOSTER);
	const float yaws[] = {0.05f, -0.05f, 0.2f, -0.2f};

	for (float yaw : yaws) {
		SCOPED_TRACE(::testing::Message() << "yaw " << yaw);
		const ChainResult r = allocateChain(yaw, -0.8f);

		// Positive yaw = top motor (KM +0.4), negative = bottom motor (KM -0.4); the other one off
		const float u = std::fabs(yaw) / 0.24f;
		EXPECT_NEAR(r.sp(0), yaw > 0.f ? u : 0.f, TOL);
		EXPECT_NEAR(r.sp(1), yaw > 0.f ? 0.f : u, TOL);

		// The coax motor lifts 0.6 * u: the booster gives exactly that much less
		EXPECT_NEAR(r.sp(BOOSTER), (0.8f - 0.6f * u) / 1.4f, TOL);

		// Physical wrench = demand, and the allocator status knows it
		EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::THRUST_Z), -0.8f, TOL);
		EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::YAW), yaw, TOL);
		EXPECT_NEAR(r.unallocated.norm(), 0.f, TOL);
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, ThrustPriorityLimitsYawAtLowThrust)
{
	setI("IFO_BST_ROTOR", BOOSTER);

	// Yaw 0.2 needs coax 0.833 = 0.5 Fz, only 0.1 demanded: coax limited to 0.1 / 0.6, booster 0
	ChainResult r = allocateChain(0.2f, -0.1f);
	EXPECT_NEAR(r.sp(0), 0.1f / 0.6f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 0.f, TOL);
	EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::THRUST_Z), -0.1f, TOL);
	EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::YAW), 0.04f, TOL);

	// Status: Fz achieved, the missing yaw is reported as unallocated
	EXPECT_NEAR(r.unallocated(ActuatorEffectiveness::ControlAxis::THRUST_Z), 0.f, TOL);
	EXPECT_NEAR(r.unallocated(ActuatorEffectiveness::ControlAxis::YAW), 0.16f, TOL);

	// No thrust demand (on the ground): no yaw from the coax at all
	r = allocateChain(-0.1f, 0.f);
	EXPECT_NEAR(r.sp(0), 0.f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, SaturatedBoosterKeepsYaw)
{
	setI("IFO_BST_ROTOR", BOOSTER);

	// Fz demand above the booster: booster at 1, yaw still realized, its Fz helps
	const ChainResult r = allocateChain(0.12f, -2.f);
	EXPECT_NEAR(r.sp(0), 0.5f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 1.f, TOL);
	EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::YAW), 0.12f, TOL);
	EXPECT_NEAR(r.physical(ActuatorEffectiveness::ControlAxis::THRUST_Z), -1.4f - 0.3f, TOL);
	EXPECT_NEAR(r.unallocated(ActuatorEffectiveness::ControlAxis::THRUST_Z), -0.3f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, ThrustModelMakesYawCompensationExact)
{
	// Thrust ~ omega^2: with the thrust model the pseudo-inverse result is a thrust fraction, the commands
	// are its inverse, and the produced Fz / yaw (through the same curves) match the demand
	const float f_cx = 0.8f, f_bst = 0.75f;
	setI("IFO_BST_ROTOR", BOOSTER);
	setF("IFO_CX_TMF", f_cx);
	setF("IFO_BST_TMF", f_bst);
	auto thrust = [](float u, float f) { return (1.f - f) * u + f * u * u; };
	const float yaws[] = {0.01f, 0.05f, -0.05f, 0.15f};

	for (float yaw : yaws) {
		SCOPED_TRACE(::testing::Message() << "yaw " << yaw);
		const ChainResult r = allocateChain(yaw, -0.8f);
		const int active = yaw > 0.f ? 0 : 1;
		const float tc = thrust(r.sp(active), f_cx);
		const float tb = thrust(r.sp(BOOSTER), f_bst);

		EXPECT_NEAR(r.sp(1 - active), 0.f, TOL);
		EXPECT_NEAR(tc, std::fabs(yaw) / 0.24f, 1e-4f);
		EXPECT_NEAR(-1.4f * tb - 0.6f * tc, -0.8f, 1e-4f);
		EXPECT_NEAR((active == 0 ? 0.24f : -0.24f) * tc, yaw, 1e-4f);

		// Commands below the linear ones: thrust grows faster than the command
		EXPECT_GT(r.sp(active), tc);
		EXPECT_GT(r.sp(BOOSTER), tb);

		// The status reports the wrench produced through the thrust curves
		EXPECT_NEAR(r.unallocated.norm(), 0.f, 1e-4f);
	}

	// Full command stays full thrust, no thrust stays 0
	ChainResult r = allocateChain(0.f, -1.4f);
	EXPECT_NEAR(r.sp(BOOSTER), 1.f, 1e-4f);
	r = allocateChain(0.f, 0.f);
	EXPECT_NEAR(r.sp(BOOSTER), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, CoaxDisabledStopsCoaxAndLeavesYawUnallocated)
{
	setI("IFO_BST_ROTOR", BOOSTER);
	setI("IFO_COAX_EN", 0);

	{
		ActuatorEffectivenessIfodrone ifo(nullptr);
		const EffMatrix m = computeMatrix(ifo);

		// No coax columns, both coax motors stopped at the output, booster column unchanged
		for (int col = 0; col < 2; ++col) {
			for (int axis = 0; axis < NUM_AXES; ++axis) {
				EXPECT_NEAR(m(axis, col), 0.f, TOL) << "coax " << col << " axis " << axis;
			}
		}

		EXPECT_EQ(ifo.getStoppedMotors(), 0b11u);
		EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::THRUST_Z, BOOSTER), -1.4f, TOL);

		// Whatever reaches the coax setpoints, they end at 0
		const SpResult r = runSp(ifo, 0.4f, -0.4f, 0.5f);
		EXPECT_NEAR(r.coax0, 0.f, TOL);
		EXPECT_NEAR(r.coax1, 0.f, TOL);
		EXPECT_NEAR(r.booster, 0.5f, TOL);
	}

	// Full chain: Fz on the booster without any compensation, the yaw demand reported as unallocated
	const ChainResult r = allocateChain(0.1f, -0.8f);
	EXPECT_NEAR(r.sp(0), 0.f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 0.8f / 1.4f, TOL);
	EXPECT_NEAR(r.unallocated(ActuatorEffectiveness::ControlAxis::YAW), 0.1f, TOL);
	EXPECT_NEAR(r.unallocated(ActuatorEffectiveness::ControlAxis::THRUST_Z), 0.f, TOL);

	// Developer mode / no booster: coax off as well (nothing carries Fz then)
	setI("IFO_DEVEL", 1);
	{
		ActuatorEffectivenessIfodrone ifo(nullptr);
		const EffMatrix m = computeMatrix(ifo);
		EXPECT_EQ(ifo.getStoppedMotors(), 0b11u);
		EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::THRUST_Z, 0), 0.f, TOL);
		EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::YAW, 1), 0.f, TOL);
		const SpResult sp = runSp(ifo, 0.3f, 0.2f);
		EXPECT_NEAR(sp.coax0, 0.f, TOL);
		EXPECT_NEAR(sp.coax1, 0.f, TOL);
	}

	// Enabled again: columns back, nothing stopped
	setI("IFO_DEVEL", 0);
	setI("IFO_COAX_EN", 1);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	const EffMatrix m = computeMatrix(ifo);
	EXPECT_EQ(ifo.getStoppedMotors(), 0u);
	EXPECT_NEAR(m(ActuatorEffectiveness::ControlAxis::YAW, 0), 0.24f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, BoosterModeSetpointMapping)
{
	setI("IFO_BST_ROTOR", BOOSTER);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);

	// Pair (0.1, -0.1) = yaw 0.048 -> top 0.2, bottom off; booster 0.5 - 0.2 * 0.6 / 1.4
	expectCoax(ifo, 0.1f, -0.1f, 0.2f, 0.f, 0.5f - 0.2f * 0.6f / 1.4f, 0.5f);
	expectCoax(ifo, -0.1f, 0.1f, 0.f, 0.2f, 0.5f - 0.2f * 0.6f / 1.4f, 0.5f);
	// Common mode of the pair carries no yaw: ignored (Fz is the booster's)
	expectCoax(ifo, 0.3f, 0.3f, 0.f, 0.f, 0.5f, 0.5f);
	// Coax capped at 1
	expectCoax(ifo, 0.8f, -0.8f, 1.f, 0.f, 1.f - 0.6f / 1.4f, 1.f);
	// Booster clipped to [0, 1]
	expectCoax(ifo, 0.f, 0.f, 0.f, 0.f, 1.f, 1.3f);
	expectCoax(ifo, 0.f, 0.f, 0.f, 0.f, 0.f, -0.2f);
	// Non-finite coax setpoint is treated as 0: yaw from the other motor only
	expectCoax(ifo, NAN, -0.1f, 0.1f, 0.f, 0.5f - 0.1f * 0.6f / 1.4f, 0.5f);
}

TEST_F(ActuatorEffectivenessIfodroneTest, InvalidIndexDisablesBooster)
{
	const EffMatrix off = matrixWithBooster(-1);
	const int32_t invalid[] = {0, 1, 3, 9};

	for (int32_t idx : invalid) {
		SCOPED_TRACE(::testing::Message() << "IFO_BST_ROTOR " << idx);
		setI("IFO_BST_ROTOR", idx);
		ActuatorEffectivenessIfodrone ifo(nullptr);
		const EffMatrix m = computeMatrix(ifo);
		expectMatricesEqual(m, off, "invalid index");

		// Booster setpoint passes through untouched
		EXPECT_NEAR(boosterSpUntouchedCoax(ifo, 0.3f, 0.1f, 0.77f), 0.77f, TOL);
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, DisabledDoesNotTouchBoosterSetpoint)
{
	setI("IFO_BST_ROTOR", -1);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	EXPECT_NEAR(boosterSpUntouchedCoax(ifo, 0.8f, 0.6f, 0.123f), 0.123f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, DevelModeZeroesBooster)
{
	const EffMatrix off = matrixWithBooster(-1);

	setI("IFO_DEVEL", 1);
	int num_act = 0;
	const EffMatrix devel = matrixWithBooster(BOOSTER, &num_act);
	EXPECT_EQ(num_act, NUM_ROTORS + NUM_SERVOS);

	// Booster column all zeros, every other column identical to the disabled-booster case
	for (int axis = 0; axis < NUM_AXES; ++axis) {
		EXPECT_NEAR(devel(axis, BOOSTER), 0.f, TOL) << "axis " << axis;
	}

	for (int col = 0; col < NUM_ACTUATORS; ++col) {
		if (col != BOOSTER) {
			expectColumnsEqual(devel, col, off, col, "devel");
		}
	}

	// Coax Fz without booster contribution
	EXPECT_NEAR(devel(ActuatorEffectiveness::ControlAxis::THRUST_Z, 0), -0.6f, TOL);
	EXPECT_NEAR(devel(ActuatorEffectiveness::ControlAxis::THRUST_Z, 1), -0.6f, TOL);

	{
		ActuatorEffectivenessIfodrone ifo(nullptr);
		computeMatrix(ifo);
		expectCoax(ifo, 0.3f, 0.1f, 0.3f, 0.1f, 0.f, 0.7f);
		// m 0.1, d 0.4 -> d limited to m -> coax (0.2, 0.0), booster 0
		expectCoax(ifo, 0.5f, -0.3f, 0.2f, 0.f, 0.f);
		// m 0.75, d 0.75 -> d limited to 1 - m -> coax (1.0, 0.5)
		expectCoax(ifo, 1.5f, 0.f, 1.f, 0.5f, 0.f);

		// Yaw saturation never changes the coax mean (Fz)
		const float m = 0.22f;
		const float ds[] = {0.1f, 0.22f, 0.4f, 0.6f};

		for (float d : ds) {
			const SpResult r = runSp(ifo, m + d, m - d);
			EXPECT_NEAR(0.5f * (r.coax0 + r.coax1), m, TOL) << "d " << d;
			EXPECT_NEAR(0.5f * std::fabs(r.coax0 - r.coax1), std::min(d, m), TOL) << "d " << d;
			EXPECT_NEAR(r.booster, 0.f, TOL) << "d " << d;
		}
	}

	// Switch back to normal operation: booster carries Fz, coax yaw only
	setI("IFO_DEVEL", 0);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	// Pair (0.3, 0.1) = yaw 0.24 * 0.2 -> top 0.2, bottom off; booster 0.6 - 0.2 * 0.6 / 1.4
	expectCoax(ifo, 0.3f, 0.1f, 0.2f, 0.f, 0.6f - 0.2f * 0.6f / 1.4f, 0.6f);
}

// ---------------------------------------------------------------------------------------------------
// IFO_CA_PAIR: side-EDF pair desaturation + tilt-servo re-solve with the commanded EDF thrust
// Rotors 2/4 (+X/-X, tilts 0/2) and 3/5 (+Y/-Y, tilts 1/3) are the opposing pairs.
// ---------------------------------------------------------------------------------------------------

static constexpr int ROLL = ActuatorEffectiveness::ControlAxis::ROLL;
static constexpr int PITCH = ActuatorEffectiveness::ControlAxis::PITCH;
static constexpr int SERVO_ROTOR[NUM_SERVOS] = {2, 3, 4, 5};
static constexpr float LIN_THRUST = 0.2f;  // matrix built at hover: EDFs at IFO_EDF_TRIM

static ActuatorVector edfServoSp(const float edf[4], const float sv[4])
{
	ActuatorVector sp{};
	sp(0) = 0.3f;
	sp(1) = 0.3f;

	for (int k = 0; k < 4; ++k) {
		sp(2 + k) = edf[k];
		sp(NUM_ROTORS + k) = sv[k];
	}

	return sp;
}

// Roll/pitch torque as the allocation intended it: EDF columns at the allocated EDF setpoints and
// servo columns at the matrix (linearization) thrust
static Vector2f intendedTorque(const EffMatrix &m, const ActuatorVector &sp)
{
	Vector2f t{};

	for (int r = 2; r < 6; ++r) {
		t += Vector2f(m(ROLL, r), m(PITCH, r)) * sp(r);
	}

	for (int s = 0; s < NUM_SERVOS; ++s) {
		t += Vector2f(m(ROLL, NUM_ROTORS + s), m(PITCH, NUM_ROTORS + s)) * sp(NUM_ROTORS + s);
	}

	return t;
}

// Roll/pitch torque actually produced: servo columns scaled to the commanded EDF thrust
static Vector2f realTorque(const EffMatrix &m, const ActuatorVector &sp)
{
	Vector2f t{};

	for (int r = 2; r < 6; ++r) {
		t += Vector2f(m(ROLL, r), m(PITCH, r)) * sp(r);
	}

	for (int s = 0; s < NUM_SERVOS; ++s) {
		const float scale = sp(SERVO_ROTOR[s]) / LIN_THRUST;
		t += Vector2f(m(ROLL, NUM_ROTORS + s), m(PITCH, NUM_ROTORS + s)) * (sp(NUM_ROTORS + s) * scale);
	}

	return t;
}

TEST_F(ActuatorEffectivenessIfodroneTest, PairKeepsDifferentialAndFloorsAtTrim)
{
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Pair 2/4: d -1.8 -> limited to -(1 - 0.2) -> (0.2, 1.0). Pair 3/5: d -0.3, low side raised to trim.
	const float edf[4] = {-0.6f, 0.05f, 1.2f, 0.35f};
	const float sv[4] = {0.f, 0.f, 0.f, 0.f};
	ActuatorVector sp = edfServoSp(edf, sv);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	EXPECT_NEAR(sp(2), 0.2f, TOL);
	EXPECT_NEAR(sp(4), 1.0f, TOL);
	EXPECT_NEAR(sp(3), 0.2f, TOL);
	EXPECT_NEAR(sp(5), 0.5f, TOL);

	// Within range: untouched
	const float edf_ok[4] = {0.6f, 0.2f, 0.2f, 0.45f};
	sp = edfServoSp(edf_ok, sv);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	for (int k = 0; k < 4; ++k) {
		EXPECT_NEAR(sp(2 + k), edf_ok[k], TOL) << "edf " << k;
		EXPECT_NEAR(sp(NUM_ROTORS + k), 0.f, TOL) << "servo " << k;
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, PairDisabledLeavesAllocationUntouched)
{
	setI("IFO_CA_PAIR", 0);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	const float edf[4] = {-0.6f, 0.05f, 1.2f, 0.35f};
	const float sv[4] = {0.3f, -0.2f, 0.1f, 0.4f};
	ActuatorVector sp = edfServoSp(edf, sv);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	for (int k = 0; k < 4; ++k) {
		EXPECT_NEAR(sp(2 + k), edf[k], TOL) << "edf " << k;
		EXPECT_NEAR(sp(NUM_ROTORS + k), sv[k], TOL) << "servo " << k;
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, ServoTorqueUsesCommandedEdfThrust)
{
	ActuatorEffectivenessIfodrone ifo(nullptr);
	const EffMatrix m = computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Front EDF (rotor 2) at 3x the thrust the matrix assumed: its servo is 3x stronger
	const float edf[4] = {0.6f, 0.2f, 0.2f, 0.2f};
	const float sv[4] = {0.3f, 0.1f, -0.3f, -0.1f};
	ActuatorVector sp = edfServoSp(edf, sv);
	const Vector2f intended = intendedTorque(m, sp);
	ASSERT_GT(std::fabs(intended(1)), 1e-3f);

	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	const Vector2f real = realTorque(m, sp);

	EXPECT_NEAR(real(0), intended(0), 1e-4f);
	EXPECT_NEAR(real(1), intended(1), 1e-4f);

	// Minimum norm: command proportional to authority, front servo 3x the back one
	EXPECT_NEAR(std::fabs(sp(NUM_ROTORS + 0)), 3.f * std::fabs(sp(NUM_ROTORS + 2)), 1e-4f);
}

TEST_F(ActuatorEffectivenessIfodroneTest, TiltThrustWeightDeflectsServoOfHardWorkingEdfFurther)
{
	// Front EDF (rotor 2) at 3x the trim, pitch torque only. Credited servo authority: front 1 + w * 2, back 1.
	const float edf[4] = {0.6f, 0.2f, 0.2f, 0.2f};
	const float sv[4] = {0.3f, 0.1f, -0.3f, -0.1f};
	ActuatorVector min{}, max{};
	defaultLimits(min, max);
	const float weights[] = {1.f, 0.5f, 0.f};
	float front_prev = 0.f;

	for (float w : weights) {
		SCOPED_TRACE(::testing::Message() << "IFO_TILT_THR_W " << w);
		setF("IFO_TILT_THR_W", w);
		ActuatorEffectivenessIfodrone ifo(nullptr);
		const EffMatrix m = computeMatrix(ifo);
		ActuatorVector sp = edfServoSp(edf, sv);
		const Vector2f intended = intendedTorque(m, sp);
		ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

		// Minimum norm with credited authority: front / back command = front / back authority
		const float credit = 1.f + w * 2.f;
		EXPECT_NEAR(std::fabs(sp(NUM_ROTORS + 0)), credit * std::fabs(sp(NUM_ROTORS + 2)), 1e-4f);

		// The credited (model) torque is the intended one
		Vector2f credited{};

		for (int r = 2; r < 6; ++r) {
			credited += Vector2f(m(ROLL, r), m(PITCH, r)) * sp(r);
		}

		for (int k = 0; k < NUM_SERVOS; ++k) {
			const float t = sp(SERVO_ROTOR[k]);
			const float t_credit = (t > LIN_THRUST) ? LIN_THRUST + w * (t - LIN_THRUST) : t;
			credited += Vector2f(m(ROLL, NUM_ROTORS + k), m(PITCH, NUM_ROTORS + k)) * (sp(NUM_ROTORS + k) * t_credit / LIN_THRUST);
		}

		EXPECT_NEAR(credited(1), intended(1), 1e-4f);

		// Less credit -> the front servo deflects further
		EXPECT_GT(std::fabs(sp(NUM_ROTORS + 0)), front_prev - 1e-6f);
		front_prev = std::fabs(sp(NUM_ROTORS + 0));
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, EdfSlewLimitsStepAndServosMakeUpTorque)
{
	setF("IFO_EDF_SLEW", 1.f);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	const EffMatrix m = computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// First allocation at the trim sets the slew reference (no previous command: not limited)
	const float edf0[4] = {0.2f, 0.2f, 0.2f, 0.2f};
	const float sv0[4] = {0.f, 0.f, 0.f, 0.f};
	ActuatorVector sp = edfServoSp(edf0, sv0);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	EXPECT_NEAR(sp(2), 0.2f, TOL);

	// Front EDF steps to 0.8 (lateral force + PZ lever torque) with some pitch torque on the servos
	const float edf1[4] = {0.8f, 0.2f, 0.2f, 0.2f};
	const float sv1[4] = {0.1f, 0.f, -0.1f, 0.f};
	sp = edfServoSp(edf1, sv1);
	const Vector2f intended = intendedTorque(m, sp);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	// One allocation step (dt <= 20 ms) moves at most 0.02 with a 1 s full-range slew time
	EXPECT_GE(sp(2), 0.2f - TOL);
	EXPECT_LE(sp(2), 0.2f + 0.02f + TOL);
	EXPECT_NEAR(sp(4), 0.2f, TOL);

	// The servos are re-solved with the EDF thrust actually commanded: roll/pitch torque as intended
	const Vector2f real = realTorque(m, sp);
	EXPECT_NEAR(real(0), intended(0), 1e-4f);
	EXPECT_NEAR(real(1), intended(1), 1e-4f);

	// Coax and booster are not slew-limited
	sp = edfServoSp(edf1, sv1);
	sp(0) = 0.9f;
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	EXPECT_NEAR(sp(0), 0.9f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, PairDesaturationTorqueIsMadeUpByServos)
{
	ActuatorEffectivenessIfodrone ifo(nullptr);
	const EffMatrix m = computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Log 86 situation: the lateral force drives the front EDF below 0 and the back one above 1
	const float edf[4] = {-0.6f, 0.2f, 1.2f, 0.2f};
	const float sv[4] = {0.05f, 0.f, 0.05f, 0.f};
	ActuatorVector sp = edfServoSp(edf, sv);
	const Vector2f intended = intendedTorque(m, sp);

	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	const Vector2f real = realTorque(m, sp);

	EXPECT_NEAR(sp(2), 0.2f, TOL);
	EXPECT_NEAR(sp(4), 1.0f, TOL);
	EXPECT_NEAR(real(0), intended(0), 1e-4f);
	EXPECT_NEAR(real(1), intended(1), 1e-4f);
}

TEST_F(ActuatorEffectivenessIfodroneTest, SaturatedServoHandsTorqueToOthers)
{
	ActuatorEffectivenessIfodrone ifo(nullptr);
	const EffMatrix m = computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Pitch only, both pitch servos pushing the same way. Front EDF at full thrust (5x authority).
	const float s0 = 2.8f * matrix::sign(m(PITCH, NUM_ROTORS + 0));
	const float s2 = 2.8f * matrix::sign(m(PITCH, NUM_ROTORS + 2));
	const float edf[4] = {1.0f, 0.2f, 0.2f, 0.2f};
	const float sv[4] = {s0, 0.f, s2, 0.f};
	ActuatorVector sp = edfServoSp(edf, sv);
	const Vector2f intended = intendedTorque(m, sp);

	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	const Vector2f real = realTorque(m, sp);

	// Min-norm would need |front| 1.077 > 1: front fixed at the limit, back makes up the rest (0.6)
	EXPECT_NEAR(std::fabs(sp(NUM_ROTORS + 0)), 1.f, TOL);
	EXPECT_NEAR(std::fabs(sp(NUM_ROTORS + 2)), 0.6f, 1e-4f);
	EXPECT_NEAR(real(1), intended(1), 1e-4f);
	EXPECT_NEAR(real(0), 0.f, 1e-4f);
	EXPECT_NEAR(sp(NUM_ROTORS + 1), 0.f, TOL);
	EXPECT_NEAR(sp(NUM_ROTORS + 3), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, HighTrimKeepsLateralAuthority)
{
	// SITL: IFO_EDF_TRIM 0.7. The floor is IFO_EDF_MIN (0.2), not the trim: the pair differential may
	// reach 1 - 0.2 = 0.8 (with the trim as floor it would collapse to 0.3).
	setF("IFO_EDF_TRIM", 0.7f);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Pseudo-inverse around 0.7: d 1.2 -> (1.3, 0.1) -> limited to 0.8 -> (1.0, 0.2)
	// Pair 3/5: d 0.6 around 0.7 -> (1.0, 0.4), within range: untouched
	const float edf[4] = {1.3f, 1.0f, 0.1f, 0.4f};
	const float sv[4] = {0.f, 0.f, 0.f, 0.f};
	ActuatorVector sp = edfServoSp(edf, sv);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	EXPECT_NEAR(sp(2), 1.0f, TOL);
	EXPECT_NEAR(sp(4), 0.2f, TOL);
	EXPECT_NEAR(sp(3), 1.0f, TOL);
	EXPECT_NEAR(sp(5), 0.4f, TOL);

	// IFO_EDF_MIN above the trim is clamped to the trim
	setF("IFO_EDF_TRIM", 0.2f);
	setF("IFO_EDF_MIN", 0.5f);
	ActuatorEffectivenessIfodrone ifo2(nullptr);
	computeMatrix(ifo2);
	const float edf2[4] = {-0.6f, 0.2f, 1.2f, 0.2f};
	sp = edfServoSp(edf2, sv);
	ifo2.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	EXPECT_NEAR(sp(2), 0.2f, TOL);
	EXPECT_NEAR(sp(4), 1.0f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, InwardEdfAxesFlipForceKeepServoColumns)
{
	// Real 4072: side EDFs exhaust outwards, so their force points inwards. Flipping the configured
	// axes must flip only the EDF wrench; the tilt-servo columns stay identical (the hinge flips with
	// the base axis), so servo behaviour verified on the vehicle is preserved.
	const EffMatrix outward = matrixWithBooster(-1);

	setRotor(2, {0.535f, 0.f, 0.045f}, {-1.f, 0.f, 0.f}, 0.f, 0.1f, 1);
	setRotor(3, {0.f, 0.535f, 0.045f}, {0.f, -1.f, 0.f}, 0.f, 0.1f, 2);
	setRotor(4, {-0.535f, 0.f, 0.045f}, {1.f, 0.f, 0.f}, 0.f, 0.1f, 3);
	setRotor(5, {0.f, -0.535f, 0.045f}, {0.f, 1.f, 0.f}, 0.f, 0.1f, 4);
	const EffMatrix inward = matrixWithBooster(-1);

	for (int s = 0; s < NUM_SERVOS; ++s) {
		expectColumnsEqual(inward, NUM_ROTORS + s, outward, NUM_ROTORS + s, "servo");
	}

	for (int r = 2; r < 6; ++r) {
		for (int axis = 0; axis < NUM_AXES; ++axis) {
			EXPECT_NEAR(inward(axis, r), -outward(axis, r), TOL) << "edf " << r << " axis " << axis;
		}
	}

	// Front EDF now pushes backwards: a backward force (nose-down tilt compensation) is taken by it
	EXPECT_LT(inward(ActuatorEffectiveness::ControlAxis::THRUST_X, 2), 0.f);
	EXPECT_GT(inward(ActuatorEffectiveness::ControlAxis::THRUST_X, 4), 0.f);
}
