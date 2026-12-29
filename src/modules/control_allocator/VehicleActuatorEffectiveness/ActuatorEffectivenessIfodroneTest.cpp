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
 * IFODRONE direct mixer: fixed block-diagonal matrix (roll/pitch -> tilt servos symmetrically, Fx/Fy ->
 * side-EDF pairs, Fz -> booster, yaw -> one coax motor at a time with its Fz taken off the booster).
 */

#include <gtest/gtest.h>
#include <parameters/param.h>

#include <cmath>

#include <lib/mathlib/mathlib.h>

#include "ActuatorEffectivenessIfodrone.hpp"

using namespace matrix;

using EffMatrix = ActuatorEffectiveness::EffectivenessMatrix;
using ActuatorVector = ActuatorEffectiveness::ActuatorVector;
using Axis = ActuatorEffectiveness::ControlAxis;

static constexpr int NUM_AXES = ActuatorEffectiveness::NUM_AXES;
static constexpr int NUM_ACTUATORS = ActuatorEffectiveness::NUM_ACTUATORS;
static constexpr int BOOSTER = 6;
static constexpr int NUM_ROTORS = 7;
static constexpr int NUM_SERVOS = 4;
static constexpr int SERVO0 = NUM_ROTORS;   // servos: front, right, back, left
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

	static void setSideEdfs(float sign)
	{
		// sign +1: force outwards (SITL), -1: inwards (real 4072)
		setRotor(2, {0.535f, 0.f, 0.045f}, {sign, 0.f, 0.f}, 0.f, 0.1f, 1);
		setRotor(3, {0.f, 0.535f, 0.045f}, {0.f, sign, 0.f}, 0.f, 0.1f, 2);
		setRotor(4, {-0.535f, 0.f, 0.045f}, {-sign, 0.f, 0.f}, 0.f, 0.1f, 3);
		setRotor(5, {0.f, -0.535f, 0.045f}, {0.f, -sign, 0.f}, 0.f, 0.1f, 4);
	}

	void SetUp() override
	{
		// Disable autosaving parameters to avoid busy loop in param_set()
		param_control_autosave(false);

		setI("CA_ROTOR_COUNT", NUM_ROTORS);
		setRotor(0, {0.f, 0.f, -0.1f}, {0.f, 0.f, -1.f}, 0.4f, 0.6f, 0);
		setRotor(1, {0.f, 0.f, 0.1f}, {0.f, 0.f, -1.f}, -0.4f, 0.6f, 0);
		setSideEdfs(1.f);
		setRotor(6, {0.f, 0.f, 0.045f}, {0.f, 0.f, -1.f}, 0.f, 1.4f, 0);

		setI("CA_SV_TL_COUNT", NUM_SERVOS);
		const int32_t td[NUM_SERVOS] = {0, 90, 180, 270};
		char buf[24];

		for (int i = 0; i < NUM_SERVOS; ++i) {
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_MINA", i);
			setF(buf, -60.f);
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_MAXA", i);
			setF(buf, 60.f);
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_TD", i);
			setI(buf, td[i]);
			snprintf(buf, sizeof(buf), "CA_SV_TL%d_CT", i);
			setI(buf, 0);
		}

		setF("IFO_EDF_TRIM", 0.2f);
		setF("IFO_EDF_MIN", 0.2f);
		setF("IFO_EDF_CM_MAX", 0.8f);
		setF("IFO_EDF_CM_TH", 0.8f);
		setF("IFO_BST_TMF", 0.f);
		setF("IFO_CX_TMF", 0.f);
		setI("IFO_COAX_EN", 1);
	}

	// Params are read at construction: construct a fresh instance after setting them
	static EffMatrix computeMatrix(ActuatorEffectivenessIfodrone &ifo, int *num_actuators = nullptr,
				       ActuatorVector *trim = nullptr)
	{
		ActuatorEffectiveness::Configuration config{};
		EXPECT_TRUE(ifo.getEffectivenessMatrix(config, EffectivenessUpdateReason::CONFIGURATION_UPDATE));

		if (num_actuators) {
			*num_actuators = config.num_actuators_matrix[0];
		}

		if (trim) {
			*trim = config.trim[0];
		}

		return config.effectiveness_matrices[0];
	}

	static EffMatrix freshMatrix(int *num_actuators = nullptr)
	{
		ActuatorEffectivenessIfodrone ifo(nullptr);
		return computeMatrix(ifo, num_actuators);
	}

	static void defaultLimits(ActuatorVector &min, ActuatorVector &max)
	{
		for (int i = 0; i < NUM_ACTUATORS; ++i) {
			const bool servo = i >= SERVO0 && i < SERVO0 + NUM_SERVOS;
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

	static void expectCoax(ActuatorEffectivenessIfodrone &ifo, float sp0, float sp1,
			       float e0, float e1, float eb, float sp_boost_in = 0.f)
	{
		const SpResult r = runSp(ifo, sp0, sp1, sp_boost_in);
		EXPECT_NEAR(r.coax0, e0, TOL) << "in (" << sp0 << ", " << sp1 << ")";
		EXPECT_NEAR(r.coax1, e1, TOL) << "in (" << sp0 << ", " << sp1 << ")";
		EXPECT_NEAR(r.booster, eb, TOL) << "in (" << sp0 << ", " << sp1 << ")";
	}
};

// Full chain as in ControlAllocator: pseudo-inverse of the matrix, updateSetpoint(), clipping, status
struct ChainResult {
	ActuatorVector sp;
	Vector<float, NUM_AXES> unallocated; ///< allocator status after getUnallocatedControl()
	float fz;                            ///< physical Fz of coax + booster (linear thrust)
	float yaw;                           ///< physical yaw of the coax pair (linear thrust)
};

static ChainResult allocateChain(const Vector<float, NUM_AXES> &demand)
{
	ActuatorEffectivenessIfodrone ifo(nullptr);
	ActuatorEffectiveness::Configuration config{};
	ifo.getEffectivenessMatrix(config, EffectivenessUpdateReason::CONFIGURATION_UPDATE);
	const EffMatrix &b = config.effectiveness_matrices[0];
	const ActuatorVector &trim = config.trim[0];

	Matrix<float, NUM_ACTUATORS, NUM_AXES> mix{};
	geninv(b, mix);

	ActuatorVector min{}, max{};

	for (int i = 0; i < NUM_ACTUATORS; ++i) {
		const bool servo = i >= SERVO0 && i < SERVO0 + NUM_SERVOS;
		min(i) = servo ? -1.f : 0.f;
		max(i) = 1.f;
	}

	ChainResult r{};
	r.sp = trim + mix * demand;
	ifo.updateSetpoint(demand, 0, r.sp, min, max);

	for (int i = 0; i < NUM_ACTUATORS; ++i) {
		r.sp(i) = math::constrain(r.sp(i), min(i), max(i));
	}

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

	r.fz = -0.6f * (r.sp(0) + r.sp(1)) - 1.4f * r.sp(BOOSTER);
	r.yaw = 0.24f * (r.sp(0) - r.sp(1));
	return r;
}

static ChainResult allocateChain(float yaw, float fz)
{
	Vector<float, NUM_AXES> demand{};
	demand(Axis::YAW) = yaw;
	demand(Axis::THRUST_Z) = fz;
	return allocateChain(demand);
}

// ---------------------------------------------------------------------------------------------------
// Matrix structure
// ---------------------------------------------------------------------------------------------------

TEST_F(ActuatorEffectivenessIfodroneTest, MatrixIsBlockDiagonal)
{
	int num_act = 0;
	const EffMatrix m = freshMatrix(&num_act);
	EXPECT_EQ(num_act, NUM_ROTORS + NUM_SERVOS);

	auto expectOnly = [&](int col, int axis_a, float value_a, int axis_b = -1, float value_b = 0.f) {
		for (int axis = 0; axis < NUM_AXES; ++axis) {
			const float expected = (axis == axis_a) ? value_a : ((axis == axis_b) ? value_b : 0.f);
			EXPECT_NEAR(m(axis, col), expected, TOL) << "col " << col << " axis " << axis;
		}
	};

	// Coax: reaction torque only (KM * CT = 0.24)
	expectOnly(0, Axis::YAW, 0.24f);
	expectOnly(1, Axis::YAW, -0.24f);

	// Side EDFs: lateral force only (no PZ lever torque)
	expectOnly(2, Axis::THRUST_X, 0.1f);
	expectOnly(3, Axis::THRUST_Y, 0.1f);
	expectOnly(4, Axis::THRUST_X, -0.1f);
	expectOnly(5, Axis::THRUST_Y, -0.1f);

	// Booster: Fz only
	expectOnly(BOOSTER, Axis::THRUST_Z, -1.4f);

	// Servos (front, right, back, left): +1 tilts the thrust axis down, |entry| = 2 / 4
	expectOnly(SERVO0 + 0, Axis::PITCH, -0.5f);
	expectOnly(SERVO0 + 1, Axis::ROLL, 0.5f);
	expectOnly(SERVO0 + 2, Axis::PITCH, 0.5f);
	expectOnly(SERVO0 + 3, Axis::ROLL, -0.5f);
}

TEST_F(ActuatorEffectivenessIfodroneTest, SideEdfsIdleAtTrimServosAtZero)
{
	setF("IFO_EDF_TRIM", 0.35f);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	ActuatorVector trim{};
	computeMatrix(ifo, nullptr, &trim);

	for (int i = 0; i < NUM_ACTUATORS; ++i) {
		const float expected = (i >= 2 && i <= 5) ? 0.35f : 0.f;
		EXPECT_NEAR(trim(i), expected, TOL) << "actuator " << i;
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, InwardEdfAxesFlipForceKeepServoColumns)
{
	// Real 4072: side EDFs exhaust outwards, their force points inwards. Flipping the configured axes flips
	// only the EDF force; the servo columns stay (the hinge flips with the axis).
	const EffMatrix outward = freshMatrix();
	setSideEdfs(-1.f);
	const EffMatrix inward = freshMatrix();

	for (int col = 0; col < NUM_ACTUATORS; ++col) {
		const float sign = (col >= 2 && col <= 5) ? -1.f : 1.f;

		for (int axis = 0; axis < NUM_AXES; ++axis) {
			EXPECT_NEAR(inward(axis, col), sign * outward(axis, col), TOL) << "col " << col << " axis " << axis;
		}
	}

	EXPECT_LT(inward(Axis::THRUST_X, 2), 0.f);
	EXPECT_GT(inward(Axis::THRUST_X, 4), 0.f);
}

TEST_F(ActuatorEffectivenessIfodroneTest, NoBoosterKeepsPlainCoaxColumns)
{
	setI("CA_ROTOR_COUNT", NUM_ROTORS - 1);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	int num_act = 0;
	const EffMatrix m = computeMatrix(ifo, &num_act);
	EXPECT_EQ(num_act, NUM_ROTORS - 1 + NUM_SERVOS);

	EXPECT_NEAR(m(Axis::THRUST_Z, 0), -0.6f, TOL);
	EXPECT_NEAR(m(Axis::THRUST_Z, 1), -0.6f, TOL);
	EXPECT_NEAR(m(Axis::YAW, 0), 0.24f, TOL);
	EXPECT_NEAR(m(Axis::YAW, 1), -0.24f, TOL);

	// Coax setpoints pass through
	const SpResult r = runSp(ifo, 0.4f, 0.3f);
	EXPECT_NEAR(r.coax0, 0.4f, TOL);
	EXPECT_NEAR(r.coax1, 0.3f, TOL);
}

// ---------------------------------------------------------------------------------------------------
// Roll/pitch: tilt servos directly, symmetric, independent of the EDF thrust
// ---------------------------------------------------------------------------------------------------

TEST_F(ActuatorEffectivenessIfodroneTest, UnitTorqueIsFullAngleOnBothServosOfTheAxis)
{
	// Servo mapping only: attitude boost off (IFO_EDF_CM_MAX = trim), see AttitudeBoost* tests
	setF("IFO_EDF_CM_MAX", 0.2f);
	const float torques[] = {1.f, -1.f, 0.3f};

	for (float t : torques) {
		SCOPED_TRACE(::testing::Message() << "torque " << t);
		Vector<float, NUM_AXES> demand{};
		demand(Axis::ROLL) = t;
		ChainResult r = allocateChain(demand);

		// Right +t, left -t (both push the right side down for +roll); pitch servos idle
		EXPECT_NEAR(r.sp(SERVO0 + 1), t, TOL);
		EXPECT_NEAR(r.sp(SERVO0 + 3), -t, TOL);
		EXPECT_NEAR(r.sp(SERVO0 + 0), 0.f, TOL);
		EXPECT_NEAR(r.sp(SERVO0 + 2), 0.f, TOL);

		demand.setZero();
		demand(Axis::PITCH) = t;
		r = allocateChain(demand);
		EXPECT_NEAR(r.sp(SERVO0 + 0), -t, TOL);
		EXPECT_NEAR(r.sp(SERVO0 + 2), t, TOL);
		EXPECT_NEAR(r.sp(SERVO0 + 1), 0.f, TOL);
		EXPECT_NEAR(r.sp(SERVO0 + 3), 0.f, TOL);

		// Neither EDFs nor booster/coax move for a torque demand
		for (int i = 0; i < NUM_ROTORS; ++i) {
			EXPECT_NEAR(r.sp(i), (i >= 2 && i <= 5) ? 0.2f : 0.f, TOL) << "rotor " << i;
		}

		EXPECT_NEAR(r.unallocated.norm(), 0.f, TOL);
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, ServoDeflectionIndependentOfLateralForce)
{
	// Log 31 situation: a large lateral force (right EDF hard at work) with a roll demand. The servos must
	// deflect exactly as without the lateral force, symmetrically.
	Vector<float, NUM_AXES> demand{};
	demand(Axis::ROLL) = 0.6f;
	demand(Axis::PITCH) = -0.25f;
	const ChainResult ref = allocateChain(demand);

	demand(Axis::THRUST_X) = 0.05f;
	demand(Axis::THRUST_Y) = -0.07f;
	const ChainResult r = allocateChain(demand);

	for (int s = 0; s < NUM_SERVOS; ++s) {
		EXPECT_NEAR(r.sp(SERVO0 + s), ref.sp(SERVO0 + s), TOL) << "servo " << s;
	}

	EXPECT_NEAR(std::fabs(r.sp(SERVO0 + 1)), std::fabs(r.sp(SERVO0 + 3)), TOL);
	EXPECT_NEAR(std::fabs(r.sp(SERVO0 + 0)), std::fabs(r.sp(SERVO0 + 2)), TOL);

	// Lateral force from the pair differentials, both EDFs of each pair at or above IFO_EDF_MIN
	EXPECT_NEAR(0.1f * (r.sp(2) - r.sp(4)), 0.05f, TOL);
	EXPECT_NEAR(0.1f * (r.sp(3) - r.sp(5)), -0.07f, TOL);

	for (int i = 2; i <= 5; ++i) {
		EXPECT_GE(r.sp(i), 0.2f - TOL) << "edf " << i;
	}

	EXPECT_NEAR(r.unallocated.norm(), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, SaturatedServosReportUnallocatedTorque)
{
	// Torque beyond the full angle, attitude boost off (IFO_EDF_CM_MAX = trim): servos at the limit, the rest
	// reported to the rate controller (anti-windup). With the boost: AttitudeBoost* tests.
	setF("IFO_EDF_CM_MAX", 0.2f);
	Vector<float, NUM_AXES> demand{};
	demand(Axis::ROLL) = 1.7f;
	const ChainResult r = allocateChain(demand);

	EXPECT_NEAR(r.sp(SERVO0 + 1), 1.f, TOL);
	EXPECT_NEAR(r.sp(SERVO0 + 3), -1.f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 0.7f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::PITCH), 0.f, TOL);
}

// ---------------------------------------------------------------------------------------------------
// Side-EDF pairs: keep the differential, floor at IFO_EDF_MIN
// Rotors 2/4 (+X/-X) and 3/5 (+Y/-Y) are the opposing pairs.
// ---------------------------------------------------------------------------------------------------

static ActuatorVector edfSp(const float edf[4])
{
	ActuatorVector sp{};

	for (int k = 0; k < 4; ++k) {
		sp(2 + k) = edf[k];
	}

	return sp;
}

TEST_F(ActuatorEffectivenessIfodroneTest, PairKeepsDifferentialAndFloorsAtMin)
{
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Pair 2/4: d -1.8 -> limited to -(1 - 0.2) -> (0.2, 1.0). Pair 3/5: d -0.3, low side raised to the floor.
	const float edf[4] = {-0.6f, 0.05f, 1.2f, 0.35f};
	ActuatorVector sp = edfSp(edf);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	EXPECT_NEAR(sp(2), 0.2f, TOL);
	EXPECT_NEAR(sp(4), 1.0f, TOL);
	EXPECT_NEAR(sp(3), 0.2f, TOL);
	EXPECT_NEAR(sp(5), 0.5f, TOL);

	// Within range: untouched
	const float edf_ok[4] = {0.6f, 0.2f, 0.2f, 0.45f};
	sp = edfSp(edf_ok);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);

	for (int k = 0; k < 4; ++k) {
		EXPECT_NEAR(sp(2 + k), edf_ok[k], TOL) << "edf " << k;
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, TrimAboveMinKeepsPairSumConstant)
{
	// IFO_EDF_TRIM 0.4, IFO_EDF_MIN 0.1: differentials up to 2 * (0.4 - 0.1) keep the pair sum (= servo
	// authority) at 2 * trim; above that the common mode rises
	setF("IFO_EDF_TRIM", 0.4f);
	setF("IFO_EDF_MIN", 0.1f);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	const float edf[4] = {0.7f, 0.45f, 0.1f, 0.35f};
	ActuatorVector sp = edfSp(edf);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	EXPECT_NEAR(sp(2) + sp(4), 0.8f, TOL);
	EXPECT_NEAR(sp(3) + sp(5), 0.8f, TOL);

	const float edf_big[4] = {0.85f, 0.4f, -0.05f, 0.4f};
	sp = edfSp(edf_big);
	ifo.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	EXPECT_NEAR(sp(2) - sp(4), 0.9f, TOL);
	EXPECT_NEAR(sp(4), 0.1f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, HighTrimKeepsLateralAuthority)
{
	// SITL may run a high trim: the floor is IFO_EDF_MIN, not the trim
	setF("IFO_EDF_TRIM", 0.7f);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	computeMatrix(ifo);
	ActuatorVector min{}, max{};
	defaultLimits(min, max);

	// Pair 2/4 around 0.7: d 1.2 -> limited to 0.8 -> (1.0, 0.2). Pair 3/5 within range: untouched
	const float edf[4] = {1.3f, 1.0f, 0.1f, 0.4f};
	ActuatorVector sp = edfSp(edf);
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
	sp = edfSp(edf2);
	ifo2.updateSetpoint(Vector<float, NUM_AXES> {}, 0, sp, min, max);
	EXPECT_NEAR(sp(2), 0.2f, TOL);
	EXPECT_NEAR(sp(4), 1.0f, TOL);
}

// ---------------------------------------------------------------------------------------------------
// Fz: booster; yaw: one coax motor at a time, its Fz taken off the booster
// ---------------------------------------------------------------------------------------------------

TEST_F(ActuatorEffectivenessIfodroneTest, ThrustGoesToBoosterOnly)
{
	const ChainResult r = allocateChain(0.f, -0.8f);

	EXPECT_NEAR(r.sp(BOOSTER), 0.8f / 1.4f, TOL);
	EXPECT_NEAR(r.sp(0), 0.f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.fz, -0.8f, TOL);
	EXPECT_NEAR(r.yaw, 0.f, TOL);
	EXPECT_NEAR(r.unallocated.norm(), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, YawRunsOneCoaxMotorAndBoosterCompensatesItsFz)
{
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

		EXPECT_NEAR(r.fz, -0.8f, TOL);
		EXPECT_NEAR(r.yaw, yaw, TOL);
		EXPECT_NEAR(r.unallocated.norm(), 0.f, TOL);
	}
}

TEST_F(ActuatorEffectivenessIfodroneTest, ThrustPriorityLimitsYawAtLowThrust)
{
	// Yaw 0.2 needs coax 0.833 = 0.5 Fz, only 0.1 demanded: coax limited to 0.1 / 0.6, booster 0
	ChainResult r = allocateChain(0.2f, -0.1f);
	EXPECT_NEAR(r.sp(0), 0.1f / 0.6f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 0.f, TOL);
	EXPECT_NEAR(r.fz, -0.1f, TOL);
	EXPECT_NEAR(r.yaw, 0.04f, TOL);

	// Status: Fz achieved, the missing yaw is reported as unallocated
	EXPECT_NEAR(r.unallocated(Axis::THRUST_Z), 0.f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::YAW), 0.16f, TOL);

	// No thrust demand (on the ground): no yaw from the coax at all
	r = allocateChain(-0.1f, 0.f);
	EXPECT_NEAR(r.sp(0), 0.f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, SaturatedBoosterKeepsYaw)
{
	// Fz demand above the booster: booster at 1, yaw still realized, its Fz helps
	const ChainResult r = allocateChain(0.12f, -2.f);
	EXPECT_NEAR(r.sp(0), 0.5f, TOL);
	EXPECT_NEAR(r.sp(1), 0.f, TOL);
	EXPECT_NEAR(r.sp(BOOSTER), 1.f, TOL);
	EXPECT_NEAR(r.yaw, 0.12f, TOL);
	EXPECT_NEAR(r.fz, -1.4f - 0.3f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::THRUST_Z), -0.3f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, ThrustModelMakesYawCompensationExact)
{
	// Thrust ~ omega^2: with the thrust model the pseudo-inverse result is a thrust fraction, the commands
	// are its inverse, and the produced Fz / yaw (through the same curves) match the demand
	const float f_cx = 0.8f, f_bst = 0.75f;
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

TEST_F(ActuatorEffectivenessIfodroneTest, BoosterSetpointMapping)
{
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

TEST_F(ActuatorEffectivenessIfodroneTest, CoaxDisabledStopsCoaxAndLeavesYawUnallocated)
{
	setI("IFO_COAX_EN", 0);

	{
		ActuatorEffectivenessIfodrone ifo(nullptr);
		const EffMatrix m = computeMatrix(ifo);

		for (int col = 0; col < 2; ++col) {
			for (int axis = 0; axis < NUM_AXES; ++axis) {
				EXPECT_NEAR(m(axis, col), 0.f, TOL) << "coax " << col << " axis " << axis;
			}
		}

		EXPECT_EQ(ifo.getStoppedMotors(), 0b11u);
		EXPECT_NEAR(m(Axis::THRUST_Z, BOOSTER), -1.4f, TOL);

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
	EXPECT_NEAR(r.unallocated(Axis::YAW), 0.1f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::THRUST_Z), 0.f, TOL);

	// Enabled again: columns back, nothing stopped
	setI("IFO_COAX_EN", 1);
	ActuatorEffectivenessIfodrone ifo(nullptr);
	const EffMatrix m = computeMatrix(ifo);
	EXPECT_EQ(ifo.getStoppedMotors(), 0u);
	EXPECT_NEAR(m(Axis::YAW, 0), 0.24f, TOL);
}

// ---------------------------------------------------------------------------------------------------
// Attitude boost: torque beyond the servo range raises the common thrust of the pair on that axis
// ---------------------------------------------------------------------------------------------------

TEST_F(ActuatorEffectivenessIfodroneTest, AttitudeBoostRaisesPairCommonThrust)
{
	setF("IFO_EDF_TRIM", 0.4f);
	setF("IFO_EDF_MIN", 0.2f);
	setF("IFO_EDF_CM_MAX", 0.8f);

	// Below IFO_EDF_CM_TH (0.8): pairs at the trim, servos carry the torque
	Vector<float, NUM_AXES> demand{};
	demand(Axis::ROLL) = 0.7f;
	ChainResult r = allocateChain(demand);
	EXPECT_NEAR(r.sp(3), 0.4f, TOL);
	EXPECT_NEAR(r.sp(5), 0.4f, TOL);
	EXPECT_NEAR(fabsf(r.sp(SERVO0 + 1)), 0.7f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 0.f, TOL);

	// Above the threshold, servos not yet at the limit: the pair already rises (0.4 * 0.9 / 0.8), the servos
	// keep the full demand; the excess is not reported as negative saturation
	demand(Axis::ROLL) = 0.9f;
	r = allocateChain(demand);
	EXPECT_NEAR(r.sp(3), 0.45f, TOL);
	EXPECT_NEAR(r.sp(5), 0.45f, TOL);
	EXPECT_NEAR(fabsf(r.sp(SERVO0 + 1)), 0.9f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 0.f, TOL);

	// 1.5x the servo range: roll pair (3/5) at 0.4 * 1.5 / 0.8, both equal; pitch pair untouched
	demand(Axis::ROLL) = 1.5f;
	r = allocateChain(demand);
	EXPECT_NEAR(r.sp(3), 0.75f, TOL);
	EXPECT_NEAR(r.sp(5), 0.75f, TOL);
	EXPECT_NEAR(r.sp(2), 0.4f, TOL);
	EXPECT_NEAR(r.sp(4), 0.4f, TOL);
	EXPECT_NEAR(fabsf(r.sp(SERVO0 + 1)), 1.f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 0.f, TOL);

	// Negative demand: same common thrust, sign in the servos
	demand(Axis::ROLL) = -1.5f;
	r = allocateChain(demand);
	EXPECT_NEAR(r.sp(3), 0.75f, TOL);
	EXPECT_NEAR(r.sp(5), 0.75f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 0.f, TOL);

	// Capped at IFO_EDF_CM_MAX: 3 = 1 (servos) + (0.8 / 0.4 - 1) (thrust) + 1 unallocated
	demand(Axis::ROLL) = 0.f;
	demand(Axis::PITCH) = 3.f;
	r = allocateChain(demand);
	EXPECT_NEAR(r.sp(2), 0.8f, TOL);
	EXPECT_NEAR(r.sp(4), 0.8f, TOL);
	EXPECT_NEAR(r.sp(3), 0.4f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::PITCH), 1.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, AttitudeBoostHasPriorityOverLateralForce)
{
	setF("IFO_EDF_TRIM", 0.4f);
	setF("IFO_EDF_MIN", 0.2f);
	setF("IFO_EDF_CM_MAX", 0.8f);

	// Roll 2 -> common 0.8; Fy 0.05 = differential 0.5 limited to 2 * (1 - 0.8) = 0.4
	Vector<float, NUM_AXES> demand{};
	demand(Axis::ROLL) = 2.f;
	demand(Axis::THRUST_Y) = 0.05f;
	const ChainResult r = allocateChain(demand);
	EXPECT_NEAR(r.sp(3) + r.sp(5), 1.6f, TOL);
	EXPECT_NEAR(r.sp(3) - r.sp(5), 0.4f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 0.f, TOL);
}

TEST_F(ActuatorEffectivenessIfodroneTest, AttitudeBoostOffAtCmMaxBelowTrim)
{
	setF("IFO_EDF_TRIM", 0.4f);
	setF("IFO_EDF_MIN", 0.2f);
	setF("IFO_EDF_CM_MAX", 0.3f);

	Vector<float, NUM_AXES> demand{};
	demand(Axis::ROLL) = 2.f;
	const ChainResult r = allocateChain(demand);
	EXPECT_NEAR(r.sp(3), 0.4f, TOL);
	EXPECT_NEAR(r.sp(5), 0.4f, TOL);
	EXPECT_NEAR(r.unallocated(Axis::ROLL), 1.f, TOL);
}
