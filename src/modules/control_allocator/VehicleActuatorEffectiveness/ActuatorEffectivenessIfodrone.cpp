/**
 * @file ActuatorEffectivenessIfodrone.cpp
 *
 * IFODRONE control allocator effectiveness.
 *
 * The matrix is state-dependent and recomputed every cycle (the IFODRONE
 * source runs on the high-rate update path in ControlAllocator):
 *
 *   Motor columns : from rotor geometry, with the side-EDF axes rotated to the
 *                   current tilt angles — a tilted EDF correctly contributes
 *                   both lateral and vertical force.
 *   Servo columns : torque Jacobian d(torque)/d(servo command), evaluated at
 *                   the current tilt angle and scaled by the current EDF
 *                   thrust (tilt authority ∝ EDF thrust). Force rows are zero
 *                   so Fz demand is never allocated to collective tilt.
 *
 * Linearization point: the clipped allocation result, low-pass filtered with
 * IFO_CA_LIN_TAU (see updateSetpoint()).
 *
 * Booster (IFO_BST_ROTOR, IFO_DEVEL 0): the booster column stays physical, so
 * the pseudo-inverse allocates Fz to it. The coax columns keep only the rotor
 * reaction torque (yaw); updateSetpoint() drives one coax motor at a time and
 * takes its Fz off the booster.
 *
 * Trims: the side EDFs idle at IFO_EDF_TRIM (opposing pairs allocate
 * differentially around it), and the tilt servos rest at IFO_TILT_HOVER
 * degrees, so zero demand returns all actuators to the hover operating point
 * (absolute allocation, no drift).
 */

#include "ActuatorEffectivenessIfodrone.hpp"

#include <px4_platform_common/log.h>
#include <lib/mathlib/mathlib.h>

#include <inttypes.h>

using namespace matrix;

ActuatorEffectivenessIfodrone::ActuatorEffectivenessIfodrone(ModuleParams *parent)
	: ModuleParams(parent),
	  _mc_motors(this, ActuatorEffectivenessRotors::AxisConfiguration::Configurable, true),
	  _tilts(this)
{
	for (float &prev : _edf_prev) {
		prev = NAN;
	}
}

float ActuatorEffectivenessIfodrone::tiltTrim(int tilt_index, float hover_angle_rad) const
{
	// Servo command in [-1, 1] mapping to the hover tilt angle
	const float delta_angle = _tilts.config(tilt_index).max_angle - _tilts.config(tilt_index).min_angle;

	if (delta_angle <= FLT_EPSILON) {
		return 0.f;
	}

	return math::constrain(2.f * (hover_angle_rad - _tilts.config(tilt_index).min_angle) / delta_angle - 1.f, -1.f, 1.f);
}

float ActuatorEffectivenessIfodrone::hoverAngleRad() const
{
	return math::radians(_param_ifo_tilt_hover.get());
}

float ActuatorEffectivenessIfodrone::edfTrim() const
{
	return math::constrain(_param_ifo_edf_trim.get(), 0.f, 0.9f);
}

float ActuatorEffectivenessIfodrone::edfMin() const
{
	// Never above the idle trim: the trim is where an EDF rests without any lateral demand
	return math::constrain(_param_ifo_edf_min.get(), 0.f, edfTrim());
}

float ActuatorEffectivenessIfodrone::servoThrust(float edf_thrust, float edf_trim) const
{
	// Tilt torque per servo command grows with the EDF thrust. Credit only IFO_TILT_THR_W of the thrust above the
	// trim: the allocation then deflects the servo of a hard-working EDF further (1 = full credit, 0 = servo
	// deflection as if its EDF were at the trim). Below the trim the real, lower authority is kept.
	if (!(edf_thrust > edf_trim)) {
		return edf_thrust;
	}

	const float weight = math::constrain(_param_ifo_tilt_thr_w.get(), 0.f, 1.f);
	return edf_trim + weight * (edf_thrust - edf_trim);
}

void ActuatorEffectivenessIfodrone::limitEdfSlew(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
		const ActuatorVector &actuator_max, float dt)
{
	const int num_rotors = math::min(_mc_motors.geometry().num_rotors, MAX_ROTORS);
	const float slew_time = _param_ifo_edf_slew.get();
	const bool limit = (slew_time > FLT_EPSILON) && (dt > 0.f);
	const float max_step = limit ? dt / slew_time : 0.f;

	for (int i = 0; i < num_rotors && i < NUM_ACTUATORS; ++i) {
		if (!isSideEdf(i) || !PX4_ISFINITE(actuator_sp(i))) {
			continue;
		}

		// Full-range change takes at least IFO_EDF_SLEW seconds (current spikes heat the battery)
		if (limit && PX4_ISFINITE(_edf_prev[i])) {
			actuator_sp(i) = math::constrain(actuator_sp(i), _edf_prev[i] - max_step, _edf_prev[i] + max_step);
		}

		_edf_prev[i] = (actuator_min(i) < actuator_max(i))
			       ? math::constrain(actuator_sp(i), actuator_min(i), actuator_max(i)) : actuator_sp(i);
	}
}

bool ActuatorEffectivenessIfodrone::coaxEnabled() const
{
	return _param_ifo_coax_en.get();
}

bool ActuatorEffectivenessIfodrone::isSideEdf(int rotor_index) const
{
	return _mc_motors.geometry().rotors[rotor_index].tilt_index >= 0;
}

int ActuatorEffectivenessIfodrone::rotorForTilt(int tilt_index, int num_rotors) const
{
	for (int r = 0; r < num_rotors; ++r) {
		if (_mc_motors.geometry().rotors[r].tilt_index == tilt_index) {
			return r;
		}
	}

	return -1;
}

void ActuatorEffectivenessIfodrone::ensureLinPoint(int num_rotors)
{
	// Before the first allocation there is no setpoint: linearize around the hover
	// operating point (EDFs at trim, tilts at the hover angle).
	if (!_lin_point_valid) {
		_lin_point = hoverOperatingPoint(num_rotors);
		_lin_point_valid = true;
	}
}

int ActuatorEffectivenessIfodrone::boosterIndex(int num_rotors)
{
	const int32_t param = _param_ifo_bst_rotor.get();

	if (param < 0) {
		return -1;
	}

	// The booster must exist, must not be one of the coax motors and must not carry a tilt servo
	const bool valid = (num_rotors > COAX_BOTTOM + 1) && (param > COAX_BOTTOM) && (param < num_rotors)
			   && (_mc_motors.geometry().rotors[param].tilt_index < 0);

	if (!valid) {
		if (_booster_warned_param != param) {
			PX4_WARN("IFO_BST_ROTOR %" PRId32 " invalid (needs untilted rotor 2..%d), booster disabled",
				 param, num_rotors - 1);
			_booster_warned_param = param;
		}

		return -1;
	}

	return param;
}

bool
ActuatorEffectivenessIfodrone::getEffectivenessMatrix(Configuration &configuration,
		EffectivenessUpdateReason /*external_update*/)
{
	configuration.selected_matrix = 0;

	_mc_motors.enableYawByDifferentialThrust(true);
	_mc_motors.enablePropellerTorqueNonUpwards(false);

	const float hover_angle_rad = hoverAngleRad();
	const float edf_trim = edfTrim();
	const int num_rotors = _mc_motors.geometry().num_rotors;
	_first_tilt_idx = num_rotors;

	ensureLinPoint(num_rotors);

	// Rotate the side-EDF axes to the current tilt angles, then add the motor
	// columns (3D force + torque at the current operating point)
	_mc_motors.updateAxisFromTiltSetpoints(_tilts, _lin_point, _first_tilt_idx);
	const int motor_start_idx = configuration.num_actuators_matrix[configuration.selected_matrix];
	const bool motors_ok = _mc_motors.addActuators(configuration);

	// Vertical booster
	_booster_idx = motors_ok ? boosterIndex(num_rotors) : -1;
	_booster_thrust = false;
	_coax_removed[0].setZero();
	_coax_removed[1].setZero();

	if (_booster_idx >= 0) {
		auto &matrix = configuration.effectiveness_matrices[configuration.selected_matrix];
		const int col_boost = motor_start_idx + _booster_idx;

		if (_param_ifo_devel.get()) {
			// Developer mode: booster stays configured (motor test, actuator_test) but is never allocated,
			// Fz and yaw stay on the coax pair as without booster
			for (int axis = 0; axis < NUM_AXES; ++axis) {
				matrix(axis, col_boost) = 0.f;
			}

		} else {
			// Booster carries Fz: its physical column stays, so the pseudo-inverse allocates Fz to it.
			// Coax pair = yaw only: its force and the moment of that force about the CoM are removed from
			// the columns, only the rotor reaction torque (KM) stays. updateSetpoint() drives one coax motor
			// at a time and takes its real Fz off the booster; getUnallocatedControl() reports the removed
			// part as allocated.
			for (int c = 0; c < 2; ++c) {
				const int col = motor_start_idx + COAX_TOP + c;
				const Vector3f force(matrix(ControlAxis::THRUST_X, col), matrix(ControlAxis::THRUST_Y, col),
						     matrix(ControlAxis::THRUST_Z, col));
				const Vector3f force_torque = _mc_motors.geometry().rotors[COAX_TOP + c].position.cross(force);

				for (int k = 0; k < 3; ++k) {
					_coax_removed[c](k) = force_torque(k);
					_coax_removed[c](3 + k) = force(k);
				}

				for (int axis = 0; axis < NUM_AXES; ++axis) {
					matrix(axis, col) -= _coax_removed[c](axis);
				}

				_coax_fz[c] = force(2);
			}

			_booster_fz = matrix(ControlAxis::THRUST_Z, col_boost);
			_booster_thrust = true;
		}

		// Booster index is used as an actuator index in updateSetpoint()
		_booster_idx = col_boost;
	}

	// IFO_COAX_EN 0: coax pair completely off. No columns (the pseudo-inverse allocates neither yaw nor Fz to it,
	// yaw stays unallocated, which the rate controller sees as saturation) and both outputs stopped: the output
	// module drives the disarmed value, not just command 0.
	_stopped_motors_mask = 0;

	if (motors_ok && !coaxEnabled() && num_rotors > COAX_BOTTOM) {
		auto &matrix = configuration.effectiveness_matrices[configuration.selected_matrix];

		for (int c = 0; c < 2; ++c) {
			for (int axis = 0; axis < NUM_AXES; ++axis) {
				matrix(axis, motor_start_idx + COAX_TOP + c) = 0.f;
			}

			_coax_removed[c].setZero();
			_coax_fz[c] = 0.f;
		}

		_stopped_motors_mask = (1u << COAX_TOP) | (1u << COAX_BOTTOM);
	}

	// Side EDFs are unidirectional: trim is the shared idle baseline, allocation is differential around it
	for (int i = 0; i < num_rotors; ++i) {
		if (isSideEdf(i)) {
			configuration.trim[configuration.selected_matrix](i) = edf_trim;
		}
	}

	// Tilt servo columns: d(torque)/d(command) at the current operating point.
	// d(axis)/d(angle) = hinge x axis, so dF/ds = ct*m*(hinge x axis)*(max-min)/2, dtau/ds = r x dF/ds.
	// Force rows are intentionally ZERO: Fz demand must never be realized by collective tilt
	// (asymmetries torque the body to roll 180 deg); Fz belongs to the coax pair.
	float torque_ref = 0.f;   // |servo torque| at idle EDF thrust, roll/pitch row unit

	for (int i = 0; i < _tilts.count(); ++i) {
		// A servo column is always added (zero torque if no rotor maps to it) to keep actuator indexing
		const int rotor_idx = rotorForTilt(i, num_rotors);
		Vector3f dtorque{};
		_servo_rotor[i] = rotor_idx;
		_servo_rp_unit[i].setZero();
		_servo_thrust_lin[i] = 0.f;

		if (rotor_idx >= 0) {
			const auto &rotor = _mc_motors.geometry().rotors[rotor_idx];
			// Single source of hinge sign (gz ENU vs FRD): never hard-code it here
			const Vector3f hinge = ActuatorEffectivenessRotors::hingeAxisForBase(_mc_motors.baseAxis(rotor_idx));
			const float dangle_dcmd = (_tilts.config(i).max_angle - _tilts.config(i).min_angle) / 2.f;
			// _lin_point is clipped to [0, 1], so the scale stays within [1, 1/edf_trim] times its trim value;
			// only IFO_TILT_THR_W of the thrust above the trim is credited (servoThrust())
			const float edf_thrust = servoThrust(math::max(_lin_point(rotor_idx), edf_trim), edf_trim);

			const Vector3f dthrust_unit = hinge.cross(rotor.axis) * (rotor.thrust_coef * dangle_dcmd);
			const Vector3f dtorque_unit = rotor.position.cross(dthrust_unit);
			dtorque = dtorque_unit * edf_thrust;
			_servo_rp_unit[i] = Vector2f(dtorque_unit(0), dtorque_unit(1));
			_servo_thrust_lin[i] = edf_thrust;

			// Floored: with IFO_EDF_TRIM = 0 the reference would vanish and roll/pitch get zeroed (see below)
			torque_ref = math::max(torque_ref,
					       rotor.position.norm() * rotor.thrust_coef * math::max(edf_trim, EDF_TRIM_REF_MIN)
					       * fabsf(dangle_dcmd));
		}

		const int actuator_idx = configuration.addActuator(ActuatorType::SERVOS, dtorque, Vector3f{});

		if (actuator_idx >= 0) {
			// Allocation zero = hover tilt angle
			configuration.trim[configuration.selected_matrix](actuator_idx) = tiltTrim(i, hover_angle_rad);
		}
	}

	// Rescale roll/pitch rows to normalized units by torque_ref, FIXED at the trim operating point (keeps
	// the live EDF-thrust scaling of servo columns). In physical CT units entries (~0.007) fall below the
	// ControlAllocator weak-row threshold (0.05) and roll/pitch would be zeroed (frozen servos, drift).
	auto &matrix = configuration.effectiveness_matrices[configuration.selected_matrix];

	if (torque_ref > FLT_EPSILON) {
		matrix.row(ControlAxis::ROLL) /= torque_ref;
		matrix.row(ControlAxis::PITCH) /= torque_ref;

		for (int i = 0; i < _tilts.count(); ++i) {
			_servo_rp_unit[i] /= torque_ref;
		}

		for (int c = 0; c < 2; ++c) {
			_coax_removed[c](ControlAxis::ROLL) /= torque_ref;
			_coax_removed[c](ControlAxis::PITCH) /= torque_ref;
		}
	}

	// Coax/booster columns as allocated (after the roll/pitch row rescale), for updateSetpoint() and the status
	for (int axis = 0; axis < NUM_AXES; ++axis) {
		_coax_kept[0](axis) = matrix(axis, motor_start_idx + COAX_TOP);
		_coax_kept[1](axis) = matrix(axis, motor_start_idx + COAX_BOTTOM);

		if (_booster_thrust) {
			_booster_col(axis) = matrix(axis, _booster_idx);
		}
	}

	// Yaw entries of the (yaw-only) coax columns: the yaw torque the pseudo-inverse put on the pair
	_coax_yaw[0] = _coax_kept[0](ControlAxis::YAW);
	_coax_yaw[1] = _coax_kept[1](ControlAxis::YAW);

	// Cache side-EDF roll/pitch columns and opposing pairs for updateSetpoint(). Pairs are found from
	// the untilted base axes, so they do not depend on the current operating point.
	for (int i = 0; i < MAX_ROTORS; ++i) {
		_edf_pair[i] = -1;
		_edf_rp[i].setZero();
	}

	for (int i = 0; i < num_rotors && i < MAX_ROTORS; ++i) {
		if (!isSideEdf(i)) {
			continue;
		}

		_edf_rp[i] = Vector2f(matrix(ControlAxis::ROLL, motor_start_idx + i), matrix(ControlAxis::PITCH, motor_start_idx + i));

		for (int j = 0; j < num_rotors && j < MAX_ROTORS; ++j) {
			if (j != i && isSideEdf(j) && (_mc_motors.baseAxis(i).dot(_mc_motors.baseAxis(j)) < -0.9f)) {
				_edf_pair[i] = j;
				break;
			}
		}
	}

	return motors_ok;
}

void ActuatorEffectivenessIfodrone::updateSetpoint(const matrix::Vector<float, NUM_AXES> &/*control_sp*/,
		int /*matrix_index*/, ActuatorVector &actuator_sp,
		const ActuatorVector &actuator_min, const ActuatorVector &actuator_max)
{
	const float hover_angle_rad = hoverAngleRad();
	const float edf_trim = edfTrim();
	const float edf_gain = math::constrain(_param_ifo_edf_gain.get(), 0.f, 1.f);
	const float tilt_gain = math::constrain(_param_ifo_tilt_gain.get(), 0.f, 1.f);
	const int num_rotors = _mc_motors.geometry().num_rotors;

	// Time since the previous allocation (0 on the first one), shared by the EDF slew limit and the lin-point filter
	const hrt_abstime now = hrt_absolute_time();
	const float dt = (_lin_point_last_update != 0)
			 ? math::constrain((now - _lin_point_last_update) * 1e-6f, 0.0002f, 0.02f) : 0.f;

	// Reduce side-EDF authority around the shared idle trim (fixed coax motors untouched)
	for (int i = 0; i < num_rotors; ++i) {
		if (isSideEdf(i)) {
			actuator_sp(i) = edf_trim + edf_gain * (actuator_sp(i) - edf_trim);
		}
	}

	if (_param_ifo_ca_pair.get()) {
		// The pseudo-inverse splits a lateral force symmetrically around the EDF trim, so a small force
		// can drive one EDF of the pair to 0: its servo then has no torque authority although the
		// matrix assumes it does, and the clipped differential also takes the EDF pitch/roll lever
		// torque with it. Fix the EDF pair first, rate-limit the EDFs, then re-solve the servos with the
		// EDF thrust actually commanded: the servos make up the torque a slewing EDF does not deliver yet.
		const ActuatorVector edf_sp_allocated = actuator_sp;
		desaturateEdfPairs(actuator_sp, actuator_min, actuator_max, edfMin());
		limitEdfSlew(actuator_sp, actuator_min, actuator_max, dt);
		redistributeServoTorque(edf_sp_allocated, actuator_sp, actuator_min, actuator_max, hover_angle_rad);

	} else {
		limitEdfSlew(actuator_sp, actuator_min, actuator_max, dt);
	}

	// Reduce servo authority around the hover angle so gain changes never move the neutral tilt
	for (int i = 0; i < _tilts.count(); ++i) {
		const int actuator_idx = _first_tilt_idx + i;
		const float trim = tiltTrim(i, hover_angle_rad);
		actuator_sp(actuator_idx) = trim + tilt_gain * (actuator_sp(actuator_idx) - trim);
	}

	_coax_unmodelled.setZero();

	if (_booster_idx >= 0 && _booster_idx < NUM_ACTUATORS) {
		if (_booster_thrust) {
			allocateBoosterAndYawCoax(actuator_sp, actuator_min, actuator_max);

		} else {
			desaturateCoaxIdleBooster(actuator_sp, actuator_min, actuator_max);
		}
	}

	// Coax disabled: stopped at the output anyway (getStoppedMotors()), keep the setpoint and the status consistent
	if (_stopped_motors_mask != 0) {
		actuator_sp(COAX_TOP) = 0.f;
		actuator_sp(COAX_BOTTOM) = 0.f;
	}

	// Next cycle's matrix is linearized around the command actually driven (after gains, clipped to the
	// actuator range), low-pass filtered with IFO_CA_LIN_TAU
	const float tau = math::max(_param_ifo_ca_lin_tau.get(), 0.f);
	float alpha = 1.f;

	if (dt > 0.f && tau > FLT_EPSILON) {
		alpha = dt / (tau + dt);
	}

	_lin_point_last_update = now;

	ensureLinPoint(num_rotors);

	const int num_actuators = _first_tilt_idx + _tilts.count();

	for (int i = 0; i < num_actuators && i < NUM_ACTUATORS; ++i) {
		const float sp = actuator_sp(i);

		// A non-finite setpoint must not poison the operating point for good
		if (!PX4_ISFINITE(sp)) {
			continue;
		}

		const float sp_clipped = (actuator_min(i) < actuator_max(i)) ? math::constrain(sp, actuator_min(i), actuator_max(i)) : sp;
		_lin_point(i) += alpha * (sp_clipped - _lin_point(i));
	}
}

float ActuatorEffectivenessIfodrone::thrustFromCommand(float u, float factor)
{
	return (1.f - factor) * u + factor * u * fabsf(u);
}

float ActuatorEffectivenessIfodrone::commandFromThrust(float t, float factor)
{
	if (factor < 1e-3f) {
		return t;
	}

	// Inverse of t = (1 - f) * u + f * u^2 for t >= 0 (as the THR_MDL_FAC mapping in the output module)
	const float t_pos = math::max(t, 0.f);
	const float a = 1.f - factor;
	return (-a + sqrtf(a * a + 4.f * factor * t_pos)) / (2.f * factor);
}

void ActuatorEffectivenessIfodrone::allocateBoosterAndYawCoax(ActuatorVector &actuator_sp,
		const ActuatorVector &actuator_min, const ActuatorVector &actuator_max)
{
	// The coax and booster columns are linear in THRUST (CT * t). With a thrust model (IFO_CX_TMF,
	// IFO_BST_TMF) the pseudo-inverse result is a thrust fraction t, converted to the command u at the end.
	// Thrust ~ omega^2: a linear model overestimates the coax Fz at low command and underestimates the
	// booster slope around hover, so the yaw compensation would take too much Fz off the booster.
	const float f_cx = math::constrain(_param_ifo_cx_tmf.get(), 0.f, 1.f);
	const float f_bst = math::constrain(_param_ifo_bst_tmf.get(), 0.f, 1.f);

	auto finite = [&](int i) { return PX4_ISFINITE(actuator_sp(i)) ? actuator_sp(i) : 0.f; };
	auto t_min = [&](int i, float f) { return thrustFromCommand(actuator_min(i), f); };
	auto t_max = [&](int i, float f) { return thrustFromCommand(actuator_max(i), f); };

	// Yaw torque the pseudo-inverse put on the pair (it splits it symmetrically, top = -bottom)
	const float yaw = _coax_yaw[0] * finite(COAX_TOP) + _coax_yaw[1] * finite(COAX_BOTTOM);

	// One motor at a time: the one whose reaction torque has the sign of the demand, the other one off
	int active = -1;

	if (yaw * _coax_yaw[0] > 0.f) {
		active = 0;

	} else if (yaw * _coax_yaw[1] > 0.f) {
		active = 1;
	}

	const bool booster_range = actuator_min(_booster_idx) < actuator_max(_booster_idx);
	const float tb_lo = booster_range ? t_min(_booster_idx, f_bst) : -INFINITY;
	const float tb_hi = booster_range ? t_max(_booster_idx, f_bst) : INFINITY;
	const float tb_alloc = finite(_booster_idx);
	float tb = tb_alloc;
	float tc = 0.f;

	if (active >= 0) {
		const int idx = COAX_TOP + active;
		tc = yaw / _coax_yaw[active];
		float tc_max = t_max(idx, f_cx);

		// The coax motor also lifts: in booster thrust units its Fz is ratio * tc (both push up)
		const float ratio = (_coax_fz[active] * _booster_fz > 0.f) ? _coax_fz[active] / _booster_fz : 0.f;

		if (ratio > FLT_EPSILON) {
			// Thrust priority: yaw never adds Fz beyond the demand, i.e. never pushes the booster below
			// its minimum (low thrust demand = little yaw authority, as a multicopter without airmode)
			tc_max = math::min(tc_max, (tb_alloc - tb_lo) / ratio);
		}

		tc = math::max(math::min(tc, tc_max), 0.f);
		tb = tb_alloc - ratio * tc;
	}

	tb = math::constrain(tb, tb_lo, tb_hi);

	const float uc = commandFromThrust(tc, f_cx);
	const float ub = commandFromThrust(tb, f_bst);
	const float off_top = (actuator_min(COAX_TOP) < actuator_max(COAX_TOP)) ? math::constrain(0.f, actuator_min(COAX_TOP),
			      actuator_max(COAX_TOP)) : 0.f;
	const float off_bottom = (actuator_min(COAX_BOTTOM) < actuator_max(COAX_BOTTOM)) ? math::constrain(0.f,
				 actuator_min(COAX_BOTTOM), actuator_max(COAX_BOTTOM)) : 0.f;

	actuator_sp(COAX_TOP) = (active == 0) ? uc : off_top;
	actuator_sp(COAX_BOTTOM) = (active == 1) ? uc : off_bottom;
	actuator_sp(_booster_idx) = booster_range ? math::constrain(ub, actuator_min(_booster_idx),
				    actuator_max(_booster_idx)) : ub;

	// Allocator status uses B * u: the thrust really produced is (full coax column) * tc and booster column * tb
	_coax_unmodelled = _booster_col * (tb - actuator_sp(_booster_idx));

	if (active >= 0) {
		_coax_unmodelled += (_coax_kept[active] + _coax_removed[active]) * tc - _coax_kept[active] * uc;
	}
}

void ActuatorEffectivenessIfodrone::desaturateCoaxIdleBooster(ActuatorVector &actuator_sp,
		const ActuatorVector &actuator_min, const ActuatorVector &actuator_max) const
{
	auto finite = [&](int i) { return PX4_ISFINITE(actuator_sp(i)) ? actuator_sp(i) : 0.f; };
	auto clipped = [&](int i, float sp) {
		return (actuator_min(i) < actuator_max(i)) ? math::constrain(sp, actuator_min(i), actuator_max(i)) : sp;
	};

	// Thrust priority: keep the coax mean (Fz), limit the differential (yaw) to what fits around it.
	// Clipping each motor separately would shift the mean, i.e. turn yaw into Fz.
	const float coax_min = math::max(actuator_min(COAX_TOP), actuator_min(COAX_BOTTOM));
	const float coax_max = math::min(actuator_max(COAX_TOP), actuator_max(COAX_BOTTOM));
	float coax_mean = 0.5f * (finite(COAX_TOP) + finite(COAX_BOTTOM));
	float coax_diff = 0.5f * (finite(COAX_TOP) - finite(COAX_BOTTOM));

	if (coax_min < coax_max) {
		coax_mean = math::constrain(coax_mean, coax_min, coax_max);
		const float diff_max = math::min(coax_mean - coax_min, coax_max - coax_mean);
		coax_diff = math::constrain(coax_diff, -diff_max, diff_max);
	}

	actuator_sp(COAX_TOP) = coax_mean + coax_diff;
	actuator_sp(COAX_BOTTOM) = coax_mean - coax_diff;
	actuator_sp(_booster_idx) = clipped(_booster_idx, 0.f);
}

void ActuatorEffectivenessIfodrone::getUnallocatedControl(int matrix_index, control_allocator_status_s &status)
{
	if (matrix_index != 0) {
		return;
	}

	for (int k = 0; k < 3; ++k) {
		status.unallocated_torque[k] -= _coax_unmodelled(k);
		status.unallocated_thrust[k] -= _coax_unmodelled(3 + k);
	}
}

void ActuatorEffectivenessIfodrone::desaturateEdfPairs(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
		const ActuatorVector &actuator_max, float edf_min) const
{
	const int num_rotors = math::min(_mc_motors.geometry().num_rotors, MAX_ROTORS);

	for (int i = 0; i < num_rotors; ++i) {
		const int j = _edf_pair[i];

		// Each pair once; rotor index == actuator index (motors are the first actuators)
		if (j <= i || j >= NUM_ACTUATORS) {
			continue;
		}

		const float lo = math::max(edf_min, math::max(actuator_min(i), actuator_min(j)));
		const float hi = math::min(actuator_max(i), actuator_max(j));

		if (!(hi > lo)) {
			continue;
		}

		const float a = PX4_ISFINITE(actuator_sp(i)) ? actuator_sp(i) : lo;
		const float b = PX4_ISFINITE(actuator_sp(j)) ? actuator_sp(j) : lo;

		// The differential is the lateral force (and the PZ lever torque): keep it, limited to what the
		// pair can produce with both EDFs at or above IFO_EDF_MIN. The common mode cancels out, so it is
		// free to move: shift it so the low EDF stays at the minimum (servo authority on both sides).
		const float d = math::constrain(a - b, lo - hi, hi - lo);
		const float half_abs_d = 0.5f * fabsf(d);
		const float m = math::constrain(0.5f * (a + b), lo + half_abs_d, hi - half_abs_d);

		actuator_sp(i) = m + 0.5f * d;
		actuator_sp(j) = m - 0.5f * d;
	}
}

void ActuatorEffectivenessIfodrone::redistributeServoTorque(const ActuatorVector &edf_sp_allocated,
		ActuatorVector &actuator_sp, const ActuatorVector &actuator_min, const ActuatorVector &actuator_max,
		float hover_angle_rad) const
{
	const int num_rotors = math::min(_mc_motors.geometry().num_rotors, MAX_ROTORS);
	const int num_tilts = math::min(_tilts.count(), MAX_TILTS);

	auto finite = [](float v, float fallback) { return PX4_ISFINITE(v) ? v : fallback; };

	// Roll/pitch torque the allocation intended from the servos (with the matrix' EDF thrust), plus the
	// EDF torque lost or gained by the pair desaturation, which the servos have to make up for
	Vector2f torque{};
	float trim[MAX_TILTS] {};

	for (int i = 0; i < num_tilts; ++i) {
		const int col = _first_tilt_idx + i;

		if (col >= NUM_ACTUATORS) {
			return;
		}

		trim[i] = tiltTrim(i, hover_angle_rad);
		torque += _servo_rp_unit[i] * (_servo_thrust_lin[i] * (finite(actuator_sp(col), trim[i]) - trim[i]));
	}

	for (int r = 0; r < num_rotors; ++r) {
		if (isSideEdf(r)) {
			torque += _edf_rp[r] * (finite(edf_sp_allocated(r), actuator_sp(r)) - finite(actuator_sp(r), 0.f));
		}
	}

	// Servo columns at the commanded EDF thrust; a servo on an EDF without thrust has no authority
	Vector2f g[MAX_TILTS] {};
	float delta[MAX_TILTS] {};
	float delta_min[MAX_TILTS] {};
	float delta_max[MAX_TILTS] {};
	bool active[MAX_TILTS] {};
	bool any_free = false;
	bool enabled[MAX_TILTS] {};

	for (int i = 0; i < num_tilts; ++i) {
		const int col = _first_tilt_idx + i;
		const int r = _servo_rotor[i];
		const float thrust = (r >= 0 && r < num_rotors)
				     ? servoThrust(math::max(finite(actuator_sp(r), 0.f), 0.f), edfTrim()) : 0.f;
		g[i] = _servo_rp_unit[i] * thrust;
		delta_min[i] = actuator_min(col) - trim[i];
		delta_max[i] = actuator_max(col) - trim[i];
		enabled[i] = actuator_min(col) < actuator_max(col);
		active[i] = enabled[i] && (g[i].norm_squared() > 1e-12f);
		any_free = any_free || active[i];
	}

	if (!any_free) {
		return;
	}

	// Minimum-norm solution of G * delta = torque; a servo that hits its limit is fixed there and the
	// rest of the torque is re-solved with the remaining servos (it does not just get clipped away)
	for (int iter = 0; iter < num_tilts; ++iter) {
		Vector2f remaining = torque;
		matrix::SquareMatrix<float, 2> gram{};

		for (int i = 0; i < num_tilts; ++i) {
			if (active[i]) {
				gram(0, 0) += g[i](0) * g[i](0);
				gram(0, 1) += g[i](0) * g[i](1);
				gram(1, 1) += g[i](1) * g[i](1);

			} else {
				remaining -= g[i] * delta[i];
			}
		}

		gram(1, 0) = gram(0, 1);

		// Regularized per axis: an axis without any servo authority left stays unallocated instead of
		// blowing up (lambda grows only along a direction no servo column has a component in)
		gram(0, 0) += 1e-5f * gram(0, 0) + 1e-9f;
		gram(1, 1) += 1e-5f * gram(1, 1) + 1e-9f;
		const float det = gram(0, 0) * gram(1, 1) - gram(0, 1) * gram(1, 0);
		const Vector2f lambda((gram(1, 1) * remaining(0) - gram(0, 1) * remaining(1)) / det,
				      (gram(0, 0) * remaining(1) - gram(1, 0) * remaining(0)) / det);

		int worst = -1;
		float worst_excess = 0.f;

		for (int i = 0; i < num_tilts; ++i) {
			if (!active[i]) {
				continue;
			}

			delta[i] = g[i].dot(lambda);
			const float excess = math::max(delta[i] - delta_max[i], delta_min[i] - delta[i]);

			if (excess > worst_excess) {
				worst_excess = excess;
				worst = i;
			}
		}

		if (worst < 0) {
			break;
		}

		delta[worst] = math::constrain(delta[worst], delta_min[worst], delta_max[worst]);
		active[worst] = false;

		bool still_free = false;

		for (int i = 0; i < num_tilts; ++i) {
			still_free = still_free || active[i];
		}

		if (!still_free) {
			break;
		}
	}

	for (int i = 0; i < num_tilts; ++i) {
		if (enabled[i]) {
			actuator_sp(_first_tilt_idx + i) = trim[i] + math::constrain(delta[i], delta_min[i], delta_max[i]);
		}
	}
}

ActuatorEffectiveness::ActuatorVector ActuatorEffectivenessIfodrone::hoverOperatingPoint(int num_rotors) const
{
	const float hover_angle_rad = hoverAngleRad();
	const float edf_trim = edfTrim();
	ActuatorVector point{};

	for (int i = 0; i < num_rotors && i < NUM_ACTUATORS; ++i) {
		if (isSideEdf(i)) {
			point(i) = edf_trim;
		}
	}

	for (int i = 0; i < _tilts.count(); ++i) {
		const int idx = num_rotors + i;

		if (idx < NUM_ACTUATORS) {
			point(idx) = tiltTrim(i, hover_angle_rad);
		}
	}

	return point;
}
