/**
 * @file ActuatorEffectivenessIfodrone.cpp
 *
 * IFODRONE control allocator effectiveness: fixed block-diagonal matrix (see the header).
 *
 *   coax 0/1     : yaw row only (rotor reaction torque, KM); their Fz is handled in updateSetpoint()
 *   side EDFs    : Fx/Fy rows only (horizontal axes, no tilt rotation, lever torques not allocated)
 *   booster      : Fz row only
 *   tilt servos  : roll/pitch rows only, unit length 2/n (n servos): torque 1 along an axis = command 1
 *                  on both servos of that axis. Sign from the hinge geometry (hingeAxisForBase).
 *
 * Effects deliberately not modelled (disturbances for the integrators): tilt reduces the lateral force
 * by cos(delta) and adds a vertical one (F1 - F2) * sin(delta); the side EDF force acts on the PZ lever.
 */

#include "ActuatorEffectivenessIfodrone.hpp"

#include <px4_platform_common/log.h>
#include <lib/mathlib/mathlib.h>

using namespace matrix;

ActuatorEffectivenessIfodrone::ActuatorEffectivenessIfodrone(ModuleParams *parent)
	: ModuleParams(parent),
	  _mc_motors(this, ActuatorEffectivenessRotors::AxisConfiguration::Configurable, true),
	  _tilts(this)
{
}

Vector3f ActuatorEffectivenessIfodrone::hingeAxisForBase(const Vector3f &base_axis)
{
	// SDF joint axes in gz ENU, converted to FRD (y flips):
	//   base +X → SDF hinge [0,1,0]  (ENU) → FRD (0,-1,0)   (front, motor_2_joint)
	//   base +Y → SDF hinge [1,0,0]  (ENU) → FRD (1,0,0)    (right, motor_3_joint)
	//   base -X → SDF hinge [0,-1,0] (ENU) → FRD (0,1,0)    (back,  motor_4_joint)
	//   base -Y → SDF hinge [-1,0,0] (ENU) → FRD (-1,0,0)   (left,  motor_5_joint)
	if (fabsf(base_axis(0)) >= fabsf(base_axis(1))) {
		return Vector3f(0.f, (base_axis(0) >= 0.f) ? -1.f : 1.f, 0.f);
	}

	return Vector3f((base_axis(1) >= 0.f) ? 1.f : -1.f, 0.f, 0.f);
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

float ActuatorEffectivenessIfodrone::edfCmMax() const
{
	// Never below the trim: IFO_EDF_CM_MAX <= IFO_EDF_TRIM disables the attitude boost
	return math::constrain(_param_ifo_edf_cm_max.get(), edfTrim(), 1.f);
}

float ActuatorEffectivenessIfodrone::edfCmTh() const
{
	return math::constrain(_param_ifo_edf_cm_th.get(), 0.1f, 1.f);
}

bool
ActuatorEffectivenessIfodrone::getEffectivenessMatrix(Configuration &configuration,
		EffectivenessUpdateReason /*external_update*/)
{
	configuration.selected_matrix = 0;

	_mc_motors.enableYawByDifferentialThrust(true);
	_mc_motors.enablePropellerTorqueNonUpwards(false);

	const auto &geometry = _mc_motors.geometry();
	const int num_rotors = math::min(geometry.num_rotors, MAX_ROTORS);
	const int first_motor = configuration.num_actuators_matrix[configuration.selected_matrix];

	if (!_mc_motors.addActuators(configuration)) {
		return false;
	}

	auto &matrix = configuration.effectiveness_matrices[configuration.selected_matrix];
	auto &trim = configuration.trim[configuration.selected_matrix];

	auto zeroRows = [&matrix](int col, int first_axis, int last_axis) {
		for (int axis = first_axis; axis <= last_axis; ++axis) {
			matrix(axis, col) = 0.f;
		}
	};

	// Side EDFs: lateral force only, idle at the trim (unidirectional, pairs allocated differentially).
	// Booster: the first untilted rotor after the coax pair, Fz only.
	_booster_idx = -1;

	for (int i = COAX_BOTTOM + 1; i < num_rotors; ++i) {
		const int col = first_motor + i;

		if (isSideEdf(i)) {
			zeroRows(col, ControlAxis::ROLL, ControlAxis::YAW);
			trim(col) = edfTrim();

		} else if (_booster_idx < 0) {
			zeroRows(col, ControlAxis::ROLL, ControlAxis::THRUST_Y);
			_booster_idx = col;
		}
	}

	if (_booster_idx < 0 && !_booster_warned) {
		PX4_WARN("IfoDrone: no booster rotor (untilted CA_ROTOR2+), Fz and yaw on the coax pair");
		_booster_warned = true;
	}

	// Coax pair = yaw only (with booster): the force and its moment are removed, the reaction torque (KM)
	// stays. IFO_COAX_EN 0: no coax columns at all and both motors stopped (no yaw control).
	_stopped_motors_mask = 0;

	for (int c = 0; c < 2; ++c) {
		const int col = first_motor + COAX_TOP + c;
		_coax_removed[c].setZero();
		_coax_fz[c] = 0.f;

		if (num_rotors <= COAX_TOP + c) {
			continue;
		}

		if (!_param_ifo_coax_en.get()) {
			zeroRows(col, ControlAxis::ROLL, ControlAxis::THRUST_Z);
			_stopped_motors_mask |= 1u << (COAX_TOP + c);

		} else if (_booster_idx >= 0) {
			const Vector3f force(matrix(ControlAxis::THRUST_X, col), matrix(ControlAxis::THRUST_Y, col),
					     matrix(ControlAxis::THRUST_Z, col));
			const Vector3f force_torque = geometry.rotors[COAX_TOP + c].position.cross(force);

			for (int k = 0; k < 3; ++k) {
				_coax_removed[c](k) = force_torque(k);
				_coax_removed[c](3 + k) = force(k);
			}

			for (int axis = 0; axis < NUM_AXES; ++axis) {
				matrix(axis, col) -= _coax_removed[c](axis);
			}

			_coax_fz[c] = force(2);
		}

		for (int axis = 0; axis < NUM_AXES; ++axis) {
			_coax_kept[c](axis) = matrix(axis, col);
		}

		_coax_yaw[c] = _coax_kept[c](ControlAxis::YAW);
	}

	if (_booster_idx >= 0) {
		for (int axis = 0; axis < NUM_AXES; ++axis) {
			_booster_col(axis) = matrix(axis, _booster_idx);
		}

		_booster_fz = _booster_col(ControlAxis::THRUST_Z);
	}

	// Tilt servos: direction of the torque a positive command produces (thrust axis tilted about the hinge,
	// d(axis)/d(angle) = hinge x axis, torque = r x d(force)), normalized so that the pseudo-inverse turns a
	// unit torque along an axis into a full command on the servos of that axis. Every servo gets a column
	// (zero if no rotor carries it) to keep the actuator indexing.
	int servo_rotor[ActuatorEffectivenessTilts::MAX_COUNT];
	int num_active_servos = 0;

	for (int s = 0; s < _tilts.count(); ++s) {
		servo_rotor[s] = -1;

		for (int r = 0; r < num_rotors; ++r) {
			if (geometry.rotors[r].tilt_index == s) {
				servo_rotor[s] = r;
				++num_active_servos;
				break;
			}
		}
	}

	for (int i = 0; i < MAX_ROTORS; ++i) {
		_edf_pair_axis[i] = -1;
	}

	for (int s = 0; s < _tilts.count(); ++s) {
		Vector3f torque{};
		const int r = servo_rotor[s];

		if (r >= 0) {
			const Vector3f &axis = geometry.rotors[r].axis;
			const Vector3f hinge = hingeAxisForBase(axis);
			torque = geometry.rotors[r].position.cross(hinge.cross(axis));
			torque(2) = 0.f;

			if (torque.norm() > FLT_EPSILON) {
				_edf_pair_axis[r] = (fabsf(torque(0)) >= fabsf(torque(1))) ? ControlAxis::ROLL : ControlAxis::PITCH;
			}

			if (torque.norm() > FLT_EPSILON) {
				torque *= 2.f / (num_active_servos * torque.norm());
			}
		}

		configuration.addActuator(ActuatorType::SERVOS, torque, Vector3f{});
	}

	// Opposing side-EDF pairs (anti-parallel axes) for the pair desaturation
	for (int i = 0; i < MAX_ROTORS; ++i) {
		_edf_pair[i] = -1;

		if (i >= num_rotors || !isSideEdf(i)) {
			continue;
		}

		for (int j = 0; j < num_rotors; ++j) {
			if (j != i && isSideEdf(j) && geometry.rotors[i].axis.dot(geometry.rotors[j].axis) < -0.9f) {
				_edf_pair[i] = j;
				break;
			}
		}
	}

	return true;
}

void ActuatorEffectivenessIfodrone::updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp,
		int /*matrix_index*/, ActuatorVector &actuator_sp,
		const ActuatorVector &actuator_min, const ActuatorVector &actuator_max)
{
	desaturateEdfPairs(control_sp, actuator_sp, actuator_min, actuator_max);

	_coax_unmodelled.setZero();

	if (_booster_idx >= 0 && _booster_idx < NUM_ACTUATORS) {
		allocateBoosterAndYawCoax(actuator_sp, actuator_min, actuator_max);
	}

	// Coax disabled: stopped at the output anyway (getStoppedMotors()), keep the setpoint and status consistent
	if (_stopped_motors_mask != 0) {
		actuator_sp(COAX_TOP) = 0.f;
		actuator_sp(COAX_BOTTOM) = 0.f;
	}
}

void ActuatorEffectivenessIfodrone::desaturateEdfPairs(const matrix::Vector<float, NUM_AXES> &control_sp,
		ActuatorVector &actuator_sp, const ActuatorVector &actuator_min, const ActuatorVector &actuator_max)
{
	const float edf_min = edfMin();
	const float trim = edfTrim();
	const float cm_max = edfCmMax();
	const float cm_th = edfCmTh();
	_edf_cm_torque.setZero();

	for (int i = 0; i < MAX_ROTORS && i < NUM_ACTUATORS; ++i) {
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

		// Attitude boost: torque 1 = full servo angle at the trim thrust (torque ~ sin(tilt) * pair sum, linear
		// thrust model as CA_ROTORn_CT). From IFO_EDF_CM_TH of the servo range on, the common thrust rises to
		// trim * |torque| / IFO_EDF_CM_TH, both EDFs equally (no net lateral force), so the thrust (slewed) has
		// started before the servos (instant) run out. Between the threshold and the full angle the pair gives up
		// to 1 / IFO_EDF_CM_TH times the demanded torque.
		const int axis = _edf_pair_axis[i];
		const float demand = (axis >= 0 && PX4_ISFINITE(control_sp(axis))) ? fabsf(control_sp(axis)) : 0.f;
		const float m_att = math::min(trim * math::max(demand / cm_th, 1.f), math::min(cm_max, hi));

		float d = math::constrain(a - b, lo - hi, hi - lo);
		float m;

		if (m_att > trim + 1e-4f) {
			// Attitude priority: common thrust at least m_att, the lateral differential fits around it
			m = math::min(math::max(m_att, 0.5f * (a + b)), hi);
			const float d_max = 2.f * math::max(math::min(hi - m, m - lo), 0.f);
			d = math::constrain(d, -d_max, d_max);

			if (trim > FLT_EPSILON) {
				// Torque produced beyond the clipped servo command, never more than the demand: an excess must not
				// be reported as saturation in the opposite direction (rate controller anti-windup)
				const float servo = math::min(demand, 1.f);
				const float produced = math::min(servo * m / trim, demand);
				_edf_cm_torque(axis) = matrix::sign(control_sp(axis)) * (produced - servo);
			}

		} else {
			// The differential is the lateral force: keep it, limited to what the pair can produce with both
			// EDFs at or above IFO_EDF_MIN. The common mode (sum = servo authority) is shifted only as far as
			// needed to keep the low EDF at the minimum.
			const float half_abs_d = 0.5f * fabsf(d);
			m = math::constrain(0.5f * (a + b), lo + half_abs_d, hi - half_abs_d);
		}

		actuator_sp(i) = m + 0.5f * d;
		actuator_sp(j) = m - 0.5f * d;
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

	auto off = [&](int i) {
		return (actuator_min(i) < actuator_max(i)) ? math::constrain(0.f, actuator_min(i), actuator_max(i)) : 0.f;
	};

	actuator_sp(COAX_TOP) = (active == 0) ? uc : off(COAX_TOP);
	actuator_sp(COAX_BOTTOM) = (active == 1) ? uc : off(COAX_BOTTOM);
	actuator_sp(_booster_idx) = booster_range ? math::constrain(ub, actuator_min(_booster_idx),
				    actuator_max(_booster_idx)) : ub;

	// Allocator status uses B * u: the thrust really produced is (full coax column) * tc and booster column * tb
	_coax_unmodelled = _booster_col * (tb - actuator_sp(_booster_idx));

	if (active >= 0) {
		_coax_unmodelled += (_coax_kept[active] + _coax_removed[active]) * tc - _coax_kept[active] * uc;
	}
}

void ActuatorEffectivenessIfodrone::getUnallocatedControl(int matrix_index, control_allocator_status_s &status)
{
	if (matrix_index != 0) {
		return;
	}

	for (int k = 0; k < 3; ++k) {
		// Torque from the raised pair thrust (servos saturated) is produced, not unallocated
		status.unallocated_torque[k] -= _coax_unmodelled(k) + _edf_cm_torque(k);
		status.unallocated_thrust[k] -= _coax_unmodelled(3 + k);
	}
}
