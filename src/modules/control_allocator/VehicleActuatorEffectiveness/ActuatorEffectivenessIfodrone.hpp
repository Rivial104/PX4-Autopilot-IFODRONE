/**
 * @file ActuatorEffectivenessIfodrone.hpp
 *
 * Actuator effectiveness for IfoDrone: a fixed, block-diagonal matrix, so the pseudo-inverse splits
 * into four independent channels (a direct mixer):
 *
 *   roll, pitch : tilt servos 0-3 (front, right, back, left), opposing servos symmetrically.
 *                 Torque setpoint 1 = full servo angle (CA_SV_TLn_MAXA) on the servos of that axis,
 *                 independent of the EDF thrust: the servo deflection follows the attitude controller
 *                 directly (P attitude -> P rate = PD on the attitude error).
 *   Fx, Fy      : side EDFs (motors 2-5), differential in each opposing pair around IFO_EDF_TRIM,
 *                 neither EDF below IFO_EDF_MIN (the servo on it keeps its authority).
 *   attitude    : when the roll/pitch torque demand exceeds IFO_EDF_CM_TH of the full servo angle, the
 *                 common thrust of the pair on that axis rises above the trim (up to IFO_EDF_CM_MAX), both
 *                 EDFs by the same amount: torque ~ sin(tilt) * sum, the lateral components still cancel.
 *                 Attitude has priority over the lateral force of that pair.
 *   Fz          : vertical booster (first untilted rotor after the coax pair, CA_ROTOR6).
 *   yaw         : coax pair (motors 0-1), one motor at a time, its Fz taken off the booster.
 *
 * Why the decoupling holds: for an opposing pair tilted by delta, roll/pitch torque ~ r * sin(delta) *
 * (F1 + F2) (sum) and the lateral force ~ (F2 - F1) * cos(delta) (difference).
 */

#pragma once

#include "control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp"
#include "ActuatorEffectivenessRotors.hpp"
#include "ActuatorEffectivenessTilts.hpp"

class ActuatorEffectivenessIfodrone : public ModuleParams, public ActuatorEffectiveness
{
public:
	ActuatorEffectivenessIfodrone(ModuleParams *parent);
	virtual ~ActuatorEffectivenessIfodrone() = default;

	bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason external_update) override;

	// Pseudo-inverse + clipping. Sequential desaturation (mixYaw "reduce thrust only") must not be used.
	void getDesiredAllocationMethod(AllocationMethod allocation_method_out[MAX_NUM_MATRICES]) const override
	{
		allocation_method_out[0] = AllocationMethod::PSEUDO_INVERSE;
	}

	// The roll/pitch rows are already in servo units (1 = full angle)
	void getNormalizeRPY(bool normalize[MAX_NUM_MATRICES]) const override
	{
		normalize[0] = false;
	}

	void updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp, int matrix_index, ActuatorVector &actuator_sp,
			    const ActuatorVector &actuator_min, const ActuatorVector &actuator_max) override;

	// The coax force is not in the matrix (yaw-only columns), but the coax motor driven for yaw does produce
	// it. Report it as allocated (the hover thrust estimator reads this status).
	void getUnallocatedControl(int matrix_index, control_allocator_status_s &status) override;

	const char *name() const override { return "IfoDrone"; }

protected:
	/// Thrust model (as THR_MDL_FAC): thrust fraction t = (1 - f) * u + f * u^2 for command u
	static float thrustFromCommand(float u, float factor);
	static float commandFromThrust(float t, float factor);

	/**
	 * Tilt hinge axis (FRD) of a side EDF with a horizontal thrust axis, matching the gz SDF joint axes
	 * (ENU, Y flips in FRD). A positive servo command tilts the thrust axis towards +Z: hinge x axis = +Z
	 * at neutral. The hinge flips with the axis, so EDFs pushing inwards (real 4072) keep the servo signs.
	 * Single source of the tilt sign convention.
	 */
	static matrix::Vector3f hingeAxisForBase(const matrix::Vector3f &base_axis);

private:
	bool isSideEdf(int rotor) const { return _mc_motors.geometry().rotors[rotor].tilt_index >= 0; }
	float edfTrim() const;   ///< IFO_EDF_TRIM clamped to [0, 0.9]
	float edfMin() const;    ///< IFO_EDF_MIN clamped to [0, edfTrim()]
	float edfCmMax() const;  ///< IFO_EDF_CM_MAX clamped to [edfTrim(), 1]
	float edfCmTh() const;   ///< IFO_EDF_CM_TH clamped to [0.1, 1]

	/// Opposing side-EDF pairs: keep the differential (lateral force), floor both EDFs at IFO_EDF_MIN; raise the
	/// common thrust of a pair when the roll/pitch torque on its axis exceeds the servo range (attitude priority)
	void desaturateEdfPairs(const matrix::Vector<float, NUM_AXES> &control_sp, ActuatorVector &actuator_sp,
				const ActuatorVector &actuator_min, const ActuatorVector &actuator_max);

	/// Booster takes the Fz the pseudo-inverse allocated minus the Fz of the coax motor that realizes the yaw
	/// torque (one motor at a time, thrust priority)
	void allocateBoosterAndYawCoax(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
				       const ActuatorVector &actuator_max);

	static constexpr int COAX_TOP{0};
	static constexpr int COAX_BOTTOM{1};
	static constexpr int MAX_ROTORS{ActuatorEffectivenessRotors::NUM_ROTORS_MAX};

	ActuatorEffectivenessRotors _mc_motors;
	ActuatorEffectivenessTilts  _tilts;

	int _booster_idx{-1};                                ///< booster actuator index, -1 = none
	bool _booster_warned{false};
	int _edf_pair[MAX_ROTORS] {};                        ///< opposing side EDF (opposite axis), -1 = none
	int _edf_pair_axis[MAX_ROTORS] {};                   ///< roll/pitch axis of the servos on this EDF, -1 = none
	matrix::Vector<float, NUM_AXES> _edf_cm_torque{};    ///< roll/pitch torque added by raising the pair common thrust

	float _coax_yaw[2] {};                               ///< yaw entry of the (yaw-only) coax columns
	float _coax_fz[2] {};                                ///< physical Fz per unit thrust of each coax motor
	float _booster_fz{0.f};                              ///< Fz per unit booster thrust
	matrix::Vector<float, NUM_AXES> _coax_kept[2] {};    ///< coax column in the matrix (reaction torque only)
	matrix::Vector<float, NUM_AXES> _coax_removed[2] {}; ///< physical coax wrench removed from the matrix
	matrix::Vector<float, NUM_AXES> _booster_col{};      ///< booster column
	matrix::Vector<float, NUM_AXES> _coax_unmodelled{};  ///< wrench of the coax/booster setpoint missing from B * u

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::IFO_EDF_TRIM>)   _param_ifo_edf_trim,
		(ParamFloat<px4::params::IFO_EDF_MIN>)    _param_ifo_edf_min,
		(ParamFloat<px4::params::IFO_EDF_CM_MAX>) _param_ifo_edf_cm_max,
		(ParamFloat<px4::params::IFO_EDF_CM_TH>)  _param_ifo_edf_cm_th,
		(ParamFloat<px4::params::IFO_BST_TMF>)    _param_ifo_bst_tmf,
		(ParamFloat<px4::params::IFO_CX_TMF>)     _param_ifo_cx_tmf,
		(ParamBool<px4::params::IFO_COAX_EN>)     _param_ifo_coax_en
	)
};
