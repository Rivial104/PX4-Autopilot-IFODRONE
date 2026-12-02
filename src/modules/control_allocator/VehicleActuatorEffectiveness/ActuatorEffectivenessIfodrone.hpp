/**
 * @file ActuatorEffectivenessIfodrone.hpp
 *
 * Actuator effectiveness for IfoDrone.
 *
 * The full 6-DOF wrench setpoint [torque; thrust] is allocated to all 10
 * actuators at once; the matrix is re-linearized every cycle around the
 * actuator operating point (EDF axes rotated by the current tilt angles,
 * tilt-servo columns scaled by the current EDF thrust). The operating point is
 * the clipped allocation result, low-pass filtered with IFO_CA_LIN_TAU: feeding
 * the raw previous setpoint straight back into the matrix is a discrete-time
 * algebraic loop with a negative eigenvalue (servo setpoints alternate from one
 * allocation cycle to the next, and diverge into a full-range limit cycle at
 * large hover tilt angles).
 *
 *   Motors 0-1 : coaxial pair, fixed −Z axis (Z-thrust + yaw via KM); IFO_COAX_EN 0 = columns zero and
 *                both motors stopped (no yaw control)
 *   Motors 2-5 : side EDFs, axes tilted by the current servo setpoints
 *   Motor  6   : optional vertical booster (IFO_BST_ROTOR): 4 upward EDFs on one
 *                output. When configured, the booster carries Fz (its physical
 *                column is allocated) and the coax pair becomes yaw-only: one coax
 *                motor at a time, its Fz taken off the booster in updateSetpoint()
 *   Servos 0-3 : tilt servos (front, right, back, left) — torque-only Jacobian
 */

#pragma once

#include "control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp"
#include "ActuatorEffectivenessRotors.hpp"
#include "ActuatorEffectivenessTilts.hpp"

#include <drivers/drv_hrt.h>

class ActuatorEffectivenessIfodrone : public ModuleParams, public ActuatorEffectiveness
{
public:
	ActuatorEffectivenessIfodrone(ModuleParams *parent);
	virtual ~ActuatorEffectivenessIfodrone() = default;

	bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason external_update) override;

	// Pseudo-inverse + clipping. Sequential desaturation must NOT be used: its
	// mixYaw() step reduces thrust to make room for yaw, and on IFODRONE the
	// coaxial pair is both the only Fz source and the only yaw source, so a yaw
	// error silently eats the collective thrust. Returning PSEUDO_INVERSE here
	// makes CA_METHOD = 2 (Automatic) safe as well, not only CA_METHOD = 0.
	void getDesiredAllocationMethod(AllocationMethod allocation_method_out[MAX_NUM_MATRICES]) const override
	{
		allocation_method_out[0] = AllocationMethod::PSEUDO_INVERSE;
	}

	// No RPY normalization: it would cancel the thrust-dependent scaling of the
	// tilt-servo columns (tilt torque authority is proportional to EDF thrust).
	void getNormalizeRPY(bool normalize[MAX_NUM_MATRICES]) const override
	{
		normalize[0] = false;
	}

	void updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp, int matrix_index, ActuatorVector &actuator_sp,
			    const ActuatorVector &actuator_min, const ActuatorVector &actuator_max) override;

	// Booster mode: the coax force is not in the matrix (yaw-only columns), but the coax motor driven
	// for yaw does produce it. Report it as allocated (the hover thrust estimator reads this status).
	void getUnallocatedControl(int matrix_index, control_allocator_status_s &status) override;

	const char *name() const override { return "IfoDrone"; }

protected:
	float tiltTrim(int tilt_index, float hover_angle_rad) const;
	float hoverAngleRad() const;
	float edfTrim() const;                       ///< IFO_EDF_TRIM clamped to [0, 0.9]
	float edfMin() const;                        ///< IFO_EDF_MIN clamped to [0, edfTrim()]
	bool  isSideEdf(int rotor_index) const;      ///< tilting side EDF (vs fixed coax motor)
	bool  coaxEnabled() const;                   ///< IFO_COAX_EN: coax pair in use (else columns zero, motors stopped)
	float servoThrust(float edf_thrust, float edf_trim) const; ///< EDF thrust credited to its tilt servo (IFO_TILT_THR_W)

	/// Side-EDF command rate limit (IFO_EDF_SLEW): full range in no less than IFO_EDF_SLEW seconds
	void limitEdfSlew(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
			  const ActuatorVector &actuator_max, float dt);
	int   rotorForTilt(int tilt_index, int num_rotors) const;  ///< rotor driven by this tilt servo, or -1
	void  ensureLinPoint(int num_rotors);        ///< initialize _lin_point to hover on first use
	int   boosterIndex(int num_rotors);          ///< validated IFO_BST_ROTOR, or -1 (booster disabled)

	/// Booster mode: booster takes the Fz the pseudo-inverse allocated minus the Fz of the coax motor that
	/// realizes the yaw torque (one motor at a time, thrust priority)
	void allocateBoosterAndYawCoax(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
				       const ActuatorVector &actuator_max);

	/// Thrust model (as THR_MDL_FAC): thrust fraction t = (1 - f) * u + f * u^2 for command u
	static float thrustFromCommand(float u, float factor);
	static float commandFromThrust(float t, float factor);

	/// Developer mode: booster idle, Fz + yaw on the coax pair (thrust-priority desaturation)
	void desaturateCoaxIdleBooster(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
				       const ActuatorVector &actuator_max) const;

	/// Opposing side-EDF pairs: keep the differential (lateral force), floor both at IFO_EDF_MIN
	void desaturateEdfPairs(ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
				const ActuatorVector &actuator_max, float edf_min) const;

	/// Re-solve the tilt servos for the roll/pitch torque the allocation intended, using the EDF
	/// thrust actually commanded this cycle (servo authority is proportional to it)
	void redistributeServoTorque(const ActuatorVector &edf_sp_allocated, ActuatorVector &actuator_sp,
				     const ActuatorVector &actuator_min, const ActuatorVector &actuator_max,
				     float hover_angle_rad) const;

	ActuatorEffectivenessRotors _mc_motors;
	ActuatorEffectivenessTilts  _tilts;

	/// Hover operating point: EDFs at IFO_EDF_TRIM, tilts at IFO_TILT_HOVER
	ActuatorVector hoverOperatingPoint(int num_rotors) const;

	/// Lower bound of the EDF thrust used for the roll/pitch row unit (torque_ref)
	static constexpr float EDF_TRIM_REF_MIN{0.05f};

	/// Coaxial pair (always CA rotors 0 and 1)
	static constexpr int COAX_TOP{0};
	static constexpr int COAX_BOTTOM{1};

	int            _first_tilt_idx{0};
	ActuatorVector _lin_point{};          ///< linearization point (filtered, clipped allocation result)
	bool           _lin_point_valid{false};
	hrt_abstime    _lin_point_last_update{0};
	int            _booster_idx{-1};          ///< booster actuator index used by updateSetpoint(), -1 = none
	int32_t        _booster_warned_param{-1}; ///< IFO_BST_ROTOR value already warned about (warn once per value)

	// Booster mode (booster configured, IFO_DEVEL 0): booster = Fz, coax pair = yaw only
	bool  _booster_thrust{false};              ///< booster mode active in the current matrix
	float _coax_yaw[2] {};                     ///< yaw row of the coax columns (reaction torque per unit command)
	float _coax_fz[2] {};                      ///< physical Fz per unit command of each coax motor (removed from the matrix)
	float _booster_fz{0.f};                    ///< Fz per unit booster thrust fraction (matrix column)
	matrix::Vector<float, NUM_AXES> _coax_kept[2] {};     ///< coax column in the matrix (reaction torque only)
	matrix::Vector<float, NUM_AXES> _coax_removed[2] {};  ///< coax column part removed from the matrix (matrix units)
	matrix::Vector<float, NUM_AXES> _booster_col{};       ///< booster column (matrix units)
	matrix::Vector<float, NUM_AXES> _coax_unmodelled{};   ///< wrench of the coax/booster setpoint missing from B * u

	// Cached by getEffectivenessMatrix() for updateSetpoint(), roll/pitch rows in normalized units
	static constexpr int MAX_ROTORS{ActuatorEffectivenessRotors::NUM_ROTORS_MAX};
	static constexpr int MAX_TILTS{ActuatorEffectivenessTilts::MAX_COUNT};
	int              _edf_pair[MAX_ROTORS] {};      ///< opposing side EDF (opposite base axis), -1 = none
	matrix::Vector2f _edf_rp[MAX_ROTORS] {};        ///< side-EDF roll/pitch column
	float            _edf_prev[MAX_ROTORS] {};      ///< last side-EDF command (slew limit), NAN = none yet
	int              _servo_rotor[MAX_TILTS] {};    ///< rotor carried by each tilt servo, -1 = none
	matrix::Vector2f _servo_rp_unit[MAX_TILTS] {};  ///< servo roll/pitch column per unit EDF thrust
	float            _servo_thrust_lin[MAX_TILTS] {}; ///< EDF thrust the servo column was built with

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::IFO_TILT_HOVER>) _param_ifo_tilt_hover,
		(ParamFloat<px4::params::IFO_EDF_TRIM>)   _param_ifo_edf_trim,
		(ParamFloat<px4::params::IFO_EDF_MIN>)    _param_ifo_edf_min,
		(ParamFloat<px4::params::IFO_EDF_GAIN>)   _param_ifo_edf_gain,
		(ParamFloat<px4::params::IFO_TILT_GAIN>)  _param_ifo_tilt_gain,
		(ParamFloat<px4::params::IFO_CA_LIN_TAU>) _param_ifo_ca_lin_tau,
		(ParamInt<px4::params::IFO_BST_ROTOR>)    _param_ifo_bst_rotor,
		(ParamFloat<px4::params::IFO_BST_TMF>)    _param_ifo_bst_tmf,
		(ParamFloat<px4::params::IFO_CX_TMF>)     _param_ifo_cx_tmf,
		(ParamBool<px4::params::IFO_DEVEL>)       _param_ifo_devel,
		(ParamBool<px4::params::IFO_COAX_EN>)     _param_ifo_coax_en,
		(ParamBool<px4::params::IFO_CA_PAIR>)     _param_ifo_ca_pair,
		(ParamFloat<px4::params::IFO_TILT_THR_W>) _param_ifo_tilt_thr_w,
		(ParamFloat<px4::params::IFO_EDF_SLEW>)   _param_ifo_edf_slew
	)
};
