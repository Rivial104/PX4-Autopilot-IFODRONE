#!/usr/bin/env python3
"""
IFODRONE booster mode: tuning report from one ULog.

    python3 Tools/ifodrone/booster_tune.py log.ulg

Prints the parameters that matter, the hover operating point (-> IFO_THR_HOVER / MPC_THR_HOVER),
what limited the thrust at full stick (stick -> Fz setpoint -> booster command -> PWM -> battery),
and for every yaw manoeuvre the Fz setpoint change -> correction factor k for the coax Fz model
(k < 1: the model overestimates the coax Fz, yaw costs altitude). Procedure: IFODRONE-params.md section 15.
"""
import sys

import numpy as np
from pyulog import ULog

if len(sys.argv) < 2:
    sys.exit(__doc__)

ulog = ULog(sys.argv[1])
P = ulog.initial_parameters
T0 = ulog.start_timestamp


def topic(name, inst=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    return None


def sec(data):
    return (data['timestamp'] - T0) * 1e-6


def at(data, field, t):
    """Sample-and-hold of data[field] at times t (s)."""
    i = np.clip(np.searchsorted(sec(data), t, side='right') - 1, 0, len(data['timestamp']) - 1)
    return data[field][i]


def thrust(u, f):
    return (1.0 - f) * u + f * u * np.abs(u)


def p(name, default=float('nan')):
    return P.get(name, default)


# Booster = first rotor with index >= 2 and no tilt servo (auto-detected in the allocator since v3), fallback 6
n_rot = int(p('CA_ROTOR_COUNT', 7))
b_idx = 6
for i in range(2, max(n_rot, 3)):
    if p('CA_ROTOR%d_TILT' % i, 0) == 0:
        b_idx = i
        break
ct_c0, ct_c1, ct_b = p('CA_ROTOR0_CT'), p('CA_ROTOR1_CT'), p('CA_ROTOR%d_CT' % b_idx)
f_c, f_b = p('IFO_CX_TMF', 0.0), p('IFO_BST_TMF', 0.0)
thr_max, thr_hover = p('IFO_THR_MAX'), p('IFO_THR_HOVER')

print('== parameters ==')
print('  %-15s %d (first rotor >= 2 without tilt servo)' % ('booster index', b_idx))
for n in ('CA_ROTOR0_CT', 'CA_ROTOR1_CT', 'CA_ROTOR0_KM', 'CA_ROTOR1_KM', 'CA_ROTOR%d_CT' % b_idx,
          'IFO_CX_TMF', 'IFO_BST_TMF', 'IFO_THR_MIN', 'IFO_THR_HOVER', 'IFO_THR_MAX', 'MPC_THR_HOVER',
          'IFO_EDF_TRIM', 'IFO_EDF_MIN',
          'PWM_MAIN_MIN%d' % (b_idx + 1), 'PWM_MAIN_MAX%d' % (b_idx + 1), 'PWM_MAIN_FUNC%d' % (b_idx + 1), 'SDLOG_PROFILE'):
    print('  %-15s %s' % (n, P.get(n, '-')))

if thr_max > ct_b + 1e-3:
    print('  !! IFO_THR_MAX %.2f > CA_ROTOR%d_CT %.2f: the booster saturates before full stick' % (thr_max, b_idx, ct_b))

if thr_hover >= 0.8 * ct_b:
    print('  !! IFO_THR_HOVER %.2f >= 0.8 * CA_ROTOR%d_CT: model says hover needs >= %.0f %% of the booster thrust'
          % (thr_hover, b_idx, 100 * thr_hover / ct_b))

mot = topic('actuator_motors')
thr = topic('vehicle_thrust_setpoint')
lp = topic('vehicle_local_position')
land = topic('vehicle_land_detected')
hte = topic('hover_thrust_estimate')
cas = topic('control_allocator_status')
out = topic('actuator_outputs')
bat = topic('battery_status')
man = topic('manual_control_setpoint')
rates = topic('vehicle_angular_velocity')
cmode = topic('vehicle_control_mode')

if mot is None or thr is None:
    sys.exit('actuator_motors / vehicle_thrust_setpoint missing')

t = sec(mot)
fz = -at(thr, 'xyz[2]', t)                       # Fz demand (up positive), allocator units
u0, u1, ub = mot['control[0]'], mot['control[1]'], mot['control[%d]' % b_idx]
in_air = ~at(land, 'landed', t).astype(bool) if land is not None else np.ones_like(t, bool)
armed_t = topic('actuator_armed')
if armed_t is not None:
    in_air &= at(armed_t, 'armed', t).astype(bool)

# Hover thrust estimate (allocator Fz units). The land detector is unreliable in Stabilize (it may report "in air"
# from arming), so "flying" also needs a Fz setpoint of at least half the hover thrust.
h_final = float('nan')
if hte is not None and np.any(hte['valid'].astype(bool)):
    h_final = float(hte['hover_thrust'][hte['valid'].astype(bool)][-1])
if np.isfinite(h_final):
    in_air &= fz >= 0.5 * h_final
# Altitude loop active (Alt/Pos/auto): only then the Fz setpoint is the controller's answer, in Stabilize it is the stick
alt_ctrl = at(cmode, 'flag_control_climb_rate_enabled', t).astype(bool) if cmode is not None else np.ones_like(t, bool)
print('\n== flight == log %.0f s, in air %.0f s (altitude control %.0f s), motors logged at %.0f Hz'
      % (t[-1], np.sum(np.diff(t)[in_air[1:]]), np.sum(np.diff(t)[(in_air & alt_ctrl)[1:]]),
         1.0 / max(np.median(np.diff(t)), 1e-3)))

# ---- full stick / lift-off chain -------------------------------------------------------------------
print('\n== thrust chain (max over the log) ==')
if man is not None:
    print('  throttle stick max     %.2f   (+1 = full; less -> RC calibration / stick)' % np.nanmax(man['throttle']))
print('  Fz setpoint max        %.3f  (IFO_THR_MAX %.2f)' % (np.nanmax(fz), thr_max))
print('  booster command max    %.3f  (1.0 = full)' % np.nanmax(ub))
if out is not None and 'output[%d]' % b_idx in out:
    print('  S%d PWM max             %.0f us (PWM_MAIN_MAX%d %s)'
          % (b_idx + 1, np.nanmax(out['output[%d]' % b_idx]), b_idx + 1, P.get('PWM_MAIN_MAX%d' % (b_idx + 1), '-')))
    if np.any(in_air):
        print('  (flying = armed, land detector in air, Fz setpoint >= 0.5 * hover thrust)')
        pwm_air = at(out, 'output[%d]' % b_idx, t[in_air])
        i_min = np.argmin(pwm_air)
        print('  S%d PWM min in air      %.0f us at %.1f s (booster %.2f, coax %.2f/%.2f): below the EDF start PWM'
              ' = booster off?' % (b_idx + 1, pwm_air[i_min], t[in_air][i_min], ub[in_air][i_min], u0[in_air][i_min], u1[in_air][i_min]))
if bat is not None:
    v = bat['voltage_v'][bat['voltage_v'] > 1]
    if len(v):
        cells = P.get('BAT1_N_CELLS', 6) or 6
        print('  battery min            %.2f V (%.2f V/cell)' % (v.min(), v.min() / cells))
if cas is not None:
    print('  booster at upper limit %.1f %% of the time in air' % (100 * np.mean(at(cas, 'actuator_saturation[%d]' % b_idx, t[in_air]) == 1) if np.any(in_air) else 0))
    print('  unallocated Fz         min %.3f (negative = Fz demand not produced)' % np.nanmin(cas['unallocated_thrust[2]']))

# lift-off: first in-air sample
if land is not None and np.any(in_air):
    i_lo = np.argmax(in_air)
    print('  first flying sample %.1f s: Fz %.3f, booster %.3f (real lift-off = attitude starts to move)'
          % (t[i_lo], fz[i_lo], ub[i_lo]))

# ---- hover -------------------------------------------------------------------------------------------
print('\n== hover ==')
yaw_rate = np.abs(at(rates, 'xyz[2]', t)) if rates is not None else np.zeros_like(t)
vz = np.abs(at(lp, 'vz', t)) if lp is not None else np.zeros_like(t)
hover = in_air & (vz < 0.15) & (yaw_rate < 0.1) & (np.maximum(u0, u1) < 0.02)
if np.isfinite(h_final):
    hover &= np.abs(fz - h_final) < 0.1 * h_final
if np.sum(hover) > 10:
    print('  samples %d: Fz setpoint %.3f, booster %.3f (model Fz %.3f), coax %.3f/%.3f'
          % (np.sum(hover), np.mean(fz[hover]), np.mean(ub[hover]), ct_b * np.mean(thrust(ub[hover], f_b)),
             np.mean(u0[hover]), np.mean(u1[hover])))
else:
    print('  no steady hover found')

if hte is not None:
    ok = hte['valid'].astype(bool)
    if np.any(ok):
        h, var = hte['hover_thrust'][ok][-1], hte['hover_thrust_var'][ok][-1]
        print('  hover_thrust_estimate  %.3f (std %.3f) -> IFO_THR_HOVER = MPC_THR_HOVER = %.2f' % (h, np.sqrt(var), h))
        print('  hover = %.0f %% of the booster full Fz (CA_ROTOR%d_CT %.2f); > 75 %% = too little climb margin'
              % (100 * h / ct_b, b_idx, ct_b))
    else:
        print('  hover_thrust_estimate never valid (too short / not in air)')

# ---- yaw compensation ----------------------------------------------------------------------------------
print('\n== yaw manoeuvres (coax running) ==')
coax_fz = ct_c0 * thrust(u0, f_c) + ct_c1 * thrust(u1, f_c)
active = in_air & alt_ctrl & (np.maximum(u0, u1) > 0.03)
edges = np.flatnonzero(np.diff(active.astype(int)))
starts = list(edges[::2] + 1) if active[0] == 0 else [0] + list(edges[1::2] + 1)
ks = []
for s in starts:
    e = s + np.argmax(~active[s:]) if np.any(~active[s:]) else len(t) - 1
    if t[e] - t[s] < 0.5:
        continue
    before = in_air & alt_ctrl & (t > t[s] - 3) & (t < t[s] - 0.3) & ~active
    if np.sum(before) < 3:
        continue
    win = slice(s, e)
    d_fz = np.mean(fz[win]) - np.mean(fz[before])
    c_fz = np.mean(coax_fz[win])
    z = at(lp, 'z', t[win]) if lp is not None else np.zeros(1)
    z0 = np.mean(at(lp, 'z', t[before])) if lp is not None else 0
    # Altitude loop response: Fz setpoint up during yaw = the vehicle sank = the booster took off more than the coax
    # produced. Real coax Fz ~ model - dFz. Too small manoeuvres are noise.
    k = 1.0 - d_fz / c_fz if c_fz >= 0.02 else float('nan')
    ks.append(k)
    print('  %6.1f-%6.1f s  coax max %.2f/%.2f  model coax Fz %.3f  dFz_sp %+.3f  alt min/max %+.2f/%+.2f m  k %s'
          % (t[s], t[e], u0[win].max(), u1[win].max(), c_fz, d_fz, z0 - z.max(), z0 - z.min(),
             '-' if np.isnan(k) else '%.2f' % k))

ks = [k for k in ks if not np.isnan(k)]
if ks:
    k = float(np.median(ks))
    print('  median k = %.2f' % k)
    if abs(k - 1) > 0.1:
        print('  -> CA_ROTOR0/1_CT x%.2f (%.3f/%.3f) and CA_ROTOR0/1_KM /%.2f (%.3f/%.3f): same yaw, Fz model x%.2f'
              % (k, ct_c0 * k, ct_c1 * k, k, p('CA_ROTOR0_KM') / k, p('CA_ROTOR1_KM') / k, k))
    else:
        print('  -> coax Fz model OK (|k - 1| <= 0.1)')
else:
    print('  none usable (need Alt/Pos/auto - in Stabilize Fz is the stick; >= 0.5 s of coax > 0.03 with model coax'
          ' Fz >= 0.02, >= 3 s without before)')
