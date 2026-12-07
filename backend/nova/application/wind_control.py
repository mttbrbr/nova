"""Dynamics section of a wind-turbine version: control of a variable-speed, pitch-regulated HAWT in reference winds.

Plant: the rigid rotor–drivetrain on the low-speed shaft (one degree of freedom, J dΩ/dt = Q_aero − T_gen) with the
rotor's Cp(λ, β) and C_T(λ, β) from Nova's BEMT, a first-order pitch actuator with position and rate limits, and the
generator torque from the kΩ² law capped at the rated torque (k = ½ρπR⁵ Cp_max / λ_opt³). Quasi-steady aerodynamics, the
wind speed uniform over the rotor (the turbulent case uses the rotor-averaged speed).

Controllers on the pitch, with the torque law below rated:
  PI on the rotor speed, gains from the loop bandwidth and damping of the rotor linearised above rated
  (J. Jonkman et al., Definition of a 5-MW reference wind turbine, NREL/TP-500-38060, 2009:
  K_P = 2 J ζ ω_n / (−∂Q/∂β), K_I = J ω_n² / (−∂Q/∂β)) or given by hand;
  LQR on the states (rotor speed, pitch) with integral action on the rotor speed, designed at several wind speeds above
  rated and scheduled on the wind speed; weights by Bryson's rule (Q_ii = 1 / x_i,max², Bryson & Ho, Applied Optimal
  Control, 1975), or the matrices Q, R and the gains K given entry by entry.

Reference winds: step, ramp and sine; the IEC 61400-1 ed. 3 extreme operating gust (EOG, eq. 16), the extreme
coherent gust with direction change (ECD, V + ½ V_cg (1 − cos(π t / T)), V_cg = 15 m/s, T = 10 s, with its direction
change θ_cg = 720° / V (180° below 4 m/s) over the same rise, optional) and the extreme direction change (EDC,
θ_e = ±4 arctan(σ₁ / (V (1 + 0.1 D / Λ₁))) over 6 s, ``nova.physics.wind_field``); a step of the wind direction; normal
or extreme turbulence (NTM / ETM, Kaimal spectrum with the IEC coherence); a table of times, speeds and, optionally,
directions.

Yaw: the nacelle follows the wind direction with one of three strategies, simulated first on the wind's time grid (it
does not depend on the rotor states):
  off, the nacelle held where it starts;
  deadband, the usual industrial logic: the yaw error is low-pass filtered twice (a slow first-order filter with the
  averaging time, a fast one of 2 s); the nacelle starts yawing at the constant yaw rate when the slow-filtered error
  exceeds the threshold and stops when the fast-filtered error falls below the stop error (the slow/fast filtered
  yaw-error logic of the yaw-rate mode of NREL's ROSCO controller);
  pi, a yaw-rate command K_P e + K_I ∫e on the 2 s-filtered error, saturated at the yaw rate (conditional integration).
The rotor then sees the wind component normal to the disc, V cos γ with γ the yaw error: with the quasi-steady Cp(λ, β)
the power below rated falls as cos³ γ. Measured and LES-fitted losses are milder, P ∝ cos^p γ with p about 1.8–3
(p = 1.88 for the NREL 5-MW turbine in P. M. O. Gebraad et al., Wind Energy 19, 95–114, 2016); the skewed wake, the 1P
loads and the yaw-drive dynamics are not modelled.
"""
import json
import math
from collections import OrderedDict

import numpy as np

from nova.physics import control, rotors, wind_field

WINDS = [
    {'id': 'step', 'kind': 'step', 'enabled': True, 'from_m_s': None, 'to_m_s': None, 'at_s': 10.0, 'duration_s': 60.0},
    {'id': 'eog', 'kind': 'eog', 'enabled': True, 'speed_m_s': None, 'at_s': 10.0, 'duration_s': 40.0},
    {'id': 'ecd', 'kind': 'coherent_gust', 'enabled': False, 'speed_m_s': None, 'at_s': 10.0, 'duration_s': 50.0},
    {'id': 'edc', 'kind': 'edc', 'enabled': False, 'speed_m_s': None, 'sign': 1, 'at_s': 10.0, 'duration_s': 120.0},
    {'id': 'ntm', 'kind': 'turbulence', 'enabled': False, 'speed_m_s': None, 'model': 'NTM', 'duration_s': 300.0, 'seed': 1},
]
# empty speed and integral maxima: 2 % and 1 % of the rated speed
LQR = {'tuning': 'weights', 'goal_tuning': 0.5, 'speed_error_rpm': None, 'integral_rpm_s': None, 'pitch_deg': None,
       'pitch_command_deg': 2.0, 'design_winds_m_s': None, 'compare_baseline': True, 'advanced': {'Q': None, 'R': None, 'K': None}}
YAW = {'strategy': 'deadband', 'rate_deg_s': 0.5, 'threshold_deg': 8.0, 'stop_deg': 1.0, 'averaging_s': 30.0,
       'kp_per_s': 0.05, 'ki_per_s2': 0.002}
YAW_STRATEGIES = ('off', 'deadband', 'pi')
YAW_FAST_S = 2.0
DYNAMICS = {'architecture': 'pi', 'gains': 'bandwidth', 'pitch_bandwidth_rad_s': 0.6, 'damping_ratio': 0.7,
            'kp_deg_per_rpm': None, 'ki_deg_per_rpm_s': None, 'design_wind_m_s': None, 'rotor_inertia_kg_m2': None,
            'pitch_actuator_s': 0.1, 'pitch_rate_deg_s': 8.0, 'pitch_min_deg': 0.0, 'pitch_max_deg': None,
            'torque_gain_nms2': None, 'lqr': LQR, 'yaw': YAW, 'winds': WINDS,
            # the single wind step of earlier versions (read when the step case leaves its speeds empty)
            'wind_start_m_s': None, 'wind_end_m_s': None, 'step_time_s': 10.0, 'duration_s': 60.0}
KINDS = ('step', 'ramp', 'sine', 'eog', 'coherent_gust', 'edc', 'direction_step', 'turbulence', 'table')
LABELS = {'step': 'Step', 'ramp': 'Ramp', 'sine': 'Sine', 'eog': 'IEC extreme operating gust', 'coherent_gust': 'IEC coherent gust with direction change',
          'edc': 'IEC extreme direction change', 'direction_step': 'Direction step', 'turbulence': 'Turbulence', 'table': 'Wind table'}
DT = 0.02
STATES = ['rotor speed [rad/s]', 'pitch [°]', '∫ rotor speed [rad]']
MAX_CASES = 8
_PLANTS = OrderedDict()


class ControlServiceError(ValueError):
    pass


def _num(group, key, low, high, name, default=None):
    value = group.get(key, default)
    if value is None:
        value = default
    if value is None or isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
        raise ControlServiceError(f'{name} must be a number in {low:g}–{high:g}')
    return float(value)


def settings(config):
    d = {**DYNAMICS, **(config.get('dynamics') or {})}
    d['lqr'] = {**LQR, **(d.get('lqr') or {})}
    d['lqr']['advanced'] = {**LQR['advanced'], **(d['lqr'].get('advanced') or {})}
    d['yaw'] = {**YAW, **(d.get('yaw') or {})}
    return d


# ------------------------------------------------------------------ plant (computed once per rotor, power settings and inertia)

def plant(spec, config, cancelled=None):
    """The aerodynamic tables, the inertia and the rated point; cached, so retuning the controller re-simulates at once."""
    from nova.application import wind
    from nova.blocks import control as control_blocks
    from nova.blocks import fem
    from nova.blocks.catalog import BLOCKS
    from nova.physics import control_design as cd
    d = settings(config)
    p = {**wind.default()['power'], **(config.get('power') or {})}
    s = {**wind.default()['site'], **(config.get('site') or {})}
    key = json.dumps([spec, p, d.get('rotor_inertia_kg_m2'), s.get('air_density_kg_m3')], sort_keys=True, default=str)
    if key in _PLANTS:
        _PLANTS.move_to_end(key)
        return _PLANTS[key]
    rated = wind.power(spec, config)
    v_rated = rated['values'].get('rated_wind_speed_m_s')
    if not v_rated:
        raise ControlServiceError('The turbine never reaches its rated power between cut-in and cut-out: lower the rated power')
    rpm_rated = next(r['rpm'] for r in rated['rows'] if r['region'].startswith('3'))
    eta = rated['values']['drivetrain_efficiency']
    notes = []
    built, rotor, fluid = rotors.build(spec)
    try:
        if d.get('rotor_inertia_kg_m2'):
            inertia = _num(d, 'rotor_inertia_kg_m2', 1e-3, 1e12, 'Rotor inertia')
        else:
            blade = fem.blade_layup({'config': BLOCKS['blade_layup']['defaults']}, {'spec': spec})['blade']
            inertia = control_blocks._rotor_inertia({}, {'blade': blade}, rotor, notes)
            notes[-1] += ' (the default layup of the Structure section: give the inertia to override it)'
        tsr, pitch, cp, ct = control_blocks._aero_tables(spec, built, rotor, {}, cancelled)
    except (ValueError, KeyError) as exc:
        raise ControlServiceError(str(exc)) from exc
    radius = float(rotor.tip_radius_m)
    aero = cd.AeroTable(tsr, pitch, cp, ct, radius, fluid.density_kg_m3)
    # optimum of the fine-pitch column, refined by a parabola through the best point and its neighbours
    j = int(np.argmin(np.abs(pitch)))
    column = cp[:, j]
    i = int(np.clip(np.argmax(column), 1, len(tsr) - 2))
    a, b, c = np.polyfit(tsr[i - 1:i + 2], column[i - 1:i + 2], 2)
    lam = float(-b / (2 * a)) if a < 0 and tsr[i - 1] <= -b / (2 * a) <= tsr[i + 1] else float(tsr[int(np.argmax(column))])
    cp_max = float(np.polyval([a, b, c], lam)) if a < 0 else float(column.max())
    omega = rpm_rated * math.pi / 30
    rotor_power = float(p['rated_power_w']) / eta
    out = {'aero': aero, 'tsr': tsr, 'pitch': pitch, 'cp': cp, 'ct': ct, 'inertia': float(inertia), 'notes': notes,
           'v_rated': float(v_rated), 'rpm_rated': float(rpm_rated), 'omega': omega, 'eta': float(eta), 'rotor_power': rotor_power,
           'rated_power': float(p['rated_power_w']), 'rated_torque': rotor_power / omega, 'radius': radius, 'density': float(fluid.density_kg_m3),
           'k_optimum': 0.5 * fluid.density_kg_m3 * math.pi * radius**5 * cp_max / lam**3, 'cp_max': cp_max, 'tsr_optimum': lam,
           'cut_out': float(p.get('cut_out_m_s') or 25.0), 'hub_height': float(s.get('hub_height_m') or 2 * radius),
           'turbulence_class': s.get('turbulence_category') or 'B', 'reference_speed': wind.IEC_REFERENCE.get(s.get('turbine_class'), 50.0)}
    _PLANTS[key] = out
    while len(_PLANTS) > 6:
        _PLANTS.popitem(last=False)
    return out


def _operating(P, V):
    from nova.physics import control_design as cd
    try:
        return cd.operating_point(P['aero'], V, rated_power_w=P['rotor_power'], rated_speed_rad_s=P['omega'])
    except (cd.DesignError, ValueError) as exc:
        raise ControlServiceError(f'{V:g} m/s: {exc}') from exc


def _linear(P, V, tau):
    """States (rotor speed, pitch), input pitch command, the torque held at rated (above rated)."""
    from nova.physics import control_design as cd
    op = _operating(P, V)
    try:
        model = cd.linear_model(P['aero'], op, inertia_kg_m2=P['inertia'], pitch_actuator={'kind': 'first_order', 'time_constant_s': tau},
                                controls=('pitch',), torque_law='constant_torque')
    except cd.DesignError as exc:
        raise ControlServiceError(f'{V:g} m/s: {exc}') from exc
    A, B = np.asarray(model['A'], float), np.asarray(model['B'], float)
    Aa = np.zeros((3, 3))
    Aa[:2, :2] = A
    Aa[2, 0] = 1.0
    Ba = np.vstack([B, [[0.0]]])
    return op, model, Aa, Ba


# ------------------------------------------------------------------ loop analysis

def _poles(values):
    out = []
    for z in sorted(values, key=lambda z: (z.real, abs(z.imag))):
        if z.imag < -1e-9:
            continue
        wn = abs(z)
        out.append({'real': float(z.real), 'imag': float(abs(z.imag)), 'frequency_rad_s': float(wn),
                    'damping_ratio': float(-z.real / wn) if wn > 1e-12 else 1.0})
    return out


def loop(Aa, Ba, K):
    """Loop broken at the pitch command, L(s) = K (sI − A)⁻¹ B for u = −K x: margins, Bode points and closed-loop poles."""
    K = np.atleast_2d(np.asarray(K, float))
    w = np.logspace(-3, 2, 500)
    eye = np.eye(Aa.shape[0])
    L = np.array([(K @ np.linalg.solve(1j * x * eye - Aa, Ba))[0, 0] for x in w])
    magnitude, phase = np.abs(L), np.unwrap(np.angle(L))
    out = {'phase_margin_deg': None, 'crossover_rad_s': None, 'gain_margin_db': None, 'phase_crossover_rad_s': None}
    cross = np.where((magnitude[:-1] >= 1) & (magnitude[1:] < 1))[0]
    if cross.size:
        k = int(cross[0])
        out['crossover_rad_s'] = float(w[k])
        out['phase_margin_deg'] = float((180 + math.degrees(float(np.angle(L[k]))) + 180) % 360 - 180)
    wrapped = (np.degrees(phase) + 180) % 360 - 180
    turn = np.where((np.abs(np.diff(wrapped)) > 180) & (np.real(L[:-1]) < 0))[0]
    if turn.size:
        k = int(turn[0])
        out['phase_crossover_rad_s'] = float(w[k])
        out['gain_margin_db'] = float(-20 * math.log10(max(magnitude[k], 1e-300)))
    poles = np.linalg.eigvals(Aa - Ba @ K)
    table = _poles(poles)
    out.update({'poles': table, 'stable': bool(np.all(poles.real < 0)),
                'damping_min': float(min(p['damping_ratio'] for p in table)) if table else None,
                'slowest_pole_real': float(max(poles.real)),
                'bode': [{'frequency_rad_s': float(x), 'magnitude_db': float(20 * math.log10(max(m, 1e-300))), 'phase_deg': float(math.degrees(f))}
                         for x, m, f in list(zip(w, magnitude, phase))[::5]]})
    return out


# ------------------------------------------------------------------ controllers

def _pi(P, d):
    """Pitch PI gains (degrees per rad/s and per rad) from the bandwidth, and the gains used (given by hand or those)."""
    zeta = _num(d, 'damping_ratio', 0.1, 2.0, 'Damping ratio')
    bandwidth = _num(d, 'pitch_bandwidth_rad_s', 0.05, 5.0, 'Pitch-loop bandwidth')
    V = d.get('design_wind_m_s') or round(min(1.35 * P['v_rated'], P['cut_out'] - 0.5), 2)
    V = _num({'v': V}, 'v', P['v_rated'] * 1.0001, P['cut_out'], 'Design wind speed (above rated)')
    tau = _num(d, 'pitch_actuator_s', 0.0, 2.0, 'Pitch actuator time constant')
    op, model, Aa, Ba = _linear(P, V, max(tau, 1e-3))
    q_beta = model['derivatives']['dQ_dbeta']
    if q_beta >= 0:
        raise ControlServiceError('The aerodynamic torque does not fall with pitch at the design wind speed: pitch control cannot regulate it')
    kp0 = 2 * P['inertia'] * zeta * bandwidth / (-q_beta)
    ki0 = P['inertia'] * bandwidth**2 / (-q_beta)
    rpm = math.pi / 30
    if d.get('gains') == 'manual':
        kp = _num(d, 'kp_deg_per_rpm', 0.0, 1e6, 'K_P', kp0 * rpm) / rpm
        ki = _num(d, 'ki_deg_per_rpm_s', 0.0, 1e6, 'K_I', ki0 * rpm) / rpm
    else:
        kp, ki = kp0, ki0
    analysis = loop(Aa, Ba, [[-kp, 0.0, -ki]])
    return {'kp': kp, 'ki': ki, 'design_wind_m_s': V, 'op': op, 'derivatives': model['derivatives'],
            'summary': {'kp_deg_per_rpm': kp * rpm, 'ki_deg_per_rpm_s': ki * rpm, 'kp_bandwidth_deg_per_rpm': kp0 * rpm,
                        'ki_bandwidth_deg_per_rpm_s': ki0 * rpm, 'kp_deg_per_rad_s': kp, 'ki_deg_per_rad': ki, 'design_wind_m_s': V,
                        'manual': d.get('gains') == 'manual', 'loop': analysis}}


def _matrix(value, n, name):
    try:
        M = np.asarray(value, float)
    except (TypeError, ValueError) as exc:
        raise ControlServiceError(f'{name}: numbers only') from exc
    if M.shape != (n, n) or not np.all(np.isfinite(M)):
        raise ControlServiceError(f'{name} must be a {n}×{n} matrix of numbers')
    return M


def _lqr(P, d):
    from scipy.linalg import solve_continuous_are
    q = d['lqr']
    tau = max(_num(d, 'pitch_actuator_s', 0.0, 2.0, 'Pitch actuator time constant'), 1e-3)
    rpm = math.pi / 30
    factor = 10 ** (1 - 2 * min(max(float(q.get('goal_tuning') or 0.5), 0.0), 1.0)) if q.get('tuning') == 'goal' else 1.0
    speed = _num(q, 'speed_error_rpm', 1e-4, 1e4, 'Allowed rotor-speed error', 0.02 * P['rpm_rated']) * rpm * factor
    integral = _num(q, 'integral_rpm_s', 1e-4, 1e5, 'Allowed integral of the speed error', 0.01 * P['rpm_rated']) * rpm * factor
    pitch_state = q.get('pitch_deg')
    command = _num(q, 'pitch_command_deg', 1e-3, 90.0, 'Allowed pitch command')
    Q0 = np.diag([1 / speed**2, 1 / float(pitch_state)**2 if pitch_state else 0.0, 1 / integral**2])
    R0 = np.array([[1 / command**2]])
    advanced = q['advanced']
    Q = _matrix(advanced['Q'], 3, 'Q') if advanced.get('Q') is not None else Q0
    R = _matrix(advanced['R'], 1, 'R') if advanced.get('R') is not None else R0
    if not np.allclose(Q, Q.T, atol=1e-12 * max(1.0, np.abs(Q).max())):
        raise ControlServiceError('Q must be symmetric')
    if np.linalg.eigvalsh((Q + Q.T) / 2).min() < -1e-9 * max(1.0, np.abs(Q).max()):
        raise ControlServiceError('Q must be positive semi-definite (no negative eigenvalue)')
    if R[0, 0] <= 0:
        raise ControlServiceError('R must be positive')
    winds = q.get('design_winds_m_s') or [round(min(f * P['v_rated'], P['cut_out'] - 0.5), 2) for f in (1.05, 1.25, 1.5, 1.8, 2.2)]
    winds = sorted({float(v) for v in winds if P['v_rated'] < float(v) <= P['cut_out']})
    if not 1 <= len(winds) <= 12:
        raise ControlServiceError(f'Give 1–12 design wind speeds above rated ({P["v_rated"]:.3g} m/s) and up to cut-out')
    manual = {round(float(e['wind_m_s']), 6): e['K'] for e in (advanced.get('K') or []) if e and e.get('K') is not None}
    points, design = [], []
    for V in winds:
        op, model, Aa, Ba = _linear(P, V, tau)
        try:
            S = solve_continuous_are(Aa, Ba, Q, R)
        except (np.linalg.LinAlgError, ValueError) as exc:
            raise ControlServiceError(f'{V:g} m/s: the Riccati equation has no stabilising solution ({exc}); '
                                      'weight the rotor speed and its integral') from exc
        optimal = np.linalg.solve(R, Ba.T @ S)
        given = manual.get(round(V, 6))
        if given is not None:
            K = np.asarray(given, float).reshape(1, 3)
            if not np.all(np.isfinite(K)):
                raise ControlServiceError(f'{V:g} m/s: the gains must be numbers')
        else:
            K = optimal
        analysis = loop(Aa, Ba, K)
        open_poles = _poles(np.linalg.eigvals(Aa))
        design.append({'wind_m_s': V, 'K': K[0].tolist(), 'K_optimal': optimal[0].tolist(), 'manual': given is not None,
                       'pitch_deg': float(op['pitch']), 'open_poles': open_poles, **analysis})
        points.append({'value': V, 'K': [K[0, :2].tolist()], 'Ki': [[float(K[0, 2])]], 'x0': [float(op['rotor_speed']), float(op['pitch'])],
                       'u0': [float(op['pitch'])], 'r': [float(op['rotor_speed'])]})
    summary = {'states': STATES, 'speed_error_rpm': speed / rpm, 'integral_rpm_s': integral / rpm, 'input': 'pitch command [°]', 'Q': Q.tolist(), 'R': R.tolist(), 'Q_weights': Q0.tolist(), 'R_weights': R0.tolist(),
               'Q_manual': advanced.get('Q') is not None, 'R_manual': advanced.get('R') is not None, 'points': design,
               'goal_factor': factor}
    return points, summary


# ------------------------------------------------------------------ winds

def _sign(case):
    sign = case.get('sign', 1)
    if sign not in (1, -1):
        raise ControlServiceError('The direction change turns clockwise (1) or anticlockwise (−1)')
    return float(sign)


def _wind(P, case):
    """(times, speeds, directions) of a reference wind at 0.05 s, the time the event starts and ends, and a readable label;
    the directions [°] are None when the wind keeps its direction."""
    t, v, start, end, label, direction = _speeds(P, case)
    if direction is not None and not np.any(np.abs(direction - direction[0]) > 1e-9):
        direction = None
    return t, v, direction, start, end, label


def _speeds(P, case):
    kind = case.get('kind')
    if kind not in KINDS:
        raise ControlServiceError(f'Wind kind must be one of {", ".join(KINDS)}')
    vr = P['v_rated']
    duration = _num(case, 'duration_s', 5.0, 900.0, 'Wind duration', 60.0)
    t = np.arange(0.0, duration + 1e-9, 0.05)
    at = _num(case, 'at_s', 0.0, duration, 'Event time', min(10.0, duration / 4))
    if kind == 'step':
        V0 = _num(case, 'from_m_s', 1.0, 40.0, 'Step from', round(0.85 * vr, 2))
        V1 = _num(case, 'to_m_s', 1.0, 40.0, 'Step to', round(min(1.35 * vr, P['cut_out']), 2))
        v = np.where(t >= at, V1, V0)
        return t, v, at, at, f'Step {V0:.3g} → {V1:.3g} m/s', None
    if kind == 'ramp':
        V0 = _num(case, 'from_m_s', 1.0, 40.0, 'Ramp from', round(0.6 * vr, 2))
        V1 = _num(case, 'to_m_s', 1.0, 40.0, 'Ramp to', round(min(1.6 * vr, P['cut_out']), 2))
        over = _num(case, 'over_s', 0.1, 900.0, 'Ramp time', 30.0)
        v = V0 + (V1 - V0) * np.clip((t - at) / over, 0.0, 1.0)
        return t, v, at, at + over, f'Ramp {V0:.3g} → {V1:.3g} m/s in {over:g} s', None
    if kind == 'sine':
        V = _num(case, 'speed_m_s', 1.0, 40.0, 'Mean speed', round(1.3 * vr, 2))
        amplitude = _num(case, 'amplitude_m_s', 0.0, 20.0, 'Amplitude', 1.0)
        frequency = _num(case, 'frequency_hz', 1e-3, 5.0, 'Frequency', 0.1)
        return t, V + amplitude * np.sin(2 * math.pi * frequency * t), 0.0, 0.0, f'Sine {V:.3g} ± {amplitude:.3g} m/s at {frequency:g} Hz', None
    if kind == 'eog':
        V = _num(case, 'speed_m_s', 1.0, 40.0, 'Gust wind speed', round(min(vr + 2, P['cut_out']), 2))
        gust = [V + wind_field.eog(float(x), V, start_s=at, rotor_diameter_m=2 * P['radius'], hub_height_m=P['hub_height'],
                                   turbulence_class=P['turbulence_class'], reference_speed=P['reference_speed']) for x in t]
        return t, np.asarray(gust), at, at + 10.5, f'EOG at {V:.3g} m/s', None
    if kind == 'coherent_gust':
        V = _num(case, 'speed_m_s', 1.0, 40.0, 'Gust wind speed', round(max(vr - 2, 1.0), 2))
        rise = _num(case, 'amplitude_m_s', 0.0, 30.0, 'Gust amplitude', 15.0)
        T = _num(case, 'rise_s', 0.5, 60.0, 'Rise time', 10.0)
        v = V + 0.5 * rise * (1 - np.cos(math.pi * np.clip((t - at) / T, 0.0, 1.0)))
        if case.get('with_direction', True) is False:
            return t, v, at, at + T, f'Coherent gust {V:.3g} + {rise:.3g} m/s', None
        turn = _sign(case) * wind_field.ecd_angle(V)
        direction = wind_field.direction_transient(t, turn, start_s=at, duration_s=T)
        return t, v, at, at + T, f'Coherent gust {V:.3g} + {rise:.3g} m/s, {turn:+.3g}°', direction
    if kind == 'edc':
        V = _num(case, 'speed_m_s', 1.0, 40.0, 'Wind speed', round(vr, 2))
        try:
            angle = wind_field.edc_angle(V, rotor_diameter_m=2 * P['radius'], hub_height_m=P['hub_height'], turbulence_class=P['turbulence_class'])
        except wind_field.WindFieldError as exc:
            raise ControlServiceError(str(exc)) from exc
        turn = _sign(case) * angle
        direction = wind_field.direction_transient(t, turn, start_s=at, duration_s=6.0)
        return t, np.full_like(t, V), at, at + 6.0, f'EDC {turn:+.3g}° at {V:.3g} m/s', direction
    if kind == 'direction_step':
        V = _num(case, 'speed_m_s', 1.0, 40.0, 'Wind speed', round(0.9 * vr, 2))
        turn = _num(case, 'change_deg', -180.0, 180.0, 'Direction change', 30.0)
        direction = np.where(t >= at, turn, 0.0)
        return t, np.full_like(t, V), at, at, f'Direction step {turn:+.3g}° at {V:.3g} m/s', direction
    if kind == 'turbulence':
        V = _num(case, 'speed_m_s', 1.0, 40.0, 'Mean wind speed', round(min(vr + 3, P['cut_out'] - 1), 2))
        model = case.get('model') or 'NTM'
        if model not in ('NTM', 'ETM'):
            raise ControlServiceError('Turbulence model must be NTM or ETM')
        seed = int(_num(case, 'seed', 0, 1e6, 'Seed', 1))
        width = min(2.1 * P['radius'], 1.9 * P['hub_height'])
        try:
            fld = wind_field.field({'hub_speed_m_s': V, 'hub_height_m': P['hub_height'], 'width_m': width, 'grid_points': 5,
                                    'duration_s': duration, 'dt_s': 0.1, 'seed': seed, 'components': 1, 'turbulence': model,
                                    'turbulence_class': P['turbulence_class']})
        except (wind_field.WindFieldError, ValueError, KeyError) as exc:
            raise ControlServiceError(f'Turbulence: {exc}') from exc
        coarse = np.arange(0.0, duration + 1e-9, 0.1)
        averaged = np.array([fld.rotor_average(float(x), P['radius'], rings=2, spokes=6) for x in coarse])
        return t, np.interp(t, coarse, averaged), 0.0, 0.0, f'Turbulence {model} {P["turbulence_class"]} at {V:.3g} m/s, seed {seed}', None
    times, speeds = case.get('times') or [], case.get('values') or []
    try:
        times, speeds = np.asarray(times, float), np.asarray(speeds, float)
    except (TypeError, ValueError) as exc:
        raise ControlServiceError('The wind table needs numbers') from exc
    if len(times) < 2 or len(times) != len(speeds) or np.any(np.diff(times) <= 0) or np.any(speeds <= 0):
        raise ControlServiceError('The wind table needs increasing times and positive speeds, as many of each')
    t = np.arange(float(times[0]), min(float(times[-1]), float(times[0]) + 900.0) + 1e-9, 0.05) - float(times[0])
    direction = None
    if case.get('directions') is not None:
        try:
            directions = np.asarray(case['directions'], float)
        except (TypeError, ValueError) as exc:
            raise ControlServiceError('The wind directions need numbers') from exc
        if directions.shape != times.shape or not np.all(np.isfinite(directions)):
            raise ControlServiceError('The wind table needs as many directions as times')
        direction = np.interp(t + float(times[0]), times, directions)
    return t, np.interp(t + float(times[0]), times, speeds), 0.0, 0.0, case.get('label') or 'Wind table', direction


# ------------------------------------------------------------------ yaw

def _wrap(angle):
    return (np.asarray(angle, float) + 180.0) % 360.0 - 180.0


def yaw_settings(d):
    y = d['yaw']
    strategy = y.get('strategy') or 'deadband'
    if strategy not in YAW_STRATEGIES:
        raise ControlServiceError(f'Yaw strategy must be one of {", ".join(YAW_STRATEGIES)}')
    threshold = _num(y, 'threshold_deg', 0.0, 90.0, 'Yaw threshold', YAW['threshold_deg'])
    return {'strategy': strategy, 'rate': _num(y, 'rate_deg_s', 0.01, 10.0, 'Yaw rate', YAW['rate_deg_s']), 'threshold': threshold,
            'stop': _num(y, 'stop_deg', 0.0, threshold, 'Yaw stop error (at most the threshold)', min(YAW['stop_deg'], threshold)),
            'averaging': _num(y, 'averaging_s', 0.5, 600.0, 'Yaw averaging time', YAW['averaging_s']),
            'kp': _num(y, 'kp_per_s', 0.0, 10.0, 'Yaw K_P', YAW['kp_per_s']), 'ki': _num(y, 'ki_per_s2', 0.0, 10.0, 'Yaw K_I', YAW['ki_per_s2'])}


def yaw(Y, t, direction):
    """Nacelle yaw [°] following the wind direction [°] on the time grid t, and the number of yaw starts."""
    dt = float(t[1] - t[0]) if len(t) > 1 else 0.05
    slow, fast = 1 - math.exp(-dt / Y['averaging']), 1 - math.exp(-dt / YAW_FAST_S)
    nacelle = np.empty(len(direction))
    psi = float(direction[0])
    e_slow = e_fast = integral = 0.0
    moving, sense, starts = False, 0.0, 0
    for i, theta in enumerate(direction):
        nacelle[i] = psi
        e = float(_wrap(theta - psi))
        e_slow += slow * (e - e_slow)
        e_fast += fast * (e - e_fast)
        rate = 0.0
        if Y['strategy'] == 'deadband':
            if not moving and abs(e_slow) > Y['threshold']:
                moving, sense, starts = True, math.copysign(1.0, e_slow), starts + 1
            elif moving and sense * e_fast < Y['stop']:
                moving, e_slow = False, e_fast  # the averaged error starts again from the aligned nacelle
            rate = sense * Y['rate'] if moving else 0.0
        elif Y['strategy'] == 'pi':
            command = Y['kp'] * e_fast + Y['ki'] * integral
            rate = min(max(command, -Y['rate']), Y['rate'])
            if rate == command or e_fast * command < 0:  # conditional integration: no wind-up at the rate limit
                integral += e_fast * dt
            now = abs(rate) > 0.1 * Y['rate']
            starts += int(now and not moving)
            moving = now
        psi += rate * dt
    return nacelle, starts


def _yaw_metrics(Y, t, direction, nacelle, starts, end):
    error = np.abs(_wrap(direction - nacelle))
    outside = np.where((t >= end) & (error > Y['threshold']))[0]
    settled = None if outside.size and outside[-1] == len(t) - 1 else float(t[outside[-1]] - end) if outside.size else 0.0
    return {'yaw_error_max_deg': float(error.max()), 'yaw_error_mean_abs_deg': float(error.mean()),
            'yaw_error_final_deg': float(error[-1]), 'yaw_travel_deg': float(np.abs(np.diff(nacelle)).sum()), 'yaw_starts': int(starts),
            'yaw_settling_s': settled, 'energy_loss_pct': None}


def _yaw_note(Y):
    if Y['strategy'] == 'off':
        return 'Yaw: none, the nacelle held where it starts.'
    if Y['strategy'] == 'deadband':
        return (f'Yaw: at {Y["rate"]:g} °/s when the yaw error averaged over {Y["averaging"]:g} s exceeds {Y["threshold"]:g}°, '
                f'stopping when the {YAW_FAST_S:g} s-filtered error falls below {Y["stop"]:g}° (the slow/fast filtered yaw-error '
                "logic of the yaw-rate mode of NREL's ROSCO controller).")
    return (f'Yaw: rate K_P e + K_I ∫e on the {YAW_FAST_S:g} s-filtered yaw error, K_P {Y["kp"]:g} 1/s, K_I {Y["ki"]:g} 1/s², '
            f'saturated at {Y["rate"]:g} °/s.')


def _with_yaw(t, s, times, speeds, direction, nacelle):
    """The recorded signals with the yaw on the simulation's time grid; wind_speed the free wind, wind_normal what the rotor saw."""
    if direction is None:
        return s
    seen = {'wind_direction': np.interp(t, times, direction), 'nacelle_yaw': np.interp(t, times, nacelle)}
    return {**s, **seen, 'yaw_error': _wrap(seen['wind_direction'] - seen['nacelle_yaw']), 'wind_normal': s['wind_speed'],
            'wind_speed': np.interp(t, times, speeds)}


# ------------------------------------------------------------------ simulation

def _simulate(P, d, times, speeds, controller, cancelled=None):
    V0 = float(speeds[0])
    op = _operating(P, V0)
    tau = _num(d, 'pitch_actuator_s', 0.0, 2.0, 'Pitch actuator time constant')
    low = _num(d, 'pitch_min_deg', -10.0, 30.0, 'Fine pitch', 0.0)
    high = _num(d, 'pitch_max_deg', low + 1, 95.0, 'Feather pitch', float(P['pitch'][-1]))
    rate = _num(d, 'pitch_rate_deg_s', 0.1, 50.0, 'Pitch rate limit', 8.0)
    k = d.get('torque_gain_nms2') or P['k_optimum']
    beta0 = min(max(float(op['pitch']), low), high)
    elements = [{'element': 'source', 'output': 'wind_speed', 'kind': 'table', 'times': times.tolist(), 'values': speeds.tolist()},
                {'element': 'torque_law', 'input': 'rotor_speed', 'output': 'gen_torque', 'k': float(k), 'rated_torque_nm': P['rated_torque']}]
    if controller['kind'] == 'pi':
        elements.append({'element': 'pid', 'output': 'pitch_command', 'measurement': 'rotor_speed', 'setpoint': P['omega'],
                         'kp': controller['kp'], 'ki': controller['ki'], 'min': low, 'max': high, 'reverse': True, 'offset': beta0})
    else:
        points = controller['points']
        elements.append({'element': 'state_feedback', 'full_state': True, 'measurements': ['rotor_speed', 'pitch'],
                         'integral_signals': ['rotor_speed'], 'inputs': [{'signal': 'pitch_command', 'min': low, 'max': high}],
                         'schedule_signal': 'wind_speed' if len(points) > 1 else None, 'points': points})
    elements += [{'element': 'actuator', 'input': 'pitch_command', 'output': 'pitch', 'kind': 'first_order' if tau > 0 else 'ideal',
                  'time_constant_s': tau or 0.1, 'rate_limit': rate, 'min': low, 'max': high, 'initial': beta0},
                 {'element': 'rotor_plant', 'wind': 'wind_speed', 'generator_torque': 'gen_torque', 'pitch': 'pitch', 'speed': 'rotor_speed',
                  'aero_torque': 'aero_torque', 'power': 'power', 'thrust': 'thrust', 'tsr': 'tsr', 'radius_m': P['radius'],
                  'density_kg_m3': P['density'], 'inertia_kg_m2': P['inertia'], 'generator_efficiency': P['eta'],
                  'tsr_grid': P['tsr'].tolist(), 'pitch_grid': P['pitch'].tolist(), 'cp': P['cp'].tolist(), 'ct': P['ct'].tolist(),
                  'initial_speed_rad_s': float(op['rotor_speed']), 'substeps': 2}]
    try:
        t, signals = control.simulate(elements, duration=float(times[-1]), dt=DT,
                                      initial={'pitch': beta0, 'pitch_command': beta0, 'gen_torque': float(op['gen_torque'])},
                                      record=['wind_speed', 'rotor_speed', 'pitch', 'pitch_command', 'power', 'gen_torque', 'thrust'],
                                      cancelled=cancelled)
    except control.ControlError as exc:
        raise ControlServiceError(str(exc)) from exc
    return t, signals, rate, (low, high)


def _metrics(P, t, s, start, end, kind, rate, limits):
    omega = P['omega']
    speed, pitch, power, wind = s['rotor_speed'], s['pitch'], s['power'], s['wind_speed']
    after = t >= start
    # regulation above rated: from the moment the speed first reaches rated after the event (the climb to it is no error)
    reached = np.maximum.accumulate(after & (speed >= omega))
    above = after & (wind >= P['v_rated']) & reached
    pitch_rate = np.abs(np.diff(pitch)) / DT if len(pitch) > 1 else np.zeros(1)
    out = {'overshoot_pct': float(max(0.0, (speed[after].max() - omega) / omega * 100)) if after.any() else None,
           'speed_error_max_pct': float(np.max(np.abs(speed[above] - omega)) / omega * 100) if above.any() else None,
           'speed_std_pct': float(np.std(speed[above]) / omega * 100) if above.sum() > 1 else None,
           'peak_power_pct': float(power.max() / P['rated_power'] * 100), 'pitch_rate_max_deg_s': float(pitch_rate.max()),
           'pitch_max_deg': float(pitch.max()), 'final_pitch_deg': float(pitch[-1]), 'thrust_max_n': float(s['thrust'].max()),
           'rate_limited': bool(pitch_rate.max() >= 0.98 * rate), 'at_feather': bool(pitch.max() >= limits[1] - 1e-6),
           'settling_s': None}
    if kind in ('step', 'ramp', 'eog', 'coherent_gust') and wind[-1] >= P['v_rated']:
        outside = np.where((t >= end) & (np.abs(speed - omega) > 0.02 * omega))[0]
        out['settling_s'] = float(t[outside[-1]] - end) if outside.size else 0.0
    return out


def _series(t, s):
    stride = max(1, len(t) // 600)
    keys = ('wind_speed', 'wind_normal', 'wind_direction', 'nacelle_yaw', 'yaw_error', 'rotor_speed', 'pitch', 'pitch_command', 'power',
            'gen_torque', 'thrust')
    return [{'time_s': float(t[i]), **{k: float(s[k][i]) for k in keys if k in s}} for i in range(0, len(t), stride)]


def _cases(d):
    winds = d.get('winds')
    if winds is None:
        winds = WINDS
    if not isinstance(winds, list):
        raise ControlServiceError('winds must be a list')
    cases = []
    for i, case in enumerate(winds):
        if not isinstance(case, dict):
            raise ControlServiceError('Each wind must be an object')
        case = dict(case)
        case.setdefault('id', f'wind-{i + 1}')
        if case.get('kind') == 'step':  # the single step of earlier versions
            case.setdefault('from_m_s', None)
            case['from_m_s'] = case['from_m_s'] if case['from_m_s'] is not None else d.get('wind_start_m_s')
            case['to_m_s'] = case.get('to_m_s') if case.get('to_m_s') is not None else d.get('wind_end_m_s')
        cases.append(case)
    return cases


def dynamics(spec, config, cancelled=None, design_only=False):
    """The controller (gains, margins, poles) and, unless ``design_only``, its response to every enabled reference wind."""
    d = settings(config)
    architecture = d.get('architecture') or 'pi'
    if architecture not in ('pi', 'lqr'):
        raise ControlServiceError('architecture must be pi or lqr')
    P = plant(spec, config, cancelled)
    pi = _pi(P, d)
    result = {'architecture': architecture, 'pi': pi['summary'],
              'plant': {'rated_rpm': P['rpm_rated'], 'rated_wind_speed_m_s': P['v_rated'], 'rotor_inertia_kg_m2': P['inertia'],
                        'torque_gain_nms2': float(d.get('torque_gain_nms2') or P['k_optimum']), 'torque_gain_optimum_nms2': P['k_optimum'],
                        'rated_torque_nm': P['rated_torque'], 'cp_max': P['cp_max'], 'tsr_optimum': P['tsr_optimum'],
                        'pitch_actuator_s': float(d.get('pitch_actuator_s') or 0.0), 'pitch_rate_deg_s': float(d.get('pitch_rate_deg_s') or 8.0)}}
    controller = {'kind': 'pi', 'kp': pi['kp'], 'ki': pi['ki']}
    if architecture == 'lqr':
        points, summary = _lqr(P, d)
        result['lqr'] = summary
        controller = {'kind': 'lqr', 'points': points}
    if design_only:
        return result
    cases = [c for c in _cases(d) if c.get('enabled', True)]
    if not cases:
        raise ControlServiceError('Tick at least one reference wind')
    if len(cases) > MAX_CASES:
        raise ControlServiceError(f'At most {MAX_CASES} reference winds at once')
    baseline = architecture == 'lqr' and d['lqr'].get('compare_baseline')
    Y = yaw_settings(d)
    out, yawed = [], False
    for case in cases:
        times, speeds, direction, start, end, label = _wind(P, case)
        nacelle, yaw_values, effective = None, {}, speeds
        if direction is not None:
            yawed = True
            nacelle, starts = yaw(Y, times, direction)
            # the rotor sees the wind component normal to the disc
            effective = speeds * np.maximum(np.cos(np.radians(_wrap(direction - nacelle))), 0.0)
            yaw_values = _yaw_metrics(Y, times, direction, nacelle, starts, end)
        t, s, rate, limits = _simulate(P, d, times, effective, controller, cancelled)
        if direction is not None:
            ta, sa, _, _ = _simulate(P, d, times, speeds, controller, cancelled)
            aligned = float(np.trapezoid(sa['power'], ta))
            yaw_values['energy_loss_pct'] = (aligned - float(np.trapezoid(s['power'], t))) / aligned * 100 if aligned > 0 else None
        entry = {'id': str(case['id']), 'kind': case['kind'], 'label': label,
                 'values': {**_metrics(P, t, s, start, end, case['kind'], rate, limits), **yaw_values},
                 'series': _series(t, _with_yaw(t, s, times, speeds, direction, nacelle)), 'event_s': start}
        if baseline:
            tb, sb, _, _ = _simulate(P, d, times, effective, {'kind': 'pi', 'kp': pi['kp'], 'ki': pi['ki']}, cancelled)
            entry['baseline'] = {'values': _metrics(P, tb, sb, start, end, case['kind'], rate, limits),
                                 'series': _series(tb, _with_yaw(tb, sb, times, speeds, direction, nacelle))}
        out.append(entry)
    first = out[0]
    step = next((c for c in out if c['kind'] == 'step'), None)
    loop_used = pi['summary']['loop'] if architecture == 'pi' else min(result['lqr']['points'], key=lambda p: abs(p['wind_m_s'] - pi['design_wind_m_s']))
    derivatives = pi['derivatives']
    first_values = first['values']
    values = {'rated_rpm': P['rpm_rated'], 'rated_wind_speed_m_s': P['v_rated'], 'rotor_inertia_kg_m2': P['inertia'],
              'dQ_dpitch_nm_per_deg': float(derivatives['dQ_dbeta']), 'dQ_domega_nms': float(derivatives['dQ_domega']),
              'kp_deg_per_rad_s': pi['kp'], 'ki_deg_per_rad': pi['ki'], 'kp_deg_per_rpm': pi['summary']['kp_deg_per_rpm'],
              'ki_deg_per_rpm_s': pi['summary']['ki_deg_per_rpm_s'], 'pitch_loop_crossover_rad_s': loop_used.get('crossover_rad_s'),
              'pitch_loop_phase_margin_deg': loop_used.get('phase_margin_deg'), 'pitch_loop_gain_margin_db': loop_used.get('gain_margin_db'),
              'closed_loop_damping_min': loop_used.get('damping_min'),
              'rotor_speed_overshoot_pct': first_values['overshoot_pct'], 'settling_time_s': first_values['settling_s'],
              'final_pitch_deg': first_values['final_pitch_deg'], 'steady_pitch_deg': float(pi['op']['pitch']),
              'max_power_ratio': first_values['peak_power_pct'] / 100, 'pitch_rate_max_deg_s': first_values['pitch_rate_max_deg_s'],
              'speed_error_max_pct': first_values['speed_error_max_pct'], 'case': first['label']}
    if step:
        step_values = next(c for c in _cases(d) if str(c['id']) == step['id'])
        values['wind_start_m_s'] = float(step['series'][0]['wind_speed'])
        values['wind_end_m_s'] = float(step['series'][-1]['wind_speed'])
        values['step_time_s'] = float(step_values.get('at_s') or 10.0)
    notes = [('LQR on rotor speed and pitch with integral action on the rotor speed, '
              f'{len(result["lqr"]["points"])} design points above rated scheduled on the wind speed (the wind speed taken as known, '
              'as from a wind-speed estimator)' if architecture == 'lqr' else
              f'Pitch PI K_P {pi["summary"]["kp_deg_per_rpm"]:.4g} °/rpm, K_I {pi["summary"]["ki_deg_per_rpm_s"]:.4g} °/(rpm·s)'
              + (' given by hand' if pi['summary']['manual'] else f' from the rotor linearised at {pi["design_wind_m_s"]:g} m/s '
                 f'(∂Q/∂β = {derivatives["dQ_dbeta"]:.4g} N·m/°, Jonkman et al. 2009)') + ', no gain scheduling')
             + f'; kΩ² torque law (k = {result["plant"]["torque_gain_nms2"]:.4g} N·m·s²) capped at the rated torque '
             f'{P["rated_torque"]:.4g} N·m; first-order pitch actuator {d.get("pitch_actuator_s") or 0:g} s, '
             f'rate limit {d.get("pitch_rate_deg_s") or 8:g} °/s.',
             'Rigid rotor and drivetrain on the low-speed shaft, quasi-steady aerodynamics, uniform wind over the rotor (rotor average '
             'for turbulence); tower motion, blade flexibility, the skewed wake of a yawed rotor and shear need the aeroelastic turbine '
             'of the Workflow.',
             *P['notes']]
    if yawed:
        notes += [_yaw_note(Y), 'With a yaw error γ the rotor sees the wind component normal to the disc, V cos γ (power below rated '
                  '∝ cos³ γ); measured and LES-fitted losses are milder, about cos^1.8–3 γ (1.88 in Gebraad et al., Wind Energy 19, '
                  '2016). The energy loss is against the same wind with the nacelle aligned.']
    result['yaw'] = {'strategy': Y['strategy']}
    margin = loop_used.get('phase_margin_deg')
    if margin is not None and margin < 45:
        notes.append(f'Phase margin {margin:.0f}° below 45°: lower the gains (or, for the PI, the bandwidth) or raise the damping')
    if not loop_used.get('stable', True):
        notes.append('The linearised closed loop is unstable at the design wind speed')
    for c in out:
        if c['values']['rate_limited']:
            notes.append(f'{c["label"]}: the pitch rate reaches the {d.get("pitch_rate_deg_s") or 8:g} °/s limit')
    result.update({'values': values, 'series': first['series'], 'cases': out, 'notes': notes})
    return result


def design(spec, config, cancelled=None):
    return dynamics(spec, config, cancelled, design_only=True)
