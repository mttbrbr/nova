"""Flight control of helicopter-type drones (single rotor with a tail rotor, coaxial, tandem) in the drone Dynamics section.

The plant and controllers are ``nova.physics.helicopter_dynamics``; the rotor head is the one of System · Rotor head
(``config['rotor_head']``), the controller settings are ``config['helicopter_control']``, the scenario is the drone
scenario (steps or waypoints, side gust). ``design`` gives the controller alone (gains, LQR matrices, margins, poles), fast
enough to follow every edit; ``flight`` flies the scenario.
"""
import copy
import json
import math
from collections import OrderedDict

import numpy as np

from nova.physics import control, drone, helicopter, rotors
from nova.physics import helicopter_dynamics as hd

_MODELS = OrderedDict()
MAX_POINTS = 1200
SERIES = ('north', 'east', 'altitude', 'roll', 'pitch', 'yaw', 'roll_rate', 'pitch_rate', 'yaw_rate', 'thrust', 'mixer_saturated',
          'north_ref', 'east_ref', 'altitude_ref', 'yaw_ref', 'wind_east', 'collective', 'longitudinal', 'lateral', 'pedal',
          'collective_cmd', 'longitudinal_cmd', 'lateral_cmd', 'pedal_cmd', 'flap_lon', 'flap_lat', 'flapping', 'tail_thrust')
PEDAL = {'single': 'tail-rotor collective', 'coaxial': 'differential collective', 'tandem': 'differential lateral cyclic'}
LONGITUDINAL = {'single': 'longitudinal cyclic', 'coaxial': 'longitudinal cyclic', 'tandem': 'differential collective'}


class HelicopterFlightError(ValueError):
    pass


def settings(config):
    c = copy.deepcopy(hd.CONTROL)
    given = config.get('helicopter_control') or {}
    c.update({k: v for k, v in given.items() if k not in ('goals', 'lqr', 'manual')})
    c['goals'] = {**hd.GOALS, **(given.get('goals') or {})}
    c['manual'] = dict(given.get('manual') or {})
    c['lqr'] = {**hd.LQR, **(given.get('lqr') or {})}
    c['lqr']['advanced'] = {**hd.LQR['advanced'], **(c['lqr'].get('advanced') or {})}
    if c.get('architecture') not in ('pid', 'lqr'):
        raise HelicopterFlightError('The architecture must be pid or lqr')
    return c


def _model(config, canonical, airfoil, c):
    """Rotor head analysis and plant constants; cached on everything they depend on."""
    from nova.application.drone import HELICOPTER_LAYOUTS, _vehicle, propeller_spec
    layout = HELICOPTER_LAYOUTS.get((config.get('vehicle') or {}).get('configuration'))
    if layout is None:
        raise HelicopterFlightError('The helicopter flight control is for single-rotor, coaxial and tandem vehicles')
    spec, notes = propeller_spec(config, canonical, airfoil)
    plant_keys = {k: c.get(k) for k in ('servo_rate_deg_s', 'pedal_min_deg', 'pedal_max_deg')}
    key = json.dumps([spec, config.get('rotor_head'), config.get('vehicle'), config.get('motor'), config.get('battery'), plant_keys],
                     sort_keys=True, default=str)
    if key in _MODELS:
        _MODELS.move_to_end(key)
        return _MODELS[key]
    _, rotor, fluid = rotors.build(spec)
    vehicle = _vehicle(config)
    blade = {'radius_m': float(rotor.tip_radius_m), 'blades': int(rotor.blades),
             'stations': [{'radius_m': float(r), 'chord_m': float(ch), 'twist_deg': float(t)}
                          for r, ch, t in zip(rotor.radius_m, rotor.chord_m, rotor.twist_deg)]}
    head = config.get('rotor_head') or {}
    analysis = helicopter.analyse(blade, head, vehicle['mass_kg'], layout, vehicle['inertia_kg_m2'], fluid.density_kg_m3)
    m = hd.build_model(blade, head, analysis, vehicle['mass_kg'], vehicle['inertia_kg_m2'], vehicle['drag_area_m2'], layout,
                       fluid.density_kg_m3, c)
    t = hd.trim(m)
    lin = hd.linearise(m, t)
    der = hd.derivatives(lin)
    out = {'model': m, 'trim': t, 'lin': lin, 'der': der, 'layout': layout, 'analysis': analysis, 'vehicle': vehicle,
           'notes': notes + [n for n in analysis['notes'] if 'Rotor speed' in n or 'Blade mass' in n]}
    _MODELS[key] = out
    while len(_MODELS) > 6:
        _MODELS.popitem(last=False)
    return out


def _matrix(value, shape, name):
    try:
        M = np.asarray(value, float)
    except (TypeError, ValueError) as exc:
        raise HelicopterFlightError(f'{name}: numbers only') from exc
    if M.shape != shape or not np.all(np.isfinite(M)):
        raise HelicopterFlightError(f'{name} must be a {shape[0]}×{shape[1]} matrix of numbers')
    return M


def _pid(P, c):
    reference, decouple, goals = hd.pid_gains(P['der'], c['goals'])
    manual = c.get('gains') == 'manual'
    used = dict(reference)
    if manual:
        for key, _, _, scale in hd.PID_GAINS:
            value = c['manual'].get(key)
            if value is None:
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise HelicopterFlightError(f'Gain {key} must be a number')
            used[key] = float(value) / scale
    rows = [{'key': key, 'label': label, 'unit': unit, 'value': used[key] * scale, 'reference': reference[key] * scale,
             'manual': manual and c['manual'].get(key) is not None} for key, label, unit, scale in hd.PID_GAINS]
    return used, decouple, {'manual': manual, 'gains': rows, 'goals': goals, 'decoupling': np.asarray(decouple).tolist()}


def _lqr(P, c):
    q = c['lqr']
    A, B = hd.lqr_model(P['lin'])
    Q0, R0, factor = hd.lqr_weights(P['model'], q)
    advanced = q['advanced']
    Q = _matrix(advanced['Q'], (20, 20), 'Q') if advanced.get('Q') is not None else Q0
    R = _matrix(advanced['R'], (4, 4), 'R') if advanced.get('R') is not None else R0
    scale = max(1.0, float(np.abs(Q).max()))
    if not np.allclose(Q, Q.T, atol=1e-12 * scale):
        raise HelicopterFlightError('Q must be symmetric')
    if np.linalg.eigvalsh((Q + Q.T) / 2).min() < -1e-9 * scale:
        raise HelicopterFlightError('Q must be positive semi-definite (no negative eigenvalue)')
    if np.linalg.eigvalsh((R + R.T) / 2).min() <= 0 or not np.allclose(R, R.T):
        raise HelicopterFlightError('R must be symmetric and positive definite')
    try:
        optimal = hd.lqr_gain(A, B, Q, R)
    except hd.HelicopterDynamicsError as exc:
        raise HelicopterFlightError(str(exc)) from exc
    K = _matrix(advanced['K'], (4, 20), 'K') if advanced.get('K') is not None else optimal
    design_poles = np.linalg.eigvals(A - B @ K)
    return K, {'states': list(hd.LQR_STATES), 'units': list(hd.LQR_UNITS), 'inputs': list(hd.AXES), 'Q': Q.tolist(), 'R': R.tolist(),
               'K': K.tolist(), 'K_optimal': optimal.tolist(), 'Q_weights': Q0.tolist(), 'R_weights': R0.tolist(),
               'Q_manual': advanced.get('Q') is not None, 'R_manual': advanced.get('R') is not None, 'K_manual': advanced.get('K') is not None,
               'goal_factor': factor, 'design_stable': bool(np.all(design_poles.real < 0))}


def _controller(P, c, architecture, dt):
    """The controller for the simulation, its linear form for the loops, and its summary."""
    n = P['lin']['A'].shape[0]
    gains, decouple, pid = _pid(P, c)
    out = {'pid': pid}
    if architecture == 'lqr':
        K, out['lqr'] = _lqr(P, c)
        sim = hd.HelicopterLQR(K, P['trim'], c)
        linear = hd.HelicopterLQR.linear(K, n)
    else:
        sim = hd.HelicopterPID(gains, decouple, P['trim'], c, dt)
        linear = hd.HelicopterPID.linear(gains, decouple, n, P['lin']['nr'], dt)
    return sim, linear, out


def _design(P, c, architecture, dt):
    sim, (Ac, Bc, Cc, Dc), out = _controller(P, c, architecture, dt)
    analysis = hd.analyse_loops(P['lin']['A'], P['lin']['B'], Ac, Bc, Cc, Dc, dt)
    m, t, der = P['model'], P['trim'], P['der']
    a = P['analysis']['values']
    deg = math.pi / 180
    out.update({'architecture': architecture, 'layout': P['layout'], **analysis,
                'trim': {'collective_deg': math.degrees(t['u'][0]), 'longitudinal_deg': math.degrees(t['u'][1]), 'lateral_deg': math.degrees(t['u'][2]),
                         'pedal_deg': math.degrees(t['u'][3]), 'roll_deg': math.degrees(t['roll']), 'pitch_deg': math.degrees(t['pitch'])},
                'derivatives': {'Zw_per_s': der['Zw'], 'Lp_per_s': der['Lp'], 'Mq_per_s': der['Mq'], 'Nr_per_s': der['Nr'],
                                'Mu_rad_per_m_s': der['Mu'], 'Lv_rad_per_m_s': der['Lv'],
                                'heave_per_deg_m_s2': -float(der['M'][0, 0]) * deg, 'roll_per_deg_rad_s2': float(der['M'][1, 1]) * deg,
                                'pitch_per_deg_rad_s2': float(der['M'][2, 2]) * deg, 'yaw_per_deg_rad_s2': float(der['M'][3, 3]) * deg,
                                'pitch_from_lateral_ratio': float(der['M'][2, 1] / der['M'][1, 1]) if der['M'][1, 1] else None,
                                'yaw_from_collective_ratio': float(der['M'][3, 0] / der['M'][0, 0]) if der['M'][0, 0] else None},
                'plant': {'servo_bandwidth_hz': m['servo_hz'], 'servo_rate_deg_s': math.degrees(m['rate']),
                          'collective_range_deg': [math.degrees(x) for x in m['collective']], 'cyclic_max_deg': math.degrees(m['cyclic']),
                          'pedal_range_deg': [math.degrees(x) for x in m['pedal']], 'flap_time_constant_s': a['flap_time_constant_s'],
                          'cross_coupling_deg': a['cross_coupling_deg'], 'rotor_rpm': a['rotor_rpm'], 'mass_kg': m['mass'],
                          'inertia_kg_m2': m['J'], 'pedal': PEDAL[P['layout']], 'longitudinal': LONGITUDINAL[P['layout']],
                          'flybar': bool(m['flybar'])}})
    return sim, out


def margins_of(d):
    """The loop margins flattened (per input), with the names of the multirotor result for the shared cards."""
    out = {}
    for axis, loop in d['loops'].items():
        out[f'{axis}_phase_margin_deg'] = loop['phase_margin_deg']
        out[f'{axis}_gain_margin_db'] = loop['gain_margin_db']
        out[f'{axis}_crossover_hz'] = loop['crossover_hz']
    for alias, axis in (('roll_rate', 'lateral'), ('pitch_rate', 'longitudinal'), ('yaw_rate', 'pedal'), ('altitude', 'collective')):
        for k in ('phase_margin_deg', 'gain_margin_db', 'crossover_hz'):
            out[f'{alias}_{k}'] = d['loops'][axis][k]
    out.update({'closed_loop_stable': d['stable'], 'closed_loop_damping_min': d['damping_min'], 'slowest_pole_real': d['slowest_pole_real']})
    return out


def _wrap(call):
    from nova.application.drone import DroneServiceError
    try:
        return call()
    except (HelicopterFlightError, hd.HelicopterDynamicsError, helicopter.HelicopterError, drone.DroneError, control.ControlError,
            ValueError, KeyError) as exc:
        raise DroneServiceError(str(exc)) from exc


def design(config, canonical=None, airfoil=None):
    """The controller alone (gains, LQR matrices, loop margins, closed-loop poles), without flying: follows every edit."""
    def run():
        c = settings(config)
        P = _model(config, canonical, airfoil, c)
        dt = float({**_scenario_defaults(), **(config.get('scenario') or {})}['dt_s'])
        _, out = _design(P, c, c['architecture'], dt)
        return out
    return _wrap(run)


def _scenario_defaults():
    from nova.application.drone import SCENARIO
    return SCENARIO


def flight(config, canonical=None, airfoil=None, cancelled=None, compare=False):
    out = _wrap(lambda: _flight(config, canonical, airfoil, cancelled))
    if compare:
        c = settings(config)
        other = 'lqr' if c['architecture'] == 'pid' else 'pid'
        twin = _wrap(lambda: _flight(config, canonical, airfoil, cancelled, other))
        keep = ('time_s', 'north', 'east', 'altitude', 'roll', 'pitch', 'yaw', 'collective', 'longitudinal', 'lateral', 'pedal')
        out['comparison'] = {'architecture': other, 'series': {k: twin['series'][k] for k in keep}, 'metrics': twin['metrics'],
                             'margins': twin['margins']}
    return out


def _flight(config, canonical, airfoil, cancelled, architecture=None):
    from nova.application.drone import _peak, _sources
    c = settings(config)
    architecture = architecture or c['architecture']
    P = _model(config, canonical, airfoil, c)
    scenario, items = _sources(config.get('scenario'))
    dt, duration = float(scenario['dt_s']), float(scenario['duration_s'])
    if not 0 < dt <= 0.02 or not 0 < duration <= 120:
        raise HelicopterFlightError('Scenario: time step 0–0.02 s and duration up to 120 s')
    controller, d = _design(P, c, architecture, dt)
    plant = hd.HelicopterPlant(P['model'], P['trim'], scenario['altitude_m'], (scenario.get('initial') or {}).get('yaw_deg', 0.0))
    sources = control.build(items)
    times, s = hd.simulate(plant, controller, sources, duration, dt, SERIES, cancelled)
    stride = max(1, len(times) // MAX_POINTS)
    series = {'time_s': times[::stride].tolist(), **{k: v[::stride].tolist() for k, v in s.items()}}
    north = s['north']
    if scenario.get('kind', 'steps') == 'waypoints':
        error = np.sqrt((north - s['north_ref'])**2 + (s['east'] - s['east_ref'])**2 + (s['altitude'] - s['altitude_ref'])**2)
        metrics = {'north_overshoot_pct': None, 'north_settling_s': None, 'tracking_error_rms_m': float(np.sqrt(np.mean(error**2))),
                   'tracking_error_max_m': float(error.max()), 'final_position_error_m': float(error[-1])}
    else:
        target = scenario['north_step_m']
        after = times >= scenario['north_step_time_s']
        reached = np.where(after & (np.abs(north - target) <= 0.1 * abs(target or 1)))[0]
        metrics = {'north_overshoot_pct': max(0.0, float((north.max() - target) / abs(target) * 100)) if target else 0.0,
                   'north_settling_s': float(times[reached[0]] - scenario['north_step_time_s']) if reached.size else None}
    flap = s['flapping']
    metrics.update({'gust_drift_m': _peak(s['east'] - s['east_ref'], times >= scenario['gust_time_s']) if scenario['gust_east_m_s'] else 0.0,
                    'max_tilt_deg': float(np.max(np.hypot(s['roll'], s['pitch']))), 'heading_final_deg': float(s['yaw'][-1]),
                    'altitude_error_max_m': float(np.abs(s['altitude'] - s['altitude_ref']).max()),
                    'saturation_pct': float(np.mean(s['mixer_saturated']) * 100), 'flapping_max_deg': float(flap.max()),
                    'collective_range_deg': [float(s['collective'].min()), float(s['collective'].max())],
                    'cyclic_max_deg': float(np.max(np.hypot(s['longitudinal'], s['lateral']))),
                    'pedal_range_deg': [float(s['pedal'].min()), float(s['pedal'].max())]})
    layout = P['layout']
    notes = list(P['notes'])
    notes.append(('LQR on the hover model (rigid body and servo positions, rotor states quasi-steady) with integral action on '
                  'position and heading' if architecture == 'lqr' else
                  'PID cascade: position → velocity → attitude → body rate → cyclic and pedal, altitude → collective, decoupled by '
                  'the inverse of the hover control matrix' + (' (gains given by hand)' if d['pid']['manual'] else ' (gains from the bandwidths)'))
                 + f'; pitch by {LONGITUDINAL[layout]}, yaw by {PEDAL[layout]}; servos {P["model"]["servo_hz"]:g} Hz, '
                 f'{math.degrees(P["model"]["rate"]):g} °/s.')
    notes.append('6-DOF rigid body with disc rotors: blade-element and momentum thrust, first-order flapping and thrust lag (flap time '
                 'constant), hub moments from the rotor head (Padfield 2007, ch. 3–4; Johnson 2013, ch. 3 and 5). Not modelled: '
                 'rotor-speed dynamics, gyroscopic flap–rate coupling, rotor–fuselage and rotor–rotor interaction, vortex-ring '
                 'state, ground effect.')
    if scenario.get('failure_motor'):
        notes.append('Motor failure is not simulated for helicopters (engine failure and autorotation are out of scope): the scenario '
                     'flies with the rotors intact.')
    for axis, loop in d['loops'].items():
        if loop['phase_margin_deg'] is not None and loop['phase_margin_deg'] < 30:
            notes.append(f'{axis.capitalize()} loop phase margin {loop["phase_margin_deg"]:.0f}° below 30°: lower that loop\'s gains or bandwidth')
    if not d['stable']:
        notes.append('The linearised closed loop is unstable at hover')
    if metrics['saturation_pct'] > 5:
        notes.append(f'Servos at a position or rate limit {metrics["saturation_pct"]:.0f} % of the time')
    return {'series': series, 'metrics': metrics, 'margins': margins_of(d), 'notes': notes, 'scenario': scenario,
            'rotors': len(P['model']['rotors']), 'architecture': architecture, 'helicopter': d}
