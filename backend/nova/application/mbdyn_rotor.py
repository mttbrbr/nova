"""Aeroelastic check of a helicopter rotor head with MBDyn, next to the closed-form model.

Builds the MBDyn case (``nova.physics.mbdyn_case``) from the blade, the rotor-head settings and the vehicle mass, runs it
through the MBDyn integration configured in Settings → Integrations (``nova.adapters.mbdyn``; MBDyn is GPL 2.1 software
installed independently and only executed) and compares the results with ``nova.physics.helicopter.analyse``.

Trim: in hover, cyclic and forward flight the collective is adjusted until the rotors carry the closed-form thrust (the
weight share of each rotor) within ``trim_tolerance_pct``. First step from the blade-element–momentum slope in hover
(uniform inflow, Leishman ch. 3): dC_T/dθ₇₅ = (σa/6) / (1 + σa/(16 λ)); then secant steps on the MBDyn runs. The cyclic is
left as given (the flapping is what is compared); the ground-resonance case is not trimmed.
"""
import json
import math
import shutil
import uuid

from nova.physics import helicopter, mbdyn_case

OPTIONS = {'case': 'hover', 'revolutions': None, 'steps_per_revolution': 72, 'cyclic_deg': [0.0, 2.0], 'inflow': 'uniform',
           'segments': 4, 'gauss_points': 5, 'timeout_seconds': 1800.0, 'integration_id': '',
           'trim': True, 'trim_tolerance_pct': 1.0, 'trim_runs': 5, 'wake': 'momentum'}
WAKES = ('momentum', 'dust')   # rotor inflow: MBDyn's momentum element, or the DUST free wake (``dust_rotor``)
TRIMMED = ('hover', 'cyclic', 'forward')
CASE_LABELS = {'hover': 'Hover', 'cyclic': 'Cyclic step', 'forward': 'Forward flight', 'ground_resonance': 'Ground resonance'}


class MBDynRunError(ValueError):
    pass


def integration(chosen=None):
    """The MBDyn integration named by `chosen`, else the first one configured."""
    from nova.infrastructure import library
    records = [r for r in library.list_records('integration') if r.get('adapter_id') == 'mbdyn']
    found = next((r for r in records if r['id'] == chosen), None) if chosen else (records[0] if records else None)
    if found is None:
        raise MBDynRunError('No MBDyn integration is configured: add the MBDyn executable in Settings → Integrations')
    return found


def options(raw):
    o = {**OPTIONS, **(raw or {})}
    if o['case'] not in mbdyn_case.CASES:
        raise MBDynRunError(f'case must be one of {", ".join(mbdyn_case.CASES)}')
    cyclic = o.get('cyclic_deg') or [0.0, 0.0]
    if not isinstance(cyclic, (list, tuple)) or len(cyclic) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in cyclic):
        raise MBDynRunError('cyclic_deg must be [θ1c, θ1s] in degrees')
    if o['case'] == 'cyclic' and not any(cyclic):
        raise MBDynRunError('Give a cyclic pitch for the cyclic case')
    o['cyclic_deg'] = [float(x) for x in cyclic]
    tolerance, runs = o.get('trim_tolerance_pct'), o.get('trim_runs')
    if isinstance(tolerance, bool) or not isinstance(tolerance, (int, float)) or not 0.1 <= tolerance <= 10:
        raise MBDynRunError('trim_tolerance_pct must be 0.1–10')
    if isinstance(runs, bool) or not isinstance(runs, int) or not 2 <= runs <= 10:
        raise MBDynRunError('trim_runs must be 2–10')
    o['trim'] = bool(o.get('trim'))
    if o.get('wake') not in WAKES:
        raise MBDynRunError(f'wake must be one of {", ".join(WAKES)}')
    if o['wake'] == 'dust' and o['case'] not in ('hover', 'forward'):
        raise MBDynRunError('The DUST free wake runs the hover and forward-flight cases')
    return o


def thrust_slope(values, head, density, radius_m):
    """dT/dθ₇₅ (N/rad) of one rotor in hover, blade element and uniform momentum inflow: (σa/6)/(1 + σa/(16 λ)) ρA(ΩR)²."""
    a = helicopter.settings(head)['lift_slope_per_rad']
    sigma, lam = values['solidity'], max(values['inflow_ratio'], 1e-3)
    return sigma * a / 6 / (1 + sigma * a / (16 * lam)) * density * math.pi * radius_m**2 * values['tip_speed_m_s']**2


def next_collective(history, target, slope):
    """Next collective (rad) from the runs so far [(θ, thrust)]: secant on the last two, else the given slope."""
    theta, thrust = history[-1]
    if len(history) > 1:
        (t0, f0), (t1, f1) = history[-2], history[-1]
        if abs(t1 - t0) > 1e-9 and (f1 - f0) / (t1 - t0) > 0.1 * slope:
            slope = (f1 - f0) / (t1 - t0)
    step = (target - thrust) / slope
    return theta + max(-math.radians(4), min(math.radians(4), step))


def _pct(a, b):
    return (a - b) / abs(b) * 100 if a is not None and b not in (None, 0) else None


def comparison(result, closed, case, omega, forward=None):
    """Rows quantity · MBDyn · closed form · difference (%). The natural frequencies are those without aerodynamics (the
    run that measures them has none: no aerodynamic stiffening by δ₃). In forward flight the reference is the closed-form
    trim at the same speed, rotor alone and cyclic held at zero (``helicopter.trim_forward`` row `forward`)."""
    ref = closed
    if forward:
        ref = {**closed, 'thrust_per_rotor_n': forward['thrust_per_rotor_n'], 'main_rotor_torque_nm': forward['main_rotor_torque_nm'],
               'coning_deg': forward['coning_deg'], 'longitudinal_flapping_deg': forward['a1_deg'], 'lateral_flapping_deg': forward['b1_deg']}
    rows = [('thrust_n', 'Thrust per rotor', 'N', result['thrust_n'], ref['thrust_per_rotor_n']),
            ('torque_nm', 'Rotor torque', 'N·m', result['torque_nm'], ref['main_rotor_torque_nm']),
            ('power_w', 'Rotor power', 'W', result['power_w'], ref['main_rotor_torque_nm'] * omega),
            ('coning_deg', 'Coning', '°', result['coning_deg'], ref['coning_deg']),
            ('flap_frequency_per_rev', 'Flap frequency (no aerodynamics)', '/rev', result.get('flap_frequency_per_rev'),
             closed.get('flap_frequency_no_coupling_per_rev', closed['flap_frequency_per_rev'])),
            ('lag_frequency_per_rev', 'Lag frequency', '/rev', result.get('lag_frequency_per_rev'), closed['lag_frequency_per_rev'])]
    if case == 'cyclic':
        rows += [('flapping_per_cyclic', 'Flapping per cyclic', '°/°', result.get('flapping_per_cyclic'), closed['flapping_per_cyclic']),
                 ('flap_phase_lag_deg', 'Flapping phase lag', '°', result.get('flap_phase_lag_deg'), closed['flap_phase_lag_deg'])]
    if case == 'forward':
        rows += [('longitudinal_flapping_deg', 'Longitudinal flapping a₁', '°', -result['flap_1c_deg'], ref['longitudinal_flapping_deg']),
                 ('lateral_flapping_deg', 'Lateral flapping b₁', '°', -result['flap_1s_deg'], ref['lateral_flapping_deg'])]
    return [{'key': k, 'label': label, 'unit': unit, 'mbdyn': a, 'closed_form': b, 'difference_pct': _pct(a, b)}
            for k, label, unit, a, b in rows if a is not None or b is not None]


ELASTIC_ROWS = (('flap_elastic_per_rev', 'flap_1', 'First elastic flap (no aerodynamics)'),
                ('lag_elastic_per_rev', 'lag_1', 'First elastic lag (no aerodynamics)'),
                ('torsion_per_rev', 'torsion_1', 'First torsion (no aerodynamics)'))


def elastic_rows(result, structure):
    """Comparison rows of the elastic blade: the first elastic flap, lag and torsion frequencies of the run without
    aerodynamics against Southwell's formula (``helicopter.blade_structure``)."""
    modes = {m['key']: m for m in structure['modes']}
    rows = []
    for key, mode, label in ELASTIC_ROWS:
        reference = modes[mode]['rotating_per_rev']
        rows.append({'key': key, 'label': f'{label}, Southwell', 'unit': '/rev', 'mbdyn': result.get(key), 'closed_form': reference,
                     'difference_pct': _pct(result.get(key), reference)})
    return rows


def elastic_summary(result, structure, rpm, radius):
    """What the card shows of the elastic blade: properties (and which are estimated), tip deflection and twist, the fan
    plot of the closed form with the frequencies MBDyn measured at the rotor speed."""
    measured = []
    for key, mode, label in ELASTIC_ROWS:
        if result.get(key) is not None:
            measured.append({'key': mode, 'label': label.split(' (')[0], 'rpm': rpm, 'frequency_hz': result[key] * rpm / 60})
    for key, mode, label in (('flap_frequency_per_rev', 'flap_hinge', 'Flap hinge mode'), ('lag_frequency_per_rev', 'lag_hinge', 'Lag hinge mode')):
        if result.get(key) is not None and any(m['key'] == mode for m in structure['modes']):
            measured.append({'key': mode, 'label': label, 'rpm': rpm, 'frequency_hz': result[key] * rpm / 60})
    notes = []
    missing = [label.split(' (')[0].lower() for key, _, label in ELASTIC_ROWS if result.get(key) is None]
    if missing:
        notes.append(f'Elastic blade: {", ".join(missing)} not measured (above {mbdyn_case.ELASTIC_MAX_PER_REV:g}/rev or no clear '
                     'peak in the free response)')
    notes.append('Elastic blade: Southwell\'s formula ω² = ω₀² + K Ω² for the uniform beam on its hinge (K by Rayleigh\'s quotient, '
                 'Southwell & Gough 1921; Johnson 2013); lag ω² = ω₀² + (K − 1) Ω², torsion ω² = ω₀² + Ω² clamped at the pitch bearing '
                 '(rigid pitch links). The structural axes are those of the blade at the bearing (the built-in twist is aerodynamic only)')
    tip = {k: result.get(k) for k in ('tip_flap_m', 'tip_lag_m', 'tip_twist_deg', 'tip_flap_range_m', 'tip_twist_range_deg', 'hinge_coning_deg')}
    if tip['tip_flap_m'] is not None:
        tip['tip_flap_pct_radius'] = tip['tip_flap_m'] / radius * 100
    return {'properties': {k: structure[k] for k in ('flap_stiffness_nm2', 'lag_stiffness_nm2', 'torsion_stiffness_nm2', 'mass_per_length_kg_m',
                                                     'elements', 'damping_ratio', 'estimated')},
            'section': structure['section'], 'tip': tip, 'measured': measured,
            'modes': [{k: m[k] for k in ('key', 'label', 'nonrotating_hz', 'southwell', 'rotating_per_rev', 'rotating_hz')} for m in structure['modes']],
            'fan': structure['fan'], 'rpm': rpm, 'notes': notes}


def run(blade, head, mass_kg, layout, density, raw_options, *, cancelled=None):
    """Write, run and read an MBDyn rotor case; returns the MBDyn values, the closed form and their comparison."""
    import database
    from nova.adapters.base import AdapterError, execute_adapter
    from nova.adapters.process import ProcessFailure
    from nova.adapters.registry import get
    from nova.application.external import configuration
    o = options(raw_options)
    if o['wake'] == 'dust' and helicopter.settings(head)['blade_structure'].get('model') == 'elastic':
        # elastic blades in the free wake: the coupled DUST–MBDyn run
        from nova.application import dust_mbdyn_rotor
        try:
            return dust_mbdyn_rotor.run(blade, head, mass_kg, layout, density, raw_options, cancelled=cancelled)
        except dust_mbdyn_rotor.DustMbdynRunError as exc:
            raise MBDynRunError(str(exc)) from exc
    if o['wake'] == 'dust':
        from nova.application import dust_rotor
        try:
            return dust_rotor.run(blade, head, mass_kg, layout, density, raw_options, cancelled=cancelled)
        except dust_rotor.DustRunError as exc:
            raise MBDynRunError(str(exc)) from exc
    record = integration(o.get('integration_id') or None)
    try:
        closed = helicopter.analyse(blade, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise MBDynRunError(str(exc)) from exc
    root = database.DB_PATH.parent / 'external-runs' / str(uuid.uuid4())
    source = root / 'mbdyn_source'

    def once(collective_deg):
        diverged = False
        try:
            info = mbdyn_case.write(source, blade, head, mass_kg, layout, density=density, case=o['case'], revolutions=o['revolutions'],
                                    steps_per_revolution=int(o['steps_per_revolution']), cyclic_deg=o['cyclic_deg'], inflow=o['inflow'],
                                    segments=int(o['segments']), gauss_points=int(o['gauss_points']), closed=closed,
                                    collective_deg=collective_deg)
            case = {'case_directory': str(source), 'case': o['case'], 'timeout_seconds': float(o['timeout_seconds'])}
            if 'elastic' in info:
                case['elastic'] = True
            try:
                output = execute_adapter(get('mbdyn'), configuration(record), case, root, cancelled=cancelled)
                result = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
                program, directory = output['provenance']['program'].get('version'), output['working_directory']
            except ProcessFailure as exc:
                # an unstable ground resonance diverges until the solver stops: what was written up to then is the answer
                directory = getattr(exc, 'working_directory', None)
                if o['case'] != 'ground_resonance' or not directory:
                    raise
                result = mbdyn_case.read_results(directory)
                diverged, program = True, record.get('probe', {}).get('version')
        except (AdapterError, ProcessFailure, mbdyn_case.MBDynCaseError, OSError) as exc:
            raise MBDynRunError(f'MBDyn run failed: {exc}') from exc
        finally:
            shutil.rmtree(source, ignore_errors=True)
        return info, result, program, directory, diverged

    values = closed['values']
    rotors = 1 if layout == 'single' else 2
    forward = None
    if o['case'] == 'forward':
        speed = float(helicopter.settings(head).get('forward_speed_m_s') or 0.0)
        try:
            forward = helicopter.trim_forward(blade, head, mass_kg, layout, 0.0, density, [speed], closed)['rows'][-1]
        except helicopter.HelicopterError as exc:
            raise MBDynRunError(str(exc)) from exc
    reference_collective = forward['collective_deg'] if forward else values['collective_hover_deg']
    target = (forward or values)['thrust_per_rotor_n'] * rotors
    # forward flight starts from the closed-form trim collective at that speed
    info, result, program, directory, diverged = once(forward['collective_deg'] if forward else None)
    trim = None
    if o['trim'] and o['case'] in TRIMMED:
        h = helicopter.settings(head)
        low, high = math.radians(h['collective_min_deg']), math.radians(h['collective_max_deg'])
        slope = thrust_slope(values, head, density, info['radius_m']) * rotors
        history = [(math.radians(info['collective_deg']), result['thrust_total_n'])]
        while abs(history[-1][1] - target) > o['trim_tolerance_pct'] / 100 * target and len(history) < o['trim_runs']:
            theta = min(high, max(low, next_collective(history, target, slope)))
            if abs(theta - history[-1][0]) < 1e-6:
                break
            info, result, program, directory, diverged = once(math.degrees(theta))
            history.append((theta, result['thrust_total_n']))
        error = (history[-1][1] - target) / target * 100
        trim = {'converged': abs(error) <= o['trim_tolerance_pct'], 'collective_deg': math.degrees(history[-1][0]),
                'thrust_error_pct': error, 'target_thrust_n': target,
                'runs': [{'collective_deg': math.degrees(t), 'thrust_n': f} for t, f in history]}
    omega = values['rotor_rpm'] * math.pi / 30
    structure = closed.get('blade_structure')
    blades = ('rigid blades' if not structure else
              f'elastic blades ({structure["elements"]} three-node beam elements outboard of the pitch bearing, coning and flapping '
              'of the tip path)')
    notes = [f'MBDyn {program or ""} ({CASE_LABELS[o["case"]].lower()}): {blades} on the flap '
             f'and lag hinges with their springs and damper, pitch imposed at the bearing, strip-theory aerodynamics with the closed '
             f'form\'s linear polar, {o["inflow"]} inflow; {info["main"]["revolutions"]} revolutions of {info["main"]["steps_per_revolution"]} '
             'steps, means and flapping harmonics over the last one. Natural frequencies from a run without aerodynamics.',
             'The closed-form torque includes the induced-power factor κ = 1.15; MBDyn\'s uniform momentum inflow does not (κ = 1), '
             'so its torque and power are lower by about 0.15 of the induced power.']
    if trim:
        notes.insert(0, f'Trimmed in {len(trim["runs"])} MBDyn runs: collective {trim["collective_deg"]:.3g}° '
                        f'(closed form {reference_collective:.3g}°), thrust {trim["thrust_error_pct"]:+.2g} % from the '
                        f'{"weight" if o["case"] == "hover" else "closed-form thrust"}'
                        + ('' if trim['converged'] else f' — NOT within {o["trim_tolerance_pct"]:g} %: check the collective range'))
    elif o['case'] in TRIMMED:
        notes.insert(0, f'Not trimmed: MBDyn flies the closed-form collective {values["collective_hover_deg"]:.3g}°')
    if layout in ('coaxial', 'tandem'):
        notes.append('Each rotor of the pair has its own momentum inflow in MBDyn: the interference between the rotors is not modelled')
    tail = None
    if layout == 'single' and not diverged:
        tail = helicopter.tail_for_torque(blade, head, closed, result['torque_nm'], density)
        ref = forward or closed['tail']
        ref_thrust = ref['tail_thrust_n'] if forward else ref['thrust_n']
        ref_power = ref['tail_power_w'] if forward else ref['power_w']
        tail.update(closed_form_thrust_n=ref_thrust, closed_form_power_w=ref_power, total_power_w=result['power_w'] + tail['power_w'])
        notes.append(f'Tail rotor: {tail["thrust_n"]:.3g} N and {tail["power_w"]:.3g} W to balance the MBDyn torque (closed-form tail model; '
                     'in MBDyn the hub turns at constant speed on a fixed body, so the tail rotor does not change the rotor response)')
    stops = result.get('flap_stops')
    if stops and (stops['down'] or stops['up']):
        side = ' and '.join(f'{past:.2g}° past the {name} stop ({deg:g}°)' for name, past, deg, hit in
                            (('down', stops['past_down_deg'], stops['stops_deg'][0], stops['down']),
                             ('up', stops['past_up_deg'], stops['stops_deg'][1], stops['up'])) if hit)
        notes.insert(0, f'Blades on the flap stops: {side}; the stop is a stiff spring ({mbdyn_case.STOP_STIFFNESS:g} I_β Ω²), the '
                        'contact loads the hub')
    if result.get('lag_mean_deg') is not None and o['case'] != 'ground_resonance' and not head.get('lag_damper_nms_per_rad'):
        notes.append('No lag damper: the lag oscillation started by the run is hardly damped, the mean lag angle is approximate')
    gr = result.get('ground_resonance')
    if gr and diverged:
        gr.update(stable=False, diverged=True)
        notes.append(f'Ground resonance: UNSTABLE, the body–lag motion grew until MBDyn stopped at {result["time_s"]:.2f} s '
                     f'(growth rate {gr["growth_rate_1_s"] or float("nan"):.3g} 1/s); loads and flapping of that run are not meaningful')
    elif gr:
        if gr['growth_rate_1_s'] is None:
            notes.append('Ground resonance: the body motion did not give a usable envelope (run more revolutions)')
        else:
            notes.append(f'Ground resonance: the body–lag motion {"decays" if gr["stable"] else "GROWS"} at '
                         f'{abs(gr["growth_rate_1_s"]):.3g} 1/s after the push (rotor at {values["rotor_rpm"]:.0f} rpm)')
    comparison_rows = [row for row in comparison(result, values, o['case'], omega, forward) if not diverged or 'frequency' in row['key']]
    if tail:
        comparison_rows += [
            {'key': 'tail_thrust_n', 'label': 'Tail rotor thrust (from the torque)', 'unit': 'N', 'mbdyn': tail['thrust_n'],
             'closed_form': tail['closed_form_thrust_n'], 'difference_pct': _pct(tail['thrust_n'], tail['closed_form_thrust_n'])},
            {'key': 'total_power_w', 'label': 'Power, main and tail rotor', 'unit': 'W', 'mbdyn': tail['total_power_w'],
             'closed_form': (forward['main_rotor_torque_nm'] * omega if forward else values['main_rotor_torque_nm'] * omega) + tail['closed_form_power_w'],
             'difference_pct': None}]
        comparison_rows[-1]['difference_pct'] = _pct(comparison_rows[-1]['mbdyn'], comparison_rows[-1]['closed_form'])
    if trim:
        comparison_rows.insert(0, {'key': 'collective_deg', 'label': 'Collective in trim θ₇₅', 'unit': '°', 'mbdyn': trim['collective_deg'],
                                   'closed_form': reference_collective,
                                   'difference_pct': _pct(trim['collective_deg'], reference_collective)})
    if forward:
        notes.append(f'Forward flight: the closed form is its trim at {forward["speed_m_s"]:.3g} m/s (μ {forward["mu"]:.3f}), rotor alone, '
                     'cyclic held at zero as in the MBDyn run')
    elastic = None
    if structure:
        comparison_rows += elastic_rows(result, structure)
        elastic = elastic_summary(result, structure, values['rotor_rpm'], info['radius_m'])
        notes += elastic['notes']
    return {'elastic': elastic,'case': o['case'], 'options': o, 'mbdyn': result, 'trim': trim, 'tail': tail, 'flap_stops': stops, 'closed_form': {k: values.get(k) for k in info['closed_form']},
            'comparison': comparison_rows,
            'ground_resonance': gr, 'diverged': diverged, 'program': program, 'working_directory': directory,
            'notes': notes}
