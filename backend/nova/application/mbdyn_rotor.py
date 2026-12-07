"""Aeroelastic check of a helicopter rotor head with MBDyn, next to the closed-form model.

Builds the MBDyn case (``nova.physics.mbdyn_case``) from the blade, the rotor-head settings and the vehicle mass, runs it
through the MBDyn integration configured in Settings → Integrations (``nova.adapters.mbdyn``; MBDyn is GPL 2.1 software
installed independently and only executed) and compares the results with ``nova.physics.helicopter.analyse``.
"""
import json
import math
import shutil
import uuid

from nova.physics import helicopter, mbdyn_case

OPTIONS = {'case': 'hover', 'revolutions': None, 'steps_per_revolution': 72, 'cyclic_deg': [0.0, 2.0], 'inflow': 'uniform',
           'segments': 4, 'gauss_points': 5, 'timeout_seconds': 1800.0, 'integration_id': ''}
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
    return o


def _pct(a, b):
    return (a - b) / abs(b) * 100 if a is not None and b not in (None, 0) else None


def comparison(result, closed, case, omega):
    """Rows quantity · MBDyn · closed form · difference (%)."""
    rows = [('thrust_n', 'Thrust per rotor', 'N', result['thrust_n'], closed['thrust_per_rotor_n']),
            ('torque_nm', 'Rotor torque', 'N·m', result['torque_nm'], closed['main_rotor_torque_nm']),
            ('power_w', 'Rotor power', 'W', result['power_w'], closed['main_rotor_torque_nm'] * omega),
            ('coning_deg', 'Coning', '°', result['coning_deg'], closed['coning_deg']),
            ('flap_frequency_per_rev', 'Flap frequency', '/rev', result.get('flap_frequency_per_rev'), closed['flap_frequency_per_rev']),
            ('lag_frequency_per_rev', 'Lag frequency', '/rev', result.get('lag_frequency_per_rev'), closed['lag_frequency_per_rev'])]
    if case == 'cyclic':
        rows += [('flapping_per_cyclic', 'Flapping per cyclic', '°/°', result.get('flapping_per_cyclic'), closed['flapping_per_cyclic']),
                 ('flap_phase_lag_deg', 'Flapping phase lag', '°', result.get('flap_phase_lag_deg'), closed['flap_phase_lag_deg'])]
    if case == 'forward':
        rows += [('longitudinal_flapping_deg', 'Longitudinal flapping a₁', '°', -result['flap_1c_deg'], closed['longitudinal_flapping_deg']),
                 ('lateral_flapping_deg', 'Lateral flapping b₁', '°', -result['flap_1s_deg'], closed['lateral_flapping_deg'])]
    return [{'key': k, 'label': label, 'unit': unit, 'mbdyn': a, 'closed_form': b, 'difference_pct': _pct(a, b)}
            for k, label, unit, a, b in rows if a is not None or b is not None]


def run(blade, head, mass_kg, layout, density, raw_options, *, cancelled=None):
    """Write, run and read an MBDyn rotor case; returns the MBDyn values, the closed form and their comparison."""
    import database
    from nova.adapters.base import AdapterError, execute_adapter
    from nova.adapters.process import ProcessFailure
    from nova.adapters.registry import get
    from nova.application.external import configuration
    o = options(raw_options)
    record = integration(o.get('integration_id') or None)
    try:
        closed = helicopter.analyse(blade, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise MBDynRunError(str(exc)) from exc
    root = database.DB_PATH.parent / 'external-runs' / str(uuid.uuid4())
    source = root / 'mbdyn_source'
    diverged = False
    try:
        info = mbdyn_case.write(source, blade, head, mass_kg, layout, density=density, case=o['case'], revolutions=o['revolutions'],
                                steps_per_revolution=int(o['steps_per_revolution']), cyclic_deg=o['cyclic_deg'], inflow=o['inflow'],
                                segments=int(o['segments']), gauss_points=int(o['gauss_points']), closed=closed)
        case = {'case_directory': str(source), 'case': o['case'], 'timeout_seconds': float(o['timeout_seconds'])}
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
    values = closed['values']
    omega = values['rotor_rpm'] * math.pi / 30
    notes = [f'MBDyn {program or ""} ({CASE_LABELS[o["case"]].lower()}): rigid blades on the flap '
             f'and lag hinges with their springs and damper, pitch imposed at the bearing, strip-theory aerodynamics with the closed '
             f'form\'s linear polar, {o["inflow"]} inflow; {info["main"]["revolutions"]} revolutions of {info["main"]["steps_per_revolution"]} '
             'steps, means and flapping harmonics over the last one. Natural frequencies from a run without aerodynamics.',
             'The closed-form torque includes the induced-power factor κ = 1.15; MBDyn\'s uniform momentum inflow does not (κ = 1), '
             'so its torque and power are lower by about 0.15 of the induced power.']
    if layout in ('coaxial', 'tandem'):
        notes.append('Each rotor of the pair has its own momentum inflow in MBDyn: the interference between the rotors is not modelled')
    if layout == 'single':
        notes.append('The tail rotor is not in the MBDyn case: the hub turns at constant speed')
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
    return {'case': o['case'], 'options': o, 'mbdyn': result, 'closed_form': {k: values.get(k) for k in info['closed_form']},
            'comparison': [row for row in comparison(result, values, o['case'], omega) if not diverged or 'frequency' in row['key']],
            'ground_resonance': gr, 'diverged': diverged, 'program': program, 'working_directory': directory,
            'notes': notes}
