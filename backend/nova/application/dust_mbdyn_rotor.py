"""Elastic blades in the DUST free wake: the coupled DUST–MBDyn run of the helicopter rotor head in hover, next to the
closed form.

Builds the coupled case (``nova.physics.dust_mbdyn``: MBDyn's elastic rotor head without its own aerodynamics, DUST's
lifting-line blades and vortex-particle wake, preCICE between them), runs it through the DUST–MBDyn integration configured
in Settings → Integrations (``nova.adapters.dust_mbdyn``; DUST, MBDyn and preCICE are installed independently and only
executed) and compares thrust, torque, induced power, coning and the blade frequencies with ``nova.physics.helicopter``.

Offered by ``mbdyn_rotor.run`` with ``wake = 'dust'`` when the blade structure is elastic. The wake options are those of
the rigid free-wake run (``dust_rotor.options``), so the same settings give the rigid and the elastic answer. Not trimmed:
the blades fly the closed-form collective, as in the rigid free-wake run; no isolated-rotor run for a pair.
"""
import json
import shutil
import uuid

from nova.application import dust_rotor, mbdyn_rotor
from nova.physics import dust_mbdyn, helicopter

OPTIONS = {'mbdyn_steps_per_revolution': 72, 'coupled_integration_id': ''}


class DustMbdynRunError(ValueError):
    pass


def integration(chosen=None):
    """The DUST–MBDyn integration named by `chosen`, else the first one configured."""
    from nova.infrastructure import library
    records = [r for r in library.list_records('integration') if r.get('adapter_id') == 'dust_mbdyn']
    found = next((r for r in records if r['id'] == chosen), None) if chosen else (records[0] if records else None)
    if found is None:
        raise DustMbdynRunError('No DUST–MBDyn integration is configured: add the coupled DUST–MBDyn launcher in Settings → '
                                'Integrations (it runs python3 with preCICE and MBDyn\'s mbc_py, and dust, dust_pre and mbdyn)')
    return found


def options(raw):
    raw = raw or {}
    try:
        o = dust_rotor.options(raw)
    except dust_rotor.DustRunError as exc:
        raise DustMbdynRunError(str(exc)) from exc
    o.update({k: raw[k] if raw.get(k) is not None else v for k, v in OPTIONS.items()})
    steps = o['mbdyn_steps_per_revolution']
    if isinstance(steps, bool) or not isinstance(steps, int) or not 36 <= steps <= 360:
        raise DustMbdynRunError('mbdyn_steps_per_revolution must be an integer in 36–360')
    o['timeout_seconds'] = min(float(o['timeout_seconds']), 3600.0)
    return o


def _failure(exc):
    """What the driver of the coupled run said about the failure (its ``[nova]`` lines: DUST's error, MBDyn leaving)."""
    log = getattr(getattr(exc, 'result', None), 'log', '') or ''
    lines = [line.strip()[7:] for line in log.splitlines() if line.startswith('[nova]') and not line.startswith('[nova] step ')]
    return ' '.join(lines[-3:])


def _row(key, label, unit, value, closed):
    return {'key': key, 'label': label, 'unit': unit, 'value': value, 'closed_form': closed,
            'difference_pct': (value - closed) / abs(closed) * 100 if value is not None and closed not in (None, 0) else None}


def comparison(result, values, structure, layout, k_int, omega):
    """The free-wake rows of ``dust_rotor.comparison`` (thrust, torque, power, κ, figure of merit), then the blade motion
    and frequencies of the MBDyn side: tip-path coning, hinge and first elastic frequencies (run without aerodynamics)."""
    rows = dust_rotor.comparison(result, None, values, layout, k_int, omega)
    rows.append(_row('coning_deg', 'Coning (tip path)', '°', result['coning_deg'], values['coning_deg']))
    rows.append(_row('flap_frequency_per_rev', 'Flap frequency (no aerodynamics)', '/rev', result.get('flap_frequency_per_rev'),
                     values.get('flap_frequency_no_coupling_per_rev', values['flap_frequency_per_rev'])))
    rows.append(_row('lag_frequency_per_rev', 'Lag frequency', '/rev', result.get('lag_frequency_per_rev'), values['lag_frequency_per_rev']))
    rows += [{**{k: v for k, v in row.items() if k != 'mbdyn'}, 'value': row['mbdyn']} for row in mbdyn_rotor.elastic_rows(result, structure)]
    return [row for row in rows if row['value'] is not None or row['closed_form'] is not None]


def run(blade, head, mass_kg, layout, density, raw_options, *, cancelled=None):
    """Write, run and read the coupled hover case; returns the coupled values, the closed form and their comparison, in
    the format of ``mbdyn_rotor.run`` (``solver = 'dust_mbdyn'``)."""
    import database
    from nova.adapters.base import AdapterError, execute_adapter
    from nova.adapters.process import ProcessFailure
    from nova.adapters.registry import get
    from nova.application.external import configuration
    o = options(raw_options)
    record = integration(o.get('coupled_integration_id') or None)
    try:
        closed = helicopter.analyse(blade, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise DustMbdynRunError(str(exc)) from exc
    structure = closed.get('blade_structure')
    if not structure:
        raise DustMbdynRunError('The DUST–MBDyn coupling flies elastic blades: choose Blade structure → Elastic')
    values = closed['values']
    root = database.DB_PATH.parent / 'external-runs' / str(uuid.uuid4())
    source = root / 'dust_mbdyn_source'
    try:
        info = dust_mbdyn.write(source, blade, head, mass_kg, layout, density=density, closed=closed,
                                revolutions=o['revolutions'], steps_per_revolution=o['steps_per_revolution'],
                                average_revolutions=o['average_revolutions'], span_elements=o['span_elements'],
                                wake_depth_radii=o['wake_depth_radii'], tandem_gap_radii=o['tandem_gap_radii'],
                                mbdyn_steps_per_revolution=o['mbdyn_steps_per_revolution'])
        output = execute_adapter(get('dust_mbdyn'), configuration(record),
                                 {'case_directory': str(source), 'timeout_seconds': o['timeout_seconds']}, root, cancelled=cancelled)
        result = dust_mbdyn.results(output['data']['texts'], json.loads(output['data']['info']), json.loads(output['data']['mbdyn_info']))
    except (AdapterError, ProcessFailure, dust_mbdyn.DustMbdynError, OSError) as exc:
        detail = _failure(exc)
        raise DustMbdynRunError(f'DUST–MBDyn run failed: {exc}' + (f' — {detail}' if detail else '')) from exc
    finally:
        shutil.rmtree(source, ignore_errors=True)
    omega = info['omega_rad_s']
    k_int = dust_rotor.interference_factor(layout, head, info['radius_m'])
    rows = comparison(result, values, structure, layout, k_int, omega)
    elastic = mbdyn_rotor.elastic_summary(result, structure, values['rotor_rpm'], info['radius_m'])
    names = dust_rotor.ROTOR_NAMES[layout]
    notes = [f'DUST–MBDyn coupled (hover): elastic blades in MBDyn ({structure["elements"]} three-node beam elements outboard of the '
             'pitch bearing, the hinges, springs and damper of the rotor head) flown by DUST as lifting lines in a vortex-particle '
             f'wake, through preCICE (explicit: DUST\'s loads held over {info["substeps"]} MBDyn steps); {info["revolutions"]} '
             f'revolutions of {info["steps_per_revolution"]} DUST steps ({info["mbdyn_steps_per_revolution"]} MBDyn steps), loads '
             f'averaged over the last {info["average_revolutions"]}, blade motion over the last one. Collective '
             f'{info["collective_deg"]:.3g}° (closed form, not trimmed), {values["rotor_rpm"]:.0f} rpm.',
             'Thrust and torque are the loads DUST applies to the beam nodes, summed about the hub; coning, tip deflection and '
             'twist are MBDyn\'s blade motion; the natural frequencies come from MBDyn\'s run without aerodynamics.',
             'Induced power = power − the closed-form profile power ½ρNΩ³c_d0∫cr³dr (the same C81 polar: '
             f'{info["profile_power_per_rotor_w"]:.4g} W per rotor); κ = P_i / (T^{{3/2}}/√(2ρA)).']
    if layout != 'single':
        a, b = result['rotors'][:2]
        notes.append(f'The {names[1]} rotor carries {b["thrust_n"] / a["thrust_n"] * 100:.0f} % of the {names[0]} rotor\'s thrust at '
                     'the same collective; no run of one rotor alone with elastic blades, so the interference factor is not computed '
                     '(the rigid free-wake run gives it)')
        if layout == 'tandem':
            notes.append(f'The rear rotor sits {info["tandem_gap_m"]:.3g} m above the front one in the DUST and MBDyn cases '
                         '(overlapping blades in one plane would cross each other)')
    ripple = max(r['thrust_ripple_n'] / max(abs(r['thrust_n']), 1e-9) for r in result['rotors'])
    if ripple > 0.05:
        notes.append(f'The thrust still varies by {ripple * 100:.0f} % (standard deviation) over the averaging window: run more '
                     'revolutions for a converged wake')
    notes += elastic['notes']
    out = {'case': 'hover', 'solver': 'dust_mbdyn', 'wake': 'dust', 'options': o, 'dust_mbdyn': result, 'mbdyn': result,
           'elastic': elastic, 'trim': None,
           'closed_form': {k: values.get(k) for k in ('thrust_per_rotor_n', 'main_rotor_torque_nm', 'collective_hover_deg',
                                                      'coning_deg', 'figure_of_merit', 'rotor_rpm')},
           'interference_factor_closed_form': k_int, 'comparison': rows,
           'program': (record.get('probe') or {}).get('version'), 'working_directory': output['working_directory'], 'notes': notes,
           'case_info': {k: info[k] for k in ('revolutions', 'steps_per_revolution', 'average_revolutions', 'span_elements',
                                              'wake_depth_radii', 'tandem_gap_m', 'particles_max', 'substeps',
                                              'mbdyn_steps_per_revolution', 'nodes')}}
    json.dumps(out)
    return out

