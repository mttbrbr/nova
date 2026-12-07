"""Overview of the versions of a project: one headline value per section and version, and the inputs that differ.

Every value is read from results already stored (rotor runs, section runs, structure runs); nothing is computed here.
A cell without a stored result is None, so the page can offer to compute it.
"""
import math

from nova.infrastructure import library

# For each project type, the rows of the overview: (section, source, path, label, unit, scale, better).
# source: 'rotor' (latest rotor run of the version), 'structure' (latest structure run) or '<api>/<action>' (latest section
# run); path: keys into the result, the first that exists is used. better: 'high', 'low' or None (no ranking).
WIND = [
    ('design', 'rotor', [('analysis', 'performance', 'power_w')], 'Rotor power at the design point', 'kW', 1e-3, 'high'),
    ('system', 'wind/site', [('values', 'mean_wind_hub_m_s')], 'Mean wind at hub', 'm/s', 1, None),
    ('power', 'wind/power', [('values', 'aep_mwh')], 'Annual energy', 'MWh', 1, 'high'),
    ('power', 'wind/power', [('values', 'capacity_factor')], 'Capacity factor', '%', 100, 'high'),
    ('structure', 'structure', [('metrics', 'min_margin_pct')], 'Smallest frequency margin', '%', 1, 'high'),
    ('dynamics', 'wind/dynamics', [('values', 'rotor_speed_overshoot_pct')], 'Rotor speed overshoot', '%', 1, 'low'),
    ('acoustics', 'wind/acoustics', [('values', 'reference_level_dba')], 'Level at the reference distance', 'dB(A)', 1, 'low'),
]
AXIAL_ROTOR = [
    ('design', 'rotor', [('analysis', 'performance', 'thrust_n')], 'Thrust at the design point', 'N', 1, 'high'),
    ('design', 'rotor', [('analysis', 'coefficients', 'efficiency')], 'Efficiency at the design point', '', 1, 'high'),
]
NATIVE_ROTOR = [
    ('design', 'native', [('analyses', 0, 'performance', 'thrust_n')], 'Thrust at the design point', 'N', 1, 'high'),
    ('design', 'native', [('analyses', 0, 'performance', 'power_w')], 'Power at the design point', 'W', 1, 'low'),
]
ROWS = {
    'hawt': WIND,
    'vawt': WIND,
    'marine': AXIAL_ROTOR + [
        ('system', 'marine/propulsion', [('values', 'design_engine_margin_pct')], 'Engine margin at the design point', '%', 1, 'high'),
        ('power', 'marine/propulsion', [('values', 'top_speed_m_s')], 'Top speed', 'kn', 3600 / 1852, 'high'),
        ('power', 'marine/propulsion', [('values', 'design_service_brake_power_w')], 'Service brake power', 'kW', 1e-3, 'low'),
        ('power', 'marine/propulsion', [('values', 'design_propulsive_efficiency')], 'Propulsive efficiency', '', 1, 'high'),
        ('structure', 'structure', [('metrics', 'min_margin_pct')], 'Smallest frequency margin', '%', 1, 'high'),
        ('dynamics', 'marine/wake', [('values', 'blade_rate_thrust_amplitude_pct')], 'Blade-rate thrust fluctuation', '%', 1, 'low'),
        ('dynamics', 'marine/wake', [('values', 'minimum_local_cavitation_number')], 'Smallest local cavitation number', '', 1, 'high'),
        ('acoustics', 'marine/acoustics', [('values', 'source_level_db')], 'Source level', 'dB re 1 µPa·m', 1, 'low'),
    ],
    'propeller': NATIVE_ROTOR + [
        ('system', 'propeller/requirements', [('values', 'points_met')], 'Operating points met', '', 1, 'high'),
        ('system', 'propeller/requirements', [('values', 'max_tip_mach')], 'Highest tip Mach number', '', 1, 'low'),
        ('power', 'propeller/requirements', [('values', 'max_current_a')], 'Peak motor current', 'A', 1, 'low'),
        ('structure', 'structure', [('metrics', 'min_margin_pct')], 'Smallest frequency margin', '%', 1, 'high'),
        ('dynamics', 'propeller/installation', [('values', 'blade_thrust_1p_pct')], 'Once-per-revolution blade load', '%', 1, 'low'),
        ('acoustics', 'propeller/installation', [('values', 'overall_dba')], 'Noise level', 'dB(A)', 1, 'low'),
    ],
    'drone': NATIVE_ROTOR + [
        ('system', 'drone/performance', [('summary', 'hover_endurance_min')], 'Hover endurance', 'min', 1, 'high'),
        ('system', 'drone/performance', [('summary', 'best_range_km')], 'Best range', 'km', 1, 'high'),
        ('power', 'drone/performance', [('summary', 'hover_power_w')], 'Hover power', 'W', 1, 'low'),
        ('structure', 'drone/performance', [('summary', 'frame_first_mode_hz')], 'First frame mode', 'Hz', 1, None),
        ('dynamics', 'drone/flight', [('metrics', 'north_overshoot_pct'), ('metrics', 'tracking_error_rms_m')], 'Step overshoot', '%', 1, 'low'),
        ('dynamics', 'drone/flight', [('metrics', 'gust_drift_m')], 'Drift after the gust', 'm', 1, 'low'),
        ('acoustics', 'drone/acoustics', [('values', 'overall_dba')], 'Loudest level', 'dB(A)', 1, 'low'),
    ],
}
SECTION_LABELS = {'system': 'System', 'design': 'Rotor', 'power': 'Power', 'structure': 'Structure', 'dynamics': 'Dynamics',
                  'acoustics': 'Acoustics'}


def _dig(value, path):
    for key in path:
        if isinstance(key, int):
            value = value[key] if isinstance(value, list) and len(value) > key else None
        else:
            value = value.get(key) if isinstance(value, dict) else None
        if value is None:
            return None
    return value


def _number(value):
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def _latest(records):
    return max(records, key=lambda r: r.get('finished_at') or r.get('updated_at') or r.get('created_at') or '', default=None)


def _results(simulation):
    """The stored results of one version, by source."""
    sid = simulation['id']
    runs = [r for r in library.find_records('run', sid) if r.get('state') == 'succeeded' and not r.get('study')
            and not r.get('comparison') and not r.get('optimization')]
    rotor = _latest([r for r in runs if (r.get('result') or {}).get('kind') == 'rotor'])
    native = _latest([r for r in runs if (r.get('result') or {}).get('analyses')])
    out = {'rotor': rotor and rotor['result'], 'native': native and native['result']}
    structure = _latest(library.find_records('structure_run', sid))
    out['structure'] = structure and structure.get('result')
    for record in library.find_records('section_run', sid):
        key = f"{record.get('section')}/{record.get('action')}"
        if key not in out and record.get('result') is not None:
            out[key] = record['result']
    return out


def _flatten(value, prefix=''):
    """Scalar leaves of a configuration as dotted paths (lists of scalars kept whole, larger structures skipped)."""
    if isinstance(value, dict):
        out = {}
        for key, item in value.items():
            out.update(_flatten(item, f'{prefix}{key}.'))
        return out
    if isinstance(value, list) and all(not isinstance(v, (dict, list)) for v in value) and len(value) <= 8:
        return {prefix[:-1]: value}
    if isinstance(value, (int, float, str, bool)) or value is None:
        return {prefix[:-1]: value}
    return {}


UNITS = [('_m_s', 'm/s'), ('_rad_s', 'rad/s'), ('_kg_m3', 'kg/m³'), ('_kg_m2', 'kg·m²'), ('_pct', '%'), ('_deg', '°'), ('_mm', 'mm'),
         ('_m', 'm'), ('_kg', 'kg'), ('_hz', 'Hz'), ('_rpm', 'rpm'), ('_kw', 'kW'), ('_w', 'W'), ('_wh', 'Wh'), ('_v', 'V'),
         ('_s', 's'), ('_n', 'N'), ('_pa', 'Pa'), ('_kn', 'kn')]
# which section a group of section settings belongs to (the pages show them there)
GROUPS = {'site': 'System', 'turbine': 'System', 'hull': 'System', 'vehicle': 'System', 'requirements': 'System', 'wing': 'System',
          'drivetrain': 'Power', 'strategy': 'Power', 'energy': 'Power', 'costs': 'Power', 'engine': 'Power', 'motor': 'Power',
          'battery': 'Power', 'propulsion': 'Power', 'controller': 'Dynamics', 'control': 'Dynamics', 'step': 'Dynamics',
          'flight': 'Dynamics', 'dynamics': 'Dynamics', 'wake': 'Dynamics', 'installation': 'Dynamics', 'acoustics': 'Acoustics', 'noise': 'Acoustics',
          'receptors': 'Acoustics', 'blade': 'Structure', 'hub': 'Structure', 'nacelle': 'Structure', 'tower': 'Structure'}


def _readable(path, prefix):
    """'site.weibull_a_m_s' -> 'System · Site · weibull a [m/s]'."""
    parts = path.split('.')
    key, unit = parts[-1], ''
    for suffix, name in UNITS:
        if key.endswith(suffix) and len(key) > len(suffix):
            key, unit = key[:-len(suffix)], name
            break
    words = key.replace('_', ' ')
    groups = [g.replace('_', ' ').capitalize() for g in parts[:-1]]
    section = GROUPS.get(parts[0], prefix) if len(parts) > 1 else prefix
    return ' · '.join([section, *groups, f'{words} [{unit}]' if unit else words])


def _inputs(simulation):
    """What the user set for this version, with readable labels: the rotor (or native) inputs and each section's settings."""
    configuration = simulation.get('configuration') or {}
    rotor = configuration.get('spec') if simulation.get('kind') == 'rotor' else simulation.get('inputs')
    out = {_readable(k, 'Rotor'): v for k, v in _flatten(rotor or {}).items()}
    for kind in ('wind', 'marine', 'drone', 'propeller', 'structure'):
        record = next((r for r in library.list_records(kind) if r.get('simulation_id') == simulation['id']), None)
        if record:
            prefix = 'Structure' if kind == 'structure' else 'Settings'
            out.update({_readable(k, prefix): v for k, v in _flatten(record.get('config') or {}).items()})
    return out


def overview(project_id, project_type):
    simulations = [s for s in library.list_records('simulation') if s.get('project_id') == project_id
                   and s.get('kind', 'propeller') in ('rotor', 'propeller')]
    simulations.sort(key=lambda s: [int(p) if p.isdigit() else 0 for p in str(s.get('version') or '0').split('.')])
    versions = [{'id': s['id'], 'version': s.get('version'), 'name': s.get('name'), 'locked': library.simulation_locked(s['id']),
                 'updated_at': s.get('updated_at')} for s in simulations]
    results = {s['id']: _results(s) for s in simulations}
    rows = []
    for section, source, paths, label, unit, scale, better in ROWS.get(project_type, NATIVE_ROTOR):
        values = {}
        for s in simulations:
            stored = results[s['id']].get(source)
            found = next((v for v in (_number(_dig(stored, p)) for p in paths) if v is not None), None)
            values[s['id']] = None if found is None else found * scale
        rows.append({'section': section, 'section_label': SECTION_LABELS[section], 'label': label, 'unit': unit, 'better': better,
                     'values': values})
    inputs = {s['id']: _inputs(s) for s in simulations}
    keys = sorted({k for values in inputs.values() for k in values})
    differing = [{'label': key, 'values': {sid: values.get(key) for sid, values in inputs.items()}} for key in keys
                 if len({repr(values.get(key)) for values in inputs.values()}) > 1]
    return {'project_type': project_type, 'versions': versions, 'rows': rows, 'inputs': differing[:60],
            'inputs_total': len(differing)}
