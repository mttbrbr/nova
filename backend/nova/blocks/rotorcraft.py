"""Rotorcraft blocks: the MBDyn aeroelastic check of a helicopter rotor head (single rotor, coaxial, tandem)."""
import copy

from nova.physics import helicopter, rotors

LAYOUTS = {'single': 'single', 'coaxial': 'coaxial', 'tandem': 'tandem'}
RUN_KEYS = ('case', 'revolutions', 'steps_per_revolution', 'cyclic_deg', 'inflow', 'segments', 'gauss_points', 'timeout_seconds',
            'integration_id', 'wake', 'average_revolutions', 'span_elements', 'wake_depth_radii', 'tandem_gap_radii',
            'isolated_reference', 'dust_integration_id', 'mbdyn_steps_per_revolution',
            'coupled_integration_id', 'wake_length_radii', 'trim', 'trim_tolerance_pct', 'trim_runs',
            'trim_revolutions', 'flap_tolerance_deg', 'cyclic_mode', 'coaxial_trim')


class RotorcraftBlockError(ValueError):
    pass


def blade(spec):
    """Blade of the rotor specification as the closed-form model takes it, and the air density."""
    _, rotor, fluid = rotors.build(rotors.merged(spec))
    stations = [{'radius_m': float(r), 'chord_m': float(c), 'twist_deg': float(t)}
                for r, c, t in zip(rotor.radius_m, rotor.chord_m, rotor.twist_deg)]
    return {'radius_m': float(rotor.tip_radius_m), 'blades': int(rotor.blades), 'stations': stations}, fluid.density_kg_m3


def mbdyn_rotor(node, args, cancelled=None):
    """Aeroelastic rotor head with MBDyn next to the closed form (``nova.application.mbdyn_rotor``)."""
    from nova.application import mbdyn_rotor as runner
    config = node.get('config', {})
    vehicle = args['vehicle']
    layout = LAYOUTS.get(vehicle.get('configuration'))
    if layout is None:
        raise RotorcraftBlockError('The MBDyn rotor block is for single-rotor, coaxial and tandem vehicles')
    head = copy.deepcopy(config.get('head') or {})
    try:
        geometry, density = blade(args['spec'])
        out = runner.run(geometry, head, vehicle['mass_kg'], layout, density, {k: config[k] for k in RUN_KEYS if k in config},
                         cancelled=cancelled)
    except (runner.MBDynRunError, helicopter.HelicopterError) as exc:
        raise RotorcraftBlockError(str(exc)) from exc
    solver = out.get('solver', 'mbdyn')     # the DUST free wake (option wake = 'dust') reports under 'dust' (rigid blades) or
    # 'dust_mbdyn' (elastic blades, the coupled run)
    values = {f'{solver}_{k}': v for k, v in out[solver].items() if isinstance(v, (int, float)) and not isinstance(v, bool)}
    values.update({f'{row["key"]}_difference_pct': row['difference_pct'] for row in out['comparison'] if row['difference_pct'] is not None})
    gr = out.get('ground_resonance')
    if gr:
        values.update(ground_resonance_growth_rate_1_s=gr['growth_rate_1_s'], ground_resonance_stable=1.0 if gr['stable'] else 0.0)
    return {'table': {'kind': 'mbdyn_comparison', 'rows': out['comparison']}, 'values': values, 'notes': out['notes']}
