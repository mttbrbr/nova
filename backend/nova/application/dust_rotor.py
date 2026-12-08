"""Free-wake level of the helicopter rotor head: DUST (vortex particles) next to the closed form, in hover.

Builds the DUST case (``nova.physics.dust_rotorcraft``) from the blade, the rotor-head settings and the vehicle mass, runs
it through the DUST integration configured in Settings → Integrations (``nova.adapters.dust``; DUST is MIT software
installed independently and only executed) and compares thrust, torque and induced power with
``nova.physics.helicopter.analyse``. For a coaxial or tandem pair a second run of one rotor alone gives the isolated
induced-power factor, and their ratio the interference factor DUST predicts, next to the closed form's (1.2808 coaxial,
√(2A / (2A − A_ov)) tandem).

Offered as the "DUST free wake" option of the MBDyn rotor check (``mbdyn_rotor.run`` with ``wake = 'dust'``): rigid
blades at the closed-form collective and coning, constant rotor speed, no trim.
"""
import json
import math
import shutil
import uuid
from pathlib import Path

from nova.physics import dust_rotorcraft, helicopter

OPTIONS = {'revolutions': 12, 'steps_per_revolution': 36, 'average_revolutions': 2, 'span_elements': 16,
           'wake_depth_radii': 4.0, 'tandem_gap_radii': 0.2, 'isolated_reference': True, 'timeout_seconds': 3600.0, 'dust_integration_id': ''}
ROTOR_NAMES = {'single': ('',), 'coaxial': ('upper', 'lower'), 'tandem': ('front', 'rear')}


class DustRunError(ValueError):
    pass


def integration(chosen=None):
    """The DUST integration named by `chosen`, else the first one configured."""
    from nova.infrastructure import library
    records = [r for r in library.list_records('integration') if r.get('adapter_id') == 'dust']
    found = next((r for r in records if r['id'] == chosen), None) if chosen else (records[0] if records else None)
    if found is None:
        raise DustRunError('No DUST integration is configured: add the DUST executable in Settings → Integrations '
                           '(dust_pre and dust_post next to it)')
    return found


def options(raw):
    o = {**OPTIONS, **{k: v for k, v in (raw or {}).items() if k in OPTIONS and v is not None}}
    limits = {'revolutions': (3, 60), 'steps_per_revolution': (12, 180), 'average_revolutions': (1, 20), 'span_elements': (4, 60)}
    for key, (low, high) in limits.items():
        value = o[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value != int(value) or not low <= value <= high:
            raise DustRunError(f'{key} must be an integer in {low}–{high}')
        o[key] = int(value)
    if o['average_revolutions'] >= o['revolutions']:
        raise DustRunError('Average over fewer revolutions than the run')
    depth, timeout = o['wake_depth_radii'], o['timeout_seconds']
    if isinstance(depth, bool) or not isinstance(depth, (int, float)) or not 1 <= depth <= 20:
        raise DustRunError('wake_depth_radii must be 1–20')
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not 0 < timeout <= 4 * 3600:
        raise DustRunError('timeout_seconds must be 0–14400')
    gap = o['tandem_gap_radii']
    if isinstance(gap, bool) or not isinstance(gap, (int, float)) or not 0 <= gap <= 2:
        raise DustRunError('tandem_gap_radii must be 0–2')
    o['isolated_reference'] = bool(o['isolated_reference'])
    return o


def interference_factor(layout, head, R):
    """The closed form's induced-power factor of the pair over two isolated rotors (``helicopter.analyse``)."""
    if layout == 'coaxial':
        return helicopter.COAXIAL_INTERFERENCE
    if layout == 'tandem':
        h = helicopter.settings(head)
        d = float(h['tandem'].get('separation_m') or 1.7 * R)
        A = math.pi * R**2
        return math.sqrt(2 * A / (2 * A - helicopter._lens(R, d)))
    return 1.0


def _pct(a, b):
    return (a - b) / abs(b) * 100 if a is not None and b not in (None, 0) else None


def _row(key, label, unit, value, closed):
    return {'key': key, 'label': label, 'unit': unit, 'value': value, 'closed_form': closed, 'difference_pct': _pct(value, closed)}


def comparison(result, isolated, values, layout, k_int, omega):
    """Rows quantity · DUST · closed form · difference (%). The closed form gives every rotor of a pair the same thrust
    and torque, and the pair the induced-power factor κ · k_int (κ = 1.15)."""
    names = ROTOR_NAMES[layout]
    rotors = result['rotors']
    T, Q = values['thrust_per_rotor_n'], values['main_rotor_torque_nm']
    rows = []
    for rotor, name in zip(rotors, names):
        tag = f', {name} rotor' if name else ''
        rows += [_row(f'thrust_{rotor["index"]}_n', f'Thrust{tag}', 'N', rotor['thrust_n'], T),
                 _row(f'torque_{rotor["index"]}_nm', f'Torque{tag}', 'N·m', rotor['torque_nm'], Q)]
    if len(rotors) > 1:
        rows += [_row('thrust_total_n', 'Thrust of the pair', 'N', result['thrust_total_n'], T * len(rotors))]
    rows += [_row('power_w', 'Rotor power' if len(rotors) == 1 else 'Power of the pair', 'W', result['power_total_w'], Q * omega * len(rotors)),
             _row('induced_power_factor', 'Induced-power factor κ' + (' of the pair' if len(rotors) > 1 else ''), '—',
                  result['induced_power_factor'], helicopter.KAPPA * k_int)]
    if len(rotors) == 1:
        rows.append(_row('figure_of_merit', 'Figure of merit', '—', rotors[0]['figure_of_merit'], values['figure_of_merit']))
    if isolated:
        rows += [_row('isolated_induced_power_factor', 'Induced-power factor κ, one rotor alone', '—', isolated['induced_power_factor'],
                      helicopter.KAPPA),
                 _row('interference_factor', 'Interference factor (pair / isolated)', '×',
                      result['induced_power_factor'] / isolated['induced_power_factor']
                      if result['induced_power_factor'] and isolated['induced_power_factor'] else None, k_int)]
    return rows


def _failure_log(root):
    """Error lines DUST printed (it stops with exit code 0, so a failed run shows only as a missing output)."""
    lines = []
    for log in sorted(Path(root).glob('dust-*/process.log')):
        text = log.read_text(errors='replace').splitlines()
        lines += [x.strip() for i, x in enumerate(text) if 'ERROR' in x or (i and 'ERROR' in text[i - 1])]
    return ' '.join(lines[-4:])


def run(blade, head, mass_kg, layout, density, raw_options, *, cancelled=None):
    """Write, run and read the DUST hover case of the layout (and of one rotor alone for a pair); returns the DUST values,
    the closed form and their comparison, in the format of ``mbdyn_rotor.run``."""
    import database
    from nova.adapters.base import AdapterError, execute_adapter
    from nova.adapters.process import ProcessFailure
    from nova.adapters.registry import get
    from nova.application.external import configuration
    o = options(raw_options)
    record = integration(o.get('dust_integration_id') or None)
    try:
        closed = helicopter.analyse(blade, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise DustRunError(str(exc)) from exc
    values = closed['values']
    root = database.DB_PATH.parent / 'external-runs' / str(uuid.uuid4())

    def once(isolated):
        source = root / ('dust_isolated' if isolated else 'dust_source')
        try:
            info = dust_rotorcraft.write(source, blade, head, mass_kg, layout, density=density, closed=closed, isolated=isolated,
                                         revolutions=o['revolutions'], steps_per_revolution=o['steps_per_revolution'],
                                         average_revolutions=o['average_revolutions'], span_elements=o['span_elements'],
                                         wake_depth_radii=o['wake_depth_radii'], tandem_gap_radii=o['tandem_gap_radii'])
            case ={'case_directory': str(source), 'loads_files': dust_rotorcraft.loads_files(info),
                    'timeout_seconds': float(o['timeout_seconds'])}
            output = execute_adapter(get('dust'), configuration(record), case, root, cancelled=cancelled)
            result = dust_rotorcraft.results(output['data']['loads_texts'], info)
        except (AdapterError, ProcessFailure, dust_rotorcraft.DustRotorcraftError, OSError) as exc:
            detail = _failure_log(root)
            raise DustRunError(f'DUST run failed: {exc}' + (f' — DUST: {detail}' if detail else '')) from exc
        finally:
            shutil.rmtree(source, ignore_errors=True)
        result['working_directory'] = output['working_directory']
        return info, result

    info, result = once(False)
    isolated = None
    if layout != 'single' and o['isolated_reference']:
        _, isolated = once(True)
    omega = info['omega_rad_s']
    k_int = interference_factor(layout, head, info['radius_m'])
    rows = comparison(result, isolated, values, layout, k_int, omega)
    names = ROTOR_NAMES[layout]
    notes = [f'DUST free wake (hover): rigid blades as lifting lines at the closed-form collective {info["collective_deg"]:.3g}° and '
             f'coning {info["coning_deg"]:.3g}°, {values["rotor_rpm"]:.0f} rpm, vortex-particle wake; {info["revolutions"]} '
             f'revolutions of {info["steps_per_revolution"]} steps, means over the last {info["average_revolutions"]}. Not trimmed: '
             'the thrust is what the free wake gives at the closed-form collective.',
             'Induced power = DUST power − the closed-form profile power ½ρNΩ³c_d0∫cr³dr (the same C81 polar, c_d = c_d0 below the '
             f'stall: {info["profile_power_per_rotor_w"]:.4g} W per rotor); κ = P_i / (T^{{3/2}}/√(2ρA)), the pair over the sum of '
             'its rotors.']
    if layout != 'single':
        a, b = result['rotors'][:2]
        notes.append(f'The {names[1]} rotor carries {b["thrust_n"] / a["thrust_n"] * 100:.0f} % of the {names[0]} rotor\'s thrust at '
                     'the same collective and turns the other way; the closed form gives both the same thrust and the pair the '
                     f'interference factor {k_int:.4g}' + (' (Leishman ch. 3)' if layout == 'coaxial' else ' (disk overlap in momentum)'))
        if layout == 'tandem':
            notes.append(f'The rear rotor sits {info["tandem_gap_m"]:.3g} m above the front one in the DUST case (the closed form and '
                         'MBDyn put both disks in one plane, where overlapping blades would cross each other)')
        if isolated:
            notes.append(f'Interference from a second DUST run of one rotor alone at the same collective: κ alone '
                         f'{isolated["induced_power_factor"]:.3g}, pair {result["induced_power_factor"]:.3g}')
        else:
            notes.append('No isolated-rotor run: the interference factor is not computed')
    if helicopter.settings(head)['blade_structure'].get('model') == 'elastic':
        notes.append('The blade structure is elastic, but the DUST free wake flies rigid blades: the coupled DUST–MBDyn run is not '
                     'part of this level')
    ripple = max(r['thrust_ripple_n'] / max(abs(r['thrust_n']), 1e-9) for r in result['rotors'])
    if ripple > 0.05:
        notes.append(f'The thrust still varies by {ripple * 100:.0f} % (standard deviation) over the averaging window: run more '
                     'revolutions for a converged wake')
    out = {'case': 'hover', 'solver': 'dust', 'wake': 'dust', 'options': o, 'dust': result, 'isolated': isolated, 'trim': None,
           'closed_form': {k: values.get(k) for k in ('thrust_per_rotor_n', 'main_rotor_torque_nm', 'collective_hover_deg',
                                                      'coning_deg', 'figure_of_merit', 'rotor_rpm')},
           'interference_factor_closed_form': k_int, 'comparison': rows, 'program': (record.get('probe') or {}).get('version'),
           'working_directory': result['working_directory'], 'notes': notes, 'case_info': {k: info[k] for k in (
               'revolutions', 'steps_per_revolution', 'average_revolutions', 'span_elements', 'wake_depth_radii', 'tandem_gap_m', 'particles_max')}}
    json.dumps(out)
    return out
