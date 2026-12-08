"""Free-wake level of the helicopter rotor head: DUST (vortex particles) next to the closed form, in hover and forward flight.

Builds the DUST case (``nova.physics.dust_rotorcraft``) from the blade, the rotor-head settings and the vehicle mass, runs
it through the DUST integration configured in Settings → Integrations (``nova.adapters.dust``; DUST is MIT software
installed independently and only executed) and compares thrust, torque, induced power and flapping with
``nova.physics.helicopter.analyse`` (hover) and ``helicopter.trim_forward`` (forward flight). For a coaxial or tandem pair
in hover a run of one rotor alone gives the isolated induced-power factor, and their ratio the interference factor DUST
predicts, next to the closed form's (1.2808 coaxial, √(2A / (2A − A_ov)) tandem).

Trim (``trim``, as the MBDyn check, ``mbdyn_rotor``): the collective is adjusted until the rotors carry the closed-form
thrust within ``trim_tolerance_pct``: first step from the blade-element–momentum slope in hover
(``mbdyn_rotor.thrust_slope``), then secant steps on the DUST runs (``mbdyn_rotor.next_collective``), steps of at most 4°.
A single rotor trims its thrust to the weight (in forward flight to the closed-form trim thrust); a tandem pair trims each
rotor to half of it; a coaxial pair trims the total thrust and balances the torques of the two rotors with the upper and
lower collectives (``coaxial_trim = 'torque'``; quasi-Newton on both, the Jacobian from the same slope and dQ/dθ =
(3/2) κ v_i dT/dθ / Ω, updated by Broyden's rule), or trims only the total thrust at one collective (``'thrust'``).
Every trim step continues the previous run (its wake and solution, ``trim_revolutions`` more revolutions) instead of
starting again.

Flapping: the blades are rigid and their flapping is prescribed in DUST, β = β₀ + β₁c cos ψ + β₁s sin ψ on the flap hinge.
At each run the hinge moment of blade 1 gives the flapping that balances it, by harmonic balance of the rigid flapping
blade of the closed form (I_β, ν_β, spring, pitch–flap coupling; Johnson, Rotorcraft Aeromechanics, ch. 5 and 9):
I_β Ω² ν² β₀ − K_β β_p = M₀ and I_β Ω² (ν² − 1) β₁ = M₁; Newton steps with the hover flap damping γ/8 as the
aerodynamic part of the Jacobian, together with the collective steps, until the step is below ``flap_tolerance_deg``.
Forward flight starts from the closed-form trim at the rotor head's forward speed (shaft tilt from the trim, zero without
a fuselage drag area, as the MBDyn case): with ``cyclic_mode = 'zero'`` the cyclic is held at zero as in the MBDyn
forward case and the closed-form flapping a₁, b₁ (cyclic held at the hover value) is the reference; with ``'trim'`` the
cyclic is the closed-form trim cyclic, which levels the tip-path plane with the shaft in the closed form (a₁ = b₁ = 0).

Offered as the "DUST free wake" option of the MBDyn rotor check (``mbdyn_rotor.run`` with ``wake = 'dust'``).
"""
import json
import math
import shutil
import time
import uuid
from pathlib import Path

import numpy as np

from nova.application.mbdyn_rotor import next_collective, thrust_slope
from nova.physics import dust_rotorcraft, helicopter

OPTIONS = {'case': 'hover', 'revolutions': None, 'steps_per_revolution': 36, 'average_revolutions': 2, 'span_elements': 16,
           'wake_depth_radii': 4.0, 'wake_length_radii': 3.0, 'tandem_gap_radii': 0.2, 'isolated_reference': True,
           'trim': True, 'trim_tolerance_pct': 1.0, 'trim_runs': 5, 'trim_revolutions': 4, 'flap_tolerance_deg': 0.1,
           'cyclic_mode': 'zero', 'coaxial_trim': 'torque', 'timeout_seconds': 3600.0, 'dust_integration_id': ''}
CASES = ('hover', 'forward')
REVOLUTIONS = {'hover': 12, 'forward': 8}
CYCLIC_MODES = ('zero', 'trim')
COAXIAL_TRIMS = ('torque', 'thrust')
ROTOR_NAMES = {'single': ('',), 'coaxial': ('upper', 'lower'), 'tandem': ('front', 'rear')}
MAX_STEP = math.radians(4)          # the trim step of mbdyn_rotor.next_collective
MAX_FLAP_STEP = math.radians(3)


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


def _number(o, key, low, high, integer=False):
    value = o[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high or (integer and value != int(value)):
        raise DustRunError(f'{key} must be {"an integer" if integer else "a number"} in {low:g}–{high:g}')
    return int(value) if integer else float(value)


def options(raw):
    o = {**OPTIONS, **{k: v for k, v in (raw or {}).items() if k in OPTIONS and v is not None}}
    if o['case'] not in CASES:
        raise DustRunError('The DUST free wake runs the hover and forward-flight cases')
    if o['revolutions'] is None:
        o['revolutions'] = REVOLUTIONS[o['case']]
    for key, low, high in (('revolutions', 3, 60), ('steps_per_revolution', 12, 180), ('average_revolutions', 1, 20),
                           ('span_elements', 4, 60), ('trim_runs', 2, 10), ('trim_revolutions', 2, 30)):
        o[key] = _number(o, key, low, high, integer=True)
    if o['average_revolutions'] >= o['revolutions']:
        raise DustRunError('Average over fewer revolutions than the run')
    for key, low, high in (('wake_depth_radii', 1, 20), ('wake_length_radii', 1, 20), ('timeout_seconds', 1e-3, 4 * 3600),
                           ('tandem_gap_radii', 0, 2), ('trim_tolerance_pct', 0.1, 10), ('flap_tolerance_deg', 0.01, 2)):
        o[key] = _number(o, key, low, high)
    if o['cyclic_mode'] not in CYCLIC_MODES:
        raise DustRunError(f'cyclic_mode must be one of {", ".join(CYCLIC_MODES)}')
    if o['coaxial_trim'] not in COAXIAL_TRIMS:
        raise DustRunError(f'coaxial_trim must be one of {", ".join(COAXIAL_TRIMS)}')
    o['isolated_reference'] = bool(o['isolated_reference'])
    o['trim'] = bool(o['trim'])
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


# ---------------------------------------------------------------- flapping: harmonic balance of the rigid blade
def flap_model(closed, head):
    """What the flap balance needs of the closed form: I_β Ω², ν² (no coupling), γ/8, tan δ₃, the spring moment K_β β_p
    towards the precone, the precone and whether the coning is fixed (teetering hub)."""
    v, g = closed['values'], closed['geometry']
    h = helicopter.settings(head)
    omega = v['rotor_rpm'] * math.pi / 30
    precone = math.radians(g['precone_deg'])
    return {'i_omega2': v['flap_inertia_kg_m2'] * omega**2, 'nu2': v['flap_frequency_no_coupling_per_rev']**2,
            'g8': v['lock_number'] / 8, 'tan_delta3': math.tan(math.radians(float(h.get('delta3_deg') or 0.0))),
            'spring_moment': float(h.get('flap_spring_nm_per_rad') or 0.0) * precone, 'precone': precone,
            'teetering': h['hub_type'] == 'teetering'}


def flap_step(model, flapping_deg, moment_nm, collective_step=0.0):
    """Newton step (degrees) of the flapping (β₀, β₁c, β₁s) that balances the measured hinge moment (M₀, M₁c, M₁s) of
    the blade at the prescribed flapping: residual M − I_β Ω² diag(ν², ν² − 1, ν² − 1) β + K_β β_p; the aerodynamic
    Jacobian of the hover flap equation (damping γ/8 between the cosine and sine terms, the pitch–flap coupling
    −γ/8 tan δ₃ on each). The coning also follows the collective step (rad) the trim takes at the same time,
    Δβ₀ = γ/8 Δθ / (ν² + γ/8 tan δ₃). The teetering hub keeps its coning at the precone."""
    m = model
    beta = np.radians(flapping_deg)
    k = m['i_omega2'] * np.diag([m['nu2'], m['nu2'] - 1, m['nu2'] - 1])
    c = m['g8'] * m['tan_delta3']
    aero = m['i_omega2'] * np.array([[-c, 0.0, 0.0], [0.0, -c, -m['g8']], [0.0, m['g8'], -c]])
    residual = np.asarray(moment_nm, float) - k @ beta + np.array([m['spring_moment'], 0.0, 0.0])
    jacobian = aero - k
    step = np.zeros(3)
    keep = slice(1, 3) if m['teetering'] else slice(0, 3)
    step[keep] = -np.linalg.solve(jacobian[keep, keep], residual[keep])
    if not m['teetering']:
        step[0] += m['g8'] * collective_step / (m['nu2'] + c)
    return np.degrees(np.clip(step, -MAX_FLAP_STEP, MAX_FLAP_STEP))


# ---------------------------------------------------------------- collective trim
class CollectiveTrim:
    """Collective of every rotor towards its target (see the module notes). `values`: the closed-form hover values."""

    def __init__(self, layout, mode, start_deg, target_n, values, head, density, radius, low_deg, high_deg):
        self.layout, self.mode = layout, mode
        self.count = 1 if layout == 'single' else 2
        self.slope = thrust_slope(values, head, density, radius)             # N/rad, one rotor
        self.target = target_n                                                # per rotor
        self.low, self.high = math.radians(low_deg), math.radians(high_deg)
        self.theta = [math.radians(start_deg)] * self.count
        self.history = []                                                     # (collectives rad, thrusts, torques)
        v_i = math.sqrt(target_n / (2 * density * math.pi * radius**2))
        self.torque_slope = 1.5 * helicopter.KAPPA * v_i * self.slope / (values['rotor_rpm'] * math.pi / 30)
        self.jacobian = np.array([[self.slope, self.slope], [self.torque_slope, -self.torque_slope]])

    def torque_balanced(self):
        return self.layout == 'coaxial' and self.mode == 'torque'

    def errors(self, thrusts, torques):
        """Thrust error (% of the target of the pair or rotor) and, for the torque-balanced coaxial pair, the torque
        difference (% of the mean torque)."""
        if self.layout == 'tandem':
            thrust = max((t - self.target) / self.target * 100 for t in thrusts) if all(t >= self.target for t in thrusts) else \
                max(abs(t - self.target) / self.target * 100 for t in thrusts) * (1 if sum(thrusts) >= 2 * self.target else -1)
        else:
            thrust = (sum(thrusts) - self.count * self.target) / (self.count * self.target) * 100
        torque = None
        if self.torque_balanced():
            torque = (torques[0] - torques[1]) / (0.5 * abs(torques[0] + torques[1])) * 100
        return thrust, torque

    def converged(self, thrusts, torques, tolerance_pct):
        if self.layout == 'tandem':
            ok = all(abs(t - self.target) <= tolerance_pct / 100 * self.target for t in thrusts)
        else:
            ok = abs(self.errors(thrusts, torques)[0]) <= tolerance_pct
        torque = self.errors(thrusts, torques)[1]
        return ok and (torque is None or abs(torque) <= tolerance_pct)

    def step(self, thrusts, torques):
        """Record the run and move the collectives; returns the step of each rotor (rad)."""
        self.history.append((list(self.theta), list(thrusts), list(torques)))
        before = list(self.theta)
        if self.layout == 'single' or (self.layout == 'coaxial' and self.mode == 'thrust'):
            history = [(th[0], sum(t)) for th, t, _ in self.history]
            self.theta = [next_collective(history, self.count * self.target, self.count * self.slope)] * self.count
        elif self.layout == 'tandem':
            self.theta = [next_collective([(th[k], t[k]) for th, t, _ in self.history], self.target, self.slope) for k in range(2)]
        else:
            # the coaxial pair: total thrust and torque balance on both collectives, Broyden's update of the Jacobian
            f = np.array([sum(thrusts), torques[0] - torques[1]])
            if len(self.history) > 1:
                th0, t0, q0 = self.history[-2]
                dx = np.array(before) - np.array(th0)
                df = f - np.array([sum(t0), q0[0] - q0[1]])
                if dx @ dx > 1e-12:
                    self.jacobian = self.jacobian + np.outer(df - self.jacobian @ dx, dx) / (dx @ dx)
            try:
                step = np.linalg.solve(self.jacobian, np.array([2 * self.target, 0.0]) - f)
            except np.linalg.LinAlgError:
                step = np.linalg.lstsq(self.jacobian, np.array([2 * self.target, 0.0]) - f, rcond=None)[0]
            self.theta = list(np.array(before) + np.clip(step, -MAX_STEP, MAX_STEP))
        self.theta = [min(self.high, max(self.low, float(x))) for x in self.theta]
        return [a - b for a, b in zip(self.theta, before)]


def _pct(a, b):
    return (a - b) / abs(b) * 100 if a is not None and b not in (None, 0) else None


def _row(key, label, unit, value, closed):
    return {'key': key, 'label': label, 'unit': unit, 'value': value, 'closed_form': closed, 'difference_pct': _pct(value, closed)}


def comparison(result, isolated, reference, layout, k_int, omega, *, forward=False, collectives=None, flapping=None,
               reference_flapping=None, reference_collective=None):
    """Rows quantity · DUST · closed form · difference (%). The closed form gives every rotor of a pair the same thrust,
    torque and flapping, and the pair the induced-power factor κ · k_int (κ = 1.15). In forward flight the reference is
    the closed-form trim at that speed (``helicopter.trim_forward``)."""
    names = ROTOR_NAMES[layout]
    rotors = result['rotors']
    T, Q = reference['thrust_per_rotor_n'], reference['main_rotor_torque_nm']
    rows = []
    for k, (rotor, name) in enumerate(zip(rotors, names)):
        tag = f', {name} rotor' if name else ''
        if collectives is not None:
            rows.append(_row(f'collective_{rotor["index"]}_deg', f'Collective in trim θ₇₅{tag}', '°', collectives[k], reference_collective))
        rows += [_row(f'thrust_{rotor["index"]}_n', f'Thrust{tag}', 'N', rotor['thrust_n'], T),
                 _row(f'torque_{rotor["index"]}_nm', f'Torque{tag}', 'N·m', rotor['torque_nm'], Q)]
        if flapping is not None:
            b0, b1c, b1s = flapping[k]
            r0, r1c, r1s = reference_flapping
            rows.append(_row(f'coning_{rotor["index"]}_deg', f'Coning{tag}', '°', b0, r0))
            if forward:
                rows += [_row(f'longitudinal_flapping_{rotor["index"]}_deg', f'Longitudinal flapping a₁{tag}', '°', -b1c, -r1c),
                         _row(f'lateral_flapping_{rotor["index"]}_deg', f'Lateral flapping b₁{tag}', '°', -b1s, -r1s)]
    if len(rotors) > 1:
        rows += [_row('thrust_total_n', 'Thrust of the pair', 'N', result['thrust_total_n'], T * len(rotors))]
    rows.append(_row('power_w', 'Rotor power' if len(rotors) == 1 else 'Power of the pair', 'W', result['power_total_w'], Q * omega * len(rotors)))
    if not forward:
        rows.append(_row('induced_power_factor', 'Induced-power factor κ' + (' of the pair' if len(rotors) > 1 else ''), '—',
                         result['induced_power_factor'], helicopter.KAPPA * k_int))
        if len(rotors) == 1:
            rows.append(_row('figure_of_merit', 'Figure of merit', '—', rotors[0]['figure_of_merit'], reference['figure_of_merit']))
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
    """Write, run (and trim) and read the DUST case of the layout in hover or forward flight (and of one rotor alone for a
    pair in hover); returns the DUST values, the closed form and their comparison, in the format of ``mbdyn_rotor.run``."""
    import database
    from nova.adapters.base import AdapterError, execute_adapter
    from nova.adapters.process import ProcessFailure
    from nova.adapters.registry import get
    from nova.application.external import configuration
    o = options(raw_options)
    record = integration(o.get('dust_integration_id') or None)
    h = helicopter.settings(head)
    try:
        closed = helicopter.analyse(blade, head, mass_kg, layout, None, density)
        forward = None
        if o['case'] == 'forward':
            speed = float(h.get('forward_speed_m_s') or 0.0)
            if speed <= 0:
                raise DustRunError('Set the forward speed of the rotor head for the forward-flight case')
            forward = helicopter.trim_forward(blade, head, mass_kg, layout, 0.0, density, [speed], closed)['rows'][-1]
    except helicopter.HelicopterError as exc:
        raise DustRunError(str(exc)) from exc
    values, geometry = closed['values'], closed['geometry']
    count = 1 if layout == 'single' else 2
    R = float(blade['radius_m'])
    omega = values['rotor_rpm'] * math.pi / 30
    root = database.DB_PATH.parent / 'external-runs' / str(uuid.uuid4())
    teeter = h['hub_type'] == 'teetering'
    reference = forward or values
    reference_collective = forward['collective_deg'] if forward else values['collective_hover_deg']
    coning = geometry['precone_deg'] if teeter else (forward or values)['coning_deg']
    if forward and o['cyclic_mode'] == 'zero':
        # cyclic held at zero (as the MBDyn forward case): the closed-form blow-back is the reference and the start
        cyclic = (0.0, 0.0)
        reference_flapping = (coning, -forward['a1_deg'], -forward['b1_deg'])
    elif forward:
        # the closed-form trim cyclic θ₁c, θ₁s (lateral, −longitudinal): the tip-path plane square to the shaft
        cyclic = (forward['cyclic_lat_deg'], -forward['cyclic_long_deg'])
        reference_flapping = (coning, 0.0, 0.0)
    else:
        cyclic, reference_flapping = (0.0, 0.0), (coning, 0.0, 0.0)
    speed, tilt = (forward['speed_m_s'], forward['tilt_deg']) if forward else (0.0, 0.0)
    trim = CollectiveTrim(layout, o['coaxial_trim'], reference_collective, reference['thrust_per_rotor_n'], values, head, density, R,
                          h['collective_min_deg'], h['collective_max_deg'])
    model = flap_model(closed, head)
    flapping = [list(reference_flapping) for _ in range(count)]

    def once(collectives, flapping, restart=None, isolated=False):
        source = root / ('dust_isolated' if isolated else 'dust_source')
        revolutions = o['trim_revolutions'] if restart else o['revolutions']
        try:
            info = dust_rotorcraft.write(source, blade, head, mass_kg, layout, density=density, closed=closed, isolated=isolated,
                                         collective_deg=collectives, cyclic_deg=cyclic, flapping_deg=flapping, speed_m_s=speed,
                                         shaft_tilt_deg=tilt, revolutions=revolutions, steps_per_revolution=o['steps_per_revolution'],
                                         average_revolutions=min(o['average_revolutions'], revolutions - 1),
                                         span_elements=o['span_elements'], wake_depth_radii=o['wake_depth_radii'],
                                         wake_length_radii=o['wake_length_radii'], tandem_gap_radii=o['tandem_gap_radii'],
                                         restart=restart, particle_revolutions=o['revolutions'])
            case = {'case_directory': str(source), 'loads_files': dust_rotorcraft.loads_files(info),
                    'timeout_seconds': float(o['timeout_seconds'])}
            started = time.monotonic()
            output = execute_adapter(get('dust'), configuration(record), case, root, cancelled=cancelled)
            result = dust_rotorcraft.results(output['data']['loads_texts'], info)
        except (AdapterError, ProcessFailure, dust_rotorcraft.DustRotorcraftError, OSError) as exc:
            detail = _failure_log(root)
            raise DustRunError(f'DUST run failed: {exc}' + (f' — DUST: {detail}' if detail else '')) from exc
        finally:
            shutil.rmtree(source, ignore_errors=True)
        result['working_directory'] = output['working_directory']
        result['run_seconds'] = time.monotonic() - started
        return info, result

    runs, restart, previous = [], None, None
    converged = False
    for attempt in range(o['trim_runs'] if o['trim'] else 1):
        collectives = [math.degrees(x) for x in trim.theta]
        info, result = once(collectives, flapping, restart)
        if previous:
            # the result files of the run continued: only its loads are kept
            shutil.rmtree(Path(previous) / 'Output', ignore_errors=True)
        previous = result['working_directory']
        thrusts = [r['thrust_n'] for r in result['rotors']]
        torques = [r['torque_nm'] for r in result['rotors']]
        thrust_error, torque_error = trim.errors(thrusts, torques)
        steps = [flap_step(model, f, r['flap_moment_nm']) for f, r in zip(flapping, result['rotors'])]
        runs.append({'collective_deg': collectives, 'flapping_deg': [list(f) for f in flapping], 'thrust_n': thrusts, 'torque_nm': torques,
                     'thrust_error_pct': thrust_error, 'torque_difference_pct': torque_error,
                     'flap_step_deg': [[float(x) for x in s] for s in steps], 'revolutions': info['revolutions'],
                     'seconds': result['run_seconds'], 'continued': bool(restart)})
        flap_ok = all(np.max(np.abs(s)) <= o['flap_tolerance_deg'] for s in steps)
        converged = trim.converged(thrusts, torques, o['trim_tolerance_pct']) and flap_ok
        if not o['trim'] or converged or attempt == o['trim_runs'] - 1:
            break
        moves = trim.step(thrusts, torques)
        flapping = [list(np.array(f) + flap_step(model, f, r['flap_moment_nm'], move))
                    for f, r, move in zip(flapping, result['rotors'], moves)]
        restart = dust_rotorcraft.restart_files(previous)
    final = runs[-1]
    isolated = None
    if layout != 'single' and o['isolated_reference'] and not forward:
        # one rotor alone at the closed-form collective and coning, not trimmed: its κ is the isolated reference
        _, isolated = once(values['collective_hover_deg'], (coning, 0.0, 0.0), isolated=True)
    k_int = interference_factor(layout, head, info['radius_m'])
    rows = comparison(result, isolated, reference, layout, k_int, omega, forward=bool(forward),
                      collectives=final['collective_deg'] if o['trim'] else None, flapping=final['flapping_deg'],
                      reference_flapping=reference_flapping, reference_collective=reference_collective)
    names = ROTOR_NAMES[layout]
    trim_out = None
    if o['trim']:
        trim_out = {'converged': converged, 'collective_deg': final['collective_deg'], 'thrust_error_pct': final['thrust_error_pct'],
                    'torque_difference_pct': final['torque_difference_pct'], 'flapping_deg': final['flapping_deg'],
                    'target_thrust_n': reference['thrust_per_rotor_n'] * count, 'runs': runs,
                    'coaxial': o['coaxial_trim'] if layout == 'coaxial' else None}
    case_label = f'forward flight at {speed:.3g} m/s (μ {forward["mu"]:.3f})' if forward else 'hover'
    notes = [f'DUST free wake ({case_label}): rigid blades as lifting lines on a flap hinge and a pitch bearing, '
             f'{values["rotor_rpm"]:.0f} rpm, vortex-particle wake; {o["revolutions"]} revolutions of {info["steps_per_revolution"]} steps'
             + (f', each trim step {o["trim_revolutions"]} more continuing the previous run' if len(runs) > 1 else '')
             + f', means over the last {info["average_revolutions"]}.']
    if o['trim']:
        target = 'weight' if not forward else 'closed-form trim thrust'
        share = {'single': f'the {target}', 'tandem': f'half the {target} on each rotor',
                 'coaxial': f'the {target} with the rotor torques balanced' if o['coaxial_trim'] == 'torque' else f'the {target} (total, one collective)'}[layout]
        collective_text = ' / '.join(f'{x:.3g}°' for x in final['collective_deg'])
        notes.insert(0, f'Trimmed in {len(runs)} DUST runs to {share}: collective {collective_text} (closed form {reference_collective:.3g}°), '
                        f'thrust {final["thrust_error_pct"]:+.2g} %'
                        + (f', torque difference {final["torque_difference_pct"]:+.2g} %' if final['torque_difference_pct'] is not None else '')
                        + ('' if converged else f' — NOT within {o["trim_tolerance_pct"]:g} % and {o["flap_tolerance_deg"]:g}° of flapping '
                           f'after {len(runs)} runs: run more trim steps'))
        if layout == 'coaxial' and o['coaxial_trim'] == 'torque' and not converged and final['torque_difference_pct'] is not None \
                and abs(final['torque_difference_pct']) > o['trim_tolerance_pct']:
            notes.append('The coaxial torque balance did not converge: choose the total-thrust trim (one collective) to trim only the thrust')
    else:
        notes.insert(0, f'Not trimmed: DUST flies the closed-form collective {reference_collective:.3g}° and its flapping')
    notes.append('Flapping: prescribed on the flap hinge in DUST and balanced against the hinge moment DUST returns (harmonic balance '
                 'of the rigid blade with the closed form\'s inertia, flap frequency and spring; no lag motion, no blade elasticity)'
                 + (f'; the last flapping step was {max(abs(x) for s in final["flap_step_deg"] for x in s):.2g}°' if o['trim'] else ''))
    notes.append('Induced power = DUST power − the closed-form profile power ½ρNΩ³c_d0∫cr³dr (the same C81 polar, c_d = c_d0 below the '
                 f'stall: {info["profile_power_per_rotor_w"]:.4g} W per rotor); κ = P_i / (T^{{3/2}}/√(2ρA)), the pair over the sum of '
                 'its rotors.')
    if forward:
        notes.append(f'Forward flight: the closed form is its trim at {speed:.3g} m/s (μ {forward["mu"]:.3f}), rotor alone, shaft tilt '
                     f'{tilt:.3g}°; ' + ('cyclic held at zero as in the MBDyn forward case, the flapping a₁, b₁ of the closed form with '
                                         'the hover cyclic as reference' if o['cyclic_mode'] == 'zero' else
                                         f'the closed-form trim cyclic θ₁c {cyclic[0]:.3g}°, θ₁s {cyclic[1]:.3g}°, which levels the '
                                         'tip-path plane with the shaft in the closed form (a₁ = b₁ = 0)')
                     + f'; particles removed {o["wake_length_radii"]:g} R downstream of the disk')
    if layout != 'single':
        a, b = result['rotors'][:2]
        notes.append(f'The {names[1]} rotor carries {b["thrust_n"] / a["thrust_n"] * 100:.0f} % of the {names[0]} rotor\'s thrust '
                     f'and {b["torque_nm"] / a["torque_nm"] * 100:.0f} % of its torque and turns the other way; the closed form gives both '
                     f'the same thrust and the pair the interference factor {k_int:.4g}'
                     + (' (Leishman ch. 3)' if layout == 'coaxial' else ' (disk overlap in momentum)'))
        if layout == 'tandem':
            notes.append(f'The rear rotor sits {info["tandem_gap_m"]:.3g} m above the front one in the DUST case (the closed form and '
                         'MBDyn put both disks in one plane, where overlapping blades would cross each other)')
        if isolated:
            notes.append(f'Interference from a run of one rotor alone at the closed-form collective {values["collective_hover_deg"]:.3g}° '
                         f'(not trimmed): κ alone {isolated["induced_power_factor"]:.3g}, pair {result["induced_power_factor"]:.3g}')
        elif not forward:
            notes.append('No isolated-rotor run: the interference factor is not computed')
    if h['blade_structure'].get('model') == 'elastic':
        notes.append('The blade structure is elastic, but the DUST free wake flies rigid blades: the coupled DUST–MBDyn run is not '
                     'part of this level')
    ripple = max(r['thrust_ripple_n'] / max(abs(r['thrust_n']), 1e-9) for r in result['rotors'])
    if ripple > 0.05:
        notes.append(f'The thrust still varies by {ripple * 100:.0f} % (standard deviation) over the averaging window: run more '
                     'revolutions for a converged wake')
    closed_keys = ('thrust_per_rotor_n', 'main_rotor_torque_nm', 'collective_hover_deg', 'coning_deg', 'figure_of_merit', 'rotor_rpm')
    out = {'case': o['case'], 'solver': 'dust', 'wake': 'dust', 'options': o, 'dust': result, 'isolated': isolated, 'trim': trim_out,
           'closed_form': {k: values.get(k) for k in closed_keys}, 'forward': forward,
           'interference_factor_closed_form': k_int, 'comparison': rows, 'program': (record.get('probe') or {}).get('version'),
           'working_directory': result['working_directory'], 'notes': notes, 'case_info': {k: info.get(k) for k in (
               'revolutions', 'steps_per_revolution', 'average_revolutions', 'span_elements', 'wake_depth_radii', 'wake_length_radii',
               'tandem_gap_m', 'particles_max', 'speed_m_s', 'advance_ratio', 'shaft_tilt_deg')},
           'run_seconds': sum(r['seconds'] for r in runs) + (isolated['run_seconds'] if isolated else 0.0)}
    out['case_info']['revolutions'] = o['revolutions']
    json.dumps(out)
    return out
