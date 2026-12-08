"""DUST free-wake level of the helicopter rotor head: rotor–rotor interaction of coaxial and tandem pairs in hover.

DUST (mid-fidelity vortex-particle solver, Politecnico di Milano, MIT licence, <https://public.gitlab.polimi.it/DAER/dust>)
runs only as an independently installed external program (``nova.adapters.dust``). Nova writes a self-contained case from
the same inputs as the closed form (``nova.physics.helicopter.analyse``) and as the MBDyn case (``mbdyn_case``), and reads
back the integral loads of every rotor.

Model (input syntax of DUST 0.8.2-b, user manual ``DUST_user_manual`` and the ``examples/robin`` rotor):
- every rotor is a ``rotor`` multiplicity of one parametric lifting-line blade (``el_type = l``) on a fixed hub frame at
  the hub centre of the MBDyn case: rigid blades at constant speed, pitch θ₇₅ + twist(r) built into the sections, coning
  as the region dihedral (the closed-form coning, no flapping);
- the coaxial lower rotor and the tandem rear rotor turn the other way. DUST's mesh mirror is made for wings (left from
  right) and does not give a lifting line whose leading edge leads, so that rotor frame is turned upside down (half a turn
  about x) and spins about its own +z, which is −z in the vehicle; its blade carries the opposite pitch and coning. With
  the symmetric polar below (c_l odd, c_d even, c_m = 0) this is the reflection of an ordinary blade through the disk
  plane, the lift pointing up again;
- airfoil: a C81 table of the closed form's linear polar (c_l = a α to the stall, c_d = c_d0, c_m = 0, flat plate past
  the stall; as ``mbdyn_case.c81``), so the profile power is the closed form's and the difference is the induced power;
- wake: one panel row, then vortex particles with fast multipole, vortex stretching and diffusion; particles leaving the
  box (``wake_depth_radii`` below the lowest rotor) are removed. In hover the starting wake is pushed down by HCAS at the
  ideal induced velocity for the first ``hcas_revolutions``;
- air density ρ is DUST's ``rho_inf``, the free stream is zero (hover) and the reference speed the tip speed.

Read back: thrust F_z and torque −sign · M_z of each rotor in its hub frame, averaged over the last
``average_revolutions``. Induced power P_i = P − P₀ with P₀ = ½ ρ N Ω³ c_d0 ∫ c r³ dr (the closed form's profile power of
the same blade); induced-power factor κ = P_i / (T^{3/2} / √(2ρA)), of the pair over the sum of the rotors.

Frame: rotor axis +z, the coaxial upper rotor at z = +s/2, the tandem front rotor at x = −d/2 (x aft, as ``mbdyn_case``).
The rear rotor of a tandem sits ``tandem_gap_radii`` R above the front one (0.2 R by default, about the CH-47's): the
closed form and the MBDyn case put both disks in one plane, where the overlapping blades of the two rotors would cross
each other's lifting lines (DUST stops at once on a Mach number above 1).
"""
import json
import math
from pathlib import Path

import numpy as np

from nova.physics import dust_case, helicopter, mbdyn_case

INFO = 'nova_case.json'
SOUND_SPEED = 340.3
LAYOUTS = helicopter.LAYOUTS
ANALYSIS = 'loads_rotor{k}'


class DustRotorcraftError(ValueError):
    pass


def linear_polar(lift_slope, profile_drag, cl_max=1.25):
    """The closed form's linear polar as ``mbdyn_case.c81`` tabulates it: c_l = a α to the stall angle c_l,max / a, a linear
    blend to the flat plate (c_l = 1.1 sin 2α, c_d = c_d0 + 1.9 sin² α) by 25°, c_d = c_d0 before the stall. Returns
    f(α_deg, Re) → (c_l, c_d), the polar form ``dust_case.c81`` takes."""
    a, cd0 = float(lift_slope), float(profile_drag)
    stall = math.degrees(cl_max / a)

    def polar(alpha_deg, _reynolds=None):
        alpha = np.asarray(alpha_deg, float)
        rad = np.radians(alpha)
        cl = np.where(np.abs(alpha) <= stall + 1e-9, a * rad, 1.1 * np.sin(2 * rad))
        cd = np.where(np.abs(alpha) <= stall + 1e-9, cd0, np.maximum(cd0 + 1.9 * np.sin(rad)**2, cd0))
        blend = (np.abs(alpha) > stall) & (np.abs(alpha) < 25)
        w = (np.abs(alpha[blend]) - stall) / (25 - stall)
        cl[blend] = np.sign(alpha[blend]) * ((1 - w) * cl_max + w * 1.1 * math.sin(math.radians(50)))
        return cl, cd
    return polar


def rotor_centres(layout, geometry, R):
    """(hub centre, rotation sign) of every rotor, as in the MBDyn case."""
    return [(np.asarray(c, float), s) for c, s in mbdyn_case._rotors(layout, geometry, R)]


def _blade(r, c, pitch_deg, coning_deg, span_elements):
    """Parametric lifting-line blade along +y from the first station to the tip, quarter-chord reference line."""
    lines = ['mesh_file_type = parametric', 'el_type = l', '']
    lines += [f'starting_point = (/0.0, {r[0]:.6f}, 0.0/)', 'reference_chord_fraction = 0.25', '']
    span = r[-1] - r[0]
    for k in range(len(r)):
        lines += [f'! section {k + 1}: r = {r[k]:.5f} m', f'chord = {c[k]:.6f}', f'twist = {pitch_deg[k]:.6f}',
                  'airfoil_table = ./nova_polar.c81', '']
        if k < len(r) - 1:
            d = r[k + 1] - r[k]
            count = max(1, round(span_elements * d / span))
            tip = k == len(r) - 2
            # the region length along the coned span: its projection on the disk is the station spacing; the tip region
            # twice as many elements, refined towards the tip vortex
            lines += [f'span = {d / math.cos(math.radians(coning_deg)):.6f}', 'sweep = 0.0', f'dihed = {coning_deg:.6f}',
                      f'nelem_span = {max(3, 2 * count) if tip else count}', f'type_span = {"cosineOB" if tip else "uniform"}', '']
    return '\n'.join(lines) + '\n'


def write(directory, rotor, head, mass_kg, layout='single', *, density=1.225, closed=None, collective_deg=None,
          isolated=False, revolutions=12, steps_per_revolution=36, average_revolutions=2, span_elements=16, sections=9,
          wake_depth_radii=4.0, hcas_revolutions=3.0, tandem_gap_radii=0.2):
    """Write the DUST case (dust_pre.in, dust.in, dust_post.in, References.in, the blades, the C81 table and
    nova_case.json) into `directory`. `isolated` writes one rotor of the layout alone (the reference of the interference
    factor). Returns the case information."""
    if layout not in LAYOUTS:
        raise DustRotorcraftError(f'layout must be one of {", ".join(LAYOUTS)}')
    steps = int(steps_per_revolution)
    if not 12 <= steps <= 180:
        raise DustRotorcraftError('Steps per revolution must be 12–180')
    revolutions = int(revolutions)
    if not 3 <= revolutions <= 60:
        raise DustRotorcraftError('Revolutions must be 3–60')
    average_revolutions = int(average_revolutions)
    if not 1 <= average_revolutions < revolutions:
        raise DustRotorcraftError('Average over 1 revolution to fewer than the revolutions run')
    if not 4 <= int(span_elements) <= 60 or not 3 <= int(sections) <= 30:
        raise DustRotorcraftError('4–60 lifting-line elements and 3–30 sections per blade')
    if not 1.0 <= float(wake_depth_radii) <= 20.0:
        raise DustRotorcraftError('The wake box must reach 1–20 radii below the rotors')
    if not 0.0 <= float(tandem_gap_radii) <= 2.0:
        raise DustRotorcraftError('The tandem rear rotor must sit 0–2 radii above the front one')
    try:
        closed = closed or helicopter.analyse(rotor, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise DustRotorcraftError(str(exc)) from exc
    h = helicopter.settings(head)
    values, geometry = closed['values'], closed['geometry']
    stations = sorted(rotor['stations'], key=lambda s: s['radius_m'])
    rs = np.array([s['radius_m'] for s in stations], float)
    cs = np.array([s['chord_m'] for s in stations], float)
    R = float(rotor['radius_m'])
    N = int(rotor['blades'])
    tw = np.array([s['twist_deg'] for s in stations], float)
    tw = tw - np.interp(0.75 * R, rs, tw)
    theta75 = float(values['collective_hover_deg'] if collective_deg is None else collective_deg)
    if not -10 <= theta75 <= 30:
        raise DustRotorcraftError('Collective pitch must be within −10° and 30°')
    coning = float(values['coning_deg'])
    if h['hub_type'] == 'teetering':
        coning = float(geometry['precone_deg'])
    omega = values['rotor_rpm'] * math.pi / 30
    rho = float(density)
    r = np.linspace(rs[0], R, int(sections))
    c = np.interp(r, rs, cs)
    pitch = theta75 + np.interp(r, rs, tw)
    rotors = rotor_centres(layout, geometry, R)
    if layout == 'tandem':
        rotors[1] = (rotors[1][0] + np.array([0.0, 0.0, float(tandem_gap_radii) * R]), rotors[1][1])
    if isolated:
        rotors = [(np.zeros(3), 1)]
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    files = {'nova_polar.c81': dust_case.c81('nova_linear', linear_polar(h['lift_slope_per_rad'], h['profile_drag']),
                                             reynolds=max(1e4, float(np.interp(0.75 * R, rs, cs)) * omega * 0.75 * R / 1.5e-5)),
             'blade.in': _blade(r, c, pitch, coning, int(span_elements))}
    if any(s < 0 for _, s in rotors):
        # the counter-rotating rotor: an upside-down frame, the blade with the opposite pitch and coning
        files['blade_inverted.in'] = _blade(r, c, -pitch, -coning, int(span_elements))
    refs, pre, post = [], [], []
    period = 2 * math.pi / omega
    dt = period / steps
    tend = revolutions * period
    # results every other step: enough samples of the mean, half the output files
    stride = 2 if steps >= 24 else 1
    dt_out = stride * dt
    outputs = int(math.floor(tend / dt_out + 1e-6)) + 1          # output_start = T writes the initial state too
    for k, (centre, sign) in enumerate(rotors, start=1):
        refs += [f'reference_tag = Hub{k}', 'parent_tag = 0', f'origin = (/{centre[0]:.6f}, {centre[1]:.6f}, {centre[2]:.6f}/)',
                 'orientation = (/1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0/)', 'multiple = F', 'moving = F', '',
                 f'reference_tag = Rotor{k}', f'parent_tag = Hub{k}', 'origin = (/0.0, 0.0, 0.0/)',
                 'orientation = (/1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0/)' if sign > 0 else
                 'orientation = (/1.0,0.0,0.0, 0.0,-1.0,0.0, 0.0,0.0,-1.0/)', 'multiple = T', 'moving = F',
                 'multiplicity = {', '  mult_type = rotor', f'  n_blades = {N}', '  rot_axis = (/0.0, 0.0, 1.0/)',
                 f'  rot_rate = {omega:.8f}', '  psi_0 = 0.0', '  hub_offset = 0.0', '  n_dofs = 0', '}', '']
        pre += [f'comp_name = Rotor{k}', f'geo_file = {"blade.in" if sign > 0 else "blade_inverted.in"}', f'ref_tag = Rotor{k}', '']
        post += ['analysis = {', 'type = integral_loads', f'name = {ANALYSIS.format(k=k)}', 'start_res = 1', f'end_res = {outputs}',
                 'step_res = 1', 'format = dat', f'component = Rotor{k}', f'reference_tag = Hub{k}', '}', '']
    files['References.in'] = '\n'.join(refs)
    files['dust_pre.in'] = '\n'.join(pre + ['file_name = ./geo_input.h5', ''])
    files['dust_post.in'] = '\n'.join(['data_basename = ./Output/nova', 'basename = ./Postpro/nova', ''] + post)

    # the particle box: 1.5 R around the disks, from wake_depth_radii R below the lowest rotor to R above the highest
    centres = np.array([c for c, _ in rotors])
    lo = centres.min(axis=0) - np.array([1.5 * R, 1.5 * R, float(wake_depth_radii) * R])
    hi = centres.max(axis=0) + np.array([1.5 * R, 1.5 * R, 1.0 * R])
    box = 2.0 * R
    n_box = np.maximum(1, np.ceil((hi - lo) / box - 1e-9)).astype(int)
    thrust = values['thrust_per_rotor_n']
    v_ideal = math.sqrt(max(thrust, 0.0) / (2 * rho * math.pi * R**2))
    per_step = len(rotors) * N * (int(span_elements) + 2)
    particles = int(min(2_000_000, max(20_000, 1.3 * per_step * steps * revolutions)))
    files['dust.in'] = '\n'.join([
        'basename = ./Output/nova', '', 'u_inf = (/ 0.0, 0.0, 0.0 /)', f'u_ref = {omega * R:.6f}', f'rho_inf = {rho:.6f}',
        f'a_inf = {SOUND_SPEED}', '',
        'tstart = 0.0', f'tend = {tend:.8f}', f'dt = {dt:.8f}', f'dt_out = {dt_out:.8f}', 'output_start = T', '',
        'geometry_file = geo_input.h5', 'reference_file = ./References.in', '',
        'fmm = T', 'vortstretch = T', 'diffusion = T', 'penetration_avoidance = F', '',
        'n_wake_panels = 1', f'n_wake_particles = {particles}',
        f'particles_box_min = (/ {lo[0]:.4f}, {lo[1]:.4f}, {lo[2]:.4f} /)',
        f'particles_box_max = (/ {hi[0]:.4f}, {hi[1]:.4f}, {hi[2]:.4f} /)', '',
        f'box_length = {box:.4f}', f'n_box = (/ {n_box[0]}, {n_box[1]}, {n_box[2]} /)',
        f'octree_origin = (/ {lo[0]:.4f}, {lo[1]:.4f}, {lo[2]:.4f} /)', 'n_octree_levels = 5', 'min_octree_part = 5',
        'multipole_degree = 2', '',
        # hover: the starting vortex is pushed out at the ideal induced velocity, then the wake develops on its own
        'HCAS = T', f'HCAS_time = {hcas_revolutions * period:.6f}', f'HCAS_velocity = (/ 0.0, 0.0, {-v_ideal:.6f} /)', '',
        'll_tol = 1.0e-4', 'll_damp = 25.0', ''])
    for name, text in files.items():
        (directory / name).write_text(text)
    (directory / 'Output').mkdir(exist_ok=True)
    (directory / 'Postpro').mkdir(exist_ok=True)
    k0 = float(np.trapezoid(cs * rs**3, rs))
    info = {'layout': layout, 'isolated': bool(isolated), 'radius_m': R, 'blades': N, 'omega_rad_s': omega, 'density_kg_m3': rho,
            'collective_deg': theta75, 'coning_deg': coning, 'period_s': period, 'time_step_s': dt, 'output_step_s': dt_out,
            'final_time_s': tend, 'revolutions': revolutions, 'steps_per_revolution': steps, 'average_revolutions': average_revolutions,
            'outputs': outputs, 'particles_max': particles, 'span_elements': int(span_elements), 'wake_depth_radii': float(wake_depth_radii),
            'tandem_gap_m': float(tandem_gap_radii) * R if layout == 'tandem' and not isolated else None,
            'profile_power_per_rotor_w': 0.5 * rho * N * omega**3 * float(h['profile_drag']) * k0,
            'rotors': [{'index': k, 'centre_m': [float(x) for x in centre], 'sign': int(sign),
                        'loads_file': f'Postpro/nova_{ANALYSIS.format(k=k)}.dat'} for k, (centre, sign) in enumerate(rotors, start=1)],
            'files': sorted(files) + [INFO]}
    (directory / INFO).write_text(json.dumps(info, indent=1))
    return info


def loads_files(info):
    return [r['loads_file'] for r in info['rotors']]


def results(texts, info):
    """Per-rotor and pair means over the last `average_revolutions` from the integral-loads texts {file: text}."""
    rho, R, omega = info['density_kg_m3'], info['radius_m'], info['omega_rad_s']
    area = math.pi * R**2
    window = (info['final_time_s'] - info['average_revolutions'] * info['period_s'], info['final_time_s'])
    p0 = info['profile_power_per_rotor_w']
    rotors = []
    for rotor in info['rotors']:
        text = texts.get(rotor['loads_file'])
        if text is None:
            raise DustRotorcraftError(f'DUST output missing: {rotor["loads_file"]}')
        try:
            loads = dust_case.read_loads(text)
        except dust_case.DustError as exc:
            raise DustRotorcraftError(str(exc)) from exc
        t = loads[:, 0]
        keep = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
        if keep.sum() < 3:
            raise DustRotorcraftError('The DUST run is shorter than the averaging window')
        thrust = float(loads[keep, 3].mean())
        torque = float(np.mean(-rotor['sign'] * loads[keep, 6]))
        power = torque * omega
        induced = power - p0
        ideal = max(thrust, 0.0)**1.5 / math.sqrt(2 * rho * area)
        rotors.append({'index': rotor['index'], 'centre_m': rotor['centre_m'], 'sign': rotor['sign'], 'thrust_n': thrust,
                       'torque_nm': torque, 'power_w': power, 'induced_power_w': induced, 'ideal_induced_power_w': ideal,
                       'induced_power_factor': induced / ideal if ideal > 0 else None,
                       'figure_of_merit': ideal / power if power > 0 else None,
                       'thrust_ripple_n': float(loads[keep, 3].std()), 'samples': int(keep.sum()),
                       'thrust_history': [[float(a), float(b)] for a, b in zip(t, loads[:, 3])]})
    total_thrust = sum(r['thrust_n'] for r in rotors)
    induced = sum(r['induced_power_w'] for r in rotors)
    ideal = sum(r['ideal_induced_power_w'] for r in rotors)
    return {'rotors': rotors, 'thrust_total_n': total_thrust, 'power_total_w': sum(r['power_w'] for r in rotors),
            'induced_power_w': induced, 'induced_power_factor': induced / ideal if ideal > 0 else None,
            'profile_power_per_rotor_w': p0, 'window_s': list(window)}


def read_results(directory):
    directory = Path(directory)
    info = json.loads((directory / INFO).read_text())
    texts = {name: (directory / name).read_text(errors='replace') for name in loads_files(info) if (directory / name).is_file()}
    return results(texts, info)
