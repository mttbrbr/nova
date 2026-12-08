"""DUST free-wake level of the helicopter rotor head: hover and forward flight of a single rotor, a coaxial or a tandem pair.

DUST (mid-fidelity vortex-particle solver, Politecnico di Milano, MIT licence, <https://public.gitlab.polimi.it/DAER/dust>)
runs only as an independently installed external program (``nova.adapters.dust``). Nova writes a self-contained case from
the same inputs as the closed form (``nova.physics.helicopter.analyse``, ``trim_forward``) and as the MBDyn case
(``mbdyn_case``), and reads back the integral loads of every rotor and the flap-hinge moment of one blade of each.

Model (input syntax of DUST 0.8.2-b, user manual ``DUST_user_manual``, the ``examples/robin`` rotor and the rotor hinge
degrees of freedom of ``src/geo/mod_reference.f90``):
- every rotor is a ``rotor`` multiplicity of one parametric lifting-line blade (``el_type = l``) on a fixed hub frame at
  the hub centre of the MBDyn case, at constant speed. Each blade hangs on two prescribed hinge motions of the
  multiplicity: a flap hinge at the closed-form hinge offset (the centre for a teetering rotor),
  β = β₀ + β₁c cos ψ + β₁s sin ψ, and outboard of it the pitch bearing on the quarter-chord line,
  θ₇₅ = θ₀ + θ₁c cos ψ + θ₁s sin ψ − tan δ₃ (β − β_p); the blade carries only its built-in twist about 0.75 R. ψ is the
  azimuth from +x in the direction of rotation (as ``mbdyn_case``). The blades are rigid and the motions prescribed: the
  free flapping is found by the runner (``nova.application.dust_rotor``) from the hinge moment DUST returns (harmonic
  balance of the rigid flapping blade), the collective by trimming the thrust;
- the coaxial lower rotor and the tandem rear rotor turn the other way. DUST's mesh mirror is made for wings (left from
  right) and does not give a lifting line whose leading edge leads, so that rotor frame is turned upside down (half a turn
  about x) and spins about its own +z, which is −z in the vehicle; its blade twist, pitch and flapping are the opposite.
  With the symmetric polar below (c_l odd, c_d even, c_m = 0) this is the reflection of an ordinary rotor through the disk
  plane, the lift pointing up again; in its own azimuth (from +x in its direction of rotation) the motions are those of an
  ordinary rotor;
- airfoil: a C81 table of the closed form's linear polar (c_l = a α to the stall, c_d = c_d0, c_m = 0, flat plate past
  the stall; as ``mbdyn_case.c81``), so the profile power is the closed form's and the difference is the induced power;
- wake: one panel row, then vortex particles with fast multipole, vortex stretching and diffusion; particles leaving the
  box (``wake_depth_radii`` below the lowest rotor, ``wake_length_radii`` downstream of the last disk in forward flight)
  are removed. In hover (μ < 0.05) the starting wake is pushed down by HCAS at the ideal induced velocity for the first
  ``hcas_revolutions``;
- forward flight: the free stream V blows along +x (the vehicle flies towards −x), through the disk at the shaft tilt
  α_s (forward positive): u_∞ = V (cos α_s, 0, −sin α_s) in the hub frames;
- restart: a trim step continues the previous run (its last solution and wake, ``restart`` = (geometry file, result
  file) of that run) with the new hinge motions; DUST takes the blade geometry from the previous run, which is the same
  because pitch and flapping are hinge motions;
- air density ρ is DUST's ``rho_inf``; the reference speed is the tip speed.

Read back: thrust F_z and torque −sign · M_z of each rotor in its hub frame, averaged over the last
``average_revolutions``; the aerodynamic moment about the flap hinge of blade 1 (``component = Rotor{k}__01`` in the flap
frame ``Rotor{k}_Body01_Mov01``) as its mean and first harmonics against the azimuth. Induced power P_i = P − P₀ with
P₀ = ½ ρ N Ω³ c_d0 ∫ c r³ dr (the closed form's profile power of the same blade); induced-power factor
κ = P_i / (T^{3/2} / √(2ρA)), of the pair over the sum of the rotors.

Frame: rotor axis +z, x aft, the coaxial upper rotor at z = +s/2, the tandem front rotor at x = −d/2 (as ``mbdyn_case``).
The rear rotor of a tandem sits ``tandem_gap_radii`` R above the front one (0.2 R by default, about the CH-47's): the
closed form and the MBDyn case put both disks in one plane, where the overlapping blades of the two rotors would cross
each other's lifting lines (DUST stops at once on a Mach number above 1).
"""
import json
import math
import shutil
from pathlib import Path

import numpy as np

from nova.physics import dust_case, helicopter, mbdyn_case

INFO = 'nova_case.json'
SOUND_SPEED = 340.3
LAYOUTS = helicopter.LAYOUTS
ANALYSIS = 'loads_rotor{k}'
FLAP_ANALYSIS = 'flap_rotor{k}'
RESTART_GEO, RESTART_RES = 'restart_geo.h5', 'restart_res_0001.h5'
HCAS_ADVANCE_RATIO = 0.05      # below it the starting wake is pushed down as in hover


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


def _blade(r, c, twist_deg, hinge_m, span_elements):
    """Parametric lifting-line blade along +y in the pitch-bearing frame (origin on the flap hinge), from the first station
    to the tip, quarter-chord reference line on the pitch axis; `twist_deg` the built-in twist about 0.75 R."""
    lines = ['mesh_file_type = parametric', 'el_type = l', '']
    lines += [f'starting_point = (/0.0, {r[0] - hinge_m:.6f}, 0.0/)', 'reference_chord_fraction = 0.25', '']
    span = r[-1] - r[0]
    for k in range(len(r)):
        lines += [f'! section {k + 1}: r = {r[k]:.5f} m', f'chord = {c[k]:.6f}', f'twist = {twist_deg[k]:.6f}',
                  'airfoil_table = ./nova_polar.c81', '']
        if k < len(r) - 1:
            d = r[k + 1] - r[k]
            count = max(1, round(span_elements * d / span))
            tip = k == len(r) - 2
            # the tip region twice as many elements, refined towards the tip vortex
            lines += [f'span = {d:.6f}', 'sweep = 0.0', 'dihed = 0.0',
                      f'nelem_span = {max(3, 2 * count) if tip else count}', f'type_span = {"cosineOB" if tip else "uniform"}', '']
    return '\n'.join(lines) + '\n'


def _harmonic(mean, cos, sin):
    """DUST hinge motion mean + cos·cos ψ + sin·sin ψ (degrees) as collective + amplitude · cos(ψ − phase)."""
    return [f'    collective = {mean:.6f}', f'    cyclic_ampl = {math.hypot(cos, sin):.6f}',
            f'    cyclic_phas = {math.degrees(math.atan2(sin, cos)):.6f}']


def pitch_harmonics(collective_deg, cyclic_deg, flapping_deg, delta3_deg, precone_deg):
    """Pitch at the bearing (θ₇₅ mean, cos, sin; degrees) from the control collective and cyclic and the flapping, with
    the pitch–flap coupling θ = θ_control − tan δ₃ (β − β_p)."""
    t = math.tan(math.radians(delta3_deg))
    b0, b1c, b1s = flapping_deg
    return (collective_deg - t * (b0 - precone_deg), cyclic_deg[0] - t * b1c, cyclic_deg[1] - t * b1s)


def _per_rotor(value, count, size=None):
    """A value for every rotor: one shared value, or a list with one per rotor."""
    if size is None:
        values = list(value) if isinstance(value, (list, tuple)) else [value] * count
    else:
        values = [list(v) for v in value] if value and isinstance(value[0], (list, tuple)) else [list(value)] * count
        if any(len(v) != size for v in values):
            raise DustRotorcraftError(f'Give {size} values per rotor')
    if len(values) != count:
        raise DustRotorcraftError(f'Give one value per rotor ({count})')
    return values


def write(directory, rotor, head, mass_kg, layout='single', *, density=1.225, closed=None, collective_deg=None,
          cyclic_deg=(0.0, 0.0), flapping_deg=None, speed_m_s=0.0, shaft_tilt_deg=0.0, isolated=False, revolutions=12,
          steps_per_revolution=36, average_revolutions=2, span_elements=16, sections=9, wake_depth_radii=4.0,
          wake_length_radii=3.0, hcas_revolutions=3.0, tandem_gap_radii=0.2, restart=None, particle_revolutions=None):
    """Write the DUST case (dust_pre.in, dust.in, dust_post.in, References.in, the blades, the C81 table and
    nova_case.json) into `directory`. `isolated` writes one rotor of the layout alone (the reference of the interference
    factor). Per rotor (one value for all, or a list in the rotor order): `collective_deg` the control collective θ₇₅
    (default the closed-form hover collective), `cyclic_deg` (θ₁c, θ₁s), `flapping_deg` (β₀, β₁c, β₁s) in the vehicle
    convention (up positive; default the closed-form coning). `restart` = (geometry file, result file) of a previous run
    of the same rotors continues it; `particle_revolutions` sizes the particle store (all the revolutions of the runs
    continued one after the other).
    Returns the case information."""
    if layout not in LAYOUTS:
        raise DustRotorcraftError(f'layout must be one of {", ".join(LAYOUTS)}')
    steps = int(steps_per_revolution)
    if not 12 <= steps <= 180:
        raise DustRotorcraftError('Steps per revolution must be 12–180')
    revolutions = int(revolutions)
    if not 2 <= revolutions <= 60 or (restart is None and revolutions < 3):
        raise DustRotorcraftError('Revolutions must be 3–60 (2–60 continuing a run)')
    average_revolutions = int(average_revolutions)
    if not 1 <= average_revolutions < revolutions:
        raise DustRotorcraftError('Average over 1 revolution to fewer than the revolutions run')
    if not 4 <= int(span_elements) <= 60 or not 3 <= int(sections) <= 30:
        raise DustRotorcraftError('4–60 lifting-line elements and 3–30 sections per blade')
    if not 1.0 <= float(wake_depth_radii) <= 20.0:
        raise DustRotorcraftError('The wake box must reach 1–20 radii below the rotors')
    if not 1.0 <= float(wake_length_radii) <= 20.0:
        raise DustRotorcraftError('The wake box must reach 1–20 radii downstream of the rotors')
    if not 0.0 <= float(tandem_gap_radii) <= 2.0:
        raise DustRotorcraftError('The tandem rear rotor must sit 0–2 radii above the front one')
    V, tilt = float(speed_m_s), float(shaft_tilt_deg)
    if not 0.0 <= V <= 150.0 or not -20.0 <= tilt <= 20.0:
        raise DustRotorcraftError('Forward speed 0–150 m/s and shaft tilt within ±20°')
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
    omega = values['rotor_rpm'] * math.pi / 30
    rho = float(density)
    r = np.linspace(rs[0], R, int(sections))
    c = np.interp(r, rs, cs)
    twist = np.interp(r, rs, tw)
    hinge = float(geometry['flap_hinge_m'])
    precone = float(geometry['precone_deg'])
    delta3 = float(h.get('delta3_deg') or 0.0)
    rotors = rotor_centres(layout, geometry, R)
    if layout == 'tandem':
        rotors[1] = (rotors[1][0] + np.array([0.0, 0.0, float(tandem_gap_radii) * R]), rotors[1][1])
    if isolated:
        rotors = [(np.zeros(3), 1)]
    count = len(rotors)
    collective = _per_rotor(values['collective_hover_deg'] if collective_deg is None else collective_deg, count)
    cyclic = _per_rotor(cyclic_deg or (0.0, 0.0), count, 2)
    coning = precone if h['hub_type'] == 'teetering' else float(values['coning_deg'])
    flapping = _per_rotor(flapping_deg or (coning, 0.0, 0.0), count, 3)
    pitch = [pitch_harmonics(float(th), cy, fl, delta3, precone) for th, cy, fl in zip(collective, cyclic, flapping)]
    for th, (p0, p1c, p1s), (b0, b1c, b1s) in zip(collective, pitch, flapping):
        if not -10 <= float(th) <= 30 or not -10 <= p0 <= 30:
            raise DustRotorcraftError('Collective pitch must be within −10° and 30°')
        if math.hypot(p1c, p1s) > 20 or abs(b0) > 20 or math.hypot(b1c, b1s) > 20:
            raise DustRotorcraftError('Cyclic pitch and flapping must stay within 20°')
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    files = {'nova_polar.c81': dust_case.c81('nova_linear', linear_polar(h['lift_slope_per_rad'], h['profile_drag']),
                                             reynolds=max(1e4, float(np.interp(0.75 * R, rs, cs)) * omega * 0.75 * R / 1.5e-5)),
             'blade.in': _blade(r, c, twist, hinge, int(span_elements))}
    if any(s < 0 for _, s in rotors):
        # the counter-rotating rotor: an upside-down frame, the blade with the opposite twist (and motions)
        files['blade_inverted.in'] = _blade(r, c, -twist, hinge, int(span_elements))
    refs, pre, post = [], [], []
    period = 2 * math.pi / omega
    dt = period / steps
    tend = revolutions * period
    # results every other step: enough samples of the mean, half the output files
    stride = 2 if steps >= 24 and steps % 2 == 0 else 1
    dt_out = stride * dt
    # output_start = T writes the initial state too, except when continuing a run (DUST skips the first, already solved
    # step); the last step is always written
    outputs = steps * revolutions // stride + (0 if restart else 1)
    for k, ((centre, sign), (p0, p1c, p1s), (b0, b1c, b1s)) in enumerate(zip(rotors, pitch, flapping), start=1):
        refs += [f'reference_tag = Hub{k}', 'parent_tag = 0', f'origin = (/{centre[0]:.6f}, {centre[1]:.6f}, {centre[2]:.6f}/)',
                 'orientation = (/1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0/)', 'multiple = F', 'moving = F', '',
                 f'reference_tag = Rotor{k}', f'parent_tag = Hub{k}', 'origin = (/0.0, 0.0, 0.0/)',
                 'orientation = (/1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0/)' if sign > 0 else
                 'orientation = (/1.0,0.0,0.0, 0.0,-1.0,0.0, 0.0,0.0,-1.0/)', 'multiple = T', 'moving = F',
                 'multiplicity = {', '  mult_type = rotor', f'  n_blades = {N}', '  rot_axis = (/0.0, 0.0, 1.0/)',
                 f'  rot_rate = {omega:.8f}', '  psi_0 = 0.0', '  hub_offset = 0.0', '  n_dofs = 2',
                 # the flap hinge, then the pitch bearing on it; the motions of the upside-down rotor are the opposite
                 '  dof = {', '    hinge_type = Flap', f'    hinge_offset = (/0.0, {hinge:.6f}, 0.0/)',
                 *_harmonic(sign * b0, sign * b1c, sign * b1s), '  }',
                 '  dof = {', '    hinge_type = Pitch', '    hinge_offset = (/0.0, 0.0, 0.0/)',
                 *_harmonic(sign * p0, sign * p1c, sign * p1s), '  }', '}', '']
        pre += [f'comp_name = Rotor{k}', f'geo_file = {"blade.in" if sign > 0 else "blade_inverted.in"}', f'ref_tag = Rotor{k}', '']
        post += ['analysis = {', 'type = integral_loads', f'name = {ANALYSIS.format(k=k)}', 'start_res = 1', f'end_res = {outputs}',
                 'step_res = 1', 'format = dat', f'component = Rotor{k}', f'reference_tag = Hub{k}', '}', '',
                 # blade 1 alone in its flap-hinge frame: M_x is the aerodynamic moment about the flap hinge
                 'analysis = {', 'type = integral_loads', f'name = {FLAP_ANALYSIS.format(k=k)}', 'start_res = 1', f'end_res = {outputs}',
                 'step_res = 1', 'format = dat', f'component = Rotor{k}__01', f'reference_tag = Rotor{k}_Body01_Mov01', '}', '']
    files['References.in'] = '\n'.join(refs)
    files['dust_pre.in'] = '\n'.join(pre + ['file_name = ./geo_input.h5', ''])
    files['dust_post.in'] = '\n'.join(['data_basename = ./Output/nova', 'basename = ./Postpro/nova', ''] + post)

    # the particle box: 1.5 R around the disks, from wake_depth_radii R below the lowest rotor to R above the highest;
    # in forward flight wake_length_radii R downstream of the last disk edge
    tip = omega * R
    mu = V / tip
    centres = np.array([c for c, _ in rotors])
    downstream = (1.0 + float(wake_length_radii)) * R if mu >= HCAS_ADVANCE_RATIO else 1.5 * R
    lo = centres.min(axis=0) - np.array([1.5 * R, 1.5 * R, float(wake_depth_radii) * R])
    hi = centres.max(axis=0) + np.array([downstream, 1.5 * R, 1.0 * R])
    box = 2.0 * R
    n_box = np.maximum(1, np.ceil((hi - lo) / box - 1e-9)).astype(int)
    thrust = values['thrust_per_rotor_n']
    v_ideal = math.sqrt(max(thrust, 0.0) / (2 * rho * math.pi * R**2))
    per_step = len(rotors) * N * (int(span_elements) + 2)
    stored = max(revolutions, int(particle_revolutions or 0))
    particles = int(min(2_000_000, max(20_000, 1.3 * per_step * steps * stored)))
    a = math.radians(tilt)
    u_inf = (V * math.cos(a), 0.0, -V * math.sin(a))
    lines = [
        'basename = ./Output/nova', '', f'u_inf = (/ {u_inf[0]:.6f}, {u_inf[1]:.6f}, {u_inf[2]:.6f} /)', f'u_ref = {tip:.6f}',
        f'rho_inf = {rho:.6f}', f'a_inf = {SOUND_SPEED}', '',
        # DUST runs ceiling(tend / dt) steps: a quarter step short of the whole revolutions ends on them exactly
        'tstart = 0.0', f'tend = {tend - 0.25 * dt:.12g}', f'dt = {dt:.12g}', f'dt_out = {dt_out:.12g}', 'output_start = T', '',
        'geometry_file = geo_input.h5', 'reference_file = ./References.in', '',
        'fmm = T', 'vortstretch = T', 'diffusion = T', 'penetration_avoidance = F', '',
        'n_wake_panels = 1', f'n_wake_particles = {particles}',
        f'particles_box_min = (/ {lo[0]:.4f}, {lo[1]:.4f}, {lo[2]:.4f} /)',
        f'particles_box_max = (/ {hi[0]:.4f}, {hi[1]:.4f}, {hi[2]:.4f} /)', '',
        f'box_length = {box:.4f}', f'n_box = (/ {n_box[0]}, {n_box[1]}, {n_box[2]} /)',
        f'octree_origin = (/ {lo[0]:.4f}, {lo[1]:.4f}, {lo[2]:.4f} /)', 'n_octree_levels = 5', 'min_octree_part = 5',
        'multipole_degree = 2', '']
    if restart:
        # continue the previous run: its solution and wake, the time from zero again (it ended on a whole revolution, so
        # the blades stand where they stood)
        shutil.copyfile(restart[0], directory / RESTART_GEO)
        shutil.copyfile(restart[1], directory / RESTART_RES)
        lines += ['restart_from_file = T', f'restart_file = {RESTART_RES}', 'reset_time = T', '']
    elif mu < HCAS_ADVANCE_RATIO:
        # hover: the starting vortex is pushed out at the ideal induced velocity, then the wake develops on its own
        lines += ['HCAS = T', f'HCAS_time = {hcas_revolutions * period:.6f}', f'HCAS_velocity = (/ 0.0, 0.0, {-v_ideal:.6f} /)', '']
    files['dust.in'] = '\n'.join(lines + ['ll_tol = 1.0e-4', 'll_damp = 25.0', ''])
    for name, text in files.items():
        (directory / name).write_text(text)
    (directory / 'Output').mkdir(exist_ok=True)
    (directory / 'Postpro').mkdir(exist_ok=True)
    k0 = float(np.trapezoid(cs * rs**3, rs))
    info = {'layout': layout, 'isolated': bool(isolated), 'radius_m': R, 'blades': N, 'omega_rad_s': omega, 'density_kg_m3': rho,
            'collective_deg': collective[0], 'coning_deg': flapping[0][0], 'flap_hinge_m': hinge, 'delta3_deg': delta3,
            'precone_deg': precone, 'speed_m_s': V, 'advance_ratio': mu, 'shaft_tilt_deg': tilt,
            'period_s': period, 'time_step_s': dt, 'output_step_s': dt_out, 'restart': bool(restart),
            'final_time_s': tend, 'revolutions': revolutions, 'steps_per_revolution': steps, 'average_revolutions': average_revolutions,
            'outputs': outputs, 'particles_max': particles, 'span_elements': int(span_elements), 'wake_depth_radii': float(wake_depth_radii),
            'wake_length_radii': float(wake_length_radii),
            'tandem_gap_m': float(tandem_gap_radii) * R if layout == 'tandem' and not isolated else None,
            'profile_power_per_rotor_w': 0.5 * rho * N * omega**3 * float(h['profile_drag']) * k0,
            'rotors': [{'index': k, 'centre_m': [float(x) for x in centre], 'sign': int(sign), 'collective_deg': float(th),
                        'cyclic_deg': [float(x) for x in cy], 'flapping_deg': [float(x) for x in fl], 'pitch_deg': [float(x) for x in p],
                        'loads_file': f'Postpro/nova_{ANALYSIS.format(k=k)}.dat', 'flap_file': f'Postpro/nova_{FLAP_ANALYSIS.format(k=k)}.dat'}
                       for k, ((centre, sign), th, cy, fl, p) in enumerate(zip(rotors, collective, cyclic, flapping, pitch), start=1)],
            'files': sorted(files) + [INFO] + ([RESTART_GEO, RESTART_RES] if restart else [])}
    (directory / INFO).write_text(json.dumps(info, indent=1))
    return info


def loads_files(info):
    return [name for r in info['rotors'] for name in (r['loads_file'], r['flap_file'])]


def restart_files(working_directory):
    """(geometry file, last result file) a run left in its working directory: what the next trim step continues."""
    out = Path(working_directory) / 'Output'
    found = sorted(out.glob('nova_res_*.h5'))
    geometry = out / 'nova_geo.h5'
    if not found or not geometry.is_file():
        raise DustRotorcraftError('The DUST run left no result to continue')
    return geometry, found[-1]


def harmonics(t, values, omega):
    """Mean and first harmonics (cos, sin) of a signal against the azimuth ψ = Ω t, least squares over the samples."""
    psi = omega * np.asarray(t, float)
    basis = np.column_stack([np.ones_like(psi), np.cos(psi), np.sin(psi)])
    coefficients, *_ = np.linalg.lstsq(basis, np.asarray(values, float), rcond=None)
    return [float(x) for x in coefficients]


def _loads(texts, name, window, tolerance):
    text = texts.get(name)
    if text is None:
        raise DustRotorcraftError(f'DUST output missing: {name}')
    try:
        loads = dust_case.read_loads(text)
    except dust_case.DustError as exc:
        raise DustRotorcraftError(str(exc)) from exc
    keep = (loads[:, 0] >= window[0] - tolerance) & (loads[:, 0] <= window[1] + tolerance)
    if keep.sum() < 3:
        raise DustRotorcraftError('The DUST run is shorter than the averaging window')
    return loads, keep


def results(texts, info):
    """Per-rotor and pair means over the last `average_revolutions` from the integral-loads texts {file: text}; the
    aerodynamic flap moment of blade 1 about its hinge as mean and first harmonics against its azimuth (N·m, vehicle
    convention: up positive)."""
    rho, R, omega = info['density_kg_m3'], info['radius_m'], info['omega_rad_s']
    area = math.pi * R**2
    window = (info['final_time_s'] - info['average_revolutions'] * info['period_s'], info['final_time_s'])
    p0 = info['profile_power_per_rotor_w']
    tolerance = 0.25 * info['time_step_s']
    rotors = []
    for rotor in info['rotors']:
        loads, keep = _loads(texts, rotor['loads_file'], window, tolerance)
        t = loads[:, 0]
        thrust = float(loads[keep, 3].mean())
        torque = float(np.mean(-rotor['sign'] * loads[keep, 6]))
        power = torque * omega
        induced = power - p0
        ideal = max(thrust, 0.0)**1.5 / math.sqrt(2 * rho * area)
        out = {'index': rotor['index'], 'centre_m': rotor['centre_m'], 'sign': rotor['sign'], 'thrust_n': thrust,
               'torque_nm': torque, 'power_w': power, 'induced_power_w': induced, 'ideal_induced_power_w': ideal,
               'induced_power_factor': induced / ideal if ideal > 0 else None,
               'figure_of_merit': ideal / power if power > 0 else None,
               'h_force_n': float(loads[keep, 1].mean()),
               'thrust_ripple_n': float(loads[keep, 3].std()), 'samples': int(keep.sum()),
               'collective_deg': rotor.get('collective_deg'), 'cyclic_deg': rotor.get('cyclic_deg'),
               'flapping_deg': rotor.get('flapping_deg'),
               'thrust_history': [[float(a), float(b)] for a, b in zip(t, loads[:, 3])]}
        if rotor.get('flap_file'):
            flap, inside = _loads(texts, rotor['flap_file'], window, tolerance)
            # whole revolutions: the last sample closes the first one's revolution
            inside &= flap[:, 0] < window[1] - 0.5 * info['output_step_s']
            # the upside-down rotor flaps (and is pushed) down in its own frame when it flaps up in the vehicle
            out['flap_moment_nm'] = [rotor['sign'] * x for x in harmonics(flap[inside, 0], flap[inside, 4], omega)]
        rotors.append(out)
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
