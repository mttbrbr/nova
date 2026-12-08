"""DUST–MBDyn coupling (preCICE) of the helicopter rotor head: elastic blades in the DUST free wake, in hover.

MBDyn (GPL 2.1) flies the rotor head of ``mbdyn_case`` with elastic blades (hinges, springs, pitch bearing, beam3 blades)
and no aerodynamics of its own; DUST (MIT) flies every blade as a lifting line in its vortex-particle wake. The two are
external programs, installed independently and only executed: they exchange the node motion and the blade loads through
preCICE (LGPL-3) the way DUST's ``utils/adapter`` and ``examples/goland_wing`` do, MBDyn's ``external structural`` force
talking to a Python participant through MBDyn's socket interface (``mbc_py``). Nova writes the case and the driver of the
coupled run (``nova_coupled.py``, run by Python inside the coupled installation), then reads MBDyn's outputs and the blade
loads the driver logs.

The case (one folder, as DUST's coupled examples): ``mbdyn/`` the MBDyn decks (``mbdyn_case.write(coupled=True)``: the main
run with the external force on every beam node, one step longer than DUST's; the run without aerodynamics for the natural
frequencies) and ``refConfigNodes.in``; ``dust/`` the DUST case of ``dust_rotorcraft`` (same wake, time step, polar and
particles as the rigid free-wake run) with every blade a component of its own, coupled by radial-basis interpolation to the
beam nodes of its blade; ``precice-config.xml`` (serial-explicit coupling, MBDyn first, nearest-neighbour mapping between
the two node sets).

Time stepping: MBDyn's elastic blade needs about 72 steps a revolution (its lag and torsion modes sit near 30/rev; at DUST's
24–36 steps it diverges within a few steps, with or without DUST), DUST's wake 24–36. MBDyn therefore takes a whole number
of substeps per DUST step and the coupling is explicit (staggered). An implicit (iterated) window would have to take MBDyn
back over its substeps, which its socket interface cannot; with one MBDyn step per window it was tried and diverged with
MBDyn itself. DUST (0.8.2) writes its loads after its preCICE exchange, so they reach MBDyn one window after the motion
they belong to: the driver therefore sends DUST the motion of the next step (each rotor turned rigidly by Omega dt about its
hub, the motion relative to the hub carried on at its rate), and turns DUST's loads with the rotor over MBDyn's substeps.
Without this the first elastic flap mode of a stiff small blade (5.5/rev, 24 DUST steps a revolution) grew by about 18 %
every half revolution; with it, and 36 DUST steps a revolution, it decays.

Coupled components are positioned by DUST from the absolute position p and rotation R of each structural node:
x = p + R (Cᵀ x_file − n), with C the ``coupling_node_orientation`` of the component and n its ``coupling_nodes``. At the
start R is the node frame Q of the blade (pitch axis, lead pitched by the collective). With G the rotation that takes the
lifting-line blade of the file (along +y, leading edge towards −x) to the blade of the MBDyn case and c the hub centre,
C = Gᵀ Q, n = Qᵀ (p − c) + e and x_file = blade + C e reproduce the MBDyn blade at the start; e = (0, 0, 3 R k) for the
k-th blade keeps the node sets of the blades apart for preCICE's nearest-neighbour mapping (without it every blade would
have the same nodes in its own frame). The counter-rotating rotor uses the inverted blade of ``dust_rotorcraft`` (pitch and
coning reversed) and G turns its normal downwards.

Read back: thrust and torque of every rotor from the loads DUST applied to the nodes (the driver sums them about the hub at
every DUST step: hub joint reactions would carry the blade inertia of the lag transient); coning, flapping, tip
deflection and twist from the MBDyn outputs (``mbdyn_case.results_from_texts``), the natural frequencies from the run
without aerodynamics.
"""
import json
import math
import shutil
from pathlib import Path

import numpy as np

from nova.physics import dust_rotorcraft, helicopter, mbdyn_case

INFO = 'nova_coupling.json'
DRIVER = 'nova_coupled.py'
LOADS = 'nova_loads.dat'
PRECICE = 'precice-config.xml'
MBDYN_DIR, DUST_DIR = 'mbdyn', 'dust'
FIELDS = ('Position', 'Rotation', 'Velocity', 'AngularVelocity', 'Force', 'Moment')


class DustMbdynError(ValueError):
    pass


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def node_frame(pitch_axis, lead):
    """MBDyn's orientation ``1, a1, 2, a2``: axis 1 along a1, axis 2 the part of a2 normal to it, axis 3 = 1 × 2."""
    e1 = _unit(pitch_axis)
    a2 = np.asarray(lead, float)
    e2 = _unit(a2 - np.dot(a2, e1) * e1)
    return np.column_stack([e1, e2, np.cross(e1, e2)])


def blade_rotation(psi0, sign):
    """G: from the lifting-line blade of the DUST file (span +y, leading edge −x, normal +z; for the counter-rotating rotor
    the inverted blade, normal −z) to the blade of the MBDyn case at azimuth ψ₀ (radial, lead, up)."""
    radial = np.array([math.cos(psi0), sign * math.sin(psi0), 0.0])
    lead = sign * np.cross([0.0, 0.0, 1.0], radial)
    return np.column_stack([-lead, radial, [0.0, 0.0, float(sign)]])


def _blade_file(r, c, pitch_deg, cone_deg, span_elements, shift, orientation, nodes_file):
    """Parametric lifting-line blade along +y (quarter chord), regions along the coned span, coupled by radial basis
    functions to the beam nodes of its blade; the same sections and elements as ``dust_rotorcraft``'s rigid blade."""
    cone = math.radians(cone_deg)
    start = np.array([0.0, r[0] * math.cos(cone), r[0] * math.sin(cone)]) + shift
    lines = ['mesh_file_type = parametric', 'el_type = l', '', 'coupled = T', 'coupling_type = rbf',
             f'coupling_node_file = {nodes_file}',
             'coupling_node_orientation = (/ ' + ', '.join(f'{x:.12f}' for x in orientation.T.ravel()) + ' /)', '',
             f'starting_point = (/{start[0]:.6f}, {start[1]:.6f}, {start[2]:.6f}/)', 'reference_chord_fraction = 0.25', '']
    span = r[-1] - r[0]
    for k in range(len(r)):
        lines += [f'! section {k + 1}: r = {r[k]:.5f} m', f'chord = {c[k]:.6f}', f'twist = {pitch_deg[k]:.6f}',
                  'airfoil_table = ./nova_polar.c81', '']
        if k < len(r) - 1:
            d = r[k + 1] - r[k]
            count = max(1, round(span_elements * d / span))
            tip = k == len(r) - 2
            # DUST's region span is the projection on y; the dihedral raises it by span · tan(dihedral)
            lines += [f'span = {d * math.cos(cone):.6f}', 'sweep = 0.0', f'dihed = {cone_deg:.6f}',
                      f'nelem_span = {max(3, 2 * count) if tip else count}', f'type_span = {"cosineOB" if tip else "uniform"}', '']
    return '\n'.join(lines) + '\n'


def precice_config(windows):
    """preCICE 2 configuration of the coupled run: the meshes and fields of DUST's coupled examples, serial explicit
    coupling with MBDyn first, `windows` time windows of DUST's step. Explicit: MBDyn's elastic blade needs a step several
    times DUST's (``write``), and an implicit window cannot take MBDyn back over several of its steps."""
    data = '\n'.join(f'    <data:vector name="{f}" />' for f in FIELDS)
    use = '\n'.join(f'      <use-data name="{f}" />' for f in FIELDS)
    mbdyn = '\n'.join(f'      <{"read" if f in ("Force", "Moment") else "write"}-data name="{f}" mesh="MBDynNodes" />' for f in FIELDS)
    dust = '\n'.join(f'      <{"write" if f in ("Force", "Moment") else "read"}-data name="{f}" mesh="dust_mesh" />' for f in FIELDS)
    exchange = '\n'.join(f'      <exchange data="{f}" from="{"dust" if f in ("Force", "Moment") else "MBDyn"}" mesh="MBDynNodes" '
                         f'to="{"MBDyn" if f in ("Force", "Moment") else "dust"}" />' for f in FIELDS)
    scheme = (f'    <coupling-scheme:serial-explicit>\n      <participants first="MBDyn" second="dust" />\n'
              f'      <max-time-windows value="{windows}" />\n'
              '      <time-window-size value="-1" valid-digits="10" method="first-participant" />\n'
              f'{exchange}\n    </coupling-scheme:serial-explicit>')
    return f'''<?xml version="1.0"?>
<!-- Nova: DUST–MBDyn coupled rotor head (preCICE 2) -->
<precice-configuration>
  <log>
    <sink filter="%Severity% > warning" format="preCICE %Severity%: %Message%" enabled="true" />
  </log>
  <solver-interface dimensions="3">
{data}
    <mesh name="MBDynNodes">
{use}
    </mesh>
    <mesh name="dust_mesh">
{use}
    </mesh>
    <participant name="MBDyn">
      <use-mesh name="MBDynNodes" provide="yes" />
{mbdyn}
    </participant>
    <participant name="dust">
      <use-mesh name="dust_mesh" provide="yes" />
      <use-mesh name="MBDynNodes" from="MBDyn" />
{dust}
      <mapping:nearest-neighbor direction="read" from="MBDynNodes" to="dust_mesh" constraint="consistent" />
      <mapping:nearest-neighbor direction="write" from="dust_mesh" to="MBDynNodes" constraint="conservative" />
    </participant>
    <m2n:sockets exchange-directory=".." from="MBDyn" to="dust" />
{scheme}
  </solver-interface>
</precice-configuration>
'''


def write(directory, rotor, head, mass_kg, layout='single', *, density=1.225, closed=None, collective_deg=None,
          revolutions=8, steps_per_revolution=36, average_revolutions=2, span_elements=16, sections=9, wake_depth_radii=4.0,
          hcas_revolutions=3.0, tandem_gap_radii=0.2, mbdyn_steps_per_revolution=72):
    """Write the coupled case into `directory` (``mbdyn/``, ``dust/``, the preCICE configuration, the driver and
    nova_coupling.json); returns the case information. DUST takes `steps_per_revolution`, MBDyn a whole multiple of them
    (`mbdyn_steps_per_revolution` or more: its elastic blade diverges at DUST's usual 24–36 steps a revolution), with
    DUST's loads held over its substeps."""
    substeps = max(1, math.ceil(int(mbdyn_steps_per_revolution) / int(steps_per_revolution)))
    try:
        closed = closed or helicopter.analyse(rotor, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise DustMbdynError(str(exc)) from exc
    if not closed.get('blade_structure'):
        raise DustMbdynError('The DUST–MBDyn coupling flies elastic blades: choose Blade structure → Elastic')
    directory = Path(directory)
    R = float(rotor['radius_m'])
    offsets = [(0.0, 0.0, 0.0), (0.0, 0.0, float(tandem_gap_radii) * R)] if layout == 'tandem' else None
    try:
        minfo = mbdyn_case.write(directory / MBDYN_DIR, rotor, head, mass_kg, layout, density=density, case='hover',
                                 revolutions=revolutions, steps_per_revolution=substeps * int(steps_per_revolution), closed=closed,
                                 collective_deg=collective_deg, coupled=True, rotor_offsets=offsets)
        dinfo = dust_rotorcraft.write(directory / DUST_DIR, rotor, head, mass_kg, layout, density=density, closed=closed,
                                      collective_deg=minfo['collective_deg'], revolutions=revolutions,
                                      steps_per_revolution=steps_per_revolution, average_revolutions=average_revolutions,
                                      span_elements=span_elements, sections=sections, wake_depth_radii=wake_depth_radii,
                                      hcas_revolutions=hcas_revolutions, tandem_gap_radii=tandem_gap_radii)
    except (mbdyn_case.MBDynCaseError, dust_rotorcraft.DustRotorcraftError) as exc:
        raise DustMbdynError(str(exc)) from exc
    # the rigid case's rotors, blades and post-processing give way to one coupled component a blade
    dust = directory / DUST_DIR
    for name in ['blade.in', 'blade_inverted.in', 'dust_post.in', dust_rotorcraft.INFO]:
        (dust / name).unlink(missing_ok=True)
    shutil.rmtree(dust / 'Postpro', ignore_errors=True)
    h = helicopter.settings(head)
    stations = sorted(rotor['stations'], key=lambda s: s['radius_m'])
    rs = np.array([s['radius_m'] for s in stations], float)
    cs = np.array([s['chord_m'] for s in stations], float)
    tw = np.array([s['twist_deg'] for s in stations], float)
    tw = tw - np.interp(0.75 * R, rs, tw)
    r = np.linspace(rs[0], R, int(sections))
    c = np.interp(r, rs, cs)
    pitch = minfo['collective_deg'] + np.interp(r, rs, tw)
    precone = float(minfo['precone_deg'])
    refs = ['reference_tag = Blades', 'parent_tag = 0', 'origin = (/0.0, 0.0, 0.0/)',
            'orientation = (/1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0/)', 'multiple = F', 'moving = F', '']
    pre, reference_nodes, rotors = [], [], []
    labels = minfo['main']['labels']
    k = 0
    for rotor_labels in labels['rotors']:
        centre, sign = np.asarray(rotor_labels['centre_m'], float), int(rotor_labels['sign'])
        first = len(reference_nodes)
        blades = []
        for blade in rotor_labels['blades']:
            G = blade_rotation(blade['psi0_rad'], sign)
            Q = node_frame(blade['pitch_axis'], blade['lead'])
            C = G.T @ Q
            e = np.array([0.0, 0.0, 3.0 * R * (k + 1)])
            radial = np.asarray(blade['radial'], float)
            nodes = [Q.T @ (s * radial) + e for s in blade['radii_m']]
            name = f'r{rotor_labels["label"]}b{blade["index"]}'
            (dust / f'nodes_{name}.in').write_text(''.join(f'{x:.10f} {y:.10f} {z:.10f}\n' for x, y, z in nodes))
            (dust / f'blade_{name}.in').write_text(_blade_file(r, c, sign * pitch, sign * precone, int(span_elements), C @ e, C,
                                                               f'nodes_{name}.in'))
            pre += [f'comp_name = Blade_{name}', f'geo_file = blade_{name}.in', 'ref_tag = Blades', '']
            blades.append([len(reference_nodes), len(reference_nodes) + len(nodes)])
            reference_nodes += nodes
            k += 1
        rotors.append({'index': rotor_labels['label'], 'sign': sign, 'centre_m': [float(x) for x in centre],
                       'nodes': [first, len(reference_nodes)], 'blades': blades})
    (dust / 'References.in').write_text('\n'.join(refs))
    (dust / 'dust_pre.in').write_text('\n'.join(pre + ['file_name = ./geo_input.h5', '']))
    (directory / MBDYN_DIR / 'refConfigNodes.in').write_text(''.join(f'{x:.10f} {y:.10f} {z:.10f}\n' for x, y, z in reference_nodes))
    windows = int(revolutions) * int(steps_per_revolution)
    (directory / PRECICE).write_text(precice_config(windows))
    (directory / DRIVER).write_text(DRIVER_SCRIPT)
    info = {'layout': layout, 'radius_m': R, 'blades': int(rotor['blades']), 'omega_rad_s': minfo['omega_rad_s'],
            'density_kg_m3': float(density), 'collective_deg': minfo['collective_deg'], 'precone_deg': precone,
            'time_step_s': dinfo['time_step_s'], 'period_s': dinfo['period_s'], 'final_time_s': dinfo['final_time_s'],
            'windows': windows, 'revolutions': int(revolutions), 'steps_per_revolution': int(steps_per_revolution),
            'average_revolutions': int(average_revolutions), 'span_elements': int(span_elements),
            'particles_max': dinfo['particles_max'], 'wake_depth_radii': float(wake_depth_radii),
            'tandem_gap_m': dinfo['tandem_gap_m'], 'profile_power_per_rotor_w': dinfo['profile_power_per_rotor_w'],
            'substeps': substeps, 'mbdyn_steps_per_revolution': substeps * int(steps_per_revolution),
            'nodes': len(reference_nodes), 'rotors': rotors, 'lift_slope_per_rad': h['lift_slope_per_rad']}
    (directory / INFO).write_text(json.dumps(info, indent=1))
    return {**info, 'mbdyn': minfo}


def case_files(directory):
    """Relative paths of the files of a written case (the adapter copies them)."""
    directory = Path(directory)
    return sorted(str(p.relative_to(directory)) for p in directory.rglob('*') if p.is_file())


def output_files():
    """What the coupled run leaves for the reader: MBDyn's outputs of both runs and the loads the driver logged."""
    return [LOADS] + [f'{MBDYN_DIR}/{name}' for name in mbdyn_case.output_files('hover', True) if not name.endswith('.rot')]


def read_loads(text):
    """Rows of the driver's loads log: t, MBDyn substeps, then F (3) and M (3) about the hub of every rotor (global axes)."""
    rows = []
    for line in text.splitlines():
        if line.lstrip().startswith('#') or not line.strip():
            continue
        try:
            rows.append([float(x) for x in line.split()])
        except ValueError:
            raise DustMbdynError('Unreadable line in the coupled loads log') from None
    if not rows or len({len(r) for r in rows}) != 1 or (len(rows[0]) - 2) % 6:
        raise DustMbdynError('The coupled run logged no blade loads')
    return np.array(rows)


def results(texts, info, minfo):
    """Per-rotor means of the blade loads over the last `average_revolutions` (thrust F_z, torque −sign · M_z about the
    hub, induced power and κ as ``dust_rotorcraft.results``) and the MBDyn results of the coupled run (coning, flapping,
    tip deflection, frequencies), the loads replaced by DUST's."""
    loads = read_loads(texts[LOADS])
    t = loads[:, 0]
    window = (info['final_time_s'] - info['average_revolutions'] * info['period_s'], info['final_time_s'])
    keep = (t >= window[0] - 1e-9) & (t <= window[1] + 1e-9)
    if keep.sum() < 3:
        raise DustMbdynError('The coupled run is shorter than the averaging window')
    rho, R, omega = info['density_kg_m3'], info['radius_m'], info['omega_rad_s']
    p0 = info['profile_power_per_rotor_w']
    # the rotor-element output MBDyn writes with its own aerodynamics (force, moment about the origin, inflow), from the log
    rot = []
    for row in np.repeat(loads, info['substeps'], axis=0):
        for j, rotor in enumerate(info['rotors']):
            f, m = row[2 + 6 * j:5 + 6 * j], row[5 + 6 * j:8 + 6 * j]
            m = m + np.cross(rotor['centre_m'], f)
            rot.append(f'{rotor["index"]} ' + ' '.join(f'{x:.10e}' for x in (*f, *m, 0.0)))
    mtexts = {name.split('/', 1)[1]: text for name, text in texts.items() if name.startswith(MBDYN_DIR + '/')}
    mtexts[f'{mbdyn_case.MAIN}.rot'] = '\n'.join(rot) + '\n'
    try:
        result = mbdyn_case.results_from_texts(mtexts, minfo)
    except mbdyn_case.MBDynCaseError as exc:
        raise DustMbdynError(str(exc)) from exc
    for j, (rotor, out) in enumerate(zip(info['rotors'], result['rotors'])):
        f = loads[keep, 2 + 6 * j:8 + 6 * j]
        thrust = float(f[:, 2].mean())
        torque = float(np.mean(-rotor['sign'] * f[:, 5]))
        ideal = max(thrust, 0.0)**1.5 / math.sqrt(2 * rho * math.pi * R**2)
        out.update(index=rotor['index'], sign=rotor['sign'], thrust_n=thrust, torque_nm=torque, power_w=torque * omega, induced_power_w=torque * omega - p0,
                   ideal_induced_power_w=ideal, induced_power_factor=(torque * omega - p0) / ideal if ideal > 0 else None,
                   figure_of_merit=ideal / (torque * omega) if torque > 0 else None, thrust_ripple_n=float(f[:, 2].std()),
                   inflow_m_s=None, thrust_history=[[float(a), float(b)] for a, b in zip(t, loads[:, 4 + 6 * j])])
    result.update({k: result['rotors'][0][k] for k in ('thrust_n', 'torque_nm', 'power_w')})
    induced = sum(r['induced_power_w'] for r in result['rotors'])
    ideal = sum(r['ideal_induced_power_w'] for r in result['rotors'])
    result.update(thrust_total_n=float(sum(r['thrust_n'] for r in result['rotors'])),
                  power_total_w=float(sum(r['power_w'] for r in result['rotors'])), induced_power_w=induced,
                  induced_power_factor=induced / ideal if ideal > 0 else None, profile_power_per_rotor_w=p0, window_s=list(window),
                  windows=int(len(loads)))
    return result


# The driver of the coupled run, written into the case and run by Python inside the coupled installation (preCICE's
# Python bindings, MBDyn's mbc_py, the dust, dust_pre and mbdyn executables on the path): `vacuum` runs MBDyn without
# aerodynamics; `coupled` runs dust_pre, starts DUST and MBDyn, and is the MBDyn participant of preCICE, exchanging the node
# motion and loads with MBDyn through its socket (the loop of DUST's utils/adapter), logging the blade loads of every rotor
# about its hub at every converged step.
DRIVER_SCRIPT = r'''"""Nova: driver of the DUST-MBDyn coupled rotor head (preCICE 2, MBDyn mbc_py). Usage: python3 nova_coupled.py vacuum|coupled
(coupled starts participant, the preCICE participant of MBDyn)"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = ('Position', 'Rotation', 'Velocity', 'AngularVelocity', 'Force', 'Moment')


def say(text):
    print(f'[nova] {text}', flush=True)


def rotation(theta):
    """Rotation matrices of rotation vectors (n, 3) (Rodrigues)."""
    angle = np.linalg.norm(theta, axis=1)[:, None, None]
    k = np.zeros((len(theta), 3, 3))
    k[:, 0, 1], k[:, 0, 2], k[:, 1, 2] = -theta[:, 2], theta[:, 1], -theta[:, 0]
    k -= np.transpose(k, (0, 2, 1))
    small = angle < 1e-12
    a = np.where(small, 1.0, np.sin(angle) / np.where(small, 1.0, angle))
    b = np.where(small, 0.5, (1 - np.cos(angle)) / np.where(small, 1.0, angle)**2)
    return np.eye(3) + a * k + b * k @ k


def vector(R):
    """Rotation vectors (angle in [0, pi]) of rotation matrices (n, 3, 3), as MBDyn's RotManip::VecRot."""
    out = np.zeros((len(R), 3))
    for i, m in enumerate(R):
        cosine = (np.trace(m) - 1) / 2
        axial = 0.5 * np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
        if cosine > 0:
            sine = np.linalg.norm(axial)
            angle = np.arctan2(sine, cosine)
            out[i] = axial * (angle / sine if sine > 1e-12 else 1.0)
        else:
            e = 0.5 * (m + m.T) - cosine * np.eye(3)
            j = int(np.argmax(np.diag(e)))
            unit = e[:, j] / np.sqrt(e[j, j] * (1 - cosine))
            out[i] = unit * np.arctan2(unit @ axial, cosine)
    return out


def predict(x, theta, v, w, case, dt):
    """The node motion one DUST step ahead: DUST hands back the loads of the motion it is given one coupling window
    later (it writes them after its exchange), so it is given the motion of the next step and its loads arrive when MBDyn
    is there. Each rotor turns rigidly by Omega dt about its hub; the motion relative to the turning hub goes on at its
    present rate."""
    x, theta, v, w = (np.array(a, float).reshape(-1, 3) for a in (x, theta, v, w))
    R = rotation(theta)
    for rotor in case['rotors']:
        a, b = rotor['nodes']
        c, s = np.asarray(rotor['centre_m'], float), rotor['sign']
        spin = np.array([0.0, 0.0, s * case['omega_rad_s']])
        psi = s * case['omega_rad_s'] * dt
        turn = np.array([[np.cos(psi), -np.sin(psi), 0.0], [np.sin(psi), np.cos(psi), 0.0], [0.0, 0.0, 1.0]])
        r = x[a:b] - c
        v_rel = v[a:b] - np.cross(spin, r)
        w_rel = w[a:b] - spin
        x[a:b] = c + (r + v_rel * dt) @ turn.T
        v[a:b] = v_rel @ turn.T + np.cross(spin, x[a:b] - c)
        R[a:b] = turn @ rotation(w_rel * dt) @ R[a:b]
        w[a:b] = w_rel @ turn.T + spin
    return x, vector(R), v, w


def follow(force, moment, case, dt):
    """Node loads turned with their rotor by Omega dt about the rotor axis (global axes)."""
    force, moment = np.array(force, float), np.array(moment, float)
    for rotor in case['rotors']:
        a, b = rotor['nodes']
        psi = rotor['sign'] * case['omega_rad_s'] * dt
        turn = np.array([[np.cos(psi), -np.sin(psi), 0.0], [np.sin(psi), np.cos(psi), 0.0], [0.0, 0.0, 1.0]])
        force[a:b] = force[a:b] @ turn.T
        moment[a:b] = moment[a:b] @ turn.T
    return force, moment


def one_branch(theta, blades):
    """MBDyn sends each node's rotation vector with its angle in [0, pi]: near half a turn the nodes of one blade fall on
    either side (theta and nearly -theta for nearly the same rotation), and DUST, interpolating the vectors along the blade,
    would build a wrong blade. Each node takes the vector of its rotation (theta + 2 pi k theta/|theta|) nearest the blade's
    first node."""
    for a, b in blades:
        ref = theta[a]
        for i in range(a + 1, b):
            angle = np.linalg.norm(theta[i])
            if angle < 1e-12:
                continue
            unit = theta[i] / angle
            theta[i] = min((theta[i] + 2 * np.pi * k * unit for k in (-1, 0, 1)), key=lambda c: np.linalg.norm(c - ref))
    return theta


def stop(*processes):
    for process in processes:
        if process.poll() is None:
            process.kill()


def vacuum():
    return subprocess.run(['mbdyn', '-f', 'rotor_vacuum.mbd', '-o', 'rotor_vacuum'], cwd=os.path.join(HERE, 'mbdyn')).returncode


def coupled():
    """dust_pre, then DUST, MBDyn and the preCICE participant of MBDyn (`participant`), each a process of its own: this
    one, the first of the container, only watches them (the participant blocks inside preCICE and MBDyn's socket, where
    neither a stop request nor a watcher thread would run) and ends the run when one fails or on a stop request."""
    dust_dir, mbdyn_dir = os.path.join(HERE, 'dust'), os.path.join(HERE, 'mbdyn')
    pre = subprocess.run(['dust_pre', 'dust_pre.in'], cwd=dust_dir, stdout=open(os.path.join(dust_dir, 'dust_pre.log'), 'w'),
                         stderr=subprocess.STDOUT)
    if pre.returncode != 0 or not os.path.isfile(os.path.join(dust_dir, 'geo_input.h5')):
        say('dust_pre failed: see dust/dust_pre.log')
        return 2
    env = dict(os.environ, MBSOCK=os.path.join(tempfile.mkdtemp(prefix='nova-mbdyn-'), 'mbdyn.sock'))
    dust = subprocess.Popen(['dust', 'dust.in'], cwd=dust_dir, stdout=open(os.path.join(dust_dir, 'dust.log'), 'w'),
                            stderr=subprocess.STDOUT, env=env)
    mbdyn = subprocess.Popen(['mbdyn', '-f', 'rotor.mbd', '-o', 'rotor'], cwd=mbdyn_dir,
                             stdout=open(os.path.join(mbdyn_dir, 'mbdyn.log'), 'w'), stderr=subprocess.STDOUT, env=env)
    participant = subprocess.Popen([sys.executable, os.path.abspath(__file__), 'participant'], cwd=mbdyn_dir, env=env)
    processes = (participant, dust, mbdyn)

    def terminate(*_):
        say('stopped')
        stop(*processes)
        os._exit(143)
    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)
    dust_log, ended = os.path.join(dust_dir, 'dust.log'), None
    while participant.poll() is None:
        time.sleep(1)
        with open(dust_log, errors='replace') as f:
            # DUST stays alive after its own errors, waiting in preCICE
            error = next((line.strip() for line in f if line.startswith('ERROR in')), None)
        if error:
            say(f'DUST stopped: {error} (see dust/dust.log)')
            stop(*processes)
            return 3
        for name, process in (('DUST', dust), ('MBDyn', mbdyn)):
            if process.poll() is not None and ended is None:
                ended = (name, process.returncode, time.time())
        # at the end MBDyn and DUST may close just before the participant: a minute to finish, else a solver failed
        if ended and time.time() - ended[2] > 60:
            say(f'{ended[0]} stopped before the end of the coupled run (exit code {ended[1]}): see its log')
            stop(*processes)
            return 3
    code = participant.returncode
    try:
        dust.wait(timeout=900 if code == 0 else 5)
    except subprocess.TimeoutExpired:
        pass
    try:
        mbdyn.wait(timeout=120 if code == 0 else 5)      # 255 on the closed socket at the end, as expected
    except subprocess.TimeoutExpired:
        pass
    say(f'DUST exit {dust.poll()}, MBDyn exit {mbdyn.poll()}')
    stop(dust, mbdyn)
    return code


def participant():
    """The MBDyn participant of preCICE (after DUST's utils/adapter): at every DUST step sends MBDyn's node motion to DUST,
    applies DUST's loads over MBDyn's substeps (socket, loose coupling) and logs the loads of every rotor about its hub."""
    import precice
    from mbc_py_interface import mbcNodal
    case = json.load(open(os.path.join(HERE, 'nova_coupling.json')))
    n, dt, substeps = case['nodes'], case['time_step_s'], case['substeps']
    blades = [blade for rotor in case['rotors'] for blade in rotor['blades']]
    nodal = mbcNodal(os.environ['MBSOCK'], '', 0, 120, 0, 1, 0, n, 0, 0x100, 1)
    nodal.negotiate()
    nodal.recv()
    # loose coupling: MBDyn reads the loads once a step, and sends its motion after the step only while the loads come
    # as regular data (not "go to the next step"); its initial derivatives read loads once (none yet) and send the motion
    nodal.n_f[:] = 0.0
    nodal.n_m[:] = 0.0
    if nodal.send(False) or nodal.recv():
        say('MBDyn left the coupling at the start: see mbdyn/mbdyn.log')
        return 4
    reference =np.loadtxt('refConfigNodes.in').reshape(-1, 3)
    interface = precice.Interface('MBDyn', '../precice-config.xml', 0, 1)
    mesh = interface.get_mesh_id('MBDynNodes')
    vertices = interface.set_mesh_vertices(mesh, reference)
    ids = {f: interface.get_data_id(f, mesh) for f in FIELDS}
    dt_precice = interface.initialize()
    interface.initialize_data()
    log = open(os.path.join(HERE, 'nova_loads.dat'), 'w')
    log.write('# t substeps ' + ' '.join(f'F{k}x F{k}y F{k}z M{k}x M{k}y M{k}z' for k in range(1, len(case['rotors']) + 1)) + '\n')
    t, windows, start = 0.0, 0, time.time()
    sent = np.reshape(nodal.n_x, (n, 3)).copy()
    while interface.is_coupling_ongoing():
        # the motion of the next DUST step out (``predict``), DUST's loads of the motion sent last time in (the motion of
        # this step), then MBDyn's substeps with these loads
        x, theta, v, w = predict(nodal.n_x, nodal.n_theta, nodal.n_xp, nodal.n_omega, case, dt)
        interface.write_block_vector_data(ids['Position'], vertices, x)
        interface.write_block_vector_data(ids['Rotation'], vertices, one_branch(theta, blades))
        interface.write_block_vector_data(ids['Velocity'], vertices, v)
        interface.write_block_vector_data(ids['AngularVelocity'], vertices, w)
        dt_precice = interface.advance(min(dt, dt_precice))
        force = np.array(interface.read_block_vector_data(ids['Force'], vertices)).reshape(n, 3)
        moment = np.array(interface.read_block_vector_data(ids['Moment'], vertices)).reshape(n, 3)
        row = [t, substeps]
        for rotor in case['rotors']:
            a, b = rotor['nodes']
            arm = sent[a:b] - np.asarray(rotor['centre_m'])
            row += list(force[a:b].sum(axis=0)) + list((np.cross(arm, force[a:b]) + moment[a:b]).sum(axis=0))
        log.write(' '.join(f'{v:.10e}' for v in row) + '\n')
        log.flush()
        for j in range(substeps):
            # the loads of the blade where DUST had it, turned with the rotor to the end of the substep
            f, m = follow(force, moment, case, (j + 1) * dt / substeps)
            nodal.n_f[:] = f.ravel()
            nodal.n_m[:] = m.ravel()
            if nodal.send(False) or nodal.recv():
                say('MBDyn left the coupling before the end: see mbdyn/mbdyn.log')
                os._exit(4)
        sent = x
        t += dt
        windows += 1
        if windows % max(1, case['steps_per_revolution']) == 0:
            say(f'step {windows} of {case["windows"]}, t = {t:.4f} s, {time.time() - start:.0f} s')
    say(f'coupling ended after {windows} of {case["windows"]} steps ({time.time() - start:.0f} s)')
    interface.finalize()
    nodal.destroy()
    log.close()
    return 0 if windows >= case['windows'] - 1 else 4


if __name__ == '__main__':
    sys.exit({'vacuum': vacuum, 'coupled': coupled, 'participant': participant}.get(sys.argv[1] if len(sys.argv) == 2 else '',
                                                                                    lambda: 64)())
'''
