"""MBDyn (multibody solver, Politecnico di Milano, GPL 2.1) rotor-head case writer and output reader.

MBDyn is the aeroelastic level of the helicopter rotor head (single rotor, coaxial pair, tandem); it runs only as an
independently installed external program (``nova.adapters.mbdyn``). Nova writes a self-contained case from the same
inputs as the closed-form model (``nova.physics.helicopter.analyse``) and reads back the text outputs.

Model (syntax from the MBDyn input manual, ``manual/input``, and the ``tests/aero/rigidrotor`` example):
- a ground node, optionally a fuselage node on in-plane springs (ground resonance: body mass, frequency and damping of
  the landing gear; Coleman & Feingold, NACA Report 1351), and one static hub node per rotor driven at the rotor speed
  Ω by an ``axial rotation`` joint (the coaxial lower rotor and the tandem rear rotor turn the other way);
- every blade is a rigid body, uniform from the inner hinge to the tip as in ``helicopter.py`` (mass m_b, inertia
  m_b L²/12 about the centre of mass), on a chain of ``revolute hinge`` joints at the flap and lag hinge offsets, each
  with a ``deformable hinge`` carrying the hinge spring and the lag damper (hingeless and bearingless rotors as the
  equivalent hinge with a spring, Johnson ch. 9); a teetering pair hangs on one central hinge; precone built into the
  blade frames, the spring neutral at the precone;
- the blade pitch is imposed by a ``total joint`` at the pitch bearing (outboard of the hinges): θ = θ₀ + θ₁c cos ψ +
  θ₁s sin ψ (the swashplate), minus tan δ₃ · β with pitch–flap coupling;
- blade aerodynamics: MBDyn ``aerodynamic body`` elements (strip theory with the chord and twist of the blade stations,
  piecewise linear, Gauss points along the span), airfoil from a C81 table written from the same linear polar as the
  closed form (c_l = a α up to stall, c_d = c_d0, c_m = 0; flat plate past stall; Mach independent);
- flap stops: a dead-band spring on the flap hinge (``nlsf viscoelastic`` law, multilinear scalar function), zero between
  the stops and stiff outside them (not on a teetering rotor, nor in the run without aerodynamics);
- inflow: MBDyn's rotor ``induced velocity`` element, uniform momentum inflow (or Glauert, or Pitt–Peters dynamic inflow);
  no tip loss, no interference between the rotors of a coaxial or tandem pair (each rotor has its own inflow).

A second, aerodynamics-free run (``rotor_vacuum.mbd``) kicks one blade in flap and another in lag and measures the
rotating natural frequencies ν_β and ν_ζ (per rev) from the free response.

Azimuth ψ is measured from +x in the direction of rotation (ψ = 0 over the tail with x pointing aft, Johnson's
convention); the free stream of the forward-flight case blows along +x. Rotor axis +z.
"""
import json
import math
from pathlib import Path

import numpy as np

from nova.physics import helicopter

CASES = ('hover', 'cyclic', 'forward', 'ground_resonance')
INFLOWS = ('uniform', 'glauert', 'dynamic')
SOUND_SPEED = 340.3
INFO = 'nova_case.json'
MAIN, VACUUM = 'rotor', 'rotor_vacuum'
VACUUM_REVOLUTIONS = 8


class MBDynCaseError(ValueError):
    pass


# ---------------------------------------------------------------- formatting helpers
def _f(x):
    return f'{float(x):.10g}'


def _v(vec):
    return ', '.join(_f(x) for x in vec)


def _frame(a1, a2):
    """Orientation from axis 1 and (approximately) axis 2, in the global frame."""
    return f'1, {_v(a1)}, 2, {_v(a2)}'


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _rotate(v, axis, angle):
    """Rodrigues rotation of v about a unit axis."""
    v, k = np.asarray(v, float), _unit(axis)
    return v * math.cos(angle) + np.cross(k, v) * math.sin(angle) + k * np.dot(k, v) * (1 - math.cos(angle))


# ---------------------------------------------------------------- airfoil
def c81(lift_slope, profile_drag, *, cl_max=None):
    """Free-format C81 table of the closed form's linear polar: c_l = a α to the stall angle, a flat plate beyond
    (c_l = 1.1 sin 2α, c_d = c_d0 + 1.9 sin² α), c_m = 0; two Mach numbers with the same values (no compressibility)."""
    a = float(lift_slope)
    cl_max = cl_max or 1.25
    stall = math.degrees(cl_max / a)
    inner = np.arange(-math.floor(stall), math.floor(stall) + 1, 1.0)
    alpha = np.unique(np.concatenate([[-180, -170, -150, -120, -90, -60, -45, -30, -25, -20, -stall], inner,
                                      [stall, 20, 25, 30, 45, 60, 90, 120, 150, 170, 180]]))
    alpha = alpha[(alpha >= -180) & (alpha <= 180)]
    rad = np.radians(alpha)
    plate_cl = 1.1 * np.sin(2 * rad)
    plate_cd = profile_drag + 1.9 * np.sin(rad)**2
    cl = np.where(np.abs(alpha) <= stall + 1e-9, a * rad, plate_cl)
    cd = np.where(np.abs(alpha) <= stall + 1e-9, profile_drag, np.maximum(plate_cd, profile_drag))
    # between the stall and 25° blend linearly to the flat plate, so the lift drops without a jump
    blend = (np.abs(alpha) > stall) & (np.abs(alpha) < 25)
    w = (np.abs(alpha[blend]) - stall) / (25 - stall)
    cl[blend] = np.sign(alpha[blend]) * ((1 - w) * cl_max + w * 1.1 * np.sin(np.radians(50)))
    n = len(alpha)
    lines = [f'Nova linear polar a={a:.4g} cd0={profile_drag:.4g}; 2 {n} 2 {n} 2 {n}']
    for values in (cl, cd, np.zeros(n)):
        lines.append('        0.0   1.0')
        lines += [f'{al:9.4f} {c:12.6f} {c:12.6f}' for al, c in zip(alpha, values)]
    return '\n'.join(lines) + '\n'


# ---------------------------------------------------------------- the model
def _stations(rotor):
    stations = sorted(rotor.get('stations') or [], key=lambda s: s['radius_m'])
    r = np.array([s['radius_m'] for s in stations], float)
    c = np.array([s['chord_m'] for s in stations], float)
    twist = np.radians([s['twist_deg'] for s in stations])
    R = float(rotor['radius_m'])
    return r, c, twist - np.interp(0.75 * R, r, twist), R


def _rotors(layout, geometry, R):
    """(hub centre, rotation sign) of every rotor."""
    if layout == 'coaxial':
        s = geometry.get('coaxial_spacing_m') or 0.2 * R
        return [(np.array([0.0, 0.0, s / 2]), 1), (np.array([0.0, 0.0, -s / 2]), -1)]
    if layout == 'tandem':
        d = geometry.get('tandem_separation_m') or 1.7 * R
        return [(np.array([-d / 2, 0.0, 0.0]), 1), (np.array([d / 2, 0.0, 0.0]), -1)]
    return [(np.zeros(3), 1)]


def _shape(values):
    """Piecewise-linear MBDyn shape of values at abscissae in [-1, 1]."""
    xs, vs = values
    return f'piecewise linear, {len(xs)}, ' + ', '.join(f'{_f(x)}, {_f(v)}' for x, v in zip(xs, vs))


def _segments(r, c, twist, root, R, count, sign):
    """Aerodynamic body segments: (mid radius, span, chord shape, twist shape)."""
    edges = np.linspace(root, R, count + 1)
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        inside = r[(r > a) & (r < b)]
        rr = np.concatenate([[a], inside, [b]])
        xi = (2 * (rr - a) / (b - a) - 1) * sign      # the span axis points outwards for sign +1, inwards for −1
        order = np.argsort(xi)
        xi = xi[order]
        chord = np.interp(rr, r, c)[order]
        tw = np.interp(rr, r, twist)[order]
        xi[0], xi[-1] = -1.0, 1.0
        out.append(((a + b) / 2, b - a, (xi, chord), (xi, tw)))
    return out


def _model(rotor, head, mass_kg, layout, density, closed):
    h = helicopter.settings(head)
    values, geometry = closed['values'], closed['geometry']
    r, c, twist, R = _stations(rotor)
    N = int(rotor['blades'])
    omega = values['rotor_rpm'] * math.pi / 30
    teeter = h['hub_type'] == 'teetering'
    e_f = 0.0 if teeter else geometry['flap_hinge_m']
    e_l = geometry['lag_hinge_m']
    k_beta = float(h.get('flap_spring_nm_per_rad') or 0.0)
    k_zeta = float(h.get('lag_spring_nm_per_rad') or 0.0)
    c_zeta = float(h.get('lag_damper_nms_per_rad') or 0.0)
    lag = not teeter and (e_l > 0 or k_zeta > 0)
    hinges = [('flap', e_f, k_beta, 0.0)] if not teeter else []
    if lag:
        hinges.append(('lag', e_l, k_zeta, c_zeta))
    hinges.sort(key=lambda x: x[1])
    inner = min([x[1] for x in hinges], default=0.0)
    return {'h': h, 'values': values, 'geometry': geometry, 'r': r, 'c': c, 'twist': twist, 'R': R, 'N': N, 'omega': omega,
            'teeter': teeter, 'hinges': hinges, 'lag': lag, 'inner': inner, 'mb': values['blade_mass_kg'],
            'precone': math.radians(geometry['precone_deg']), 'collective': math.radians(values['collective_hover_deg']),
            'delta3': math.radians(float(h.get('delta3_deg') or 0.0)), 'rotors': _rotors(layout, geometry, R),
            'mass': float(mass_kg), 'density': float(density), 'layout': layout,
            'stops': None if teeter else (math.radians(float(h['flap_stop_down_deg'])), math.radians(float(h['flap_stop_up_deg'])))}


# Flap stops: a dead-band spring on the flap hinge, zero between the stops, STOP_STIFFNESS × I_β Ω² outside them (a
# contact at ≈ 10/rev, 7 steps a cycle at 72 steps a revolution: on the reference rotor with 8° of cyclic the blade that
# would flap 2.9° past a stop goes 0.6° past it)
STOP_STIFFNESS = 100.0


def stop_function(m):
    """Multilinear moment (N·m) of the flap stops against the hinge angle measured from the precone (rad)."""
    lo, hi = (x - m['precone'] for x in m['stops'])
    k = STOP_STIFFNESS * m['mb'] * (m['R'] - m['inner'])**2 / 3 * m['omega']**2
    return [(lo - 1.0, -k), (lo, 0.0), (hi, 0.0), (hi + 1.0, k)]


# Residuals are forces: the tolerances follow the largest load of the rotor, the blade centrifugal force or the thrust
# (a 0.25 m drone rotor at 18 000 rpm pulls ≈ 800 N per 3 g blade for 26 N of thrust). The initial-derivatives solution
# only refines momenta and reactions of a consistent start; its coefficient is chosen by MBDyn ("auto").
RESIDUAL_TOLERANCE = 1e-6
DERIVATIVES_TOLERANCE = 1e-2


def load_scale(m):
    """Largest load (N) of the rotor: thrust per rotor or the centrifugal force of a blade, uniform from the inner hinge."""
    centrifugal = m['mb'] * m['omega']**2 * (m['inner'] + m['R']) / 2
    return max(m['values']['thrust_per_rotor_n'], centrifugal, 1e-3)


def _blade_frames(psi0, sign, precone):
    """Unit vectors of a blade at azimuth ψ₀ (in the rotation direction): radial (coned), lead (direction of motion),
    up (normal to the coned span), and the flap, lag and pitch hinge axes (positive flap up, lag back, pitch nose up)."""
    radial0 = np.array([math.cos(psi0), sign * math.sin(psi0), 0.0])
    lead = sign * np.cross([0.0, 0.0, 1.0], radial0)
    flap_axis = np.cross(radial0, [0.0, 0.0, 1.0])
    radial = _rotate(radial0, flap_axis, precone)
    up = _rotate(np.array([0.0, 0.0, 1.0]), flap_axis, precone)
    return {'radial': radial, 'lead': lead, 'up': up, 'flap': flap_axis, 'lag': -sign * up, 'pitch': sign * radial}


def _deck(m, *, case, aero, revolutions, steps, cyclic, inflow, gauss, labels, forward_speed, kick):
    """One MBDyn input file; `aero` maps every rotor to its aerodynamic segments (None: no aerodynamics); `labels`
    collects the node and joint labels the reader needs."""
    omega, N, R, mb = m['omega'], m['N'], m['R'], m['mb']
    period = 2 * math.pi / omega
    dt = period / steps
    final = revolutions * period
    support = case == 'ground_resonance' and aero is not None
    nodes, bodies, joints, forces, aero_lines, rotors_lines = [], [], [], [], [], []
    count = {'static': 0, 'dynamic': 0, 'bodies': 0, 'joints': 0, 'aero': 0, 'forces': 0}

    def node(label, kind, x, frame, v, w):
        nodes.append(f'\tstructural: {label}, {kind}, {_v(x)}, {frame}, {_v(v)}, {_v(w)};')
        count[kind] += 1

    def joint(text):
        joints.append(text)
        count['joints'] += 1

    up = np.array([0.0, 0.0, 1.0])
    node(1, 'static', np.zeros(3), 'eye', np.zeros(3), np.zeros(3))
    joint('\tjoint: 1, clamp, 1, node, node;')
    craft = 1
    scale = load_scale(m)
    if support:
        sup = m['h']['support']
        f_body = sup.get('body_frequency_hz')
        if not f_body:
            raise MBDynCaseError('Ground resonance needs the body (landing-gear) frequency: set it in the rotor head support')
        blades_mass = N * mb * len(m['rotors'])
        body = max(m['mass'] - blades_mass, 0.2 * m['mass'])
        wb = 2 * math.pi * float(f_body)
        k_body = body * wb**2
        c_body = 2 * float(sup.get('body_damping_ratio') or 0.0) * body * wb
        node(2, 'dynamic', np.zeros(3), 'eye', np.zeros(3), np.zeros(3))
        bodies.append(f'\tbody: 2, 2, {_f(body)}, null, diag, {_f(body * R**2 / 10)}, {_f(body * R**2 / 10)}, {_f(body * R**2 / 10)};')
        count['bodies'] += 1
        joint('\tjoint: 2, total joint,\n\t\t1, position, reference, global, null, position orientation, reference, global, eye, '
              'rotation orientation, reference, global, eye,\n\t\t2, position, reference, global, null, position orientation, reference, global, eye, '
              'rotation orientation, reference, global, eye,\n\t\tposition constraint, inactive, inactive, active, null,\n'
              '\t\torientation constraint, active, active, active, null;')
        joint(f'\tjoint: 3, deformable displacement joint,\n\t\t1, position, reference, global, null, orientation, reference, global, eye,\n'
              f'\t\t2, position, reference, global, null, orientation, reference, global, eye,\n'
              f'\t\tlinear viscoelastic generic, diag, {_f(k_body)}, {_f(k_body)}, 0., diag, {_f(c_body)}, {_f(c_body)}, 0.;')
        labels['support'] = {'node': 2, 'mass_kg': body, 'stiffness_n_m': k_body, 'damping_ns_m': c_body, 'frequency_hz': float(f_body)}
        craft = 2

    th1c, th1s = (math.radians(x) for x in cyclic)
    collective = m['collective'] if aero is not None else 0.0
    if aero is None:
        th1c = th1s = 0.0
    labels['rotors'] = []
    for k, (centre, sign) in enumerate(m['rotors']):
        base = 1000 * (k + 1)
        W = sign * omega * up
        hub = base
        node(hub, 'static', centre, 'eye', np.zeros(3), W)
        joint(f'\tjoint: {base}, axial rotation,\n\t\t{craft}, reference, global, {_v(centre)}, orientation, reference, global, eye,\n'
              f'\t\t{hub}, reference, global, {_v(centre)}, orientation, reference, global, eye,\n\t\tconst, {_f(sign * omega)};')
        rotor_labels = {'label': k + 1, 'hub': hub, 'sign': sign, 'centre_m': [float(x) for x in centre], 'blades': []}
        teeter_node = None
        if m['teeter']:
            f0 = _blade_frames(0.0, sign, 0.0)
            teeter_node = base + 1
            node(teeter_node, 'static', centre, 'eye', np.zeros(3), W)
            joint(f'\tjoint: {base + 1}, revolute hinge,\n\t\t{hub}, position, reference, global, {_v(centre)}, '
                  f'orientation, reference, global, 1, {_v(f0["radial"])}, 3, {_v(f0["flap"])},\n'
                  f'\t\t{teeter_node}, position, reference, global, {_v(centre)}, orientation, reference, global, 1, {_v(f0["radial"])}, 3, {_v(f0["flap"])};')
            rotor_labels['teeter'] = base + 1
        for i in range(N):
            psi0 = 2 * math.pi * i / N
            fr = _blade_frames(psi0, sign, m['precone'])
            blade = {'index': i + 1, 'psi0_rad': psi0, 'flap': None, 'lag': None, 'teeter_sign': (1 if i == 0 else -1) if m['teeter'] else None}
            parent = teeter_node if m['teeter'] else hub
            point = centre
            b0 = base + 100 * (i + 1)
            for j, (kind, offset, spring, damper) in enumerate(m['hinges']):
                label = b0 + 1 + j
                point = centre + offset * fr['radial']
                axis = fr[kind]
                node(label, 'static', point, _frame(fr['pitch'], fr['lead']), np.cross(W, point - centre), W)
                hinge_frame = f'1, {_v(fr["radial"])}, 3, {_v(axis)}'
                joint(f'\tjoint: {label}, revolute hinge,\n\t\t{parent}, position, reference, global, {_v(point)}, '
                      f'orientation, reference, global, {hinge_frame},\n\t\t{label}, position, reference, global, {_v(point)}, '
                      f'orientation, reference, global, {hinge_frame};')
                stopped = kind == 'flap' and m['stops'] is not None and aero is not None
                if spring > 0 or damper > 0 or stopped:
                    law = (f'nlsf viscoelastic, diag, 0., 0., {_f(spring)}, null, null, "flap_stops", '
                           f'diag, 0., 0., {_f(damper)}, null, null, null' if stopped else
                           f'linear viscoelastic generic, diag, 0., 0., {_f(spring)}, diag, 0., 0., {_f(damper)}')
                    joint(f'\tjoint: {label + 10}, deformable hinge,\n\t\t{parent}, orientation, reference, global, {hinge_frame},\n'
                          f'\t\t{label}, orientation, reference, global, {hinge_frame},\n\t\t{law};')
                blade[kind] = label
                parent = label
            # the blade node at the pitch bearing (outboard of the hinges), pitched by θ(0)
            bnode = b0 + 9
            p0 = collective + th1c * math.cos(psi0) + th1s * math.sin(psi0)
            lead_p = _rotate(fr['lead'], fr['pitch'], p0)
            node(bnode, 'dynamic', point, _frame(fr['pitch'], lead_p), np.cross(W, point - centre), W)
            blade['node'] = bnode
            # the uniform blade from the inner hinge to the tip
            outer = float(np.dot(point - centre, fr['radial']))
            length = R - m['inner']
            xc = (m['inner'] + R) / 2
            j_cg = mb * length**2 / 12
            j_t = mb * float(np.interp(0.75 * R, m['r'], m['c']))**2 / 24
            bodies.append(f'\tbody: {bnode}, {bnode}, {_f(mb)}, {_f(sign * (xc - outer))}, 0., 0., diag, {_f(j_t)}, {_f(j_cg)}, {_f(j_cg)};')
            count['bodies'] += 1
            # pitch bearing: total joint, θ about the pitch axis, the other rotations and the displacements locked
            pitch = (f'string, "{_f(collective)} + {_f(th1c)}*cos({_f(omega)}*Time + {_f(psi0)}) '
                     f'+ {_f(th1s)}*sin({_f(omega)}*Time + {_f(psi0)})"')
            if m['delta3'] and aero is not None:
                flap_joint = blade['flap'] or rotor_labels.get('teeter')
                gain = -math.tan(m['delta3']) * (blade['teeter_sign'] or 1)
                if flap_joint:
                    pitch = f'array, 2, {pitch}, element, {flap_joint}, joint, string, "rz", linear, 0., {_f(gain)}'
            frame = _frame(fr['pitch'], fr['lead'])
            joint(f'\tjoint: {b0 + 8}, total joint,\n\t\t{parent}, position, reference, global, {_v(point)}, '
                  f'position orientation, reference, global, {frame}, rotation orientation, reference, global, {frame},\n'
                  f'\t\t{bnode}, position, reference, global, {_v(point)}, position orientation, reference, global, {frame}, '
                  f'rotation orientation, reference, node, eye,\n\t\tposition constraint, active, active, active, null,\n'
                  f'\t\torientation constraint, active, active, active, component, {pitch}, const, 0., const, 0.;')
            blade['pitch'] = b0 + 8
            if aero is not None:
                for s_i, (mid, span, chord, tw) in enumerate(aero[k]):
                    aero_lines.append(
                        f'\taerodynamic body: {b0 + 20 + s_i}, {bnode}, induced velocity, {k + 1},\n'
                        f'\t\t{_f(sign * (mid - outer))}, 0., 0., 1, 0., 1., 0., 3, 1., 0., 0.,\n\t\t{_f(span)},\n'
                        f'\t\t{_shape(chord)},\n\t\tconst, 0., const, 0.,\n\t\t{_shape(tw)},\n\t\t{gauss}, c81, 1;')
                    count['aero'] += 1
            if kick and k == 0 and i < 2 and (i == 0 or m['lag']):
                # free-response kick: blade 1 in flap, blade 2 in lag (a follower couple about the hinge axis in the blade
                # frame), an impulse giving ≈ 1° of response at the closed-form frequency
                which = 'flap' if i == 0 else 'lag'
                local = np.array([0.0, -sign, 0.0]) if which == 'flap' else np.array([0.0, 0.0, -sign])
                nu = m['values']['flap_frequency_no_coupling_per_rev' if which == 'flap' else 'lag_frequency_per_rev'] or 1.0
                inertia = mb * (R - m['inner'])**2 / 3
                rate = math.radians(1.0) * nu * omega
                duration = period / 20
                forces.append(f'\tcouple: {b0 + 50}, follower, {bnode}, single, {_v(local)}, '
                              f'double step, 0., {_f(duration)}, {_f(inertia * rate / duration)}, 0.;')
                count['forces'] += 1
                labels.setdefault('kick', {})[which] = {'rotor': k, 'blade': i, 'end_time_s': duration}
            rotor_labels['blades'].append(blade)
        if aero is not None:
            model = {'uniform': 'uniform', 'glauert': 'glauert', 'dynamic': 'dynamic inflow'}[inflow]
            extra = '' if inflow == 'dynamic' else ', delay, const, 0.'
            rotors_lines.append(f'\tinduced velocity: {k + 1}, rotor, {craft}, {hub}, induced velocity, {model}, {_f(omega)}, {_f(R)}'
                                f'{extra}, max iterations, 20, tolerance, {_f(1e-6 * omega * R)};')
        labels['rotors'].append(rotor_labels)
    if support:
        # ground resonance: an in-plane push of the body (an impulse giving ≈ 0.5 % R of displacement) excites the cyclic
        # lag modes coupled with the landing gear
        duration = period / 20
        impulse = labels['support']['mass_kg'] * 0.005 * R * 2 * math.pi * labels['support']['frequency_hz']
        forces.append(f'\tforce: 2, absolute, 2, position, null, single, 1., 0., 0., double step, 0., {_f(duration)}, '
                      f'{_f(impulse / duration)}, 0.;')
        count['forces'] += 1
        labels['support']['push_end_time_s'] = duration

    control = [f'\tstructural nodes: {count["static"] + count["dynamic"]};', f'\trigid bodies: {count["bodies"]};',
               f'\tjoints: {count["joints"]};']
    if count['forces']:
        control.append(f'\tforces: {count["forces"]};')
    if aero is not None:
        control += ['\tair properties;', f'\tinduced velocity elements: {len(m["rotors"])};', f'\taerodynamic elements: {count["aero"]};']
    control.append('\tdefault output: all;')
    air = []
    if aero is not None:
        air = ['\tc81 data: 1, "nova_polar.c81", free format;',
               f'\tair properties: {_f(m["density"])}, {_f(SOUND_SPEED)}, 1., 0., 0., const, {_f(forward_speed)};']
    tolerance = RESIDUAL_TOLERANCE * scale
    stops = []
    if aero is not None and m['stops'] is not None and any(kind == 'flap' for kind, *_ in m['hinges']):
        points = ', '.join(f'{_f(x)}, {_f(y)}' for x, y in stop_function(m))
        stops = [f'\tscalar function: "flap_stops", multilinear, {points};']
        labels['flap_stops_deg'] = [math.degrees(x) for x in m['stops']]
    text = [f'# Nova rotor head, {case}{" (no aerodynamics: natural frequencies)" if aero is None else ""}',
            f'# rotor speed {_f(omega)} rad/s, {revolutions} revolutions of {steps} steps',
            'begin: data;', '\tproblem: initial value;', 'end: data;', '',
            'begin: initial value;', '\tinitial time: 0.;', f'\tfinal time: {_f(final)};', f'\ttime step: {_f(dt)};',
            '\tmethod: ms, .6;', f'\ttolerance: {_f(tolerance)};', '\tmax iterations: 50;',
            '\tderivatives coefficient: auto;', f'\tderivatives tolerance: {_f(DERIVATIVES_TOLERANCE * scale)};',
            '\tderivatives max iterations: 20;', '\tnonlinear solver: newton raphson, modified, 4;',
            '\tlinear solver: naive, colamd, mt, 1, pivot factor, 1e-6;', '\tthreads: disable;', 'end: initial value;', '',
            'begin: control data;', *control, 'end: control data;', '',
            'begin: nodes;', *nodes, 'end: nodes;', '',
            'begin: elements;', *air, *stops, *joints, *bodies, *forces, *rotors_lines, *aero_lines, 'end: elements;', '']
    return '\n'.join(text), {'time_step_s': dt, 'final_time_s': final, 'period_s': period, 'steps_per_revolution': steps,
                             'revolutions': revolutions}


def write(directory, rotor, head, mass_kg, layout='single', *, density=1.225, case='hover', revolutions=None,
          steps_per_revolution=72, cyclic_deg=(0.0, 0.0), inflow='uniform', segments=4, gauss_points=5, closed=None,
          collective_deg=None):
    """Write rotor.mbd (the case), rotor_vacuum.mbd (natural frequencies), the airfoil table and nova_case.json into
    `directory`; returns the case information (labels, timing and the closed-form reference values). The collective θ₇₅
    is the closed form's hover value unless `collective_deg` gives it (the trim of ``nova.application.mbdyn_rotor``)."""
    if case not in CASES:
        raise MBDynCaseError(f'case must be one of {", ".join(CASES)}')
    if inflow not in INFLOWS:
        raise MBDynCaseError(f'inflow must be one of {", ".join(INFLOWS)}')
    steps = int(steps_per_revolution)
    if not 24 <= steps <= 720:
        raise MBDynCaseError('Steps per revolution must be 24–720')
    if not 1 <= int(segments) <= 20 or not 1 <= int(gauss_points) <= 10:
        raise MBDynCaseError('1–20 aerodynamic segments of 1–10 Gauss points per blade')
    if revolutions is None:
        revolutions = 30 if case == 'ground_resonance' else 8
    revolutions = int(revolutions)
    if not 2 <= revolutions <= 200:
        raise MBDynCaseError('Revolutions must be 2–200')
    cyclic = tuple(float(x) for x in cyclic_deg) if case == 'cyclic' else (0.0, 0.0)
    if any(abs(x) > 15 for x in cyclic):
        raise MBDynCaseError('Cyclic pitch must be within ±15°')
    try:
        closed = closed or helicopter.analyse(rotor, head, mass_kg, layout, None, density)
    except helicopter.HelicopterError as exc:
        raise MBDynCaseError(str(exc)) from exc
    m = _model(rotor, head, mass_kg, layout, density, closed)
    if collective_deg is not None:
        if isinstance(collective_deg, bool) or not isinstance(collective_deg, (int, float)) or not -10 <= collective_deg <= 30:
            raise MBDynCaseError('Collective pitch must be within −10° and 30°')
        m['collective'] = math.radians(float(collective_deg))
    if case == 'ground_resonance' and not m['lag']:
        raise MBDynCaseError('Ground resonance needs a lag hinge (or an equivalent lag spring): this rotor is stiff in-plane')
    h = m['h']
    forward = float(h.get('forward_speed_m_s') or 0.0) if case == 'forward' else 0.0
    root = float(m['r'][0])
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    aero = {k: _segments(m['r'], m['c'], m['twist'], root, m['R'], int(segments), sign) for k, (_, sign) in enumerate(m['rotors'])}
    decks = {}
    for name, use_aero, revs in ((MAIN, True, revolutions), (VACUUM, False, VACUUM_REVOLUTIONS)):
        labels = {}
        text, timing = _deck(m, case=case if use_aero else 'vacuum', aero=aero if use_aero else None, revolutions=revs, steps=steps,
                             cyclic=cyclic, inflow=inflow, gauss=int(gauss_points), labels=labels, forward_speed=forward, kick=not use_aero)
        (directory / f'{name}.mbd').write_text(text)
        decks[name] = {**timing, 'labels': labels}
    (directory / 'nova_polar.c81').write_text(c81(h['lift_slope_per_rad'], h['profile_drag']))
    v = m['values']
    info = {'case': case, 'layout': layout, 'hub_type': h['hub_type'], 'inflow': inflow, 'omega_rad_s': m['omega'], 'radius_m': m['R'],
            'load_scale_n': load_scale(m),
            'blades': m['N'], 'density_kg_m3': m['density'], 'precone_deg': math.degrees(m['precone']),
            'collective_deg': math.degrees(m['collective']), 'cyclic_deg': list(cyclic), 'forward_speed_m_s': forward,
            'main': decks[MAIN], 'vacuum': decks[VACUUM],
            'files': [f'{MAIN}.mbd', f'{VACUUM}.mbd', 'nova_polar.c81', INFO],
            'closed_form': {k: v.get(k) for k in ('rotor_rpm', 'thrust_per_rotor_n', 'main_rotor_torque_nm', 'coning_deg',
                                                  'flap_frequency_per_rev', 'flap_frequency_no_coupling_per_rev',
                                                  'lag_frequency_per_rev', 'flapping_per_cyclic', 'blade_pitch_hover_deg',
                                                  'flap_phase_lag_deg', 'longitudinal_flapping_deg', 'lateral_flapping_deg',
                                                  'collective_hover_deg', 'lock_number', 'lag_damping_ratio', 'hover_power_w')}}
    info['outputs'] = output_files(case)
    (directory / INFO).write_text(json.dumps(info, indent=1))
    return info


# ---------------------------------------------------------------- output reader
def output_files(case):
    """The output files the runs of this case produce (the ground-resonance run also needs the node motion)."""
    files = [f'{MAIN}.out', f'{MAIN}.jnt', f'{MAIN}.rot', f'{VACUUM}.out', f'{VACUUM}.jnt']
    return files + [f'{MAIN}.mov'] if case == 'ground_resonance' else files


def _times(out_text):
    """Times of the output steps from the .out log (``Step k time dt iterations ... out``)."""
    times = []
    for line in out_text.splitlines():
        if line.startswith('Step '):
            parts = line.split()
            if len(parts) >= 3 and (len(parts) < 9 or parts[-1] != '0'):
                times.append(float(parts[2]))
    return np.array(times)


def _table(text):
    """label → rows of an MBDyn text output (one line per label and output step)."""
    rows = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 2:
            continue
        try:
            rows.setdefault(int(parts[0]), []).append([float(x) for x in parts[1:]])
        except ValueError:
            raise MBDynCaseError('Unreadable MBDyn output line') from None
    return rows


def _column(rows, label, column, count):
    """One column (1-based as in the MBDyn manual, the label being column 1) of a label over the last `count` steps."""
    data = rows.get(label)
    if not data or len(data) < count:
        raise MBDynCaseError(f'MBDyn output misses element {label}')
    return np.array([row[column - 2] for row in data[-count:]])


def _harmonics(psi, beta):
    """β ≈ β₀ + β₁c cos ψ + β₁s sin ψ by least squares."""
    A = np.column_stack([np.ones_like(psi), np.cos(psi), np.sin(psi)])
    coeffs, *_ = np.linalg.lstsq(A, beta, rcond=None)
    return coeffs


def _frequency(t, x):
    """Frequency (Hz) of an oscillation from its zero crossings (mean removed, linear interpolation)."""
    x = x - np.mean(x)
    sign = np.signbit(x)
    idx = np.nonzero(sign[1:] != sign[:-1])[0]
    if len(idx) < 3:
        return None
    crossings = t[idx] - x[idx] * (t[idx + 1] - t[idx]) / (x[idx + 1] - x[idx])
    return float((len(crossings) - 1) / 2 / (crossings[-1] - crossings[0]))


def _growth(t, x, window):
    """Exponential growth rate (1/s, negative when decaying) of the envelope of x: maxima of |x| in windows, log-linear fit."""
    edges = np.arange(t[0], t[-1] + 1e-12, window)
    tc, peak = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        mask = (t >= a) & (t < b)
        if mask.sum() > 2 and np.max(np.abs(x[mask])) > 0:
            tc.append(t[mask][np.argmax(np.abs(x[mask]))])
            peak.append(np.max(np.abs(x[mask])))
    if len(peak) < 3:
        return None
    slope, _ = np.polyfit(tc, np.log(peak), 1)
    return float(slope)


def results_from_texts(texts, info):
    """Means and flapping harmonics over the last revolution of the main run, natural frequencies of the vacuum run and,
    for ground resonance, the growth rate of the body–lag motion after the push."""
    main, omega = info['main'], info['omega_rad_s']
    times = _times(texts[f'{MAIN}.out'])
    joints = _table(texts[f'{MAIN}.jnt'])
    rotor_rows = _table(texts[f'{MAIN}.rot'])
    window = main['steps_per_revolution'] + 1
    if len(times) < window:
        raise MBDynCaseError('The MBDyn run is shorter than one revolution')
    t = times[-window:]
    precone = info['precone_deg']
    rotors = []
    for rotor in main['labels']['rotors']:
        sign = rotor['sign']
        force = np.array(rotor_rows.get(rotor['label']) or [])
        if len(force) < window:
            raise MBDynCaseError('MBDyn output misses the rotor element')
        coeffs, lags, flaps = [], [], []
        for blade in rotor['blades']:
            if rotor.get('teeter'):
                beta = blade['teeter_sign'] * _column(joints, rotor['teeter'], 16, window)
            elif blade['flap']:
                beta = _column(joints, blade['flap'], 16, window)
            else:
                beta = np.zeros(window)
            beta = beta + precone
            coeffs.append(_harmonics(blade['psi0_rad'] + omega * t, np.radians(beta)))
            flaps.append(beta)
            if blade['lag']:
                lags.append(float(np.mean(_column(joints, blade['lag'], 16, window))))
        b0, b1c, b1s = np.degrees(np.mean(coeffs, axis=0))
        # rotor element output: force (columns 2–4) and moment (5–7) of the rotor aerodynamics, mean inflow (8); the moment
        # is about the craft node (the origin): moved to the hub, M_hub = M − r × F
        rx, ry, _ = rotor['centre_m']
        f = force[-window:]
        torque = float(np.mean(-sign * (f[:, 5] - (rx * f[:, 1] - ry * f[:, 0]))))
        rotors.append({'thrust_n': float(np.mean(force[-window:, 2])), 'torque_nm': torque, 'power_w': torque * omega,
                       'coning_deg': float(b0), 'flap_1c_deg': float(b1c), 'flap_1s_deg': float(b1s),
                       'flap_max_deg': float(np.max(flaps)), 'flap_min_deg': float(np.min(flaps)),
                       'lag_mean_deg': float(np.mean(lags)) if lags else None, 'inflow_m_s': float(np.mean(force[-window:, 6]))})
    stops = main['labels'].get('flap_stops_deg')
    contact = None
    if stops:
        low, high = min(r['flap_min_deg'] for r in rotors), max(r['flap_max_deg'] for r in rotors)
        contact = {'stops_deg': stops, 'down': low < stops[0] - 0.05, 'up': high > stops[1] + 0.05,
                   'past_down_deg': max(stops[0] - low, 0.0), 'past_up_deg': max(high - stops[1], 0.0)}
    out = {**rotors[0], 'rotors': rotors, 'time_s': float(times[-1]), 'samples': window, 'flap_stops': contact,
           'thrust_total_n': float(sum(r['thrust_n'] for r in rotors)), 'power_total_w': float(sum(r['power_w'] for r in rotors))}
    cyclic = info.get('cyclic_deg') or [0.0, 0.0]
    theta = complex(math.radians(cyclic[0]), math.radians(cyclic[1]))
    if abs(theta) > 0:
        # β₁c + i β₁s = gain · e^{i lag} · (θ₁c + i θ₁s): the flapping follows the pitch by the phase lag
        response = complex(math.radians(out['flap_1c_deg']), math.radians(out['flap_1s_deg'])) / theta
        out['flapping_per_cyclic'] = abs(response)
        out['flap_phase_lag_deg'] = math.degrees(math.atan2(response.imag, response.real))

    # natural frequencies (no aerodynamics) from the free response after the kick
    vt = _times(texts.get(f'{VACUUM}.out', ''))
    if f'{VACUUM}.jnt' in texts and len(vt) > 2:
        vac = info['vacuum']['labels']
        vj = _table(texts[f'{VACUUM}.jnt'])
        rotor0 = vac['rotors'][0]
        for which, key in (('flap', 'flap_frequency_per_rev'), ('lag', 'lag_frequency_per_rev')):
            kick = vac.get('kick', {}).get(which)
            if not kick:
                continue
            blade = rotor0['blades'][kick['blade']]
            label = rotor0['teeter'] if which == 'flap' and rotor0.get('teeter') else blade[which]
            if label:
                free = vt > 2 * kick['end_time_s']
                f = _frequency(vt[free], _column(vj, label, 16, len(vt))[free])
                out[key] = f * 2 * math.pi / omega if f else None

    # ground resonance: growth of the body motion after the push
    support = main['labels'].get('support')
    if support and f'{MAIN}.mov' in texts:
        nodes = _table(texts[f'{MAIN}.mov'])
        n = len(times)
        x = _column(nodes, support['node'], 2, n)
        y = _column(nodes, support['node'], 3, n)
        free = times > 2 * support['push_end_time_s']
        tf, r = times[free], np.hypot(x[free], y[free])
        f_body = _frequency(tf, x[free])
        sigma = _growth(tf, r, max(1 / f_body if f_body else 0.0, 2 * math.pi / omega))
        stride = max(1, len(r) // 200)
        out['ground_resonance'] = {
            'growth_rate_1_s': sigma, 'stable': sigma is not None and sigma < 0, 'body_response_hz': f_body,
            'damping_ratio': -sigma / math.hypot(sigma, 2 * math.pi * f_body) if sigma is not None and f_body else None,
            'time_to_half_or_double_s': math.log(2) / abs(sigma) if sigma else None,
            'body_time_s': [float(v) for v in tf[::stride]], 'body_amplitude_m': [float(v) for v in r[::stride]]}
    return out


def read_results(directory):
    """Read the outputs of a finished run in `directory` (written by `write` and run by MBDyn)."""
    directory = Path(directory)
    info = json.loads((directory / INFO).read_text())
    texts = {name: (directory / name).read_text(errors='replace') for name in output_files(info['case']) if (directory / name).is_file()}
    missing = [n for n in (f'{MAIN}.out', f'{MAIN}.jnt', f'{MAIN}.rot') if n not in texts]
    if missing:
        raise MBDynCaseError(f'MBDyn outputs missing: {", ".join(missing)}')
    return results_from_texts(texts, info)

