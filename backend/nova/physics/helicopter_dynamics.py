"""Helicopter flight dynamics and flight control: single main rotor with a tail rotor, coaxial pair, tandem.

A design-level model for tuning the flight controller by hand; the rotor head data come from
``nova.physics.helicopter`` (hover trim, flapping gain and lag, hub stiffness, flap time constant, tail rotor, flybar).

Plant (`Helicopter`)
--------------------
Rigid body with six degrees of freedom: position in north–east–down axes, body velocities u v w, attitude as a unit
quaternion (body x forward, y right, z down), body rates p q r, diagonal inertia, Euler's equations J ω̇ = M − ω × Jω
(G. D. Padfield, Helicopter Flight Dynamics, 2nd ed., Blackwell 2007, ch. 3, the 6-DOF body with a disc rotor).

Each main rotor is a disc at its hub (mast height above the centre of mass; tandem rotors fore and aft at ± half the
separation; the coaxial pair on the mast):
  thrust     blade element with uniform momentum inflow, T = ½ρaNΩ² [θ₀ ∫c r² dr + ∫c θ_tw r² dr − (vᵢ + V_c)/Ω ∫c r dr]
             and T = 2ρA vᵢ (vᵢ + V_c), solved in closed form for vᵢ (V_c the axial speed of the hub through the disc;
             W. Johnson, Rotorcraft Aeromechanics, Cambridge 2013, ch. 3 and 5), so collective, climb rate and yaw rate (tail)
             change the thrust (heave damping Z_w, tail-rotor yaw damping N_r);
  flapping   the tip-path plane, tilted a₁ aft and b₁ right of the shaft, follows its quasi-steady value with the flap
             time constant τ = 16/(γΩ) and lags the shaft rotation:
               ȧ₁ = (a₁,ss − a₁)/τ − q,  ḃ₁ = (b₁,ss − b₁)/τ − p
             a₁,ss, b₁,ss = (flapping per cyclic) × R(ε) (longitudinal, lateral cyclic) + blowback
             ε = flapping lag − control phase angle: the residual cross-coupling of pitch and roll commands (rotated with
             the sense of rotation); blowback ∂a₁/∂μ = 2 (4/3 θ₇₅ − λ) sin(lag) per advance ratio (Glauert, Johnson ch. 5),
             aft for forward speed and away from a side speed: the speed stability M_u and the dihedral effect L_v;
             the steady tilt lag −τ q is the rotor's rate damping (Padfield ch. 3; helicopter.py rate_damping_nms);
  thrust lag the thrust follows its quasi-steady value with the same first-order time constant τ (inflow and coning);
  loads      thrust along the tilted disc normal applied at the hub, the hub spring moment K_hub × tilt (hinge offset or
             flap spring, (N/2) I_β Ω² (ν² − 1)), the torque reaction of each rotor (κ-weighted induced plus profile power,
             with the layout's interference factor so that it matches the rotor head's hover torque).
Anti-torque and yaw: single rotor — a tail rotor of the rotor head's radius, arm and speed, the same blade-element and
momentum model (its blade area found from the hover tail thrust and pitch), driven by the pedal (tail-rotor collective);
coaxial — differential collective between the two rotors; tandem — differential lateral cyclic (pitch: differential
collective). Flybar (Bell–Hiller): a bar following the shaft with τ_f = 16/(γ_f Ω) adds k_h × its tilt to the cyclic.
Servos: first-order lag of the servo bandwidth with a blade-pitch rate limit, positions held in the collective, cyclic
and pedal ranges. Body drag ½ρC_DA |v_rel| v_rel on the air velocity, wind (north, east, down) from the signals.

Integration: the rotor and servo lags are integrated exactly over each sub-step (exponential update, stiff time
constants of a small rotor are no problem), the rigid body by fourth-order Runge–Kutta with the rotor states held.

Not modelled (design-level simplifications): rotor-speed dynamics (governed rotor), dynamic inflow modes beyond the
first-order lag, the gyroscopic cross-coupling of flapping with body rates (p/Ω terms), the lateral flapping from coning
in forward flight, rotor–fuselage and rotor–rotor aerodynamic interaction (the coaxial lower rotor sees only the induced-
power factor), the tail rotor's height (no roll moment) and its torque, fuselage and empennage aerodynamics beyond the
drag area, vortex-ring state in steep descent (momentum theory is extended through it), ground effect, engine failure.

Linear hover model (`linearise`): central-difference Jacobian of the same equations at the trim, in states
[north, east, down, v_north, v_east, v_down, φ, θ, ψ, p, q, r, rotor states, servo positions]; the rotor states are
residualised (quasi-steady, Padfield ch. 4) for the controller design.

Controllers
-----------
PID cascade (`HelicopterPID`): position (P) → velocity (PI) → attitude (P) → body rate (PID) → cyclic and pedal; altitude
(PID) → collective. The outputs are on-axis control equivalents decoupled by the inverse of the quasi-steady control
matrix (collective, longitudinal, lateral, pedal → heave, pitch, roll, yaw accelerations), so the residual
cross-coupling of the swashplate phase and the collective–yaw torque coupling are mixed out at trim; trim controls and
attitudes are fed forward. Gains from bandwidths: rate K_P = ω_r/L_δ, K_I = K_P max(−L_p, ω_r/6) (the PI zero on the rotor's rate-damping pole,
so a stiff hub does not leave a slow rate mode); attitude ω_a; velocity
K_P = ω_v, K_I = ω_v²/4; position ω_p; altitude ω_z², 2ζω_z + Z_w, ω_z³/10 divided by Z_θ₀ — or given by hand.
LQR (`HelicopterLQR`): full-state feedback on the reduced hover model (rigid body and servo positions, integral action on
position and heading), Bryson weights Q_ii = 1/x_max², R_jj = 1/u_max² (A. E. Bryson and Y.-C. Ho, Applied Optimal
Control, 1975) with one knob, or Q, R and K given entry by entry.
Loop analysis (`analyse_loops`): the loop broken at each control input with the others closed, one control step of delay,
on the full linear model (rotor and servo lags included): crossover, phase and gain margins, Bode points; closed-loop poles.
"""
import math

import numpy as np

from . import helicopter
from .drone_dynamics import _quat_from_euler, euler

G = 9.80665
AXES = ('collective', 'longitudinal', 'lateral', 'pedal')
VIRTUAL = ('heave', 'roll', 'pitch', 'yaw')
VIRTUAL_INPUT = (0, 2, 1, 3)            # heave ← collective, roll ← lateral, pitch ← longitudinal, yaw ← pedal
RIGID = ('north', 'east', 'down', 'v_north', 'v_east', 'v_down', 'roll', 'pitch', 'yaw', 'p', 'q', 'r')
LQR_STATES = ('x', 'y', 'z', 'u', 'v', 'w', 'roll', 'pitch', 'yaw', 'p', 'q', 'r', 'collective', 'longitudinal', 'lateral',
              'pedal', 'int_x', 'int_y', 'int_z', 'int_yaw')
LQR_UNITS = ('m', 'm', 'm', 'm/s', 'm/s', 'm/s', 'rad', 'rad', 'rad', 'rad/s', 'rad/s', 'rad/s', 'rad', 'rad', 'rad', 'rad',
             'm·s', 'm·s', 'm·s', 'rad·s')
PEDAL_RANGE_DEG = {'single': (-10.0, 30.0), 'coaxial': (-4.0, 4.0), 'tandem': None}   # tandem: ± the cyclic range
# gains of the PID cascade: key, label, unit, display scale (internal SI radians × scale)
PID_GAINS = [
    ('roll_rate_kp', 'Roll rate K_P', '°/(°/s)', 1.0), ('roll_rate_ki', 'Roll rate K_I', '°/°', 1.0), ('roll_rate_kd', 'Roll rate K_D', '°/(°/s²)', 1.0),
    ('pitch_rate_kp', 'Pitch rate K_P', '°/(°/s)', 1.0), ('pitch_rate_ki', 'Pitch rate K_I', '°/°', 1.0), ('pitch_rate_kd', 'Pitch rate K_D', '°/(°/s²)', 1.0),
    ('yaw_rate_kp', 'Yaw rate K_P', '°/(°/s)', 1.0), ('yaw_rate_ki', 'Yaw rate K_I', '°/°', 1.0), ('yaw_rate_kd', 'Yaw rate K_D', '°/(°/s²)', 1.0),
    ('angle_kp', 'Attitude K_P', '1/s', 1.0), ('velocity_kp', 'Velocity K_P', '1/s', 1.0), ('velocity_ki', 'Velocity K_I', '1/s²', 1.0),
    ('position_kp', 'Position K_P', '1/s', 1.0),
    ('altitude_kp', 'Altitude K_P', '°/m', 180 / math.pi), ('altitude_kd', 'Altitude K_D', '°/(m/s)', 180 / math.pi),
    ('altitude_ki', 'Altitude K_I', '°/(m·s)', 180 / math.pi),
]
GOALS = {'rate_bandwidth_hz': 2.0, 'attitude_bandwidth_hz': 0.7, 'velocity_bandwidth_hz': 0.3, 'position_bandwidth_hz': 0.1,
         'altitude_bandwidth_hz': 0.4, 'yaw_rate_bandwidth_hz': 2.0, 'damping_ratio': 0.8, 'rate_kd_fraction': 0.0}
LQR = {'tuning': 'weights', 'goal_tuning': 0.5, 'position_error_m': 0.5, 'velocity_m_s': 1.5, 'tilt_deg': 10.0,
       'yaw_error_deg': 10.0, 'rate_deg_s': 60.0, 'collective_deg': 2.0, 'cyclic_deg': 2.0, 'pedal_deg': 4.0,
       'integral_time_s': 3.0, 'advanced': {'Q': None, 'R': None, 'K': None}}
CONTROL = {'architecture': 'pid', 'gains': 'bandwidth', 'goals': dict(GOALS), 'manual': {}, 'lqr': {**LQR, 'advanced': dict(LQR['advanced'])},
           'servo_rate_deg_s': 200.0, 'pedal_min_deg': None, 'pedal_max_deg': None, 'max_tilt_deg': 25.0, 'max_rate_deg_s': 180.0,
           'max_speed_m_s': 8.0, 'max_position_error_m': 2.0}


class HelicopterDynamicsError(ValueError):
    pass


def _rot(w, x, y, z):
    """Body-to-NED rotation matrix of a unit quaternion."""
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


# ------------------------------------------------------------------ model

def build_model(rotor, head, analysis, mass_kg, inertia_kg_m2, drag_area_m2, layout, density_kg_m3=1.225, control=None):
    """Plant constants from one main rotor's blade (radius_m, blades, stations), the rotor-head settings and their
    analysis (``helicopter.analyse``), the vehicle mass, inertia and drag area."""
    h = helicopter.settings(head)
    if h['control'] != 'collective_cyclic':
        raise HelicopterDynamicsError('Flight control needs collective and cyclic pitch: set the rotor head control to collective and cyclic')
    c_ = {**CONTROL, **(control or {})}
    v, geo = analysis['values'], analysis['geometry']
    rho = float(density_kg_m3)
    a, cd0 = float(h['lift_slope_per_rad']), float(h['profile_drag'])
    stations = sorted(rotor['stations'], key=lambda s: s['radius_m'])
    R, N = float(rotor['radius_m']), int(rotor['blades'])
    r = np.array([s['radius_m'] for s in stations], float)
    c = np.array([s['chord_m'] for s in stations], float)
    twist = np.radians([s['twist_deg'] for s in stations])
    twist = twist - np.interp(0.75 * R, r, twist)
    Om = v['rotor_rpm'] * math.pi / 30
    A = math.pi * R**2
    q = 0.5 * rho * a * N * Om**2
    k1, k2, k3 = (float(np.trapezoid(c * r**p, r)) for p in (1, 2, 3))
    tw = float(np.trapezoid(c * twist * r**2, r))
    P0 = 0.5 * rho * N * Om**3 * cd0 * k3
    T0 = v['thrust_per_rotor_n']
    vi0 = math.sqrt(T0 / (2 * rho * A))
    interference = max((v['main_rotor_torque_nm'] * Om - P0) / (helicopter.KAPPA * T0 * vi0), 1.0)
    lag = math.radians(v['flap_phase_lag_deg'])
    eps = math.radians(v['cross_coupling_deg'])
    tau = float(v['flap_time_constant_s'] or 0.05)
    base = {'R': R, 'Om': Om, 'OmR': Om * R, 'two': 2 * rho * A, 'qk2': q * k2, 'qtw': q * tw, 'k1p': q * k1 / Om, 'P0': P0,
            'kap': helicopter.KAPPA * interference, 'Kh': float(v['hub_stiffness_nm_per_rad']), 'g': float(v['flapping_per_cyclic']),
            'ce': math.cos(eps), 'se': math.sin(eps), 'tau': tau,
            'dmu': 2 * (4 / 3 * math.radians(v['blade_pitch_hover_deg']) - v['inflow_ratio']) * math.sin(lag)}
    mast = float(v['mast_height_m'])
    if layout == 'single':
        rotors = [{**base, 'x': 0.0, 'y': 0.0, 'z': -mast, 's': 1.0}]
    elif layout == 'coaxial':
        spacing = float(geo.get('coaxial_spacing_m') or 0.2 * R)
        rotors = [{**base, 'x': 0.0, 'y': 0.0, 'z': -mast, 's': 1.0}, {**base, 'x': 0.0, 'y': 0.0, 'z': -mast + spacing, 's': -1.0}]
    elif layout == 'tandem':
        d = float(geo.get('tandem_separation_m') or 1.7 * R)
        rotors = [{**base, 'x': d / 2, 'y': 0.0, 'z': -mast, 's': 1.0}, {**base, 'x': -d / 2, 'y': 0.0, 'z': -mast, 's': -1.0}]
    else:
        raise HelicopterDynamicsError('layout must be single, coaxial or tandem')
    tail = None
    if layout == 'single':
        t = analysis['tail']
        Rt, arm, Omt, Tt0 = float(t['radius_m']), float(t['arm_m']), t['rpm'] * math.pi / 30, float(t['thrust_n'])
        rt = np.linspace(0.2 * Rt, Rt, 9)           # the stations of the rotor head's tail rotor
        k1u, k2u = float(np.trapezoid(rt, rt)), float(np.trapezoid(rt**2, rt))
        At = math.pi * Rt**2
        theta_t = math.radians(t['pitch_deg'])
        blade_area = Tt0 / (0.5 * rho * a * Omt**2 * (theta_t * k2u - math.sqrt(Tt0 / (2 * rho * At)) / Omt * k1u))   # N × chord
        qt = 0.5 * rho * a * Omt**2 * blade_area
        tail = {'x': -arm, 'z': 0.0, 's': 1.0, 'Om': Omt, 'two': 2 * rho * At, 'qk2': qt * k2u, 'qtw': 0.0, 'k1p': qt * k1u / Omt,
                'tau': tau * Om / Omt, 'pitch_hover': theta_t, 'arm': arm}
    flybar = None
    if analysis.get('flybar'):
        flybar = {'tau': float(analysis['flybar']['time_constant_s']), 'k': float(h['flybar']['hiller_ratio'])}
    cyc = math.radians(float(h['cyclic_max_deg']))
    pedal = PEDAL_RANGE_DEG[layout]
    pmin = c_.get('pedal_min_deg')
    pmax = c_.get('pedal_max_deg')
    pmin = math.radians(pmin if pmin is not None else (pedal[0] if pedal else -math.degrees(cyc)))
    pmax = math.radians(pmax if pmax is not None else (pedal[1] if pedal else math.degrees(cyc)))
    if not pmax > pmin:
        raise HelicopterDynamicsError('The pedal range needs its maximum above its minimum')
    servo_hz = float(v['servo_bandwidth_hz'])
    rate = float(c_.get('servo_rate_deg_s') or 200.0)
    if not 1 <= rate <= 5000:
        raise HelicopterDynamicsError('The servo rate limit must be in 1–5000 °/s')
    J = [float(x) for x in inertia_kg_m2]
    if min(J) <= 0:
        raise HelicopterDynamicsError('The inertia must be positive')
    return {'layout': layout, 'mass': float(mass_kg), 'J': J, 'drag': 0.5 * rho * float(drag_area_m2 or 0.0), 'rho': rho,
            'rotors': rotors, 'tail': tail, 'flybar': flybar, 'tau_servo': 1 / (2 * math.pi * servo_hz), 'servo_hz': servo_hz,
            'rate': math.radians(rate), 'collective': (math.radians(float(h['collective_min_deg'])), math.radians(float(h['collective_max_deg']))),
            'cyclic': cyc, 'pedal': (pmin, pmax), 'collective_hover': math.radians(v['blade_pitch_hover_deg']),
            'pedal_hover': tail['pitch_hover'] if tail else 0.0}


def _thrust(rot, theta, vc):
    """Thrust of a disc at a blade pitch (75 % R) and an axial speed through it (positive: climbing), blade element and
    momentum solved together (closed form for the induced velocity)."""
    two, k = rot['two'], rot['k1p']
    D = rot['qk2'] * theta + rot['qtw'] - k * vc
    if D >= 0:
        B = two * vc + k
        vi = (-B + math.sqrt(max(B * B + 4 * two * D, 0.0))) / (2 * two)
        return D - k * vi
    B = -two * vc + k
    vi = (-B + math.sqrt(max(B * B - 4 * two * D, 0.0))) / (2 * two)
    return D + k * vi


class Helicopter:
    """The equations of the plant; states: body (13: position NED, body velocity, quaternion, body rates), rotor states
    (thrust and tip-path tilt a₁, b₁ per main rotor, tail thrust, flybar tilt) and the four servo positions."""

    def __init__(self, m):
        self.m = m
        self.layout = m['layout']
        self.rotors = m['rotors']
        self.tail = m['tail']
        self.flybar = m['flybar']
        self.nr = 3 * len(self.rotors) + (1 if self.tail else 0) + (2 if self.flybar else 0)
        taus = []
        for rot in self.rotors:
            taus += [rot['tau']] * 3
        if self.tail:
            taus.append(self.tail['tau'])
        if self.flybar:
            taus += [self.flybar['tau']] * 2
        self.taus = np.array(taus)
        self.names = [f'{k}_{i + 1}' for i in range(len(self.rotors)) for k in ('thrust', 'flap_lon', 'flap_lat')] + \
            (['tail_thrust'] if self.tail else []) + (['flybar_lon', 'flybar_lat'] if self.flybar else [])

    def clip(self, u):
        """Servo commands held in their ranges: collective, cyclic (disc of the cyclic range), pedal."""
        m = self.m
        c = min(max(u[0], m['collective'][0]), m['collective'][1])
        lon, lat = u[1], u[2]
        mag = math.hypot(lon, lat)
        if mag > m['cyclic']:
            lon, lat = lon * m['cyclic'] / mag, lat * m['cyclic'] / mag
        ped = min(max(u[3], m['pedal'][0]), m['pedal'][1])
        return [c, lon, lat, ped]

    def blade(self, act, clip=True):
        """Blade pitch of each main rotor (collective, longitudinal, lateral cyclic) and the tail pitch from the servos."""
        c, lon, lat, ped = act
        lo, hi = self.m['collective']
        if self.layout == 'single':
            rot = [(c, lon, lat)]
        elif self.layout == 'coaxial':
            rot = [(c + ped, lon, lat), (c - ped, lon, lat)]
        else:   # tandem: pitch by differential collective, yaw by differential lateral cyclic
            rot = [(c + lon, 0.0, lat + ped), (c - lon, 0.0, lat - ped)]
        if not clip:     # the trim search looks outside the ranges, and reports it
            lo, hi = -math.inf, math.inf
        return [(min(max(t, lo), hi), a, b) for t, a, b in rot], (ped if self.tail else None)

    def _relative(self, xb, wind):
        w0, w1, w2, w3 = xb[6:10]
        Rm = _rot(w0, w1, w2, w3)
        wn, we, wd = wind
        return Rm, (xb[3] - (Rm[0][0] * wn + Rm[1][0] * we + Rm[2][0] * wd),
                    xb[4] - (Rm[0][1] * wn + Rm[1][1] * we + Rm[2][1] * wd),
                    xb[5] - (Rm[0][2] * wn + Rm[1][2] * we + Rm[2][2] * wd))

    def targets(self, xb, xr, act, wind=(0.0, 0.0, 0.0), clip=True):
        """Quasi-steady values the rotor states follow (with their time constants)."""
        _, (ur, vr, wr) = self._relative(xb, wind)
        p, q, r = xb[10], xb[11], xb[12]
        blades, tail_pitch = self.blade(act, clip)
        out = []
        fl = fa = 0.0
        if self.flybar:
            k = self.flybar['k']
            fl, fa = k * xr[-2], k * xr[-1]
        for rot, (theta, lon, lat) in zip(self.rotors, blades):
            x, y, z, s = rot['x'], rot['y'], rot['z'], rot['s']
            uh, vh, wh = ur + q * z - r * y, vr + r * x - p * z, wr + p * y - q * x
            cl, ct = lon + fl, lat + fa
            g = rot['g']
            out.append(_thrust(rot, theta, -wh))
            out.append(g * (rot['ce'] * cl - s * rot['se'] * ct) + rot['dmu'] * uh / rot['OmR'] - rot['tau'] * q)
            out.append(g * (s * rot['se'] * cl + rot['ce'] * ct) - rot['dmu'] * vh / rot['OmR'] - rot['tau'] * p)
        if self.tail:
            t = self.tail
            out.append(_thrust(t, tail_pitch, t['s'] * (vr + r * t['x'] - p * t['z'])))
        if self.flybar:
            out += [-self.flybar['tau'] * q, -self.flybar['tau'] * p]
        return np.array(out)

    def body(self, xb, xr, wind=(0.0, 0.0, 0.0)):
        """Derivative of the 13 body states with the rotor states held."""
        m = self.m
        Rm, (ur, vr, wr) = self._relative(xb, wind)
        u, v, w = xb[3], xb[4], xb[5]
        w0, w1, w2, w3 = xb[6:10]
        p, q, r = xb[10], xb[11], xb[12]
        Fx = Fy = Fz = Mx = My = Mz = 0.0
        for i, rot in enumerate(self.rotors):
            T, a, b = xr[3 * i], xr[3 * i + 1], xr[3 * i + 2]
            x, y, z, s = rot['x'], rot['y'], rot['z'], rot['s']
            vc = -(wr + p * y - q * x)
            sa, sb, ca, cb = math.sin(a), math.sin(b), math.cos(a), math.cos(b)
            fx, fy, fz = -T * sa, T * sb, -T * ca * cb
            vi = -vc / 2 + math.sqrt(vc * vc / 4 + abs(T) / rot['two'])
            Q = (rot['kap'] * T * (vi + vc) + rot['P0']) / rot['Om']
            Fx += fx
            Fy += fy
            Fz += fz
            Mx += y * fz - z * fy + rot['Kh'] * b
            My += z * fx - x * fz + rot['Kh'] * a
            Mz += x * fy - y * fx + s * Q
        if self.tail:
            t = self.tail
            fy = t['s'] * xr[3 * len(self.rotors)]
            Fy += fy
            Mx += -t['z'] * fy
            Mz += t['x'] * fy
        if m['drag']:
            k = m['drag'] * math.sqrt(ur * ur + vr * vr + wr * wr)
            Fx, Fy, Fz = Fx - k * ur, Fy - k * vr, Fz - k * wr
        mass = m['mass']
        Jx, Jy, Jz = m['J']
        du = Fx / mass + Rm[2][0] * G - (q * w - r * v)
        dv = Fy / mass + Rm[2][1] * G - (r * u - p * w)
        dw = Fz / mass + Rm[2][2] * G - (p * v - q * u)
        dp = (Mx - q * r * (Jz - Jy)) / Jx
        dq = (My - r * p * (Jx - Jz)) / Jy
        dr = (Mz - p * q * (Jy - Jx)) / Jz
        return np.array([Rm[0][0] * u + Rm[0][1] * v + Rm[0][2] * w, Rm[1][0] * u + Rm[1][1] * v + Rm[1][2] * w,
                         Rm[2][0] * u + Rm[2][1] * v + Rm[2][2] * w, du, dv, dw,
                         0.5 * (-w1 * p - w2 * q - w3 * r), 0.5 * (w0 * p + w2 * r - w3 * q), 0.5 * (w0 * q - w1 * r + w3 * p),
                         0.5 * (w0 * r + w1 * q - w2 * p), dp, dq, dr])


# ------------------------------------------------------------------ trim and linear model

def _hover_body(roll, pitch, yaw=0.0):
    return np.concatenate([np.zeros(6), _quat_from_euler(roll, pitch, yaw), np.zeros(3)])


def trim(m):
    """Hover: servo positions and the roll and pitch attitude that zero every acceleration."""
    from scipy.optimize import fsolve
    plant = Helicopter(m)

    def residual(z):
        xb = _hover_body(z[4], z[5])
        xr = plant.targets(xb, np.zeros(plant.nr), z[:4], clip=False)
        d = plant.body(xb, xr)
        return np.concatenate([d[3:6], d[10:13]])
    z0 = np.array([m['collective_hover'], 0.0, 0.0, m['pedal_hover'], 0.0, 0.0])
    z, info, ok, msg = fsolve(residual, z0, full_output=True, xtol=1e-12)
    error = float(np.abs(residual(z)).max())
    if ok != 1 and error > 1e-6:
        raise HelicopterDynamicsError(f'No hover trim found ({msg.strip()})')
    clipped = plant.clip(z[:4])
    if any(abs(a - b) > 1e-9 for a, b in zip(clipped, z[:4])):
        names = [n for n, a, b in zip(('collective', 'cyclic', 'cyclic', 'pedal'), clipped, z[:4]) if abs(a - b) > 1e-9]
        raise HelicopterDynamicsError(f'Hover needs the {names[0]} outside its range ({", ".join(f"{math.degrees(x):.2f}°" for x in z[:4])}): '
                                      'widen the range in the rotor head or the pedal limits')
    xb = _hover_body(z[4], z[5])
    xr = plant.targets(xb, np.zeros(plant.nr), z[:4])
    return {'u': z[:4].tolist(), 'roll': float(z[4]), 'pitch': float(z[5]), 'rotor_states': xr.tolist(), 'residual': error}


def _euler_form(plant):
    """f(x, u) on the linearisation states [N, E, D, vN, vE, vD, φ, θ, ψ, p, q, r, rotor states, servos]."""
    nr = plant.nr
    tau_s = plant.m['tau_servo']

    def f(x, u):
        ph, th, ps = x[6:9]
        quat = _quat_from_euler(ph, th, ps)
        Rm = np.array(_rot(*quat))
        vb = Rm.T @ x[3:6]
        xb = np.concatenate([x[0:3], vb, quat, x[9:12]])
        xr, act = x[12:12 + nr], x[12 + nr:]
        db = plant.body(xb, xr)
        w = x[9:12]
        dv = Rm @ (db[3:6] + np.cross(w, vb))
        p, q, r = w
        t = math.tan(th)
        rates = [p + (q * math.sin(ph) + r * math.cos(ph)) * t, q * math.cos(ph) - r * math.sin(ph),
                 (q * math.sin(ph) + r * math.cos(ph)) / math.cos(th)]
        dr = (plant.targets(xb, xr, act) - xr) / plant.taus
        return np.concatenate([x[3:6], dv, rates, db[10:13], dr, (np.asarray(u) - act) / tau_s])
    return f


def linearise(m, t=None):
    """A, B of the full model at the hover trim (central differences), the state names and the trim."""
    plant = Helicopter(m)
    t = t or trim(m)
    f = _euler_form(plant)
    x0 = np.concatenate([np.zeros(6), [t['roll'], t['pitch'], 0.0], np.zeros(3), t['rotor_states'], t['u']])
    u0 = np.asarray(t['u'], float)
    n = x0.size
    A, B = np.zeros((n, n)), np.zeros((n, 4))
    for j in range(n):
        h = 1e-6 * max(1.0, abs(x0[j]))
        e = np.zeros(n)
        e[j] = h
        A[:, j] = (f(x0 + e, u0) - f(x0 - e, u0)) / (2 * h)
    for j in range(4):
        e = np.zeros(4)
        e[j] = 1e-6
        B[:, j] = (f(x0, u0 + e) - f(x0, u0 - e)) / 2e-6
    names = list(RIGID) + plant.names + list(AXES)
    return {'A': A, 'B': B, 'names': names, 'trim': t, 'nr': plant.nr}


def reduce(lin, keep):
    """Residualise every state not in ``keep`` (quasi-steady): A_r = A₁₁ − A₁₂ A₂₂⁻¹ A₂₁, B_r = B₁ − A₁₂ A₂₂⁻¹ B₂."""
    A, B = lin['A'], lin['B']
    n = A.shape[0]
    fast = [i for i in range(n) if i not in keep]
    if not fast:
        return A[np.ix_(keep, keep)], B[keep]
    X = np.linalg.solve(A[np.ix_(fast, fast)], np.hstack([A[np.ix_(fast, keep)], B[fast]]))
    Ar = A[np.ix_(keep, keep)] - A[np.ix_(keep, fast)] @ X[:, :len(keep)]
    Br = B[keep] - A[np.ix_(keep, fast)] @ X[:, len(keep):]
    return Ar, Br


def derivatives(lin):
    """Quasi-steady stability and control derivatives (rotor and servos residualised) in the NED/body-rate states."""
    Ar, Br = reduce(lin, list(range(12)))
    rows = (5, 9, 10, 11)                        # v_down, p, q, r
    M = Br[np.ix_(rows, VIRTUAL_INPUT)]          # heave, roll, pitch, yaw ← collective, lateral, longitudinal, pedal
    return {'A': Ar, 'B': Br, 'M': M, 'Zw': float(Ar[5, 5]), 'Lp': float(Ar[9, 9]), 'Mq': float(Ar[10, 10]), 'Nr': float(Ar[11, 11]),
            'Mu': float(Ar[10, 3]), 'Lv': float(Ar[9, 4])}


# ------------------------------------------------------------------ PID cascade

def pid_gains(der, goals=None):
    """Gains from bandwidths (Hz), the damping ratio of the altitude loop and the quasi-steady derivatives; also the
    decoupling matrix from on-axis control equivalents to servo commands."""
    g = {**GOALS, **(goals or {})}
    for key, value in g.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value < 0 or (value == 0 and key != 'rate_kd_fraction'):
            raise HelicopterDynamicsError(f'{key} must be a positive number')
    two_pi = 2 * math.pi
    wr, wa, wv, wp, wz, wy = (two_pi * float(g[k]) for k in ('rate_bandwidth_hz', 'attitude_bandwidth_hz', 'velocity_bandwidth_hz',
                                                               'position_bandwidth_hz', 'altitude_bandwidth_hz', 'yaw_rate_bandwidth_hz'))
    if not (wr > 2 * wa and wa > 2 * wv and wv > 1.5 * wp):
        raise HelicopterDynamicsError('Each loop must be at least twice as fast as the one around it (rate > 2 × attitude > 4 × velocity)')
    M = der['M']
    d = np.diag(M)
    if np.any(np.abs(d) < 1e-9 * max(1.0, np.abs(M).max())):
        raise HelicopterDynamicsError('A control has no effect on its axis at hover: check the rotor head (cyclic, tail rotor)')
    try:
        decouple = np.linalg.solve(M, np.diag(d))   # virtual (on-axis equivalents) → (collective, lateral, longitudinal, pedal)
    except np.linalg.LinAlgError as exc:
        raise HelicopterDynamicsError('The controls are not independent at hover') from exc
    out = {}
    kd_fraction = float(g['rate_kd_fraction'])
    for axis, w, damping, k in (('roll', wr, der['Lp'], 1), ('pitch', wr, der['Mq'], 2), ('yaw', wy, der['Nr'], 3)):
        # PI zero on the rotor's damping pole (at least ω/6): the rate loop is ω/s around the crossover, also with a stiff hub
        kp = w / d[k]
        out[f'{axis}_rate_kp'] = kp
        out[f'{axis}_rate_ki'] = kp * max(-damping, w / 6)
        out[f'{axis}_rate_kd'] = kd_fraction * kp / w
    zeta = float(g['damping_ratio'])
    z_up = -d[0]                                   # upward acceleration per rad of collective
    out.update({'angle_kp': wa, 'velocity_kp': wv, 'velocity_ki': wv**2 / 4, 'position_kp': wp,
                'altitude_kp': wz**2 / z_up, 'altitude_kd': max(2 * zeta * wz + der['Zw'], 0.2 * wz) / z_up, 'altitude_ki': wz**3 / 10 / z_up})
    return out, decouple, g


class _Measured:
    """The plant signals a controller reads."""
    def __init__(self, s):
        self.roll, self.pitch, self.yaw = (math.radians(s.get(k, 0.0)) for k in ('roll', 'pitch', 'yaw'))
        self.rates = np.radians([s.get(k, 0.0) for k in ('roll_rate', 'pitch_rate', 'yaw_rate')])
        self.pos = np.array([s.get('north', 0.0), s.get('east', 0.0)])
        self.vel = np.array([s.get('velocity_north', 0.0), s.get('velocity_east', 0.0)])
        self.ref = np.array([s.get('north_ref', 0.0), s.get('east_ref', 0.0)])
        self.vff = np.array([s.get('velocity_north_ref', 0.0), s.get('velocity_east_ref', 0.0)])
        self.altitude, self.climb = s.get('altitude', 0.0), s.get('climb_rate', 0.0)
        self.altitude_ref = s.get('altitude_ref', self.altitude)
        self.climb_ref = s.get('climb_rate_ref', 0.0)
        self.yaw_error = (self.yaw - math.radians(s.get('yaw_ref', 0.0)) + math.pi) % (2 * math.pi) - math.pi
        self.servos = np.radians([s.get(k, 0.0) for k in AXES])


def _write(signals, u):
    for name, value in zip(AXES, u):
        signals[f'{name}_cmd'] = math.degrees(float(value))


class HelicopterPID:
    def __init__(self, gains, decouple, t, limits, dt):
        self.g = gains
        self.D = np.asarray(decouple, float)
        self.u0 = np.asarray(t['u'], float)
        self.roll0, self.pitch0 = t['roll'], t['pitch']
        self.max_tilt = math.radians(limits.get('max_tilt_deg', 25.0))
        self.max_rate = math.radians(limits.get('max_rate_deg_s', 180.0))
        self.max_speed = float(limits.get('max_speed_m_s', 8.0))
        self.tau_d = 2 * dt
        self.i_vel, self.i_alt, self.i_rate, self.d_rate = np.zeros(2), 0.0, np.zeros(3), np.zeros(3)
        self.kp = np.array([gains['roll_rate_kp'], gains['pitch_rate_kp'], gains['yaw_rate_kp']])
        self.ki = np.array([gains['roll_rate_ki'], gains['pitch_rate_ki'], gains['yaw_rate_ki']])
        self.kd = np.array([gains['roll_rate_kd'], gains['pitch_rate_kd'], gains['yaw_rate_kd']])

    def step(self, t, signals, dt):
        g, s = self.g, _Measured(signals)
        v_cmd = g['position_kp'] * (s.ref - s.pos) + s.vff
        speed = np.linalg.norm(v_cmd)
        if speed > self.max_speed:
            v_cmd *= self.max_speed / speed
        e_v = v_cmd - s.vel
        self.i_vel = np.clip(self.i_vel + e_v * dt, -5.0, 5.0)
        acc = g['velocity_kp'] * e_v + g['velocity_ki'] * self.i_vel
        cy, sy = math.cos(s.yaw), math.sin(s.yaw)
        fwd, right = acc[0] * cy + acc[1] * sy, -acc[0] * sy + acc[1] * cy
        pitch_ref = min(max(self.pitch0 - math.atan2(fwd, G), -self.max_tilt), self.max_tilt)
        roll_ref = min(max(self.roll0 + math.atan2(right * math.cos(pitch_ref), G), -self.max_tilt), self.max_tilt)
        e_z = s.altitude_ref - s.altitude
        self.i_alt = min(max(self.i_alt + e_z * dt, -5.0), 5.0)
        heave = g['altitude_kp'] * e_z + g['altitude_kd'] * (s.climb_ref - s.climb) + g['altitude_ki'] * self.i_alt
        rate_ref = np.clip(g['angle_kp'] * np.array([roll_ref - s.roll, pitch_ref - s.pitch, -s.yaw_error]), -self.max_rate, self.max_rate)
        e_r = rate_ref - s.rates
        self.i_rate = np.clip(self.i_rate + e_r * dt, -0.5, 0.5)
        derivative = (e_r - self.d_rate) / self.tau_d
        self.d_rate = self.d_rate + (e_r - self.d_rate) * (1 - math.exp(-dt / self.tau_d))
        rpy = self.kp * e_r + self.ki * self.i_rate + self.kd * derivative
        mixed = self.D @ np.array([heave, rpy[0], rpy[1], rpy[2]])      # collective, lateral, longitudinal, pedal
        _write(signals, self.u0 + np.array([mixed[0], mixed[2], mixed[1], mixed[3]]))

    @staticmethod
    def linear(gains, decouple, n, nr, dt):
        """The cascade without limits as a linear system on the plant's linear states: ẋc = Ac xc + Bc x, u = Cc xc + Dc x."""
        g = gains
        D = np.asarray(decouple, float)
        kp = np.array([g['roll_rate_kp'], g['pitch_rate_kp'], g['yaw_rate_kp']])
        ki = np.array([g['roll_rate_ki'], g['pitch_rate_ki'], g['yaw_rate_ki']])
        kd = np.array([g['roll_rate_kd'], g['pitch_rate_kd'], g['yaw_rate_kd']])
        tau_d = 2 * dt

        def f(x, xc):   # xc: ∫v_N, ∫v_E, ∫z, ∫e_p, ∫e_q, ∫e_r, filtered e_p, e_q, e_r
            e_v = -g['position_kp'] * x[0:2] - x[3:5]
            acc = g['velocity_kp'] * e_v + g['velocity_ki'] * xc[0:2]
            rate_ref = g['angle_kp'] * np.array([acc[1] / G - x[6], -acc[0] / G - x[7], -x[8]])
            e_r = rate_ref - x[9:12]
            e_z = x[2]                                   # altitude error = −(−down)
            heave = g['altitude_kp'] * e_z + g['altitude_kd'] * x[5] + g['altitude_ki'] * xc[2]
            rpy = kp * e_r + ki * xc[3:6] + kd * (e_r - xc[6:9]) / tau_d
            mixed = D @ np.concatenate([[heave], rpy])
            return np.concatenate([e_v, [e_z], e_r, (e_r - xc[6:9]) / tau_d]), np.array([mixed[0], mixed[2], mixed[1], mixed[3]])
        return _probe(f, n, 9)


def _probe(f, n, nc):
    Ac, Cc = np.zeros((nc, nc)), np.zeros((4, nc))
    Bc, Dc = np.zeros((nc, n)), np.zeros((4, n))
    for j in range(nc):
        e = np.zeros(nc)
        e[j] = 1.0
        Ac[:, j], Cc[:, j] = f(np.zeros(n), e)
    for j in range(n):
        e = np.zeros(n)
        e[j] = 1.0
        Bc[:, j], Dc[:, j] = f(e, np.zeros(nc))
    return Ac, Bc, Cc, Dc


# ------------------------------------------------------------------ LQR

def lqr_model(lin):
    """The design model: rigid body and servo positions (rotor states residualised) with integrals of the north, east,
    down and heading errors: 20 states, the four servo commands as inputs."""
    n = lin['A'].shape[0]
    keep = list(range(12)) + list(range(n - 4, n))
    Ad, Bd = reduce(lin, keep)
    A = np.zeros((20, 20))
    A[:16, :16] = Ad
    for k, i in enumerate((0, 1, 2, 8)):
        A[16 + k, i] = 1.0
    B = np.vstack([Bd, np.zeros((4, 4))])
    return A, B


def lqr_weights(m, settings=None):
    """Bryson weights: Q_ii = 1/x_max², R_jj = 1/u_max²; in one-knob mode the knob scales the state maxima tenfold either way."""
    s = {**LQR, **(settings or {})}
    for key in ('position_error_m', 'velocity_m_s', 'tilt_deg', 'yaw_error_deg', 'rate_deg_s', 'collective_deg', 'cyclic_deg',
                'pedal_deg', 'integral_time_s'):
        value = s.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
            raise HelicopterDynamicsError(f'LQR {key} must be a positive number')
    knob = float(s.get('goal_tuning') if s.get('goal_tuning') is not None else 0.5)
    if not 0 <= knob <= 1:
        raise HelicopterDynamicsError('The LQR knob must be between 0 and 1')
    factor = 10 ** (1 - 2 * knob) if s.get('tuning') == 'goal' else 1.0
    pos, vel = s['position_error_m'] * factor, s['velocity_m_s'] * factor
    tilt, yaw, rate = (math.radians(s[k]) * factor for k in ('tilt_deg', 'yaw_error_deg', 'rate_deg_s'))
    coll, cyc, ped = (math.radians(s[k]) for k in ('collective_deg', 'cyclic_deg', 'pedal_deg'))
    ti = s['integral_time_s']
    state_max = [pos] * 3 + [vel] * 3 + [tilt, tilt, yaw] + [rate] * 3 + [coll, cyc, cyc, ped] + [pos * ti] * 3 + [yaw * ti]
    return np.diag(1 / np.square(state_max)), np.diag(1 / np.square([coll, cyc, cyc, ped])), factor


def lqr_gain(A, B, Q, R):
    from scipy.linalg import solve_continuous_are
    try:
        P = solve_continuous_are(A, B, Q, R)
    except (np.linalg.LinAlgError, ValueError) as exc:
        raise HelicopterDynamicsError(f'The Riccati equation has no stabilising solution ({exc}): weight the positions and the heading') from exc
    return np.linalg.solve(R, B.T @ P)


class HelicopterLQR:
    """u = u_trim − K x on the measured state: position, velocity (reference speed fed forward) and heading errors in the
    heading frame, attitude from the trim, body rates, servo positions from the trim, and the error integrals."""

    def __init__(self, K, t, limits):
        self.K = np.asarray(K, float)
        if self.K.shape != (4, 20):
            raise HelicopterDynamicsError('K must be a 4 × 20 matrix')
        self.u0 = np.asarray(t['u'], float)
        self.roll0, self.pitch0 = t['roll'], t['pitch']
        self.max_error = float(limits.get('max_position_error_m', 2.0))
        if self.max_error <= 0:
            raise HelicopterDynamicsError('max_position_error_m must be positive')
        self.integral = np.zeros(4)

    def step(self, t, signals, dt):
        s = _Measured(signals)
        c, sn = math.cos(s.yaw), math.sin(s.yaw)
        e = s.pos - s.ref
        ex, ey = c * e[0] + sn * e[1], -sn * e[0] + c * e[1]
        dv = s.vel - s.vff
        vx, vy = c * dv[0] + sn * dv[1], -sn * dv[0] + c * dv[1]
        ez = s.altitude_ref - s.altitude
        vz = -(s.climb - s.climb_ref)
        clipped = max(abs(ex), abs(ey), abs(ez)) > self.max_error
        ex, ey, ez = (min(max(x, -self.max_error), self.max_error) for x in (ex, ey, ez))
        if not clipped:
            self.integral = np.clip(self.integral + np.array([ex, ey, ez, s.yaw_error]) * dt, [-20, -20, -20, -2], [20, 20, 20, 2])
        x = np.concatenate([[ex, ey, ez, vx, vy, vz, s.roll - self.roll0, s.pitch - self.pitch0, s.yaw_error], s.rates,
                            s.servos - self.u0, self.integral])
        _write(signals, self.u0 - self.K @ x)

    @staticmethod
    def linear(K, n):
        K = np.asarray(K, float)

        def f(x, xc):
            xr = np.concatenate([x[0:12], x[n - 4:n], xc])
            return np.array([x[0], x[1], x[2], x[8]]), -K @ xr
        return _probe(f, n, 4)


# ------------------------------------------------------------------ loop analysis

def _poles(values):
    out = []
    for z in sorted(values, key=lambda z: (-z.real, abs(z.imag))):
        if z.imag < -1e-9:
            continue
        wn = abs(z)
        out.append({'real': float(z.real), 'imag': float(abs(z.imag)), 'frequency_hz': float(wn / (2 * math.pi)),
                    'damping_ratio': float(-z.real / wn) if wn > 1e-12 else 1.0})
    return out


def _margins(w, L):
    mag = np.abs(L)
    phase = np.unwrap(np.angle(L))
    out = {'crossover_hz': None, 'phase_margin_deg': None, 'gain_margin_db': None, 'phase_crossover_hz': None}
    cross = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if cross.size:
        pms = [((math.degrees(float(np.angle(L[k]))) + 180.0) % 360.0) for k in cross]     # 180° + ∠L
        pms = [p - 360.0 if p > 180.0 else p for p in pms]
        k = int(np.argmin(pms))
        out['crossover_hz'] = float(w[cross[k]] / (2 * math.pi))
        out['phase_margin_deg'] = float(pms[k])
        above = w > w[cross[k]]
    else:
        above = np.ones_like(w, bool)
    turn = np.where((np.sign(L.imag[:-1]) != np.sign(L.imag[1:])) & (L.real[:-1] < 0) & above[:-1])[0]
    if turn.size:
        k = int(turn[0])
        out['phase_crossover_hz'] = float(w[k] / (2 * math.pi))
        out['gain_margin_db'] = float(-20 * math.log10(max(mag[k], 1e-300)))
    out['bode'] = [{'frequency_hz': float(x / (2 * math.pi)), 'magnitude_db': float(20 * math.log10(max(a, 1e-300))),
                    'phase_deg': float(math.degrees(f))} for x, a, f in list(zip(w, mag, phase))[::3]]
    return out


def analyse_loops(A, B, Ac, Bc, Cc, Dc, delay):
    """Each input's loop broken with the others closed: L = −(controller command)/(input), with one step of delay; the
    closed-loop poles of the whole system (without the delay)."""
    n, nc = A.shape[0], Ac.shape[0]
    w = np.logspace(-2, 3.6, 360)
    eye = np.eye(n + nc)
    loops = {}
    for k, name in enumerate(AXES):
        o = [j for j in range(4) if j != k]
        Acl = np.block([[A + B[:, o] @ Dc[o], B[:, o] @ Cc[o]], [Bc, Ac]])
        Bw = np.concatenate([B[:, k], np.zeros(nc)])
        Cz = np.concatenate([Dc[k], Cc[k]])
        L = np.array([-(Cz @ np.linalg.solve(1j * x * eye - Acl, Bw)) * np.exp(-1j * x * delay) for x in w])
        loops[name] = _margins(w, L)
    closed = np.linalg.eigvals(np.block([[A + B @ Dc, B @ Cc], [Bc, Ac]]))
    table = _poles(closed)
    moving = [p for p in table if abs(complex(p['real'], p['imag'])) > 1e-6]
    return {'loops': loops, 'poles': table, 'stable': bool(np.all(closed.real < 1e-9)),
            'slowest_pole_real': float(max(closed.real)), 'damping_min': float(min(p['damping_ratio'] for p in moving)) if moving else None}


# ------------------------------------------------------------------ simulation

PLANT_SIGNALS = ('north', 'east', 'altitude', 'velocity_north', 'velocity_east', 'climb_rate', 'roll', 'pitch', 'yaw', 'roll_rate',
                 'pitch_rate', 'yaw_rate', 'thrust', 'collective', 'longitudinal', 'lateral', 'pedal', 'flap_lon', 'flap_lat',
                 'flapping', 'tail_thrust', 'mixer_saturated')


class HelicopterPlant:
    """The plant in the simulation: reads the servo commands ``<control>_cmd`` (degrees) and the wind, writes the state."""

    def __init__(self, m, t, altitude=10.0, yaw_deg=0.0, max_substep=0.002):
        self.plant = Helicopter(m)
        self.m = m
        self.xb = _hover_body(t['roll'], t['pitch'], math.radians(yaw_deg))
        self.xb[2] = -float(altitude)
        self.xr = np.array(t['rotor_states'], float)
        self.act = np.array(t['u'], float)
        self.max_substep = max_substep
        self.saturated = False

    def publish(self, signals):
        xb, xr, act = self.xb, self.xr, self.act
        roll, pitch, yaw = euler(xb[6:10])
        Rm = _rot(*xb[6:10])
        vn = [Rm[i][0] * xb[3] + Rm[i][1] * xb[4] + Rm[i][2] * xb[5] for i in range(3)]
        n = len(self.plant.rotors)
        flaps = [math.hypot(xr[3 * i + 1], xr[3 * i + 2]) for i in range(n)]
        values = {'north': xb[0], 'east': xb[1], 'altitude': -xb[2], 'velocity_north': vn[0], 'velocity_east': vn[1], 'climb_rate': -vn[2],
                  'roll': math.degrees(roll), 'pitch': math.degrees(pitch), 'yaw': math.degrees(yaw), 'roll_rate': math.degrees(xb[10]),
                  'pitch_rate': math.degrees(xb[11]), 'yaw_rate': math.degrees(xb[12]), 'thrust': float(sum(xr[3 * i] for i in range(n))),
                  'flap_lon': math.degrees(xr[1]), 'flap_lat': math.degrees(xr[2]), 'flapping': math.degrees(max(flaps)),
                  'tail_thrust': float(xr[3 * n]) if self.plant.tail else 0.0, 'mixer_saturated': float(self.saturated)}
        values.update({k: math.degrees(float(a)) for k, a in zip(AXES, act)})
        for key, value in values.items():
            signals[key] = float(value)
        for key in ('wind_north', 'wind_east', 'wind_down'):
            signals.setdefault(key, 0.0)
        for k, a in zip(AXES, act):
            signals.setdefault(f'{k}_cmd', math.degrees(float(a)))

    def step(self, t, signals, dt):
        P, m = self.plant, self.m
        raw = [math.radians(signals.get(f'{k}_cmd', 0.0)) for k in AXES]
        cmd = np.array(P.clip(raw))
        wind = (signals.get('wind_north', 0.0), signals.get('wind_east', 0.0), signals.get('wind_down', 0.0))
        substeps = max(1, int(math.ceil(dt / self.max_substep - 1e-9)))
        h = dt / substeps
        decay = np.exp(-h / P.taus)
        servo = 1 - math.exp(-h / m['tau_servo'])
        limit = m['rate'] * h
        rate_limited = False
        xb, xr, act = self.xb, self.xr, self.act
        for _ in range(substeps):
            change = (cmd - act) * servo
            if np.any(np.abs(change) > limit):
                rate_limited = True
            act = act + np.clip(change, -limit, limit)
            target = P.targets(xb, xr, act, wind)
            xr = target + (xr - target) * decay
            held = xr.tolist()
            k1 = P.body(xb, held, wind)
            k2 = P.body(xb + 0.5 * h * k1, held, wind)
            k3 = P.body(xb + 0.5 * h * k2, held, wind)
            k4 = P.body(xb + h * k3, held, wind)
            xb = xb + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            xb[6:10] /= math.sqrt(xb[6:10] @ xb[6:10])
            if xb[2] > 0:        # ground
                xb[2], xb[3:6] = 0.0, 0.0
        self.xb, self.xr, self.act = xb, xr, act
        self.saturated = rate_limited or any(abs(a - b) > 1e-12 for a, b in zip(raw, cmd))
        self.publish(signals)


def simulate(plant, controller, sources, duration, dt, record, cancelled=None):
    """Sources, controller, plant in this order at every step (as ``control.simulate``); the recorded signals."""
    steps = int(round(duration / dt))
    signals = {}
    plant.publish(signals)
    times, history = [], {k: [] for k in record}
    for k in range(steps + 1):
        if cancelled and k % 500 == 0 and cancelled():
            raise InterruptedError('Run cancelled')
        t = k * dt
        for source in sources:
            source.step(t, signals, dt)
        controller.step(t, signals, dt)
        plant.step(t, signals, dt)
        times.append(t)
        for name in record:
            history[name].append(signals.get(name, 0.0))
    return np.asarray(times), {k: np.asarray(v) for k, v in history.items()}
