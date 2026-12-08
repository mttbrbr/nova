"""Helicopter rotor head: hub type and hinges, blade pitch control, anti-torque, coaxial and tandem layouts, flybar.

A quick, closed-form level meant for design and for tuning the controller live; the aeroelastic level is MBDyn
(``nova.adapters.mbdyn``).

Rotor in hover: blade element with uniform inflow from momentum theory, the collective trimmed for the hover thrust
(W. Johnson, Rotorcraft Aeromechanics, Cambridge 2013, ch. 3 and 5; J. G. Leishman, Principles of Helicopter
Aerodynamics, 2nd ed., Cambridge 2006, ch. 2–3), induced power factor κ = 1.15.

Blade flapping: a rigid blade on a hinge at offset e with a spring K_β (articulated, hingeless and bearingless rotors as an
equivalent hinge), pitch–flap coupling δ₃ (Johnson ch. 9; G. D. Padfield, Helicopter Flight Dynamics, 2nd ed.,
Blackwell 2007, ch. 3):
  rotating flap frequency     ν_β² = 1 + e R S_β / I_β + K_β / (I_β Ω²)  (+ γ/8 · tan δ₃ with pitch–flap coupling)
  Lock number                 γ = 4 ρ a ∫ c (r − eR)³ dr / I_β
  quasi-steady hover response (ν² − 1) β₁c + (γ/8) β₁s = (γ_θ/8) θ₁c,  (ν² − 1) β₁s − (γ/8) β₁c = (γ_θ/8) θ₁s
  hub moment                  (N/2) I_β Ω² (ν² − 1) per radian of tip-path tilt, plus the thrust tilt T·h
  forward flight (e → 0)      a₁ = 2μ (4/3 θ₇₅ − λ) / (1 − μ²/2),  b₁ = (4/3) μ β₀ / (1 + μ²/2)   (Glauert, Johnson ch. 5)
A teetering hub is a two-bladed rotor on a central hinge: ν_β = 1 for the cyclic flapping, the coning fixed at the precone.

Lag: ν_ζ² = e_ζ R S_ζ / I_ζ + K_ζ / (I_ζ Ω²); ground resonance where the regressing lag mode Ω (1 − ν_ζ) meets the
body (landing-gear) frequency (R. P. Coleman and A. M. Feingold, NACA Report 1351, 1958): reported as the critical rotor
speeds; the stability itself (damping) needs the time-domain run in MBDyn.

Swashplate: blade pitch θ = θ₀ + θ₁c cos ψ + θ₁s sin ψ; servo i at azimuth ψᵢ moves h_i ∝ θ₀ + θ₁c cos(ψᵢ+φ) + θ₁s sin(ψᵢ+φ),
φ the control phase angle that cancels the flapping lag.

Tail rotor: thrust = main-rotor torque / tail arm, same blade-element and momentum model. Coaxial: the lower rotor in
the upper slipstream, induced-power factor 1.2808 (Leishman ch. 3, the same factor as the drone section). Tandem: the
overlapped disk area counted once in momentum, P_i / P_i,isolated = √(2A / (2A − A_ov)).

Flybar (Bell–Hiller stabiliser): a teetering bar with paddles of Lock number γ_f, following the shaft with the time
constant τ_f = 16 / (γ_f Ω); a fraction k_h of its tilt drives the cyclic, adding pitch and roll rate damping
(Padfield ch. 3; R. W. Prouty, Helicopter Performance, Stability and Control, Krieger 1995, ch. 9).
"""
import math

import numpy as np

KAPPA = 1.15
COAXIAL_INTERFERENCE = 1.2808
BLADE_LOADING = 0.08   # C_T/σ for the default rotor speed
G = 9.80665
LAYOUTS = ('single', 'coaxial', 'tandem')
HUB_TYPES = ('articulated', 'teetering', 'hingeless', 'bearingless')
CONTROLS = ('collective_cyclic', 'collective', 'fixed')

HEAD = {
    'hub_type': 'articulated', 'flap_hinge_offset_pct': 4.0, 'flap_spring_nm_per_rad': 0.0, 'precone_deg': 0.0,
    'delta3_deg': 0.0, 'lag_hinge_offset_pct': 6.0, 'lag_spring_nm_per_rad': 0.0, 'lag_damper_nms_per_rad': None,
    'flap_stop_down_deg': -4.0, 'flap_stop_up_deg': 18.0, 'blade_mass_kg': None, 'mast_height_m': None, 'rpm': None,
    'lift_slope_per_rad': 5.73, 'profile_drag': 0.011,
    'control': 'collective_cyclic', 'collective_min_deg': -2.0, 'collective_max_deg': 14.0, 'cyclic_max_deg': 8.0,
    'control_phase_deg': None, 'servos': 3, 'servo_spacing_deg': 120.0, 'servo_bandwidth_hz': 12.0,
    'tail': {'radius_m': None, 'blades': 2, 'chord_m': None, 'arm_m': None, 'tip_speed_ratio': 1.0},
    'coaxial': {'spacing_m': None},
    'tandem': {'separation_m': None},
    'flybar': {'enabled': False, 'paddle_lock_number': 1.2, 'hiller_ratio': 0.5},
    'support': {'body_frequency_hz': None, 'body_damping_ratio': 0.05},
    'forward_speed_m_s': 8.0,
    # blade structure of the MBDyn check: rigid (one body on the hinges) or elastic (beam elements); stiffnesses in N·m²,
    # empty = estimated from the section (``blade_structure``)
    'blade_structure': {'model': 'rigid', 'flap_stiffness_nm2': None, 'lag_stiffness_nm2': None, 'torsion_stiffness_nm2': None,
                        'mass_per_length_kg_m': None, 'elements': 4, 'damping_ratio': 0.01},
}
# typical equivalent hinges when the hub type changes (the interface proposes them)
HUB_PRESETS = {
    'articulated': {'flap_hinge_offset_pct': 4.0, 'flap_spring_nm_per_rad': 0.0, 'lag_hinge_offset_pct': 6.0, 'precone_deg': 0.0},
    'teetering': {'flap_hinge_offset_pct': 0.0, 'flap_spring_nm_per_rad': 0.0, 'lag_hinge_offset_pct': 0.0, 'precone_deg': 2.5},
    'hingeless': {'flap_hinge_offset_pct': 10.0, 'lag_hinge_offset_pct': 10.0, 'precone_deg': 2.5},
    'bearingless': {'flap_hinge_offset_pct': 8.0, 'lag_hinge_offset_pct': 8.0, 'precone_deg': 2.5},
}


class HelicopterError(ValueError):
    pass


def _num(group, key, low, high, name, default=None):
    value = group.get(key, default)
    if value is None:
        value = default
    if value is None or isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
        raise HelicopterError(f'{name} must be a number in {low:g}–{high:g}')
    return float(value)


def settings(head):
    h = {**HEAD, **(head or {})}
    for key in ('tail', 'coaxial', 'tandem', 'flybar', 'support', 'blade_structure'):
        h[key] = {**HEAD[key], **((head or {}).get(key) or {})}
    return h


def blade_mass_estimate(radius, chord):
    """A blade of chord c and span R: m ≈ 60 c² R kg (thickness scaling with the chord; ≈ 0.15 kg for a 0.7 m model
    blade of 60 mm chord, ≈ 130 kg for an 8 m full-size blade of 0.53 m)."""
    return 60.0 * chord**2 * radius


def _integrals(r, c, x0):
    """Spanwise integrals by the trapezoid rule on the stations (r measured from the shaft)."""
    def area(f):
        return float(np.trapezoid(f, r))
    return {'c': area(c), 'cr': area(c * r), 'cr2': area(c * r**2), 'cr3': area(c * r**3),
            'flap3': area(c * (r - x0)**3), 'flap_theta': area(c * r**2 * (r - x0)), 'flap_damp': area(c * r * (r - x0)**2),
            'flap_lambda': area(c * r * (r - x0))}


def _rotor_hover(R, N, r, c, twist, rho, a, cd0, omega, thrust, interference=1.0):
    """Collective (root, added to the twist), inflow, power of one rotor at a thrust."""
    A = math.pi * R**2
    k = _integrals(r, c, 0.0)
    vi = math.sqrt(max(thrust, 0.0) / (2 * rho * A))
    lam = vi / (omega * R)
    q = 0.5 * rho * a * N * omega**2
    theta0 = (thrust / q - float(np.trapezoid(c * twist * r**2, r)) + lam * R * k['cr']) / k['cr2']
    induced = KAPPA * interference * thrust * vi
    profile = 0.5 * rho * N * omega**3 * cd0 * k['cr3']
    return {'collective_rad': theta0, 'inflow_ratio': lam, 'induced_velocity_m_s': vi, 'induced_power_w': induced,
            'profile_power_w': profile, 'power_w': induced + profile, 'torque_nm': (induced + profile) / omega,
            'thrust_coefficient': thrust / (rho * A * (omega * R)**2), 'solidity': N * k['c'] / (math.pi * R**2)}


def _lens(R, d):
    """Overlap area of two disks of radius R at a distance d."""
    if d >= 2 * R:
        return 0.0
    if d <= 0:
        return math.pi * R**2
    return 2 * R**2 * math.acos(d / (2 * R)) - 0.5 * d * math.sqrt(4 * R**2 - d**2)


def analyse(rotor, head, mass_kg, layout='single', inertia_kg_m2=None, density_kg_m3=1.225):
    """rotor: radius_m, blades and the stations (radius_m, chord_m, twist_deg) of one main rotor."""
    if layout not in LAYOUTS:
        raise HelicopterError(f'layout must be one of {", ".join(LAYOUTS)}')
    h = settings(head)
    if h['hub_type'] not in HUB_TYPES:
        raise HelicopterError(f'hub_type must be one of {", ".join(HUB_TYPES)}')
    if h['control'] not in CONTROLS:
        raise HelicopterError(f'control must be one of {", ".join(CONTROLS)}')
    stations = sorted(rotor.get('stations') or [], key=lambda s: s['radius_m'])
    if len(stations) < 3:
        raise HelicopterError('The rotor needs at least three blade stations')
    R = float(rotor['radius_m'])
    N = int(rotor['blades'])
    if N < 2 or R <= 0:
        raise HelicopterError('The rotor needs a radius and at least two blades')
    teeter = h['hub_type'] == 'teetering'
    if teeter and N != 2:
        raise HelicopterError('A teetering hub carries two blades: set two blades or choose another hub')
    r = np.array([s['radius_m'] for s in stations], float)
    c = np.array([s['chord_m'] for s in stations], float)
    twist = np.radians([s['twist_deg'] for s in stations])
    twist = twist - np.interp(0.75 * R, r, twist)        # the collective is the pitch at 75 % R
    rho = float(density_kg_m3)
    a = _num(h, 'lift_slope_per_rad', 2.0, 7.0, 'Lift slope')
    cd0 = _num(h, 'profile_drag', 0.004, 0.05, 'Profile drag')
    notes = []

    # ---------------------------------------------------------------- hover trim
    weight = _num({'m': mass_kg}, 'm', 1e-3, 1e6, 'Vehicle mass') * G
    rotors = 2 if layout in ('coaxial', 'tandem') else 1
    thrust = weight / rotors
    k0 = _integrals(r, c, 0.0)
    sigma = N * k0['c'] / (math.pi * R**2)
    if h.get('rpm') is None:
        omega = math.sqrt(thrust / (rho * math.pi * R**2 * R**2 * sigma * BLADE_LOADING))
        notes.append(f'Rotor speed {omega * 30 / math.pi:.0f} rpm for a blade loading C_T/σ = {BLADE_LOADING:g} at hover: '
                     'give the rotor speed to override it')
    else:
        omega = _num(h, 'rpm', 10, 1e5, 'Rotor speed') * math.pi / 30
    interference = 1.0
    if layout == 'coaxial':
        interference = COAXIAL_INTERFERENCE
    elif layout == 'tandem':
        d = _num(h['tandem'], 'separation_m', 0.1 * R, 20 * R, 'Rotor separation', 1.7 * R)
        A = math.pi * R**2
        overlap = _lens(R, d)
        interference = math.sqrt(2 * A / (2 * A - overlap))
        notes.append(f'Tandem rotors {d:.3g} m apart: {overlap / A * 100:.0f} % of each disk overlapped, induced power ×{interference:.3f}')
    hover = _rotor_hover(R, N, r, c, twist, rho, a, cd0, omega, thrust, interference)
    theta75 = hover['collective_rad']
    lam = hover['inflow_ratio']
    if h['control'] == 'fixed':
        notes.append('Fixed pitch: the thrust follows the rotor speed (the collective shown is the pitch the blades need at this speed)')

    # ---------------------------------------------------------------- blade inertia and flapping
    e = _num(h, 'flap_hinge_offset_pct', 0.0, 30.0, 'Flap hinge offset') / 100
    if teeter:
        e = 0.0
    x0 = e * R
    if r[0] < x0:
        notes.append('The hinge is outboard of the first station: the blade is taken from the hinge outwards')
    mb = h.get('blade_mass_kg')
    if mb is None:
        mb = blade_mass_estimate(R, float(np.interp(0.75 * R, r, c)))
        notes.append(f'Blade mass {mb:.3g} kg estimated from the chord (60 c² R): give it for the real blade')
    mb = _num({'m': mb}, 'm', 1e-5, 5000, 'Blade mass')
    span = R - x0
    I_flap = mb * span**2 / 3                      # uniform blade about the hinge
    S_flap = mb * span / 2
    k = _integrals(r, c, x0)
    gamma = 4 * rho * a * k['flap3'] / I_flap
    g_d = 0.5 * rho * a * k['flap_damp'] / I_flap        # γ/8 of the damping
    g_t = 0.5 * rho * a * k['flap_theta'] / I_flap       # γ/8 of the pitch input
    k_beta = _num(h, 'flap_spring_nm_per_rad', 0.0, 1e9, 'Flap spring')
    nu2 = 1 + x0 * S_flap / I_flap + k_beta / (I_flap * omega**2)
    delta3 = math.radians(_num(h, 'delta3_deg', -60.0, 60.0, 'Pitch–flap coupling δ₃'))
    nu2_eff = nu2 + g_t * math.tan(delta3)
    nu = math.sqrt(nu2)

    # coning: aerodynamic flap moment of the blade at the pitch the thrust needs, centrifugal stiffness, spring towards
    # the precone. θ₇₅ is the pitch the blade sees; with pitch–flap coupling the control collective is θ₇₅ + tan δ₃ (β₀ − β_p)
    # (the coupling takes tan δ₃ of the flap angle off the pitch): at the same thrust the coning does not change
    precone = math.radians(_num(h, 'precone_deg', -5.0, 15.0, 'Precone'))
    moment = 0.5 * rho * a * omega**2 * (float(np.trapezoid(c * (theta75 + twist) * r**2 * (r - x0), r)) - lam * R * k['flap_lambda'])
    if teeter:
        coning = precone
    else:
        coning = (moment + k_beta * precone) / (I_flap * omega**2 * nu2)
    collective = theta75 + math.tan(delta3) * (coning - precone)

    # cyclic: 1/rev flapping per radian of cyclic pitch
    m11 = nu2_eff - 1
    gain = g_t / math.hypot(m11, g_d)
    lag = math.degrees(math.atan2(g_d, m11))
    phase = h.get('control_phase_deg')
    phase = lag if phase is None else _num(h, 'control_phase_deg', -180.0, 180.0, 'Control phase angle')
    cross = lag - phase
    mast = h.get('mast_height_m')
    mast = 0.25 * R if mast is None else _num(h, 'mast_height_m', 0.0, 10 * R, 'Mast height')
    hub_stiffness = N / 2 * I_flap * omega**2 * (nu2 - 1)                 # N·m per rad of tip-path tilt
    tilt_moment = thrust * mast
    per_tilt = hub_stiffness + tilt_moment
    control_power = per_tilt * gain * math.pi / 180                        # N·m per degree of cyclic
    tau_flap = 1 / (g_d * omega) if g_d > 0 else None                      # 16/(γΩ)
    rate_damping = per_tilt * (tau_flap or 0.0)                            # N·m per rad/s of body rate (tip path lags the shaft)
    if h['control'] != 'collective_cyclic':
        control_power = 0.0

    # forward flight flapping (e → 0, Glauert), for the plot over one revolution
    V = _num(h, 'forward_speed_m_s', 0.0, 150.0, 'Forward speed')
    mu = V / (omega * R)
    ct = hover['thrust_coefficient']
    lam_f = lam
    for _ in range(50):
        lam_f = ct / (2 * math.sqrt(mu**2 + lam_f**2)) if mu > 0 else lam
    a1 = 2 * mu * (4 / 3 * theta75 - lam_f) / (1 - mu**2 / 2)
    b1 = 4 / 3 * mu * coning / (1 + mu**2 / 2)
    if nu2 > 1.0:
        scale = gain / (g_t / g_d) if g_d > 0 else 1.0
        a1, b1 = a1 * scale, b1 * scale
    cyclic = math.radians(_num(h, 'cyclic_max_deg', 0.0, 30.0, 'Cyclic range'))
    psi = np.linspace(0, 2 * math.pi, 73)
    flapping = [{'azimuth_deg': float(math.degrees(p)), 'forward_flight_deg': float(math.degrees(coning - a1 * math.cos(p) - b1 * math.sin(p))),
                 'full_cyclic_deg': float(math.degrees(coning + gain * cyclic * math.cos(p - math.radians(lag)))),
                 'hover_deg': float(math.degrees(coning))} for p in psi]
    stops = (_num(h, 'flap_stop_down_deg', -30.0, 0.0, 'Flap stop down'), _num(h, 'flap_stop_up_deg', 0.0, 45.0, 'Flap stop up'))
    flap_max = max(max(f['forward_flight_deg'], f['full_cyclic_deg']) for f in flapping)
    flap_min = min(min(f['forward_flight_deg'], f['full_cyclic_deg']) for f in flapping)
    if not teeter and (flap_max > stops[1] or flap_min < stops[0]):
        notes.append(f'The flapping ({flap_min:.1f}° to {flap_max:.1f}°) reaches the flap stops ({stops[0]:g}° / {stops[1]:g}°)')

    # ---------------------------------------------------------------- lag and ground resonance
    lag_offset = _num(h, 'lag_hinge_offset_pct', 0.0, 30.0, 'Lag hinge offset') / 100
    k_zeta = _num(h, 'lag_spring_nm_per_rad', 0.0, 1e9, 'Lag spring')
    lag_span = R - lag_offset * R
    I_lag = mb * lag_span**2 / 3
    S_lag = mb * lag_span / 2
    if teeter or (lag_offset == 0 and k_zeta == 0):
        nu_zeta = None
        notes.append('No lag hinge: the blades are stiff in-plane (lag frequency above 1/rev, no ground resonance from the rotor)')
    else:
        nu_zeta = math.sqrt(lag_offset * R * S_lag / I_lag + k_zeta / (I_lag * omega**2))
    damper = h.get('lag_damper_nms_per_rad')
    lag_damping = None
    if nu_zeta and damper:
        lag_damping = _num(h, 'lag_damper_nms_per_rad', 0.0, 1e9, 'Lag damper') / (2 * I_lag * nu_zeta * omega)
    resonance = []
    body = h['support'].get('body_frequency_hz')
    if nu_zeta is not None and nu_zeta < 1 and body:
        wb = 2 * math.pi * _num(h['support'], 'body_frequency_hz', 0.01, 1000.0, 'Body frequency')
        for W in np.linspace(0.02 * omega, 1.3 * omega, 260):
            nz = math.sqrt(lag_offset * R * S_lag / I_lag + k_zeta / (I_lag * W**2))
            resonance.append({'rpm': float(W * 30 / math.pi), 'regressing_lag_hz': float(abs(1 - nz) * W / (2 * math.pi)),
                              'body_hz': float(wb / (2 * math.pi))})
        crossing = [row['rpm'] for a_, row in zip(resonance, resonance[1:])
                    if (a_['regressing_lag_hz'] - a_['body_hz']) * (row['regressing_lag_hz'] - row['body_hz']) <= 0]
        if crossing:
            notes.append(f'Ground resonance possible near {", ".join(f"{x:.0f}" for x in crossing)} rpm (regressing lag mode on the body '
                         'frequency, Coleman & Feingold): check the lag and landing-gear damping with the MBDyn run')
    elif nu_zeta is not None and nu_zeta < 1:
        notes.append('Soft in-plane rotor (lag frequency below 1/rev): give the body (landing-gear) frequency for the ground-resonance check')

    # ---------------------------------------------------------------- swashplate
    servos = int(_num(h, 'servos', 0, 4, 'Servos'))
    spacing = _num(h, 'servo_spacing_deg', 60.0, 180.0, 'Servo spacing')
    mixing = []
    if h['control'] == 'collective_cyclic' and servos >= 3:
        for i in range(servos):
            psi_i = math.radians(i * spacing + phase)
            mixing.append({'servo': i + 1, 'azimuth_deg': (i * spacing) % 360, 'collective': 1.0,
                           'longitudinal': float(math.cos(psi_i)), 'lateral': float(math.sin(psi_i))})
    elif h['control'] != 'fixed':
        mixing = [{'servo': i + 1, 'azimuth_deg': (i * spacing) % 360, 'collective': 1.0, 'longitudinal': 0.0, 'lateral': 0.0}
                  for i in range(max(servos, 1))]
    cmin = _num(h, 'collective_min_deg', -20.0, 30.0, 'Collective minimum')
    cmax = _num(h, 'collective_max_deg', cmin, 40.0, 'Collective maximum')
    if h['control'] != 'fixed' and not cmin <= math.degrees(theta75) <= cmax:
        notes.append(f'The hover collective {math.degrees(theta75):.1f}° is outside the collective range {cmin:g}° … {cmax:g}°')
    servo_travel = (max(abs(cmin), abs(cmax)) + (math.degrees(cyclic) if h['control'] == 'collective_cyclic' else 0.0))
    bandwidth = _num(h, 'servo_bandwidth_hz', 0.1, 200.0, 'Servo bandwidth')

    # ---------------------------------------------------------------- anti-torque
    torque = hover['torque_nm']
    power = hover['power_w'] * rotors
    tail = None
    if layout == 'single':
        t = h['tail']
        Rt = _num(t, 'radius_m', 0.01, R, 'Tail rotor radius', 0.18 * R)
        Nt = int(_num(t, 'blades', 2, 8, 'Tail rotor blades', 2))
        ctail = _num(t, 'chord_m', 0.001, Rt, 'Tail rotor chord', float(np.interp(0.75 * R, r, c)) * Rt / R * 1.3)
        arm = _num(t, 'arm_m', 0.2 * R, 5 * R, 'Tail arm', 1.18 * R)
        ratio = _num(t, 'tip_speed_ratio', 0.3, 1.5, 'Tail tip speed ratio', 1.0)
        omega_t = ratio * omega * R / Rt
        rt = np.linspace(0.2 * Rt, Rt, 9)
        tail_hover = _rotor_hover(Rt, Nt, rt, np.full_like(rt, ctail), np.zeros_like(rt), rho, a, cd0, omega_t, torque / arm)
        tail = {'thrust_n': torque / arm, 'power_w': tail_hover['power_w'], 'pitch_deg': math.degrees(tail_hover['collective_rad']),
                'rpm': omega_t * 30 / math.pi, 'gear_ratio': omega_t / omega, 'radius_m': Rt, 'arm_m': arm,
                'power_share_pct': tail_hover['power_w'] / (power + tail_hover['power_w']) * 100}
        power += tail_hover['power_w']
    elif layout == 'coaxial':
        notes.append(f'Coaxial pair: the torques cancel with equal thrusts; yaw by differential collective; induced power ×{COAXIAL_INTERFERENCE} '
                     'for the lower rotor in the upper slipstream (Leishman ch. 3)')
    else:
        notes.append('Tandem: opposite rotation cancels the torque; pitch by differential collective, yaw by differential lateral cyclic')

    # ---------------------------------------------------------------- flybar
    flybar = None
    fb = h['flybar']
    if fb.get('enabled'):
        gf = _num(fb, 'paddle_lock_number', 0.05, 20.0, 'Paddle Lock number')
        kh = _num(fb, 'hiller_ratio', 0.0, 1.0, 'Hiller ratio')
        tau_f = 16 / (gf * omega)
        added = kh * per_tilt * gain * tau_f
        flybar = {'time_constant_s': tau_f, 'rate_damping_nms': added, 'damping_ratio_to_rotor': added / rate_damping if rate_damping else None}

    inertia = inertia_kg_m2 or [None, None, None]
    values = {
        'layout': layout, 'hub_type': h['hub_type'], 'rotor_rpm': omega * 30 / math.pi, 'tip_speed_m_s': omega * R,
        'thrust_per_rotor_n': thrust, 'thrust_coefficient': hover['thrust_coefficient'], 'solidity': sigma, 'blade_loading': hover['thrust_coefficient'] / sigma,
        'collective_hover_deg': math.degrees(collective), 'blade_pitch_hover_deg': math.degrees(theta75), 'inflow_ratio': lam, 'hover_power_w': power, 'main_rotor_torque_nm': torque,
        'figure_of_merit': thrust * hover['induced_velocity_m_s'] / hover['power_w'],
        'blade_mass_kg': mb, 'flap_inertia_kg_m2': I_flap, 'lock_number': gamma, 'flap_frequency_per_rev': math.sqrt(max(nu2_eff, 0.0)),
        'flap_frequency_no_coupling_per_rev': nu, 'coning_deg': math.degrees(coning), 'flap_phase_lag_deg': lag, 'control_phase_deg': phase,
        'cross_coupling_deg': cross, 'flapping_per_cyclic': gain, 'hub_stiffness_nm_per_rad': hub_stiffness, 'mast_height_m': mast,
        'control_power_nm_per_deg': control_power, 'flap_time_constant_s': tau_flap, 'rate_damping_nms': rate_damping,
        'roll_acceleration_deg_s2_per_deg': math.degrees(control_power / inertia[0]) if inertia[0] else None,
        'pitch_acceleration_deg_s2_per_deg': math.degrees(control_power / inertia[1]) if inertia[1] else None,
        'lag_frequency_per_rev': nu_zeta, 'lag_damping_ratio': lag_damping, 'advance_ratio': mu,
        'longitudinal_flapping_deg': math.degrees(a1), 'lateral_flapping_deg': math.degrees(b1),
        'flap_max_deg': flap_max, 'flap_min_deg': flap_min, 'servo_travel_deg': servo_travel, 'servo_bandwidth_hz': bandwidth,
    }
    if abs(cross) > 10 and h['control'] == 'collective_cyclic':
        notes.append(f'The control phase {phase:.0f}° differs from the flapping lag {lag:.0f}° by {cross:.0f}°: pitch and roll commands cross-couple')
    if gamma < 2 or gamma > 15:
        notes.append(f'Lock number {gamma:.1f} outside the usual 2–15: check the blade mass')
    out = {'values': values, 'flapping': flapping, 'mixing': mixing, 'tail': tail, 'flybar': flybar, 'ground_resonance': resonance,
           'geometry': {'radius_m': R, 'blades': N, 'flap_hinge_m': x0, 'lag_hinge_m': lag_offset * R, 'precone_deg': math.degrees(precone),
                         'mast_height_m': mast, 'layout': layout, 'hub_type': h['hub_type'],
                         'coaxial_spacing_m': (h['coaxial'].get('spacing_m') or 0.2 * R) if layout == 'coaxial' else None,
                         'tandem_separation_m': (h['tandem'].get('separation_m') or 1.7 * R) if layout == 'tandem' else None,
                         'tail_radius_m': tail['radius_m'] if tail else None, 'tail_arm_m': tail['arm_m'] if tail else None},
           'notes': notes}
    if h['blade_structure'].get('model') not in STRUCTURE_MODELS:
        raise HelicopterError(f'The blade structure model must be one of {", ".join(STRUCTURE_MODELS)}')
    if h['blade_structure']['model'] == 'elastic':
        out['blade_structure'] = blade_structure(rotor, head, out)
        notes.extend(out['blade_structure']['notes'])
    return out


# ==================================================================== elastic blade (MBDyn check)
# The MBDyn rotor-head check can replace the rigid blade by beam elements (``nova.physics.mbdyn_case``). Here: the blade
# properties, given or estimated, and the closed-form rotating frequencies the MBDyn run is compared with.
#
#   section estimate   thin-walled closed section: an elliptical shell of chord c, thickness SECTION_THICKNESS c and wall
#                      SECTION_WALL c, I = h ∮ y² ds along the midline, torsion by the Bredt–Batho formula J = 4 A² h / p
#                      (T. H. G. Megson, Aircraft Structures for Engineering Students, Elsevier); the wall a quasi-isotropic
#                      carbon/epoxy laminate, E and G from the T300/5208 lamina (E₁ 181 GPa, E₂ 10.3 GPa, G₁₂ 7.17 GPa,
#                      ν₁₂ 0.28; S. W. Tsai and H. T. Hahn, Introduction to Composite Materials, Technomic 1980) through the
#                      Tsai–Pagano invariants: E ≈ 69.7 GPa, G ≈ 26.9 GPa
#   rotating frequency Southwell's formula ω² = ω₀² + K Ω² (R. V. Southwell and F. Gough, The free transverse vibration of
#                      airscrew blades, ARC R&M 766, 1921; W. Johnson, Rotorcraft Aeromechanics, Cambridge 2013; R. L. Bielawa,
#                      Rotary Wing Structural Dynamics and Aeroelasticity, 2nd ed., AIAA 2006): ω₀ the non-rotating frequency
#                      of the uniform beam from the hinge to the tip, pinned with the hinge spring at the root and free at the
#                      tip (the classical characteristic equation, βL = 3.927, 7.069 pinned, 1.875, 4.694 clamped), K the
#                      Southwell coefficient by Rayleigh's quotient with that mode shape φ and the centrifugal tension
#                      T(x) = m Ω² ∫ₓᴸ (x₀ + s) ds of the blade at the hinge offset x₀:
#                        K = ∫ [x₀/L (1 − ξ) + (1 − ξ²)/2] φ'² dξ / ∫ φ² dξ       (1.193 for the first cantilever mode,
#                                                                                 1 + 3/2 x₀/L for the rigid hinge mode)
#                      in-plane (lag) ω² = ω₀² + (K − 1) Ω²; torsion of a thin section clamped at the pitch bearing (rigid
#                      control system), ω₀ = (π/2) √(GJ / i_θ) / L, ω² = ω₀² + Ω² (the propeller moment). Rayleigh's quotient
#                      with the non-rotating shape overestimates K, most for the higher modes of soft blades.
STRUCTURE_MODELS = ('rigid', 'elastic')
SECTION_THICKNESS = 0.12
SECTION_WALL = 0.02
LAMINA_T300_5208 = {'E1': 181e9, 'E2': 10.3e9, 'G12': 7.17e9, 'nu12': 0.28}


def quasi_isotropic(E1, E2, G12, nu12):
    """In-plane modulus E and shear modulus G of a quasi-isotropic laminate of the lamina (Tsai–Pagano invariants,
    Tsai & Hahn 1980): E = (U₁² − U₄²) / U₁, G = U₅."""
    d = 1 - nu12**2 * E2 / E1
    q11, q22, q12, q66 = E1 / d, E2 / d, nu12 * E2 / d, G12
    u1 = (3 * q11 + 3 * q22 + 2 * q12 + 4 * q66) / 8
    u4 = (q11 + q22 + 6 * q12 - 4 * q66) / 8
    u5 = (q11 + q22 - 2 * q12 + 4 * q66) / 8
    return (u1**2 - u4**2) / u1, u5


def section_estimate(chord):
    """Flapwise EI, chordwise EI and GJ (N·m²) of a thin-walled elliptical shell of the chord (see above)."""
    E, G = quasi_isotropic(**LAMINA_T300_5208)
    a, b, h = chord / 2, SECTION_THICKNESS * chord / 2, SECTION_WALL * chord
    theta = np.linspace(0, 2 * math.pi, 2001)
    x, y = a * np.cos(theta), b * np.sin(theta)
    ds = np.hypot(a * np.sin(theta), b * np.cos(theta))
    perimeter = float(np.trapezoid(ds, theta))
    i_flap = h * float(np.trapezoid(y**2 * ds, theta))
    i_lag = h * float(np.trapezoid(x**2 * ds, theta))
    j = 4 * (math.pi * a * b)**2 * h / perimeter
    return {'flap_stiffness_nm2': E * i_flap, 'lag_stiffness_nm2': E * i_lag, 'torsion_stiffness_nm2': G * j,
            'youngs_modulus_pa': E, 'shear_modulus_pa': G, 'thickness_ratio': SECTION_THICKNESS, 'wall_m': h, 'chord_m': chord}


def _beam_matrix(lam, kappa):
    """Boundary conditions of φ = A (cosh − cos) + B sinh + D sin (φ(0) = 0 built in): root spring φ''(0) = κ φ'(0)
    (κ = k L / EI; clamped when infinite), free tip φ''(1) = φ'''(1) = 0; rows scaled to stay bounded."""
    ch, sh, co, si = math.cosh(lam), math.sinh(lam), math.cos(lam), math.sin(lam)
    root = [0.0, 1.0, 1.0] if math.isinf(kappa) else [2 * lam / (1 + kappa), -kappa / (1 + kappa), -kappa / (1 + kappa)]
    return np.array([root, [(ch + co) / ch, sh / ch, -si / ch], [(sh - si) / ch, 1.0, -co / ch]])


def beam_modes(kappa, count):
    """The first `count` bending modes of a uniform beam pinned at the root with a rotational spring κ (infinite: clamped),
    free at the tip: [{'lambda': βL, 'coefficients': (A, B, D)}], the hinge mode first when the root is not clamped."""
    from scipy.optimize import brentq

    def det(lam):
        return float(np.linalg.det(_beam_matrix(lam, kappa)))
    grid = np.arange(0.02, 4 * count + 4, 0.01)
    values = [det(x) for x in grid]
    roots = [brentq(det, a, b, xtol=1e-12) for a, b, fa, fb in zip(grid[:-1], grid[1:], values[:-1], values[1:]) if fa * fb < 0]
    modes = []
    if not math.isinf(kappa) and (not roots or roots[0] > 1.8752):
        # the hinge mode lies below the clamped βL = 1.875; a spring too soft for the scan: rigid, λ⁴ = 3κ (Rayleigh)
        modes.append({'lambda': (3 * kappa)**0.25, 'coefficients': None})
    for lam in roots:
        _, _, vt = np.linalg.svd(_beam_matrix(lam, kappa))
        modes.append({'lambda': lam, 'coefficients': tuple(float(x) for x in vt[-1])})
    return modes[:count]


def mode_shape(mode, xi):
    """φ(ξ) of a bending mode of ``beam_modes`` (ξ from the root to the tip), 1 at the tip."""
    xi = np.asarray(xi, float)
    if mode['coefficients'] is None:
        return xi.copy()
    lam = mode['lambda']
    A, B, D = mode['coefficients']

    def phi(x):
        return A * (np.cosh(lam * x) - np.cos(lam * x)) + B * np.sinh(lam * x) + D * np.sin(lam * x)
    return phi(xi) / phi(1.0)


def southwell_coefficient(mode, offset_ratio):
    """K = ∫ [x₀/L (1 − ξ) + (1 − ξ²)/2] φ'² dξ / ∫ φ² dξ (Rayleigh's quotient, see above)."""
    xi = np.linspace(0, 1, 2001)
    phi = mode_shape(mode, xi)
    slope = np.gradient(phi, xi)
    return float(np.trapezoid((offset_ratio * (1 - xi) + (1 - xi**2) / 2) * slope**2, xi) / np.trapezoid(phi**2, xi))


def _fan(modes, omega):
    """Frequencies (Hz) of the modes from standstill to 1.25 times the rotor speed (Southwell's formula)."""
    rows = []
    for W in np.linspace(0, 1.25 * omega, 26):
        row = {'rpm': float(W * 30 / math.pi)}
        for m in modes:
            row[m['key']] = float(math.sqrt(max(m['nonrotating_rad_s']**2 + m['factor'] * W**2, 0.0)) / (2 * math.pi))
        rows.append(row)
    return rows


def blade_structure(rotor, head, closed):
    """Blade properties of the elastic MBDyn blade (given or estimated) and the closed-form natural frequencies: the hinge
    modes, the elastic flap and lag modes and the first torsion mode at the rotor speed, and a fan plot (frequency
    against rotor speed) from Southwell's formula. `closed` is the ``analyse`` result of the same rotor."""
    h = settings(head)
    s = h['blade_structure']
    v, g = closed['values'], closed['geometry']
    R = float(rotor['radius_m'])
    stations = sorted(rotor['stations'], key=lambda x: x['radius_m'])
    r = np.array([x['radius_m'] for x in stations], float)
    c75 = float(np.interp(0.75 * R, r, [x['chord_m'] for x in stations]))
    omega = v['rotor_rpm'] * math.pi / 30
    teeter = h['hub_type'] == 'teetering'
    e_f, e_l = g['flap_hinge_m'], g['lag_hinge_m']
    k_beta = float(h.get('flap_spring_nm_per_rad') or 0.0)
    k_zeta = float(h.get('lag_spring_nm_per_rad') or 0.0)
    lag_hinge = not teeter and (e_l > 0 or k_zeta > 0)
    hinges = ([e_f] if not teeter else []) + ([e_l] if lag_hinge else [])
    inner, outer = min(hinges, default=0.0), max(hinges, default=0.0)
    notes, estimated = [], []
    estimate = section_estimate(c75)
    props = {}
    for key, name in (('flap_stiffness_nm2', 'Flapwise EI'), ('lag_stiffness_nm2', 'Chordwise EI'), ('torsion_stiffness_nm2', 'Torsional GJ')):
        value = s.get(key)
        if value is None:
            value = estimate[key]
            estimated.append(key)
        props[key] = _num({'x': value}, 'x', 1e-6, 1e12, name)
    span = R - inner
    if s.get('mass_per_length_kg_m') is None:
        mass = v['blade_mass_kg'] / span
    else:
        mass = _num(s, 'mass_per_length_kg_m', 1e-5, 1e5, 'Mass per length')
        if abs(mass * span / v['blade_mass_kg'] - 1) > 0.01:
            notes.append(f'Elastic blade: the mass per length gives {mass * span:.3g} kg a blade, the closed form uses {v["blade_mass_kg"]:.3g} kg')
    elements = s.get('elements')
    if isinstance(elements, bool) or not isinstance(elements, (int, float)) or int(elements) != elements or not 2 <= elements <= 10:
        raise HelicopterError('The elastic blade needs 2–10 beam elements')
    damping = _num(s, 'damping_ratio', 0.0, 0.2, 'Structural damping', 0.0)
    if estimated:
        names = {'flap_stiffness_nm2': 'flapwise EI', 'lag_stiffness_nm2': 'chordwise EI', 'torsion_stiffness_nm2': 'GJ'}
        notes.append(f'Elastic blade: {", ".join(names[k] for k in estimated)} estimated from a thin-walled section of the '
                     f'{c75 * 1000:.3g} mm chord (elliptical shell {SECTION_THICKNESS * 100:g} % thick, wall {SECTION_WALL * 100:g} % '
                     f'of the chord = {estimate["wall_m"] * 1000:.2g} mm, quasi-isotropic carbon/epoxy E {estimate["youngs_modulus_pa"] / 1e9:.3g} GPa, '
                     f'G {estimate["shear_modulus_pa"] / 1e9:.3g} GPa, Tsai & Hahn): give the real values')
    i_theta = mass * c75**2 / 24             # torsional inertia per length, as the rigid blade of the MBDyn case
    modes = []

    def bending(kind, label, root, stiffness, spring, clamped, count, lag):
        length = R - root
        kappa = math.inf if clamped else spring * length / stiffness
        scale = math.sqrt(stiffness / (mass * length**4))
        for n, mode in enumerate(beam_modes(kappa, count)):
            k = southwell_coefficient(mode, root / length)
            number = n + 1 if clamped else n
            modes.append({'key': f'{kind}_{number}' if number else f'{kind}_hinge',
                          'label': f'{label} {f"elastic {number}" if number else "hinge mode"}',
                          'kind': kind, 'lambda': mode['lambda'], 'coefficients': mode['coefficients'], 'kappa': None if clamped else kappa,
                          'root_m': root, 'length_m': length, 'nonrotating_rad_s': mode['lambda']**2 * scale, 'southwell': k,
                          'factor': k - 1 if lag else k})

    bending('flap', 'Flap', e_f, props['flap_stiffness_nm2'], k_beta, teeter, 3, False)
    if lag_hinge:
        bending('lag', 'Lag', e_l, props['lag_stiffness_nm2'], k_zeta, False, 2, True)
    else:
        bending('lag', 'Lag', e_f, props['lag_stiffness_nm2'], 0.0, True, 1, True)
    t_len = R - outer
    modes.append({'key': 'torsion_1', 'label': 'Torsion 1', 'kind': 'torsion', 'lambda': math.pi / 2, 'coefficients': None, 'kappa': None,
                  'root_m': outer, 'length_m': t_len, 'nonrotating_rad_s': math.pi / 2 / t_len * math.sqrt(props['torsion_stiffness_nm2'] / i_theta),
                  'southwell': 1.0, 'factor': 1.0})
    for m in modes:
        w = math.sqrt(max(m['nonrotating_rad_s']**2 + m['factor'] * omega**2, 0.0))
        m.update(nonrotating_hz=m['nonrotating_rad_s'] / (2 * math.pi), rotating_hz=w / (2 * math.pi), rotating_per_rev=w / omega)
    if teeter:
        notes.append('Elastic blade on a teetering hub: the closed form takes the blades clamped at the hub (the collective modes)')
    first = {kind: next(m for m in modes if m['key'] == f'{kind}_1') for kind in ('flap', 'lag', 'torsion')}
    return {'model': s['model'], **props, 'mass_per_length_kg_m': mass, 'torsion_inertia_kg_m': i_theta, 'elements': int(elements),
            'damping_ratio': damping, 'estimated': estimated, 'section': estimate, 'chord_m': c75,
            'beam_root_m': outer, 'mass_root_m': inner, 'lag_hinge': lag_hinge, 'modes': modes, 'fan': _fan(modes, omega),
            'flap_elastic_per_rev': first['flap']['rotating_per_rev'], 'lag_elastic_per_rev': first['lag']['rotating_per_rev'],
            'torsion_per_rev': first['torsion']['rotating_per_rev'], 'notes': notes}


# ==================================================================== forward flight
# Steady level flight of a helicopter-type vehicle, closed form for a quick design level (W. Johnson, Rotorcraft
# Aeromechanics, Cambridge 2013, ch. 5–6; J. G. Leishman, Principles of Helicopter Aerodynamics, 2nd ed., Cambridge 2006,
# ch. 2, 4 and 5; G. D. Padfield, Helicopter Flight Dynamics, 2nd ed., Blackwell 2007, ch. 3).
#
#   force balance        T = √(W² + D²) shared by the main rotors, the tip-path plane tilted forward by α = atan(D / W),
#                        D = ½ ρ V² f (fuselage drag area f); the rotor's in-plane H-force is left out of the balance (its
#                        work is in the profile power below)
#   inflow (Glauert)     λ = μ tan α + C_T / (2 √(μ² + λ²)),  μ = V cos α / ΩR,  solved by Newton's method
#   controls             uniform inflow, rigid blade, no reverse flow, the blade as an equivalent rectangular blade with
#                        a linear twist θ_tw (least-squares fit of the twist, weighted towards the tip). With the centre of
#                        gravity on the shaft and no fuselage moment the shaft stays normal to the tip-path plane (no
#                        1/rev flapping relative to the shaft, so the hub spring carries no moment), which gives
#                        (Johnson ch. 5)
#                          θ₁s = −(8/3) μ (θ₀ + ¾ θ_tw − ¾ λ) / (1 + 3/2 μ²)       longitudinal cyclic (forward is θ₁s < 0)
#                          θ₁c = (4/3) μ β₀ / (1 + ½ μ²)                            lateral cyclic against the coning
#                          C_T / σa = ½ [θ₀ (⅓ + ½ μ²) + ¼ θ_tw (1 + μ²) + ½ μ θ₁s − ½ λ]
#                          β₀ = (γ / ν_β²) [⅛ θ₀ (1 + μ²) + θ_tw (1/10 + μ²/12) + ⅙ μ θ₁s − ⅙ λ]
#                        The collective is the hover collective of ``analyse`` (the real chord and twist) plus the change
#                        the closed form gives from hover to μ; the coning likewise. Flapping with the cyclic held at the
#                        hover value (the blow-back the trim cyclic cancels, Glauert):
#                        a₁ = (8/3) μ (θ₀ + ¾ θ_tw − ¾ λ) / (1 − ½ μ²), b₁ = (4/3) μ β₀ / (1 + ½ μ²); for ν_β > 1 the
#                        hover flapping response of ``analyse`` corrects them (gain × sin ψ_lag, phase ψ_lag − 90°).
#   power (energy method, Leishman ch. 5)
#                        P = κ k_int T v_i + P₀ (1 + K μ²) + D V per rotor, κ = 1.15, P₀ the hover profile power of the
#                        real blade; K = 4.65 (Leishman ch. 5, after Bennett, with the radial flow along the blade;
#                        without it the integration gives 1 + 3 μ²); k_int the coaxial (1.2808) or tandem-overlap factor
#                        of the hover, kept at all speeds
#   tail rotor           thrust = main-rotor torque / tail arm, its own Glauert inflow (edgewise, no tilt) and profile power
#   retreating blade     tip angle of attack at ψ = 270°: θ₀ + θ_tw − θ₁s − λ / (1 − μ); reverse-flow circle of diameter
#                        μR (μ²/4 of the disk); advancing tip Mach number (ΩR + V)/a
PROFILE_K = 4.65
STALL_ANGLE_DEG = 12.0   # static stall near 12° for a NACA 0012-type rotor section at low Mach (Leishman ch. 7)
ADVANCING_MACH = 0.9
MU_SWEEP = 0.5
SPEED_OF_SOUND = 340.3


def _glauert(ct, mu, tilt, start):
    """Inflow ratio λ = μ tan α + C_T / (2 √(μ² + λ²)) by Newton's method (Leishman ch. 2)."""
    lam = max(start, 1e-4)
    for _ in range(60):
        s = math.hypot(mu, lam)
        step = (lam - mu * math.tan(tilt) - ct / (2 * s)) / (1 + ct * lam / (2 * s**3))
        lam -= step
        if abs(step) < 1e-12:
            break
    return lam


def _closed_form(ct, sigma, a, mu, lam, ttw):
    """Root collective θ₀, longitudinal cyclic θ₁s and the coning moment of the equivalent rectangular blade in trim."""
    k = (8 / 3) * mu / (1 + 1.5 * mu**2)                     # θ₁s = −k (θ₀ + ¾ θ_tw − ¾ λ)
    t0 = (ct / (sigma * a) - ttw * (1 / 8 + mu**2 / 8 - 3 * mu * k / 16) + lam / 4 - 3 * mu * k * lam / 16) \
        / (1 / 6 + mu**2 / 4 - mu * k / 4)
    t1s = -k * (t0 + 0.75 * ttw - 0.75 * lam)
    moment = t0 * (1 + mu**2) / 8 + ttw * (0.1 + mu**2 / 12) + mu * t1s / 6 - lam / 6
    return t0, t1s, moment


def tail_for_torque(rotor, head, closed, torque_nm, density=1.225):
    """Tail rotor of a single-rotor helicopter balancing a given main-rotor torque (e.g. measured by MBDyn): thrust Q / arm,
    power and pitch from the same blade-element–momentum hover model and settings as ``analyse`` (`closed`, its result)."""
    tail = closed.get('tail')
    if not tail:
        return None
    h = settings(head)
    stations = sorted(rotor['stations'], key=lambda s: s['radius_m'])
    R = float(rotor['radius_m'])
    r = np.array([s['radius_m'] for s in stations], float)
    c = np.array([s['chord_m'] for s in stations], float)
    Rt, arm = tail['radius_m'], tail['arm_m']
    Nt = int(_num(h['tail'], 'blades', 2, 8, 'Tail rotor blades', 2))
    ctail = _num(h['tail'], 'chord_m', 0.001, Rt, 'Tail rotor chord', float(np.interp(0.75 * R, r, c)) * Rt / R * 1.3)
    omega_t = tail['rpm'] * math.pi / 30
    rt = np.linspace(0.2 * Rt, Rt, 9)
    thrust = abs(float(torque_nm)) / arm
    hover = _rotor_hover(Rt, Nt, rt, np.full_like(rt, ctail), np.zeros_like(rt), density, h['lift_slope_per_rad'], h['profile_drag'],
                         omega_t, thrust)
    return {'thrust_n': thrust, 'power_w': hover['power_w'], 'pitch_deg': math.degrees(hover['collective_rad'])}


def trim_forward(rotor, head, mass_kg, layout='single', drag_area_m2=0.0, density=1.225, speeds=None, base=None):
    """Steady level-flight trim and shaft power at each speed (closed form, see above); hover is always included.
    `base`: the ``analyse`` result of the same rotor, reused when given."""
    f = float(drag_area_m2 or 0.0)
    if not 0 <= f <= 1e3:
        raise HelicopterError('The drag area must be in 0–1000 m²')
    speeds = sorted({0.0, *[float(s) for s in (speeds or [])]})
    if any(s < 0 or s > 150 for s in speeds):
        raise HelicopterError('Speeds must be in 0–150 m/s')
    base = base or analyse(rotor, head, mass_kg, layout, None, density)
    h = settings(head)
    v = base['values']
    stations = sorted(rotor['stations'], key=lambda s: s['radius_m'])
    R, N = float(rotor['radius_m']), int(rotor['blades'])
    r = np.array([s['radius_m'] for s in stations], float)
    c = np.array([s['chord_m'] for s in stations], float)
    twist = np.radians([s['twist_deg'] for s in stations])
    rho = float(density)
    a, cd0 = float(h['lift_slope_per_rad']), float(h['profile_drag'])
    omega = v['rotor_rpm'] * math.pi / 30
    tip = omega * R
    A = math.pi * R**2
    sigma = v['solidity']
    rotors = 2 if layout in ('coaxial', 'tandem') else 1
    interference = 1.0
    if layout == 'coaxial':
        interference = COAXIAL_INTERFERENCE
    elif layout == 'tandem':
        interference = math.sqrt(2 * A / (2 * A - _lens(R, float(h['tandem'].get('separation_m') or 1.7 * R))))
    x = r / R
    ttw = float(np.polyfit(x, twist, 1, w=x)[0])                 # linear twist per unit radius, weighted to the tip
    profile0 = 0.5 * rho * N * omega**3 * cd0 * float(np.trapezoid(c * r**3, r))
    teeter = h['hub_type'] == 'teetering'
    gamma_nu2 = v['lock_number'] / max(v['flap_frequency_no_coupling_per_rev'], 1e-3) ** 2
    tan_d3 = math.tan(math.radians(float(h.get('delta3_deg') or 0.0)))
    precone = math.radians(float(base['geometry']['precone_deg']))
    lag = math.radians(v['flap_phase_lag_deg'])
    correction = math.sin(lag) * complex(math.cos(lag - math.pi / 2), math.sin(lag - math.pi / 2))
    weight = mass_kg * G
    hover_ct = weight / rotors / (rho * A * tip**2)
    t0_h, _, m0_h = _closed_form(hover_ct, sigma, a, 0.0, math.sqrt(hover_ct / 2), ttw)
    theta75_h = math.radians(v['blade_pitch_hover_deg'])
    tail = base.get('tail')
    if tail:
        Rt, arm = tail['radius_m'], tail['arm_m']
        Nt = int(_num(h['tail'], 'blades', 2, 8, 'Tail rotor blades', 2))
        ctail = _num(h['tail'], 'chord_m', 0.001, Rt, 'Tail rotor chord', float(np.interp(0.75 * R, r, c)) * Rt / R * 1.3)
        omega_t = tail['rpm'] * math.pi / 30
        rt = np.linspace(0.2 * Rt, Rt, 9)
        tail_profile0 = 0.5 * rho * Nt * omega_t**3 * cd0 * ctail * float(np.trapezoid(rt**3, rt))
        At = math.pi * Rt**2
    cmin, cmax = float(h['collective_min_deg']), float(h['collective_max_deg'])
    cyclic_max = float(h['cyclic_max_deg'])

    rows = []
    lam = math.sqrt(hover_ct / 2)
    for V in speeds:
        drag = 0.5 * rho * V**2 * f
        tilt = math.atan2(drag, weight)
        thrust = math.hypot(weight, drag) / rotors
        ct = thrust / (rho * A * tip**2)
        mu = V * math.cos(tilt) / tip
        lam = _glauert(ct, mu, tilt, lam)
        lam_i = lam - mu * math.tan(tilt)
        t0, t1s, moment = _closed_form(ct, sigma, a, mu, lam, ttw)
        theta75 = theta75_h + (t0 - t0_h)
        coning = math.radians(v['coning_deg']) + (0.0 if teeter else gamma_nu2 * (moment - m0_h))
        t1c = (4 / 3) * mu * coning / (1 + 0.5 * mu**2)
        # flapping relative to the shaft with the cyclic held at hover: the blow-back the trim cyclic cancels
        a1 = (8 / 3) * mu * (t0 + 0.75 * ttw - 0.75 * lam) / (1 - 0.5 * mu**2)
        b1 = (4 / 3) * mu * coning / (1 + 0.5 * mu**2)
        free = complex(-a1, -b1) * correction                       # β₁c + i β₁s
        induced = KAPPA * interference * thrust * lam_i * tip
        profile = profile0 * (1 + PROFILE_K * mu**2)
        parasite = drag * V / rotors
        main = induced + profile + parasite
        row = {'speed_m_s': V, 'mu': mu, 'tilt_deg': math.degrees(tilt), 'thrust_per_rotor_n': thrust, 'thrust_coefficient': ct,
               'inflow_ratio': lam, 'induced_velocity_m_s': lam_i * tip,
               'collective_deg': math.degrees(theta75 + tan_d3 * (coning - precone)), 'cyclic_long_deg': -math.degrees(t1s), 'cyclic_lat_deg': math.degrees(t1c),
               'coning_deg': math.degrees(coning), 'a1_deg': -math.degrees(free.real), 'b1_deg': -math.degrees(free.imag),
               'induced_power_w': induced * rotors, 'profile_power_w': profile * rotors, 'parasite_power_w': parasite * rotors,
               'main_rotor_torque_nm': main / omega, 'tail_power_w': 0.0, 'tail_thrust_n': 0.0}
        if tail:
            tt = main / omega / arm
            mu_t = V / (omega_t * Rt)
            ct_t = tt / (rho * At * (omega_t * Rt)**2)
            lam_t = _glauert(ct_t, mu_t, 0.0, math.sqrt(ct_t / 2))
            row['tail_thrust_n'] = tt
            row['tail_power_w'] = KAPPA * tt * lam_t * omega_t * Rt + tail_profile0 * (1 + PROFILE_K * mu_t**2)
        row['power_w'] = main * rotors + row['tail_power_w']
        row['tail_share_pct'] = row['tail_power_w'] / row['power_w'] * 100
        # retreating tip at ψ = 270° (no 1/rev flapping relative to the shaft), reverse-flow region, advancing tip
        row['retreating_tip_aoa_deg'] = math.degrees(theta75 + 0.25 * ttw - t1s - lam / max(1 - mu, 1e-3))
        row['reverse_flow_pct'] = mu**2 / 4 * 100
        row['advancing_tip_mach'] = (tip + V) / SPEED_OF_SOUND
        limits = []
        if h['control'] != 'fixed' and not cmin <= row['collective_deg'] <= cmax:
            limits.append('collective')
        if h['control'] == 'collective_cyclic' and math.hypot(row['cyclic_long_deg'], row['cyclic_lat_deg']) > cyclic_max:
            limits.append('cyclic')
        row['limits'] = limits
        rows.append(row)
    return {'rows': rows, 'twist_per_radius_deg': math.degrees(ttw), 'interference': interference, 'rotors': rotors,
            'tip_speed_m_s': tip}


def drive(vehicle, rotor_rpm, head=None):
    """Electric drive of a helicopter-type vehicle: one motor per main rotor (the tail rotor geared to the main one)
    through a reduction gear, with the drone's motor and battery records (``nova.physics.drone``). With no gear ratio
    given, the motor turns at 85 % of its no-load speed on the pack's nominal voltage (headroom for the governor)."""
    drv = (head or {}).get('drive') or {}
    motor, battery = vehicle['motor'], vehicle['battery']
    ratio = drv.get('gear_ratio')
    estimated = ratio is None
    if estimated:
        ratio = 0.85 * motor['kv_rpm_per_v'] * battery['open_circuit_v'] / rotor_rpm
    ratio = _num({'g': ratio}, 'g', 0.05, 1000.0, 'Gear ratio')
    efficiency = _num(drv, 'gear_efficiency', 0.5, 1.0, 'Gear efficiency', 0.95)
    return {'gear_ratio': ratio, 'gear_efficiency': efficiency, 'motors': max(len(vehicle['rotors']), 1),
            'motor_rpm': rotor_rpm * ratio, 'ratio_estimated': estimated}


def electric(rows, vehicle, drv):
    """Electrical power, battery current, throttle, endurance and range of each trimmed row (in place); a row the motor
    or the battery cannot supply gets the 'power' limit."""
    from . import drone
    motor = vehicle['motor']
    omega = drv['motor_rpm'] * math.pi / 30
    for row in rows:
        shaft = row['power_w'] / drv['gear_efficiency'] / drv['motors']
        state = drone.motor_state(motor, drv['motor_rpm'], shaft / omega)
        electrical = drv['motors'] * state['electrical_power_w'] / vehicle['esc_efficiency'] + vehicle['avionics_power_w']
        try:
            battery = drone.battery_state(vehicle['battery'], electrical)
            minutes = float(drone.endurance_minutes(vehicle['battery'], electrical))
            throttle = state['voltage_v'] / battery['voltage_v']
        except drone.DroneError:
            battery, minutes, throttle = None, 0.0, math.inf
        row.update(electrical_power_w=electrical, motor_current_a=state['current_a'], motor_efficiency=state['motor_efficiency'],
                   battery_current_a=battery['current_a'] if battery else None, throttle=throttle if battery else None,
                   endurance_min=minutes, range_km=row['speed_m_s'] * minutes * 60 / 1000)
        if throttle > 1.0 or state['current_a'] > motor['max_current_a']:
            row['limits'] = row['limits'] + ['power']
    return rows


def forward_performance(rotor, head, mass_kg, layout, vehicle, density=1.225, speeds=None, base=None):
    """Trim, power and battery performance at the given speeds, and a fine sweep from hover to μ = 0.5 for the envelope:
    minimum power, best endurance and best range speeds, the top speed within the collective, cyclic and power limits."""
    base = base or analyse(rotor, head, mass_kg, layout, None, density)
    drag = vehicle.get('drag_area_m2', 0.0)
    tip = base['values']['tip_speed_m_s']
    top = max(MU_SWEEP * tip, *(speeds or [0.0]))
    sweep = trim_forward(rotor, head, mass_kg, layout, drag, density, np.linspace(0.0, top, 61).tolist(), base)
    rows = trim_forward(rotor, head, mass_kg, layout, drag, density, speeds, base)['rows']
    drv = drive(vehicle, base['values']['rotor_rpm'], head)
    curve = electric(sweep['rows'], vehicle, drv)
    electric(rows, vehicle, drv)
    hover = curve[0]
    notes = []
    blocked = next((x for x in curve if x['limits']), None)
    if blocked is None:
        top_speed = curve[-1]['speed_m_s']
        notes.append(f'No collective, cyclic or power limit up to μ = {MU_SWEEP:g} ({top_speed:.3g} m/s), the end of the sweep')
    elif blocked is hover:
        top_speed = None
        notes.append(f'Hover is outside the {" and ".join(hover["limits"])} limit: no trimmed level flight')
    else:
        top_speed = curve[curve.index(blocked) - 1]['speed_m_s']
        notes.append(f'Top speed {top_speed:.3g} m/s: above it the {" and ".join(blocked["limits"])} limit is reached')
    reach = [x for x in curve if top_speed is not None and x['speed_m_s'] <= top_speed]
    min_power = min(reach or curve, key=lambda x: x['power_w'])
    best_end = max(reach, key=lambda x: x['endurance_min'], default=None)
    best_range = max((x for x in reach if x['speed_m_s'] > 0), key=lambda x: x['range_km'], default=None)
    stall = next((x for x in curve if x['retreating_tip_aoa_deg'] > STALL_ANGLE_DEG), None)
    mach = next((x for x in curve if x['advancing_tip_mach'] > ADVANCING_MACH), None)
    if stall and top_speed is not None and stall['speed_m_s'] <= top_speed:
        notes.append(f'Retreating blade: the tip angle of attack passes {STALL_ANGLE_DEG:g}° near {stall["speed_m_s"]:.3g} m/s '
                     f'(μ {stall["mu"]:.2f}), stall of the retreating blade likely (uniform-inflow estimate)')
    if mach and top_speed is not None and mach['speed_m_s'] <= top_speed:
        notes.append(f'Advancing tip Mach number above {ADVANCING_MACH:g} from {mach["speed_m_s"]:.3g} m/s: the drag rise is not modelled')
    if top_speed is not None and top_speed / tip > 0.35:
        notes.append(f'Top speed at μ {top_speed / tip:.2f}: the uniform-inflow closed form loses accuracy beyond μ ≈ 0.35 '
                     f'(reverse flow over {(top_speed / tip)**2 / 4 * 100:.1f} % of the disk)')
    if drv['ratio_estimated']:
        notes.append(f'Gear ratio {drv["gear_ratio"]:.3g}:1 chosen for the motor at 85 % of its no-load speed ({drv["motor_rpm"]:.0f} rpm): '
                     'give the real one in Drivetrain')
    if layout == 'coaxial':
        notes.append(f'Coaxial pair: induced power ×{COAXIAL_INTERFERENCE} at every speed (the hover value); at speed the wakes '
                     'separate and the real penalty is smaller')
    elif layout == 'tandem':
        notes.append(f'Tandem: induced power ×{sweep["interference"]:.3f} from the disk overlap at every speed; the rear rotor in the '
                     'front rotor\'s downwash in forward flight is not modelled')
    summary = {
        'hover_shaft_power_w': hover['power_w'], 'hover_electrical_power_w': hover['electrical_power_w'],
        'hover_tail_power_w': hover['tail_power_w'], 'hover_endurance_min': hover['endurance_min'], 'hover_throttle': hover['throttle'],
        'min_power_speed_m_s': min_power['speed_m_s'], 'min_power_w': min_power['power_w'],
        'best_endurance_speed_m_s': best_end['speed_m_s'] if best_end else None,
        'best_endurance_min': best_end['endurance_min'] if best_end else None,
        'best_range_speed_m_s': best_range['speed_m_s'] if best_range else None,
        'best_range_km': best_range['range_km'] if best_range else None,
        'max_speed_m_s': top_speed, 'max_speed_limit': blocked['limits'] if blocked else [],
        'retreating_stall_speed_m_s': stall['speed_m_s'] if stall else None,
        'gear_ratio': drv['gear_ratio'], 'gear_efficiency': drv['gear_efficiency'], 'motor_rpm': drv['motor_rpm'],
        'twist_per_radius_deg': sweep['twist_per_radius_deg'], 'profile_factor': PROFILE_K, 'drag_area_m2': drag,
    }
    return {'rows': rows, 'curve': curve, 'summary': summary, 'notes': notes}
