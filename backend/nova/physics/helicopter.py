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
    for key in ('tail', 'coaxial', 'tandem', 'flybar', 'support'):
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

    # coning: aerodynamic flap moment of the trimmed blade, centrifugal stiffness, spring towards the precone
    precone = math.radians(_num(h, 'precone_deg', -5.0, 15.0, 'Precone'))
    moment = 0.5 * rho * a * omega**2 * (float(np.trapezoid(c * (theta75 + twist) * r**2 * (r - x0), r)) - lam * R * k['flap_lambda'])
    if teeter:
        coning = precone
    else:
        coning = (moment + k_beta * precone) / (I_flap * omega**2 * nu2_eff)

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
        'collective_hover_deg': math.degrees(theta75), 'inflow_ratio': lam, 'hover_power_w': power, 'main_rotor_torque_nm': torque,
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
    return {'values': values, 'flapping': flapping, 'mixing': mixing, 'tail': tail, 'flybar': flybar, 'ground_resonance': resonance,
            'geometry': {'radius_m': R, 'blades': N, 'flap_hinge_m': x0, 'lag_hinge_m': lag_offset * R, 'precone_deg': math.degrees(precone),
                         'mast_height_m': mast, 'layout': layout, 'hub_type': h['hub_type'],
                         'coaxial_spacing_m': (h['coaxial'].get('spacing_m') or 0.2 * R) if layout == 'coaxial' else None,
                         'tandem_separation_m': (h['tandem'].get('separation_m') or 1.7 * R) if layout == 'tandem' else None,
                         'tail_radius_m': tail['radius_m'] if tail else None, 'tail_arm_m': tail['arm_m'] if tail else None},
            'notes': notes}
