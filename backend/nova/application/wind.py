"""Wind-turbine project sections: site and turbine (System), drivetrain, power curve and energy (Power).

One ``wind`` record per simulation (version) holds the site (Weibull wind measured at a height, shear, air density,
IEC class) and the power settings (rated power, speed limits, drivetrain efficiencies, losses, optional costs). The
rotor is the HAWT or VAWT specification of the version (the Rotor section). Runs are fast and not stored.

Site: the Weibull scale measured at ``measurement_height_m`` moves to the hub height with the power-law shear,
A_hub = A (h_hub / h)^α (the shape k is kept); mean speed A Γ(1 + 1/k), power density ½ ρ A³ Γ(1 + 3/k); hours per
1 m/s bin from the Weibull distribution. IEC 61400-1 classes: reference speeds 50 / 42.5 / 37.5 m/s for I / II / III, the
annual mean at hub height at most 0.2 V_ref; turbulence categories A+ 0.18, A 0.16, B 0.14, C 0.12.

Power: the Cp–λ curve of the rotor, the variable-speed strategy (optimum λ between the speed limits, rotor power capped
so that the electrical power reaches the rated value: pitch-regulated above rated), the drivetrain as constant mechanical
and generator efficiencies, the annual energy under the hub-height Weibull with availability and losses, the capacity
factor and, with the costs given, the levelised cost (capital recovery factor r(1+r)^n / ((1+r)^n − 1)).
"""
import copy
import math

import numpy as np

from nova.application import wind_control
from nova.blocks import economics, performance
from nova.physics import rotors

IEC_REFERENCE = {'I': 50.0, 'II': 42.5, 'III': 37.5}
IEC_TURBULENCE = {'A+': 0.18, 'A': 0.16, 'B': 0.14, 'C': 0.12}


class WindServiceError(ValueError):
    pass


def default():
    return {'site': {'weibull_a_m_s': 7.5, 'weibull_k': 2.0, 'measurement_height_m': 30.0, 'hub_height_m': 30.0,
                     'shear_exponent': 0.14, 'air_density_kg_m3': 1.225, 'turbine_class': 'III', 'turbulence_category': 'A'},
            'power': {'rated_power_w': 10000.0, 'cut_in_m_s': 3.0, 'cut_out_m_s': 25.0, 'rpm_min': 0.0, 'rpm_max': None,
                      'mechanical_efficiency': 0.96, 'generator_efficiency': 0.96, 'availability': 0.97, 'losses': 0.05,
                      'capital_cost': None, 'opex_per_year': None, 'discount_rate': 0.06, 'lifetime_years': 20},
            'dynamics': copy.deepcopy(wind_control.DYNAMICS),
            'acoustics': {'wind_speed_m_s': 8.0, 'tripped': False, 'trailing_edge_thickness_pct': 0.0,
                          'receptor_distances_m': [100, 200, 300, 500, 800]}}


def _number(group, key, low, high, name=None):
    value = group.get(key)
    if value is None or isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
        raise WindServiceError(f'{name or key} must be a number in {low:g}–{high:g}')
    return float(value)


def _turbine_spec(spec):
    spec = rotors.merged(copy.deepcopy(spec))
    if spec['kind'] not in ('hawt', 'vawt'):
        raise WindServiceError('The wind sections need a wind-turbine version (HAWT or VAWT)')
    return spec


def _hub_weibull(config):
    s = {**default()['site'], **(config.get('site') or {})}
    A = _number(s, 'weibull_a_m_s', 0.5, 30.0, 'Weibull scale')
    k = _number(s, 'weibull_k', 0.5, 10.0, 'Weibull shape')
    measured = _number(s, 'measurement_height_m', 1.0, 300.0, 'Measurement height')
    hub = _number(s, 'hub_height_m', 1.0, 300.0, 'Hub height')
    alpha = _number(s, 'shear_exponent', 0.0, 0.6, 'Shear exponent')
    return s, A * (hub / measured) ** alpha, k, alpha, hub, measured


def site(spec, config):
    """Wind at hub height, its distribution, shear profile and the IEC class check."""
    _turbine_spec(spec)
    s, A, k, alpha, hub, measured = _hub_weibull(config)
    rho = _number(s, 'air_density_kg_m3', 0.5, 1.5, 'Air density')
    p = {**default()['power'], **(config.get('power') or {})}
    mean = A * math.gamma(1 + 1 / k)
    density = 0.5 * rho * A**3 * math.gamma(1 + 3 / k)
    cdf = lambda v: 1 - math.exp(-((max(v, 0.0) / A) ** k))  # noqa: E731
    bins = [{'wind_speed_m_s': float(v), 'hours_per_year': 8760 * (cdf(v + 0.5) - cdf(v - 0.5))} for v in range(0, 31)]
    cut_in, cut_out = float(p.get('cut_in_m_s') or 3.0), float(p.get('cut_out_m_s') or 25.0)
    operating = 8760 * (cdf(cut_out) - cdf(cut_in))
    profile = [{'height_m': float(z), 'mean_wind_m_s': mean * (z / hub) ** alpha} for z in np.linspace(0.25 * hub, 2.0 * hub, 15)]
    cls, cat = s.get('turbine_class', 'III'), s.get('turbulence_category', 'A')
    if cls not in IEC_REFERENCE or cat not in IEC_TURBULENCE:
        raise WindServiceError('Turbine class I, II or III and turbulence category A+, A, B or C')
    limit = 0.2 * IEC_REFERENCE[cls]
    values = {'hub_height_m': hub, 'weibull_a_hub_m_s': A, 'weibull_k': k, 'mean_wind_hub_m_s': mean, 'power_density_w_m2': density,
              'hours_operating': operating, 'reference_speed_m_s': IEC_REFERENCE[cls], 'class_mean_limit_m_s': limit,
              'class_mean_margin_m_s': limit - mean, 'turbulence_reference': IEC_TURBULENCE[cat], 'air_density_kg_m3': rho}
    notes = [f'Weibull measured at {measured:g} m moved to the hub height {hub:g} m with the power-law shear α = {alpha:g}.',
             f'IEC 61400-1 class {cls}{cat}: annual mean at hub height at most {limit:g} m/s, V_ref {IEC_REFERENCE[cls]:g} m/s, '
             f'I_ref {IEC_TURBULENCE[cat]:g}.']
    if mean > limit:
        notes.append(f'The mean wind {mean:.2f} m/s exceeds class {cls}: choose a stronger class')
    return {'values': values, 'bins': bins, 'profile': profile, 'notes': notes}


def power(spec, config):
    """Power curve, annual energy and (with costs) the levelised cost of energy."""
    spec = _turbine_spec(spec)
    s, A, k, _, _, _ = _hub_weibull(config)
    p = {**default()['power'], **(config.get('power') or {})}
    rated = _number(p, 'rated_power_w', 10.0, 2e7, 'Rated power')
    eta = _number(p, 'mechanical_efficiency', 0.5, 1.0, 'Mechanical efficiency') * _number(p, 'generator_efficiency', 0.5, 1.0,
                                                                                            'Generator efficiency')
    availability = _number(p, 'availability', 0.0, 1.0, 'Availability')
    losses = _number(p, 'losses', 0.0, 0.5, 'Losses')
    spec['fluid'] = {**spec.get('fluid', {}), 'density_kg_m3': float(s.get('air_density_kg_m3') or 1.225)}
    try:
        curve = rotors.performance_curve(spec, variable='tip_speed_ratio', points=25)
        table = {'rows': curve['rows']}
        strategy = performance.operating_strategy({'config': {
            'tip_speed_ratio': None, 'rated_power_w': rated / eta, 'rpm_min': float(p.get('rpm_min') or 0.0),
            'rpm_max': p.get('rpm_max'), 'cut_in_m_s': float(p.get('cut_in_m_s') or 3.0), 'cut_out_m_s': float(p.get('cut_out_m_s') or 25.0),
            'points': 45}}, {'spec': spec, 'table': table})
    except (ValueError, KeyError) as exc:
        raise WindServiceError(str(exc)) from exc
    rows = []
    cdf = lambda v: 1 - math.exp(-((max(v, 0.0) / A) ** k))  # noqa: E731
    schedule = [r for r in strategy['table']['rows'] if 'power_w' in r]
    for r in schedule:
        rows.append({**{key: r[key] for key in ('wind_speed_m_s', 'rpm', 'tip_speed_ratio', 'region', 'CP')},
                     'rotor_power_w': r['power_w'], 'power_w': r['power_w'] * eta})
    try:
        energy = economics.annual_energy({'config': {'mean_wind_m_s': A * math.gamma(1 + 1 / k), 'weibull_k': k, 'availability': availability,
                                                     'losses': losses}}, {'table': {'rows': [{'wind_speed_m_s': r['wind_speed_m_s'],
                                                                                              'power_w': r['power_w']} for r in rows]}})
    except (ValueError, KeyError) as exc:
        raise WindServiceError(str(exc)) from exc
    speeds = np.array([r['wind_speed_m_s'] for r in rows])
    electrical = np.array([r['power_w'] for r in rows])
    by_bin = []
    for v in range(0, 31):
        if speeds.size and speeds[0] <= v <= speeds[-1]:
            hours = 8760 * (cdf(v + 0.5) - cdf(v - 0.5))
            by_bin.append({'wind_speed_m_s': float(v), 'energy_kwh': float(np.interp(v, speeds, electrical)) * hours / 1000
                           * availability * (1 - losses)})
    aep = energy['values']['aep_kwh']
    values = {'aep_mwh': aep / 1000, 'capacity_factor': aep / (rated / 1000 * 8760), 'rated_power_w': rated,
              'cp_max': max((r.get('CP') or 0) for r in curve['rows'] if r.get('state') == 'succeeded'),
              'optimum_tip_speed_ratio': curve['optimum'][curve['variable']] if curve.get('optimum') else None,
              'rated_wind_speed_m_s': strategy['values'].get('rated_wind_speed_m_s'), 'drivetrain_efficiency': eta,
              'full_load_hours': aep / (rated / 1000)}
    notes = [*strategy['notes'], *energy['notes'],
             f'Drivetrain: constant efficiency {eta:.3f} (mechanical × generator); rotor power capped at {rated / eta / 1000:.4g} kW '
             f'so that the electrical power reaches the rated {rated / 1000:.4g} kW (pitch regulated above rated).']
    capital, opex = p.get('capital_cost'), p.get('opex_per_year')
    if capital is not None and opex is not None:
        r_, n_ = _number(p, 'discount_rate', 0.0, 0.3, 'Discount rate'), _number(p, 'lifetime_years', 1.0, 60.0, 'Lifetime')
        crf = r_ * (1 + r_) ** n_ / ((1 + r_) ** n_ - 1) if r_ > 0 else 1 / n_
        values['capital_recovery_factor'] = crf
        values['lcoe_per_mwh'] = (float(capital) * crf + float(opex)) / (aep / 1000)
        notes.append('Levelised cost: (capital × capital recovery factor + yearly O&M) / annual energy, in the currency of the costs.')
    values = {key: (float(v) if isinstance(v, (int, float, np.floating)) and not isinstance(v, bool) else v) for key, v in values.items()}
    return {'values': values, 'rows': rows, 'energy_by_bin': by_bin,
            'cp_curve': [{'tip_speed_ratio': r['tip_speed_ratio'], 'CP': r['CP']} for r in curve['rows'] if r.get('state') == 'succeeded'],
            'notes': notes}


def dynamics(spec, config, cancelled=None):
    """Control of a HAWT in reference winds (``nova.application.wind_control``): the PI or LQR pitch controller, its
    margins and poles, and the response to every enabled reference wind."""
    return _control('dynamics', spec, config, cancelled)


def dynamics_preview(spec, config, cancelled=None):
    """The same run while tuning, not stored."""
    return _control('dynamics', spec, config, cancelled)


def dynamics_design(spec, config, cancelled=None):
    """The controller alone (gains, LQR matrices, margins and poles), without simulating: updated as the user tunes."""
    return _control('design', spec, config, cancelled)


def _control(name, spec, config, cancelled):
    spec = _turbine_spec(spec)
    if spec['kind'] != 'hawt':
        raise WindServiceError('The control design applies to horizontal-axis turbines (the VAWT dynamics are planned)')
    try:
        return getattr(wind_control, name)(spec, config, cancelled)
    except wind_control.ControlServiceError as exc:
        raise WindServiceError(str(exc)) from exc


ACOUSTICS = {'wind_speed_m_s': 8.0, 'tripped': False, 'trailing_edge_thickness_pct': 0.0, 'receptor_distances_m': [100, 200, 300, 500, 800]}


def acoustics(spec, config):
    """Broadband self-noise of a HAWT rotor (Brooks, Pope and Marcolini, NASA RP-1218) at one wind speed and the design
    tip-speed ratio: the apparent sound power level as in IEC 61400-11 (microphone on the ground downwind at
    R₀ = H + D/2, L_WA = L_Aeq − 6 + 10 log₁₀(4π R₁²)), the spectrum and its sources there, the level around the turbine
    on the ground and against distance (spherical spreading over the hemisphere, ground reflection +6 dB on a hard board,
    no air absorption). The low-frequency rotor tones (blade passing well below 20 Hz) are not computed."""
    from nova.physics import broadband
    spec = _turbine_spec(spec)
    if spec['kind'] != 'hawt':
        raise WindServiceError('Noise is available for horizontal-axis turbines; the VAWT model is planned')
    a = {**ACOUSTICS, **(config.get('acoustics') or {})}
    s = {**default()['site'], **(config.get('site') or {})}
    V = _number(a, 'wind_speed_m_s', 2.0, 30.0, 'Wind speed')
    te = _number(a, 'trailing_edge_thickness_pct', 0.0, 5.0, 'Trailing-edge thickness')
    H = _number(s, 'hub_height_m', 1.0, 300.0, 'Hub height')
    rho = float(s.get('air_density_kg_m3') or 1.225)
    tsr = float(spec['operating'].get('tip_speed_ratio') or spec['geometry'].get('design_tsr') or 7.0)
    spec['operating'] = {**spec['operating'], 'velocity_m_s': V, 'tip_speed_ratio': tsr}
    spec['fluid'] = {**spec.get('fluid', {}), 'density_kg_m3': rho}
    try:
        result = rotors.analyze(spec)
    except ValueError as exc:
        raise WindServiceError(str(exc)) from exc
    st = [x for x in result['stations'] if x.get('solved', True)]
    R = float(spec['geometry']['radius_m'])
    B = int(spec['geometry']['blades'])
    rpm = tsr * V / R * 30 / math.pi
    r = np.array([x['radius_m'] for x in st])
    edges = np.concatenate([[r[0] - 0.5 * (r[1] - r[0])], 0.5 * (r[1:] + r[:-1]), [min(R, r[-1] + 0.5 * (r[-1] - r[-2]))]])
    alpha = np.array([x['alpha_deg'] for x in st])
    # zero-lift angle from the local lift slope (thin aerofoil, 2π per radian): α₀ = α − c_l / 2π
    alpha0 = alpha - np.degrees(np.array([x['cl'] for x in st]) / (2 * math.pi))
    sections = {'r': r, 'dr': np.diff(edges), 'chord': np.array([x['chord_m'] for x in st]),
                'pitch': np.radians(np.array([x['phi_deg'] for x in st]) - alpha),
                'W': np.array([x['relative_velocity_m_s'] for x in st])[:, None], 'alpha_geo': alpha[:, None],
                'alpha_aero': (alpha - alpha0)[:, None]}
    tripped = bool(a.get('tripped'))

    def at(observer):
        total, sources = broadband.rotor_spectrum(sections, observer, rpm, B, tripped=tripped, te_thickness_ratio=te / 100, azimuths=16)
        return total, sources

    # rotor frame: axis z along the wind (downwind), x up, y across; the observer on the ground at a horizontal
    # distance d in the direction β from downwind is at (−H, d sin β, d cos β) from the hub; +6 dB for the ground board
    R0 = H + R
    ref = np.array([-H, 0.0, R0])
    total, sources = at(ref)
    level = broadband.overall(total, weighted=True) + 6.0
    slant = float(np.linalg.norm(ref))
    sound_power = level - 6.0 + 10 * math.log10(4 * math.pi * slant**2)
    around = []
    for beta in range(0, 361, 30):
        b = math.radians(beta)
        t, _ = at(np.array([-H, R0 * math.sin(b), R0 * math.cos(b)]))
        around.append({'angle_deg': float(beta), 'overall_dba': broadband.overall(t, weighted=True) + 6.0})
    by_distance = [{'distance_m': float(d), 'overall_dba': sound_power - 10 * math.log10(2 * math.pi * (d**2 + H**2))}
                   for d in a.get('receptor_distances_m') or ACOUSTICS['receptor_distances_m']]
    src = {k: broadband.overall(v, weighted=True) + 6.0 for k, v in sources.items()}
    dominant = max(src, key=src.get) if src else None
    values = {'wind_speed_m_s': V, 'rpm': rpm, 'tip_speed_ratio': tsr, 'tip_speed_m_s': tsr * V, 'reference_distance_m': R0,
              'reference_level_dba': level, 'sound_power_dba': sound_power, 'dominant_source': dominant,
              'blade_passing_hz': B * rpm / 60}
    notes = [f'{V:g} m/s at the hub, λ = {tsr:g}, {rpm:.1f} rpm: broadband self-noise of the blade sections by Brooks, Pope and '
             'Marcolini (NASA RP-1218) from the BEMT loading; tip vortex with a square tip.',
             f'IEC 61400-11 position: on the ground {R0:.0f} m downwind (hub height + radius), hard board (+6 dB); apparent sound '
             'power L_WA = L_Aeq − 6 + 10 log₁₀(4π R₁²).',
             *(['Laminar vortex shedding dominates with a natural boundary layer; on a real rotor the turbulent inflow and the blade '
                'roughness often trip it: the tripped boundary layer gives the other bound.'] if dominant == 'laminar_shedding' else []),
             'Not modelled: inflow-turbulence noise (often the largest source at low frequency on large rotors), the tower '
             'passage, air absorption and the terrain; the zero-lift angle from a 2π lift slope.']
    return {'values': values, 'spectrum': {'bands': [{'frequency_hz': float(f), 'spl_db': float(v) + 6.0} for f, v in zip(broadband.BANDS_HZ, total)],
                                           'tones': [], 'sources': {k: float(v) for k, v in src.items()}},
            'around': around, 'by_distance': by_distance, 'notes': notes}


def apply_optimum(spec, config, block_settings, optimum_spec):
    """The optimum of the LCOE workflow: the rotor changes go to the version's rotor (Design flow); the site and power
    settings of the record are unchanged (the template has its own economics blocks)."""
    from nova.application import optimum
    return {'config': config, 'applied': [], 'skipped': [f'{b}:{p}' for b, s in (block_settings or {}).items() for p in s],
            'spec_changes': optimum.spec_changes(spec, optimum_spec), 'notes': []}
