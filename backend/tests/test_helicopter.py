import math

import numpy as np
import pytest

from nova.application import drone
from nova.physics import helicopter

R = 8.18


def uh60_like():
    r = np.linspace(0.15 * R, R, 20)
    return {'radius_m': R, 'blades': 4, 'stations': [{'radius_m': x, 'chord_m': 0.53, 'twist_deg': -18 * (x / R - 0.75)} for x in r]}


def test_articulated_rotor_matches_textbook_values():
    out = helicopter.analyse(uh60_like(), {'rpm': 258, 'flap_hinge_offset_pct': 4.66, 'blade_mass_kg': 116}, 7500, 'single')
    v = out['values']
    # ν_β² = 1 + 3e / (2(1 − e)) for a uniform blade: 1.036/rev for e = 4.66 %
    assert v['flap_frequency_per_rev'] == pytest.approx(math.sqrt(1 + 1.5 * 0.0466 / (1 - 0.0466)), rel=1e-6)
    # flapping lags the cyclic by a little less than 90° when ν > 1
    assert 80 < v['flap_phase_lag_deg'] < 90
    assert 0.6 < v['figure_of_merit'] < 0.8
    assert 5 < out['tail']['power_share_pct'] < 15
    assert v['control_power_nm_per_deg'] > 0


def test_flap_spring_and_teetering():
    base = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116}, 7500)
    stiff = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116, 'flap_spring_nm_per_rad': 2e5}, 7500)
    assert stiff['values']['flap_frequency_per_rev'] > base['values']['flap_frequency_per_rev']
    assert stiff['values']['hub_stiffness_nm_per_rad'] > base['values']['hub_stiffness_nm_per_rad']
    two = {**uh60_like(), 'blades': 2}
    teeter = helicopter.analyse(two, {'rpm': 258, 'blade_mass_kg': 116, 'hub_type': 'teetering', 'precone_deg': 2.5}, 3000)
    assert teeter['values']['flap_frequency_per_rev'] == pytest.approx(1.0)
    assert teeter['values']['coning_deg'] == pytest.approx(2.5)
    assert teeter['values']['flap_phase_lag_deg'] == pytest.approx(90.0)
    with pytest.raises(helicopter.HelicopterError):
        helicopter.analyse(uh60_like(), {'hub_type': 'teetering'}, 3000)


def test_layouts_and_ground_resonance():
    coax = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116}, 7500, 'coaxial')
    assert coax['tail'] is None
    far = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116, 'tandem': {'separation_m': 2.1 * R}}, 7500, 'tandem')
    close = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116, 'tandem': {'separation_m': 1.2 * R}}, 7500, 'tandem')
    assert close['values']['hover_power_w'] > far['values']['hover_power_w']
    soft = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116, 'support': {'body_frequency_hz': 2.0}}, 7500)
    assert soft['values']['lag_frequency_per_rev'] < 1
    assert any('Ground resonance' in n for n in soft['notes'])


def test_swashplate_mixing_and_flybar():
    out = helicopter.analyse(uh60_like(), {'rpm': 258, 'blade_mass_kg': 116, 'control_phase_deg': 0.0,
                                           'flybar': {'enabled': True}}, 7500)
    assert [m['azimuth_deg'] for m in out['mixing']] == [0.0, 120.0, 240.0]
    assert out['mixing'][0]['longitudinal'] == pytest.approx(1.0)
    assert any('cross-couple' in n for n in out['notes'])
    assert out['flybar']['time_constant_s'] > 0 and out['flybar']['rate_damping_nms'] > 0


def test_drone_rotor_head_action():
    config = drone.default()
    config['propeller']['source'] = 'parametric'
    config['vehicle']['configuration'] = 'quad_x'
    with pytest.raises(drone.DroneServiceError):
        drone.rotor_head(config)
    config['vehicle']['configuration'] = 'single'
    out = drone.rotor_head(config)
    assert out['values']['layout'] == 'single' and out['tail'] is not None and out['flapping']


UH60_HEAD = {'rpm': 258, 'flap_hinge_offset_pct': 4.66, 'blade_mass_kg': 116, 'collective_max_deg': 20, 'cyclic_max_deg': 12}
SPEEDS = [10.0 * k for k in range(9)]   # 0–80 m/s, μ up to 0.36


def test_forward_trim_power_bucket_and_controls():
    out = helicopter.trim_forward(uh60_like(), UH60_HEAD, 7500, 'single', 2.3, 1.225, SPEEDS)
    rows = out['rows']
    hover = rows[0]
    base = helicopter.analyse(uh60_like(), UH60_HEAD, 7500, 'single')
    # hover row is the hover trim of analyse(): same collective and the same total power (main + tail)
    assert hover['collective_deg'] == pytest.approx(base['values']['collective_hover_deg'], abs=1e-9)
    assert hover['power_w'] == pytest.approx(base['values']['hover_power_w'], rel=1e-6)
    # Glauert inflow in hover: λ_h = √(C_T/2)
    assert hover['inflow_ratio'] == pytest.approx(math.sqrt(hover['thrust_coefficient'] / 2), rel=1e-9)
    # the classic bucket: minimum power between hover and the top speed, near 70–90 kt for this rotor and f = 2.3 m²
    power = [r['power_w'] for r in rows]
    low = int(np.argmin(power))
    assert 0 < low < len(rows) - 1
    assert 30 <= rows[low]['speed_m_s'] <= 50
    assert power[low] < 0.65 * power[0]
    # induced falls, profile and parasite grow with speed
    assert all(b['induced_power_w'] < a['induced_power_w'] for a, b in zip(rows, rows[1:]))
    assert all(b['profile_power_w'] > a['profile_power_w'] for a, b in zip(rows, rows[1:]))
    assert rows[-1]['parasite_power_w'] > rows[-1]['induced_power_w']
    # forward cyclic grows with speed; the collective dips through the bucket and rises again at high speed
    cyclic = [r['cyclic_long_deg'] for r in rows]
    assert cyclic[0] == pytest.approx(0.0) and all(b > a for a, b in zip(cyclic, cyclic[1:]))
    collective = [r['collective_deg'] for r in rows]
    assert min(collective) < collective[0] - 1 and collective[-1] > min(collective) + 1
    assert all(r['cyclic_lat_deg'] > 0 for r in rows[1:])                 # against the coning (towards the retreating side)
    # tip-path plane tilt balances the drag: tan α = D / W
    r60 = rows[6]
    assert math.tan(math.radians(r60['tilt_deg'])) == pytest.approx(0.5 * 1.225 * 60**2 * 2.3 / (7500 * helicopter.G), rel=1e-9)
    # flapping held at hover cyclic equals the trim cyclic for ν_β ≈ 1 (equivalence of flapping and feathering)
    assert r60['a1_deg'] == pytest.approx(r60['cyclic_long_deg'], rel=0.25)
    # the tail rotor share drops from hover to the bucket
    assert rows[low]['tail_share_pct'] < 0.5 * hover['tail_share_pct']
    assert rows[-1]['advancing_tip_mach'] > rows[0]['advancing_tip_mach']


def test_forward_coaxial_and_tandem_factors():
    single = helicopter.trim_forward(uh60_like(), UH60_HEAD, 7500, 'single', 2.3, 1.225, [40.0])['rows']
    coax = helicopter.trim_forward(uh60_like(), UH60_HEAD, 7500, 'coaxial', 2.3, 1.225, [40.0])
    assert coax['interference'] == pytest.approx(helicopter.COAXIAL_INTERFERENCE)
    for row in coax['rows']:
        assert row['tail_power_w'] == 0.0
        # two rotors at half the thrust each, the induced power of the pair × 1.2808
        ideal = 2 * helicopter.KAPPA * row['thrust_per_rotor_n'] * row['induced_velocity_m_s']
        assert row['induced_power_w'] == pytest.approx(helicopter.COAXIAL_INTERFERENCE * ideal, rel=1e-9)
    assert coax['rows'][0]['induced_power_w'] < single[0]['induced_power_w']
    close = helicopter.trim_forward(uh60_like(), {**UH60_HEAD, 'tandem': {'separation_m': 1.2 * R}}, 7500, 'tandem', 2.3, 1.225, [40.0])
    far = helicopter.trim_forward(uh60_like(), {**UH60_HEAD, 'tandem': {'separation_m': 2.1 * R}}, 7500, 'tandem', 2.3, 1.225, [40.0])
    assert far['interference'] == pytest.approx(1.0) and close['interference'] > 1.05
    for a, b in zip(close['rows'], far['rows']):
        assert a['induced_power_w'] == pytest.approx(close['interference'] * b['induced_power_w'], rel=1e-9)
        assert a['profile_power_w'] == pytest.approx(b['profile_power_w'])


def test_forward_limits_and_retreating_blade():
    tight = helicopter.trim_forward(uh60_like(), {**UH60_HEAD, 'cyclic_max_deg': 3.0}, 7500, 'single', 2.3, 1.225, SPEEDS)['rows']
    assert not tight[0]['limits'] and 'cyclic' in tight[-1]['limits']
    rows = helicopter.trim_forward(uh60_like(), UH60_HEAD, 7500, 'single', 2.3, 1.225, SPEEDS)['rows']
    assert rows[-1]['retreating_tip_aoa_deg'] > rows[0]['retreating_tip_aoa_deg']
    assert rows[-1]['reverse_flow_pct'] == pytest.approx(rows[-1]['mu']**2 / 4 * 100)
    with pytest.raises(helicopter.HelicopterError):
        helicopter.trim_forward(uh60_like(), UH60_HEAD, 7500, 'single', 2.3, 1.225, [-1.0])


def test_drone_rotor_head_forward_performance():
    config = drone.default()
    config['propeller']['source'] = 'parametric'
    config['vehicle']['configuration'] = 'single'
    out = drone.rotor_head(config)
    rows, s = out['forward'], out['forward_summary']
    assert [r['speed_m_s'] for r in rows] == sorted({0.0, *config['speeds_m_s']})
    for key in ('collective_deg', 'cyclic_long_deg', 'cyclic_lat_deg', 'tilt_deg', 'induced_power_w', 'profile_power_w', 'parasite_power_w',
                'tail_power_w', 'power_w', 'electrical_power_w', 'endurance_min', 'range_km', 'mu', 'a1_deg', 'b1_deg'):
        assert all(isinstance(r[key], float) for r in rows), key
    # the electrical power covers the shaft power through the gear, motor and ESC losses
    assert all(r['electrical_power_w'] > r['power_w'] for r in rows)
    assert s['hover_tail_power_w'] > 0 and s['hover_electrical_power_w'] == pytest.approx(rows[0]['electrical_power_w'])
    assert 0 < s['min_power_speed_m_s'] < s['max_speed_m_s']
    assert s['best_endurance_min'] > s['hover_endurance_min']
    assert s['best_range_speed_m_s'] >= s['best_endurance_speed_m_s']
    assert len(out['forward_curve']) > len(rows)
    # a smaller gear ratio than the default loads the motor at a lower speed: a different electrical power
    geared = drone.rotor_head({**config, 'rotor_head': {**config['rotor_head'], 'drive': {'gear_ratio': 0.5, 'gear_efficiency': 0.9}}})
    assert geared['forward_summary']['gear_ratio'] == pytest.approx(0.5)
    assert geared['forward'][0]['electrical_power_w'] != pytest.approx(rows[0]['electrical_power_w'])
