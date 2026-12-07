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
