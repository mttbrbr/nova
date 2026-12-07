"""Helicopter flight dynamics and control: hover trim, linear model, PID cascade and LQR for the three layouts."""
import math

import numpy as np
import pytest

from nova.application import drone, helicopter_flight
from nova.physics import helicopter_dynamics as hd


def config(layout='single', architecture='pid', **control):
    c = drone.default()
    c['propeller']['source'] = 'parametric'
    c['vehicle']['configuration'] = layout
    c['helicopter_control'] = {**c['helicopter_control'], 'architecture': architecture, **control}
    return c


def model(layout='single', **head):
    c = config(layout)
    c['rotor_head'] = {**c['rotor_head'], **head}
    return helicopter_flight._model(c, None, None, helicopter_flight.settings(c))


@pytest.mark.parametrize('layout', ['single', 'coaxial', 'tandem'])
def test_hover_trim_is_an_equilibrium(layout):
    P = model(layout)
    m, t = P['model'], P['trim']
    assert t['residual'] < 1e-8
    # the plant started at the trim stays there (no wind, servos commanded at the trim)
    plant = hd.HelicopterPlant(m, t, altitude=10.0)
    signals = {}
    plant.publish(signals)
    for _ in range(250):
        plant.step(0.0, signals, 0.004)
    assert abs(signals['altitude'] - 10.0) < 1e-3
    assert math.hypot(signals['north'], signals['east']) < 1e-3
    assert abs(signals['roll'] - math.degrees(t['roll'])) < 1e-3 and abs(signals['yaw']) < 1e-3
    # the hover collective of the rotor head; the tail rotor (single) balances the torque and tilts the vehicle to its side
    assert math.degrees(t['u'][0]) == pytest.approx(P['analysis']['values']['collective_hover_deg'], abs=0.2)
    if layout == 'single':
        assert math.degrees(t['u'][3]) == pytest.approx(P['analysis']['tail']['pitch_deg'], abs=0.5)
        assert abs(t['roll']) > 0.01
    else:
        assert abs(t['u'][3]) < 1e-6 and abs(t['roll']) < 1e-6


def test_linear_model_has_helicopter_derivatives():
    P = model('single')
    der = P['der']
    assert der['Lp'] < 0 and der['Mq'] < 0 and der['Zw'] < 0     # rate and heave damping
    assert der['Mu'] > 0 and der['Lv'] < 0                        # speed stability and dihedral from the blowback
    assert der['Nr'] < 0                                          # the tail rotor damps yaw
    # a phase angle short of the flapping lag couples pitch and roll commands
    lag = P['analysis']['values']['flap_phase_lag_deg']
    crossed = model('single', control_phase_deg=lag - 20)['der']['M']
    assert abs(crossed[2, 1] / crossed[1, 1]) == pytest.approx(math.tan(math.radians(20)), rel=0.05)


def test_flybar_adds_rate_damping():
    assert model('single', flybar={'enabled': True})['der']['Lp'] < 1.2 * model('single')['der']['Lp']


@pytest.mark.parametrize('layout', ['single', 'coaxial', 'tandem'])
@pytest.mark.parametrize('architecture', ['pid', 'lqr'])
def test_default_controllers_are_stable_and_track_the_steps(layout, architecture):
    c = config(layout, architecture)
    d = drone.flight_design(c)
    assert d['stable']
    for axis in hd.AXES:
        assert d['loops'][axis]['phase_margin_deg'] > 35, axis
        assert d['loops'][axis]['gain_margin_db'] is None or d['loops'][axis]['gain_margin_db'] > 6
    out = drone.flight(c)
    s, metrics = out['series'], out['metrics']
    assert s['north'][-1] == pytest.approx(5.0, abs=0.15)
    assert s['altitude'][-1] == pytest.approx(10.0, abs=0.1)
    assert s['yaw'][-1] == pytest.approx(45.0, abs=3.0)
    assert metrics['north_overshoot_pct'] < 15 and metrics['north_settling_s'] < 5
    assert metrics['gust_drift_m'] < 1.0
    for key in ('collective', 'longitudinal', 'lateral', 'pedal', 'flap_lon', 'flap_lat', 'flapping'):
        assert len(s[key]) == len(s['time_s'])
    assert out['margins']['roll_rate_phase_margin_deg'] == d['loops']['lateral']['phase_margin_deg']


def test_editing_K_changes_the_response():
    c = config('single', 'lqr')
    d = drone.flight_design(c)
    K = np.array(d['lqr']['K'])
    assert np.allclose(K, d['lqr']['K_optimal']) and not d['lqr']['K_manual']
    base = drone.flight(c)
    K[1, 0] *= 0.4      # weaker position feedback on the longitudinal cyclic
    K[1, 16] *= 0.4
    c['helicopter_control']['lqr'] = {**c['helicopter_control']['lqr'], 'advanced': {'Q': None, 'R': None, 'K': K.tolist()}}
    edited = drone.flight_design(c)
    assert edited['lqr']['K_manual'] and edited['lqr']['K'][1][0] == pytest.approx(K[1, 0])
    slower = drone.flight(c)
    assert slower['metrics']['north_settling_s'] != pytest.approx(base['metrics']['north_settling_s'], abs=0.05)
    # Q by hand: heavier position weight, faster LQR
    Q = np.array(d['lqr']['Q'])
    Q[0, 0] *= 20
    c['helicopter_control']['lqr']['advanced'] = {'Q': Q.tolist(), 'R': None, 'K': None}
    tight = drone.flight_design(c)
    assert tight['lqr']['Q_manual'] and abs(tight['lqr']['K'][1][0]) > abs(d['lqr']['K'][1][0])
    Q[0, 1] = 1.0      # not symmetric
    c['helicopter_control']['lqr']['advanced'] = {'Q': Q.tolist(), 'R': None, 'K': None}
    with pytest.raises(drone.DroneServiceError):
        drone.flight_design(c)


def test_manual_gains_are_respected():
    c = config('single', 'pid')
    ref = {g['key']: g for g in drone.flight_design(c)['pid']['gains']}
    c['helicopter_control'].update(gains='manual', manual={'roll_rate_kp': 2 * ref['roll_rate_kp']['value'], 'altitude_kp': 1.5})
    d = drone.flight_design(c)
    rows = {g['key']: g for g in d['pid']['gains']}
    assert rows['roll_rate_kp']['value'] == pytest.approx(2 * ref['roll_rate_kp']['value'])
    assert rows['roll_rate_kp']['reference'] == pytest.approx(ref['roll_rate_kp']['value']) and rows['roll_rate_kp']['manual']
    assert rows['altitude_kp']['value'] == pytest.approx(1.5) and rows['pitch_rate_kp']['value'] == pytest.approx(ref['pitch_rate_kp']['value'])
    # the doubled rate gain moves the roll crossover up
    base = drone.flight_design(config('single', 'pid'))
    assert d['loops']['lateral']['crossover_hz'] > base['loops']['lateral']['crossover_hz']
    # bandwidth mode ignores the hand gains
    c['helicopter_control']['gains'] = 'bandwidth'
    assert drone.flight_design(c)['pid']['gains'][0]['value'] == pytest.approx(ref['roll_rate_kp']['value'])


def test_waypoints_compare_and_limits():
    c = config('coaxial', 'pid')
    c['scenario'] = {**c['scenario'], 'kind': 'waypoints', 'duration_s': 17.0, 'failure_motor': 1}
    out = drone.flight(c, compare=True)
    assert out['metrics']['tracking_error_rms_m'] < 1.5
    assert out['comparison']['architecture'] == 'lqr' and out['comparison']['metrics']['tracking_error_rms_m'] < 1.5
    assert any('not simulated for helicopters' in n for n in out['notes'])
    # a collective range that cannot hover
    c['rotor_head'] = {**c['rotor_head'], 'collective_max_deg': 4.0}
    with pytest.raises(drone.DroneServiceError, match='collective'):
        drone.flight_design(c)
    with pytest.raises(drone.DroneServiceError):
        drone.flight_design(config('quad_x'))
    head = config('single')
    head['rotor_head'] = {**head['rotor_head'], 'control': 'collective'}
    with pytest.raises(drone.DroneServiceError, match='cyclic'):
        drone.flight_design(head)
