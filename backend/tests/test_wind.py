"""Wind-turbine sections: site (Weibull at hub height, shear, IEC class) and power (curve, energy, levelised cost)."""
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import pytest
from fastapi.testclient import TestClient

import database
from main import app
from nova.application import wind
from nova.physics import rotors

HAWT = rotors.merged({'kind': 'hawt'})


def test_site_moves_the_weibull_to_the_hub_and_checks_the_class():
    config = wind.default()
    config['site'].update(measurement_height_m=10.0, hub_height_m=40.0, shear_exponent=0.2)
    out = wind.site(HAWT, config)
    v = out['values']
    A = 7.5 * 4.0**0.2
    assert v['weibull_a_hub_m_s'] == pytest.approx(A)
    assert v['mean_wind_hub_m_s'] == pytest.approx(A * math.gamma(1.5))
    assert v['power_density_w_m2'] == pytest.approx(0.5 * 1.225 * A**3 * math.gamma(2.5))
    assert sum(b['hours_per_year'] for b in out['bins']) == pytest.approx(8760, rel=1e-3)
    assert v['class_mean_limit_m_s'] == pytest.approx(7.5)  # class III: 0.2 × 37.5
    assert any('exceeds class III' in n for n in out['notes'])  # 8.0 m/s mean at 40 m
    config['site']['turbine_class'] = 'I'
    assert wind.site(HAWT, config)['values']['class_mean_margin_m_s'] > 0


def test_power_curve_energy_and_cost():
    config = wind.default()
    config['power'].update(capital_cost=40000.0, opex_per_year=800.0)
    out = wind.power(HAWT, config)
    v = out['values']
    rated = config['power']['rated_power_w']
    assert max(r['power_w'] for r in out['rows']) == pytest.approx(rated, rel=1e-6)
    assert any(r['region'].startswith('3') for r in out['rows'])
    assert v['capacity_factor'] == pytest.approx(v['aep_mwh'] * 1000 / (rated / 1000 * 8760))
    assert sum(b['energy_kwh'] for b in out['energy_by_bin']) / 1000 == pytest.approx(v['aep_mwh'], rel=0.03)
    crf = 0.06 * 1.06**20 / (1.06**20 - 1)
    assert v['lcoe_per_mwh'] == pytest.approx((40000 * crf + 800) / v['aep_mwh'])
    lossy = wind.power(HAWT, {**config, 'power': {**config['power'], 'losses': 0.15}})['values']['aep_mwh']
    assert lossy == pytest.approx(v['aep_mwh'] * 0.85 / 0.95, rel=1e-6)


def test_vertical_axis_and_inputs():
    vawt = wind.power(rotors.merged({'kind': 'vawt'}), {**wind.default(), 'power': {**wind.default()['power'], 'rated_power_w': 1000.0}})
    assert vawt['values']['aep_mwh'] > 0 and vawt['values']['cp_max'] < 0.593
    with pytest.raises(wind.WindServiceError, match='wind-turbine version'):
        wind.site(rotors.merged({'kind': 'marine'}), wind.default())
    with pytest.raises(wind.WindServiceError, match='Weibull shape'):
        wind.site(HAWT, {'site': {'weibull_k': 0.1}})


class WindApi(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.db = patch.object(database, 'DB_PATH', Path(self.directory.name) / 'library.sqlite')
        self.db.start()
        self.client = TestClient(app)
        self.client.__enter__()
        self.project = self.call('post', '/api/v2/projects', {'name': 'Wind'})
        self.simulation = self.call('post', '/api/v2/simulations', {'project_id': self.project['id'], 'name': 'H10', 'kind': 'rotor',
                                                                    'configuration': {'spec': HAWT}})
        self.base = f"/api/v2/simulations/{self.simulation['id']}/wind"

    def tearDown(self):
        self.client.__exit__(None, None, None)
        self.db.stop()
        self.directory.cleanup()

    def call(self, method, path, body=None, status=200):
        response = getattr(self.client, method)(path, json=body) if body is not None else getattr(self.client, method)(path)
        self.assertEqual(response.status_code, status, response.text)
        return response.json()

    def test_tuning_runs_are_not_stored(self):
        config = self.call('get', self.base)['config']
        self.assertEqual(config['dynamics']['architecture'], 'pi')
        config['dynamics']['winds'] = [{'id': 'step', 'kind': 'step', 'duration_s': 20.0}]
        design = self.call('post', f'{self.base}/dynamics_design', {'config': config})
        self.assertIn('loop', design['pi'])
        self.assertNotIn('cases', design)
        preview = self.call('post', f'{self.base}/dynamics_preview', {'config': config})
        self.assertEqual(len(preview['cases']), 1)
        self.assertEqual(self.call('get', f'{self.base}/runs'), {})
        self.call('post', f'{self.base}/dynamics', {'config': config})
        self.assertEqual(set(self.call('get', f'{self.base}/runs')), {'dynamics'})

    def test_round_trip_runs_and_deletion(self):
        record = self.call('get', self.base)
        config = record['config']
        config['site']['hub_height_m'] = 36.0
        saved = self.call('put', self.base, {'config': config, 'expected_revision': None})
        self.assertEqual(self.call('get', self.base)['config']['site']['hub_height_m'], 36.0)
        site = self.call('post', f'{self.base}/site', {})
        self.assertEqual(site['values']['hub_height_m'], 36.0)
        power = self.call('post', f'{self.base}/power', {})
        self.assertGreater(power['values']['aep_mwh'], 0)
        self.call('put', self.base, {'config': {**config, 'site': {**config['site'], 'weibull_k': 0.1}}, 'expected_revision': saved['revision']})
        self.call('post', f'{self.base}/site', {}, status=422)
        marine = self.call('post', '/api/v2/simulations', {'project_id': self.project['id'], 'name': 'B4', 'kind': 'rotor',
                                                           'configuration': {'spec': rotors.merged({'kind': 'marine'})}})
        self.call('get', f"/api/v2/simulations/{marine['id']}/wind", status=422)
        self.call('delete', f"/api/v2/projects/{self.project['id']}")
        from nova.infrastructure import library
        self.assertEqual([r for r in library.list_records('wind') if r.get('simulation_id') == self.simulation['id']], [])


def test_pitch_control_through_rated():
    """Jonkman's PI gains on the linearised rotor: the speed returns to rated after a step through rated, the pitch settles
    near the steady value of the end wind, and the loop keeps a healthy margin."""
    out = wind.dynamics(HAWT, wind.default())
    v = out['values']
    J, zeta, wn, qb = v['rotor_inertia_kg_m2'], 0.7, 0.6, v['dQ_dpitch_nm_per_deg']
    assert v['kp_deg_per_rad_s'] == pytest.approx(2 * J * zeta * wn / (-qb))
    assert v['ki_deg_per_rad'] == pytest.approx(J * wn**2 / (-qb))
    assert v['pitch_loop_phase_margin_deg'] > 45
    assert 0 < v['rotor_speed_overshoot_pct'] < 25 and v['settling_time_s'] < 30
    assert v['final_pitch_deg'] == pytest.approx(v['steady_pitch_deg'], abs=0.6)
    assert v['max_power_ratio'] < 1.3
    with pytest.raises(wind.WindServiceError, match='horizontal-axis'):
        wind.dynamics(rotors.merged({'kind': 'vawt'}), wind.default())


def test_reference_winds_and_hand_tuned_pi():
    """Every kind of reference wind runs; gains given by hand are used and change the loop."""
    config = wind.default()
    d = config['dynamics']
    d['winds'] = [{'id': 'step', 'kind': 'step', 'from_m_s': 7.0, 'to_m_s': 12.0, 'duration_s': 40.0},
                  {'id': 'eog', 'kind': 'eog', 'duration_s': 30.0}, {'id': 'ecd', 'kind': 'coherent_gust', 'duration_s': 30.0},
                  {'id': 'ntm', 'kind': 'turbulence', 'duration_s': 60.0}, {'id': 'ramp', 'kind': 'ramp', 'duration_s': 50.0},
                  {'id': 'sine', 'kind': 'sine', 'duration_s': 30.0},
                  {'id': 'table', 'kind': 'table', 'times': [0, 10, 20], 'values': [9.0, 13.0, 12.0]},
                  {'id': 'off', 'kind': 'step', 'enabled': False}]
    out = wind.dynamics(HAWT, config)
    assert [c['id'] for c in out['cases']] == ['step', 'eog', 'ecd', 'ntm', 'ramp', 'sine', 'table']
    eog = out['cases'][1]['series']
    winds = [r['wind_speed'] for r in eog]
    assert min(winds) < winds[0] < max(winds)  # the dip and the rise of the IEC gust
    assert out['cases'][2]['series'][-1]['wind_speed'] == pytest.approx(out['cases'][2]['series'][0]['wind_speed'] + 15, abs=0.05)
    assert out['cases'][3]['values']['speed_std_pct'] > 0
    assert out['values']['wind_end_m_s'] == pytest.approx(12.0)
    auto = out['pi']
    d.update(gains='manual', kp_deg_per_rpm=auto['kp_deg_per_rpm'] * 2, ki_deg_per_rpm_s=auto['ki_deg_per_rpm_s'])
    tuned = wind.dynamics_design(HAWT, config)['pi']
    assert tuned['kp_deg_per_rpm'] == pytest.approx(2 * auto['kp_deg_per_rpm'])
    assert tuned['kp_bandwidth_deg_per_rpm'] == pytest.approx(auto['kp_deg_per_rpm'])
    assert tuned['loop']['crossover_rad_s'] > auto['loop']['crossover_rad_s']
    d['winds'] = [{'kind': 'gale'}]
    with pytest.raises(wind.WindServiceError, match='Wind kind'):
        wind.dynamics(HAWT, config)


def test_lqr_from_weights_and_by_hand():
    """Bryson weights give a stable, scheduled LQR that holds the speed closer than the PI; Q, R and K may be given entry by
    entry, and wrong matrices are refused."""
    config = wind.default()
    d = config['dynamics']
    d['architecture'] = 'lqr'
    d['winds'] = [{'id': 'eog', 'kind': 'eog', 'duration_s': 30.0}]
    out = wind.dynamics(HAWT, config)
    lqr = out['lqr']
    assert len(lqr['points']) == 5 and all(p['stable'] and p['phase_margin_deg'] >= 60 for p in lqr['points'])
    assert lqr['Q'][0][0] == pytest.approx(1 / (lqr['speed_error_rpm'] * math.pi / 30) ** 2)
    case = out['cases'][0]
    assert case['values']['overshoot_pct'] < case['baseline']['values']['overshoot_pct']
    Q = [row[:] for row in lqr['Q']]
    Q[0][0] *= 10
    first = lqr['points'][0]
    d['lqr']['advanced'] = {'Q': Q, 'R': lqr['R'], 'K': [{'wind_m_s': first['wind_m_s'], 'K': [0.5 * k for k in first['K']]}]}
    hand = wind.dynamics_design(HAWT, config)['lqr']
    assert hand['Q_manual'] and hand['points'][0]['manual'] and not hand['points'][1]['manual']
    assert hand['points'][0]['K'] == pytest.approx([0.5 * k for k in first['K']])
    assert abs(hand['points'][1]['K'][0]) > abs(lqr['points'][1]['K'][0])  # more weight on the speed error, larger gain
    for bad, message in (({'Q': [[1, 2, 0], [0, 1, 0], [0, 0, 1]]}, 'symmetric'), ({'R': [[0]]}, 'positive'),
                         ({'Q': [[1, 0], [0, 1]]}, '3×3'), ({'Q': [[-1, 0, 0], [0, 0, 0], [0, 0, 1]]}, 'semi-definite')):
        d['lqr']['advanced'] = bad
        with pytest.raises(wind.WindServiceError, match=message):
            wind.dynamics_design(HAWT, config)


def test_yaw_follows_the_iec_direction_changes():
    """EDC: the deadband yaw turns the nacelle through the IEC angle and brings the error back under the threshold, losing less
    energy than a fixed nacelle; a direction step settles under the threshold with the PI; the ECD turns the wind by 720°/V."""
    from nova.physics import wind_field
    config = wind.default()
    d = config['dynamics']
    d['winds'] = [{'id': 'edc', 'kind': 'edc', 'duration_s': 120.0}]
    out = wind.dynamics(HAWT, config)
    edc = out['cases'][0]
    v, series = edc['values'], edc['series']
    V, angle = series[0]['wind_speed'], series[-1]['wind_direction']
    sigma = wind_field.iec_sigma(V, 'A')  # turbulence category of the default site
    lam = 0.7 * min(config['site']['hub_height_m'], 60.0)
    radius = rotors.build(HAWT)[1].tip_radius_m
    assert angle == pytest.approx(4 * math.degrees(math.atan(sigma / (V * (1 + 0.1 * 2 * radius / lam)))), rel=1e-3)
    assert series[-1]['nacelle_yaw'] == pytest.approx(angle, abs=d['yaw']['stop_deg'] + 0.5)
    assert v['yaw_error_max_deg'] <= abs(angle) + 1e-6 and v['yaw_error_final_deg'] < d['yaw']['threshold_deg']
    assert v['yaw_starts'] >= 1 and v['yaw_travel_deg'] == pytest.approx(abs(angle), rel=0.1)
    assert 0 < v['energy_loss_pct'] < 50
    assert any(n.startswith('Yaw: at 0.5 °/s') for n in out['notes'])
    assert min(r['wind_normal'] for r in series) < V - 0.5  # the rotor saw the normal component only

    d['yaw'] = {**d['yaw'], 'strategy': 'off'}
    fixed = wind.dynamics(HAWT, config)['cases'][0]
    assert all(r['nacelle_yaw'] == 0 for r in fixed['series']) and fixed['values']['yaw_travel_deg'] == 0
    assert fixed['values']['energy_loss_pct'] > v['energy_loss_pct'] + 10

    d['yaw'] = {**d['yaw'], 'strategy': 'pi'}
    d['winds'] = [{'id': 'turn', 'kind': 'direction_step', 'change_deg': -25.0, 'at_s': 5.0, 'duration_s': 100.0}]
    step = wind.dynamics(HAWT, config)['cases'][0]['values']
    assert step['yaw_error_max_deg'] == pytest.approx(25.0)
    assert step['yaw_settling_s'] is not None and step['yaw_error_final_deg'] < d['yaw']['threshold_deg']

    d['yaw'] = {**d['yaw'], 'strategy': 'deadband'}
    d['winds'] = [{'id': 'ecd', 'kind': 'coherent_gust', 'speed_m_s': 10.0, 'duration_s': 30.0},
                  {'id': 'speed', 'kind': 'coherent_gust', 'speed_m_s': 10.0, 'duration_s': 30.0, 'with_direction': False}]
    ecd, speed = wind.dynamics(HAWT, config)['cases']
    assert ecd['series'][-1]['wind_direction'] == pytest.approx(72.0)  # 720° / 10 m/s
    assert ecd['series'][-1]['wind_speed'] == pytest.approx(25.0)
    assert 'wind_direction' not in speed['series'][0] and 'yaw_error_max_deg' not in speed['values']
    d['yaw'] = {**d['yaw'], 'strategy': 'weathervane'}
    with pytest.raises(wind.WindServiceError, match='Yaw strategy'):
        wind.dynamics(HAWT, config)
