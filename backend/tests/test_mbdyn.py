"""MBDyn rotor head: case writing, output reading on fixtures from real runs, the adapter and the runner with a stand-in
executable, and (with NOVA_MBDYN pointing to the mbdyn executable) a real run compared with the closed form.

The fixtures in tests/fixtures/mbdyn were written by MBDyn (develop branch) for the model rotor of FIXTURE_ROTOR /
FIXTURE_HEAD, cut to the lines and columns the reader uses and rounded to 8 significant digits.
"""
import json
import math
import os
import re
import shutil
import stat
import sys
import tempfile
import textwrap
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest

import database
from nova.adapters.base import AdapterConfiguration, AdapterError, execute_adapter
from nova.adapters.mbdyn import MBDynAdapter
from nova.adapters.registry import descriptors
from nova.application import mbdyn_rotor
from nova.blocks import rotorcraft
from nova.blocks.catalog import BLOCKS
from nova.infrastructure import library
from nova.physics import helicopter, mbdyn_case
from tests.reference_rotor import BLADE_KG, FLAP_HINGE_PCT, MASS_KG, RPM, R, reference_rotor

FIXTURES = Path(__file__).parent / 'fixtures' / 'mbdyn'
FR = 0.7
FIXTURE_ROTOR = {'radius_m': FR, 'blades': 3,
                 'stations': [{'radius_m': float(x), 'chord_m': 0.06, 'twist_deg': -10 * (x / FR - 0.75)} for x in np.linspace(0.15 * FR, FR, 8)]}
FIXTURE_HEAD = {'rpm': 1350, 'flap_hinge_offset_pct': 5.0, 'lag_hinge_offset_pct': 8.0, 'blade_mass_kg': 0.15, 'lag_damper_nms_per_rad': 0.02,
                'support': {'body_frequency_hz': 4.0, 'body_damping_ratio': 0.05}}
FIXTURE_OPTIONS = {'cyclic': dict(case='cyclic', revolutions=3, steps_per_revolution=24, cyclic_deg=[0.0, 2.0], segments=2, gauss_points=3),
                   'ground_resonance': dict(case='ground_resonance', revolutions=40, steps_per_revolution=24, segments=2, gauss_points=3)}




HEAD = {'rpm': RPM, 'flap_hinge_offset_pct': FLAP_HINGE_PCT, 'blade_mass_kg': BLADE_KG}


def control_count(text, key):
    return int(re.search(rf'{key}: (\d+);', text)[1])


# ---------------------------------------------------------------- case writing
def test_hover_deck_structure_and_numbers(tmp_path):
    info = mbdyn_case.write(tmp_path, reference_rotor(), HEAD, MASS_KG, 'single')
    deck = (tmp_path / 'rotor.mbd').read_text()
    closed = helicopter.analyse(reference_rotor(), HEAD, MASS_KG)['values']
    # the control-data counts match the cards
    assert control_count(deck, 'structural nodes') == len(re.findall(r'^\tstructural: ', deck, re.M)) == 1 + 1 + 4 * 3
    assert control_count(deck, 'joints') == len(re.findall(r'^\tjoint: ', deck, re.M)) == 2 + 4 * 4  # flap, lag, pitch, flap stops
    assert control_count(deck, 'rigid bodies') == len(re.findall(r'^\tbody: ', deck, re.M)) == 4
    assert control_count(deck, 'aerodynamic elements') == len(re.findall(r'^\taerodynamic body: ', deck, re.M)) == 4 * 4
    assert 'induced velocity: 1, rotor, 1, 1000, induced velocity, uniform' in deck
    # rotor speed, blade mass, the hinges at the offsets, the trimmed collective in the pitch drive
    omega = RPM * math.pi / 30
    assert f'const, {omega:.10g};' in deck
    assert re.search(rf'body: 1109, 1109, {BLADE_KG:.10g}, ', deck)
    flap = re.search(r'structural: 1101, static, ([-\d.e]+), ([-\d.e]+), ([-\d.e]+),', deck)
    assert float(flap[1]) == pytest.approx(FLAP_HINGE_PCT / 100 * R)
    lag = re.search(r'structural: 1102, static, ([-\d.e]+),', deck)
    assert float(lag[1]) == pytest.approx(0.06 * R)
    assert f'"{math.radians(closed["collective_hover_deg"]):.10g} + ' in deck
    assert info['closed_form']['thrust_per_rotor_n'] == pytest.approx(closed['thrust_per_rotor_n'])
    assert info['main']['time_step_s'] == pytest.approx(2 * math.pi / omega / 72)
    # the vacuum deck has no aerodynamics and kicks blade 1 in flap and blade 2 in lag
    vacuum = (tmp_path / 'rotor_vacuum.mbd').read_text()
    assert 'aerodynamic body' not in vacuum and 'air properties' not in vacuum
    assert len(re.findall(r'^\tcouple: ', vacuum, re.M)) == 2 == control_count(vacuum, 'forces')
    assert set(info['vacuum']['labels']['kick']) == {'flap', 'lag'}


def test_airfoil_table_is_the_closed_form_polar():
    text = mbdyn_case.c81(5.73, 0.011)
    header, *rows = text.splitlines()
    counts = [int(x) for x in header.split(';')[1].split()]
    assert counts[0] == 2 and counts[1] == counts[3] == counts[5]
    n = counts[1]
    lift = {float(r.split()[0]): float(r.split()[1]) for r in rows[1:1 + n]}
    drag = {float(r.split()[0]): float(r.split()[1]) for r in rows[2 + n:2 + 2 * n]}
    assert lift[5.0] == pytest.approx(5.73 * math.radians(5.0), rel=1e-5)
    assert lift[-180.0] == pytest.approx(0.0, abs=1e-6) and lift[180.0] == pytest.approx(0.0, abs=1e-6)
    assert drag[0.0] == pytest.approx(0.011)
    assert drag[90.0] > 1.5


def test_layouts_hubs_and_options(tmp_path):
    teeter = mbdyn_case.write(tmp_path / 't', reference_rotor(2), {**HEAD, 'hub_type': 'teetering', 'precone_deg': 2.5}, 3000)
    deck = (tmp_path / 't' / 'rotor.mbd').read_text()
    assert teeter['main']['labels']['rotors'][0]['teeter'] == 1001
    assert 'joint: 1001, revolute hinge' in deck and 'deformable hinge' not in deck
    assert all(b['lag'] is None and b['flap'] is None for b in teeter['main']['labels']['rotors'][0]['blades'])
    coax = mbdyn_case.write(tmp_path / 'c', reference_rotor(), {**HEAD, 'coaxial': {'spacing_m': 1.0}}, MASS_KG, 'coaxial')
    deck = (tmp_path / 'c' / 'rotor.mbd').read_text()
    omega = RPM * math.pi / 30
    assert f'const, {omega:.10g};' in deck and f'const, {-omega:.10g};' in deck
    assert [r['centre_m'][2] for r in coax['main']['labels']['rotors']] == [0.5, -0.5]
    assert control_count(deck, 'induced velocity elements') == 2
    tandem = mbdyn_case.write(tmp_path / 'd', reference_rotor(), {**HEAD, 'tandem': {'separation_m': 14.0}}, MASS_KG, 'tandem')
    assert [r['centre_m'][0] for r in tandem['main']['labels']['rotors']] == [-7.0, 7.0]
    # springs, damper and pitch–flap coupling
    mbdyn_case.write(tmp_path / 'h', reference_rotor(), {**HEAD, 'hub_type': 'hingeless', 'flap_spring_nm_per_rad': 2e5, 'lag_spring_nm_per_rad': 5e5,
                                                   'lag_damper_nms_per_rad': 4e4, 'delta3_deg': 30}, MASS_KG, case='cyclic', cyclic_deg=(1.0, 0.0))
    deck = (tmp_path / 'h' / 'rotor.mbd').read_text()
    assert 'joint: 1111, deformable hinge' in deck and 'nlsf viscoelastic, diag, 0., 0., 200000, null, null, "flap_stops"' in deck
    assert 'diag, 0., 0., 500000, diag, 0., 0., 40000;' in deck
    assert f'element, 1101, joint, string, "rz", linear, 0., {-math.tan(math.radians(30)):.10g}' in deck
    # ground resonance: the body on springs and the push
    gr = mbdyn_case.write(tmp_path / 'g', reference_rotor(), {**HEAD, 'support': {'body_frequency_hz': 2.0, 'body_damping_ratio': 0.05}}, MASS_KG,
                          case='ground_resonance')
    deck = (tmp_path / 'g' / 'rotor.mbd').read_text()
    support = gr['main']['labels']['support']
    assert support['stiffness_n_m'] == pytest.approx(support['mass_kg'] * (2 * math.pi * 2.0) ** 2)
    assert 'deformable displacement joint' in deck and 'force: 2, absolute, 2' in deck
    assert 'induced velocity: 1, rotor, 2, 1000' in deck
    assert gr['outputs'][-1] == 'rotor.mov'


def small_drone_rotor():
    """The default helicopter drone of the interface: the parametric 254 mm two-blade propeller, hingeless hub, rotor speed
    and blade mass estimated (≈ 18 000 rpm, 3.1 g blades for 26 N of thrust)."""
    from nova.application import drone
    config = drone.default()
    config['vehicle']['configuration'] = 'single'
    config['propeller']['source'] = 'parametric'
    spec, _ = drone.propeller_spec(config)
    geometry, _ = rotorcraft.blade(spec)
    head = {**helicopter.HEAD, **helicopter.HUB_PRESETS['hingeless'], 'hub_type': 'hingeless'}
    return geometry, head, 25.736243649393735 / helicopter.G


def test_small_fast_rotor_tolerances_follow_the_blade_loads(tmp_path):
    """Regression: the initial derivatives of a small, light, fast rotor did not converge with tolerances scaled by the
    thrust alone (the residual left by the blade centrifugal force, ≈ 1 N, against a 0.026 N tolerance)."""
    geometry, head, mass = small_drone_rotor()
    info = mbdyn_case.write(tmp_path, geometry, head, mass, 'single')
    deck = (tmp_path / 'rotor.mbd').read_text()
    omega = info['omega_rad_s']
    assert omega * 30 / math.pi == pytest.approx(18029, rel=0.01)
    blade_mass = helicopter.analyse(geometry, head, mass)['values']['blade_mass_kg']
    centrifugal = blade_mass * omega**2 * (0.10 * geometry['radius_m'] + geometry['radius_m']) / 2
    assert info['load_scale_n'] == pytest.approx(centrifugal) and centrifugal > 20 * info['closed_form']['thrust_per_rotor_n']
    assert 'derivatives coefficient: auto;' in deck
    assert float(re.search(r'derivatives tolerance: ([\d.e+-]+);', deck)[1]) == pytest.approx(1e-2 * centrifugal)
    assert float(re.search(r'\ttolerance: ([\d.e+-]+);', deck)[1]) == pytest.approx(1e-6 * centrifugal)
    # the full-size rotor keeps the same rule
    big = mbdyn_case.write(tmp_path / 'big', reference_rotor(), HEAD, MASS_KG)
    assert big['load_scale_n'] == pytest.approx(BLADE_KG * (RPM * math.pi / 30)**2 * (FLAP_HINGE_PCT / 100 * R + R) / 2)


def test_invalid_cases(tmp_path):
    with pytest.raises(mbdyn_case.MBDynCaseError, match='body'):
        mbdyn_case.write(tmp_path, reference_rotor(), HEAD, MASS_KG, case='ground_resonance')
    with pytest.raises(mbdyn_case.MBDynCaseError, match='lag hinge'):
        mbdyn_case.write(tmp_path, reference_rotor(2), {**HEAD, 'hub_type': 'teetering', 'support': {'body_frequency_hz': 2.0}}, 3000,
                         case='ground_resonance')
    with pytest.raises(mbdyn_case.MBDynCaseError):
        mbdyn_case.write(tmp_path, reference_rotor(), HEAD, MASS_KG, case='autorotation')
    with pytest.raises(mbdyn_case.MBDynCaseError):
        mbdyn_case.write(tmp_path, reference_rotor(), HEAD, MASS_KG, steps_per_revolution=10)
    with pytest.raises(mbdyn_case.MBDynCaseError):
        mbdyn_case.write(tmp_path, reference_rotor(), {'hub_type': 'teetering'}, MASS_KG)


# ---------------------------------------------------------------- output reading (fixtures from real runs)
def test_cyclic_fixture_against_the_closed_form():
    out = mbdyn_case.read_results(FIXTURES / 'cyclic')
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0)['values']
    assert out['samples'] == 25
    assert out['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.03)
    assert out['coning_deg'] == pytest.approx(closed['coning_deg'], rel=0.05)
    assert out['flap_frequency_per_rev'] == pytest.approx(closed['flap_frequency_per_rev'], rel=0.01)
    assert out['lag_frequency_per_rev'] == pytest.approx(closed['lag_frequency_per_rev'], rel=0.03)
    assert out['flapping_per_cyclic'] == pytest.approx(closed['flapping_per_cyclic'], rel=0.03)
    assert out['flap_phase_lag_deg'] == pytest.approx(closed['flap_phase_lag_deg'], abs=3.0)
    # θ1s = 2°: the disk tilts back (β1c < 0), ν > 1 leaves a small β1s
    assert out['flap_1c_deg'] == pytest.approx(-2.06, abs=0.01) and 0 < out['flap_1s_deg'] < 0.5
    assert out['power_w'] == pytest.approx(out['torque_nm'] * 1350 * math.pi / 30)


def test_ground_resonance_fixture_decays():
    out = mbdyn_case.read_results(FIXTURES / 'ground_resonance')
    gr = out['ground_resonance']
    assert gr['stable'] and -3 < gr['growth_rate_1_s'] < -0.1
    assert gr['body_response_hz'] == pytest.approx(4.0, rel=0.25)
    assert 0 < gr['damping_ratio'] < 0.2
    assert len(gr['body_time_s']) == len(gr['body_amplitude_m']) > 50
    assert 'flap_frequency_per_rev' not in out          # the fixture keeps no vacuum run


def test_reader_helpers():
    t = np.linspace(0, 10, 2001)
    assert mbdyn_case._frequency(t, np.sin(2 * math.pi * 1.5 * t)) == pytest.approx(1.5, rel=1e-3)
    assert mbdyn_case._growth(t, np.exp(-0.3 * t) * np.sin(2 * math.pi * 2 * t), 0.5) == pytest.approx(-0.3, rel=0.05)
    psi = np.linspace(0, 2 * math.pi, 50)
    np.testing.assert_allclose(mbdyn_case._harmonics(psi, 0.1 + 0.02 * np.cos(psi) - 0.03 * np.sin(psi)), [0.1, 0.02, -0.03], atol=1e-12)
    assert list(mbdyn_case._times('# x\nStep 0 0 0 1 0 0 0 1\nStep 1 0.5 0.5 3 0 0 0 1\nStep 2 1.0 0.5 3 0 0 0 0\n')) == [0.0, 0.5]
    with pytest.raises(mbdyn_case.MBDynCaseError):
        mbdyn_case._table('1101 0.1 x\n')


# ---------------------------------------------------------------- adapter, runner, block (stand-in executable)
def stand_in(directory, fixture):
    """A fake mbdyn: -v prints the banner, -f <deck> -o <name> copies the fixture outputs <name>.*"""
    path = Path(directory) / 'mbdyn'
    path.write_text(textwrap.dedent(f'''\
        #!{sys.executable}
        import shutil, sys
        from pathlib import Path
        args = sys.argv[1:]
        if args == ['-v']:
            print('MBDyn - MultiBody Dynamics develop'); sys.exit(0)
        name = args[args.index('-o') + 1]
        assert Path(args[args.index('-f') + 1]).is_file() and Path('nova_polar.c81').is_file()
        for f in Path({str(fixture)!r}).glob(name + '.*'):
            shutil.copy(f, f.name)
        for ext in ('out', 'jnt'):
            Path(name + '.' + ext).touch()
        '''))
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return path


def test_adapter_is_registered_and_probes(tmp_path):
    ids = {d['id']: d for d in descriptors()}
    assert ids['mbdyn']['license'] == 'GPL-2.1 (external solver, installed independently)'
    adapter = MBDynAdapter()
    probe = adapter.probe(AdapterConfiguration(stand_in(tmp_path, FIXTURES / 'cyclic')))
    assert probe['available'] and probe['compatible'] and probe['version'] == 'develop'
    missing = adapter.probe(AdapterConfiguration(tmp_path / 'nothing'))
    assert not missing['available']
    with pytest.raises(AdapterError):
        adapter.validate({'case_directory': str(tmp_path), 'case': 'hover'}, AdapterConfiguration(tmp_path / 'mbdyn'))


def test_adapter_runs_both_stages(tmp_path):
    exe = stand_in(tmp_path, FIXTURES / 'cyclic')
    source = tmp_path / 'case'
    mbdyn_case.write(source, FIXTURE_ROTOR, FIXTURE_HEAD, 5.0, **FIXTURE_OPTIONS['cyclic'])
    output = execute_adapter(MBDynAdapter(), AdapterConfiguration(exe), {'case_directory': str(source), 'case': 'cyclic'}, tmp_path / 'runs')
    assert [list(s['command'][1:]) for s in output['provenance']['stages']] == [['-f', 'rotor_vacuum.mbd', '-o', 'rotor_vacuum'],
                                                                          ['-f', 'rotor.mbd', '-o', 'rotor']]
    result = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
    assert result['flapping_per_cyclic'] == pytest.approx(1.04, abs=0.01)


@pytest.fixture
def integration_db(tmp_path):
    with patch.object(database, 'DB_PATH', tmp_path / 'nova.db'):
        database.init_database()
        library.initialize()
        yield tmp_path


def configure(path):
    library.save('integration', {'schema_version': 1, 'adapter_id': 'mbdyn', 'executable': str(path), 'environment_kind': 'local_executable',
                                 'options': {}, 'probe': {'version': 'develop'}})


def test_runner_compares_with_the_closed_form(integration_db):
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='Settings → Integrations'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0, 'single', 1.225, FIXTURE_OPTIONS['cyclic'])
    configure(stand_in(integration_db, FIXTURES / 'cyclic'))
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0, 'single', 1.225, {**FIXTURE_OPTIONS['cyclic'], 'trim': False})
    assert out['trim'] is None and out['notes'][0].startswith('Not trimmed')
    rows = {r['key']: r for r in out['comparison']}
    assert {'thrust_n', 'torque_nm', 'coning_deg', 'flap_frequency_per_rev', 'flapping_per_cyclic', 'flap_phase_lag_deg'} <= set(rows)
    assert abs(rows['thrust_n']['difference_pct']) < 3 and abs(rows['flap_frequency_per_rev']['difference_pct']) < 1
    # the closed-form torque carries κ = 1.15 on the induced power, MBDyn's momentum inflow does not
    assert rows['torque_nm']['difference_pct'] < 0
    assert out['program'] == 'develop' and any('κ = 1.15' in n for n in out['notes'])
    (integration_db / 'gr').mkdir()
    configure(stand_in(integration_db / 'gr', FIXTURES / 'ground_resonance'))
    records = [r for r in library.list_records('integration') if r['adapter_id'] == 'mbdyn']
    gr_id = next(r['id'] for r in records if '/gr/' in r['executable'])
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0, 'single', 1.225, {**FIXTURE_OPTIONS['ground_resonance'], 'integration_id': gr_id})
    assert out['ground_resonance']['stable'] and not out['diverged']
    with pytest.raises(mbdyn_rotor.MBDynRunError):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0, 'single', 1.225, {'case': 'cyclic', 'cyclic_deg': [0, 0]})


def test_flap_stops_in_the_deck(tmp_path):
    head = {**HEAD, 'flap_stop_down_deg': -2.0, 'flap_stop_up_deg': 18.0, 'precone_deg': 1.0}
    info = mbdyn_case.write(tmp_path, reference_rotor(), head, MASS_KG, 'single', case='cyclic', cyclic_deg=(0.0, 8.0))
    deck = (tmp_path / 'rotor.mbd').read_text()
    points = [float(x) for x in re.search(r'scalar function: "flap_stops", multilinear, ([^;]+);', deck)[1].split(',')]
    # zero between the stops (measured from the precone), stiff outside
    assert points[2] == pytest.approx(math.radians(-3.0)) and points[4] == pytest.approx(math.radians(17.0))
    assert points[3] == 0 and points[5] == 0 and points[1] < 0 < points[7]
    assert deck.count('"flap_stops", diag') == 4 and info['main']['labels']['flap_stops_deg'] == pytest.approx([-2.0, 18.0])
    # no stops without aerodynamics (natural frequencies) nor on a teetering rotor
    assert 'flap_stops' not in (tmp_path / 'rotor_vacuum.mbd').read_text()
    teeter = mbdyn_case.write(tmp_path / 't', reference_rotor(2), {**HEAD, 'hub_type': 'teetering', 'precone_deg': 2.5}, 3000)
    assert 'flap_stops' not in (tmp_path / 't' / 'rotor.mbd').read_text() and 'flap_stops_deg' not in teeter['main']['labels']


def test_trim_steps():
    # a rotor whose thrust is linear in the collective: the blade-element slope lands on the target in one step,
    # a slope off by half needs the secant steps
    def thrust(theta):
        return 4e5 * (theta - math.radians(1))
    target = thrust(math.radians(9))
    for slope, most in ((4e5, 1), (2e5, 4)):
        history = [(math.radians(8), thrust(math.radians(8)))]
        while abs(history[-1][1] - target) > 1e-6 * target:
            theta = mbdyn_rotor.next_collective(history, target, slope)
            history.append((theta, thrust(theta)))
            assert len(history) <= most + 1
    # steps are limited to 4° and the slope follows the textbook value
    assert mbdyn_rotor.next_collective([(0.0, 0.0)], 1e9, 1.0) == pytest.approx(math.radians(4))
    values = helicopter.analyse(reference_rotor(), HEAD, MASS_KG)['values']
    slope = mbdyn_rotor.thrust_slope(values, HEAD, 1.225, R)
    sa = values['solidity'] * 5.73
    expected = sa / 6 / (1 + sa / (16 * values['inflow_ratio'])) * 1.225 * math.pi * R**2 * values['tip_speed_m_s']**2
    assert slope == pytest.approx(expected) and 2e5 < slope < 2e6
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='trim_runs'):
        mbdyn_rotor.options({'trim_runs': 1})


def test_runner_trims_the_collective(integration_db):
    # the stand-in always returns the same run: the trim tries the steps, then says it did not reach the thrust
    configure(stand_in(integration_db, FIXTURES / 'cyclic'))
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0, 'single', 1.225, {**FIXTURE_OPTIONS['cyclic'], 'trim_tolerance_pct': 0.1})
    trim = out['trim']
    assert len(trim['runs']) >= 2 and trim['runs'][1]['collective_deg'] != trim['runs'][0]['collective_deg']
    assert trim['target_thrust_n'] == pytest.approx(5.0 * helicopter.G, rel=0.02)
    assert out['comparison'][0]['key'] == 'collective_deg' and out['notes'][0].startswith('Trimmed in')
    if not trim['converged']:
        assert 'NOT within' in out['notes'][0]
    # single rotor: the tail rotor balancing the MBDyn torque, with the closed-form tail model
    tail = out['tail']
    assert tail['thrust_n'] == pytest.approx(out['mbdyn']['torque_nm'] / helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, 5.0)['tail']['arm_m'])
    keys = [r['key'] for r in out['comparison']]
    assert 'tail_thrust_n' in keys and 'total_power_w' in keys and any(n.startswith('Tail rotor:') for n in out['notes'])


def test_block_and_drone_action(integration_db):
    assert BLOCKS['mbdyn_rotor']['category'] == 'Solvers' and BLOCKS['mbdyn_rotor']['label'] == 'MBDyn rotor (aeroelastic)'
    with pytest.raises(rotorcraft.RotorcraftBlockError, match='single-rotor'):
        rotorcraft.mbdyn_rotor({'config': {}}, {'vehicle': {'configuration': 'quad_x', 'mass_kg': 2.0}, 'spec': {'kind': 'propeller'}})
    from nova.application import drone
    config = drone.default()
    config['vehicle']['configuration'] = 'quad_x'
    with pytest.raises(drone.DroneServiceError, match='single-rotor'):
        drone.rotor_head_mbdyn(config)
    config['vehicle']['configuration'] = 'single'
    config['propeller']['source'] = 'parametric'
    with pytest.raises(drone.DroneServiceError, match='Integrations'):
        drone.rotor_head_mbdyn(config)


# ---------------------------------------------------------------- the real program
@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_hover_matches_the_closed_form(tmp_path):
    exe = Path(os.environ['NOVA_MBDYN'])
    source = tmp_path / 'case'
    info = mbdyn_case.write(source, reference_rotor(), HEAD, MASS_KG, 'single')
    output = execute_adapter(MBDynAdapter(), AdapterConfiguration(exe), {'case_directory': str(source), 'case': 'hover'}, tmp_path / 'runs')
    out = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
    closed = info['closed_form']
    assert out['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.03)
    assert out['coning_deg'] == pytest.approx(closed['coning_deg'], rel=0.08)
    assert out['flap_frequency_per_rev'] == pytest.approx(closed['flap_frequency_per_rev'], rel=0.01)
    assert out['lag_frequency_per_rev'] == pytest.approx(closed['lag_frequency_per_rev'], rel=0.05)
    # power against the closed form without the induced-power factor (MBDyn's momentum inflow has κ = 1)
    omega = RPM * math.pi / 30
    induced = closed['thrust_per_rotor_n'] * math.sqrt(closed['thrust_per_rotor_n'] / (2 * 1.225 * math.pi * R**2))
    ideal = closed['main_rotor_torque_nm'] * omega - (helicopter.KAPPA - 1) * induced
    assert out['power_w'] == pytest.approx(ideal, rel=0.05)
    shutil.rmtree(tmp_path / 'runs', ignore_errors=True)


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_trim_with_pitch_flap_coupling(integration_db):
    # δ₃ = 30°: the closed-form collective adds tan δ₃ (β₀ − β_p), so the first run is already near the weight (without it
    # the thrust was ≈ 20 % short); the trim closes the rest and the coning stays the one of the thrust
    configure(Path(os.environ['NOVA_MBDYN']))
    head = {**HEAD, 'delta3_deg': 30, 'lag_damper_nms_per_rad': 4e4}
    closed = helicopter.analyse(reference_rotor(), head, MASS_KG)['values']
    plain = helicopter.analyse(reference_rotor(), HEAD, MASS_KG)['values']
    assert closed['collective_hover_deg'] > plain['collective_hover_deg'] + 1 and closed['coning_deg'] == pytest.approx(plain['coning_deg'])
    out = mbdyn_rotor.run(reference_rotor(), head, MASS_KG, 'single', 1.225, {'case': 'hover', 'revolutions': 6})
    trim = out['trim']
    assert trim['converged'] and abs(trim['thrust_error_pct']) <= 1.0 and len(trim['runs']) <= 4
    assert abs(trim['runs'][0]['thrust_n'] / trim['target_thrust_n'] - 1) < 0.05
    rows = {r['key']: r for r in out['comparison']}
    assert abs(rows['collective_deg']['difference_pct']) < 5 and abs(rows['coning_deg']['difference_pct']) < 8
    assert abs(rows['flap_frequency_per_rev']['difference_pct']) < 1


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_flap_stops_hold_the_blade(integration_db):
    # 8° of cyclic flaps the reference blade to ≈ −4.9°: a stop at −2° holds it within about a degree and is reported
    configure(Path(os.environ['NOVA_MBDYN']))
    options = {'case': 'cyclic', 'cyclic_deg': [0.0, 8.0], 'revolutions': 6, 'trim': False}
    free = mbdyn_rotor.run(reference_rotor(), {**HEAD, 'flap_stop_down_deg': -30.0}, MASS_KG, 'single', 1.225, options)
    held = mbdyn_rotor.run(reference_rotor(), {**HEAD, 'flap_stop_down_deg': -2.0}, MASS_KG, 'single', 1.225, options)
    assert free['mbdyn']['flap_min_deg'] < -4 and not free['flap_stops']['down']
    assert -3.0 < held['mbdyn']['flap_min_deg'] < -2.0 and held['flap_stops']['down']
    assert held['notes'][0].startswith('Blades on the flap stops')


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_small_fast_rotor_runs(tmp_path):
    geometry, head, mass = small_drone_rotor()
    source = tmp_path / 'case'
    info = mbdyn_case.write(source, geometry, head, mass, 'single')
    output = execute_adapter(MBDynAdapter(), AdapterConfiguration(Path(os.environ['NOVA_MBDYN'])),
                             {'case_directory': str(source), 'case': 'hover'}, tmp_path / 'runs')
    out = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
    closed = info['closed_form']
    # the propeller blade is pitched 47° at the root: inboard it stalls in MBDyn's table, not in the linear closed form
    assert out['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.08)
    assert out['coning_deg'] == pytest.approx(closed['coning_deg'], rel=0.15)
    assert out['flap_frequency_per_rev'] == pytest.approx(closed['flap_frequency_per_rev'], rel=0.02)


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_coaxial_rotors_share_the_weight():
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp) / 'case'
        mbdyn_case.write(source, reference_rotor(), HEAD, MASS_KG, 'coaxial', revolutions=4)
        output = execute_adapter(MBDynAdapter(), AdapterConfiguration(Path(os.environ['NOVA_MBDYN'])),
                                 {'case_directory': str(source), 'case': 'hover'}, Path(tmp) / 'runs')
        out = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
        upper, lower = out['rotors']
        assert upper['thrust_n'] == pytest.approx(lower['thrust_n'], rel=1e-3)
        assert upper['torque_nm'] == pytest.approx(lower['torque_nm'], rel=1e-3)
        assert out['thrust_total_n'] == pytest.approx(MASS_KG * helicopter.G, rel=0.03)


# ---------------------------------------------------------------- elastic blades
ELASTIC_HEAD = {**HEAD, 'blade_structure': {'model': 'elastic'}}
STIFF = {'model': 'elastic', 'flap_stiffness_nm2': 5e7, 'lag_stiffness_nm2': 2e9, 'torsion_stiffness_nm2': 7e7}
SOFT = {'model': 'elastic', 'flap_stiffness_nm2': 5e4, 'lag_stiffness_nm2': 5e5}


def test_elastic_deck_structure(tmp_path):
    info = mbdyn_case.write(tmp_path, reference_rotor(), ELASTIC_HEAD, MASS_KG, 'single')
    deck = (tmp_path / 'rotor.mbd').read_text()
    st = helicopter.analyse(reference_rotor(), ELASTIC_HEAD, MASS_KG)['blade_structure']
    # 4 aerodynamic elements and a root element from the pitch bearing (6 % R) to the first station (13 % R): 5 beam3 of
    # 11 nodes a blade, the first the bearing node
    stations = info['elastic']['stations_m']
    assert stations[0] == pytest.approx(0.06 * R) and stations[1] == pytest.approx(0.13 * R, rel=1e-3) and stations[-1] == R
    per_blade = 2 * (len(stations) - 1) + 1
    assert per_blade == 11
    assert control_count(deck, 'structural nodes') == len(re.findall(r'^\tstructural: ', deck, re.M)) == 2 + 4 * (2 + per_blade)
    assert control_count(deck, 'beams') == len(re.findall(r'^\tbeam3: ', deck, re.M)) == 4 * 5
    assert control_count(deck, 'rigid bodies') == len(re.findall(r'^\tbody: ', deck, re.M)) == 4 * per_blade
    assert control_count(deck, 'aerodynamic elements') == len(re.findall(r'^\taerodynamic beam3: ', deck, re.M)) == 4 * 4
    assert 'aerodynamic body' not in deck and 'nonlinear solver: newton raphson;' in deck
    # the section law: EA, GA, GA practically rigid, GJ, flapwise EI, chordwise EI, damping proportional to the stiffness
    law = re.search(r'linear viscoelastic generic, diag, ([^;]+?), proportional, ([\d.e+-]+),', deck)
    numbers = [float(x) for x in law[1].split(',')]
    rigid = 100 * max(st['flap_stiffness_nm2'], st['lag_stiffness_nm2'], st['torsion_stiffness_nm2']) / st['chord_m']**2
    assert numbers == pytest.approx([rigid, rigid, rigid, st['torsion_stiffness_nm2'], st['flap_stiffness_nm2'], st['lag_stiffness_nm2']], rel=1e-9)
    assert float(law[2]) == pytest.approx(2 * 0.01 / (st['flap_elastic_per_rev'] * RPM * math.pi / 30), rel=1e-9)
    # integers beyond 2³¹ would overflow in MBDyn: every real carries a point or an exponent
    assert not re.search(r'\b\d{10,}\b(?![.e])', law[1])
    # lumped masses add up to the blade mass, blade 1 is bearing node 1109 then 1160…1169
    masses = [float(x) for x in re.findall(r'^\tbody: 11\d\d, 11\d\d, ([\d.e+-]+),', deck, re.M)]
    assert len(masses) == per_blade and sum(masses) == pytest.approx(BLADE_KG, rel=1e-9)
    assert sum(info['elastic']['node_masses_kg']) == pytest.approx(BLADE_KG, rel=1e-9)
    assert info['main']['labels']['rotors'][0]['blades'][0]['tip'] == 1169
    assert 'structural: 1169, dynamic' in deck and deck.count('orientation description, orientation matrix') == 4 * 2
    # the run without aerodynamics: mode-shaped kicks, finer steps for the highest measured mode
    vacuum = (tmp_path / 'rotor_vacuum.mbd').read_text()
    assert 'aerodynamic beam3' not in vacuum and 'couple: 1150' not in vacuum
    kicks = info['vacuum']['labels']
    assert set(kicks['kick']) == {'flap', 'lag'} and set(kicks['elastic_kick']) == {'flap', 'lag', 'torsion'}
    assert [kicks['elastic_kick'][k]['blade'] for k in ('flap', 'lag', 'torsion')] == [2, 3, 0]
    assert control_count(vacuum, 'forces') == len(re.findall(r'^\t(force|couple): ', vacuum, re.M))
    highest = max(st['flap_elastic_per_rev'], st['lag_elastic_per_rev'], st['torsion_per_rev'])
    assert info['vacuum']['steps_per_revolution'] == math.ceil(30 * highest)
    assert info['outputs'] == ['rotor.out', 'rotor.jnt', 'rotor.rot', 'rotor_vacuum.out', 'rotor_vacuum.jnt', 'rotor.mov', 'rotor_vacuum.act']
    # rigid decks do not change with the rigid model stated explicitly
    mbdyn_case.write(tmp_path / 'a', reference_rotor(), HEAD, MASS_KG)
    mbdyn_case.write(tmp_path / 'b', reference_rotor(), {**HEAD, 'blade_structure': {'model': 'rigid'}}, MASS_KG)
    assert (tmp_path / 'a' / 'rotor.mbd').read_text() == (tmp_path / 'b' / 'rotor.mbd').read_text()
    assert 'beam3' not in (tmp_path / 'a' / 'rotor.mbd').read_text()
    with pytest.raises(mbdyn_case.MBDynCaseError, match='teetering'):
        mbdyn_case.write(tmp_path / 't', reference_rotor(2), {**ELASTIC_HEAD, 'hub_type': 'teetering', 'precone_deg': 2.5}, 3000)


def test_elastic_reader_helpers():
    # a slow drift and a second mode around the measured one do not move the spectral peak
    t = np.linspace(0, 2, 4001)
    x = 5 * t**2 + np.sin(2 * math.pi * 30 * t) * np.exp(-t) + 0.3 * np.sin(2 * math.pi * 75 * t)
    assert mbdyn_case._band_frequency(t, x, 28.0) == pytest.approx(30.0, rel=5e-3)
    assert mbdyn_case._band_frequency(t, np.zeros_like(t), 28.0) is None
    # tip deflection and twist from the bearing and tip node motion of a blade along +x
    rot = np.eye(3)
    twist = math.radians(2.0)
    tip_rot = np.array([[1, 0, 0], [0, math.cos(twist), -math.sin(twist)], [0, math.sin(twist), math.cos(twist)]])
    rows = {9: [[0.5, 0, 0, *rot.ravel()]] * 3, 69: [[8.0, -0.01, 0.2, *tip_rot.ravel()]] * 3, 1: [[0.4, 0, 0, *rot.ravel()]] * 3}
    flap, lag, tw, beta = mbdyn_case.elastic_tip(rows, {'node': 9, 'tip': 69, 'flap': 1}, [0, 0, 0], 1, 3)
    assert flap == pytest.approx([0.2] * 3) and lag == pytest.approx([0.01] * 3) and tw == pytest.approx([2.0] * 3)
    assert beta == pytest.approx([math.degrees(math.asin(0.2 / math.hypot(7.6, 0.01, 0.2)))] * 3)


def test_elastic_comparison_rows():
    structure = helicopter.analyse(reference_rotor(), ELASTIC_HEAD, MASS_KG)['blade_structure']
    result = {'flap_elastic_per_rev': 3.2, 'lag_elastic_per_rev': None, 'torsion_per_rev': 17.0, 'flap_frequency_per_rev': 1.03,
              'tip_flap_m': -0.014, 'tip_lag_m': -0.002, 'tip_twist_deg': -0.04}
    rows = {r['key']: r for r in mbdyn_rotor.elastic_rows(result, structure)}
    assert rows['flap_elastic_per_rev']['closed_form'] == pytest.approx(structure['flap_elastic_per_rev'])
    assert rows['lag_elastic_per_rev']['mbdyn'] is None and rows['lag_elastic_per_rev']['difference_pct'] is None
    summary = mbdyn_rotor.elastic_summary(result, structure, RPM, R)
    assert {m['key'] for m in summary['measured']} == {'flap_1', 'torsion_1', 'flap_hinge'}
    assert summary['tip']['tip_flap_pct_radius'] == pytest.approx(-0.014 / R * 100)
    assert any('first elastic lag not measured' in n for n in summary['notes'])
    assert summary['fan'] == structure['fan'] and summary['properties']['estimated']


def _real_run(tmp_path, head, case='hover', **options):
    source = tmp_path / 'case'
    info = mbdyn_case.write(source, reference_rotor(), head, MASS_KG, 'single', case=case, **options)
    output = execute_adapter(MBDynAdapter(), AdapterConfiguration(Path(os.environ['NOVA_MBDYN'])),
                             {'case_directory': str(source), 'case': case, 'elastic': 'elastic' in info}, tmp_path / 'runs')
    out = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
    shutil.rmtree(tmp_path / 'runs', ignore_errors=True)
    return info, out


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_stiff_elastic_blade_is_the_rigid_blade(tmp_path):
    # a blade 100 times stiffer than the estimate: thrust, coning and flap frequency of the rigid blade (measured
    # +0.4 %, −0.1 %, +0.1 %), no visible deflection, the elastic flap mode at the Southwell frequency
    _, rigid = _real_run(tmp_path / 'r', HEAD)
    info, stiff = _real_run(tmp_path / 's', {**HEAD, 'blade_structure': STIFF})
    assert stiff['thrust_n'] == pytest.approx(rigid['thrust_n'], rel=0.02)
    assert stiff['coning_deg'] == pytest.approx(rigid['coning_deg'], rel=0.03)
    assert stiff['flap_frequency_per_rev'] == pytest.approx(rigid['flap_frequency_per_rev'], rel=0.01)
    assert stiff['lag_frequency_per_rev'] == pytest.approx(rigid['lag_frequency_per_rev'], rel=0.02)
    assert abs(stiff['tip_flap_m']) < 1e-4 * R * 10 and abs(stiff['tip_twist_deg']) < 0.01
    assert stiff['flap_elastic_per_rev'] == pytest.approx(info['elastic']['flap_elastic_per_rev'], rel=0.03)
    assert stiff['lag_elastic_per_rev'] is None and stiff['torsion_per_rev'] is None      # above 24/rev


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_soft_elastic_blade_against_southwell(tmp_path):
    # flapwise EI 10 times, chordwise 38 times softer than the estimate: the tip bends visibly and the first elastic
    # flap, lag and torsion frequencies follow Southwell (measured −2.7 %, −1.3 %, −0.7 %)
    info, soft = _real_run(tmp_path, {**HEAD, 'blade_structure': SOFT})
    _, default = _real_run(tmp_path / 'd', ELASTIC_HEAD)
    assert abs(soft['tip_flap_m']) > 1e-3 * R and abs(soft['tip_flap_m']) > abs(default['tip_flap_m'])
    assert abs(soft['tip_lag_m']) > abs(default['tip_lag_m'])
    for key in ('flap_elastic_per_rev', 'lag_elastic_per_rev', 'torsion_per_rev'):
        assert soft[key] == pytest.approx(info['elastic'][key], rel=0.10)
    # the blade carries the same weight share and keeps the closed-form coning within a few per cent
    assert soft['thrust_n'] == pytest.approx(info['closed_form']['thrust_per_rotor_n'], rel=0.03)
    assert soft['coning_deg'] == pytest.approx(info['closed_form']['coning_deg'], rel=0.05)
    assert soft['flap_frequency_per_rev'] == pytest.approx(info['closed_form']['flap_frequency_per_rev'], rel=0.01)


@pytest.mark.skipif(not os.environ.get('NOVA_MBDYN'), reason='set NOVA_MBDYN to the mbdyn executable to run MBDyn')
def test_real_mbdyn_elastic_runner_and_small_rotor(integration_db, tmp_path):
    configure(Path(os.environ['NOVA_MBDYN']))
    out = mbdyn_rotor.run(reference_rotor(), ELASTIC_HEAD, MASS_KG, 'single', 1.225, {'case': 'cyclic', 'cyclic_deg': [0.0, 2.0],
                                                                                    'revolutions': 6, 'trim': False})
    rows = {r['key']: r for r in out['comparison']}
    assert abs(rows['flapping_per_cyclic']['difference_pct']) < 8 and abs(rows['flap_elastic_per_rev']['difference_pct']) < 5
    assert abs(rows['torsion_per_rev']['difference_pct']) < 5 and abs(rows['lag_elastic_per_rev']['difference_pct']) < 5
    assert out['elastic']['tip']['tip_flap_m'] is not None and len(out['elastic']['measured']) == 5
    assert 'elastic blades (4 three-node beam elements' in out['notes'][1]
    # the default helicopter drone (hingeless, 18 000 rpm, 3 g blades) with the estimated section runs too
    geometry, head, mass = small_drone_rotor()
    head = {**head, 'blade_structure': {'model': 'elastic'}}
    source = tmp_path / 'small'
    info = mbdyn_case.write(source, geometry, head, mass, 'single')
    output = execute_adapter(MBDynAdapter(), AdapterConfiguration(Path(os.environ['NOVA_MBDYN'])),
                             {'case_directory': str(source), 'case': 'hover', 'elastic': True}, tmp_path / 'runs')
    small = mbdyn_case.results_from_texts(output['data']['texts'], json.loads(output['data']['info']))
    assert small['thrust_n'] == pytest.approx(info['closed_form']['thrust_per_rotor_n'], rel=0.08)
    assert small['flap_elastic_per_rev'] == pytest.approx(info['elastic']['flap_elastic_per_rev'], rel=0.05)
    shutil.rmtree(tmp_path / 'runs', ignore_errors=True)
