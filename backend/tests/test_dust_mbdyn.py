"""DUST–MBDyn coupling of the helicopter rotor head: the coupled case (MBDyn deck with the external force, DUST blades placed
on MBDyn's nodes, preCICE configuration), the reader on trimmed real outputs, the adapter and the runner with a stand-in
launcher, and (with NOVA_DUST_MBDYN pointing to the coupled launcher) real coupled runs.

The fixtures in tests/fixtures/dust_mbdyn were written by a coupled run (DUST 0.8.2-b built with preCICE 2.5.1, MBDyn
develop 5373a64 with mbc_py) of FIXTURE_ROTOR / FIXTURE_HEAD with FIXTURE_OPTIONS: the driver's loads log and MBDyn's
outputs, cut to the lines and columns the reader uses and rounded to 8 significant digits.
"""
import json
import math
import os
import re
import shutil
import stat
import sys
import textwrap
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest

import database
from nova.adapters.base import AdapterConfiguration, AdapterError, execute_adapter
from nova.adapters.dust_mbdyn import DustMbdynAdapter
from nova.adapters.registry import descriptors
from nova.application import dust_mbdyn_rotor, mbdyn_rotor
from nova.blocks import rotorcraft
from nova.infrastructure import library
from nova.physics import dust_mbdyn, helicopter, mbdyn_case
from tests.reference_rotor import BLADE_KG, FLAP_HINGE_PCT, MASS_KG, RPM, R, reference_rotor

FIXTURES = Path(__file__).parent / 'fixtures' / 'dust_mbdyn'
FR = 0.7
FIXTURE_ROTOR = {'radius_m': FR, 'blades': 3,
                 'stations': [{'radius_m': float(x), 'chord_m': 0.06, 'twist_deg': -10 * (x / FR - 0.75)} for x in np.linspace(0.15 * FR, FR, 8)]}
FIXTURE_HEAD = {'rpm': 1350, 'flap_hinge_offset_pct': 5.0, 'lag_hinge_offset_pct': 8.0, 'blade_mass_kg': 0.15,
                'lag_damper_nms_per_rad': 0.02, 'coaxial': {'spacing_m': 0.14}, 'blade_structure': {'model': 'elastic'}}
FIXTURE_MASS = 5.0
FIXTURE_OPTIONS = dict(revolutions=4, steps_per_revolution=36, average_revolutions=1, span_elements=10)
ELASTIC_HEAD = {'rpm': RPM, 'flap_hinge_offset_pct': FLAP_HINGE_PCT, 'blade_mass_kg': BLADE_KG, 'blade_structure': {'model': 'elastic'}}


def _vector(text, key):
    return np.array([float(x) for x in re.search(rf'^{key} = \(/(.+)/\)', text, re.M)[1].split(',')])


# ---------------------------------------------------------------- case writing
def test_coupled_mbdyn_deck(tmp_path):
    info = mbdyn_case.write(tmp_path, reference_rotor(), ELASTIC_HEAD, MASS_KG, 'single', revolutions=4, steps_per_revolution=36,
                            coupled=True)
    deck = (tmp_path / 'rotor.mbd').read_text()
    plain = mbdyn_case.write(tmp_path / 'p', reference_rotor(), ELASTIC_HEAD, MASS_KG, 'single', revolutions=4, steps_per_revolution=36)
    labels = info['main']['labels']
    nodes = labels['coupling_nodes']
    # every beam node of the four blades (the bearing node first), no aerodynamics of MBDyn's own
    assert len(nodes) == 4 * 11 and nodes[:2] == [1109, 1160] and labels['rotors'][0]['blades'][0]['radii_m'][-1] == pytest.approx(R)
    assert 'external structural' in deck and '"$MBSOCK"' in deck and 'coupling, loose, send after predict, no' in deck and 'orientation vector' in deck
    assert f'{len(nodes)}, ' + ', '.join(map(str, nodes)) + ';' in deck
    assert 'aerodynamic beam3' not in deck and 'induced velocity' not in deck and 'air properties' not in deck
    assert 'forces: 1;' in deck
    # one step past DUST's end; the run without aerodynamics is the plain elastic one
    assert info['main']['final_time_s'] == pytest.approx(plain['main']['final_time_s'] + plain['main']['time_step_s'])
    assert (tmp_path / 'rotor_vacuum.mbd').read_text() == (tmp_path / 'p' / 'rotor_vacuum.mbd').read_text()
    assert info['coupled'] and 'coupled' not in plain
    with pytest.raises(mbdyn_case.MBDynCaseError, match='elastic blades in hover'):
        mbdyn_case.write(tmp_path / 'r', reference_rotor(), {**ELASTIC_HEAD, 'blade_structure': {'model': 'rigid'}}, MASS_KG, coupled=True)
    with pytest.raises(mbdyn_case.MBDynCaseError, match='elastic blades in hover'):
        mbdyn_case.write(tmp_path / 'c', reference_rotor(), ELASTIC_HEAD, MASS_KG, case='cyclic', cyclic_deg=(0, 2), coupled=True)


def dust_position(text, nodes_text, p, Q, point):
    """Where DUST puts a point of the blade file at the start: x = p + R (Cᵀ x_file − n) with R = Q, the node frame."""
    C = _vector(text, 'coupling_node_orientation').reshape(3, 3).T
    n = np.array([[float(v) for v in line.split()] for line in nodes_text.splitlines()])
    return p + Q @ (C.T @ point - n[0])


@pytest.mark.parametrize('layout', ['single', 'coaxial', 'tandem'])
def test_dust_blades_sit_on_the_mbdyn_blades(tmp_path, layout):
    head = {**ELASTIC_HEAD, 'precone_deg': 3.0} if layout == 'single' else ELASTIC_HEAD
    info = dust_mbdyn.write(tmp_path, reference_rotor(), head, MASS_KG, layout, revolutions=4, steps_per_revolution=36)
    labels = info['mbdyn']['main']['labels']
    dust = tmp_path / 'dust'
    reference = np.loadtxt(tmp_path / 'mbdyn' / 'refConfigNodes.in')
    assert len(reference) == info['nodes'] == len(labels['coupling_nodes'])
    # the node sets of the blades are apart: preCICE's nearest-neighbour mapping finds each node's own
    gaps = np.linalg.norm(reference[:, None] - reference[None], axis=2) + np.eye(len(reference)) * 1e9
    assert gaps.min() > 0.02 * R
    cone = math.radians(info['precone_deg'])
    assert cone == pytest.approx(math.radians(3.0 if layout == 'single' else 0.0))
    count = 0
    for rotor in labels['rotors']:
        centre, sign = np.array(rotor['centre_m']), rotor['sign']
        for blade in rotor['blades']:
            name = f'r{rotor["label"]}b{blade["index"]}'
            text, nodes_text = (dust / f'blade_{name}.in').read_text(), (dust / f'nodes_{name}.in').read_text()
            n = np.loadtxt(dust / f'nodes_{name}.in')
            assert np.allclose(n, reference[count:count + len(n)])
            count += len(n)
            Q = dust_mbdyn.node_frame(blade['pitch_axis'], blade['lead'])
            p = centre + blade['radii_m'][0] * np.array(blade['radial'])
            start = _vector(text, 'starting_point')
            s0 = float(re.search(r'^! section 1: r = ([\d.]+) m', text, re.M)[1])
            # the quarter-chord point of the first section lands on the coned blade axis, a point ahead of it in the lead
            # direction, a point above it on the blade normal
            on_axis = dust_position(text, nodes_text, p, Q, start)
            assert on_axis == pytest.approx(centre + s0 * np.array(blade['radial']), abs=1e-5)
            psi0 = blade['psi0_rad']
            radial0 = np.array([math.cos(psi0), sign * math.sin(psi0), 0.0])
            lead0 = sign * np.cross([0, 0, 1.0], radial0)
            assert dust_position(text, nodes_text, p, Q, start + [-0.1, 0, 0]) - on_axis == pytest.approx(0.1 * lead0, abs=1e-5)
            up = np.array([0, 0, 0.1 * sign])
            assert (dust_position(text, nodes_text, p, Q, start + up) - on_axis)[2] == pytest.approx(0.1, abs=1e-5)
            # the counter-rotating rotor carries the inverted blade (pitch and coning reversed)
            twist = float(re.search(r'^twist = ([-\d.]+)', text, re.M)[1])
            assert math.copysign(1, twist) == sign and f'dihed = {sign * math.degrees(cone):.6f}' in text
    assert count == info['nodes']
    pre = (dust / 'dust_pre.in').read_text()
    assert pre.count('comp_name = Blade_') == 4 * len(labels['rotors']) and 'ref_tag = Blades' in pre
    assert not (dust / 'dust_post.in').exists() and not (dust / 'blade.in').exists()
    if layout == 'tandem':
        assert labels['rotors'][1]['centre_m'][2] == pytest.approx(0.2 * R)
    # MBDyn takes two steps per DUST step (72 a revolution against 36) and runs one step longer
    dust_in = (dust / 'dust.in').read_text()
    dt = float(re.search(r'^dt = ([\d.e-]+)', dust_in, re.M)[1])
    assert info['substeps'] == 2 and info['mbdyn_steps_per_revolution'] == 72
    assert dt == pytest.approx(2 * info['mbdyn']['main']['time_step_s'], rel=1e-6)
    assert info['mbdyn']['main']['final_time_s'] == pytest.approx(info['final_time_s'] + dt / 2, rel=1e-6)


def test_precice_configuration_and_driver(tmp_path):
    info = dust_mbdyn.write(tmp_path, FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', **FIXTURE_OPTIONS)
    config = (tmp_path / 'precice-config.xml').read_text()
    assert info['windows'] == 144 and '<max-time-windows value="144" />' in config and 'serial-explicit' in config
    assert 'first="MBDyn" second="dust"' in config and 'exchange-directory=".."' in config and info['substeps'] == 2
    for field in dust_mbdyn.FIELDS:
        assert f'<data:vector name="{field}" />' in config
    driver = (tmp_path / 'nova_coupled.py').read_text()
    compile(driver, 'nova_coupled.py', 'exec')
    assert "'refConfigNodes.in'" in driver and 'nova_loads.dat' in driver
    data = json.loads((tmp_path / 'nova_coupling.json').read_text())
    assert data['nodes'] == 33 and data['rotors'][0]['nodes'] == [0, 33] and data['time_step_s'] == pytest.approx(2 * math.pi / (1350 * math.pi / 30) / 36)
    assert data['rotors'][0]['blades'] == [[0, 11], [11, 22], [22, 33]]
    with pytest.raises(dust_mbdyn.DustMbdynError, match='elastic blades'):
        dust_mbdyn.write(tmp_path / 'r', FIXTURE_ROTOR, {**FIXTURE_HEAD, 'blade_structure': {'model': 'rigid'}}, FIXTURE_MASS)


def driver():
    namespace = {'__name__': 'nova_coupled', '__file__': 'nova_coupled.py'}
    exec(compile(dust_mbdyn.DRIVER_SCRIPT, 'nova_coupled.py', 'exec'), namespace)
    return namespace


def rotation(theta):
    angle = np.linalg.norm(theta)
    k = np.array([[0, -theta[2], theta[1]], [theta[2], 0, -theta[0]], [-theta[1], theta[0], 0]]) / max(angle, 1e-300)
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def test_rotation_vectors_on_one_branch_along_each_blade():
    """Near half a turn MBDyn's rotation vectors (angle in [0, π]) of neighbouring nodes point opposite ways; the driver
    moves them onto the branch of the blade's first node, the same rotations."""
    one_branch = driver()['one_branch']
    axis = np.array([0.3, 0.1, 1.0]) / np.linalg.norm([0.3, 0.1, 1.0])
    angles = [math.pi - 0.01, math.pi - 0.002, math.pi + 0.004, math.pi + 0.01]
    principal = np.array([(a if a <= math.pi else a - 2 * math.pi) * axis for a in angles])
    assert np.linalg.norm(principal[2] - principal[1]) > 6.0          # the jump MBDyn sends
    other = np.array([[0.1, 0.0, 0.0], [0.11, 0.0, 0.0]])
    theta = one_branch(np.vstack([principal, other]), [[0, 4], [4, 6]])
    assert np.allclose(theta[:4], np.array(angles)[:, None] * axis)
    assert np.allclose(theta[4:], other)
    for a, b in zip(theta, np.vstack([principal, other])):
        assert np.allclose(rotation(a), rotation(b))


def test_prediction_of_the_next_step_turns_the_rotor():
    """DUST is given the motion one step ahead: a blade turning rigidly with the hub is predicted exactly (position,
    orientation, velocities), for either sense of rotation; rotation vectors go back and forth to matrices."""
    d = driver()
    rng = np.random.default_rng(1)
    theta = rng.normal(size=(20, 3))
    theta *= (rng.uniform(0.05, math.pi - 0.05, 20) / np.linalg.norm(theta, axis=1))[:, None]
    assert np.allclose(d['vector'](d['rotation'](theta)), theta)
    omega, dt, centre = 30.0, 0.004, np.array([0.5, -0.2, 1.0])
    for sign in (1, -1):
        case = {'omega_rad_s': omega, 'rotors': [{'nodes': [0, 3], 'centre_m': list(centre), 'sign': sign}]}
        spin = np.array([0, 0, sign * omega])

        def state(t):
            psi = sign * omega * t
            turn = np.array([[math.cos(psi), -math.sin(psi), 0], [math.sin(psi), math.cos(psi), 0], [0, 0, 1]])
            r = np.array([[1.0, 0.1, 0.05], [2.0, 0.1, 0.1], [3.0, 0.1, 0.15]]) @ turn.T
            R = turn @ rotation(np.array([0.1, 0.05, 0.0]))
            return centre + r, d['vector'](np.repeat(R[None], 3, axis=0)), np.cross(spin, r), np.tile(spin, (3, 1))
        x, theta, v, w = d['predict'](*state(0.3), case, dt)
        x1, theta1, v1, w1 = state(0.3 + dt)
        assert np.allclose(x, x1) and np.allclose(v, v1) and np.allclose(w, w1)
        assert np.allclose(d['rotation'](theta), d['rotation'](theta1))
        # over MBDyn's substeps the loads turn with the blade they act on
        x0 = state(0.3)[0]
        force, moment = d['follow'](x0 - centre, np.cross([0, 0, 1.0], x0 - centre), case, dt)
        assert np.allclose(force, x1 - centre) and np.allclose(moment, np.cross([0, 0, 1.0], x1 - centre))


# ---------------------------------------------------------------- reader (fixtures from a real coupled run)
def fixture_case(tmp_path):
    return dust_mbdyn.write(tmp_path, FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', **FIXTURE_OPTIONS)


def fixture_texts():
    return {name: (FIXTURES / name).read_text() for name in dust_mbdyn.output_files()}


def test_reader_on_a_real_coupled_run(tmp_path):
    info = fixture_case(tmp_path)
    out = dust_mbdyn.results(fixture_texts(), info, info['mbdyn'])
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS)
    values, structure = closed['values'], closed['blade_structure']
    rotor = out['rotors'][0]
    # the loads of the last revolution: about the closed-form thrust (its collective), the rotor turns against its torque
    assert rotor['thrust_n'] == pytest.approx(values['thrust_per_rotor_n'], rel=0.25) and rotor['torque_nm'] > 0
    assert 1.0 < out['induced_power_factor'] < 1.6 and 0.4 < rotor['figure_of_merit'] < 0.8
    assert len(rotor['thrust_history']) == info['windows'] and out['windows'] == info['windows']
    # MBDyn's elastic blade: coning near the closed form, a small tip deflection, frequencies near Southwell's
    assert out['coning_deg'] == pytest.approx(values['coning_deg'], abs=0.5)
    assert abs(rotor['tip_flap_m']) < 0.01 * FR and abs(rotor['tip_twist_deg']) < 0.5
    modes = {m['key']: m['rotating_per_rev'] for m in structure['modes']}
    assert out['flap_elastic_per_rev'] == pytest.approx(modes['flap_1'], rel=0.1)
    assert out['flap_frequency_per_rev'] == pytest.approx(values['flap_frequency_per_rev'], rel=0.1)
    # one rotor-element row a MBDyn step: the loads held over the substeps
    with pytest.raises(dust_mbdyn.DustMbdynError, match='no blade loads'):
        dust_mbdyn.results({**fixture_texts(), dust_mbdyn.LOADS: '# t substeps\n'}, info, info['mbdyn'])
    short = '\n'.join(fixture_texts()[dust_mbdyn.LOADS].splitlines()[:20])
    with pytest.raises(dust_mbdyn.DustMbdynError):
        dust_mbdyn.results({**fixture_texts(), dust_mbdyn.LOADS: short}, info, info['mbdyn'])


# ---------------------------------------------------------------- adapter and runner with a stand-in launcher
def stand_in(directory, fail=None):
    """A launcher that runs `python3 -c <probe>` (answers as preCICE 2.5.0 with every program found) and
    `python3 nova_coupled.py <stage>` (copies the fixture outputs of the stage into the run directory)."""
    path = Path(directory) / 'launcher'
    path.write_text(f'#!{sys.executable}\n' + textwrap.dedent(f'''\
        import shutil, sys
        from pathlib import Path
        args = sys.argv[1:]
        if args[:2] == ['python3', '-c']:
            print('NOVA-PROBE 2.5.0 -')
            sys.exit(0)
        assert args[:2] == ['python3', 'nova_coupled.py'] and Path('precice-config.xml').exists()
        assert Path('dust/dust.in').exists() and Path('dust/Output').is_dir() and Path('mbdyn/rotor.mbd').exists()
        stage = args[2]
        fail = {fail!r}
        if fail == stage:
            print('[nova] DUST stopped: ERROR in "solve", something is wrong (see dust/dust.log)')
            sys.exit(3)
        names = ['rotor_vacuum.out', 'rotor_vacuum.jnt', 'rotor_vacuum.act'] if stage == 'vacuum' else ['rotor.out', 'rotor.jnt', 'rotor.mov']
        for name in names:
            shutil.copy(Path({str(FIXTURES)!r}, 'mbdyn', name), Path('mbdyn', name))
        if stage == 'coupled':
            shutil.copy(Path({str(FIXTURES)!r}, 'nova_loads.dat'), 'nova_loads.dat')
        '''))
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return path


def test_adapter_runs_both_stages(tmp_path):
    source = tmp_path / 'case'
    info = fixture_case(source)
    adapter = DustMbdynAdapter()
    exe = stand_in(tmp_path)
    assert adapter.probe(AdapterConfiguration(exe))['version'] == 'preCICE 2.5.0'
    with pytest.raises(AdapterError, match='timeout'):
        adapter.prepare({'case_directory': str(source), 'timeout_seconds': 9000}, AdapterConfiguration(exe), tmp_path)
    (source / 'stray').mkdir()
    (source / 'stray' / 'x.txt').write_text('x')
    with pytest.raises(AdapterError, match='plain files'):
        adapter.validate({'case_directory': str(source)}, AdapterConfiguration(exe))
    shutil.rmtree(source / 'stray')
    output = execute_adapter(adapter, AdapterConfiguration(exe), {'case_directory': str(source)}, tmp_path / 'runs')
    stages = output['provenance']['stages']
    assert [s['command'][-1] for s in stages] == ['vacuum', 'coupled']
    out = dust_mbdyn.results(output['data']['texts'], json.loads(output['data']['info']), json.loads(output['data']['mbdyn_info']))
    assert out['thrust_n'] == pytest.approx(dust_mbdyn.results(fixture_texts(), info, info['mbdyn'])['thrust_n'])
    assert 'dust_mbdyn' in {d['id'] for d in descriptors()}


@pytest.fixture
def integration_db(tmp_path):
    with patch.object(database, 'DB_PATH', tmp_path / 'nova.db'):
        database.init_database()
        library.initialize()
        yield tmp_path


def configure(path):
    library.save('integration', {'schema_version': 1, 'adapter_id': 'dust_mbdyn', 'executable': str(path),
                                 'environment_kind': 'local_executable', 'options': {}, 'probe': {'version': 'preCICE 2.5.0'}})


def test_runner_flies_elastic_blades_in_the_free_wake(integration_db):
    options = {'case': 'hover', 'wake': 'dust', **FIXTURE_OPTIONS}
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='No DUST–MBDyn integration'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', 1.225, options)
    configure(stand_in(integration_db))
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='mbdyn_steps_per_revolution'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', 1.225, {**options, 'mbdyn_steps_per_revolution': 12})
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', 1.225, options)
    assert out['solver'] == 'dust_mbdyn' and out['wake'] == 'dust' and out['program'] == 'preCICE 2.5.0'
    rows = {r['key']: r for r in out['comparison']}
    assert {'thrust_1_n', 'torque_1_nm', 'power_w', 'induced_power_factor', 'figure_of_merit', 'coning_deg',
            'flap_elastic_per_rev', 'lag_elastic_per_rev', 'torsion_per_rev'} <= set(rows)
    assert rows['thrust_1_n']['value'] == out['dust_mbdyn']['thrust_n']
    assert out['elastic']['tip']['tip_flap_m'] == pytest.approx(out['dust_mbdyn']['tip_flap_m'])
    assert out['case_info']['substeps'] == 2 and any('DUST–MBDyn coupled' in n for n in out['notes'])
    json.dumps(out)
    # the block passes the options through and reports the coupled values
    seen = {}

    def fake_run(blade, head, mass, layout, density, run_options, cancelled=None):
        seen.update(run_options)
        return out
    with patch.object(mbdyn_rotor, 'run', fake_run), patch.object(rotorcraft, 'blade', lambda spec: (FIXTURE_ROTOR, 1.225)):
        block = rotorcraft.mbdyn_rotor({'config': {**options, 'mbdyn_steps_per_revolution': 144, 'head': FIXTURE_HEAD}},
                                       {'vehicle': {'configuration': 'single', 'mass_kg': FIXTURE_MASS}, 'spec': {}})
    assert seen['wake'] == 'dust' and seen['mbdyn_steps_per_revolution'] == 144
    assert block['values']['dust_mbdyn_thrust_n'] == out['dust_mbdyn']['thrust_n']
    # rigid blades still fly the rigid free wake (DUST alone)
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='No DUST integration'):
        mbdyn_rotor.run(FIXTURE_ROTOR, {**FIXTURE_HEAD, 'blade_structure': {'model': 'rigid'}}, FIXTURE_MASS, 'single', 1.225, options)


def test_failed_coupled_run_reports_the_error(integration_db):
    configure(stand_in(integration_db, fail='coupled'))
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='something is wrong'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', 1.225, {'wake': 'dust', **FIXTURE_OPTIONS})


# ---------------------------------------------------------------- the real programs
def run_real(tmp_path, layout, head, mass, **kw):
    exe = Path(os.environ['NOVA_DUST_MBDYN'])
    info = dust_mbdyn.write(tmp_path / 'case', FIXTURE_ROTOR, head, mass, layout, **{**FIXTURE_OPTIONS, **kw})
    output = execute_adapter(DustMbdynAdapter(), AdapterConfiguration(exe), {'case_directory': str(tmp_path / 'case')}, tmp_path / 'runs')
    return dust_mbdyn.results(output['data']['texts'], info, info['mbdyn'])


@pytest.mark.skipif(not os.environ.get('NOVA_DUST_MBDYN'), reason='set NOVA_DUST_MBDYN to the coupled DUST–MBDyn launcher')
def test_real_coupled_run_near_the_closed_form(tmp_path):
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS)['values']
    out = run_real(tmp_path, 'single', FIXTURE_HEAD, FIXTURE_MASS)
    assert out['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.25)
    assert out['coning_deg'] == pytest.approx(closed['coning_deg'], abs=0.5)
    assert abs(out['tip_flap_m']) < 0.01 * FR


@pytest.mark.skipif(not os.environ.get('NOVA_DUST_MBDYN'), reason='set NOVA_DUST_MBDYN to the coupled DUST–MBDyn launcher')
def test_real_coupled_coaxial_pair(tmp_path):
    out = run_real(tmp_path, 'coaxial', FIXTURE_HEAD, 2 * FIXTURE_MASS)
    upper, lower = out['rotors']
    assert upper['thrust_n'] > lower['thrust_n'] > 0 and upper['torque_nm'] > 0 and lower['torque_nm'] > 0
