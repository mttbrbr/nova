"""DUST free wake of the helicopter rotor head: case writing, load reading on fixtures from real runs, the adapter and the
runner with stand-in executables, and (with NOVA_DUST pointing to the dust executable, dust_pre and dust_post next to it)
real runs compared with the closed form.

The fixtures in tests/fixtures/dust were written by DUST 0.8.2-b (commit b9e18655) for the coaxial pair of FIXTURE_ROTOR /
FIXTURE_HEAD with FIXTURE_OPTIONS (``coaxial``) and for one of its rotors alone (``isolated``), cut to the first seven
columns of the integral-loads files (t, F, M) and rounded to 8 significant digits.
"""
import json
import math
import os
import re
import stat
import sys
import textwrap
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest

import database
from nova.adapters.base import AdapterConfiguration, AdapterError, execute_adapter
from nova.adapters.dust import DustAdapter
from nova.application import dust_rotor, mbdyn_rotor
from nova.blocks import rotorcraft
from nova.infrastructure import library
from nova.physics import dust_case, dust_rotorcraft, helicopter, mbdyn_case
from tests.reference_rotor import BLADE_KG, FLAP_HINGE_PCT, MASS_KG, RPM, R, reference_rotor

FIXTURES = Path(__file__).parent / 'fixtures' / 'dust'
FR = 0.7
FIXTURE_ROTOR = {'radius_m': FR, 'blades': 3,
                 'stations': [{'radius_m': float(x), 'chord_m': 0.06, 'twist_deg': -10 * (x / FR - 0.75)} for x in np.linspace(0.15 * FR, FR, 8)]}
FIXTURE_HEAD = {'rpm': 1350, 'flap_hinge_offset_pct': 5.0, 'lag_hinge_offset_pct': 8.0, 'blade_mass_kg': 0.15,
                'coaxial': {'spacing_m': 0.14}}
FIXTURE_MASS = 5.0
FIXTURE_OPTIONS = dict(revolutions=8, steps_per_revolution=24, average_revolutions=2, span_elements=10)
HEAD = {'rpm': RPM, 'flap_hinge_offset_pct': FLAP_HINGE_PCT, 'blade_mass_kg': BLADE_KG}


def blade_sections(text):
    """(chord, twist, nelem_span) per section/region of a parametric blade file."""
    chords = [float(x) for x in re.findall(r'^chord = ([-\d.e]+)$', text, re.M)]
    twists = [float(x) for x in re.findall(r'^twist = ([-\d.e]+)$', text, re.M)]
    return chords, twists, [int(x) for x in re.findall(r'^nelem_span = (\d+)$', text, re.M)]


# ---------------------------------------------------------------- case writing
def test_single_rotor_case(tmp_path):
    info = dust_rotorcraft.write(tmp_path, reference_rotor(), HEAD, MASS_KG, 'single')
    closed = helicopter.analyse(reference_rotor(), HEAD, MASS_KG)['values']
    names = {p.name for p in tmp_path.iterdir()}
    assert {'dust_pre.in', 'dust.in', 'dust_post.in', 'References.in', 'blade.in', 'nova_polar.c81', 'nova_case.json'} <= names
    assert 'blade_inverted.in' not in names
    blade = (tmp_path / 'blade.in').read_text()
    chords, twists, elements = blade_sections(blade)
    assert len(chords) == 9 and chords[0] == pytest.approx(0.527)
    # the pitch at 75 % R is the closed-form collective; the twist of the stations rides on it
    r = np.linspace(0.13 * R, R, 9)
    assert np.interp(0.75 * R, r, twists) == pytest.approx(closed['collective_hover_deg'], abs=1e-4)
    assert twists[0] - twists[-1] == pytest.approx(18 * (1 - 0.13), rel=1e-4)
    assert sum(elements) >= 16 and 'type_span = cosineOB' in blade and blade.count('dihed = ') == 8
    assert f'dihed = {closed["coning_deg"]:.6f}' in blade
    refs = (tmp_path / 'References.in').read_text()
    omega = RPM * math.pi / 30
    assert f'rot_rate = {omega:.8f}' in refs and 'rot_axis = (/0.0, 0.0, 1.0/)' in refs and 'n_blades = 4' in refs
    dust = (tmp_path / 'dust.in').read_text()
    assert f'u_ref = {omega * R:.6f}' in dust and 'rho_inf = 1.225000' in dust and 'HCAS = T' in dust
    v_ideal = math.sqrt(closed['thrust_per_rotor_n'] / (2 * 1.225 * math.pi * R**2))
    assert f'HCAS_velocity = (/ 0.0, 0.0, {-v_ideal:.6f} /)' in dust
    assert float(re.search(r'^dt = ([\d.e-]+)', dust, re.M)[1]) == pytest.approx(2 * math.pi / omega / 36, rel=1e-6)
    # the octree covers the particle box
    lo = [float(x) for x in re.search(r'particles_box_min = \(/ (.+) /\)', dust)[1].split(',')]
    hi = [float(x) for x in re.search(r'particles_box_max = \(/ (.+) /\)', dust)[1].split(',')]
    n_box = [int(x) for x in re.search(r'n_box = \(/ (.+) /\)', dust)[1].split(',')]
    box = float(re.search(r'box_length = ([\d.]+)', dust)[1])
    assert all(lo[i] + n_box[i] * box >= hi[i] - 1e-6 for i in range(3)) and lo[2] == pytest.approx(-4 * R, rel=1e-4)
    post = (tmp_path / 'dust_post.in').read_text()
    assert f'end_res = {info["outputs"]}' in post and 'component = Rotor1' in post and 'reference_tag = Hub1' in post
    assert info['rotors'] == [{'index': 1, 'centre_m': [0.0, 0.0, 0.0], 'sign': 1, 'loads_file': 'Postpro/nova_loads_rotor1.dat'}]
    # profile power of the closed form: ½ ρ N Ω³ c_d0 ∫ c r³ dr
    rs = np.linspace(0.13 * R, R, 20)
    assert info['profile_power_per_rotor_w'] == pytest.approx(0.5 * 1.225 * 4 * omega**3 * 0.011 * np.trapezoid(0.527 * rs**3, rs))


def test_pairs_turn_the_counter_rotating_rotor_upside_down(tmp_path):
    coax = dust_rotorcraft.write(tmp_path / 'c', reference_rotor(), {**HEAD, 'coaxial': {'spacing_m': 1.6}}, MASS_KG, 'coaxial')
    assert [r['centre_m'] for r in coax['rotors']] == [[0.0, 0.0, 0.8], [0.0, 0.0, -0.8]]
    assert [r['sign'] for r in coax['rotors']] == [1, -1]
    refs = (tmp_path / 'c' / 'References.in').read_text()
    # both spin about their own +z; the lower rotor's frame is half a turn about x (upside down), its blade pitched and
    # coned the other way: the reflection of the upper blade through the disk plane
    assert refs.count('multiplicity = {') == 2 and refs.count('rot_axis = (/0.0, 0.0, 1.0/)') == 2
    assert refs.count('orientation = (/1.0,0.0,0.0, 0.0,-1.0,0.0, 0.0,0.0,-1.0/)') == 1
    assert refs.index('reference_tag = Rotor2') < refs.index('0.0,-1.0,0.0')
    pre = (tmp_path / 'c' / 'dust_pre.in').read_text()
    assert 'comp_name = Rotor2\ngeo_file = blade_inverted.in\nref_tag = Rotor2' in pre
    upper = (tmp_path / 'c' / 'blade.in').read_text()
    inverted = (tmp_path / 'c' / 'blade_inverted.in').read_text()
    (c1, t1, n1), (c2, t2, n2) = blade_sections(upper), blade_sections(inverted)
    assert c1 == c2 and n1 == n2 and t2 == pytest.approx([-t for t in t1], abs=1e-6)
    assert inverted.count(f'dihed = -{coax["coning_deg"]:.6f}') == upper.count(f'dihed = {coax["coning_deg"]:.6f}') == 8
    assert (tmp_path / 'c' / 'dust_post.in').read_text().count('type = integral_loads') == 2
    tandem = dust_rotorcraft.write(tmp_path / 't', reference_rotor(), {**HEAD, 'tandem': {'separation_m': 14.0}}, MASS_KG, 'tandem')
    assert [r['centre_m'][0] for r in tandem['rotors']] == [-7.0, 7.0]
    # the overlapping disks are not coplanar: the rear rotor 0.2 R higher, so the blades do not cross
    assert [r['centre_m'][2] for r in tandem['rotors']] == pytest.approx([0.0, 0.2 * R])
    assert tandem['tandem_gap_m'] == pytest.approx(0.2 * R)
    flat = dust_rotorcraft.write(tmp_path / 'f', reference_rotor(), HEAD, MASS_KG, 'tandem', tandem_gap_radii=0.0)
    assert flat['rotors'][1]['centre_m'][2] == 0.0
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.write(tmp_path / 'g', reference_rotor(), HEAD, MASS_KG, 'tandem', tandem_gap_radii=3.0)
    dust = (tmp_path / 't' / 'dust.in').read_text()
    assert float(re.search(r'particles_box_min = \(/ ([-\d.]+),', dust)[1]) == pytest.approx(-7.0 - 1.5 * R, rel=1e-4)
    # the isolated reference: one rotor of the pair, alone, at the pair's collective
    alone = dust_rotorcraft.write(tmp_path / 'i', reference_rotor(), {**HEAD, 'coaxial': {'spacing_m': 1.6}}, MASS_KG, 'coaxial', isolated=True)
    assert len(alone['rotors']) == 1 and alone['collective_deg'] == coax['collective_deg']
    assert not (tmp_path / 'i' / 'blade_inverted.in').exists()


def test_polar_is_the_closed_form_polar():
    polar = dust_rotorcraft.linear_polar(5.73, 0.011)
    alpha = np.array([-180.0, -30.0, -5.0, 0.0, 5.0, 12.0, 20.0, 90.0])
    cl, cd = polar(alpha)
    assert cl[4] == pytest.approx(5.73 * math.radians(5)) and cl[3] == 0 and cd[3] == pytest.approx(0.011)
    # the same table as the MBDyn case where both tabulate (the stall blend included)
    text = mbdyn_case.c81(5.73, 0.011)
    header, *rows = text.splitlines()
    n = int(header.split(';')[1].split()[1])
    mb = {float(r.split()[0]): (float(r.split()[1]),) for r in rows[1:1 + n]}
    for a in (-20.0, -10.0, 5.0, 12.0, 20.0, 45.0, 150.0):
        assert polar(np.array([a]))[0][0] == pytest.approx(mb[a][0], abs=1e-5)
    table = dust_case.c81('nova_linear', polar, reynolds=1e6)
    assert table.splitlines()[5].startswith('nova_linear') and table.splitlines()[5].endswith('029102910291')


def test_invalid_cases(tmp_path):
    for kw in (dict(steps_per_revolution=6), dict(revolutions=2), dict(average_revolutions=12), dict(span_elements=2),
               dict(wake_depth_radii=0.5), dict(collective_deg=40.0)):
        with pytest.raises(dust_rotorcraft.DustRotorcraftError):
            dust_rotorcraft.write(tmp_path, reference_rotor(), HEAD, MASS_KG, **kw)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.write(tmp_path, reference_rotor(), HEAD, MASS_KG, 'quad')
    with pytest.raises(dust_rotor.DustRunError):
        dust_rotor.options({'revolutions': 2.5})
    with pytest.raises(dust_rotor.DustRunError, match='tandem_gap'):
        dust_rotor.options({'tandem_gap_radii': -0.1})
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='hover'):
        mbdyn_rotor.options({'wake': 'dust', 'case': 'cyclic'})
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='wake'):
        mbdyn_rotor.options({'wake': 'vortex ring'})


# ---------------------------------------------------------------- loads (fixtures from real runs)
def fixture_case(tmp_path, isolated=False):
    return dust_rotorcraft.write(tmp_path, FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', isolated=isolated, **FIXTURE_OPTIONS)


def fixture_texts(name):
    return {f'Postpro/{p.name}': p.read_text() for p in (FIXTURES / name).glob('*.dat')}


def test_loads_reader_and_coaxial_interference(tmp_path):
    info = fixture_case(tmp_path / 'pair')
    pair = dust_rotorcraft.results(fixture_texts('coaxial'), info)
    alone = dust_rotorcraft.results(fixture_texts('isolated'), fixture_case(tmp_path / 'alone', isolated=True))
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial')['values']
    upper, lower = pair['rotors']
    # both rotors lift and turn against their aerodynamic torque; the lower one works in the upper one's slipstream
    assert upper['thrust_n'] > 0 and lower['thrust_n'] > 0 and upper['torque_nm'] > 0 and lower['torque_nm'] > 0
    # at the closed-form collective (its inflow has no interference) the upper rotor gives about the closed-form thrust
    # and the lower one much less: 23.0 N and 9.3 N against 24.5 N each
    assert lower['thrust_n'] < 0.6 * upper['thrust_n']
    assert upper['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.1)
    assert alone['rotors'][0]['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.05)
    assert upper['samples'] >= 24 and alone['rotors'][0]['samples'] >= 24     # two revolutions of 12 outputs
    window = pair['window_s']
    assert window[1] - window[0] == pytest.approx(2 * 2 * math.pi / (1350 * math.pi / 30))
    # induced power above the ideal; the pair's factor above the rotor alone's
    assert 1.0 < alone['induced_power_factor'] < 1.6
    k_int = pair['induced_power_factor'] / alone['induced_power_factor']
    assert 1.05 < k_int < 1.6
    assert upper['power_w'] == pytest.approx(upper['torque_nm'] * 1350 * math.pi / 30)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError, match='missing'):
        dust_rotorcraft.results({}, info)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.results({k: '# header only\n' for k in fixture_texts('coaxial')}, info)


# ---------------------------------------------------------------- adapter, runner, block (stand-in executables)
def stand_ins(directory):
    """Fake dust_pre / dust / dust_post: the post-processor copies the fixture loads of the pair (two rotor frames) or of
    the rotor alone."""
    bin_dir = Path(directory) / 'bin'
    bin_dir.mkdir(parents=True, exist_ok=True)
    scripts = {
        'dust_pre': "assert open('dust_pre.in').read().startswith('comp_name'); open('geo_input.h5', 'w').write('x')",
        'dust': "import os; assert os.path.exists('geo_input.h5') and os.path.exists('nova_polar.c81')",
        'dust_post': textwrap.dedent(f'''\
            import shutil
            from pathlib import Path
            name = 'coaxial' if 'Rotor2' in Path('References.in').read_text() else 'isolated'
            for f in Path({str(FIXTURES)!r}, name).glob('*.dat'):
                shutil.copy(f, Path('Postpro') / f.name)'''),
    }
    for name, body in scripts.items():
        path = bin_dir / name
        path.write_text(f'#!{sys.executable}\n{body}\n')
        path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return bin_dir / 'dust'


def test_adapter_collects_every_rotor(tmp_path):
    exe = stand_ins(tmp_path)
    source = tmp_path / 'case'
    info = fixture_case(source)
    adapter = DustAdapter()
    with pytest.raises(AdapterError):
        adapter.validate({'case_directory': str(source), 'loads_files': ['../x.dat']}, AdapterConfiguration(exe))
    output = execute_adapter(adapter, AdapterConfiguration(exe), {'case_directory': str(source),
                                                                  'loads_files': dust_rotorcraft.loads_files(info)}, tmp_path / 'runs')
    assert [Path(s['command'][0]).name for s in output['provenance']['stages']] == ['dust_pre', 'dust', 'dust_post']
    assert set(output['data']['loads_texts']) == {'Postpro/nova_loads_rotor1.dat', 'Postpro/nova_loads_rotor2.dat'}
    assert output['data']['loads_text'] == output['data']['loads_texts']['Postpro/nova_loads_rotor1.dat']


@pytest.fixture
def integration_db(tmp_path):
    with patch.object(database, 'DB_PATH', tmp_path / 'nova.db'):
        database.init_database()
        library.initialize()
        yield tmp_path


def configure(path):
    library.save('integration', {'schema_version': 1, 'adapter_id': 'dust', 'executable': str(path), 'environment_kind': 'local_executable',
                                 'options': {}, 'probe': {'version': None}})


def test_runner_wake_option_compares_the_interference(integration_db):
    options = {'case': 'hover', 'wake': 'dust', **FIXTURE_OPTIONS}
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='No DUST integration'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225, options)
    configure(stand_ins(integration_db))
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225, options)
    assert out['solver'] == 'dust' and out['case'] == 'hover' and out['isolated'] is not None
    rows = {r['key']: r for r in out['comparison']}
    assert {'thrust_1_n', 'thrust_2_n', 'torque_1_nm', 'torque_2_nm', 'thrust_total_n', 'power_w', 'induced_power_factor',
            'isolated_induced_power_factor', 'interference_factor'} <= set(rows)
    assert rows['interference_factor']['closed_form'] == pytest.approx(1.2808)
    assert rows['induced_power_factor']['closed_form'] == pytest.approx(1.15 * 1.2808)
    assert rows['interference_factor']['value'] == pytest.approx(out['dust']['induced_power_factor'] / out['isolated']['induced_power_factor'])
    assert rows['thrust_1_n']['label'] == 'Thrust, upper rotor' and rows['thrust_2_n']['label'] == 'Thrust, lower rotor'
    assert any('lower rotor carries' in n for n in out['notes'])
    json.dumps(out)
    # without the isolated run: no interference row
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225, {**options, 'isolated_reference': False})
    assert out['isolated'] is None and 'interference_factor' not in {r['key'] for r in out['comparison']}
    # the block passes the wake option through and reports the DUST values
    seen = {}

    def fake_run(blade, head, mass, layout, density, run_options, cancelled=None):
        seen.update(run_options)
        return out
    with patch.object(mbdyn_rotor, 'run', fake_run), patch.object(rotorcraft, 'blade', lambda spec: (FIXTURE_ROTOR, 1.225)):
        block = rotorcraft.mbdyn_rotor({'config': {**options, 'isolated_reference': False, 'head': FIXTURE_HEAD}},
                                       {'vehicle': {'configuration': 'coaxial', 'mass_kg': FIXTURE_MASS}, 'spec': {}})
    assert seen['wake'] == 'dust' and seen['isolated_reference'] is False and seen['span_elements'] == 10
    assert block['values']['dust_thrust_total_n'] == out['dust']['thrust_total_n']
    assert block['table']['rows'] == out['comparison']


def test_failed_dust_run_reports_the_error(integration_db):
    bin_dir = integration_db / 'bin'
    bin_dir.mkdir()
    for name, body in (('dust_pre', "open('geo_input.h5', 'w').write('x')"),
                       ('dust', "print('ERROR in \"initialize\", in module \"mod_x\"!'); print('  Something is wrong.')"),
                       ('dust_post', 'pass')):
        path = bin_dir / name
        path.write_text(f'#!{sys.executable}\n{body}\n')
        path.chmod(path.stat().st_mode | stat.S_IEXEC)
    configure(bin_dir / 'dust')
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='Something is wrong'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'single', 1.225, {'wake': 'dust', **FIXTURE_OPTIONS})


def test_interference_factor_of_the_layouts():
    assert dust_rotor.interference_factor('single', {}, 1.0) == 1.0
    assert dust_rotor.interference_factor('coaxial', {}, 1.0) == helicopter.COAXIAL_INTERFERENCE
    A = math.pi
    assert dust_rotor.interference_factor('tandem', {'tandem': {'separation_m': 1.7}}, 1.0) == pytest.approx(
        math.sqrt(2 * A / (2 * A - helicopter._lens(1.0, 1.7))))
    assert dust_rotor.interference_factor('tandem', {'tandem': {'separation_m': 2.5}}, 1.0) == 1.0


# ---------------------------------------------------------------- the real program
def run_real(tmp_path, layout, head, mass, isolated=False, **kw):
    exe = Path(os.environ['NOVA_DUST'])
    source = tmp_path / ('alone' if isolated else layout)
    info = dust_rotorcraft.write(source, FIXTURE_ROTOR, head, mass, layout, isolated=isolated, **{**FIXTURE_OPTIONS, **kw})
    output = execute_adapter(DustAdapter(), AdapterConfiguration(exe), {'case_directory': str(source),
                             'loads_files': dust_rotorcraft.loads_files(info), 'timeout_seconds': 3600.0}, tmp_path / 'runs')
    return dust_rotorcraft.results(output['data']['loads_texts'], info)


@pytest.mark.skipif(not os.environ.get('NOVA_DUST'), reason='set NOVA_DUST to the dust executable (dust_pre, dust_post next to it)')
def test_real_dust_single_rotor_near_the_closed_form(tmp_path):
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS)['values']
    out = run_real(tmp_path, 'single', FIXTURE_HEAD, FIXTURE_MASS)
    rotor = out['rotors'][0]
    assert rotor['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.15)
    assert 1.0 < out['induced_power_factor'] < 1.5


@pytest.mark.skipif(not os.environ.get('NOVA_DUST'), reason='set NOVA_DUST to the dust executable (dust_pre, dust_post next to it)')
def test_real_dust_counter_rotating_rotor_is_the_same_rotor(tmp_path):
    """The upside-down frame of the counter-rotating rotor gives the loads of the ordinary rotor (45.51 N and 2.769 N·m
    both ways on the qualification build, equal to 1e-8)."""
    short = dict(revolutions=5, average_revolutions=1)
    ordinary = run_real(tmp_path / 'a', 'single', FIXTURE_HEAD, FIXTURE_MASS, **short)['rotors'][0]
    with patch.object(dust_rotorcraft, 'rotor_centres', lambda *a: [(np.zeros(3), -1)]):
        inverted = run_real(tmp_path / 'b', 'single', FIXTURE_HEAD, FIXTURE_MASS, **short)['rotors'][0]
    assert inverted['sign'] == -1
    assert inverted['thrust_n'] == pytest.approx(ordinary['thrust_n'], rel=1e-4)
    assert inverted['torque_nm'] == pytest.approx(ordinary['torque_nm'], rel=1e-4) and inverted['torque_nm'] > 0


@pytest.mark.skipif(not os.environ.get('NOVA_DUST'), reason='set NOVA_DUST to the dust executable (dust_pre, dust_post next to it)')
def test_real_dust_coaxial_interference(tmp_path):
    pair = run_real(tmp_path, 'coaxial', FIXTURE_HEAD, FIXTURE_MASS)
    alone = run_real(tmp_path, 'coaxial', FIXTURE_HEAD, FIXTURE_MASS, isolated=True)
    upper, lower = pair['rotors']
    assert lower['thrust_n'] < upper['thrust_n'] and upper['torque_nm'] > 0 and lower['torque_nm'] > 0
    assert 1.05 < pair['induced_power_factor'] / alone['induced_power_factor'] < 1.6
