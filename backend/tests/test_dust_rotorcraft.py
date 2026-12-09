"""DUST free wake of the helicopter rotor head: case writing (hinge motions, forward flight, continued runs), the flap
balance and the collective trim, load reading on fixtures from real runs, the adapter and the runner with stand-in
executables, and (with NOVA_DUST pointing to the dust executable, dust_pre and dust_post next to it) real runs compared
with the closed form.

The fixtures in tests/fixtures/dust were written by DUST 0.8.2-b (commit b9e18655) for FIXTURE_ROTOR / FIXTURE_HEAD with
FIXTURE_OPTIONS: the coaxial pair in hover at the closed-form collective (``coaxial``), one of its rotors alone
(``isolated``) and the single rotor at FIXTURE_SPEED with the closed-form trim collective and blow-back, cyclic zero
(``forward``); the integral loads of every rotor and the hinge moment of its blade 1, cut to the first seven columns
(t, F, M) and rounded to 8 significant digits.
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
FIXTURE_SPEED = 20.0       # m/s, μ 0.20
HEAD = {'rpm': RPM, 'flap_hinge_offset_pct': FLAP_HINGE_PCT, 'blade_mass_kg': BLADE_KG}


def blade_sections(text):
    """(chord, twist, nelem_span) per section/region of a parametric blade file."""
    chords = [float(x) for x in re.findall(r'^chord = ([-\d.e]+)$', text, re.M)]
    twists = [float(x) for x in re.findall(r'^twist = ([-\d.e]+)$', text, re.M)]
    return chords, twists, [int(x) for x in re.findall(r'^nelem_span = (\d+)$', text, re.M)]


def hinge_motions(refs):
    """[(hinge type, offset, collective, amplitude, phase)] of the rotor hinge degrees of freedom, in file order."""
    out = []
    for block in re.findall(r'dof = \{(.*?)\}', refs, re.S):
        get = lambda key: re.search(rf'{key} = (.+)', block)[1].strip()     # noqa: E731
        offset = [float(x) for x in get('hinge_offset').strip('(/)').split(',')]
        out.append((get('hinge_type'), offset, float(get('collective')), float(get('cyclic_ampl')), float(get('cyclic_phas'))))
    return out


def motion(collective, amplitude, phase, psi):
    """DUST's prescribed hinge angle at azimuth ψ (degrees)."""
    return collective + amplitude * np.cos(np.radians(psi - phase))


# ---------------------------------------------------------------- case writing
def test_single_rotor_case(tmp_path):
    info = dust_rotorcraft.write(tmp_path, reference_rotor(), HEAD, MASS_KG, 'single')
    closed = helicopter.analyse(reference_rotor(), HEAD, MASS_KG)
    v = closed['values']
    names = {p.name for p in tmp_path.iterdir()}
    assert {'dust_pre.in', 'dust.in', 'dust_post.in', 'References.in', 'blade.in', 'nova_polar.c81', 'nova_case.json'} <= names
    assert 'blade_inverted.in' not in names
    blade = (tmp_path / 'blade.in').read_text()
    chords, twists, elements = blade_sections(blade)
    assert len(chords) == 9 and chords[0] == pytest.approx(0.527)
    # the blade carries its built-in twist about 0.75 R; collective and coning are hinge motions
    r = np.linspace(0.13 * R, R, 9)
    assert np.interp(0.75 * R, r, twists) == pytest.approx(0.0, abs=1e-4)
    assert twists[0] - twists[-1] == pytest.approx(18 * (1 - 0.13), rel=1e-4)
    assert sum(elements) >= 16 and 'type_span = cosineOB' in blade and blade.count('dihed = 0.0') == 8
    hinge = closed['geometry']['flap_hinge_m']
    assert hinge == pytest.approx(FLAP_HINGE_PCT / 100 * R)
    assert f'starting_point = (/0.0, {0.13 * R - hinge:.6f}, 0.0/)' in blade
    refs = (tmp_path / 'References.in').read_text()
    omega = RPM * math.pi / 30
    assert f'rot_rate = {omega:.8f}' in refs and 'rot_axis = (/0.0, 0.0, 1.0/)' in refs and 'n_blades = 4' in refs and 'n_dofs = 2' in refs
    (flap, *_), (pitch, *_) = hinge_motions(refs)
    assert flap == 'Flap' and pitch == 'Pitch'
    flap, pitch = hinge_motions(refs)
    assert flap[1] == pytest.approx([0.0, hinge, 0.0], abs=1e-6) and pitch[1] == [0.0, 0.0, 0.0]
    # hover: the closed-form coning on the flap hinge and the closed-form collective on the pitch bearing, no cyclic
    assert flap[2] == pytest.approx(v['coning_deg'], abs=1e-6) and flap[3] == 0.0
    assert pitch[2] == pytest.approx(v['collective_hover_deg'], abs=1e-6) and pitch[3] == 0.0
    dust = (tmp_path / 'dust.in').read_text()
    assert f'u_ref = {omega * R:.6f}' in dust and 'rho_inf = 1.225000' in dust and 'HCAS = T' in dust
    assert 'u_inf = (/ 0.000000, 0.000000, -0.000000 /)' in dust and 'restart_from_file' not in dust
    v_ideal = math.sqrt(v['thrust_per_rotor_n'] / (2 * 1.225 * math.pi * R**2))
    assert f'HCAS_velocity = (/ 0.0, 0.0, {-v_ideal:.6f} /)' in dust
    assert float(re.search(r'^dt = ([\d.e-]+)', dust, re.M)[1]) == pytest.approx(2 * math.pi / omega / 36, rel=1e-6)
    # the octree covers the particle box
    lo = [float(x) for x in re.search(r'particles_box_min = \(/ (.+) /\)', dust)[1].split(',')]
    hi = [float(x) for x in re.search(r'particles_box_max = \(/ (.+) /\)', dust)[1].split(',')]
    n_box = [int(x) for x in re.search(r'n_box = \(/ (.+) /\)', dust)[1].split(',')]
    box = float(re.search(r'box_length = ([\d.]+)', dust)[1])
    assert all(lo[i] + n_box[i] * box >= hi[i] - 1e-6 for i in range(3)) and lo[2] == pytest.approx(-4 * R, rel=1e-4)
    assert hi[0] == pytest.approx(1.5 * R, rel=1e-4)
    post = (tmp_path / 'dust_post.in').read_text()
    assert f'end_res = {info["outputs"]}' in post and 'component = Rotor1\n' in post and 'reference_tag = Hub1' in post
    # blade 1 alone in its flap-hinge frame
    assert 'component = Rotor1__01\nreference_tag = Rotor1_Body01_Mov01' in post
    assert [(x['index'], x['sign'], x['loads_file'], x['flap_file']) for x in info['rotors']] == [
        (1, 1, 'Postpro/nova_loads_rotor1.dat', 'Postpro/nova_flap_rotor1.dat')]
    assert dust_rotorcraft.loads_files(info) == ['Postpro/nova_loads_rotor1.dat', 'Postpro/nova_flap_rotor1.dat']
    # profile power of the closed form: ½ ρ N Ω³ c_d0 ∫ c r³ dr
    rs = np.linspace(0.13 * R, R, 20)
    assert info['profile_power_per_rotor_w'] == pytest.approx(0.5 * 1.225 * 4 * omega**3 * 0.011 * np.trapezoid(0.527 * rs**3, rs))


def test_forward_flight_motions_and_free_stream(tmp_path):
    head = {**HEAD, 'delta3_deg': 20.0, 'precone_deg': 1.0}
    info = dust_rotorcraft.write(tmp_path, reference_rotor(), head, MASS_KG, 'single', collective_deg=9.0, cyclic_deg=(1.0, -5.0),
                                 flapping_deg=(3.0, -2.0, 0.5), speed_m_s=40.0, shaft_tilt_deg=4.0, wake_length_radii=2.5)
    flap, pitch = hinge_motions((tmp_path / 'References.in').read_text())
    psi = np.arange(0.0, 360.0, 15.0)
    beta = 3.0 - 2.0 * np.cos(np.radians(psi)) + 0.5 * np.sin(np.radians(psi))
    assert motion(*flap[2:], psi) == pytest.approx(beta, abs=1e-5)
    # the pitch bearing: control collective and cyclic less tan δ₃ (β − β_p)
    theta = 9.0 + np.cos(np.radians(psi)) - 5.0 * np.sin(np.radians(psi)) - math.tan(math.radians(20.0)) * (beta - 1.0)
    assert motion(*pitch[2:], psi) == pytest.approx(theta, abs=1e-5)
    assert info['rotors'][0]['pitch_deg'] == pytest.approx(list(dust_rotorcraft.pitch_harmonics(9.0, (1.0, -5.0), (3.0, -2.0, 0.5), 20.0, 1.0)))
    dust = (tmp_path / 'dust.in').read_text()
    # the free stream along +x (the rotor flies towards −x), through the forward-tilted disk from above; no HCAS
    a = math.radians(4.0)
    assert f'u_inf = (/ {40 * math.cos(a):.6f}, 0.000000, {-40 * math.sin(a):.6f} /)' in dust and 'HCAS' not in dust
    hi = [float(x) for x in re.search(r'particles_box_max = \(/ (.+) /\)', dust)[1].split(',')]
    assert hi[0] == pytest.approx(3.5 * R, rel=1e-4)
    assert info['advance_ratio'] == pytest.approx(40.0 / (RPM * math.pi / 30 * R))
    # a teetering hub: the hinge at the centre
    teeter = dust_rotorcraft.write(tmp_path / 't', reference_rotor(2), {**HEAD, 'hub_type': 'teetering', 'precone_deg': 2.5}, MASS_KG)
    assert teeter['flap_hinge_m'] == 0.0 and teeter['coning_deg'] == pytest.approx(2.5)


def test_continuing_a_run(tmp_path):
    previous = tmp_path / 'previous' / 'Output'
    previous.mkdir(parents=True)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError, match='no result'):
        dust_rotorcraft.restart_files(previous.parent)
    for name in ('nova_geo.h5', 'nova_res_0001.h5', 'nova_res_0217.h5', 'nova_res_0099.h5'):
        (previous / name).write_text(name)
    geometry, result = dust_rotorcraft.restart_files(previous.parent)
    assert geometry.name == 'nova_geo.h5' and result.name == 'nova_res_0217.h5'
    info = dust_rotorcraft.write(tmp_path / 'next', reference_rotor(), HEAD, MASS_KG, revolutions=3, average_revolutions=1,
                                 restart=(geometry, result), particle_revolutions=12)
    first = dust_rotorcraft.write(tmp_path / 'first', reference_rotor(), HEAD, MASS_KG)
    case = tmp_path / 'next'
    # DUST takes the geometry from <name>_geo.h5 next to <name>_res_NNNN.h5; the time starts from zero again
    assert (case / 'restart_geo.h5').read_text() == 'nova_geo.h5' and (case / 'restart_res_0001.h5').read_text() == 'nova_res_0217.h5'
    dust = (case / 'dust.in').read_text()
    assert 'restart_from_file = T\nrestart_file = restart_res_0001.h5\nreset_time = T' in dust and 'HCAS' not in dust
    assert info['restart'] and info['particles_max'] == first['particles_max'] and {'restart_geo.h5', 'restart_res_0001.h5'} <= set(info['files'])
    # every other step written, the first (already solved) step not when continuing
    assert first['outputs'] == 12 * 18 + 1 and info['outputs'] == 3 * 18
    assert f'end_res = {info["outputs"]}' in (case / 'dust_post.in').read_text()
    # a quarter step short of the whole revolutions: DUST runs ceiling(tend / dt) steps
    tend, dt = (float(re.search(rf'^{k} = ([\d.e-]+)', dust, re.M)[1]) for k in ('tend', 'dt'))
    assert math.ceil(tend / dt) == 3 * 36 and info['final_time_s'] == pytest.approx(3 * 36 * dt)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.write(tmp_path / 'x', reference_rotor(), HEAD, MASS_KG, revolutions=2, average_revolutions=1)


def test_pairs_turn_the_counter_rotating_rotor_upside_down(tmp_path):
    coax = dust_rotorcraft.write(tmp_path / 'c', reference_rotor(), {**HEAD, 'coaxial': {'spacing_m': 1.6}}, MASS_KG, 'coaxial',
                                 collective_deg=[6.0, 7.0], flapping_deg=[(2.0, -1.0, 0.3), (2.5, -1.5, 0.2)], cyclic_deg=(0.5, -1.0))
    assert [r['centre_m'] for r in coax['rotors']] == [[0.0, 0.0, 0.8], [0.0, 0.0, -0.8]]
    assert [r['sign'] for r in coax['rotors']] == [1, -1]
    refs = (tmp_path / 'c' / 'References.in').read_text()
    # both spin about their own +z; the lower rotor's frame is half a turn about x (upside down), its blade twisted, pitched
    # and flapped the other way: the reflection of an ordinary rotor through the disk plane
    assert refs.count('multiplicity = {') == 2 and refs.count('rot_axis = (/0.0, 0.0, 1.0/)') == 2
    assert refs.count('orientation = (/1.0,0.0,0.0, 0.0,-1.0,0.0, 0.0,0.0,-1.0/)') == 1
    assert refs.index('reference_tag = Rotor2') < refs.index('0.0,-1.0,0.0')
    upper_flap, upper_pitch, lower_flap, lower_pitch = hinge_motions(refs)
    psi = np.arange(0.0, 360.0, 30.0)
    cos, sin = np.cos(np.radians(psi)), np.sin(np.radians(psi))
    assert motion(*upper_flap[2:], psi) == pytest.approx(2.0 - cos + 0.3 * sin, abs=1e-5)
    assert motion(*lower_flap[2:], psi) == pytest.approx(-(2.5 - 1.5 * cos + 0.2 * sin), abs=1e-5)
    assert motion(*upper_pitch[2:], psi) == pytest.approx(6.0 + 0.5 * cos - sin, abs=1e-5)
    assert motion(*lower_pitch[2:], psi) == pytest.approx(-(7.0 + 0.5 * cos - sin), abs=1e-5)
    pre = (tmp_path / 'c' / 'dust_pre.in').read_text()
    assert 'comp_name = Rotor2\ngeo_file = blade_inverted.in\nref_tag = Rotor2' in pre
    upper = (tmp_path / 'c' / 'blade.in').read_text()
    inverted = (tmp_path / 'c' / 'blade_inverted.in').read_text()
    (c1, t1, n1), (c2, t2, n2) = blade_sections(upper), blade_sections(inverted)
    assert c1 == c2 and n1 == n2 and t2 == pytest.approx([-t for t in t1], abs=1e-6)
    post = (tmp_path / 'c' / 'dust_post.in').read_text()
    assert post.count('type = integral_loads') == 4 and 'component = Rotor2__01\nreference_tag = Rotor2_Body01_Mov01' in post
    tandem = dust_rotorcraft.write(tmp_path / 't', reference_rotor(), {**HEAD, 'tandem': {'separation_m': 14.0}}, MASS_KG, 'tandem')
    assert [r['centre_m'][0] for r in tandem['rotors']] == [-7.0, 7.0]
    # the overlapping disks are not coplanar: the rear rotor 0.2 R higher, so the blades do not cross
    assert [r['centre_m'][2] for r in tandem['rotors']] == pytest.approx([0.0, 0.2 * R])
    assert tandem['tandem_gap_m'] == pytest.approx(0.2 * R)
    flat = dust_rotorcraft.write(tmp_path / 'f', reference_rotor(), HEAD, MASS_KG, 'tandem', tandem_gap_radii=0.0)
    assert flat['rotors'][1]['centre_m'][2] == 0.0
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.write(tmp_path / 'g', reference_rotor(), HEAD, MASS_KG, 'tandem', tandem_gap_radii=3.0)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError, match='per rotor'):
        dust_rotorcraft.write(tmp_path / 'g', reference_rotor(), HEAD, MASS_KG, 'tandem', collective_deg=[5.0, 6.0, 7.0])
    dust = (tmp_path / 't' / 'dust.in').read_text()
    assert float(re.search(r'particles_box_min = \(/ ([-\d.]+),', dust)[1]) == pytest.approx(-7.0 - 1.5 * R, rel=1e-4)
    # the isolated reference: one rotor of the pair, alone, at the pair's collective
    alone = dust_rotorcraft.write(tmp_path / 'i', reference_rotor(), {**HEAD, 'coaxial': {'spacing_m': 1.6}}, MASS_KG, 'coaxial', isolated=True)
    closed = helicopter.analyse(reference_rotor(), {**HEAD, 'coaxial': {'spacing_m': 1.6}}, MASS_KG, 'coaxial')['values']
    assert len(alone['rotors']) == 1 and alone['collective_deg'] == pytest.approx(closed['collective_hover_deg'])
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
               dict(wake_depth_radii=0.5), dict(wake_length_radii=30.0), dict(collective_deg=40.0), dict(speed_m_s=200.0),
               dict(shaft_tilt_deg=30.0), dict(cyclic_deg=(25.0, 0.0)), dict(flapping_deg=(0.0, 25.0, 0.0)), dict(flapping_deg=(1.0, 2.0))):
        with pytest.raises(dust_rotorcraft.DustRotorcraftError):
            dust_rotorcraft.write(tmp_path, reference_rotor(), HEAD, MASS_KG, **kw)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.write(tmp_path, reference_rotor(), HEAD, MASS_KG, 'quad')
    for bad in ({'revolutions': 2.5}, {'case': 'cyclic'}, {'cyclic_mode': 'free'}, {'coaxial_trim': 'speed'}, {'trim_runs': 1},
                {'trim_revolutions': 1}, {'flap_tolerance_deg': 0.0}, {'wake_length_radii': 0.5}, {'revolutions': 4, 'average_revolutions': 4}):
        with pytest.raises(dust_rotor.DustRunError):
            dust_rotor.options(bad)
    with pytest.raises(dust_rotor.DustRunError, match='tandem_gap'):
        dust_rotor.options({'tandem_gap_radii': -0.1})
    assert dust_rotor.options({})['revolutions'] == 12 and dust_rotor.options({'case': 'forward'})['revolutions'] == 8
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='hover and forward'):
        mbdyn_rotor.options({'wake': 'dust', 'case': 'cyclic'})
    assert mbdyn_rotor.options({'wake': 'dust', 'case': 'forward'})['case'] == 'forward'
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='wake'):
        mbdyn_rotor.options({'wake': 'vortex ring'})


# ---------------------------------------------------------------- trim: flapping balance and collectives
def test_harmonics_of_the_hinge_moment():
    omega = 27.0
    t = np.linspace(0, 2 * 2 * math.pi / omega, 73)[:-1]
    signal = 3.0 + 1.5 * np.cos(omega * t) - 0.7 * np.sin(omega * t) + 0.4 * np.cos(4 * omega * t)
    assert dust_rotorcraft.harmonics(t, signal, omega) == pytest.approx([3.0, 1.5, -0.7], abs=1e-9)


def test_flap_balance_converges_on_a_linear_blade():
    """A blade whose aerodynamic hinge moment is linear in the flapping (the hover flap equation with an advance-ratio
    forcing): the Newton steps reach the balance in one step, and its flapping is the closed-form response."""
    closed = helicopter.analyse(reference_rotor(), HEAD, MASS_KG)
    model = dust_rotor.flap_model(closed, HEAD)
    i2, g8 = model['i_omega2'], model['g8']
    forcing = np.array([i2 * model['nu2'] * math.radians(3.0), i2 * 0.02, -i2 * 0.005])

    def moment(beta_deg):
        b = np.radians(beta_deg)
        return forcing + i2 * np.array([0.0, -g8 * b[2], g8 * b[1]])
    beta = np.array([2.0, 0.0, 0.0])
    beta = beta + dust_rotor.flap_step(model, beta, moment(beta))
    k = i2 * np.diag([model['nu2'], model['nu2'] - 1, model['nu2'] - 1])
    assert moment(beta) - k @ np.radians(beta) == pytest.approx(np.zeros(3), abs=1e-6 * i2)
    assert dust_rotor.flap_step(model, beta, moment(beta)) == pytest.approx(np.zeros(3), abs=1e-9)
    assert beta[0] == pytest.approx(3.0)
    # the coning follows a collective step: γ/8 Δθ / ν²
    assert dust_rotor.flap_step(model, beta, moment(beta), math.radians(1.0))[0] == pytest.approx(g8 / model['nu2'], rel=1e-9)
    # a teetering rotor keeps its coning at the precone
    teeter_head = {**HEAD, 'hub_type': 'teetering', 'precone_deg': 2.5}
    teeter = dust_rotor.flap_model(helicopter.analyse(reference_rotor(2), teeter_head, MASS_KG), teeter_head)
    assert teeter['teetering'] and dust_rotor.flap_step(teeter, [2.5, 0, 0], [1e5, 0, 0], 0.1)[0] == 0.0


def linear_pair(trim, layout):
    """Thrust and torque of a stand-in pair, linear in the collectives with the lower (rear) rotor in the upper's wake."""
    def loads(theta):
        a, b = theta
        if layout == 'coaxial':
            thrusts = [trim.slope * (a - 0.02), 0.6 * trim.slope * (b - 0.03) - 0.2 * trim.slope * (a - 0.02)]
        else:
            thrusts = [trim.slope * (a - 0.02), 0.9 * trim.slope * (b - 0.025)]
        torques = [2000 + 0.5 * trim.torque_slope * t / trim.slope for t in thrusts]
        return thrusts, torques
    return loads


@pytest.mark.parametrize('layout, mode', [('coaxial', 'torque'), ('coaxial', 'thrust'), ('tandem', 'torque'), ('single', 'torque')])
def test_collective_trim_of_the_layouts(layout, mode):
    closed = helicopter.analyse(reference_rotor(), HEAD, MASS_KG, layout)
    v = closed['values']
    trim = dust_rotor.CollectiveTrim(layout, mode, v['collective_hover_deg'], v['thrust_per_rotor_n'], v, HEAD, 1.225, R, -5, 25)
    assert trim.slope == pytest.approx(mbdyn_rotor.thrust_slope(v, HEAD, 1.225, R))
    loads = linear_pair(trim, layout) if layout != 'single' else lambda th: ([0.8 * trim.slope * (th[0] - 0.02)], [2000.0])
    for runs in range(1, 8):
        thrusts, torques = loads(trim.theta)
        if trim.converged(thrusts, torques, 1.0):
            break
        moves = trim.step(thrusts, torques)
        assert all(abs(m) <= math.radians(4) + 1e-12 for m in moves)
    assert runs <= 5 and trim.converged(thrusts, torques, 1.0)
    if layout == 'tandem':
        assert thrusts == pytest.approx([v['thrust_per_rotor_n']] * 2, rel=0.01)
    elif layout == 'coaxial' and mode == 'torque':
        assert sum(thrusts) == pytest.approx(2 * v['thrust_per_rotor_n'], rel=0.01) and torques[0] == pytest.approx(torques[1], rel=0.01)
        assert trim.theta[1] > trim.theta[0]                   # the lower rotor pitched up to carry its share of the torque
    elif layout == 'coaxial':
        assert trim.theta[0] == trim.theta[1] and sum(thrusts) == pytest.approx(2 * v['thrust_per_rotor_n'], rel=0.01)


# ---------------------------------------------------------------- loads (fixtures from real runs)
def fixture_case(tmp_path, isolated=False):
    return dust_rotorcraft.write(tmp_path, FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', isolated=isolated, **FIXTURE_OPTIONS)


def forward_fixture_case(tmp_path):
    head = {**FIXTURE_HEAD, 'forward_speed_m_s': FIXTURE_SPEED}
    row = helicopter.trim_forward(FIXTURE_ROTOR, head, FIXTURE_MASS, 'single', 0.0, 1.225, [FIXTURE_SPEED])['rows'][-1]
    info = dust_rotorcraft.write(tmp_path, FIXTURE_ROTOR, head, FIXTURE_MASS, 'single', speed_m_s=FIXTURE_SPEED, collective_deg=row['collective_deg'],
                                 flapping_deg=(row['coning_deg'], -row['a1_deg'], -row['b1_deg']), **FIXTURE_OPTIONS)
    return info, row, head


def fixture_texts(name):
    return {f'Postpro/{p.name}': p.read_text() for p in (FIXTURES / name).glob('*.dat')}


def test_loads_reader_and_coaxial_interference(tmp_path):
    info = fixture_case(tmp_path / 'pair')
    pair = dust_rotorcraft.results(fixture_texts('coaxial'), info)
    alone = dust_rotorcraft.results(fixture_texts('isolated'), fixture_case(tmp_path / 'alone', isolated=True))
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial')
    v = closed['values']
    upper, lower = pair['rotors']
    # both rotors lift and turn against their aerodynamic torque; the lower one works in the upper one's slipstream
    assert upper['thrust_n'] > 0 and lower['thrust_n'] > 0 and upper['torque_nm'] > 0 and lower['torque_nm'] > 0
    # at the closed-form collective (its inflow has no interference) the upper rotor gives about the closed-form thrust
    # and the lower one much less
    assert lower['thrust_n'] < 0.6 * upper['thrust_n']
    assert upper['thrust_n'] == pytest.approx(v['thrust_per_rotor_n'], rel=0.1)
    assert alone['rotors'][0]['thrust_n'] == pytest.approx(v['thrust_per_rotor_n'], rel=0.1)
    assert upper['samples'] >= 24 and alone['rotors'][0]['samples'] >= 24     # two revolutions of 12 outputs
    window = pair['window_s']
    assert window[1] - window[0] == pytest.approx(2 * 2 * math.pi / (1350 * math.pi / 30))
    # induced power above the ideal; the pair's factor above the rotor alone's
    assert 1.0 < alone['induced_power_factor'] < 1.6
    k_int = pair['induced_power_factor'] / alone['induced_power_factor']
    assert 1.05 < k_int < 1.6
    assert upper['power_w'] == pytest.approx(upper['torque_nm'] * 1350 * math.pi / 30)
    # the hinge moment lifts every blade (the lower rotor's, upside down in its frame, too): the blade's thrust acts at
    # about two thirds of the radius (0.67 R alone; 0.77 R on the lower rotor, whose inner part works in the upper rotor's
    # contracted wake), and in hover there is no first harmonic
    hinge = closed['geometry']['flap_hinge_m']
    for rotor in (upper, lower, alone['rotors'][0]):
        m0, m1c, m1s = rotor['flap_moment_nm']
        assert 0.6 * FR < m0 / (rotor['thrust_n'] / 3) + hinge < 0.8 * FR
        assert abs(m1c) < 0.04 * m0 and abs(m1s) < 0.04 * m0
    with pytest.raises(dust_rotorcraft.DustRotorcraftError, match='missing'):
        dust_rotorcraft.results({}, info)
    with pytest.raises(dust_rotorcraft.DustRotorcraftError):
        dust_rotorcraft.results({k: '# header only\n' for k in fixture_texts('coaxial')}, info)


def test_forward_flight_loads_and_flapping_step(tmp_path):
    info, row, head = forward_fixture_case(tmp_path)
    out = dust_rotorcraft.results(fixture_texts('forward'), info)
    rotor = out['rotors'][0]
    # at the closed-form trim collective and blow-back the free wake gives 13 % more thrust (55.6 N against 49.0 N) and less
    # torque (1.67 N·m against 2.01 N·m: the closed form carries κ = 1.15 and the profile factor 1 + 4.65 μ²)
    assert rotor['thrust_n'] == pytest.approx(row['thrust_per_rotor_n'], rel=0.2)
    assert 0 < rotor['torque_nm'] < row['main_rotor_torque_nm']
    m0, m1c, m1s = rotor['flap_moment_nm']
    assert m0 > 0 and m1c < 0
    # the harmonic balance: more blow-back, and the lateral flapping of the free wake's longitudinal inflow gradient
    model = dust_rotor.flap_model(helicopter.analyse(FIXTURE_ROTOR, head, FIXTURE_MASS), head)
    step = dust_rotor.flap_step(model, rotor['flapping_deg'], rotor['flap_moment_nm'])
    assert step[2] < -0.3 and abs(step[1]) < 0.3 and abs(step[0]) < 0.3


# ---------------------------------------------------------------- adapter, runner, block (stand-in executables)
def stand_ins(directory):
    """Fake dust_pre / dust / dust_post: the solver leaves a geometry and a result file (what a trim step continues), the
    post-processor copies the fixture loads of the pair (two rotor frames), of the rotor in forward flight or of the rotor
    alone."""
    bin_dir = Path(directory) / 'bin'
    bin_dir.mkdir(parents=True, exist_ok=True)
    scripts = {
        'dust_pre': "assert open('dust_pre.in').read().startswith('comp_name'); open('geo_input.h5', 'w').write('x')",
        'dust': textwrap.dedent('''\
            import os
            assert os.path.exists('geo_input.h5') and os.path.exists('nova_polar.c81')
            if 'restart_from_file = T' in open('dust.in').read():
                assert os.path.exists('restart_geo.h5') and os.path.exists('restart_res_0001.h5')
            for name in ('nova_geo.h5', 'nova_res_0001.h5', 'nova_res_0002.h5'):
                open(os.path.join('Output', name), 'w').write(name)'''),
        'dust_post': textwrap.dedent(f'''\
            import re
            import shutil
            from pathlib import Path
            speed = float(re.search(r'u_inf = \\(/ ([-\\d.]+),', Path('dust.in').read_text())[1])
            name = 'coaxial' if 'Rotor2' in Path('References.in').read_text() else 'forward' if speed > 0 else 'isolated'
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
    assert set(output['data']['loads_texts']) == {'Postpro/nova_loads_rotor1.dat', 'Postpro/nova_loads_rotor2.dat',
                                                  'Postpro/nova_flap_rotor1.dat', 'Postpro/nova_flap_rotor2.dat'}
    assert output['data']['loads_text'] == output['data']['loads_texts']['Postpro/nova_loads_rotor1.dat']


@pytest.fixture
def integration_db(tmp_path):
    with patch.object(database, 'DB_PATH', tmp_path / 'nova.db'):
        database.init_database()
        library.initialize()
        yield tmp_path


def configure(path, version=None):
    library.save('integration', {'schema_version': 1, 'adapter_id': 'dust', 'executable': str(path), 'environment_kind': 'local_executable',
                                 'options': {}, 'probe': {'version': version}})


def test_runner_trims_and_compares_the_interference(integration_db):
    options = {'case': 'hover', 'wake': 'dust', **FIXTURE_OPTIONS, 'trim_runs': 3, 'trim_revolutions': 3}
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='No DUST integration'):
        mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225, options)
    configure(stand_ins(integration_db))
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225, options)
    assert out['solver'] == 'dust' and out['case'] == 'hover' and out['isolated'] is not None and out['forward'] is None
    # the stand-in returns the same loads whatever the collective: the trim steps on, continuing each run, and says so
    trim = out['trim']
    assert not trim['converged'] and len(trim['runs']) == 3 and trim['coaxial'] == 'torque'
    assert [r['continued'] for r in trim['runs']] == [False, True, True] and [r['revolutions'] for r in trim['runs']] == [8, 3, 3]
    first, second = trim['runs'][:2]
    # the lower rotor carries less thrust and torque at the same collective: the torque balance pitches it up more
    assert second['collective_deg'][1] - first['collective_deg'][1] > second['collective_deg'][0] - first['collective_deg'][0]
    assert all(abs(b - a) <= 4 + 1e-9 for a, b in zip(first['collective_deg'], second['collective_deg']))
    assert any('NOT within' in n for n in out['notes']) and any('torque balance did not converge' in n for n in out['notes'])
    runs = sorted(integration_db.glob('external-runs/*/dust-*'), key=lambda p: p.stat().st_mtime)
    assert len(runs) == 4                                       # three trim steps and the rotor alone
    assert (runs[1] / 'restart_res_0001.h5').read_text() == 'nova_res_0002.h5'
    assert not (runs[0] / 'Output').exists() and (runs[0] / 'Postpro').exists()
    rows = {r['key']: r for r in out['comparison']}
    assert {'collective_1_deg', 'collective_2_deg', 'thrust_1_n', 'thrust_2_n', 'torque_1_nm', 'torque_2_nm', 'coning_1_deg', 'coning_2_deg',
            'thrust_total_n', 'power_w', 'induced_power_factor', 'isolated_induced_power_factor', 'interference_factor'} <= set(rows)
    assert 'longitudinal_flapping_1_deg' not in rows
    assert rows['interference_factor']['closed_form'] == pytest.approx(1.2808)
    assert rows['induced_power_factor']['closed_form'] == pytest.approx(1.15 * 1.2808)
    assert rows['interference_factor']['value'] == pytest.approx(out['dust']['induced_power_factor'] / out['isolated']['induced_power_factor'])
    assert rows['thrust_1_n']['label'] == 'Thrust, upper rotor' and rows['thrust_2_n']['label'] == 'Thrust, lower rotor'
    assert rows['collective_1_deg']['value'] == trim['runs'][-1]['collective_deg'][0]
    assert any('lower rotor carries' in n for n in out['notes'])
    json.dumps(out)
    # not trimmed, without the isolated run: one run, no interference row
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225, {**options, 'isolated_reference': False, 'trim': False})
    assert out['isolated'] is None and out['trim'] is None and 'interference_factor' not in {r['key'] for r in out['comparison']}
    assert any(n.startswith('Not trimmed') for n in out['notes'])
    # the total-thrust trim of the pair keeps one collective
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225,
                          {**options, 'isolated_reference': False, 'coaxial_trim': 'thrust', 'trim_runs': 2})
    assert all(a == b for a, b in (r['collective_deg'] for r in out['trim']['runs'])) and out['trim']['coaxial'] == 'thrust'
    # the block passes the wake and trim options through and reports the DUST values
    seen = {}

    def fake_run(blade, head, mass, layout, density, run_options, cancelled=None):
        seen.update(run_options)
        return out
    with patch.object(mbdyn_rotor, 'run', fake_run), patch.object(rotorcraft, 'blade', lambda spec: (FIXTURE_ROTOR, 1.225)):
        block = rotorcraft.mbdyn_rotor({'config': {**options, 'isolated_reference': False, 'coaxial_trim': 'thrust', 'cyclic_mode': 'trim',
                                                   'head': FIXTURE_HEAD}},
                                       {'vehicle': {'configuration': 'coaxial', 'mass_kg': FIXTURE_MASS}, 'spec': {}})
    assert seen['wake'] == 'dust' and seen['isolated_reference'] is False and seen['span_elements'] == 10
    assert seen['coaxial_trim'] == 'thrust' and seen['cyclic_mode'] == 'trim' and seen['trim_revolutions'] == 3
    assert block['values']['dust_thrust_total_n'] == out['dust']['thrust_total_n']
    assert block['table']['rows'] == out['comparison']


def test_runner_forward_flight(integration_db):
    configure(stand_ins(integration_db))
    head = {**FIXTURE_HEAD, 'forward_speed_m_s': FIXTURE_SPEED}
    options = {'case': 'forward', 'wake': 'dust', **FIXTURE_OPTIONS, 'trim_runs': 2, 'trim_revolutions': 3}
    with pytest.raises(mbdyn_rotor.MBDynRunError, match='forward speed'):
        mbdyn_rotor.run(FIXTURE_ROTOR, {**head, 'forward_speed_m_s': 0.0}, FIXTURE_MASS, 'single', 1.225, options)
    out = mbdyn_rotor.run(FIXTURE_ROTOR, head, FIXTURE_MASS, 'single', 1.225, options)
    row = helicopter.trim_forward(FIXTURE_ROTOR, head, FIXTURE_MASS, 'single', 0.0, 1.225, [FIXTURE_SPEED])['rows'][-1]
    assert out['case'] == 'forward' and out['forward']['speed_m_s'] == FIXTURE_SPEED and out['isolated'] is None
    first, second = out['trim']['runs']
    # started from the closed-form trim collective and blow-back, cyclic held at zero
    assert first['collective_deg'] == [pytest.approx(row['collective_deg'])]
    assert first['flapping_deg'][0] == pytest.approx([row['coning_deg'], -row['a1_deg'], -row['b1_deg']])
    # the flapping steps by the harmonic balance (the coning also with the collective step)
    assert second['flapping_deg'][0][1:] == pytest.approx(list(np.array(first['flapping_deg'][0][1:]) + first['flap_step_deg'][0][1:]), abs=1e-6)
    rows = {r['key']: r for r in out['comparison']}
    assert rows['thrust_1_n']['closed_form'] == pytest.approx(row['thrust_per_rotor_n'])
    assert rows['power_w']['closed_form'] == pytest.approx(row['main_rotor_torque_nm'] * 1350 * math.pi / 30)
    assert rows['longitudinal_flapping_1_deg']['closed_form'] == pytest.approx(row['a1_deg'])
    assert rows['lateral_flapping_1_deg']['closed_form'] == pytest.approx(row['b1_deg'])
    assert rows['longitudinal_flapping_1_deg']['value'] == pytest.approx(-second['flapping_deg'][0][1])
    assert 'induced_power_factor' not in rows and 'figure_of_merit' not in rows
    assert any('cyclic held at zero' in n for n in out['notes'])
    # the closed-form trim cyclic: the tip-path plane square to the shaft is the reference
    out = mbdyn_rotor.run(FIXTURE_ROTOR, head, FIXTURE_MASS, 'single', 1.225, {**options, 'cyclic_mode': 'trim'})
    rows = {r['key']: r for r in out['comparison']}
    assert rows['longitudinal_flapping_1_deg']['closed_form'] == 0 and rows['lateral_flapping_1_deg']['closed_form'] == 0
    assert out['dust']['rotors'][0]['cyclic_deg'] == pytest.approx([row['cyclic_lat_deg'], -row['cyclic_long_deg']])
    assert out['trim']['runs'][0]['flapping_deg'][0][1:] == [0.0, 0.0]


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
REAL = pytest.mark.skipif(not os.environ.get('NOVA_DUST'), reason='set NOVA_DUST to the dust executable (dust_pre, dust_post next to it)')


def run_real(tmp_path, layout, head, mass, isolated=False, **kw):
    exe = Path(os.environ['NOVA_DUST'])
    source = tmp_path / ('alone' if isolated else layout)
    info = dust_rotorcraft.write(source, FIXTURE_ROTOR, head, mass, layout, isolated=isolated, **{**FIXTURE_OPTIONS, **kw})
    output = execute_adapter(DustAdapter(), AdapterConfiguration(exe), {'case_directory': str(source),
                             'loads_files': dust_rotorcraft.loads_files(info), 'timeout_seconds': 3600.0}, tmp_path / 'runs')
    return dust_rotorcraft.results(output['data']['loads_texts'], info)


@REAL
def test_real_dust_single_rotor_near_the_closed_form(tmp_path):
    closed = helicopter.analyse(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS)['values']
    out = run_real(tmp_path, 'single', FIXTURE_HEAD, FIXTURE_MASS)
    rotor = out['rotors'][0]
    assert rotor['thrust_n'] == pytest.approx(closed['thrust_per_rotor_n'], rel=0.15)
    assert 1.0 < out['induced_power_factor'] < 1.5


@REAL
def test_real_dust_counter_rotating_rotor_is_the_same_rotor(tmp_path):
    """The upside-down frame of the counter-rotating rotor gives the loads and the hinge moment of the ordinary rotor, in
    forward flight with flapping and cyclic too. In forward flight the vortex-particle wake (fast multipole octree,
    particle box) is not exactly mirror-symmetric, so the two agree to about 4e-4 on the qualification build, not to
    round-off; a frame or sign error would show as a difference of order one."""
    short = dict(revolutions=5, average_revolutions=1, speed_m_s=FIXTURE_SPEED, flapping_deg=(1.0, -1.5, 0.5), cyclic_deg=(0.3, -1.0))
    ordinary = run_real(tmp_path / 'a', 'single', FIXTURE_HEAD, FIXTURE_MASS, **short)['rotors'][0]
    with patch.object(dust_rotorcraft, 'rotor_centres', lambda *a: [(np.zeros(3), -1)]):
        inverted = run_real(tmp_path / 'b', 'single', FIXTURE_HEAD, FIXTURE_MASS, **short)['rotors'][0]
    assert inverted['sign'] == -1
    assert inverted['thrust_n'] == pytest.approx(ordinary['thrust_n'], rel=2e-3)
    assert inverted['torque_nm'] == pytest.approx(ordinary['torque_nm'], rel=2e-3) and inverted['torque_nm'] > 0
    assert inverted['flap_moment_nm'] == pytest.approx(ordinary['flap_moment_nm'], rel=5e-3, abs=5e-3 * ordinary['flap_moment_nm'][0])


@REAL
def test_real_dust_coaxial_interference(tmp_path):
    pair = run_real(tmp_path, 'coaxial', FIXTURE_HEAD, FIXTURE_MASS)
    alone = run_real(tmp_path, 'coaxial', FIXTURE_HEAD, FIXTURE_MASS, isolated=True)
    upper, lower = pair['rotors']
    assert lower['thrust_n'] < upper['thrust_n'] and upper['torque_nm'] > 0 and lower['torque_nm'] > 0
    assert 1.05 < pair['induced_power_factor'] / alone['induced_power_factor'] < 1.6


@REAL
def test_real_dust_trimmed_forward_flight(integration_db):
    """The trim of the small rotor at μ 0.2, cyclic held at zero: thrust to the weight within 1 %, the blow-back near the
    closed form's."""
    configure(Path(os.environ['NOVA_DUST']), '0.8.2-b')
    head = {**FIXTURE_HEAD, 'forward_speed_m_s': FIXTURE_SPEED}
    out = mbdyn_rotor.run(FIXTURE_ROTOR, head, FIXTURE_MASS, 'single', 1.225,
                          {'case': 'forward', 'wake': 'dust', **FIXTURE_OPTIONS, 'revolutions': 6, 'trim_revolutions': 3})
    assert out['trim']['converged'] and abs(out['trim']['thrust_error_pct']) <= 1.0
    rows = {r['key']: r for r in out['comparison']}
    assert rows['longitudinal_flapping_1_deg']['value'] == pytest.approx(rows['longitudinal_flapping_1_deg']['closed_form'], rel=0.3)


@REAL
def test_real_dust_trimmed_coaxial_hover(integration_db):
    """The coaxial pair trimmed to the weight with its torques balanced: the lower rotor at the higher collective."""
    configure(Path(os.environ['NOVA_DUST']), '0.8.2-b')
    out = mbdyn_rotor.run(FIXTURE_ROTOR, FIXTURE_HEAD, FIXTURE_MASS, 'coaxial', 1.225,
                          {'case': 'hover', 'wake': 'dust', **FIXTURE_OPTIONS, 'trim_revolutions': 3, 'isolated_reference': False})
    trim = out['trim']
    assert trim['converged'] and abs(trim['thrust_error_pct']) <= 1.0 and abs(trim['torque_difference_pct']) <= 1.0
    assert trim['collective_deg'][1] > trim['collective_deg'][0]
