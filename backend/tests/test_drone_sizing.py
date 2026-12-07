"""Multirotor sizing: battery and cell-count trade study, operating environment and the mass and balance budget."""

import pytest

from nova.physics import drone, drone_sizing, rotors

SPEC = rotors.merged({'kind': 'propeller'})
MOTOR = drone.motor_record({'kv_rpm_per_v': 920.0, 'resistance_ohm': 0.08, 'no_load_current_a': 0.5, 'max_current_a': 40.0, 'mass_kg': 0.06})
PACK = {'cells': 4, 'capacity_mah': 5000.0, 'cell_resistance_ohm': 0.004, 'cell_voltage_v': 3.7, 'usable_fraction': 0.8, 'mass_kg': 0.5}
FRAME = {'configuration': 'quad_x', 'arm_length_m': 0.225, 'frame_mass_kg': 0.45, 'payload_kg': 0.2, 'propeller_mass_kg': 0.012,
         'drag_area_m2': 0.02, 'avionics_power_w': 5.0}


@pytest.fixture(scope='module')
def rotor():
    return drone.Rotor(SPEC)


@pytest.fixture(scope='module')
def reference():
    vehicle = drone.vehicle_record(FRAME, MOTOR, drone.battery_record(PACK))
    return vehicle, drone.performance(vehicle, SPEC, [0.0])


@pytest.fixture(scope='module')
def study():
    return drone_sizing.battery_trade(FRAME, MOTOR, PACK, SPEC, cells=[3, 4, 5], capacities_mah=[2500.0, 5000.0, 7500.0],
                                      max_discharge_c=25.0)


# ------------------------------------------------------------------ battery trade study

def test_hover_table_matches_the_rotor(rotor):
    table = drone_sizing.HoverTable(rotor, 20000.0)
    for thrust in (2.0, 3.5, 8.0):
        exact, tabled = rotor.for_thrust(thrust), table.for_thrust(thrust)
        assert tabled['rpm'] == pytest.approx(exact['rpm'], rel=2e-3)
        assert tabled['torque_nm'] == pytest.approx(exact['torque_nm'], rel=3e-3)
    with pytest.raises(drone.DroneError):
        table.operate(5000.0, V_t=3.0)


def test_current_design_point_matches_the_performance(study, reference):
    _, out = reference
    s = out['summary']
    design = study['design']
    assert design['cells'] == 4 and design['capacity_mah'] == 5000.0 and design['current']
    assert design['mass_kg'] == pytest.approx(s['mass_kg'])
    assert design['endurance_min'] == pytest.approx(s['hover_endurance_min'], rel=3e-3)
    assert design['hover_throttle'] == pytest.approx(s['hover_throttle'], rel=3e-3)
    assert design['thrust_to_weight'] == pytest.approx(s['thrust_to_weight'], rel=3e-3)
    assert design['full_throttle_current_a'] == pytest.approx(s['full_throttle_current_a'], rel=3e-3)


def test_pack_mass_follows_its_energy_and_pack_current_by_hand(study):
    specific = 4 * 3.7 * 5.0 / 0.5  # Wh/kg of the current pack: 148
    assert study['specific_energy_wh_kg'] == pytest.approx(specific)
    small = next(r for r in study['rows'] if r['cells'] == 3 and r['capacity_mah'] == 2500.0)
    assert small['battery_mass_kg'] == pytest.approx(3 * 3.7 * 2.5 / specific)  # 0.1875 kg
    rest = 0.45 + 0.2 + 4 * 0.06 + 4 * 0.012
    assert small['mass_kg'] == pytest.approx(rest + 3 * 3.7 * 2.5 / specific)
    # at full duty the pack current is the motors' current over the ESC efficiency, plus the avionics
    design = study['design']
    assert design['pack_current_a'] == pytest.approx(4 * design['full_throttle_current_a'] / 0.95 + 5.0 / (design['hover_power_w'] / design['hover_current_a']),
                                                     rel=1e-6)


def test_infeasible_points_are_flagged(study):
    by = {(r['cells'], r['capacity_mah']): r for r in study['rows']}
    for r in study['rows']:  # each limit flags exactly the points beyond it
        assert ('motor current' in r['reasons']) == (r['full_throttle_current_a'] > 40.0)
        assert ('pack current' in r['reasons']) == (r['pack_current_a'] > 25.0 * r['capacity_mah'] / 1000)
        assert ('thrust-to-weight' in r['reasons']) == (r['thrust_to_weight'] < 2.0)
        assert r['feasible'] == (not r['reasons'])
    # on 4S the motors draw about 40 A at full throttle: 167 A from the pack, more than 25 C × 5 Ah
    assert 'pack current' in by[(4, 5000.0)]['reasons'] and 'motor current' in by[(5, 5000.0)]['reasons']
    assert by[(5, 5000.0)]['full_throttle_current_a'] > by[(4, 5000.0)]['full_throttle_current_a']  # more volts, more current
    # 3S stays under the motor limit; the 2500 mAh pack cannot give 25 C × 2.5 A
    assert by[(3, 7500.0)]['feasible'] and 'pack current' in by[(3, 2500.0)]['reasons']
    best = study['best']
    assert best['feasible'] and best['endurance_min'] == max(r['endurance_min'] for r in study['rows'] if r['feasible'])
    assert any(n.startswith(f'Best feasible: {best["cells"]}S {best["capacity_mah"]:.0f} mAh') for n in study['notes'])
    assert any('current design (4S, 5000 mAh) is infeasible' in n for n in study['notes'])


def test_relaxed_limits_and_thrust_to_weight_minimum():
    motor = {**MOTOR, 'max_current_a': 200.0}
    out = drone_sizing.battery_trade(FRAME, motor, PACK, SPEC, cells=[4], capacities_mah=[2500.0, 10000.0], min_thrust_to_weight=6.0)
    by = {r['capacity_mah']: r for r in out['rows']}
    assert by[2500.0]['feasible'] and by[2500.0]['thrust_to_weight'] > 6
    assert by[10000.0]['reasons'] == ['thrust-to-weight'] and by[10000.0]['thrust_to_weight'] < 6
    assert by[10000.0]['endurance_min'] > by[2500.0]['endurance_min']  # the longest hover is too heavy to manoeuvre
    with pytest.raises(drone.DroneError, match='Cells'):
        drone_sizing.battery_trade(FRAME, MOTOR, PACK, SPEC, cells=[0, 4])


# ------------------------------------------------------------------ operating environment

def test_standard_atmosphere_against_the_icao_table():
    sea = drone_sizing.standard_atmosphere(0.0)
    assert sea['density_kg_m3'] == pytest.approx(1.2250, abs=1e-4) and sea['temperature_k'] == 288.15
    two = drone_sizing.standard_atmosphere(2000.0)  # ICAO table: 275.15 K, 79 495 Pa, 1.0066 kg/m³
    assert two['temperature_k'] == pytest.approx(275.15)
    assert two['pressure_pa'] == pytest.approx(79495.2, rel=1e-5)
    assert two['density_kg_m3'] == pytest.approx(1.00649, rel=1e-4)
    top = drone_sizing.standard_atmosphere(11000.0)  # tropopause: 216.65 K, 22 632 Pa, 0.36392 kg/m³
    assert top['pressure_pa'] == pytest.approx(22632.0, rel=1e-4) and top['density_kg_m3'] == pytest.approx(0.36392, rel=1e-4)
    hot = drone_sizing.standard_atmosphere(2000.0, 15.0)  # ISA+15: same pressure, ρ = p / (R T)
    assert hot['pressure_pa'] == two['pressure_pa']
    assert hot['density_kg_m3'] == pytest.approx(79495.2 / (287.05287 * 290.15), rel=1e-5)
    with pytest.raises(drone.DroneError, match='Altitude'):
        drone_sizing.standard_atmosphere(12000.0)


def test_air_overrides_keep_the_preset_at_sea_level():
    from nova.physics.fluids import PRESETS, fluid_from
    assert fluid_from({'preset': 'air', **drone_sizing.air_overrides(0.0, 0.0)}) == PRESETS['air']
    high = drone_sizing.air_overrides(3000.0, 0.0)
    assert high['density_kg_m3'] == pytest.approx(0.90912, rel=1e-4)  # ICAO table at 3000 m (geopotential)
    assert high['speed_of_sound_m_s'] == pytest.approx(340.3 * (268.65 / 288.15) ** 0.5)


def test_hover_against_altitude(reference):
    vehicle, out = reference
    rows = drone_sizing.hover_against_altitude(vehicle, SPEC, [0.0, 2000.0, 4000.0])
    assert rows[0]['endurance_min'] == pytest.approx(out['summary']['hover_endurance_min'], rel=1e-9)
    assert [r['density_kg_m3'] for r in rows] == pytest.approx([1.225, 1.225 * 1.00649 / 1.2250, 1.225 * 0.81913 / 1.2250], rel=1e-4)
    # thinner air: more power and less time; ideal induced power grows as 1/√ρ, the profile power falls with ρ
    powers = [r['electrical_power_w'] for r in rows]
    assert powers[0] < powers[1] < powers[2] < powers[0] * (1.225 / 0.81913) ** 0.5
    assert rows[2]['endurance_min'] < rows[0]['endurance_min']


def test_wind_holding_is_limited_by_the_tilt(reference, rotor):
    vehicle, out = reference
    wind = drone_sizing.wind_holding(vehicle, rotor, 30.0, 8.0, out['flight'])
    assert wind['limited_by'] == 'tilt' and wind['holds']
    # body drag alone would allow √(2 W tan 30° / (ρ C_D A)); the rotors' H-forces lower it
    body_only = (2 * vehicle['mass_kg'] * drone.G * math_tan30() / (1.225 * 0.02)) ** 0.5
    assert 0.6 * body_only < wind['max_wind_m_s'] < body_only
    at = drone._flight_point(vehicle, rotor, wind['max_wind_m_s'])
    assert 28.0 < at['tilt_deg'] <= 30.0
    holding = drone._flight_point(vehicle, rotor, 8.0)
    assert wind['holding_endurance_min'] == pytest.approx(holding['endurance_min'])
    assert wind['holding_tilt_deg'] == pytest.approx(holding['tilt_deg'])
    beyond = drone_sizing.wind_holding(vehicle, rotor, 30.0, wind['max_wind_m_s'] + 2.0, out['flight'])
    assert not beyond['holds'] and beyond['holding_endurance_min'] is None
    gentle = drone_sizing.wind_holding(vehicle, rotor, 10.0, 0.0, out['flight'])
    assert gentle['max_wind_m_s'] < wind['max_wind_m_s']


def math_tan30():
    return 3 ** -0.5


# ------------------------------------------------------------------ mass and balance

def balanced(offset, rotor, frame=None):
    vehicle = drone.vehicle_record({**FRAME, **(frame or {}), 'payload_offset_m': offset}, MOTOR, drone.battery_record(PACK))
    out = drone.performance(vehicle, SPEC, [0.0])
    return vehicle, out, drone_sizing.hover_balance(vehicle, rotor, out['flight'][0], out['full_throttle'], out['summary']['torque_per_thrust_m'])


def test_component_masses_and_centre_of_gravity():
    vehicle = drone.vehicle_record({**FRAME, 'esc_mass_kg': 0.015, 'avionics_mass_kg': 0.07, 'payload_offset_m': [0.05, -0.02]},
                                   MOTOR, drone.battery_record(PACK))
    masses = vehicle['mass_breakdown_kg']
    assert masses['escs'] == pytest.approx(0.06) and masses['avionics'] == pytest.approx(0.07)
    assert vehicle['mass_kg'] == pytest.approx(0.45 + 0.2 + 0.24 + 0.048 + 0.5 + 0.06 + 0.07)
    # the symmetric motors and propellers leave the payload moment alone: x = m_p x_p / M
    assert drone_sizing.centre_of_gravity(vehicle).tolist() == pytest.approx([0.2 * 0.05 / vehicle['mass_kg'], 0.2 * -0.02 / vehicle['mass_kg']])
    with pytest.raises(drone.DroneError, match='payload_offset_m'):
        drone.vehicle_record({**FRAME, 'payload_offset_m': [0.1]}, MOTOR, drone.battery_record(PACK))
    assert drone.vehicle_record(FRAME, MOTOR, drone.battery_record(PACK))['mass_kg'] == pytest.approx(1.438)  # defaults unchanged


def test_quad_balance_by_hand(rotor):
    vehicle, out, centred = balanced([0.0, 0.0], rotor)
    assert centred['cg_offset_m'] == pytest.approx(0.0, abs=1e-12) and centred['thrust_spread_pct'] == pytest.approx(0.0, abs=1e-9)
    assert centred['max_throttle'] == pytest.approx(out['summary']['hover_throttle'], rel=5e-3)  # equal motors: the hover throttle
    vehicle, out, ahead = balanced([0.05, 0.0], rotor)
    W, a = vehicle['mass_kg'] * drone.G, 0.225 / 2 ** 0.5
    x = 0.2 * 0.05 / vehicle['mass_kg']
    delta = x * W / (4 * a)  # quad X: the front pair carries W/4 + x W / (4a), the rear pair W/4 − x W / (4a)
    for row, r in zip(ahead['rows'], vehicle['rotors']):
        expected = W / 4 + (delta if r['position_m'][0] > 0 else -delta)
        assert row['thrust_n'] == pytest.approx(expected, rel=1e-9)
    front = [row for row, r in zip(ahead['rows'], vehicle['rotors']) if r['position_m'][0] > 0]
    rear = [row for row, r in zip(ahead['rows'], vehicle['rotors']) if r['position_m'][0] < 0]
    assert min(f['throttle'] for f in front) > max(b['throttle'] for b in rear)
    assert ahead['max_throttle'] == max(f['throttle'] for f in front)
    # the front motors reach full thrust at x = (T_max − W/4) 4a / W
    assert ahead['cg_limit_m'] == pytest.approx((out['full_throttle']['thrust_n'] - W / 4) * 4 * a / W, rel=1e-9)
    assert ahead['cg_limit_direction_deg'] == pytest.approx(0.0) and not ahead['saturated']


def test_a_far_payload_saturates_the_motors(rotor):
    vehicle, out, far = balanced([1.0, 0.0], rotor, {'payload_kg': 1.5})
    assert far['cg_offset_m'] > far['cg_limit_m']
    assert far['saturated'] and any('saturate' in n for n in far['notes'])
    assert all(row['margin_n'] < 0 for row, r in zip(far['rows'], vehicle['rotors']) if r['position_m'][0] > 0 and row['saturated'])


def test_single_rotor_has_no_differential_thrust_balance(rotor):
    vehicle = drone.vehicle_record({**FRAME, 'configuration': 'coaxial'}, MOTOR, drone.battery_record(PACK))
    out = drone.performance(vehicle, SPEC, [0.0])
    assert drone_sizing.hover_balance(vehicle, rotor, out['flight'][0], out['full_throttle'], out['summary']['torque_per_thrust_m']) is None
