"""Multirotor sizing: battery and cell-count trade study, operating environment (standard atmosphere, wind holding) and
the mass and balance budget. Built on the propulsion chain and the trimmed flight of ``nova.physics.drone``.

Battery trade study
-------------------
Cells in series × pack capacity, each pack's mass following its stored energy at one specific energy (the given one,
else the energy per kilogram of the current pack): m_pack = S · V_cell · C / e. Each point is a vehicle of its own
all-up mass flown in hover and at full throttle with the same propeller, motor and ESC. The hover loads of the
propeller are tabulated once against the rotor speed (blade-element momentum, ``drone.Rotor``) and interpolated in
log–log, so a few dozen points cost one table.

Operating environment
---------------------
ICAO Standard Atmosphere (ICAO Doc 7488/3, Manual of the ICAO Standard Atmosphere, 1993; identical to ISO 2533:1975)
in the troposphere, with an ISA + ΔT day: at the pressure altitude h the pressure is the standard one and the
temperature is offset by ΔT. Wind holding: holding position in a steady wind V_w is trimmed flight at the airspeed V_w
(the vehicle sees only the relative air), so the forward-flight trim of ``drone._flight_point`` gives the tilt, the
throttle and the power.

Mass and balance
----------------
Centre of gravity from the component masses and positions; the hover thrusts that hold it level solve
A·T = [W, −y_cg W, x_cg W, 0] with the allocation matrix A of ``drone.allocation`` (roll, pitch, yaw rows), by the
pseudo-inverse about equal thrusts (minimum-norm allocation, T. A. Johansen and T. I. Fossen, Control allocation — A
survey, Automatica 49(5), 2013, §2.2.1).
"""
import math

import numpy as np

from . import drone

# ------------------------------------------------------------------ battery trade study

class HoverTable:
    """Hover loads of one propeller tabulated against the rotor speed and interpolated in log–log (thrust and torque grow
    about as rpm² in hover), with the interface of ``drone.Rotor`` that ``drone._flight_point`` and
    ``drone.full_throttle`` use in hover."""

    def __init__(self, rotor, rpm_max, count=56, rpm_min=None):
        self.rho, self.area, self.R, self.B = rotor.rho, rotor.area, rotor.R, rotor.B
        rpm = np.geomspace(rpm_min or 0.03 * rpm_max, rpm_max, count)
        points = [rotor.operate(float(x)) for x in rpm]
        thrust = np.array([p['thrust_n'] for p in points])
        keep = thrust > 0
        if keep.sum() < 4 or np.any(np.diff(thrust[keep]) <= 0):
            raise drone.DroneError('The propeller thrust does not grow with the rotor speed: no hover table')
        self.rpm, self.thrust = rpm[keep], thrust[keep]
        self.torque = np.array([p['torque_nm'] for p in points])[keep]
        self.mach = np.array([p['tip_mach'] for p in points])[keep]

    def _at(self, rpm, values):
        return float(np.exp(np.interp(math.log(rpm), np.log(self.rpm), np.log(values))))

    def operate(self, rpm, V_n=0.0, V_t=0.0):
        if V_n or V_t:
            raise drone.DroneError('The hover table is for hover only')
        rpm = float(rpm)
        if rpm < self.rpm[0] or rpm > self.rpm[-1] * (1 + 1e-9):
            raise drone.DroneError('Rotor speed outside the hover table')
        thrust, torque = self._at(rpm, self.thrust), self._at(rpm, self.torque)
        return {'rpm': rpm, 'thrust_n': thrust, 'torque_nm': torque, 'power_w': torque * rpm * math.pi / 30, 'h_force_n': 0.0,
                'roll_moment_nm': 0.0, 'pitch_moment_nm': 0.0, 'induced_velocity_m_s': math.sqrt(thrust / (2 * self.rho * self.area)),
                'advance_ratio': 0.0, 'tip_mach': float(np.interp(rpm, self.rpm, self.mach))}

    def for_thrust(self, thrust_n, V_n=0.0, V_t=0.0, rpm_max=None, guess=None):
        if thrust_n <= 0:
            raise drone.DroneError('Thrust per rotor must be positive')
        if thrust_n > self.thrust[-1]:
            raise drone.DroneError(f'The propeller cannot give {thrust_n:.3g} N within the table')
        rpm = float(np.exp(np.interp(math.log(thrust_n), np.log(self.thrust), np.log(self.rpm))))
        return self.operate(max(rpm, self.rpm[0]), V_n, V_t)


def _range(low, high, count):
    return [float(x) for x in np.linspace(low, high, count)]


def battery_trade(vehicle_config, motor, battery_config, spec, cells=None, capacities_mah=None, max_discharge_c=None,
                  esc_max_current_a=None, min_thrust_to_weight=2.0):
    """Hover endurance against the pack capacity for each number of cells in series.

    Every point is a pack of S cells and capacity C whose mass follows its energy at one specific energy e (Wh/kg): the
    battery's own `specific_energy_wh_kg` when it has no mass, else the current pack's energy over its mass. Its vehicle
    (all-up mass) is flown in hover (``drone._flight_point``) and at full throttle on the loaded hover voltage
    (``drone.full_throttle``, as in ``drone.performance``); at full duty the pack current is the motors' current over the
    ESC efficiency (plus the avionics). A point is infeasible when the hover throttle exceeds 100 %, when the
    full-throttle current exceeds the motor's limit (or the ESC's, when given), when the pack current at full throttle
    exceeds `max_discharge_c` × C, when the thrust-to-weight is below `min_thrust_to_weight`, or when the tip Mach
    number at full throttle exceeds 0.85."""
    battery_config = dict(battery_config)
    current = drone.battery_record(battery_config)
    specific = current['energy_wh'] / current['mass_kg'] if current['mass_kg'] > 0 else None
    if not specific:
        raise drone.DroneError('Battery: give its mass or its specific energy for the trade study')
    S0, C0 = int(current['cells']), float(current['capacity_mah'])
    cells = sorted({int(s) for s in (cells if cells is not None else range(max(1, S0 - 1), S0 + 3))})
    capacities = sorted({float(c) for c in (capacities_mah if capacities_mah is not None else _range(0.5 * C0, 2 * C0, 7))} | {C0})
    if not cells or cells[0] < 1 or cells[-1] > 14 or len(cells) > 14:
        raise drone.DroneError('Cells in series must be in 1–14')
    if not capacities or capacities[0] <= 0 or len(capacities) > 25:
        raise drone.DroneError('Capacities must be positive (at most 25 of them)')
    if max_discharge_c is not None and max_discharge_c <= 0:
        raise drone.DroneError('The pack discharge limit must be positive')
    if esc_max_current_a is not None and esc_max_current_a <= 0:
        raise drone.DroneError('The ESC current limit must be positive')
    rotor = drone.Rotor(spec)
    full_cell = (battery_config.get('discharge') or {}).get('full_v') or current['cell_voltage_v']
    tip_limit = 0.85 * rotor.fluid.speed_of_sound_m_s / rotor.R * 30 / math.pi
    # from below the lowest speed drone.full_throttle brackets (5 % of the no-load speed) to the highest no-load speed
    table = HoverTable(rotor, max(tip_limit, motor['kv_rpm_per_v'] * cells[-1] * full_cell),
                       rpm_min=0.03 * motor['kv_rpm_per_v'] * cells[0] * 0.8 * current['cell_voltage_v'])
    current_limit = min(motor['max_current_a'], esc_max_current_a or math.inf)
    rows = []
    for S in cells:
        for C in capacities:
            pack = {**battery_config, 'cells': S, 'capacity_mah': C, 'mass_kg': S * current['cell_voltage_v'] * C / 1000 / specific,
                    'specific_energy_wh_kg': None}
            battery = drone.battery_record(pack)
            vehicle = drone.vehicle_record(vehicle_config, motor, battery)
            row = {'cells': S, 'capacity_mah': C, 'battery_mass_kg': battery['mass_kg'], 'energy_wh': battery['energy_wh'],
                   'mass_kg': vehicle['mass_kg'], 'current': S == S0 and abs(C - C0) < 1e-6}
            reasons = []
            try:
                hover = drone._flight_point(vehicle, table, 0.0)
            except drone.DroneError:
                rows.append({**row, 'endurance_min': None, 'hover_throttle': None, 'hover_current_a': None, 'thrust_to_weight': None,
                             'full_throttle_current_a': None, 'pack_current_a': None, 'feasible': False, 'reasons': ['no hover']})
                continue
            row.update({'endurance_min': hover['endurance_min'], 'hover_throttle': hover['throttle'],
                        'hover_current_a': hover['battery_current_a'], 'hover_motor_current_a': hover['motor_current_a'],
                        'hover_power_w': hover['electrical_power_w']})
            n = len(vehicle['rotors'])
            try:
                top = drone.full_throttle(table, motor, hover['battery_voltage_v'])
                # at full duty the ESC passes the motor current to the pack, less its efficiency
                pack_current = n * top['current_a'] / vehicle['esc_efficiency'] + vehicle['avionics_power_w'] / hover['battery_voltage_v']
                row.update({'thrust_to_weight': n * top['thrust_n'] / (vehicle['mass_kg'] * drone.G), 'full_throttle_current_a': top['current_a'],
                            'pack_current_a': pack_current, 'full_throttle_tip_mach': top['tip_mach']})
            except drone.DroneError:
                row.update({'thrust_to_weight': None, 'full_throttle_current_a': None, 'pack_current_a': None})
                reasons.append('full throttle not reached')
            if hover['throttle'] > 1.0:
                reasons.append('hover throttle above 100 %')
            if row['full_throttle_current_a'] is not None:
                if row['full_throttle_current_a'] > current_limit:
                    reasons.append('ESC current' if esc_max_current_a and esc_max_current_a < motor['max_current_a'] else 'motor current')
                if max_discharge_c and row['pack_current_a'] > max_discharge_c * C / 1000:
                    reasons.append('pack current')
                if row['thrust_to_weight'] < min_thrust_to_weight:
                    reasons.append('thrust-to-weight')
                if row.get('full_throttle_tip_mach', 0.0) > 0.85:
                    reasons.append('tip Mach')
            rows.append({**row, 'feasible': not reasons, 'reasons': reasons})
    feasible = [r for r in rows if r['feasible']]
    best = max(feasible, key=lambda r: r['endurance_min']) if feasible else None
    design = next(r for r in rows if r['current'])
    source = "the current pack's energy over its mass" if battery_config.get('mass_kg') else "the battery's specific energy"
    notes = [f'Pack mass follows its energy at {specific:.0f} Wh/kg ({source}); '
             'cell resistance, discharge curve and usable fraction as the current battery.',
             'Full throttle on the loaded hover voltage, as in the performance; the motor current limit '
             f'{current_limit:g} A{" (ESC)" if esc_max_current_a and esc_max_current_a < motor["max_current_a"] else " (motor)"}'
             + (f', the pack limit {max_discharge_c:g} C' if max_discharge_c else ', no pack discharge limit given')
             + f'; thrust-to-weight at least {min_thrust_to_weight:g}.',
             'Not modelled: the frame, wiring and ESC growing with the pack, the motor heating, the voltage sag at full throttle '
             'beyond the hover voltage, other motors or propellers for other voltages.']
    if not design['feasible']:
        notes.insert(0, f'The current design ({S0}S, {C0:.0f} mAh) is infeasible: {", ".join(design["reasons"])}')
    if best and best['endurance_min'] and design['endurance_min']:
        gain = (best['endurance_min'] / design['endurance_min'] - 1) * 100
        notes.insert(0, f'Best feasible: {best["cells"]}S {best["capacity_mah"]:.0f} mAh, {best["endurance_min"]:.1f} min hover '
                        f'({gain:+.0f} % on the current design)'
                        + (' — at the edge of the ranges: widen them' if best['capacity_mah'] in (capacities[0], capacities[-1])
                           or best['cells'] in (cells[0], cells[-1]) and len(cells) > 1 else ''))
    elif not best:
        notes.insert(0, 'No feasible point: widen the ranges, or change the motor or the propeller')
    return {'rows': rows, 'best': best, 'design': design, 'specific_energy_wh_kg': specific, 'cells': cells, 'capacities_mah': capacities,
            'limits': {'motor_current_a': current_limit, 'max_discharge_c': max_discharge_c, 'min_thrust_to_weight': min_thrust_to_weight},
            'notes': notes}
