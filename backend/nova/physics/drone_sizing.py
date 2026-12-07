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

# ------------------------------------------------------------------ standard atmosphere

T0, P0, LAPSE, R_AIR, GAMMA = 288.15, 101325.0, -0.0065, 287.05287, 1.4
SUTHERLAND_S = 110.4  # K, Sutherland's constant of air (ICAO Doc 7488/3)
TROPOPAUSE_M = 11000.0


def standard_atmosphere(altitude_m=0.0, delta_t_k=0.0):
    """Air at a (geopotential) pressure altitude in the ICAO Standard Atmosphere troposphere (ICAO Doc 7488/3, 1993), on an
    ISA + ΔT day (below 4 km the geometric altitude differs by less than 0.07 %):

        T = T0 + L h + ΔT,   p = p0 (1 + L h / T0)^(−g0 / (L R)),   ρ = p / (R T),   a = √(γ R T),
        μ ∝ T^1.5 / (T + S)  (Sutherland, S = 110.4 K),

    with T0 = 288.15 K, p0 = 101 325 Pa, L = −6.5 K/km, R = 287.05287 J/(kg K), g0 = 9.80665 m/s², γ = 1.4. The
    temperature offset leaves the pressure at its standard value for the altitude (the usual ISA + ΔT convention)."""
    h, dt = float(altitude_m), float(delta_t_k)
    if not -500.0 <= h <= TROPOPAUSE_M:
        raise drone.DroneError('Altitude must be in −500 to 11 000 m (the troposphere of the standard atmosphere)')
    if not -60.0 <= dt <= 60.0:
        raise drone.DroneError('The temperature offset from ISA must be in −60 to +60 °C')
    t_std = T0 + LAPSE * h
    pressure = P0 * (t_std / T0) ** (-drone.G / (LAPSE * R_AIR))
    temperature = t_std + dt
    if temperature <= 150.0:
        raise drone.DroneError('Air temperature below 150 K')
    density = pressure / (R_AIR * temperature)
    sutherland = lambda t: t**1.5 / (t + SUTHERLAND_S)  # noqa: E731
    return {'altitude_m': h, 'delta_t_k': dt, 'temperature_k': temperature, 'temperature_c': temperature - 273.15,
            'pressure_pa': pressure, 'density_kg_m3': density, 'density_ratio': density / (P0 / (R_AIR * T0)),
            'speed_of_sound_ratio': math.sqrt(temperature / T0), 'viscosity_ratio': sutherland(temperature) / sutherland(T0)}


def air_overrides(altitude_m=0.0, delta_t_k=0.0, base=None):
    """Fluid overrides of a rotor specification for the air at this altitude and temperature: the sea-level standard
    values of `base` (the air preset) scaled by the standard-atmosphere ratios, so the standard day at sea level gives
    the preset unchanged."""
    from .fluids import PRESETS
    base = base or PRESETS['air']
    air = standard_atmosphere(altitude_m, delta_t_k)
    return {'density_kg_m3': base.density_kg_m3 * air['density_ratio'],
            'speed_of_sound_m_s': base.speed_of_sound_m_s * air['speed_of_sound_ratio'],
            'viscosity_pa_s': base.viscosity_pa_s * air['viscosity_ratio'], 'ambient_pressure_pa': air['pressure_pa']}


def hover_against_altitude(vehicle, spec, altitudes_m, delta_t_k=0.0):
    """Hover endurance, power and throttle at each altitude (same ΔT), the air from the standard atmosphere."""
    rows = []
    for h in altitudes_m:
        fluid = {**(spec.get('fluid') or {'preset': 'air'}), **air_overrides(h, delta_t_k)}
        rotor = drone.Rotor({**spec, 'fluid': fluid})
        try:
            point = drone._flight_point(vehicle, rotor, 0.0)
        except drone.DroneError:
            break
        rows.append({'altitude_m': float(h), 'density_kg_m3': rotor.rho, 'endurance_min': point['endurance_min'],
                     'electrical_power_w': point['electrical_power_w'], 'throttle': point['throttle'], 'rpm': point['rpm'],
                     'feasible': point['feasible']})
    return rows


def wind_holding(vehicle, rotor, max_tilt_deg, wind_m_s=0.0, sweep=None, bisections=6, ceiling_m_s=60.0):
    """The largest steady wind the vehicle can hold position in, and the flight while holding in `wind_m_s`.

    Holding position in a steady wind is trimmed flight at that airspeed. The limits: the tilt the flight controller
    allows (`max_tilt_deg`), full throttle and the motor current (``drone._flight_point`` feasibility), and the
    blade-element model's advance ratio of 0.6. `sweep`: rows already flown (``drone.performance``) to bracket the limit;
    the bracket is then halved `bisections` times."""
    if not 0 < max_tilt_deg < 90:
        raise drone.DroneError('The maximum tilt must be in 0–90°')
    if not 0 <= wind_m_s <= ceiling_m_s:
        raise drone.DroneError(f'The wind must be in 0–{ceiling_m_s:g} m/s')

    def check(V):
        try:
            p = drone._flight_point(vehicle, rotor, V)
        except drone.DroneError:
            return None, 'model limit'
        if p['tilt_deg'] > max_tilt_deg:
            return p, 'tilt'
        if p['throttle'] > 1.0:
            return p, 'throttle'
        if p['motor_current_a'] > vehicle['motor']['max_current_a']:
            return p, 'motor current'
        return p, None
    rows = sorted(sweep or [], key=lambda r: r['speed_m_s'])
    low, high, reason = 0.0, None, None
    for r in rows:
        limit = 'tilt' if r['tilt_deg'] > max_tilt_deg else 'throttle' if r['throttle'] > 1.0 else \
            'motor current' if r['motor_current_a'] > vehicle['motor']['max_current_a'] else None
        if limit:
            high, reason = r['speed_m_s'], limit
            break
        low = r['speed_m_s']
    step = max(2.0, low / 4)
    while high is None:  # beyond the sweep: step up until a limit
        V = low + step
        if V > ceiling_m_s:
            high, reason = None, None
            break
        _, limit = check(V)
        if limit:
            high, reason = V, limit
        else:
            low = V
    if high is not None and high > 0:  # (a limit already in hover leaves no wind to hold)
        for _ in range(bisections):
            mid = 0.5 * (low + high)
            _, limit = check(mid)
            if limit:
                high, reason = mid, limit
            else:
                low = mid
    holding, limit = check(wind_m_s)
    out = {'max_wind_m_s': low, 'limited_by': reason, 'max_tilt_deg': float(max_tilt_deg), 'wind_m_s': float(wind_m_s),
           'holds': limit is None}
    if holding is not None and limit is None:
        out.update({'holding_endurance_min': holding['endurance_min'], 'holding_tilt_deg': holding['tilt_deg'],
                    'holding_throttle': holding['throttle'], 'holding_power_w': holding['electrical_power_w']})
    else:
        out.update({'holding_endurance_min': None, 'holding_tilt_deg': None, 'holding_throttle': None, 'holding_power_w': None})
    return out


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


# ------------------------------------------------------------------ mass and balance

def centre_of_gravity(vehicle):
    """Centre of gravity (x forward, y right, m) from the components: motors and propellers at the rotors, the payload
    at its offset, the frame, ESCs, avionics and battery at the centre."""
    masses = vehicle['mass_breakdown_kg']
    n = len(vehicle['rotors'])
    each = (masses.get('motors', 0.0) + masses.get('propellers', 0.0)) / n
    moment = np.zeros(2)
    for r in vehicle['rotors']:
        moment += each * np.asarray(r['position_m'][:2])
    moment += masses.get('payload', 0.0) * np.asarray(vehicle.get('payload_offset_m') or [0.0, 0.0], float)[:2]
    return moment / vehicle['mass_kg']


def hover_balance(vehicle, rotor, hover, top, kappa):
    """Hover thrusts that hold the vehicle level with its centre of gravity off the thrust centre, each motor's
    throttle and margin, and the largest offset along the payload direction before a motor reaches full thrust.

    `hover`: the hover row of ``drone.performance`` (loaded battery voltage); `top`: its full-throttle point; `kappa`: the
    torque per thrust of the propeller in hover. The thrusts solve A·T = [W, −y W, x W, 0] about equal thrusts by the
    pseudo-inverse of the allocation matrix (Johansen and Fossen 2013, §2.2.1); each rotor's speed and torque follow
    from the propeller (``rotor.for_thrust``) and the motor voltage from the motor model."""
    rotors = vehicle['rotors']
    n = len(rotors)
    weight = vehicle['mass_kg'] * drone.G
    cg = centre_of_gravity(vehicle)
    A = drone.allocation(rotors, kappa)
    if n < 3 or np.linalg.matrix_rank(A) < 4:
        return None  # a single, coaxial or tandem rotor trims the offset with its cyclic, not with differential thrust
    pinv = np.linalg.pinv(A)
    base = np.full(n, weight / n)
    target = np.array([weight, -cg[1] * weight, cg[0] * weight, 0.0])
    thrust = base + pinv @ (target - A @ base)
    t_max = top['thrust_n']
    rows, cache = [], {}
    coaxial = any(r['level'] == 'lower' for r in rotors)
    for i, (r, T) in enumerate(zip(rotors, thrust)):
        row = {'rotor': i + 1, 'thrust_n': float(T), 'thrust_share': float(T / t_max), 'margin_n': float(t_max - T)}
        if T <= 0:
            rows.append({**row, 'rpm': 0.0, 'throttle': 0.0, 'current_a': None, 'saturated': True})
            continue
        key = round(float(T), 6)
        if key not in cache:
            try:
                cache[key] = rotor.for_thrust(float(T), guess=hover['rpm'])
            except drone.DroneError:
                cache[key] = None
        point = cache[key]
        if point is None or T > t_max:
            rows.append({**row, 'rpm': None, 'throttle': None, 'current_a': None, 'saturated': True})
            continue
        torque = point['torque_nm']
        if coaxial and r['level'] == 'lower':  # the pair's induced-power increase, as in the trim
            torque += (drone.COAXIAL_INTERFERENCE - 1) * 2 * T * math.sqrt(T / (2 * rotor.rho * rotor.area)) / (point['rpm'] * math.pi / 30)
        state = drone.motor_state(vehicle['motor'], point['rpm'], torque)
        throttle = state['voltage_v'] / hover['battery_voltage_v']
        rows.append({**row, 'rpm': point['rpm'], 'throttle': throttle, 'current_a': state['current_a'], 'saturated': throttle > 1.0})
    # thrusts are linear in the offset: T(s) = T0 + s·d along a unit direction u
    offset = math.hypot(*cg)
    u = cg / offset if offset > 1e-9 else np.array([1.0, 0.0])
    d = pinv @ np.array([0.0, -u[1] * weight, u[0] * weight, 0.0])
    reach = [(t_max - b) / di for b, di in zip(base, d) if di > 1e-12]
    limit = min(reach) if reach else None
    saturated = [r['rotor'] for r in rows if r['saturated']]
    thrusted = [r for r in rows if r['throttle'] is not None]
    notes = []
    if saturated:
        notes.append(f'Motor{"s" if len(saturated) > 1 else ""} {", ".join(map(str, saturated))} saturate{"" if len(saturated) > 1 else "s"} '
                     f'holding the centre of gravity {offset * 1000:.0f} mm off the thrust centre: move the payload or the battery')
    elif thrusted and max(r['throttle'] for r in thrusted) > 0.8:
        notes.append(f'The most loaded motor hovers at {max(r["throttle"] for r in thrusted):.0%} throttle: little left for control')
    return {'cg_m': [float(cg[0]), float(cg[1])], 'cg_offset_m': offset, 'rows': rows,
            'thrust_spread_pct': float((thrust.max() - thrust.min()) / (weight / n) * 100),
            'max_throttle': max((r['throttle'] for r in thrusted), default=None), 'min_margin_n': float(min(t_max - thrust)),
            'cg_limit_m': limit, 'cg_limit_direction_deg': float(math.degrees(math.atan2(u[1], u[0]))), 'saturated': saturated,
            'notes': notes}
