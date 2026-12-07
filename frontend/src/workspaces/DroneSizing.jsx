import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Button, Disclosure, Metric } from '../ui/controls.jsx';
import { rotorColor } from '../ui/DroneViewport.jsx';
import { NumberInput, ReadyCard } from './sectionKit.jsx';

// Drone sizing views inside the drone sections: the battery and cell-count trade study (Power), the operating
// environment (System) and the mass and balance budget (System). Backend: nova.physics.drone_sizing.

const STUDY = { cells_min: null, cells_max: null, capacity_min_mah: null, capacity_max_mah: null, capacity_steps: 7, max_discharge_c: 25, esc_max_current_a: null, min_thrust_to_weight: 2 };

// The sheet section of the trade study (Power): ranges and the limits that make a point infeasible.
export function batteryStudySection({ study, battery, setStudy, result }) {
  const s = { ...STUDY, ...(study || {}) };
  const set = (key, value) => setStudy({ ...s, [key]: value });
  const cells = [s.cells_min ?? Math.max(1, battery.cells - 1), s.cells_max ?? battery.cells + 2];
  return { id: 'trade_study', label: 'Battery trade study', tone: result ? (result.best ? 'ok' : 'warn') : 'muted',
    summary: `${cells[0]}–${cells[1]}S · ${formatValue(s.capacity_min_mah ?? battery.capacity_mah / 2, 4)}–${formatValue(s.capacity_max_mah ?? battery.capacity_mah * 2, 4)} mAh`,
    content: <>
      <NumberInput label="Cells from" unit="S" value={s.cells_min} placeholder={`${Math.max(1, battery.cells - 1)}`} onChange={(x) => set('cells_min', x)} />
      <NumberInput label="Cells to" unit="S" value={s.cells_max} placeholder={`${battery.cells + 2}`} onChange={(x) => set('cells_max', x)} />
      <NumberInput label="Capacity from" unit="mAh" value={s.capacity_min_mah} placeholder="½ × current" onChange={(x) => set('capacity_min_mah', x)} />
      <NumberInput label="Capacity to" unit="mAh" value={s.capacity_max_mah} placeholder="2 × current" onChange={(x) => set('capacity_max_mah', x)} />
      <NumberInput label="Capacity steps" unit="" value={s.capacity_steps} onChange={(x) => set('capacity_steps', x)} />
      <NumberInput label="Pack discharge limit" unit="C" value={s.max_discharge_c} onChange={(x) => set('max_discharge_c', x)} />
      <NumberInput label="ESC current limit" unit="A" value={s.esc_max_current_a} placeholder="motor's" onChange={(x) => set('esc_max_current_a', x)} />
      <NumberInput label="Minimum thrust / weight" unit="" value={s.min_thrust_to_weight} onChange={(x) => set('min_thrust_to_weight', x)} />
      <p className="m-0 text-xs text-nv-muted">Each point is a pack of its own cells and capacity, its mass following its energy at the current pack's
        Wh/kg, flown in hover and at full throttle with this motor and propeller. A point is infeasible above 100 % hover throttle, over the motor,
        ESC or pack current at full throttle, or below the thrust-to-weight. The 25 C default is a typical LiPo rating: use your pack's.</p>
    </> };
}

export function BatteryStudyCentre({ result, busy, onRun }) {
  if (!result) {
    return <ReadyCard title="Ready to compare batteries" detail="Hover endurance against the pack capacity for each number of cells, with the infeasible points flagged."
      estimate="A few seconds" runLabel="Compute trade study" onRun={onRun} busy={busy} />;
  }
  const { rows, best, design, cells, capacities_mah: capacities } = result;
  const lo = capacities[0], hi = capacities[capacities.length - 1];
  const line = (S, i) => {
    const mine = rows.filter((r) => r.cells === S && r.endurance_min != null);
    const none = !mine.some((r) => r.feasible);  // a cell count with no feasible point is named on its dashed curve
    return [{ id: `all-${S}`, label: none ? `${S}S (infeasible)` : undefined, color: rotorColor(i), dashed: true, width: 1, points: mine.map((r) => ({ x: r.capacity_mah, y: r.endurance_min })) },
      { id: `ok-${S}`, label: `${S}S`, color: rotorColor(i), points: mine.filter((r) => r.feasible).map((r) => ({ x: r.capacity_mah, y: r.endurance_min })) }];
  };
  // the current cell count first: its curve carries the marker of the current design
  const order = [design.cells, ...cells.filter((S) => S !== design.cells)];
  const all = rows.filter((r) => r.endurance_min != null).map((r) => r.endurance_min);
  const top = Math.max(...all), bottom = Math.min(...all);
  const series = order.flatMap((S) => line(S, cells.indexOf(S)));
  if (best) series.push({ id: 'best', label: `best · ${best.cells}S`, color: '#9AA3AE', dashed: true, points: [{ x: best.capacity_mah, y: bottom }, { x: best.capacity_mah, y: top }] });
  const feasible = rows.filter((r) => r.feasible).length;
  return <>
    <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
      <Metric label="Best feasible hover" value={best ? formatValue(best.endurance_min, 3) : '—'} unit={best ? 'min' : ''}
        sub={best ? `${best.cells}S · ${formatValue(best.capacity_mah, 4)} mAh · ${formatValue(best.mass_kg, 3)} kg` : 'no feasible point'} />
      <Metric label="Current design" value={formatValue(design.endurance_min, 3)} unit="min"
        sub={`${design.cells}S · ${formatValue(design.capacity_mah, 4)} mAh · ${design.feasible ? 'feasible' : design.reasons.join(', ')}`} />
      <Metric label="Feasible points" value={`${feasible} / ${rows.length}`} sub={`T/W ≥ ${formatValue(result.limits.min_thrust_to_weight, 2)} · ${formatValue(result.limits.motor_current_a, 3)} A`} />
      <Metric label="Pack specific energy" value={formatValue(result.specific_energy_wh_kg, 3)} unit="Wh/kg" sub="pack mass follows its energy" />
    </dl>
    <LineChart title="Hover endurance against pack capacity (dashed: infeasible)" unit="min" xLabel="capacity mAh" xDomain={[lo, hi]}
      xTicks={[lo, (lo + hi) / 2, hi]} formatXTick={(x) => formatValue(x, 3)} selection={design.capacity_mah} legend height={280} series={series} />
    <Disclosure title="All points" summary={`${rows.length} packs`}>
      <table className="w-full border-collapse text-[12.5px]">
        <thead><tr className="text-nv-muted">{['Pack', 'All-up kg', 'Hover min', 'Throttle %', 'T/W', 'Full-throttle A', 'Pack A', 'Limit'].map((h) =>
          <th key={h} scope="col" className="py-1 text-right font-normal first:text-left">{h}</th>)}</tr></thead>
        <tbody>{rows.map((r) => <tr key={`${r.cells}-${r.capacity_mah}`} className="border-t border-nv-line">
          <th scope="row" className="py-1.5 text-left font-normal">{r.cells}S {formatValue(r.capacity_mah, 4)}{r.current ? ' (current)' : ''}</th>
          <td className="py-1.5 text-right font-mono">{formatValue(r.mass_kg, 3)}</td>
          <td className="py-1.5 text-right font-mono">{formatValue(r.endurance_min, 3)}</td>
          <td className="py-1.5 text-right font-mono">{r.hover_throttle == null ? '—' : formatValue(r.hover_throttle * 100, 3)}</td>
          <td className="py-1.5 text-right font-mono">{formatValue(r.thrust_to_weight, 3)}</td>
          <td className="py-1.5 text-right font-mono">{formatValue(r.full_throttle_current_a, 3)}</td>
          <td className="py-1.5 text-right font-mono">{formatValue(r.pack_current_a, 3)}</td>
          <td className={`py-1.5 text-right ${r.feasible ? '' : 'text-nv-warn-ink'}`}>{r.feasible ? '—' : r.reasons.join(', ')}</td></tr>)}</tbody>
      </table>
    </Disclosure>
  </>;
}

// The best feasible pack beside the chart, with the way to take it into the design (the inputs change; Save keeps them).
export function BatteryStudySide({ result, battery, onUse, card }) {
  if (!result?.best) return result ? card('Best feasible pack', [], 'No feasible point: widen the ranges, or change the motor or the propeller.', true) : null;
  const { best } = result;
  const same = best.cells === battery.cells && Math.abs(best.capacity_mah - battery.capacity_mah) < 0.5;
  return <div className="flex flex-col gap-2">
    {card('Best feasible pack', [['pack', `${best.cells}S · ${formatValue(best.capacity_mah, 4)} mAh`], ['mass', `${formatValue(best.battery_mass_kg * 1000, 4)} g`],
      ['hover', `${formatValue(best.endurance_min, 3)} min at ${formatValue(best.hover_throttle * 100, 3)} %`], ['thrust / weight', formatValue(best.thrust_to_weight, 3)],
      ['full-throttle current', `${formatValue(best.full_throttle_current_a, 3)} A per motor`]])}
    {!same && <Button onClick={() => onUse(best)}>Use this battery</Button>}
  </div>;
}

const ENVIRONMENT = { altitude_m: 0, temperature_offset_c: 0, wind_m_s: 5 };
const LIMITS = { tilt: 'tilt limit', throttle: 'full throttle', 'motor current': 'motor current', 'model limit': 'model limit (μ 0.6)' };
const signed = (x) => `${x >= 0 ? '+' : ''}${formatValue(x, 3)}`;

// The sheet section of the operating environment (System): the air of every run and the wind to hold position in.
export function environmentSection({ environment, setEnvironment, result }) {
  const e = { ...ENVIRONMENT, ...(environment || {}) };
  const set = (key, value) => setEnvironment({ ...e, [key]: value ?? 0 });
  const wind = result?.environment?.wind;
  return { id: 'environment', label: 'Environment', tone: wind && !wind.holds ? 'warn' : 'ok',
    summary: `${formatValue(e.altitude_m, 4)} m · ISA${signed(e.temperature_offset_c)} °C · wind ${formatValue(e.wind_m_s, 3)} m/s`,
    content: <>
      <NumberInput label="Altitude" unit="m" value={e.altitude_m} onChange={(x) => set('altitude_m', x)} />
      <NumberInput label="Temperature from ISA" unit="°C" value={e.temperature_offset_c} onChange={(x) => set('temperature_offset_c', x)} />
      <NumberInput label="Wind to hold" unit="m/s" value={e.wind_m_s} onChange={(x) => set('wind_m_s', x)} />
      <p className="m-0 text-xs text-nv-muted">The air of every run follows the ICAO standard atmosphere at this altitude, warmer or colder by the offset.
        Holding position in a steady wind is flying at that airspeed: the largest wind is set by the maximum tilt of the flight controller
        (Dynamics), full throttle and the motor current.</p>
    </> };
}

export function EnvironmentCard({ result, card }) {
  const env = result?.environment;
  if (!env) return null;
  const { air, wind } = env;
  return card('Operating environment', [['air density', `${formatValue(air.density_kg_m3, 4)} kg/m³ · ${formatValue(air.density_ratio * 100, 3)} %`],
    ['largest wind held', `${formatValue(wind.max_wind_m_s, 3)} m/s${wind.limited_by ? ` · ${LIMITS[wind.limited_by] || wind.limited_by}` : ''}`],
    [`holding in ${formatValue(wind.wind_m_s, 3)} m/s`, wind.holds ? `${formatValue(wind.holding_endurance_min, 3)} min · tilt ${formatValue(wind.holding_tilt_deg, 2)}°` : 'not held', !wind.holds]],
  `${formatValue(env.altitude_m, 4)} m, ${formatValue(air.temperature_c, 3)} °C (ISA${signed(env.temperature_offset_c)}). Steady wind: no gusts, no reserve for control.`, !wind.holds);
}

// Mass inputs beside frame, payload and propeller (System · Masses): ESCs and avionics apart from the frame, the payload position.
export function MassInputs({ vehicle, set }) {
  const offset = vehicle.payload_offset_m || [0, 0];
  return <>
    <NumberInput label="ESC (each)" unit="g" scale={1e-3} value={vehicle.esc_mass_kg ?? 0} onChange={(x) => set('esc_mass_kg', x ?? 0)} />
    <NumberInput label="Avionics" unit="g" scale={1e-3} value={vehicle.avionics_mass_kg ?? 0} onChange={(x) => set('avionics_mass_kg', x ?? 0)} />
    <NumberInput label="Payload ahead" unit="mm" scale={1e-3} value={offset[0]} onChange={(x) => set('payload_offset_m', [x ?? 0, offset[1]])} />
    <NumberInput label="Payload right" unit="mm" scale={1e-3} value={offset[1]} onChange={(x) => set('payload_offset_m', [offset[0], x ?? 0])} />
  </>;
}

// Hover with the centre of gravity off the thrust centre: each motor's throttle (colours as the disks), the offset and its limit.
export function BalanceCard({ result, card }) {
  const b = result?.balance;
  if (!b) return null;
  const s = result.summary;
  return card('Balance in hover', [
    ['centre of gravity', `${formatValue(b.cg_m[0] * 1000, 3)} mm ahead · ${formatValue(b.cg_m[1] * 1000, 3)} mm right`],
    ['limit before a motor saturates', b.cg_limit_m == null ? '—' : `${formatValue(b.cg_limit_m * 1000, 3)} mm at ${formatValue(b.cg_limit_direction_deg, 3)}°`, b.saturated.length > 0],
    ['thrust / weight', formatValue(s.thrust_to_weight, 3)],
    ...b.rows.map((r, i) => [`motor ${r.rotor}`, r.throttle == null ? 'saturated' : `${formatValue(r.throttle * 100, 3)} % · margin ${formatValue(r.margin_n, 3)} N`,
      r.saturated, rotorColor(i)])],
  'Thrusts by the pseudo-inverse of the allocation matrix, level hover; margin to full-throttle thrust. Frame, ESCs, avionics and battery at the centre.',
  b.saturated.length > 0);
}

export function AltitudeChart({ result, color }) {
  const rows = result?.environment?.altitude;
  if (!rows || rows.length < 2) return null;
  const lo = rows[0].altitude_m, top = rows[rows.length - 1].altitude_m;
  return <LineChart title="Hover endurance against altitude" unit="min" xLabel="altitude m" xDomain={[lo, top]} xTicks={[lo, (lo + top) / 2, top]}
    formatXTick={(x) => formatValue(x, 4)} selection={result.environment.altitude_m}
    series={[{ id: 'alt', color, points: rows.map((r) => ({ x: r.altitude_m, y: r.endurance_min })) }]} />;
}
