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
