import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Metric, Notice, SelectField } from '../ui/controls.jsx';
import { CompareTable, useSectionCompare, withCompare } from './compareKit.jsx';
import { Group, NeedsVersion, Notes, NumberInput, PointTable, ReadyCard, SectionHeader, SectionLayout, configKey, useAutoRun } from './sectionKit.jsx';
import { NoiseCharts, SourceTable } from './acousticsKit.jsx';
import { announceSectionRun } from '../shell/useSectionStatus.js';

// Air-propeller project sections: System = requirements (thrust at flight speeds, limits), Power = motor and supply,
// Dynamics = installation (flow at an angle to the shaft), Acoustics = its noise (same run). The blade is the one of the Rotor section.

const ORANGE = '#FF8533';
const CYAN = '#4CC9F0';
const VIOLET = '#B49CFB';
const PALETTE = [ORANGE, CYAN, VIOLET, '#46D19A'];
const ticks = (lo, hi) => [lo, (lo + hi) / 2, hi];

export default function PropellerWorkspace({ context, view = 'system', canonical, airfoil, onNavigate }) {
  const simulation = context?.simulation;
  const [record, setRecord] = useState(null);
  const [config, setConfig] = useState(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);
  const [results, setResults] = useState({});

  const load = useCallback(async () => {
    if (!simulation?.id) return;
    setError('');
    try {
      const [stored, runs] = await Promise.all([request(`/v2/simulations/${simulation.id}/propeller`), request(`/v2/simulations/${simulation.id}/propeller/runs`)]);
      setRecord(stored); setConfig(stored.config);
      setResults((current) => ({ ...Object.fromEntries(Object.entries(runs).map(([k, v]) => [k, v.result])), ...current }));  // a run finished meanwhile wins  // the saved runs of this version
    } catch (e) { setError(e.message); }
  }, [simulation?.id]);
  useEffect(() => { setResults({}); load(); }, [load]);
  const dirty = useMemo(() => record && config && configKey(record.config) !== configKey(config), [record, config]);
  // the requirements check answers in about a second and follows every change; the motor map and the installation take a
  // few seconds: computed when the page opens without a result
  const current = { system: 'requirements', power: 'motor', dynamics: 'installation', acoustics: 'installation' }[view];
  const autoMode = current === 'requirements' ? 'live' : 'open';
  const actRef = useRef(null);
  useAutoRun({ scope: `${simulation?.id}:${view}`, open: true, live: autoMode === 'live', ready: Boolean(config), busy,
    hasResult: Boolean(results[current]), inputs: config, run: (options) => actRef.current?.(options) });
  const compare = useSectionCompare({ context, section: 'propeller', action: current, computable: simulation?.kind === 'rotor' });

  if (!simulation) return <NeedsVersion what="The requirements and the motor" rotor="propeller" onNavigate={onNavigate} />;
  if (!config) return <div className="grid flex-1 place-items-center p-8 text-[13px] text-nv-muted">{error || 'Loading the propeller sections…'}</div>;

  const set = (group, key, value) => setConfig((c) => ({ ...c, [group]: { ...c[group], [key]: value } }));
  const req = config.requirements, m = config.motor, inst = config.installation;
  const points = req.points || [];
  const save = async () => {
    const saved = await request(`/v2/simulations/${simulation.id}/propeller`, { config, expected_revision: record.revision ?? null }, 'PUT');
    setRecord(saved); return saved;
  };
  const run = { system: 'requirements', power: 'motor', dynamics: 'installation', acoustics: 'installation' }[view];
  // auto: a run started by the page itself (useAutoRun) computes with the inputs on screen without saving them
  const act = async ({ auto = false } = {}) => {
    setBusy(true); setError('');
    try {
      if (!auto && (dirty || record.revision == null)) await save();
      const body = { config, canonical: canonical?.stations?.length ? canonical : null, airfoil };
      const out = await request(`/v2/simulations/${simulation.id}/propeller/${run}`, body);
      setResults((r) => ({ ...r, [run]: out }));
      announceSectionRun();
    } catch (e) { setError(e.message); } finally { setBusy(false); }
  };
  actRef.current = act;

  const sheet = view === 'system' ? <>
    <Group title="Operating points" summary={`${points.length} points`} defaultOpen>
      <PointTable rowLabel="point" addLabel="Add a point" minRows={1} rows={points} onChange={(rows) => set('requirements', 'points', rows)}
        columns={[{ key: 'speed_m_s', label: 'Speed m/s' }, { key: 'thrust_n', label: 'Thrust N' }]}
        newRow={(last) => ({ name: `Point ${points.length + 1}`, speed_m_s: (last?.speed_m_s ?? 0) + 5, thrust_n: last?.thrust_n ?? 5 })} />
      <p className="m-0 text-xs text-nv-muted">The thrust the propeller must give at each flight speed (0 = static). Names: {points.map((p) => p.name).join(', ')}.</p>
    </Group>
    <Group title="Limits" summary={`tip Mach ${formatValue(req.tip_mach_limit, 2)}`}>
      <NumberInput label="Tip Mach limit" unit="" value={req.tip_mach_limit} onChange={(x) => set('requirements', 'tip_mach_limit', x)} />
      <NumberInput label="Maximum diameter" unit="mm" scale={1e-3} value={req.max_diameter_m} onChange={(x) => set('requirements', 'max_diameter_m', x)} placeholder="no limit" />
    </Group>
  </> : view === 'power' ? <>
    <Group title="Motor" summary={`${formatValue(m.kv_rpm_per_v, 4)} Kv · ${formatValue(m.max_current_a, 3)} A`} defaultOpen>
      <NumberInput label="Kv" unit="rpm/V" value={m.kv_rpm_per_v} onChange={(x) => set('motor', 'kv_rpm_per_v', x)} />
      <NumberInput label="Winding resistance" unit="mΩ" scale={1e-3} value={m.resistance_ohm} onChange={(x) => set('motor', 'resistance_ohm', x)} />
      <NumberInput label="No-load current" unit="A" value={m.no_load_current_a} onChange={(x) => set('motor', 'no_load_current_a', x)} />
      <NumberInput label="Current limit" unit="A" value={m.max_current_a} onChange={(x) => set('motor', 'max_current_a', x)} />
      <NumberInput label="Mass" unit="g" scale={1e-3} value={m.mass_kg} onChange={(x) => set('motor', 'mass_kg', x)} />
    </Group>
    <Group title="Supply" summary={`${formatValue(m.supply_voltage_v, 3)} V`} defaultOpen>
      <NumberInput label="Supply voltage" unit="V" value={m.supply_voltage_v} onChange={(x) => set('motor', 'supply_voltage_v', x)} />
      <p className="m-0 text-xs text-nv-muted">A constant voltage (bench supply or battery at nominal voltage); the discharge curve is in the Drone projects.</p>
    </Group>
  </> : <>
    <Group title="Installation" summary={`${formatValue(inst.shaft_angle_deg, 2)}° to the flow`} defaultOpen={view === 'dynamics'}>
      <NumberInput label="Shaft angle to the flow" unit="°" value={inst.shaft_angle_deg} onChange={(x) => set('installation', 'shaft_angle_deg', x)} />
      <SelectField label="At the point" value={inst.point || points[points.length - 1]?.name || ''} onChange={(x) => set('installation', 'point', x)}
        options={points.map((p) => [p.name, p.name])} />
      <p className="m-0 text-xs text-nv-muted">A tilted shaft (an aircraft at incidence, a tilted rotor) loads each blade once per revolution.</p>
    </Group>
    {view === 'acoustics' && <>
    <Group title="Noise" summary={`at ${formatValue(inst.noise_distance_m, 3)} m`} defaultOpen>
      <NumberInput label="Observer distance" unit="m" value={inst.noise_distance_m} onChange={(x) => set('installation', 'noise_distance_m', x)} />
      <NumberInput label="Trailing edge thickness" unit="% c" value={inst.trailing_edge_thickness_pct ?? 0}
        onChange={(x) => set('installation', 'trailing_edge_thickness_pct', x)} />
      <SelectField label="Boundary layer" value={inst.tripped ? 'tripped' : 'natural'} onChange={(x) => set('installation', 'tripped', x === 'tripped')}
        options={[['natural', 'Natural transition'], ['tripped', 'Tripped (rough)']]} />
      <p className="m-0 text-xs text-nv-muted">Tones from the blade thickness and loads; broadband noise of the blade sections. A trailing edge
        thicker than zero adds its vortex-shedding hum.</p>
    </Group>
    </>}
  </>;

  let centre, side;
  const out = results[run];
  if (view === 'system') {
    const v = out?.values;
    const rows = out?.rows || [];
    centre = out ? <>
      <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
        <Metric label="Points met" value={`${v.points_met} / ${v.points}`} sub="voltage, current and tip Mach" />
        <Metric label="Static thrust available" value={formatValue(v.static_thrust_available_n, 3)} unit="N" sub="full supply voltage" />
        <Metric label="Highest tip Mach" value={formatValue(v.max_tip_mach, 2)} sub={`limit ${formatValue(req.tip_mach_limit, 2)}`} />
        <Metric label="Highest current" value={formatValue(v.max_current_a, 3)} unit="A" sub={`limit ${formatValue(m.max_current_a, 3)} A`} />
      </dl>
      <CompareTable compare={compare} result={out} version={context.version} runLabel="Check"
        rows={[['Points met', (r) => r.values.points_met, '', 3], ['Static thrust', (r) => r.values.static_thrust_available_n, 'N', 3],
          ['Highest tip Mach', (r) => r.values.max_tip_mach, '', 2], ['Highest current', (r) => r.values.max_current_a, 'A', 3]]} />
      <table className="w-full border-collapse text-[12.5px]"><caption className="pb-2 text-left text-[13px] font-medium text-nv-ink-strong">Operating points</caption>
        <thead><tr className="text-nv-muted">{['Point', 'V m/s', 'T N', 'rpm', 'Current A', 'Throttle', 'η propeller', 'η overall', 'Margin'].map((h) =>
          <th key={h} scope="col" className="py-1 text-right font-normal first:text-left">{h}</th>)}</tr></thead>
        <tbody>{rows.map((r) => <tr key={r.name} className="border-t border-nv-line">
          <th scope="row" className={`py-1.5 text-left font-normal ${r.feasible ? 'text-nv-ink' : 'text-nv-warn-ink'}`}>{r.name}</th>
          {r.rpm == null ? <td colSpan={8} className="py-1.5 text-right text-nv-warn-ink">{r.error}</td> : <>
            <td className="py-1.5 text-right font-mono">{formatValue(r.speed_m_s, 3)}</td><td className="py-1.5 text-right font-mono">{formatValue(r.thrust_n, 3)}</td>
            <td className="py-1.5 text-right font-mono">{formatValue(r.rpm, 4)}</td><td className="py-1.5 text-right font-mono">{formatValue(r.current_a, 3)}</td>
            <td className="py-1.5 text-right font-mono">{formatValue(r.throttle * 100, 3)} %</td>
            <td className="py-1.5 text-right font-mono">{r.propeller_efficiency == null ? '—' : formatValue(r.propeller_efficiency, 3)}</td>
            <td className="py-1.5 text-right font-mono">{r.overall_efficiency == null ? '—' : formatValue(r.overall_efficiency, 3)}</td>
            <td className="py-1.5 text-right font-mono">{formatValue(r.thrust_margin_pct, 3)} %</td></>}</tr>)}</tbody></table>
    </> : <ReadyCard title="Ready to check the requirements" detail="Whether the propeller and the motor of this version give the thrust of every operating point within the limits."
      runLabel="Check requirements" onRun={act} busy={busy} />;
  } else if (view === 'power') {
    const curves = out?.curves || [];
    const maxCurrent = Math.max(1, ...curves.flatMap((c) => c.rows.map((r) => r.current_a)));
    const first = (r) => r.curves?.[0]?.rows || [];
    centre = out ? <div className="flex flex-col gap-5">
      <CompareTable compare={compare} result={out} version={context.version} runLabel="Compute"
        rows={[['Full-throttle thrust, first speed', (r) => Math.max(...first(r).map((x) => x.thrust_n)), 'N', 3], ['Peak current', (r) => Math.max(...first(r).map((x) => x.current_a)), 'A', 3]]} />
      <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
      <LineChart title="Thrust against current" unit="N" xLabel="current A" xDomain={[0, Math.ceil(maxCurrent)]} xTicks={ticks(0, Math.ceil(maxCurrent))} legend
        series={withCompare(compare, curves.map((c, i) => ({ id: `t${i}`, label: `${formatValue(c.speed_m_s, 3)} m/s`, color: PALETTE[i % PALETTE.length], points: c.rows.map((r) => ({ x: r.current_a, y: r.thrust_n })) })),
          't0', (o) => first(o).map((r) => ({ x: r.current_a, y: r.thrust_n })))} />
      <LineChart title="Thrust against throttle" unit="N" xLabel="throttle" xDomain={[0.3, 1]} xTicks={ticks(0.3, 1)} legend
        series={withCompare(compare, curves.map((c, i) => ({ id: `u${i}`, label: `${formatValue(c.speed_m_s, 3)} m/s`, color: PALETTE[i % PALETTE.length], points: c.rows.map((r) => ({ x: r.throttle, y: r.thrust_n })) })),
          'u0', (o) => first(o).map((r) => ({ x: r.throttle, y: r.thrust_n })))} />
    </div></div> : <ReadyCard title="Ready to compute the motor map" detail="What the motor and the propeller deliver together, from part to full throttle."
      estimate="A few seconds" runLabel="Compute motor map" onRun={act} busy={busy} />;
  } else if (view === 'dynamics') {
    const v = out?.values;
    const rot = out?.rotation || [];
    centre = out ? <>
      <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
        <Metric label="Blade thrust, once per revolution" value={`±${formatValue(v.blade_thrust_1p_pct, 3)}`} unit="%" sub={`${v.point}, ${formatValue(v.shaft_angle_deg, 2)}° to the flow`} />
        <Metric label="Blade passing" value={formatValue(v.blade_passing_hz, 4)} unit="Hz" sub={`${formatValue(v.rpm, 4)} rpm`} />
        <Metric label="Thrust" value={formatValue(v.thrust_n, 3)} unit="N" sub="mean over the revolution" />
      </dl>
      <CompareTable compare={compare} result={out} version={context.version} runLabel="Solve"
        rows={[['Once-per-revolution load', (r) => r.values.blade_thrust_1p_pct, '%', 3], ['Thrust', (r) => r.values.thrust_n, 'N', 3], ['Blade passing', (r) => r.values.blade_passing_hz, 'Hz', 4]]} />
      <LineChart title="Blade thrust around the revolution" unit="N" xLabel="azimuth °" xDomain={[0, 360]} xTicks={[0, 180, 360]} legend={compare.active}
        series={withCompare(compare, [{ id: 'b', color: ORANGE, points: rot.map((r) => ({ x: r.azimuth_deg, y: r.blade_thrust_n })) }], 'b', (o) => (o.rotation || []).map((r) => ({ x: r.azimuth_deg, y: r.blade_thrust_n })))} />
    </> : <ReadyCard title="Ready to solve the installation" detail="The propeller at an angle to the flow: the once-per-revolution load on each blade."
      estimate="A few seconds" runLabel="Solve installation" onRun={act} busy={busy} />;
  } else {
    const v = out?.values;
    centre = out ? <>
      <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
        <Metric label="Noise, loudest direction" value={formatValue(v.overall_dba, 3)} unit="dBA"
          sub={`${formatValue(v.loudest_angle_deg, 3)}° from the axis, ${formatValue(v.noise_distance_m, 3)} m`} />
        <Metric label="Tones" value={formatValue(v.tonal_dba, 3)} unit="dBA" sub={`broadband ${formatValue(v.broadband_dba, 3)} dBA`} />
        <Metric label="Blade passing" value={formatValue(v.blade_passing_hz, 4)} unit="Hz" sub={`${formatValue(v.rpm, 4)} rpm`} />
        <Metric label="Operating point" value={v.point} sub={`${formatValue(v.shaft_angle_deg, 2)}° to the flow`} />
      </dl>
      <CompareTable compare={compare} result={out} version={context.version} runLabel="Compute noise of"
        rows={[['Loudest direction', (r) => r.values.overall_dba, 'dBA', 3], ['Tones', (r) => r.values.tonal_dba, 'dBA', 3], ['Broadband', (r) => r.values.broadband_dba, 'dBA', 3]]} />
      <NoiseCharts directivity={out.directivity} spectrum={out.spectrum} angle={v.loudest_angle_deg} compare={compare} read={(o) => ({ directivity: o.directivity, spectrum: o.spectrum })} />
    </> : <ReadyCard title="Ready to compute the noise" detail="Tones and broadband noise of the propeller at the chosen operating point, with directivity and spectrum."
      estimate="A few seconds" runLabel="Compute noise" onRun={act} busy={busy} />;
  }
  side = out?.notes ? <>{view === 'acoustics' && <SourceTable sources={out.spectrum?.sources} />}<Notes notes={out.notes} /></> : <p className="m-0 text-xs text-nv-muted">The blade comes from the Rotor section of this version
    {canonical?.diameter_m ? ` (Ø ${formatValue(canonical.diameter_m * 1000, 3)} mm, ${canonical.blades} blades)` : ''}.</p>;

  const titles = { system: 'System · requirements', power: 'Power · motor', dynamics: 'Dynamics · installation and inflow', acoustics: 'Acoustics · propeller noise' };
  const labels = { requirements: 'Check requirements', motor: 'Compute motor map', installation: view === 'acoustics' ? 'Compute noise' : 'Solve installation' };
  return <SectionLayout
    header={<SectionHeader title={titles[view]} context={context} kind="propeller" busy={busy} dirty={dirty}
      onSave={() => save().catch((e) => setError(e.message))} onOptimise={null} runLabel={labels[run]} onRun={act} auto={autoMode} hasResult={Boolean(out)} compare={compare} />}
    sheet={sheet}
    centre={<>{error && <Notice tone="err">{error}</Notice>}{centre}</>}
    side={side} />;
}
