import { useEffect, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Button, Metric, Notice, Segmented } from '../ui/controls.jsx';
import { NumberInput } from './sectionKit.jsx';

// The aeroelastic check of the rotor head with MBDyn (GPL 2.1, installed independently and run as an external program
// from Settings → Integrations): hover, a cyclic step, forward flight or ground resonance, next to the closed form. The
// rotor wake is MBDyn's momentum inflow, or the DUST free wake (MIT, vortex particles) for the rotor–rotor interaction of
// coaxial and tandem pairs, in hover and forward flight (trimmed collective, flapping balanced on the hinge); with elastic
// blades the free wake is the coupled DUST–MBDyn run (preCICE), in hover.

const CASES = [['hover', 'Hover'], ['cyclic', 'Cyclic'], ['forward', 'Forward'], ['ground_resonance', 'Ground resonance']];
const CASE_NOTES = {
  hover: 'Thrust, torque, coning and the natural flap and lag frequencies at the hover collective.',
  cyclic: 'A cyclic pitch step at the hover collective: flapping per degree of cyclic and its phase lag.',
  forward: 'Trimmed collective at the forward speed of the rotor head: thrust, power, longitudinal and lateral flapping.',
  ground_resonance: 'Hub on the landing-gear springs (body frequency and damping of the support), pushed once: does the body–lag motion decay?',
};
const WAKES = [['momentum', 'Momentum inflow'], ['dust', 'DUST free wake']];
const WAKE_NOTES = {
  momentum: 'MBDyn rotor inflow element: uniform momentum inflow, each rotor of a pair on its own.',
  dust: 'DUST lifting-line blades with a vortex-particle wake, in hover or forward flight: the collective trimmed to the weight '
    + '(a coaxial pair also balances its torques, a tandem pair shares the thrust), the flapping balanced on the hinge; thrust, '
    + 'torque, flapping and the induced power of each rotor, in hover with the interference of a pair against one rotor alone.',
  dust_mbdyn: 'Elastic blades: the coupled DUST–MBDyn run (preCICE), MBDyn\'s elastic blades on their hinges flown by DUST as lifting lines '
    + 'in its vortex-particle wake, in hover: thrust, torque and induced power of each rotor, coning, tip deflection and twist. '
    + 'The closed-form collective, not trimmed.',
};
const SOLVERS = { momentum: 'MBDyn', dust: 'DUST', dust_mbdyn: 'DUST–MBDyn' };
const PROGRAMS = { momentum: 'mbdyn', dust: 'dust', dust_mbdyn: 'dust_mbdyn' };
const DUST_CASES = { dust: ['hover', 'forward'], dust_mbdyn: ['hover'] };
const CYCLIC_MODES = [['zero', 'Cyclic held at zero'], ['trim', 'Closed-form trim cyclic']];
const CYCLIC_NOTES = {
  zero: 'As the MBDyn forward case: the closed-form flapping a₁, b₁ with the hover cyclic is the reference.',
  trim: 'The closed-form trim cyclic, which levels the tip-path plane with the shaft: DUST shows how much flapping is left.',
};
const COAXIAL_TRIMS = [['torque', 'Thrust and torque balance'], ['thrust', 'Total thrust only']];
const ORANGE = '#FF8533';

const fmt = (x, d = 4) => (x == null ? '—' : formatValue(x, d));

// Elastic blades: tip deflection and twist of the run, and the fan plot of the closed form (Southwell) with the
// frequencies MBDyn measured at the rotor speed.
const CYAN = '#4CC9F0';
const VIOLET = '#B49CFB';
const GREY = '#9AA3AE';
const MODE_STYLE = {
  flap_hinge: [ORANGE, { dash: '2 4' }], flap_1: [ORANGE, {}], flap_2: [ORANGE, { dashed: true }],
  lag_hinge: [CYAN, { dash: '2 4' }], lag_1: [CYAN, {}], torsion_1: [VIOLET, {}],
};

function ElasticBlade({ elastic, mbdyn }) {
  const tip = elastic.tip || {};
  const p = elastic.properties || {};
  const fan = elastic.fan || [];
  const top = fan.length ? fan[fan.length - 1].rpm : 0;
  const round = (x) => Number(x.toPrecision(3));
  const flap = (elastic.modes || []).find((m) => m.key === 'flap_1');
  const series = [
    ...(elastic.modes || []).map((m) => ({ id: m.key, label: m.label.toLowerCase(), color: MODE_STYLE[m.key]?.[0] || GREY, ...MODE_STYLE[m.key]?.[1],
      points: fan.map((row) => ({ x: row.rpm, y: row[m.key] })) })),
    ...[1, 2, 3, 4, 5].map((n) => ({ id: `rev${n}`, label: n === 1 ? '1–5/rev' : '', color: GREY, width: 1, dash: '3 5',
      points: [{ x: 0, y: 0 }, { x: top, y: n * top / 60 }] })),
  ];
  const estimated = (key) => (p.estimated || []).includes(key) ? ' (estimated)' : '';
  return <section aria-label="Elastic blade" className="flex flex-col gap-3">
    <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
      <Metric label="Tip deflection, flap" value={tip.tip_flap_m == null ? '—' : formatValue(tip.tip_flap_m * 1000, 3)} unit="mm"
        sub={tip.tip_flap_pct_radius == null ? '' : `${formatValue(tip.tip_flap_pct_radius, 2)} % R · up positive`} />
      <Metric label="Tip deflection, lag" value={tip.tip_lag_m == null ? '—' : formatValue(tip.tip_lag_m * 1000, 3)} unit="mm" sub="lagging positive" />
      <Metric label="Tip twist" value={tip.tip_twist_deg == null ? '—' : formatValue(tip.tip_twist_deg, 2)} unit="°" sub="nose up positive" />
      <Metric label="First elastic flap" value={fmt(mbdyn?.flap_elastic_per_rev, 3)} unit="/rev" sub={flap ? `Southwell ${formatValue(flap.rotating_per_rev, 3)} /rev` : ''} />
    </dl>
    {fan.length > 1 && <LineChart title="Fan plot: blade frequencies against rotor speed" unit="Hz" xLabel="rotor speed rpm" legend
      xDomain={[0, top]} xTicks={[0, round(elastic.rpm), round(top)]} series={series}
      markers={(elastic.measured || []).map((m) => ({ x: m.rpm, y: m.frequency_hz, color: MODE_STYLE[m.key]?.[0] || GREY, label: `${m.label}, MBDyn` }))} />}
    <p className="m-0 text-xs text-nv-muted">Lines: closed form (Southwell); dots: MBDyn at the rotor speed. Flapwise EI {formatValue(p.flap_stiffness_nm2, 3)} N·m²{estimated('flap_stiffness_nm2')},
      chordwise EI {formatValue(p.lag_stiffness_nm2, 3)} N·m²{estimated('lag_stiffness_nm2')}, GJ {formatValue(p.torsion_stiffness_nm2, 3)} N·m²{estimated('torsion_stiffness_nm2')},
      {' '}{formatValue(p.mass_per_length_kg_m, 3)} kg/m, {p.elements} beam elements, damping {formatValue((p.damping_ratio ?? 0) * 100, 2)} %.</p>
  </section>;
}

export default function RotorHeadMbdyn({ simulationId, body, onNavigate }) {
  const saved = body?.config?.rotor_head?.mbdyn || {};
  const [options, setOptions] = useState({ case: 'hover', cyclic_deg: [0, 2], revolutions: null, wake: 'momentum', ...saved });
  const [integrations, setIntegrations] = useState(null);
  const [result, setResult] = useState(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');

  useEffect(() => {
    let live = true;
    request('/v1/integrations').then((all) => { if (live) setIntegrations(all.filter((c) => ['mbdyn', 'dust', 'dust_mbdyn'].includes(c.adapter_id))); }).catch(() => { if (live) setIntegrations([]); });
    // the latest MBDyn run of this version is kept with the section runs
    if (simulationId) request(`/v2/simulations/${simulationId}/drone/runs`).then((runs) => { if (live && runs.rotor_head_mbdyn) setResult((r) => r || runs.rotor_head_mbdyn.result); }).catch(() => {});
    return () => { live = false; };
  }, [simulationId]);

  const set = (key, value) => setOptions((o) => ({ ...o, [key]: value }));
  const run = async () => {
    setBusy(true); setError('');
    try {
      const config = { ...body.config, rotor_head: { ...(body.config.rotor_head || {}), mbdyn: options } };
      setResult(await request(`/v2/simulations/${simulationId}/drone/rotor_head_mbdyn`, { ...body, config }));
    } catch (e) { setError(e.message); } finally { setBusy(false); }
  };
  const wake = options.wake || 'momentum';
  // with elastic blades the free wake runs coupled: DUST–MBDyn through preCICE
  const elastic = body?.config?.rotor_head?.blade_structure?.model === 'elastic';
  const level = wake === 'dust' && elastic ? 'dust_mbdyn' : wake;
  const solver = SOLVERS[level];
  const program = PROGRAMS[level];
  const layout = body?.config?.vehicle?.configuration;
  const dustCases = DUST_CASES[level];
  const configured = integrations && integrations.some((c) => c.adapter_id === program);
  const resultSolver = SOLVERS[result?.solver] || 'MBDyn';
  const gr = result?.ground_resonance;

  return <section aria-label="Aeroelastic check · MBDyn" className="flex flex-col gap-3 rounded-lg border border-nv-line p-4">
    <header className="flex flex-wrap items-baseline justify-between gap-2">
      <h3 className="m-0 text-[14px] font-semibold text-nv-ink-strong">Aeroelastic check · MBDyn</h3>
      <span className="text-xs text-nv-muted">multibody time-domain run, external program (GPL 2.1)</span>
    </header>
    {integrations && !configured && <Notice tone="info" action={onNavigate && <Button onClick={() => onNavigate('settings')}>Open Settings</Button>}>
      {solver} is not configured: add {level === 'dust_mbdyn' ? <>the coupled DUST–MBDyn launcher (<code>dust_mbdyn</code>)</> : <>the <code>{program}</code> executable</>} in Settings → Integrations to run {level === 'dust_mbdyn' ? 'elastic blades in the free wake' : wake === 'dust' ? 'the free-wake check' : 'the aeroelastic check'}.</Notice>}
    <div className="flex flex-col gap-2">
      <Segmented label="Rotor wake" value={wake} options={WAKES} onChange={(v) => setOptions((o) => ({ ...o, wake: v, case: v === 'dust' && !DUST_CASES[elastic ? 'dust_mbdyn' : 'dust'].includes(o.case) ? 'hover' : o.case }))} />
      <p className="m-0 text-xs text-nv-muted">{WAKE_NOTES[level]}</p>
      <Segmented label="MBDyn case" value={options.case} options={CASES.map(([id, name]) => { const off = dustCases != null && !dustCases.includes(id); return [id, name, off, off ? (level === 'dust' ? 'The DUST free wake runs hover and forward flight' : 'The coupled DUST–MBDyn run is in hover') : undefined]; })} onChange={(v) => set('case', v)} wrap />
      <p className="m-0 text-xs text-nv-muted">{CASE_NOTES[options.case]}</p>
      {level === 'dust' && options.case === 'forward' && <>
        <Segmented label="Cyclic in forward flight" value={options.cyclic_mode || 'zero'} options={CYCLIC_MODES} onChange={(v) => set('cyclic_mode', v)} />
        <p className="m-0 text-xs text-nv-muted">{CYCLIC_NOTES[options.cyclic_mode || 'zero']}</p>
      </>}
      {level === 'dust' && layout === 'coaxial' && <Segmented label="Coaxial trim" value={options.coaxial_trim || 'torque'} options={COAXIAL_TRIMS} onChange={(v) => set('coaxial_trim', v)} />}
      {options.case === 'cyclic' && <div className="grid gap-2 md:grid-cols-2">
        <NumberInput label="Cyclic θ₁c" unit="°" value={options.cyclic_deg?.[0] ?? 0} onChange={(v) => set('cyclic_deg', [v ?? 0, options.cyclic_deg?.[1] ?? 0])} />
        <NumberInput label="Cyclic θ₁s" unit="°" value={options.cyclic_deg?.[1] ?? 0} onChange={(v) => set('cyclic_deg', [options.cyclic_deg?.[0] ?? 0, v ?? 0])} />
      </div>}
      <NumberInput label="Revolutions" unit="rev" value={options.revolutions} placeholder={wake === 'dust' ? (options.case === 'forward' ? '8' : '12') : options.case === 'ground_resonance' ? '30' : '8'}
        onChange={(v) => set('revolutions', v == null ? null : Math.round(v))} />
      <div className="flex items-center gap-3">
        <Button variant="primary" disabled={busy || !configured || !simulationId} onClick={run}>{busy ? `${solver} running…` : `Run ${solver}`}</Button>
        {busy && <span role="status" className="text-xs text-nv-muted">{level === 'dust_mbdyn' ? 'Several minutes or more: DUST and MBDyn take every step together, about as long as the rigid free-wake run' : wake === 'dust' ? 'Several minutes per DUST run; the trim continues the run a few times, and a pair in hover also runs one rotor alone' : 'From seconds to a few minutes, depending on the revolutions'}</span>}
      </div>
    </div>
    {error && <Notice tone="err" role="alert">{error}</Notice>}
    {result && <>
      {result.comparison?.length > 0 && <table className="w-full border-collapse text-[12.5px]">
        <caption className="pb-2 text-left text-[13px] font-medium text-nv-ink-strong">{resultSolver} against the closed form · {CASES.find(([id]) => id === result.case)?.[1]}{result.solver === 'dust' ? ' · free wake' : result.solver === 'dust_mbdyn' ? ' · free wake, elastic blades' : ''}</caption>
        <thead><tr className="text-nv-muted">{['Quantity', resultSolver, 'Closed form', 'Difference'].map((x) => <th key={x} scope="col" className="py-1 text-right font-normal first:text-left">{x}</th>)}</tr></thead>
        <tbody>{result.comparison.map((row) => <tr key={row.key} className="border-t border-nv-line">
          <th scope="row" className="py-1.5 text-left font-normal">{row.label} <span className="text-nv-muted">{row.unit}</span></th>
          <td className="py-1.5 text-right font-mono">{fmt(row.value ?? row.mbdyn)}</td><td className="py-1.5 text-right font-mono">{fmt(row.closed_form)}</td>
          <td className={`py-1.5 text-right font-mono ${Math.abs(row.difference_pct ?? 0) > 10 ? 'text-nv-warn-ink' : ''}`}>{row.difference_pct == null ? '—' : `${formatValue(row.difference_pct, 2)} %`}</td></tr>)}</tbody>
      </table>}
      {result.elastic && <ElasticBlade elastic={result.elastic} mbdyn={result.mbdyn} />}
      {gr && <>
        <Notice tone={gr.stable ? 'ok' : 'err'}>{gr.stable ? 'Ground resonance: stable' : 'Ground resonance: UNSTABLE'} · growth rate {fmt(gr.growth_rate_1_s, 3)} 1/s
          {gr.damping_ratio != null && ` · damping ratio ${formatValue(gr.damping_ratio * 100, 3)} %`}{gr.body_response_hz != null && ` · body at ${formatValue(gr.body_response_hz, 3)} Hz`}</Notice>
        {gr.body_time_s?.length > 1 && <LineChart title="Body (hub) displacement after the push" unit="m" xLabel="time s"
          xDomain={[gr.body_time_s[0], gr.body_time_s[gr.body_time_s.length - 1]]}
          xTicks={[gr.body_time_s[0], gr.body_time_s[gr.body_time_s.length - 1]]}
          series={[{ id: 'body', label: 'body displacement', color: ORANGE, points: gr.body_time_s.map((t, i) => ({ x: t, y: gr.body_amplitude_m[i] })) }]} />}
      </>}
      {result.notes?.length > 0 && <ul className="m-0 flex list-disc flex-col gap-1 pl-4 text-xs text-nv-muted">{result.notes.map((n) => <li key={n}>{n}</li>)}</ul>}
    </>}
  </section>;
}
