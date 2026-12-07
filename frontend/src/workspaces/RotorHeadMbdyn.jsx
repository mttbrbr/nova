import { useEffect, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Button, Notice, Segmented } from '../ui/controls.jsx';
import { NumberInput } from './sectionKit.jsx';

// The aeroelastic check of the rotor head with MBDyn (GPL 2.1, installed independently and run as an external program
// from Settings → Integrations): hover, a cyclic step, forward flight or ground resonance, next to the closed form.

const CASES = [['hover', 'Hover'], ['cyclic', 'Cyclic'], ['forward', 'Forward'], ['ground_resonance', 'Ground resonance']];
const CASE_NOTES = {
  hover: 'Thrust, torque, coning and the natural flap and lag frequencies at the hover collective.',
  cyclic: 'A cyclic pitch step at the hover collective: flapping per degree of cyclic and its phase lag.',
  forward: 'The hover collective at the forward speed of the rotor head: longitudinal and lateral flapping.',
  ground_resonance: 'Hub on the landing-gear springs (body frequency and damping of the support), pushed once: does the body–lag motion decay?',
};
const ORANGE = '#FF8533';

const fmt = (x, d = 4) => (x == null ? '—' : formatValue(x, d));

export default function RotorHeadMbdyn({ simulationId, body, onNavigate }) {
  const saved = body?.config?.rotor_head?.mbdyn || {};
  const [options, setOptions] = useState({ case: 'hover', cyclic_deg: [0, 2], revolutions: null, ...saved });
  const [integrations, setIntegrations] = useState(null);
  const [result, setResult] = useState(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');

  useEffect(() => {
    let live = true;
    request('/v1/integrations').then((all) => { if (live) setIntegrations(all.filter((c) => c.adapter_id === 'mbdyn')); }).catch(() => { if (live) setIntegrations([]); });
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
  const configured = integrations && integrations.length > 0;
  const gr = result?.ground_resonance;

  return <section aria-label="Aeroelastic check · MBDyn" className="flex flex-col gap-3 rounded-lg border border-nv-line p-4">
    <header className="flex flex-wrap items-baseline justify-between gap-2">
      <h3 className="m-0 text-[14px] font-semibold text-nv-ink-strong">Aeroelastic check · MBDyn</h3>
      <span className="text-xs text-nv-muted">multibody time-domain run, external program (GPL 2.1)</span>
    </header>
    {integrations && !configured && <Notice tone="info" action={onNavigate && <Button onClick={() => onNavigate('settings')}>Open Settings</Button>}>
      MBDyn is not configured: add the <code>mbdyn</code> executable in Settings → Integrations to run the aeroelastic check.</Notice>}
    <div className="flex flex-col gap-2">
      <Segmented label="MBDyn case" value={options.case} options={CASES} onChange={(v) => set('case', v)} wrap />
      <p className="m-0 text-xs text-nv-muted">{CASE_NOTES[options.case]}</p>
      {options.case === 'cyclic' && <div className="grid gap-2 md:grid-cols-2">
        <NumberInput label="Cyclic θ₁c" unit="°" value={options.cyclic_deg?.[0] ?? 0} onChange={(v) => set('cyclic_deg', [v ?? 0, options.cyclic_deg?.[1] ?? 0])} />
        <NumberInput label="Cyclic θ₁s" unit="°" value={options.cyclic_deg?.[1] ?? 0} onChange={(v) => set('cyclic_deg', [options.cyclic_deg?.[0] ?? 0, v ?? 0])} />
      </div>}
      <NumberInput label="Revolutions" unit="rev" value={options.revolutions} placeholder={options.case === 'ground_resonance' ? '30' : '8'}
        onChange={(v) => set('revolutions', v == null ? null : Math.round(v))} />
      <div className="flex items-center gap-3">
        <Button variant="primary" disabled={busy || !configured || !simulationId} onClick={run}>{busy ? 'MBDyn running…' : 'Run MBDyn'}</Button>
        {busy && <span role="status" className="text-xs text-nv-muted">From seconds to a few minutes, depending on the revolutions</span>}
      </div>
    </div>
    {error && <Notice tone="err" role="alert">{error}</Notice>}
    {result && <>
      {result.comparison?.length > 0 && <table className="w-full border-collapse text-[12.5px]">
        <caption className="pb-2 text-left text-[13px] font-medium text-nv-ink-strong">MBDyn against the closed form · {CASES.find(([id]) => id === result.case)?.[1]}</caption>
        <thead><tr className="text-nv-muted">{['Quantity', 'MBDyn', 'Closed form', 'Difference'].map((x) => <th key={x} scope="col" className="py-1 text-right font-normal first:text-left">{x}</th>)}</tr></thead>
        <tbody>{result.comparison.map((row) => <tr key={row.key} className="border-t border-nv-line">
          <th scope="row" className="py-1.5 text-left font-normal">{row.label} <span className="text-nv-muted">{row.unit}</span></th>
          <td className="py-1.5 text-right font-mono">{fmt(row.mbdyn)}</td><td className="py-1.5 text-right font-mono">{fmt(row.closed_form)}</td>
          <td className={`py-1.5 text-right font-mono ${Math.abs(row.difference_pct ?? 0) > 10 ? 'text-nv-warn-ink' : ''}`}>{row.difference_pct == null ? '—' : `${formatValue(row.difference_pct, 2)} %`}</td></tr>)}</tbody>
      </table>}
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
