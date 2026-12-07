import { Flag, Plus, RotateCcw, X } from 'lucide-react';
import { useEffect, useRef, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { MenuItem, Metric, Popover, Segmented } from '../ui/controls.jsx';
import { NumberInput, configKey } from './sectionKit.jsx';
import { CompareTable, withCompare } from './compareKit.jsx';

// Dynamics of a wind turbine (HAWT): the pitch controller (PI by hand or from the bandwidth, LQR from weights or with
// Q, R and K given entry by entry), the yaw control (off, deadband or PI, for the winds that turn) and the response to a
// list of reference winds. The controller design (gains,
// margins, poles) follows every change at once; with "Re-run as I tune" the ticked winds are simulated again and the
// previous response stays dashed, so the effect of a change is seen directly.

const ORANGE = '#FF8533';
const CYAN = '#4CC9F0';
const VIOLET = '#B49CFB';
const GREY = '#9AA3AE';
const BEFORE = { color: '#8C95A1', dash: '6 4' };
const RPM = 30 / Math.PI;
const ticks = (lo, hi) => [lo, (lo + hi) / 2, hi];
const LIVE_KEY = 'nova.windDynamics.live';

export const WIND_KINDS = [['step', 'Step'], ['eog', 'IEC extreme operating gust (EOG)'], ['coherent_gust', 'IEC coherent gust with direction change (ECD)'],
  ['edc', 'IEC extreme direction change (EDC)'], ['direction_step', 'Direction step'], ['turbulence', 'Turbulence (IEC NTM / ETM)'], ['ramp', 'Ramp'],
  ['sine', 'Sine'], ['table', 'Wind table (pasted)']];
const DURATION = { step: 60, eog: 40, coherent_gust: 50, edc: 120, direction_step: 120, turbulence: 300, ramp: 60, sine: 60, table: null };
const TURN = [[1, 'Clockwise'], [-1, 'Anticlockwise']];
const turn = (w) => (w.sign === -1 ? '−' : '+');
const field = 'h-8 w-full min-w-0 rounded-md border border-nv-edge bg-nv-chrome px-2 font-mono text-[12.5px] text-nv-ink focus:border-nv-accent focus:outline-none';

const auto = (value, empty) => (value == null ? empty : formatValue(value, 3));
export function windSummary(w) {
  switch (w.kind) {
    case 'step': return `${auto(w.from_m_s, '0.85 × rated')} → ${auto(w.to_m_s, '1.35 × rated')} m/s at ${formatValue(w.at_s ?? 10, 3)} s`;
    case 'ramp': return `${auto(w.from_m_s, '0.6 × rated')} → ${auto(w.to_m_s, '1.6 × rated')} m/s in ${formatValue(w.over_s ?? 30, 3)} s`;
    case 'sine': return `${auto(w.speed_m_s, '1.3 × rated')} ± ${formatValue(w.amplitude_m_s ?? 1, 3)} m/s, ${formatValue(w.frequency_hz ?? 0.1, 3)} Hz`;
    case 'eog': return `at ${w.speed_m_s == null ? 'rated + 2' : formatValue(w.speed_m_s, 3)} m/s`;
    case 'coherent_gust': return `${w.speed_m_s == null ? 'rated − 2' : formatValue(w.speed_m_s, 3)} + ${formatValue(w.amplitude_m_s ?? 15, 3)} m/s in ${formatValue(w.rise_s ?? 10, 3)} s`
      + (w.with_direction === false ? '' : `, turns ${turn(w)}720°/V`);
    case 'edc': return `${turn(w)}θe at ${w.speed_m_s == null ? 'rated' : formatValue(w.speed_m_s, 3)} m/s, ${formatValue(w.at_s ?? 10, 3)} s`;
    case 'direction_step': return `${formatValue(w.change_deg ?? 30, 3)}° at ${w.speed_m_s == null ? '0.9 × rated' : formatValue(w.speed_m_s, 3)} m/s, ${formatValue(w.at_s ?? 10, 3)} s`;
    case 'turbulence': return `${w.model || 'NTM'} at ${w.speed_m_s == null ? 'rated + 3' : formatValue(w.speed_m_s, 3)} m/s · ${formatValue(w.duration_s ?? 300, 3)} s · seed ${w.seed ?? 1}`;
    case 'table': return `${(w.times || []).length} points${w.directions ? ' with directions' : ''}`;
    default: return w.kind;
  }
}
const kindLabel = (kind) => (WIND_KINDS.find(([k]) => k === kind)?.[1] || kind);

// The cases of a result; a run stored before the reference winds holds one step
export function casesOf(result) {
  if (!result) return [];
  if (result.cases) return result.cases;
  const v = result.values || {};
  return [{ id: 'step', kind: 'step', label: `Step ${formatValue(v.wind_start_m_s, 3)} → ${formatValue(v.wind_end_m_s, 3)} m/s`, series: result.series || [],
    values: { overshoot_pct: v.rotor_speed_overshoot_pct, settling_s: v.settling_time_s, peak_power_pct: v.max_power_ratio != null ? v.max_power_ratio * 100 : null,
      speed_error_max_pct: null, pitch_rate_max_deg_s: null, speed_std_pct: null } }];
}

// ------------------------------------------------------------------ design and live re-run

export function useDynamicsTuning({ simulationId, config, active, hasResult, shownKey, onPreview }) {
  const [design, setDesign] = useState(null);
  const [designError, setDesignError] = useState('');
  const [previewing, setPreviewing] = useState(false);
  const [live, setLiveState] = useState(() => { try { return localStorage.getItem(LIVE_KEY) !== 'off'; } catch { return true; } });
  const setLive = (on) => { setLiveState(on); try { localStorage.setItem(LIVE_KEY, on ? 'on' : 'off'); } catch { /* private mode */ } };
  const key = config ? configKey({ dynamics: config.dynamics, power: config.power, site: config.site }) : '';
  const fullKey = config ? configKey(config) : '';
  const latest = useRef(0);
  const preview = useRef(onPreview);
  preview.current = onPreview;
  useEffect(() => {
    if (!active || !config || !simulationId) return undefined;
    const ticket = ++latest.current;
    const timer = setTimeout(() => {
      request(`/v2/simulations/${simulationId}/wind/dynamics_design`, { config })
        .then((out) => { if (ticket === latest.current) { setDesign(out); setDesignError(''); } })
        .catch((e) => { if (ticket === latest.current) setDesignError(e.message); });
    }, 300);
    return () => clearTimeout(timer);
    // config is read through key
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [active, simulationId, key]);
  const run = useRef(0);
  useEffect(() => {
    if (!active || !live || !hasResult || !config || !simulationId || !shownKey || shownKey === fullKey) return undefined;
    const ticket = ++run.current;
    const timer = setTimeout(() => {
      setPreviewing(true);
      request(`/v2/simulations/${simulationId}/wind/dynamics_preview`, { config })
        .then((out) => { if (ticket === run.current) preview.current?.(out, fullKey); })
        .catch((e) => { if (ticket === run.current) setDesignError(e.message); })
        .finally(() => { if (ticket === run.current) setPreviewing(false); });
    }, 700);
    return () => clearTimeout(timer);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [active, live, hasResult, simulationId, fullKey, shownKey]);
  return { design, designError, live, setLive, previewing };
}

// ------------------------------------------------------------------ sheet

export function GainInput({ label, unit, value, reference, onChange, max }) {
  const shown = value == null ? '' : String(Number(Number(value).toPrecision(5)));
  const [text, setText] = useState(shown);
  useEffect(() => { setText(shown); }, [shown]);
  const top = max || (reference ? reference * 4 : 1);
  return <div className="flex flex-col gap-1">
    <label className="grid grid-cols-[52px_minmax(0,1fr)_76px_64px] items-center gap-2 text-[12.5px] text-nv-muted">{label}
      <input type="range" aria-label={`${label} slider`} min="0" max={top} step={top / 200} value={value ?? 0}
        onChange={(e) => onChange(Number(e.target.value))} className="accent-[#FF8533]" />
      <input aria-label={label} inputMode="decimal" className={field} value={text} onChange={(e) => setText(e.target.value)}
        onBlur={() => { const n = Number(text.trim()); if (text.trim() !== '' && Number.isFinite(n) && n >= 0) onChange(n); else setText(shown); }} />
      <span className="text-[11.5px]">{unit}</span></label>
    {reference != null && <p className="m-0 pl-[60px] text-[11.5px] text-nv-muted">from the bandwidth: <span className="font-mono">{formatValue(reference, 4)}</span>
      {value != null && Math.abs(value - reference) > 1e-9 * Math.max(1, reference) && <button type="button" onClick={() => onChange(reference)}
        className="ml-2 text-nv-reference underline decoration-dotted underline-offset-2 hover:text-nv-ink">reset</button>}</p>}
  </div>;
}

export function Cell({ label, value, manual, onCommit }) {
  const shown = value == null ? '' : String(Number(Number(value).toPrecision(5)));
  const [text, setText] = useState(shown);
  useEffect(() => { setText(shown); }, [shown]);
  return <input aria-label={label} inputMode="decimal" value={text} onChange={(e) => setText(e.target.value)}
    onBlur={() => { const n = Number(text.trim()); if (text.trim() !== '' && Number.isFinite(n)) { if (n !== value) onCommit(n); } else setText(shown); }}
    onKeyDown={(e) => { if (e.key === 'Enter') e.currentTarget.blur(); }}
    className={`h-7 w-full min-w-0 rounded border bg-nv-chrome px-1.5 text-right font-mono text-[11.5px] focus:border-nv-accent focus:outline-none ${manual ? 'border-nv-accent/60 text-nv-ink-strong' : 'border-nv-edge text-nv-reference'}`} />;
}

const SHORT = ['Ω', 'β', '∫Ω'];

// A matrix of the design: the values in use, each cell editable; the first edit copies the weights' matrix and changes
// that entry (the mirror entry too: Q stays symmetric); "Use the weights" goes back.
export function MatrixEditor({ name, value, manual, symmetric, labels, onChange }) {
  if (!value) return null;
  const n = value.length;
  const commit = (i, j, x) => {
    const next = value.map((row) => row.slice());
    next[i][j] = x;
    if (symmetric) next[j][i] = x;
    onChange(next);
  };
  return <div className="flex flex-col gap-1.5">
    <div className="flex items-center gap-2 text-[12.5px]"><span className="font-medium text-nv-ink">{name}</span>
      <span className="text-[11.5px] text-nv-muted">{manual ? 'given by hand' : 'from the weights'}</span><span className="flex-1" />
      {manual && <button type="button" onClick={() => onChange(null)} className="inline-flex items-center gap-1 text-[11.5px] text-nv-reference hover:text-nv-ink">
        <RotateCcw size={11} aria-hidden="true" />Use the weights</button>}</div>
    <div className="grid gap-1" style={{ gridTemplateColumns: `28px repeat(${n}, minmax(0, 1fr))` }}>
      <span />{labels.map((l) => <span key={l} className="text-center font-mono text-[11px] text-nv-muted">{l}</span>)}
      {value.map((row, i) => <div key={labels[i]} className="contents">
        <span className="self-center font-mono text-[11px] text-nv-muted">{labels[i]}</span>
        {row.map((x, j) => <Cell key={labels[j]} label={`${name} ${labels[i]} ${labels[j]}`} value={x} manual={manual} onCommit={(v) => commit(i, j, v)} />)}
      </div>)}
    </div>
  </div>;
}

function WindEditor({ wind: w, onChange }) {
  const set = (key, value) => onChange({ ...w, [key]: value });
  const tableText = (w.times || []).map((t, i) => `${t} ${w.values?.[i] ?? ''}${w.directions ? ` ${w.directions[i] ?? ''}` : ''}`).join('\n');
  const [text, setText] = useState(tableText);
  const turns = w.kind === 'edc' || (w.kind === 'coherent_gust' && w.with_direction !== false);
  return <div className="flex flex-col gap-2 border-t border-nv-line px-2.5 pb-3 pt-2.5">
    {(w.kind === 'step' || w.kind === 'ramp') && <>
      <NumberInput label="From" unit="m/s" value={w.from_m_s ?? null} onChange={(x) => set('from_m_s', x)} placeholder={w.kind === 'step' ? '0.85 × rated' : '0.6 × rated'} />
      <NumberInput label="To" unit="m/s" value={w.to_m_s ?? null} onChange={(x) => set('to_m_s', x)} placeholder={w.kind === 'step' ? '1.35 × rated' : '1.6 × rated'} />
      {w.kind === 'ramp' && <NumberInput label="Over" unit="s" value={w.over_s ?? 30} onChange={(x) => set('over_s', x)} />}
    </>}
    {['sine', 'eog', 'coherent_gust', 'edc', 'direction_step', 'turbulence'].includes(w.kind) && <NumberInput label="Mean wind" unit="m/s" value={w.speed_m_s ?? null}
      onChange={(x) => set('speed_m_s', x)} placeholder={{ sine: '1.3 × rated', eog: 'rated + 2', coherent_gust: 'rated − 2', edc: 'rated', direction_step: '0.9 × rated', turbulence: 'rated + 3' }[w.kind]} />}
    {w.kind === 'coherent_gust' && <label className="flex items-center gap-2 text-[12.5px] text-nv-ink"><input type="checkbox" className="accent-nv-accent"
      checked={w.with_direction !== false} onChange={(e) => set('with_direction', e.target.checked)} />With its direction change (720°/V)</label>}
    {turns && <Segmented label="Turn" value={w.sign === -1 ? -1 : 1} onChange={(x) => set('sign', x)} options={TURN} size="sm" />}
    {w.kind === 'direction_step' && <NumberInput label="Direction change" unit="°" value={w.change_deg ?? 30} onChange={(x) => set('change_deg', x)} />}
    {w.kind === 'sine' && <>
      <NumberInput label="Amplitude" unit="m/s" value={w.amplitude_m_s ?? 1} onChange={(x) => set('amplitude_m_s', x)} />
      <NumberInput label="Frequency" unit="Hz" value={w.frequency_hz ?? 0.1} onChange={(x) => set('frequency_hz', x)} />
    </>}
    {w.kind === 'coherent_gust' && <>
      <NumberInput label="Rise" unit="m/s" value={w.amplitude_m_s ?? 15} onChange={(x) => set('amplitude_m_s', x)} />
      <NumberInput label="Rise time" unit="s" value={w.rise_s ?? 10} onChange={(x) => set('rise_s', x)} />
    </>}
    {w.kind === 'turbulence' && <>
      <Segmented label="Turbulence model" value={w.model || 'NTM'} onChange={(x) => set('model', x)} options={[['NTM', 'Normal (NTM)'], ['ETM', 'Extreme (ETM)']]} size="sm" />
      <NumberInput label="Seed" unit="" value={w.seed ?? 1} onChange={(x) => set('seed', x == null ? 1 : Math.round(x))} />
    </>}
    {['step', 'ramp', 'eog', 'coherent_gust', 'edc', 'direction_step'].includes(w.kind) && <NumberInput label="Starts at" unit="s" value={w.at_s ?? 10} onChange={(x) => set('at_s', x)} />}
    {w.kind !== 'table' && <NumberInput label="Duration" unit="s" value={w.duration_s ?? DURATION[w.kind]} onChange={(x) => set('duration_s', x)} />}
    {w.kind === 'table' && <label className="flex flex-col gap-1 text-[12.5px] text-nv-muted">Time [s], speed [m/s] and, if it turns, direction [°], one row per line
      <textarea aria-label="Wind table" rows={6} value={text} onChange={(e) => setText(e.target.value)} placeholder={'0 9\n10 13 0\n20 12 20'}
        onBlur={() => {
          const rows = text.split(/\n+/).map((l) => l.trim().split(/[\s,;\t]+/).map(Number)).filter((r) => r.length >= 2 && r.every(Number.isFinite));
          const directions = rows.length && rows.every((r) => r.length >= 3) ? rows.map((r) => r[2]) : null;
          onChange({ ...w, times: rows.map((r) => r[0]), values: rows.map((r) => r[1]), directions });
        }} className="min-h-[96px] rounded-md border border-nv-edge bg-nv-chrome p-2 font-mono text-[12px] text-nv-ink focus:border-nv-accent focus:outline-none" /></label>}
    {['eog', 'coherent_gust', 'edc'].includes(w.kind) && <p className="m-0 text-[11.5px] text-nv-muted">
      {{ eog: 'IEC 61400-1 ed. 3, eq. 16, with the turbine class and turbulence category of the site (System).',
        coherent_gust: 'IEC 61400-1 ed. 3 ECD: the speed rises by 15 m/s and the direction turns by 720°/V (180° below 4 m/s), both over the rise time.',
        edc: 'IEC 61400-1 ed. 3 EDC: θe = 4 arctan(σ₁ / (V (1 + 0.1 D/Λ₁))) over 6 s, with the turbulence category of the site (System).' }[w.kind]}</p>}
  </div>;
}

function WindList({ winds, onChange }) {
  const [open, setOpen] = useState(null);
  const update = (i, next) => onChange(winds.map((w, k) => (k === i ? next : w)));
  const add = (kind) => {
    const id = `${kind}-${Date.now().toString(36)}`;
    onChange([...winds, { id, kind, enabled: true, ...(DURATION[kind] ? { duration_s: DURATION[kind] } : { times: [0, 10, 20], values: [9, 13, 12] }) }]);
    setOpen(id);
  };
  return <div className="flex flex-col gap-2">
    <ul aria-label="Reference winds" className="m-0 flex list-none flex-col overflow-hidden rounded-lg border border-nv-line p-0">
      {winds.map((w, i) => <li key={w.id || i} className={`nv-ease ${i ? 'border-t border-nv-line' : ''} ${open === w.id ? 'bg-nv-panel' : ''}`}>
        <div className="flex items-center gap-2 px-2.5 py-2">
          <input type="checkbox" aria-label={`Simulate ${kindLabel(w.kind)}`} checked={w.enabled !== false} onChange={(e) => update(i, { ...w, enabled: e.target.checked })} className="accent-nv-accent" />
          <button type="button" aria-expanded={open === w.id} onClick={() => setOpen(open === w.id ? null : w.id)} className="min-w-0 flex-1 text-left">
            <span className={`block truncate text-[12.5px] ${w.enabled === false ? 'text-nv-muted' : 'text-nv-ink'}`}>{kindLabel(w.kind)}</span>
            <span className="block truncate font-mono text-[11px] text-nv-muted">{windSummary(w)}</span></button>
          <button type="button" aria-label={`Remove ${kindLabel(w.kind)}`} onClick={() => onChange(winds.filter((_, k) => k !== i))}
            className="nv-ease grid h-6 w-6 place-items-center rounded text-nv-muted hover:bg-nv-hover hover:text-nv-ink"><X size={13} aria-hidden="true" /></button>
        </div>
        {open === w.id && <WindEditor wind={w} onChange={(next) => update(i, next)} />}
      </li>)}
      {!winds.length && <li className="px-3 py-3 text-xs text-nv-muted">No reference wind: add one.</li>}
    </ul>
    <Popover label="Add a reference wind" width="w-80" trigger={({ ref, open: shown, toggle }) => <button ref={ref} type="button" aria-expanded={shown} onClick={toggle}
      className="nv-ease inline-flex h-8 items-center gap-1.5 self-start rounded-md border border-nv-edge px-2.5 text-[12.5px] text-nv-ink hover:bg-nv-hover"><Plus size={13} aria-hidden="true" />Add wind</button>}>
      {(close) => <div className="flex flex-col p-1">{WIND_KINDS.map(([kind, label]) => <MenuItem key={kind} onClick={() => { add(kind); close(); }}>{label}</MenuItem>)}</div>}
    </Popover>
    <p className="m-0 text-[11.5px] text-nv-muted">Winds that turn (EDC, ECD, direction step, a table with directions) move the nacelle through the yaw control.
      Extreme shear (EWS), the skewed wake and tower or blade motion need the aeroelastic turbine of the Workflow.</p>
  </div>;
}

function yawSummary(yaw) {
  const rate = formatValue(yaw.rate_deg_s ?? 0.5, 3);
  switch (yaw.strategy || 'deadband') {
    case 'off': return 'off · nacelle fixed';
    case 'pi': return `PI · up to ${rate} °/s`;
    default: return `deadband · ${formatValue(yaw.threshold_deg ?? 8, 3)}° over ${formatValue(yaw.averaging_s ?? 30, 3)} s · ${rate} °/s`;
  }
}

// The sheet sections of the Dynamics view
export function dynamicsSections({ d, setDynamics, design }) {
  const set = (key, value) => setDynamics({ ...d, [key]: value });
  const lqr = d.lqr || {};
  const setLqr = (key, value) => set('lqr', { ...lqr, [key]: value });
  const advanced = lqr.advanced || {};
  const setAdvanced = (key, value) => setLqr('advanced', { ...advanced, [key]: value });
  const isLqr = d.architecture === 'lqr';
  const manualGains = d.gains === 'manual';
  const pi = design?.pi;
  const L = design?.lqr;
  const winds = d.winds || [];
  const ticked = winds.filter((w) => w.enabled !== false).length;
  const manualK = advanced.K || [];
  const setK = (wind, K) => setAdvanced('K', K == null ? manualK.filter((e) => Math.abs(e.wind_m_s - wind) > 1e-6)
    : [...manualK.filter((e) => Math.abs(e.wind_m_s - wind) > 1e-6), { wind_m_s: wind, K }]);
  const anyManual = advanced.Q != null || advanced.R != null || manualK.length > 0;
  const yaw = d.yaw || {};
  const yawStrategy = yaw.strategy || 'deadband';
  const setYaw = (key, value) => set('yaw', { ...yaw, [key]: value });
  return [
    { id: 'controller', label: 'Controller', summary: isLqr ? `LQR · ${lqr.tuning === 'goal' ? 'one knob' : 'weights'}${anyManual ? ' · matrices by hand' : ''}`
      : `pitch PI · ${manualGains ? 'gains by hand' : 'from the bandwidth'}`, content: <>
      <Segmented label="Architecture" value={isLqr ? 'lqr' : 'pi'} onChange={(x) => set('architecture', x)} options={[['pi', 'Baseline PI'], ['lqr', 'LQR']]} />
      {!isLqr && <>
        <Segmented label="PI gains" value={manualGains ? 'manual' : 'bandwidth'} size="sm"
          onChange={(x) => setDynamics({ ...d, gains: x, ...(x === 'manual' && d.kp_deg_per_rpm == null && pi ? { kp_deg_per_rpm: pi.kp_bandwidth_deg_per_rpm, ki_deg_per_rpm_s: pi.ki_bandwidth_deg_per_rpm_s } : {}) })}
          options={[['bandwidth', 'From bandwidth'], ['manual', 'Manual gains']]} />
        {manualGains ? <>
          <GainInput label="K_P" unit="°/rpm" value={d.kp_deg_per_rpm ?? pi?.kp_bandwidth_deg_per_rpm ?? null} reference={pi?.kp_bandwidth_deg_per_rpm} onChange={(x) => set('kp_deg_per_rpm', x)} />
          <GainInput label="K_I" unit="°/(rpm·s)" value={d.ki_deg_per_rpm_s ?? pi?.ki_bandwidth_deg_per_rpm_s ?? null} reference={pi?.ki_bandwidth_deg_per_rpm_s} onChange={(x) => set('ki_deg_per_rpm_s', x)} />
        </> : <>
          <NumberInput label="Pitch-loop bandwidth" unit="rad/s" value={d.pitch_bandwidth_rad_s ?? 0.6} onChange={(x) => set('pitch_bandwidth_rad_s', x)} />
          <NumberInput label="Damping ratio" unit="" value={d.damping_ratio ?? 0.7} onChange={(x) => set('damping_ratio', x)} />
          {pi && <p className="m-0 font-mono text-[11.5px] text-nv-muted">K_P {formatValue(pi.kp_deg_per_rpm, 4)} °/rpm · K_I {formatValue(pi.ki_deg_per_rpm_s, 4)} °/(rpm·s)</p>}
        </>}
        <NumberInput label="Linearised at" unit="m/s" value={d.design_wind_m_s ?? null} onChange={(x) => set('design_wind_m_s', x)} placeholder="1.35 × rated" />
        <p className="m-0 text-xs text-nv-muted">Gains from the rotor linearised above rated (Jonkman et al. 2009), or given by hand; one gain over the whole
          range (no scheduling). The torque follows the kΩ² law up to the rated torque.</p>
      </>}
      {isLqr && <>
        <Segmented label="LQR tuning" value={lqr.tuning === 'goal' ? 'goal' : 'weights'} onChange={(x) => setLqr('tuning', x)} size="sm"
          options={[['goal', 'One knob'], ['weights', 'Weights']]} />
        {lqr.tuning === 'goal' && <label className="grid grid-cols-[132px_minmax(0,1fr)_48px] items-center gap-2 text-[12.5px] text-nv-muted">Smooth ↔ tight
          <input aria-label="LQR tuning knob" type="range" min="0" max="1" step="0.05" value={lqr.goal_tuning ?? 0.5} onChange={(e) => setLqr('goal_tuning', Number(e.target.value))} className="accent-[#FF8533]" />
          <span className="font-mono text-xs">{formatValue(lqr.goal_tuning ?? 0.5, 2)}</span></label>}
        <p className="m-0 text-xs text-nv-muted">Largest value you accept for each quantity (Bryson): Q = 1/max². A smaller maximum, tighter control of it.
          {lqr.tuning === 'goal' ? ' The knob scales the speed maxima tenfold either way.' : ''}</p>
        <NumberInput label="Speed error" unit="rpm" value={lqr.speed_error_rpm ?? null} onChange={(x) => setLqr('speed_error_rpm', x)}
          placeholder={L ? `${formatValue(L.speed_error_rpm / (L.goal_factor || 1), 3)} (2 %)` : '2 % of rated'} />
        <NumberInput label="Speed integral" unit="rpm·s" value={lqr.integral_rpm_s ?? null} onChange={(x) => setLqr('integral_rpm_s', x)}
          placeholder={L ? `${formatValue(L.integral_rpm_s / (L.goal_factor || 1), 3)} (1 %)` : '1 % of rated'} />
        <NumberInput label="Pitch deviation" unit="°" value={lqr.pitch_deg ?? null} onChange={(x) => setLqr('pitch_deg', x)} placeholder="not weighted" />
        <NumberInput label="Pitch command" unit="°" value={lqr.pitch_command_deg ?? 2} onChange={(x) => setLqr('pitch_command_deg', x)} />
        <label className="flex flex-col gap-1 text-[12.5px] text-nv-muted">Designed at [m/s]
          <input aria-label="LQR design wind speeds" className={field} defaultValue={(lqr.design_winds_m_s || []).join(', ')} key={(lqr.design_winds_m_s || []).join(',')}
            placeholder={L ? L.points.map((p) => formatValue(p.wind_m_s, 3)).join(', ') : '1.05 … 2.2 × rated'}
            onBlur={(e) => { const list = e.target.value.split(/[\s,;]+/).map(Number).filter((x) => Number.isFinite(x) && x > 0); setLqr('design_winds_m_s', list.length ? list : null); }} /></label>
        <label className="flex items-center gap-2 text-[12.5px] text-nv-ink"><input type="checkbox" className="accent-nv-accent" checked={lqr.compare_baseline !== false}
          onChange={(e) => setLqr('compare_baseline', e.target.checked)} />Also fly the baseline PI and overlay it</label>
        <p className="m-0 text-xs text-nv-muted">States: rotor speed and pitch, with integral action on the speed; scheduled on the wind speed between the design points.</p>
      </>}
    </> },
    ...(isLqr ? [{ id: 'advanced', label: 'Advanced · Q, R and K', summary: anyManual ? 'entries given by hand' : 'from the weights', tone: anyManual ? 'warn' : 'ok', content: <>
      <p className="m-0 text-xs text-nv-muted">Every entry of the weighting matrices and of the gains. States x = [Ω rotor speed rad/s, β pitch °, ∫Ω rad], input u = pitch
        command °, u = u₀ − K x. An edited entry is kept; the others follow the weights.</p>
      {!L ? <p className="m-0 text-xs text-nv-muted">Computing the design…</p> : <>
        <MatrixEditor name="Q" value={L.Q} manual={L.Q_manual} symmetric labels={SHORT} onChange={(m) => setAdvanced('Q', m)} />
        <p className="m-0 -mt-1 text-[11.5px] text-nv-muted">The Ω–∫Ω entry does not change K: 2 Ω ∫Ω is the derivative of (∫Ω)², so it only adds a constant to the cost.</p>
        <MatrixEditor name="R" value={L.R} manual={L.R_manual} labels={['u']} onChange={(m) => setAdvanced('R', m)} />
        <div className="flex flex-col gap-1.5">
          <div className="flex items-center gap-2 text-[12.5px]"><span className="font-medium text-nv-ink">K</span>
            <span className="text-[11.5px] text-nv-muted">per design point; edited rows skip the Riccati solution</span></div>
          <div className="grid grid-cols-[44px_repeat(3,minmax(0,1fr))_20px] items-center gap-1">
            <span className="font-mono text-[11px] text-nv-muted">m/s</span>{SHORT.map((l) => <span key={l} className="text-center font-mono text-[11px] text-nv-muted">{l}</span>)}<span />
            {L.points.map((p) => <div key={p.wind_m_s} className="contents">
              <span className={`font-mono text-[11.5px] ${p.manual ? 'text-nv-accent' : 'text-nv-muted'}`}>{formatValue(p.wind_m_s, 3)}</span>
              {p.K.map((k, j) => <Cell key={SHORT[j]} label={`K ${formatValue(p.wind_m_s, 3)} m/s ${SHORT[j]}`} value={k} manual={p.manual}
                onCommit={(v) => setK(p.wind_m_s, p.K.map((x, i) => (i === j ? v : x)))} />)}
              {p.manual ? <button type="button" aria-label={`Optimal gains at ${formatValue(p.wind_m_s, 3)} m/s`} title="Back to the optimal gains" onClick={() => setK(p.wind_m_s, null)}
                className="grid h-5 w-5 place-items-center rounded text-nv-muted hover:bg-nv-hover hover:text-nv-ink"><RotateCcw size={11} aria-hidden="true" /></button> : <span />}
            </div>)}
          </div>
        </div>
        {anyManual && <button type="button" onClick={() => setLqr('advanced', { Q: null, R: null, K: null })} className="self-start text-[12px] text-nv-reference underline decoration-dotted underline-offset-2 hover:text-nv-ink">
          Clear every entry given by hand</button>}
      </>}
    </> }] : []),
    { id: 'winds', label: 'Reference winds', summary: `${ticked} of ${winds.length} to simulate`, tone: ticked ? 'ok' : 'warn', content:
      <WindList winds={winds} onChange={(next) => set('winds', next)} /> },
    { id: 'yaw', label: 'Yaw control', summary: yawSummary(yaw), content: <>
      <Segmented label="Yaw strategy" value={yawStrategy} onChange={(x) => setYaw('strategy', x)} options={[['off', 'Off'], ['deadband', 'Deadband'], ['pi', 'PI']]} />
      {yawStrategy !== 'off' && <NumberInput label="Yaw rate" unit="°/s" value={yaw.rate_deg_s ?? 0.5} onChange={(x) => setYaw('rate_deg_s', x)} />}
      {yawStrategy === 'deadband' && <>
        <NumberInput label="Start above" unit="°" value={yaw.threshold_deg ?? 8} onChange={(x) => setYaw('threshold_deg', x)} />
        <NumberInput label="Averaged over" unit="s" value={yaw.averaging_s ?? 30} onChange={(x) => setYaw('averaging_s', x)} />
        <NumberInput label="Stop below" unit="°" value={yaw.stop_deg ?? 1} onChange={(x) => setYaw('stop_deg', x)} />
      </>}
      {yawStrategy === 'pi' && <>
        <NumberInput label="Yaw K_P" unit="1/s" value={yaw.kp_per_s ?? 0.05} onChange={(x) => setYaw('kp_per_s', x)} />
        <NumberInput label="Yaw K_I" unit="1/s²" value={yaw.ki_per_s2 ?? 0.002} onChange={(x) => setYaw('ki_per_s2', x)} />
      </>}
      <p className="m-0 text-xs text-nv-muted">{{
        off: 'The nacelle stays where it starts: the rotor keeps the misalignment of every turn of the wind.',
        deadband: 'Yaws at the set rate once the averaged yaw error exceeds the start error, and stops when the error (filtered over 2 s) falls below the stop error, as industrial yaw controllers do.',
        pi: 'The yaw rate follows K_P e + K_I ∫e on the yaw error filtered over 2 s, capped at the yaw rate: it tracks closer but yaws more.' }[yawStrategy]}
        {' '}The rotor sees the wind normal to it, V cos γ.</p>
    </> },
    { id: 'plant', label: 'Plant and actuator', summary: `rigid drivetrain · pitch ${formatValue(d.pitch_actuator_s ?? 0.1, 2)} s, ${formatValue(d.pitch_rate_deg_s ?? 8, 3)} °/s`, content: <>
      <NumberInput label="Rotor inertia" unit="kg·m²" value={d.rotor_inertia_kg_m2 ?? null} onChange={(x) => set('rotor_inertia_kg_m2', x)}
        placeholder={design?.plant ? `${formatValue(design.plant.rotor_inertia_kg_m2, 4)} (layup)` : 'from the structure'} />
      <NumberInput label="Pitch actuator" unit="s" value={d.pitch_actuator_s ?? 0.1} onChange={(x) => set('pitch_actuator_s', x)} />
      <NumberInput label="Pitch rate limit" unit="°/s" value={d.pitch_rate_deg_s ?? 8} onChange={(x) => set('pitch_rate_deg_s', x)} />
      <NumberInput label="Fine pitch" unit="°" value={d.pitch_min_deg ?? 0} onChange={(x) => set('pitch_min_deg', x)} />
      <NumberInput label="Feather limit" unit="°" value={d.pitch_max_deg ?? null} onChange={(x) => set('pitch_max_deg', x)} placeholder="table end" />
      <NumberInput label="Torque gain k" unit="N·m·s²" value={d.torque_gain_nms2 ?? null} onChange={(x) => set('torque_gain_nms2', x)}
        placeholder={design?.plant ? `${formatValue(design.plant.torque_gain_optimum_nms2, 4)} (Cp max)` : 'from Cp max'} />
      <p className="m-0 text-xs text-nv-muted">Rigid rotor and drivetrain on the low-speed shaft, quasi-steady Cp(λ, β) from the Rotor section; empty inertia:
        the default blade layup of the Structure section.</p>
    </> },
    { id: 'design-load-cases', label: 'Design load cases', summary: 'in the Workflow', content:
      <p className="m-0 text-xs text-nv-muted">The aeroelastic turbine, the IEC load cases (fatigue and extreme) and OpenFAST run as block workflows: open
        them from the Workflow section templates.</p> },
  ];
}

// ------------------------------------------------------------------ centre

const COLUMNS = [['Speed error max', 'speed_error_max_pct', '%'], ['Overshoot', 'overshoot_pct', '%'], ['Settling', 'settling_s', 's'],
  ['Peak power', 'peak_power_pct', '% rated'], ['Pitch rate max', 'pitch_rate_max_deg_s', '°/s'], ['Speed σ', 'speed_std_pct', '%']];
// shown only when a wind turns, to keep the table light
const YAW_COLUMNS = [['Yaw error max', 'yaw_error_max_deg', '°'], ['Energy loss', 'energy_loss_pct', '%']];
const hasYaw = (c) => c?.values?.yaw_error_max_deg != null;

function ResultsTable({ cases, previous, selected, onSelect, baseline }) {
  const columns = cases.some(hasYaw) ? [...COLUMNS, ...YAW_COLUMNS] : COLUMNS;
  return <div className="shrink-0 overflow-x-auto rounded-lg border border-nv-line">
    <table aria-label="Results by reference wind" className="w-full min-w-[640px] border-collapse text-[12.5px]">
      <thead><tr className="text-right text-xs text-nv-muted"><th scope="col" className="px-3 py-2 text-left font-medium">Wind</th>
        {columns.map(([label, , unit]) => <th key={label} scope="col" className="px-3 py-2 font-medium">{label} <span className="font-normal">[{unit}]</span></th>)}</tr></thead>
      <tbody>{cases.map((c) => {
        const before = previous?.find((p) => p.id === c.id);
        const on = c.id === selected;
        return <tr key={c.id} aria-selected={on} onClick={() => onSelect(c.id)}
          className={`nv-ease cursor-pointer border-t border-nv-line ${on ? 'bg-nv-accent/10' : 'hover:bg-nv-hover'}`}>
          <th scope="row" className="px-3 py-2 text-left font-normal"><button type="button" onClick={(e) => { e.stopPropagation(); onSelect(c.id); }}
            className={`text-left ${on ? 'font-medium text-nv-ink-strong' : 'text-nv-ink'}`}>{c.label}</button></th>
          {columns.map(([label, key]) => {
            const v = c.values?.[key];
            const was = before?.values?.[key];
            const change = v != null && was != null && Math.abs(v - was) > 1e-6 * Math.max(1, Math.abs(was)) ? v - was : null;
            const flag = key === 'pitch_rate_max_deg_s' && c.values?.rate_limited;
            const base = baseline ? c.baseline?.values?.[key] : null;
            return <td key={label} className="px-3 py-2 text-right font-mono tabular-nums">
              <span className={flag ? 'text-nv-warn-ink' : ''}>{v == null ? '—' : formatValue(v, 3)}</span>
              {flag && <Flag size={11} aria-label="at the rate limit" className="ml-1 inline text-nv-warn-ink" />}
              {change != null && <span className={`ml-1.5 text-[11px] ${change < 0 ? 'text-nv-ok-ink' : 'text-nv-warn-ink'}`} title="change from before the last edit">
                {change > 0 ? '+' : '−'}{formatValue(Math.abs(change), 2)}</span>}
              {base != null && <span className="block text-[11px] text-nv-muted">PI {formatValue(base, 3)}</span>}
            </td>;
          })}
        </tr>;
      })}</tbody>
    </table>
  </div>;
}

export function DynamicsCentre({ result, previous, design, compare, context, live, onLive, previewing, rated }) {
  const cases = casesOf(result);
  const [selected, setSelected] = useState(null);
  const current = cases.find((c) => c.id === selected) || cases[0];
  if (!current) return null;
  const before = casesOf(previous).find((c) => c.id === current.id);
  const series = current.series || [];
  const end = series.length ? series[series.length - 1].time_s : 60;
  const base = current.baseline;
  const on = compare?.active;
  const pick = (key, scale = 1) => (o) => (casesOf(o).find((c) => c.id === current.id) || casesOf(o)[0])?.series.map((r) => ({ x: r.time_s, y: r[key] * scale })) || [];
  const chart = (key, scale, color, extra = []) => {
    const mine = { id: key, color, label: on || before || base ? `v${context.version}${result?.architecture === 'lqr' ? ' LQR' : ''}` : undefined, points: series.map((r) => ({ x: r.time_s, y: r[key] * scale })) };
    const more = [...extra,
      ...(before ? [{ id: `${key}-before`, label: 'before the last edit', ...BEFORE, dashed: true, points: before.series.map((r) => ({ x: r.time_s, y: r[key] * scale })) }] : []),
      ...(base ? [{ id: `${key}-pi`, label: 'baseline PI', color: CYAN, dashed: true, points: base.series.map((r) => ({ x: r.time_s, y: r[key] * scale })) }] : [])];
    return withCompare(compare, [mine, ...more], key, pick(key, scale));
  };
  const lqr = result?.architecture === 'lqr';
  // a wind that turns: its direction, the nacelle following it and the yaw error between them
  const turns = series[0]?.wind_direction != null;
  const normal = series[0]?.wind_normal != null;
  const line = (rows, key) => rows.filter((r) => r[key] != null).map((r) => ({ x: r.time_s, y: r[key] }));
  const yawSeries = turns ? withCompare(compare, [
    { id: 'wind_direction', label: 'wind direction', color: CYAN, points: line(series, 'wind_direction') },
    { id: 'nacelle_yaw', label: 'nacelle', color: ORANGE, points: line(series, 'nacelle_yaw') },
    { id: 'yaw_error', label: 'yaw error', color: VIOLET, dashed: true, dash: '4 3', points: line(series, 'yaw_error') },
    ...(before?.series?.[0]?.nacelle_yaw != null ? [{ id: 'nacelle_yaw-before', label: 'nacelle before the last edit', ...BEFORE, dashed: true, points: line(before.series, 'nacelle_yaw') }] : [])],
  'nacelle_yaw', (o) => line((casesOf(o).find((c) => c.id === current.id) || casesOf(o)[0])?.series || [], 'nacelle_yaw')) : [];
  return <>
    <div className="flex flex-wrap items-center gap-3 text-[12.5px] text-nv-muted">
      <span>Response to <b className="font-medium text-nv-ink">{current.label}</b>{cases.length > 1 ? ' · click a row to see another wind' : ''}</span>
      <span className="flex-1" />
      {previewing && <span role="status" className="text-nv-reference">Re-running…</span>}
      <label className="inline-flex items-center gap-2 text-nv-ink"><input type="checkbox" className="accent-nv-accent" checked={live} onChange={(e) => onLive(e.target.checked)} />Re-run as I tune</label>
    </div>
    <ResultsTable cases={cases} previous={casesOf(previous)} selected={current.id} onSelect={setSelected} baseline={lqr} />
    <CompareTable compare={compare} result={current} version={context.version} runLabel="Simulate"
      rows={[['Overshoot', (r) => r.values.overshoot_pct, '%', 3], ['Settling', (r) => r.values.settling_s, 's', 3],
        ['Peak power', (r) => r.values.peak_power_pct, '% rated', 3], ['Pitch rate max', (r) => r.values.pitch_rate_max_deg_s, '°/s', 3]]} />
    {design?.lqr && lqr && <LqrTable lqr={design.lqr} />}
    <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
      <LineChart title="Rotor speed" unit="rpm" xLabel="time s" xDomain={[0, end]} xTicks={ticks(0, end)} legend
        series={chart('rotor_speed', RPM, ORANGE, rated ? [{ id: 'rated', label: 'rated', color: GREY, dashed: true, dash: '2 4', points: [{ x: 0, y: rated }, { x: end, y: rated }] }] : [])} />
      <LineChart title="Pitch" unit="°" xLabel="time s" xDomain={[0, end]} xTicks={ticks(0, end)} legend={Boolean(on || before || base)} series={chart('pitch', 1, VIOLET)} />
      <LineChart title="Electrical power" unit="kW" xLabel="time s" xDomain={[0, end]} xTicks={ticks(0, end)} legend={Boolean(on || before || base)} series={chart('power', 1e-3, ORANGE)} />
      <LineChart title="Wind speed at the rotor" unit="m/s" xLabel="time s" xDomain={[0, end]} xTicks={ticks(0, end)} legend={Boolean(on || normal)}
        series={withCompare(compare, [{ id: 'wind_speed', label: normal ? 'free wind' : undefined, color: CYAN, points: series.map((r) => ({ x: r.time_s, y: r.wind_speed })) },
          ...(normal ? [{ id: 'wind_normal', label: 'normal to the rotor', color: ORANGE, dashed: true, points: line(series, 'wind_normal') }] : [])], 'wind_speed', pick('wind_speed'))} />
      {turns && <LineChart title="Wind direction and nacelle yaw" unit="°" xLabel="time s" xDomain={[0, end]} xTicks={ticks(0, end)} legend series={yawSeries} />}
    </div>
  </>;
}

function LqrTable({ lqr }) {
  return <div className="shrink-0 overflow-x-auto rounded-lg border border-nv-line">
    <table aria-label="LQR gain schedule" className="w-full min-w-[640px] border-collapse text-[12.5px]">
      <caption className="px-3 pt-2.5 text-left text-[12.5px] font-medium text-nv-ink-strong">Gain schedule <span className="font-normal text-nv-muted">· u = u₀ − K x, updated as you tune</span></caption>
      <thead><tr className="text-right text-xs text-nv-muted"><th scope="col" className="px-3 py-2 text-left font-medium">Wind</th>
        <th scope="col" className="px-3 py-2 font-medium">K Ω [°/(rad/s)]</th><th scope="col" className="px-3 py-2 font-medium">K β [–]</th>
        <th scope="col" className="px-3 py-2 font-medium">K ∫Ω [°/rad]</th><th scope="col" className="px-3 py-2 font-medium">Phase margin</th>
        <th scope="col" className="px-3 py-2 font-medium">Damping min</th><th scope="col" className="px-3 py-2 font-medium">Slowest pole</th></tr></thead>
      <tbody>{lqr.points.map((p) => <tr key={p.wind_m_s} className="border-t border-nv-line text-right font-mono tabular-nums">
        <th scope="row" className="px-3 py-2 text-left font-sans font-normal">{formatValue(p.wind_m_s, 3)} m/s{p.manual && <span className="ml-1.5 text-[11px] text-nv-accent">by hand</span>}</th>
        {p.K.map((k, j) => <td key={SHORT[j]} className="px-3 py-2">{formatValue(k, 4)}</td>)}
        <td className={`px-3 py-2 ${p.phase_margin_deg != null && p.phase_margin_deg < 45 ? 'text-nv-warn-ink' : ''}`}>{p.phase_margin_deg == null ? '—' : `${formatValue(p.phase_margin_deg, 3)}°`}</td>
        <td className="px-3 py-2">{formatValue(p.damping_min, 3)}</td>
        <td className={`px-3 py-2 ${p.stable ? '' : 'text-nv-err-ink'}`}>{formatValue(p.slowest_pole_real, 3)}{p.stable ? '' : ' unstable'}</td>
      </tr>)}</tbody>
    </table>
  </div>;
}

// ------------------------------------------------------------------ side: the loop of the controller

export function LoopPanel({ design, error }) {
  if (!design) return error ? <p className="m-0 text-xs text-nv-err-ink">{error}</p> : null;
  const lqr = design.architecture === 'lqr' && design.lqr;
  const at = design.pi?.design_wind_m_s;
  const loop = lqr ? design.lqr.points.reduce((b, p) => (Math.abs(p.wind_m_s - at) < Math.abs(b.wind_m_s - at) ? p : b), design.lqr.points[0]) : design.pi?.loop;
  if (!loop) return null;
  const wind = lqr ? loop.wind_m_s : at;
  const bode = loop.bode || [];
  const lo = Math.log10(bode[0]?.frequency_rad_s || 1e-3), hi = Math.log10(bode.at(-1)?.frequency_rad_s || 100);
  const slowest = loop.poles?.reduce((b, p) => (p.real > b.real ? p : b), loop.poles[0]);
  return <div className="flex flex-col gap-3 rounded-lg border border-nv-line p-3.5">
    <div className="flex items-baseline justify-between"><span className="text-[13px] font-medium text-nv-ink-strong">{lqr ? 'LQR loop' : 'Pitch PI loop'}</span>
      <span className="text-xs text-nv-muted">linearised at {formatValue(wind, 3)} m/s</span></div>
    {error && <p className="m-0 text-xs text-nv-err-ink">{error}</p>}
    <dl className="m-0 grid grid-cols-2 gap-3">
      <Metric size="sm" label="Phase margin" value={loop.phase_margin_deg == null ? '—' : formatValue(loop.phase_margin_deg, 3)} unit="°" sub="keep ≥ 45°" />
      <Metric size="sm" label="Gain margin" value={loop.gain_margin_db == null ? '∞' : formatValue(loop.gain_margin_db, 3)} unit={loop.gain_margin_db == null ? '' : 'dB'} />
      <Metric size="sm" label="Crossover" value={loop.crossover_rad_s == null ? '—' : formatValue(loop.crossover_rad_s, 3)} unit="rad/s" />
      <Metric size="sm" label="Slowest pole" value={slowest ? `${formatValue(slowest.real, 3)}${slowest.imag > 1e-6 ? ` ± ${formatValue(slowest.imag, 3)}j` : ''}` : '—'}
        unit="" sub={loop.stable ? `ζ min ${formatValue(loop.damping_min, 3)}` : 'unstable'} />
    </dl>
    {bode.length > 1 && <>
      <LineChart title="Open loop |L(jω)|" unit="dB" xLabel="rad/s" height={150} xDomain={[lo, hi]} xTicks={[-2, -1, 0, 1, 2].filter((x) => x >= lo && x <= hi)}
        formatXTick={(x) => String(10 ** x)} digits={3}
        series={[{ id: 'm', color: ORANGE, points: bode.map((b) => ({ x: Math.log10(b.frequency_rad_s), y: b.magnitude_db })) },
          { id: 'one', color: GREY, dashed: true, dash: '2 4', points: [{ x: lo, y: 0 }, { x: hi, y: 0 }] }]} />
      <LineChart title="Phase of L(jω)" unit="°" xLabel="rad/s" height={150} xDomain={[lo, hi]} xTicks={[-2, -1, 0, 1, 2].filter((x) => x >= lo && x <= hi)}
        formatXTick={(x) => String(10 ** x)} digits={3}
        series={[{ id: 'p', color: CYAN, points: bode.map((b) => ({ x: Math.log10(b.frequency_rad_s), y: b.phase_deg })) }]} />
    </>}
    <p className="m-0 text-xs text-nv-muted">Loop broken at the pitch command, actuator included; it updates as you tune, before any run.</p>
  </div>;
}
