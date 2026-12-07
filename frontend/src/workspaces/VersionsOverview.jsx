import { useEffect, useMemo, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import StageLayout, { StageTitle } from '../shell/StageLayout.jsx';
import { Notice, Section } from '../ui/controls.jsx';

// The versions of the open project side by side: one headline value per section (the last stored result of each version)
// and the inputs that differ from the baseline. A cell opens that section with that version; an empty cell offers to
// compute it there.
const ranked = (row, ids) => {
  const values = ids.map((id) => row.values[id]).filter((v) => v != null);
  if (!row.better || values.length < 2 || Math.max(...values) === Math.min(...values)) return null;
  return row.better === 'high' ? Math.max(...values) : Math.min(...values);
};
const show = (value) => value == null ? '—' : typeof value === 'number' ? formatValue(value, 4)
  : Array.isArray(value) ? value.join(', ') : String(value);

export default function VersionsOverview({ projectId, currentId, onOpenCell }) {
  const [data, setData] = useState(null);
  const [error, setError] = useState('');
  const [hidden, setHidden] = useState([]);
  const [baseline, setBaseline] = useState(null);
  const [mode, setMode] = useState('values');
  useEffect(() => {
    if (!projectId) return undefined;
    let current = true;
    setData(null); setError('');
    request(`/v2/projects/${projectId}/overview`).then((out) => { if (current) setData(out); }).catch((e) => { if (current) setError(e.message); });
    return () => { current = false; };
  }, [projectId]);
  const versions = useMemo(() => (data?.versions || []).filter((v) => !hidden.includes(v.id)), [data, hidden]);
  const ids = versions.map((v) => v.id);
  const base = versions.find((v) => v.id === baseline) || versions[0];

  if (!projectId) return <div className="mx-auto mt-16 max-w-xl p-6"><Notice tone="info">Open a project to compare its versions; runs of different projects
    are compared under Runs across projects.</Notice></div>;
  const delta = (row, id) => {
    const value = row.values[id], ref = row.values[base?.id];
    if (value == null || ref == null || id === base?.id) return null;
    return ref === 0 ? null : (value - ref) / Math.abs(ref) * 100;
  };
  const cell = (row, version) => {
    const value = row.values[version.id];
    if (value == null) return <button type="button" className="rounded-md border border-nv-edge px-2 py-0.5 font-sans text-xs text-nv-reference hover:bg-nv-hover"
      onClick={() => onOpenCell(version.id, row.section)} title={`Open ${row.section_label} with v${version.version} to compute it`}>Compute</button>;
    const best = ranked(row, ids);
    const change = delta(row, version.id);
    const tone = best != null && value === best ? 'text-nv-ok-ink' : 'text-nv-ink';
    return <button type="button" className={`font-mono hover:underline ${tone}`} title={`Open ${row.section_label} with v${version.version}`}
      onClick={() => onOpenCell(version.id, row.section)}>
      {mode === 'change' && version.id !== base?.id ? (change == null ? '—' : `${change > 0 ? '+' : ''}${formatValue(change, 3)} %`) : show(value)}
      {mode === 'values' && change != null && Math.abs(change) >= 0.05 && <span className="ml-1.5 text-[11px] text-nv-muted">{change > 0 ? '+' : ''}{formatValue(change, 2)} %</span>}
    </button>;
  };

  return <StageLayout inputsLabel="Versions in the overview" contentLabel="Overview of the versions"
    inputs={<>
      <StageTitle title="Versions" detail="Each cell is the last result of that section for that version." />
      <Section title={`Versions · ${data?.versions?.length ?? '…'}`}>
        {(data?.versions || []).map((v) => <label key={v.id} className="flex items-center gap-2.5 text-[13px]">
          <input type="checkbox" className="accent-nv-accent" checked={!hidden.includes(v.id)}
            onChange={(e) => { const on = e.target.checked; setHidden((list) => on ? list.filter((id) => id !== v.id) : [...list, v.id]); }} />
          <span className="font-mono text-xs text-nv-reference">v{v.version || '—'}</span>
          <span className="min-w-0 flex-1 truncate">{v.name}{v.id === currentId && <span className="text-nv-muted"> · open</span>}</span>
          {base?.id === v.id ? <span className="rounded border border-nv-edge px-1.5 text-[11px] text-nv-muted">baseline</span>
            : <button type="button" className="text-xs text-nv-muted hover:text-nv-ink" onClick={() => setBaseline(v.id)}>baseline</button>}
        </label>)}
      </Section>
      <Section title="Show">
        {[['values', 'Values'], ['change', 'Change from the baseline']].map(([id, label]) => <label key={id} className="flex items-center gap-2.5 text-[13px]">
          <input type="radio" name="overview-mode" className="accent-nv-accent" checked={mode === id} onChange={() => setMode(id)} />{label}</label>)}
      </Section>
    </>}
    content={<>
      {error && <Notice tone="err" role="alert">{error}</Notice>}
      {!data && !error && <p className="m-0 text-[13px] text-nv-muted">Reading the results of the versions…</p>}
      {data && !data.versions.length && <Notice tone="info">This project has no saved version yet: the first run of the rotor creates it.</Notice>}
      {data && data.versions.length === 1 && <Notice tone="info">One version so far. New version, in the version menu of the header, copies it so a change can be compared here.</Notice>}
      {data && versions.length > 0 && <>
        <div className="overflow-x-auto"><table aria-label="Versions by section" className="min-w-[560px] border-collapse text-[13px]">
          <thead><tr className="text-left text-xs text-nv-muted">
            <th scope="col" className="pb-2.5 font-medium">Section · quantity</th>
            {versions.map((v) => <th key={v.id} scope="col" className="px-4 pb-2.5 text-right font-medium">
              <span className="font-mono">v{v.version || '—'}</span>{v.id === base?.id && <span className="ml-1.5 text-nv-muted">baseline</span>}
              <span className="block truncate font-normal">{v.name}</span></th>)}
          </tr></thead>
          <tbody>{data.rows.map((row) => <tr key={`${row.section}-${row.label}`} className="border-t border-nv-line">
            <th scope="row" className="py-2.5 pr-4 text-left font-normal"><span className="font-semibold">{row.section_label}</span> · {row.label}
              {row.unit && <span className="text-nv-muted"> [{row.unit}]</span>}</th>
            {versions.map((v) => <td key={v.id} className="px-4 text-right">{cell(row, v)}</td>)}
          </tr>)}</tbody>
        </table></div>
        <section aria-labelledby="overview-inputs" className="flex flex-col gap-2.5">
          <h2 id="overview-inputs" className="m-0 text-[14px] font-semibold">What differs between the versions</h2>
          {data.inputs.length ? <div className="overflow-x-auto"><table aria-label="Differing inputs" className="min-w-[560px] border-collapse text-[12.5px]">
            <thead><tr className="text-left text-xs text-nv-muted"><th scope="col" className="pb-2 font-medium">Input</th>
              {versions.map((v) => <th key={v.id} scope="col" className="px-4 pb-2 text-right font-mono font-medium">v{v.version || '—'}</th>)}</tr></thead>
            <tbody>{data.inputs.map((row) => <tr key={row.label} className="border-t border-nv-line">
              <th scope="row" className="py-2 pr-4 text-left font-normal">{row.label}</th>
              {versions.map((v) => <td key={v.id} className={`px-4 text-right font-mono ${v.id !== base?.id && JSON.stringify(row.values[v.id]) !== JSON.stringify(row.values[base?.id]) ? 'text-nv-accent' : ''}`}>{show(row.values[v.id])}</td>)}
            </tr>)}</tbody>
          </table></div> : <p className="m-0 text-[13px] text-nv-muted">The versions have the same inputs.</p>}
          {data.inputs_total > data.inputs.length && <p className="m-0 text-xs text-nv-muted">Showing {data.inputs.length} of {data.inputs_total} differing inputs.</p>}
        </section>
      </>}
    </>} />;
}
