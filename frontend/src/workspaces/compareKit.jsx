import { GitCompare, Loader2, X } from 'lucide-react';
import { useCallback, useEffect, useMemo, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import { Popover } from '../ui/controls.jsx';

// "Compare with" inside a section: other versions of the project overlaid on this page's own charts (dashed) and their
// headline numbers next to this version's, with the change. The results are the ones stored with each version
// (GET /v2/simulations/{id}/{section}/runs); a version without one can compute it with its own saved inputs.

export const COMPARE_LIMIT = 3;
const COLORS = ['#C4CAD2', '#8C95A1', '#626B77'];
const DASHES = ['6 4', '2 3', '10 3 2 3'];
// the choice follows the project from section to section (and survives the page remounting with the version)
const chosenByProject = new Map();
const listeners = new Set();
const remember = (projectId, ids) => { chosenByProject.set(projectId, ids); listeners.forEach((fn) => fn()); };

const byVersion = (a, b) => String(b.version || '').localeCompare(String(a.version || ''), undefined, { numeric: true });

// select(runs): the result to compare from what /runs returned (default: the run of `action`)
export function useSectionCompare({ context, section, action, computable = true, select = null }) {
  const projectId = context?.project?.id;
  const currentId = context?.simulation?.id;
  const [versions, setVersions] = useState([]);
  const [, setTick] = useState(0);
  const [runs, setRuns] = useState({});  // simulation id -> runs of this section (null while loading)
  const [computing, setComputing] = useState(null);
  const [error, setError] = useState('');
  useEffect(() => { const fn = () => setTick((t) => t + 1); listeners.add(fn); return () => listeners.delete(fn); }, []);
  useEffect(() => {
    if (!projectId) { setVersions([]); return undefined; }
    let live = true;
    request(`/v2/projects/${projectId}/simulations`).then((items) => {
      if (live) setVersions(items.filter((s) => s.id !== currentId && s.version).sort(byVersion));
    }).catch(() => {});
    return () => { live = false; };
  }, [projectId, currentId]);
  const chosen = (chosenByProject.get(projectId) || []).filter((id) => versions.some((v) => v.id === id));
  const key = chosen.join(',');
  const fetchRuns = useCallback((id) => request(`/v2/simulations/${id}/${section}/runs`)
    .then((out) => setRuns((r) => ({ ...r, [id]: out || {} }))).catch(() => setRuns((r) => ({ ...r, [id]: {} }))), [section]);
  useEffect(() => {
    chosen.forEach((id) => { if (!(id in runs)) { setRuns((r) => ({ ...r, [id]: null })); fetchRuns(id); } });
    // runs is the cache being filled here
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [key, fetchRuns]);
  const toggle = (id) => {
    const next = chosen.includes(id) ? chosen.filter((x) => x !== id) : [...chosen, id].slice(-COMPARE_LIMIT);
    remember(projectId, next);
  };
  // compute the missing result of another version with that version's own saved section inputs
  const compute = async (id) => {
    setComputing(id); setError('');
    try {
      const record = await request(`/v2/simulations/${id}/${section}`);
      await request(`/v2/simulations/${id}/${section}/${action}`, { config: record.config });
      await fetchRuns(id);
    } catch (e) { setError(e.message); } finally { setComputing(null); }
  };
  const others = useMemo(() => chosen.map((id, i) => {
    const v = versions.find((x) => x.id === id);
    const stored = runs[id];
    return { id, version: v?.version, name: v?.name, color: COLORS[i], dash: DASHES[i], loading: stored === null || stored === undefined,
      result: (select ? select(stored) : stored?.[action]?.result) || null };
    // select is a stable reader given inline by the page
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }), [chosen, versions, runs, action]);
  return { versions, chosen, toggle, others, compute, computing, error, active: others.length > 0, computable, currentVersion: context?.simulation?.version || '' };
}

// The header control: a button naming the compared versions, a panel to pick up to three.
export function CompareControl({ compare }) {
  const { versions, chosen, toggle, others } = compare;
  const label = others.length ? `Compare with ${others.map((o) => `v${o.version}`).join(', ')}` : 'Compare with…';
  return <Popover label="Compare with versions" align="right" width="w-80" trigger={({ ref, open, toggle: flip }) => <button ref={ref} type="button" aria-expanded={open}
    aria-label={label} onClick={flip} disabled={!versions.length} title={versions.length ? undefined : 'No other version yet: New version, in the version menu, makes one'}
    className={`nv-ease inline-flex h-[34px] items-center gap-2 rounded-[7px] border px-3 text-[13px] disabled:cursor-not-allowed disabled:opacity-40 ${others.length ? 'border-nv-edge-strong bg-nv-raised text-nv-ink-strong' : 'border-nv-edge text-nv-ink hover:bg-nv-hover'}`}>
    <GitCompare size={14} aria-hidden="true" />{others.length ? <>Compare with {others.map((o) => <span key={o.id} className="inline-flex items-center gap-1 font-mono text-xs">
      <svg width="16" height="4" aria-hidden="true"><line x1="0" y1="2" x2="16" y2="2" stroke={o.color} strokeWidth="2" strokeDasharray={o.dash} /></svg>v{o.version}</span>)}</> : 'Compare with…'}
  </button>}>
    <div className="flex flex-col gap-1 p-2">
      <p className="m-0 px-2 pb-1.5 pt-1 text-xs text-nv-muted">Other versions of the project, overlaid dashed on this page. Up to {COMPARE_LIMIT}.</p>
      {versions.map((v) => {
        const on = chosen.includes(v.id);
        return <label key={v.id} className="nv-ease flex cursor-pointer items-center gap-2.5 rounded-md px-2 py-1.5 text-[13px] hover:bg-nv-active">
          <input type="checkbox" className="accent-nv-accent" checked={on} onChange={() => toggle(v.id)} />
          <span className="w-14 font-mono text-xs text-nv-reference">v{v.version}</span><span className="min-w-0 flex-1 truncate">{v.name}</span>
        </label>;
      })}
    </div>
  </Popover>;
}

// A chart's series with the compared versions added: the copies of the series `id` of this version (picked from each other
// version's result) drawn dashed in grey tones; this version's series get its label so the legend reads v… against v….
export function withCompare(compare, series, id, pick) {
  if (!compare?.active) return series;
  const mine = series.map((s) => s.id === id && !s.label ? { ...s, label: `v${compare.currentVersion || 'this'}` } : s);
  const others = compare.others.filter((o) => o.result).map((o) => {
    let points = [];
    try { points = pick(o.result) || []; } catch { points = []; }
    return { id: `${id}-${o.id}`, label: `v${o.version}`, color: o.color, dashed: true, dash: o.dash, points };
  }).filter((s) => s.points.length);
  return [...mine, ...others];
}

// This version's headline numbers against the compared versions: value and change. rows: [label, pick(result), unit, digits?, scale?]
export function CompareTable({ compare, result, version, rows, runLabel = 'Compute' }) {
  if (!compare?.active) return null;
  const value = (r, [, pick, , , scale = 1]) => { try { const v = pick(r); return v == null || !Number.isFinite(Number(v)) ? null : Number(v) * scale; } catch { return null; } };
  return <section aria-label="Compared versions" className="nv-rise shrink-0 overflow-x-auto rounded-lg border border-nv-line">
    {compare.error && <p className="m-0 border-b border-nv-line px-4 py-2 text-xs text-nv-err-ink">{compare.error}</p>}
    <table className="w-full min-w-[520px] border-collapse text-[13px]">
      <thead><tr className="text-left text-xs text-nv-muted">
        <th scope="col" className="px-4 py-2 font-medium">Version</th>
        {rows.map(([label, , unit]) => <th key={label} scope="col" className="px-4 py-2 text-right font-medium">{label}{unit && <span className="font-normal"> [{unit}]</span>}</th>)}
      </tr></thead>
      <tbody>
        <tr className="border-t border-nv-line"><th scope="row" className="px-4 py-2 text-left font-normal">
          <span className="inline-flex items-center gap-2"><svg width="18" height="4" aria-hidden="true"><line x1="0" y1="2" x2="18" y2="2" stroke="#FF8533" strokeWidth="2" /></svg>
            <span className="font-mono text-xs text-nv-accent">v{version || '—'}</span><span className="text-nv-muted">this version</span></span></th>
          {rows.map((row) => { const v = result ? value(result, row) : null; return <td key={row[0]} className="px-4 py-2 text-right font-mono">{v == null ? '—' : formatValue(v, row[3] || 4)}</td>; })}
        </tr>
        {compare.others.map((o) => <tr key={o.id} className="border-t border-nv-line">
          <th scope="row" className="px-4 py-2 text-left font-normal"><span className="inline-flex items-center gap-2">
            <svg width="18" height="4" aria-hidden="true"><line x1="0" y1="2" x2="18" y2="2" stroke={o.color} strokeWidth="2" strokeDasharray={o.dash} /></svg>
            <span className="font-mono text-xs text-nv-reference">v{o.version}</span><span className="max-w-[160px] truncate text-nv-muted">{o.name}</span>
            <button type="button" aria-label={`Stop comparing with v${o.version}`} onClick={() => compare.toggle(o.id)} className="nv-ease grid h-5 w-5 place-items-center rounded text-nv-muted hover:bg-nv-hover hover:text-nv-ink"><X size={12} aria-hidden="true" /></button></span></th>
          {o.loading ? <td colSpan={rows.length} className="px-4 py-2 text-right text-xs text-nv-muted">Reading…</td>
            : !o.result ? <td colSpan={rows.length} className="px-4 py-2 text-right text-xs text-nv-muted">not computed for this version{!compare.computable && ': open it from the version menu to compute it'}
              {compare.computable && <button type="button" disabled={compare.computing != null} onClick={() => compare.compute(o.id)}
                className="nv-ease ml-3 inline-flex items-center gap-1.5 rounded-md border border-nv-edge px-2 py-0.5 font-sans text-xs text-nv-reference hover:bg-nv-hover disabled:opacity-40">
                {compare.computing === o.id && <Loader2 size={12} className="animate-spin" aria-hidden="true" />}{compare.computing === o.id ? 'Computing…' : `${runLabel} v${o.version}`}</button>}</td>
            : rows.map((row) => {
              const v = value(o.result, row), mine = result ? value(result, row) : null;
              const change = v != null && mine != null && mine !== 0 ? (v - mine) / Math.abs(mine) * 100 : null;
              return <td key={row[0]} className="px-4 py-2 text-right font-mono">{v == null ? '—' : formatValue(v, row[3] || 4)}
                {change != null && Math.abs(change) >= 0.05 && <span className="ml-1.5 text-[11px] text-nv-muted" title={`v${o.version} against this version`}>{change > 0 ? '+' : ''}{formatValue(change, 2)} %</span>}</td>;
            })}
        </tr>)}
      </tbody>
    </table>
  </section>;
}
