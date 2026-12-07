import { Lock, MoreHorizontal, Search, Star } from 'lucide-react';
import { useEffect, useMemo, useRef, useState } from 'react';
import { request } from '../backend.js';
import { usePreferences } from '../components/ProjectPicker.jsx';
import { formatValue } from '../lib/blade.js';
import { fullTime, modelName, relativeTime } from '../lib/format.js';
import { togglePinned } from '../lib/preferences.js';
import { PROJECT_TYPES, projectTypeOf } from '../shell/ProjectTypeChooser.jsx';
import { Button, MenuItem, Notice, Popover } from '../ui/controls.jsx';

const PAGE = 40;

function DeleteDialog({ projects, onCancel, onConfirm }) {
  const [typed, setTyped] = useState('');
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const phrase = projects.length === 1 ? projects[0].name : `delete ${projects.length} projects`;
  const records = projects.reduce((sum, item) => sum + item.simulations + item.runs, 0);
  const field = useRef(null);
  useEffect(() => { field.current?.focus(); }, []);
  return <div className="nv-backdrop fixed inset-0 z-50 grid place-items-center bg-black/70 p-6" onKeyDown={(event) => { if (event.key === 'Escape') onCancel(); }}>
    <div role="dialog" aria-modal="true" aria-labelledby="delete-title" className="nv-dialog flex w-full max-w-md flex-col gap-4 rounded-xl border border-nv-err/40 bg-nv-panel p-6">
      <h2 id="delete-title" className="m-0 text-lg">{projects.length === 1 ? `Delete “${projects[0].name}”?` : `Delete ${projects.length} projects?`}</h2>
      <p className="m-0 text-[13px] leading-relaxed text-nv-reference">This removes {projects.length === 1 ? 'the project' : 'the projects'} with {records} simulations and runs from this computer, including their geometry revisions. It cannot be undone; export a .nova first if you may need {projects.length === 1 ? 'it' : 'them'} again.</p>
      <label className="flex flex-col gap-1.5 text-[13px] text-nv-muted">Type <span className="font-mono text-nv-ink">{phrase}</span> to confirm
        <input ref={field} aria-label="Confirmation" value={typed} onChange={(event) => setTyped(event.target.value)}
          className="h-[34px] rounded-md border border-nv-edge bg-nv-chrome px-2.5 text-[13px] text-nv-ink focus:border-nv-err focus:outline-none" /></label>
      {error && <Notice tone="err" role="alert">{error}</Notice>}
      <div className="flex justify-end gap-2"><Button variant="ghost" onClick={onCancel}>Keep</Button>
        <Button variant="danger" disabled={typed !== phrase || busy} onClick={async () => {
          setBusy(true); setError('');
          try { await onConfirm(); } catch (caught) { setError(caught.message); setBusy(false); }
        }}>{busy ? 'Deleting…' : 'Delete permanently'}</Button></div>
    </div>
  </div>;
}

// the headline of the last run: power for a turbine, thrust otherwise
const wind = (row) => ['hawt', 'vawt'].includes(projectTypeOf(row)?.id);
const lastValue = (row) => wind(row) && row.last_result?.power_w != null ? `${formatValue(row.last_result.power_w / 1000, 4)} kW`
  : row.last_result?.thrust_n != null ? `${formatValue(row.last_result.thrust_n, 4)} N` : 'done';

export const TypeTag = ({ row, type }) => {
  const t = type || projectTypeOf(row);
  return t ? <span className="inline-flex h-5 items-center rounded border border-nv-edge px-1.5 text-[11.5px] leading-none text-nv-reference">{t.short}</span> : null;
};

// The project as it stands: open it at its latest version, its headline values (the overview of the versions, the same
// numbers Comparisons shows), and the versions themselves, each one click away.
function ProjectDetail({ row, current, currentSimulationId, onOpen, onResume, onCompareVersions, onExport, onDelete }) {
  const [overview, setOverview] = useState(null);
  const { pinned } = usePreferences();
  useEffect(() => {
    let valid = true;
    setOverview(null);
    request(`/v2/projects/${row.id}/overview`).then((out) => { if (valid) setOverview(out); }).catch(() => { if (valid) setOverview({ versions: [], rows: [] }); });
    return () => { valid = false; };
  }, [row.id]);
  const isPinned = pinned.includes(row.id);
  const versions = [...(overview?.versions || [])].reverse();
  const latest = versions[0];
  const headline = (overview?.rows || []).filter((r) => r.better && latest && r.values[latest.id] != null).slice(0, 2);
  const sections = new Set((overview?.rows || []).map((r) => r.section));
  const computed = new Set((overview?.rows || []).filter((r) => latest && r.values[latest.id] != null).map((r) => r.section));
  const openLabel = current ? 'Back to the project' : latest ? `Open v${latest.version || '—'}` : 'Open';
  return <div className="nv-slide flex flex-col gap-6">
    <div className="flex items-start gap-3">
      <div className="min-w-0 flex-1"><h2 className="m-0 truncate text-xl font-semibold">{row.name}</h2>
        <p className="m-0 mt-2 flex flex-wrap items-center gap-x-2 gap-y-1 text-[12.5px] text-nv-muted"><TypeTag row={row} />
          <span title={fullTime(row.updated_at)}>modified {relativeTime(row.updated_at)}</span>{current && <span className="text-nv-accent-soft">· open now</span>}</p></div>
      <button type="button" aria-label={isPinned ? 'Unpin project' : 'Pin project'} aria-pressed={isPinned} onClick={() => togglePinned(row.id)}
        className={`nv-ease grid h-8 w-8 place-items-center rounded-md hover:bg-nv-hover ${isPinned ? 'text-nv-warn' : 'text-nv-muted hover:text-nv-ink'}`}><Star size={17} fill={isPinned ? 'currentColor' : 'none'} aria-hidden="true" /></button>
      <Popover label="Project actions" align="right" width="w-56" trigger={({ ref, open, toggle }) => <button ref={ref} type="button" aria-label="Project actions" aria-expanded={open} onClick={toggle}
        className="nv-ease grid h-8 w-8 place-items-center rounded-md text-nv-muted hover:bg-nv-hover hover:text-nv-ink"><MoreHorizontal size={18} aria-hidden="true" /></button>}>
        {(close) => <div className="flex flex-col p-1.5">
          <MenuItem onClick={() => { close(); onExport(row); }}>Export .nova</MenuItem>
          <MenuItem className="!text-nv-err-ink" onClick={() => { close(); onDelete([row]); }}>Delete project…</MenuItem>
        </div>}
      </Popover>
    </div>
    <div className="flex flex-wrap gap-2">
      <Button variant="primary" className="min-w-[160px] flex-1" onClick={() => current ? onResume() : onOpen(row.id, latest?.id || null)}>{openLabel}</Button>
      <Button disabled={versions.length < 2} title={versions.length < 2 ? 'Compare needs two versions: New version, in the version menu, makes the next one' : undefined}
        onClick={() => onCompareVersions(row.id)}>Compare versions</Button>
      <Button onClick={() => onExport(row)}>Export</Button>
    </div>
    <dl className="m-0 grid grid-cols-3 gap-4 rounded-[10px] border border-nv-line p-4">
      {overview ? <>
        {headline.map((r) => <div key={r.label} className="nv-fade min-w-0"><dt className="truncate text-xs text-nv-muted" title={`${r.section_label} · ${r.label}`}>{r.label}</dt>
          <dd className="m-0 mt-1.5 font-mono text-lg tabular">{formatValue(r.values[latest.id], 4)}{r.unit && <span className="ml-1 text-xs text-nv-muted">{r.unit}</span>}</dd></div>)}
        {!headline.length && <div className="col-span-2 min-w-0"><dt className="text-xs text-nv-muted">Result</dt>
          <dd className="m-0 mt-1.5 text-[13px] text-nv-reference">{row.last_run_state === 'failed' ? 'The last run failed: open the project to see why.' : row.runs ? 'No finished result yet.' : 'Not run yet: open it and run the rotor.'}</dd></div>}
        {headline.length === 1 && <div />}
        <div className="min-w-0"><dt className="text-xs text-nv-muted">Sections computed</dt>
          <dd className="m-0 mt-1.5 font-mono text-lg tabular">{computed.size}<span className="ml-1 text-xs text-nv-muted">/ {sections.size}</span></dd></div>
      </> : [0, 1, 2].map((i) => <div key={i} className="h-11 animate-pulse rounded-md bg-nv-raised" />)}
    </dl>
    <section aria-labelledby="detail-versions" className="flex flex-col gap-1.5">
      <h3 id="detail-versions" className="m-0 text-[13px] font-semibold">Versions · {overview ? versions.length : row.simulations} {versions.length > 0 && <span className="font-normal text-nv-muted">· click to open</span>}</h3>
      <div className="nv-stagger -mx-2 flex flex-col gap-0.5">{versions.map((v) => {
        const open = current && v.id === currentSimulationId;
        return <button key={v.id} type="button" onClick={() => open ? onResume() : onOpen(row.id, v.id)} aria-label={`Open v${v.version || '—'} ${v.name}`}
          className={`nv-ease flex items-center gap-3 rounded-md px-2 py-2 text-left text-[13px] ${open ? 'bg-nv-hover' : 'hover:bg-nv-raised'}`}>
          <span className={`w-14 shrink-0 font-mono ${v === latest ? 'text-nv-accent' : 'text-nv-reference'}`}>v{v.version || '—'}</span>
          <span className="min-w-0 flex-1 truncate">{v.name}{open && <span className="text-nv-muted"> · open</span>}</span>
          <span className="inline-flex shrink-0 items-center gap-1 text-xs text-nv-muted">{v.locked ? <><Lock size={11} aria-hidden="true" />run</> : 'editable'}</span>
          <span className="w-[72px] shrink-0 text-right text-xs text-nv-muted" title={fullTime(v.updated_at)}>{relativeTime(v.updated_at)}</span>
        </button>;
      })}
      {overview && !versions.length && <p className="m-0 px-2 py-1 text-[13px] text-nv-muted">No version yet: the first run of the rotor creates it.</p>}</div>
    </section>
    <p className="m-0 text-[12.5px] text-nv-muted">{row.runs} run{row.runs === 1 ? '' : 's'}{row.studies ? ` · ${row.studies} stud${row.studies === 1 ? 'y' : 'ies'} and comparisons` : ''}{row.airfoils?.length ? ` · ${row.airfoils.join(', ')}` : ''}</p>
  </div>;
}

function FilterList({ title, items, value, onChange }) {
  return <section aria-label={title} className="flex flex-col gap-0.5">
    <h2 className="m-0 mb-1.5 px-2 text-xs font-medium text-nv-muted">{title}</h2>
    {items.map(([id, label, count]) => <button key={id} type="button" aria-pressed={value === id} onClick={() => onChange(id)}
      className={`nv-ease flex h-8 items-center justify-between gap-2 rounded-md px-2 text-left text-[13px] ${value === id ? 'bg-nv-hover text-nv-ink-strong' : 'text-nv-reference hover:bg-nv-raised'}`}>
      <span className="truncate">{label}</span><span className="font-mono text-xs text-nv-muted">{count}</span></button>)}
  </section>;
}

// Hook rather than component: filters, table and detail fill three different columns.
export default function useProjectsLibrary({ currentProjectId, currentSimulationId, onOpen, onResume, onCompare, onCompareVersions, onExport, onDelete, onCount }) {
  const [index, setIndex] = useState([]);
  const [error, setError] = useState('');
  const [query, setQuery] = useState('');
  const [show, setShow] = useState('all');
  const [sort, setSort] = useState('modified');
  const [kind, setKind] = useState('');
  const [selected, setSelected] = useState([]);
  const [focused, setFocused] = useState(null);
  const [limit, setLimit] = useState(PAGE);
  const [confirm, setConfirm] = useState(null);
  const { pinned } = usePreferences();
  const sentinel = useRef(null);
  const load = () => request('/v2/project-index').then((rows) => { setIndex(rows); onCount?.(rows.length); setError(''); }).catch((caught) => setError(caught.message));
  // Load once on entry; deletions and imports call load() explicitly.
  // eslint-disable-next-line react-hooks/exhaustive-deps
  useEffect(() => { load(); }, []);
  const term = query.trim().toLowerCase();
  const shows = {
    all: () => true, pinned: (row) => pinned.includes(row.id), results: (row) => row.last_result, never: (row) => !row.runs,
  };
  const rows = useMemo(() => index
    .filter(shows[show])
    .filter((row) => !kind || projectTypeOf(row)?.id === kind)
    .filter((row) => !term || [row.name, row.id, projectTypeOf(row)?.short, ...row.airfoils, ...row.models, ...row.models.map(modelName), ...row.simulation_list.map((s) => s.name)].some((value) => value?.toLowerCase().includes(term)))
    .sort((a, b) => sort === 'name' ? a.name.localeCompare(b.name) : sort === 'runs' ? b.runs - a.runs : String(b.updated_at).localeCompare(String(a.updated_at))),
  // eslint-disable-next-line react-hooks/exhaustive-deps
  [index, show, pinned, kind, term, sort]);
  useEffect(() => { setLimit(PAGE); }, [term, show, sort, kind]);
  useEffect(() => {
    if (!sentinel.current) return undefined;
    const observer = new IntersectionObserver(([entry]) => { if (entry.isIntersecting) setLimit((value) => value + PAGE); });
    observer.observe(sentinel.current);
    return () => observer.disconnect();
  }, [rows.length]);
  const focusRow = index.find((row) => row.id === focused) || rows[0];
  const chosen = index.filter((row) => selected.includes(row.id));
  const toggle = (id) => setSelected((list) => list.includes(id) ? list.filter((item) => item !== id) : [...list, id]);
  const remove = async (projects) => {
    await onDelete(projects.map((row) => row.id));
    setConfirm(null); setSelected((list) => list.filter((id) => !projects.some((row) => row.id === id))); setFocused(null);
    await load();
  };
  const byShow = (id) => index.filter(shows[id]).length;
  const byType = (id) => index.filter((row) => projectTypeOf(row)?.id === id).length;
  const filters = <div className="flex flex-col gap-6">
    <FilterList title="Show" value={show} onChange={setShow}
      items={[['all', 'All', index.length], ['pinned', '★ Pinned', byShow('pinned')], ['results', 'With results', byShow('results')], ['never', 'Never run', byShow('never')]]} />
    <FilterList title="Type" value={kind} onChange={setKind}
      items={[['', 'Any type', index.length], ...PROJECT_TYPES.filter((t) => byType(t.id) || kind === t.id).map((t) => [t.id, t.short, byType(t.id)])]} />
  </div>;
  return {
    index,
    filters,
    main: <>
      <div className="flex flex-wrap items-center gap-3">
        <label className="nv-ease flex h-[38px] min-w-[260px] flex-1 items-center gap-2 rounded-md border border-nv-edge bg-nv-chrome px-2.5 focus-within:border-nv-accent">
          <Search size={16} className="text-nv-muted" aria-hidden="true" />
          <input aria-label="Search projects" placeholder="Search name, type, version, airfoil or solver…" value={query} onChange={(event) => setQuery(event.target.value)} className="h-9 min-w-0 flex-1 bg-transparent text-[13px] outline-none" />
        </label>
        <div role="group" aria-label="Sort projects" className="flex items-center gap-1.5"><span className="mr-1 text-[12.5px] text-nv-muted">Sort</span>
          {[['modified', 'Last modified'], ['name', 'Name'], ['runs', 'Most runs']].map(([id, label]) => <button key={id} type="button" aria-pressed={sort === id} onClick={() => setSort(id)}
            className={`nv-ease h-7 rounded-full border px-2.5 text-[12.5px] ${sort === id ? 'border-nv-accent text-nv-ink-strong' : 'border-nv-edge text-nv-reference hover:bg-nv-hover'}`}>{label}</button>)}</div>
        <span className="text-[12.5px] text-nv-muted">{rows.length === index.length ? `${index.length} projects` : `${rows.length} of ${index.length}`}</span>
      </div>
      {error && <Notice tone="err" role="alert">{error}</Notice>}
      {selected.length > 0 && <div role="toolbar" aria-label="Selection actions" className="nv-pop flex flex-wrap items-center gap-2.5 rounded-lg border border-nv-line bg-nv-panel px-3 py-1.5">
        <span className="flex-1">{selected.length} selected</span>
        <Button className="!h-[30px]" disabled={selected.length > 4} title={selected.length > 4 ? 'Compare up to 4 projects' : undefined} onClick={() => onCompare(selected)}>Compare results</Button>
        <Button className="!h-[30px]" onClick={() => chosen.forEach((row) => onExport(row))}>Export .nova</Button>
        <Button variant="danger" className="!h-[30px]" onClick={() => setConfirm(chosen)}>Delete…</Button>
        <Button variant="ghost" className="!h-[30px]" onClick={() => setSelected([])}>Clear</Button>
      </div>}
      <div className="min-h-0 overflow-x-auto">
        <table aria-label="Saved projects" className="w-full min-w-[600px] border-collapse text-[13px]">
          <thead><tr className="text-xs text-nv-muted">
            <th scope="col" className="w-8 pb-2.5 text-left font-medium"><span className="sr-only">Select</span></th><th scope="col" className="w-6 pb-2.5"><span className="sr-only">Pinned</span></th>
            <th scope="col" className="pb-2.5 pl-1 text-left font-medium">Project</th><th scope="col" className="px-3 pb-2.5 text-right font-medium">Versions</th>
            <th scope="col" className="px-3 pb-2.5 text-left font-medium">Last result</th><th scope="col" className="pb-2.5 pr-2 text-right font-medium">Modified</th></tr></thead>
          <tbody>{rows.slice(0, limit).map((row) => {
            const focusedRow = focusRow?.id === row.id, ticked = selected.includes(row.id);
            return <tr key={row.id} data-project-id={row.id} aria-selected={focusedRow}
              className={`nv-ease group cursor-pointer border-t border-nv-line ${focusedRow ? 'bg-nv-accent/[.07]' : 'hover:bg-nv-raised'}`} onClick={() => setFocused(row.id)}
              onDoubleClick={() => row.id === currentProjectId ? onResume() : onOpen(row.id)}>
              <td className="py-3 pl-1" onClick={(event) => event.stopPropagation()}><input type="checkbox" aria-label={`Select ${row.name}`} checked={ticked} onChange={() => toggle(row.id)}
                className={`nv-ease accent-nv-accent ${ticked || selected.length ? 'opacity-100' : 'opacity-0 focus-visible:opacity-100 group-hover:opacity-100'}`} /></td>
              <td className={pinned.includes(row.id) ? 'text-nv-warn' : 'text-nv-edge'} aria-label={pinned.includes(row.id) ? 'Pinned' : undefined}>★</td>
              <td className="py-2.5 pl-1"><button type="button" className="text-left" onClick={() => setFocused(row.id)}>
                <span className="block">{row.name}{row.id === currentProjectId && <span className="text-nv-accent-soft"> · open</span>}</span>
                <span className="mt-1 flex flex-wrap items-center gap-1.5 text-xs text-nv-muted"><TypeTag row={row} />{row.airfoils.length > 0 && <span>{row.airfoils.join(', ')}</span>}
                  {!projectTypeOf(row) && !row.airfoils.length && <span>No simulation yet</span>}</span></button></td>
              <td className="px-3 text-right font-mono">{row.simulations}</td>
              <td className="px-3">{row.last_result ? <span className="font-mono">{lastValue(row)} <span className="font-sans text-nv-muted">· {modelName(row.last_result.model)}</span></span>
                : <span className={row.last_run_state === 'failed' ? 'text-nv-err-ink' : 'text-nv-muted'}>{row.last_run_state === 'failed' ? 'last run failed' : row.runs ? 'no finished result' : 'never run'}</span>}</td>
              <td className="whitespace-nowrap pr-2 text-right text-nv-muted" title={fullTime(row.updated_at)}>{relativeTime(row.updated_at)}</td>
            </tr>;
          })}</tbody>
        </table>
        {rows.length > limit && <div ref={sentinel} className="py-3 text-[12.5px] text-nv-muted">Showing {limit} of {rows.length} · more load as you scroll</div>}
        {!rows.length && !error && <p className="m-0 py-6 text-[13px] text-nv-muted">{index.length ? 'No project matches these filters.' : 'No saved projects yet: New project starts one.'}</p>}
      </div>
      {confirm && <DeleteDialog projects={confirm} onCancel={() => setConfirm(null)} onConfirm={() => remove(confirm)} />}
    </>,
    side: focusRow ? <ProjectDetail key={focusRow.id} row={focusRow} current={focusRow.id === currentProjectId} currentSimulationId={currentSimulationId}
      onOpen={onOpen} onResume={onResume} onCompareVersions={onCompareVersions} onExport={onExport} onDelete={(projects) => setConfirm(projects)} />
      : <p className="m-0 text-[13px] text-nv-muted">Select a project to see its details.</p>,
  };
}
