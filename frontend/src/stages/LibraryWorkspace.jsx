import { Pencil, Plus, Save, Search, Upload, X } from 'lucide-react';
import { useEffect, useRef, useState } from 'react';
import { request } from '../backend.js';
import useProjectsLibrary from './ProjectsLibrary.jsx';
import StageLayout from '../shell/StageLayout.jsx';
import { PROJECT_TYPES } from '../shell/ProjectTypeChooser.jsx';
import { Button, Field, Notice, Section, StatusDot, Tabs, buttonClass } from '../ui/controls.jsx';
import SectionView from '../ui/SectionView.jsx';
import { formatValue, nacaFromName, nacaOutline } from '../lib/blade.js';
import { PolarCharts } from './AnalysisStage.jsx';
import { ReportBody } from './ResultsStage.jsx';
import { PaneHandle, usePanes } from '../ui/Panes.jsx';

// Small modal used for the airfoil forms: arrives from below, Escape or the backdrop closes it.
function Modal({ title, onClose, children }) {
  const box = useRef(null);
  useEffect(() => { box.current?.querySelector('input, button')?.focus(); }, []);
  return <div className="nv-backdrop fixed inset-0 z-50 grid place-items-center bg-black/70 p-6" onMouseDown={(event) => { if (event.target === event.currentTarget) onClose(); }}
    onKeyDown={(event) => { if (event.key === 'Escape') onClose(); }}>
    <div ref={box} role="dialog" aria-modal="true" aria-label={title} className="nv-dialog flex w-full max-w-sm flex-col gap-4 rounded-xl border border-nv-edge bg-nv-panel p-5 shadow-2xl shadow-black/50">
      <div className="flex items-center justify-between"><h2 className="m-0 text-[15px] font-semibold">{title}</h2>
        <button type="button" aria-label="Close" onClick={onClose} className="nv-ease grid h-7 w-7 place-items-center rounded-md text-nv-muted hover:bg-nv-hover hover:text-nv-ink"><X size={16} aria-hidden="true" /></button></div>
      {children}
    </div>
  </div>;
}

// The airfoil's outline: exact for a NACA four-digit name, otherwise a neutral glyph (the list does not carry coordinates).
function AirfoilShape({ name, className = '' }) {
  const naca = nacaFromName(name);
  const outline = naca ? nacaOutline(naca.m, naca.p, naca.t, 30) : nacaOutline(0.02, 0.4, 0.12, 30);
  const d = outline.map(([x, y], i) => `${i ? 'L' : 'M'}${(8 + x * 184).toFixed(1)} ${(30 - y * 184).toFixed(1)}`).join(' ') + 'Z';
  return <svg viewBox="0 0 200 60" className={className} aria-hidden="true">
    <path d={d} fill="#E6E8EB" fillOpacity={naca ? 0.08 : 0.03} stroke={naca ? '#C4CAD2' : '#3A424E'} strokeDasharray={naca ? undefined : '4 3'} strokeWidth="1.2" />
  </svg>;
}

const pct = (value) => value == null ? '—' : `${formatValue(Number(value) * 100, 3)} %`;
const kilo = (re) => re >= 1e6 ? `${formatValue(re / 1e6, 3)} M` : `${formatValue(re / 1000, 3)} k`;

function AirfoilDetail({ detail, usedBy, onEdit }) {
  if (!detail) return <p className="m-0 text-[13px] text-nv-muted">Select an airfoil.</p>;
  const rows = detail.polars || [], quality = detail.polar_quality;
  const reynolds = rows.map((r) => Number(r.reynolds));
  return <div key={detail.name} className="nv-slide flex flex-col gap-7">
    <div className="flex items-start gap-3">
      <div className="min-w-0 flex-1"><h2 className="m-0 text-xl font-semibold">{detail.name}</h2>
        <p className="m-0 mt-1.5 text-[12.5px] text-nv-muted">{[detail.family, detail.source?.replace(/_/g, ' '), usedBy ? `used by ${usedBy} project${usedBy === 1 ? '' : 's'}` : 'not used by a project yet'].filter(Boolean).join(' · ')}</p></div>
      <Button onClick={onEdit}><Pencil size={14} aria-hidden="true" />Edit</Button>
    </div>
    <dl className="m-0 grid grid-cols-2 gap-4 rounded-[10px] border border-nv-line p-4 sm:grid-cols-4">
      {[['Camber', pct(detail.camber)], ['Thickness', pct(detail.thickness)], ['Reynolds range', reynolds.length ? `${kilo(Math.min(...reynolds))}–${kilo(Math.max(...reynolds))}` : '—']].map(([label, value]) =>
        <div key={label}><dt className="text-xs text-nv-muted">{label}</dt><dd className="m-0 mt-1.5 font-mono text-lg tabular">{value}</dd></div>)}
      <div><dt className="text-xs text-nv-muted">Polar quality</dt><dd className={`m-0 mt-2 flex items-center gap-2 text-[14px] ${quality?.status === 'ok' ? 'text-nv-ok-ink' : 'text-nv-warn-ink'}`}>
        <StatusDot tone={quality?.status === 'ok' ? 'ok' : 'warn'} />{quality?.status || 'missing'}</dd></div>
    </dl>
    {quality?.warnings?.length > 0 && <Notice>{quality.warnings.join(' · ')}</Notice>}
    {detail.notes && <p className="-mt-3 m-0 text-[12.5px] leading-relaxed text-nv-muted">{detail.notes}</p>}
    <PolarCharts title="Polar curves" points={rows} chips polar />
    {detail.coordinates?.length > 0 && <SectionView caption="Normalized coordinates" outline={detail.coordinates.map(([x, y]) => [Number(x), Number(y)])} chordMm={null} twistDeg={0} />}
    {(detail.polar_sets || []).length > 0 && <section aria-label="Polar sets" className="grid gap-3 md:grid-cols-2">{detail.polar_sets.map((set) =>
      <div key={set.id} className="rounded-lg border border-nv-line p-3.5 text-[13px]">
        <div className="flex justify-between"><span>{set.label}</span><span className="font-mono text-nv-muted">#{set.id}</span></div>
        <p className="m-0 mt-1.5 text-nv-muted">{set.method} · Re {kilo(set.min_reynolds)}–{kilo(set.max_reynolds)} · {set.points} points</p>
      </div>)}</section>}
    {rows.length > 0 && <details className="group">
      <summary className="nv-ease cursor-pointer select-none text-[13px] text-nv-reference hover:text-nv-ink">Polar points · {rows.length}</summary>
      <div className="nv-fade mt-3 max-h-[420px] overflow-auto">
        <table aria-label="Polar points" className="w-full min-w-[640px] border-collapse font-mono text-[12.5px] tabular">
          <thead className="sticky top-0 bg-nv-canvas"><tr>{['Set', 'Re', 'Mach', 'Alpha', 'Cl', 'Cd', 'Cm', 'Source'].map((x) => <th key={x} scope="col" className="px-2.5 pb-2.5 text-right font-sans text-xs font-medium text-nv-muted first:pl-0 first:text-left">{x}</th>)}</tr></thead>
          <tbody>{rows.map((row, i) => <tr key={i} className="border-t border-nv-line text-right">
            {[row.polar_set_id, formatValue(row.reynolds, 6), row.mach, formatValue(row.alpha_deg, 4), formatValue(row.cl, 4), formatValue(row.cd, 4), formatValue(row.cm, 4), row.source].map((x, j) => <td key={j} className="px-2.5 py-1.5 first:pl-0 first:text-left">{x}</td>)}
          </tr>)}</tbody>
        </table>
      </div>
    </details>}
  </div>;
}

const AREAS = ['Rotor', 'System', 'Power', 'Structure', 'Dynamics', 'Acoustics'];
const MATURITY = { ideal: ['Ideal reference', 'text-nv-accent-soft'], empirical: ['Empirical', 'text-nv-ok-ink'], preliminary: ['Preliminary', 'text-nv-warn-ink'], experimental: ['Experimental', 'text-nv-err-ink'] };
const typeName = (id) => PROJECT_TYPES.find((t) => t.id === id)?.short || id;

function ModelsCatalogue({ catalogue, onConfigure }) {
  const [type, setType] = useState('');
  const [open, setOpen] = useState(null);
  if (!catalogue) return <p className="m-0 text-[13px] text-nv-muted">Reading the models…</p>;
  const shown = catalogue.models.filter((m) => !type || m.types.includes(type));
  return <div className="flex flex-col gap-7">
    <div className="flex flex-wrap items-center gap-1.5">
      <div role="group" aria-label="Models for" className="flex flex-wrap gap-1.5">{[['', 'All'], ...PROJECT_TYPES.filter((t) => t.id !== 'workflow').map((t) => [t.id, t.short])].map(([id, label]) =>
        <button key={id} type="button" aria-pressed={type === id} onClick={() => setType(id)}
          className={`nv-ease h-7 rounded-full border px-2.5 text-[12.5px] ${type === id ? 'border-nv-accent text-nv-ink-strong' : 'border-nv-edge text-nv-reference hover:bg-nv-hover'}`}>{label}</button>)}</div>
      <div className="flex-1" />
      <p className="m-0 flex flex-wrap gap-x-4 gap-y-1 text-xs text-nv-muted">{Object.entries(MATURITY).map(([id, [label, tone]]) =>
        <span key={id} title={catalogue.maturity[id]} className="cursor-help"><span className={tone}>●</span> {label}</span>)}</p>
    </div>
    {AREAS.map((area) => {
      const models = shown.filter((m) => m.area === area);
      if (!models.length) return null;
      return <section key={`${area}-${type}`} aria-labelledby={`models-${area}`} className="flex flex-col gap-3">
        <h2 id={`models-${area}`} className="m-0 text-[13px] font-semibold">{area} <span className="font-normal text-nv-muted">· {models.length}</span></h2>
        <div className="nv-stagger grid gap-3 md:grid-cols-2 xl:grid-cols-3 wide:grid-cols-4">{models.map((m) => {
          const [label, tone] = MATURITY[m.maturity] || MATURITY.preliminary;
          const expanded = open === m.id;
          return <article key={m.id} aria-labelledby={`model-${m.id}`} className={`nv-ease flex flex-col gap-2 rounded-[10px] border p-4 ${expanded ? 'border-nv-edge-strong bg-nv-raised' : 'border-nv-line hover:border-nv-edge'}`}>
            <div className="flex items-baseline gap-2"><h3 id={`model-${m.id}`} className="m-0 flex-1 text-[14px] font-semibold">{m.name}</h3>
              <span className={`shrink-0 text-xs ${tone}`} title={catalogue.maturity[m.maturity]}>{label}</span></div>
            <p className="m-0 text-[12.5px] leading-relaxed text-nv-muted">{m.description}</p>
            <p className="m-0 flex flex-wrap gap-1">{m.types.map((t) => <span key={t} className="inline-flex h-5 items-center rounded border border-nv-edge px-1.5 text-[11px] leading-none text-nv-reference">{typeName(t)}</span>)}</p>
            {(m.reference || m.warnings.length > 0) && <button type="button" aria-expanded={expanded} onClick={() => setOpen(expanded ? null : m.id)}
              className="nv-ease self-start text-xs text-nv-muted hover:text-nv-ink">{expanded ? 'Less' : 'Reference and limits'}</button>}
            {expanded && <div className="nv-fade flex flex-col gap-1.5 border-t border-nv-line pt-2 text-xs leading-relaxed">
              {m.reference && <p className="m-0 text-nv-reference">{m.reference}</p>}
              {m.warnings.map((w) => <p key={w} className="m-0 flex items-start gap-2 text-nv-warn-ink"><StatusDot tone="warn" className="mt-1" />{w}</p>)}
            </div>}
            {m.configurable && <Button className="mt-1 !h-[30px] self-start" onClick={() => onConfigure(m.id)}>Configure analysis</Button>}
          </article>;
        })}</div>
      </section>;
    })}
  </div>;
}

export default function LibraryWorkspace({ l }) {
  const [station, setStation] = useState(0.7);
  const [showAll, setShowAll] = useState(false);
  const [reportModel, setReportModel] = useState('');
  const [projectCount, setProjectCount] = useState(null);
  const [catalogue, setCatalogue] = useState(null);
  const [airfoilQuery, setAirfoilQuery] = useState('');
  const [dialog, setDialog] = useState(null);
  const panes = usePanes('library', { left: [230, 250], right: [440, 520], min: { left: 200, right: 320 } });
  useEffect(() => { request('/v2/models').then(setCatalogue).catch(() => setCatalogue({ models: [], maturity: {} })); }, []);
  const projects = useProjectsLibrary({ currentProjectId: l.currentProjectId, currentSimulationId: l.currentSimulationId, onOpen: l.openProject, onResume: l.resume,
    onCompare: l.compareProjects, onCompareVersions: l.compareVersions, onExport: l.exportProject, onDelete: l.deleteProjects, onCount: setProjectCount });
  const usedBy = (name) => projects.index.filter((row) => row.airfoils.includes(name)).length;
  const archives = l.projects.length > 0 || l.tab === 'archives';
  const tabs = [['projects', 'Projects', projectCount], ['airfoils', 'Airfoils & polars', l.airfoils.length], ['models', 'Models', catalogue?.models.length ?? null],
    ...(archives ? [['archives', 'Legacy archives', l.projects.length]] : [])];
  const fileInput = (label, accept, onFile, children, variant = 'secondary') => <label className={`${buttonClass(variant)} cursor-pointer`}>{children}
    <input aria-label={label} type="file" accept={accept} className="hidden" onChange={(event) => { const file = event.target.files?.[0]; if (file) onFile(file); event.target.value = ''; }} /></label>;
  const actions = l.tab === 'projects' ? <>{fileInput('Import .nova project', '.nova', l.importProject, 'Open .nova…')}<Button variant="primary" onClick={l.newProject}><Plus size={15} aria-hidden="true" />New project</Button></>
    : l.tab === 'airfoils' ? <>{fileInput('Import .dat coordinates', '.dat,text/plain', l.importDat, <><Upload size={15} aria-hidden="true" />Import .dat…</>)}
      <Button onClick={() => setDialog('new')}><Plus size={15} aria-hidden="true" />New airfoil</Button></> : null;

  let body;
  if (l.tab === 'projects') body = <div style={panes.style} className="relative grid min-h-0 flex-1 grid-cols-1 md:grid-cols-[var(--nv-left)_minmax(0,1fr)] xl:grid-cols-[var(--nv-left)_minmax(0,1fr)_var(--nv-right)] xl:overflow-hidden">
    <PaneHandle panes={panes} side="left" label="Resize the project filters" className="hidden md:block" />
    <PaneHandle panes={panes} side="right" label="Resize the project detail" className="hidden xl:block" />
    <aside aria-label="Project filters" className="border-b border-nv-line p-4 md:border-b-0 md:border-r xl:overflow-y-auto">{projects.filters}</aside>
    <main aria-label="Projects" className="flex min-w-0 flex-col gap-4 px-6 py-5 xl:overflow-y-auto">{projects.main}</main>
    <section aria-label="Project detail" className="min-w-0 border-t border-nv-line px-6 py-5 md:col-start-2 xl:col-start-auto xl:overflow-y-auto xl:border-l xl:border-t-0">{projects.side}</section>
  </div>;
  else if (l.tab === 'models') body = <div className="min-h-0 flex-1 overflow-y-auto px-6 py-6 lg:px-8"><ModelsCatalogue catalogue={catalogue} onConfigure={l.configure} /></div>;
  else if (l.tab === 'archives') {
    const project = l.selectedProject;
    const analyses = project?.analyses || [];
    const analysis = analyses.find((item) => (item.node_id || item.model) === reportModel) || analyses[0];
    body = <StageLayout inputsLabel="Legacy archives" contentLabel="Archived project report"
      inputs={<>
        <Section title="Legacy snapshot archive">
          <p className="m-0 text-[13px] leading-relaxed text-nv-muted">Compatibility library from Nova Propellers. Projects and named simulations use the global Save action.</p>
          <Button disabled={!l.geometryCurrent || l.busy} onClick={l.save}><Save size={15} aria-hidden="true" />{l.savedId ? `Saved #${l.savedId}` : 'Archive legacy snapshot'}</Button>
        </Section>
        <Section title="Legacy saved projects">
          {!l.projects.length && <p className="m-0 text-[13px] text-nv-muted">No legacy projects.</p>}
          <div className="-mx-2.5 flex flex-col gap-0.5">{l.projects.map((item) => <div key={item.id} className={`nv-ease rounded-lg p-2.5 ${project?.id === item.id ? 'bg-nv-hover' : 'hover:bg-nv-raised'}`}>
            <button type="button" className="w-full text-left" onClick={() => l.open(item.id)}>
              <span className="flex justify-between text-[13px]"><span>{item.project_name}</span><span className="font-mono text-nv-muted">#{item.id}</span></span>
              <span className="mt-1 block text-xs text-nv-muted">{item.geometry_method} · {(item.models || []).join(', ')} · {item.created_at}</span>
            </button>
            <div className="mt-2 flex gap-4 text-xs"><button type="button" className="text-nv-accent" onClick={() => l.downloadStl(item)}>STL</button>
              <button type="button" className="text-nv-err-ink" onClick={() => l.remove(item.id)}>Delete</button></div>
          </div>)}</div>
        </Section>
      </>}
      content={project ? <ReportBody title={project.project_name} analyses={analyses} analysis={analysis} onSelectAnalysis={setReportModel} geometry={project.geometry}
        station={station} setStation={setStation} showAllStations={showAll} setShowAllStations={setShowAll} />
        : <p className="m-0 text-[13px] text-nv-muted">Select an archived project.</p>} />;
  } else {
    const term = airfoilQuery.trim().toLowerCase();
    const rows = (l.airfoilRows.length ? l.airfoilRows : l.airfoils.map((name) => ({ name })))
      .filter((row) => !term || [row.name, row.family, row.source].some((v) => v?.toLowerCase().includes(term)));
    body = <div className="grid min-h-0 flex-1 grid-cols-1 lg:grid-cols-[minmax(340px,520px)_minmax(0,1fr)] lg:overflow-hidden">
      <aside aria-label="Airfoils" className="flex min-w-0 flex-col gap-4 border-b border-nv-line p-5 lg:overflow-y-auto lg:border-b-0 lg:border-r">
        <label className="nv-ease flex h-[38px] items-center gap-2 rounded-md border border-nv-edge bg-nv-chrome px-2.5 focus-within:border-nv-accent">
          <Search size={16} className="text-nv-muted" aria-hidden="true" />
          <input aria-label="Search airfoils" placeholder="Search airfoils…" value={airfoilQuery} onChange={(event) => setAirfoilQuery(event.target.value)} className="h-9 min-w-0 flex-1 bg-transparent text-[13px] outline-none" />
        </label>
        <div className="nv-stagger grid grid-cols-1 gap-3 sm:grid-cols-2">{rows.map((row) => {
          const active = l.selectedAirfoil === row.name, used = usedBy(row.name);
          return <button key={row.name} type="button" aria-current={active ? 'true' : undefined} onClick={() => l.setSelectedAirfoil(row.name)}
            className={`nv-ease flex flex-col rounded-[10px] border p-3 text-left ${active ? 'border-nv-accent bg-nv-accent/[.07]' : 'border-nv-line hover:border-nv-edge hover:bg-nv-raised'}`}>
            <AirfoilShape name={row.name} className="h-12 w-full" />
            <span className="mt-2 text-[13.5px] text-nv-ink">{row.name}</span>
            <span className="mt-0.5 text-xs text-nv-muted">{[row.camber != null && (Number(row.camber) ? `${formatValue(row.camber * 100, 2)} % camber` : 'symmetric'),
              row.polar_sets != null && (row.polar_sets ? `${row.polar_sets} polar set${row.polar_sets === 1 ? '' : 's'}` : 'no polars yet'), used ? `${used} project${used === 1 ? '' : 's'}` : null].filter(Boolean).join(' · ')}</span>
          </button>;
        })}</div>
        {!rows.length && <p className="m-0 text-[13px] text-nv-muted">{l.airfoils.length ? 'No airfoil matches.' : 'No airfoils yet: Import .dat or New airfoil adds one.'}</p>}
        <p className="m-0 text-xs leading-relaxed text-nv-muted">Import .dat reads XFOIL or UIUC coordinates and normalises them to 100 points.</p>
      </aside>
      <main aria-label="Airfoil detail" className="min-w-0 px-6 py-6 lg:overflow-y-auto lg:px-8">
        <AirfoilDetail detail={l.airfoilDetail} usedBy={l.airfoilDetail ? usedBy(l.airfoilDetail.name) : 0} onEdit={() => setDialog('edit')} />
      </main>
      {dialog === 'new' && <Modal title="New airfoil" onClose={() => setDialog(null)}>
        <Field label="Name" text value={l.airfoilForm.name} onChange={(value) => l.setAirfoilForm({ ...l.airfoilForm, name: value })} />
        <Field label="Family" text value={l.airfoilForm.family} onChange={(value) => l.setAirfoilForm({ ...l.airfoilForm, family: value })} />
        <Field label="Source" text value={l.airfoilForm.source} onChange={(value) => l.setAirfoilForm({ ...l.airfoilForm, source: value })} />
        <div className="flex justify-end gap-2"><Button variant="ghost" onClick={() => setDialog(null)}>Cancel</Button>
          <Button variant="primary" disabled={!l.airfoilForm.name || l.busy} onClick={() => { l.createAirfoil(); setDialog(null); }}>Create airfoil</Button></div>
      </Modal>}
      {dialog === 'edit' && l.airfoilDetail && <Modal title={`Edit ${l.airfoilDetail.name}`} onClose={() => setDialog(null)}>
        <Field label="Family" ariaLabel="Edit family" text value={l.airfoilEdit.family} onChange={(value) => l.setAirfoilEdit({ ...l.airfoilEdit, family: value })} />
        <Field label="Source" ariaLabel="Edit source" text value={l.airfoilEdit.source} onChange={(value) => l.setAirfoilEdit({ ...l.airfoilEdit, source: value })} />
        <Field label="Notes" text value={l.airfoilEdit.notes} onChange={(value) => l.setAirfoilEdit({ ...l.airfoilEdit, notes: value })} />
        <div className="flex justify-between gap-2"><Button variant="danger" onClick={() => { l.deleteAirfoil(); setDialog(null); }}>Delete airfoil</Button>
          <div className="flex gap-2"><Button variant="ghost" onClick={() => setDialog(null)}>Cancel</Button><Button variant="primary" onClick={() => { l.updateAirfoil(); setDialog(null); }}>Update</Button></div></div>
      </Modal>}
    </div>;
  }

  return <div className="flex min-h-0 flex-1 flex-col">
    <header className="flex shrink-0 flex-wrap items-center gap-x-6 gap-y-2 border-b border-nv-line px-6">
      <h1 className="m-0 text-[17px] font-semibold">Library</h1>
      <Tabs label="Library sections" size="lg" value={l.tab} onChange={l.setTab} items={tabs} />
      <div className="flex-1" />
      {actions && <div key={l.tab} className="nv-fade flex items-center gap-2 py-2">{actions}</div>}
    </header>
    <div key={l.tab} className="nv-fade flex min-h-0 flex-1 flex-col">{body}</div>
  </div>;
}
