import { AudioLines, Database, Fan, FlaskConical, Gauge, GitBranch, GitCompareArrows, Settings, Ship, Wrench, Zap } from 'lucide-react';

// Every project type has the same seven sections, in the same order and with the same icon; only their content changes
// (a section without content for a type stays, with a note). The shared workspaces follow.
export const SECTIONS = ['system', 'design', 'power', 'structure', 'dynamics', 'acoustics', 'workflow'];
const BASE = {
  system: { label: 'System', icon: Ship },
  design: { label: 'Rotor', icon: Fan },
  power: { label: 'Power', icon: Zap },
  structure: { label: 'Structure', icon: Wrench },
  dynamics: { label: 'Dynamics', icon: Gauge },
  acoustics: { label: 'Acoustics', icon: AudioLines },
  workflow: { label: 'Workflow', icon: GitBranch },
};
// What each section holds for each project type (shown as the tooltip detail and in the section notes).
export const SECTION_CONTENT = {
  hawt: { system: 'Site and turbine', design: 'Rotor design and analysis', power: 'Drivetrain, power curve and energy',
    structure: 'Blade, hub, nacelle, tower and foundation', dynamics: 'Control and design loads', acoustics: 'Rotor noise at the receptors' },
  vawt: { system: 'Site and turbine', design: 'Rotor design and analysis', power: 'Energy', structure: 'Blades and struts', dynamics: 'Control and loads', acoustics: 'Rotor noise' },
  marine: { system: 'Hull: resistance and interaction', design: 'Propeller design and analysis', power: 'Propulsion and engine',
    structure: 'Propeller blade', dynamics: 'Wake field and cavitation', acoustics: 'Underwater radiated noise' },
  propeller: { system: 'Requirements', design: 'Propeller design and analysis', power: 'Motor', structure: 'Propeller blade',
    dynamics: 'Installation and inflow', acoustics: 'Propeller noise: tones and broadband' },
  drone: { system: 'Vehicle: layout, masses, performance', design: 'Propeller design and analysis', power: 'Motor and battery',
    structure: 'Frame: arm and body modes against the rotor bands', dynamics: 'Flight control', acoustics: 'Vehicle noise in hover and forward flight' },
};
const SHARED = [
  { id: 'comparisons', label: 'Comparisons', icon: GitCompareArrows, detail: 'Compare runs across projects' },
  { id: 'studies', label: 'Studies', icon: FlaskConical, detail: 'Sweeps and solver comparisons' },
  { id: 'library', label: 'Library', icon: Database, detail: 'Airfoils, polars, models and archives' },
  { id: 'settings', label: 'Settings', icon: Settings, detail: 'Integrations and shortcuts' },
];

export function workspacesFor(projectType = 'propeller') {
  const content = SECTION_CONTENT[projectType] || SECTION_CONTENT.propeller;
  return [...SECTIONS.map((id) => ({ id, ...BASE[id], detail: id === 'workflow' ? 'Block workflows with constraints, templates and optimisers' : content[id] })),
    ...SHARED];
}

export const workspaces = workspacesFor('propeller');

// Each place has its name under the icon (an icon alone left Structure and Dynamics to be guessed); what the section holds
// for this project type is the tooltip. On narrow screens the rail is a scrolling row on top.
// status: which sections have a result for the open version (green dot) and which not yet (grey); null without a version.
export default function WorkspaceRail({ workspace, onSelect, projectType, status = null }) {
  const items = workspacesFor(projectType);
  const dotted = (item) => Boolean(status) && item.id !== 'workflow' && SECTIONS.includes(item.id);
  return <nav aria-label="Workspaces" className="flex shrink-0 items-center gap-1 overflow-x-auto border-b border-nv-line px-2 py-1 md:w-[84px] md:flex-col md:gap-0.5 md:overflow-y-auto md:overflow-x-visible md:border-b-0 md:border-r md:px-0 md:py-2.5">
    {items.map((item, index) => {
      const active = workspace === item.id;
      const Icon = item.icon;
      return <span key={item.id} className={`${item.id === 'settings' ? 'md:mt-auto' : ''} ${index === SECTIONS.length ? 'md:mt-1.5 md:border-t md:border-nv-line md:pt-1.5' : ''}`}>
        <button type="button" title={dotted(item) ? `${item.detail} · ${status[item.id] ? 'computed for this version' : 'not run yet'}` : item.detail} aria-current={active ? 'page' : undefined} onClick={() => onSelect(item.id)}
          className={`flex h-[50px] w-[72px] shrink-0 flex-col items-center justify-center gap-1 rounded-lg text-[11px] leading-none transition ${active
            ? 'bg-nv-hover font-semibold text-nv-accent' : 'text-nv-reference hover:bg-nv-hover hover:text-nv-ink-strong'}`}>
          <span className="relative inline-flex"><Icon size={19} strokeWidth={1.7} aria-hidden="true" />
            {dotted(item) && <span aria-hidden="true"
              className={`absolute -right-1.5 -top-0.5 h-[7px] w-[7px] rounded-full border-[1.5px] border-nv-canvas ${status[item.id] ? 'bg-nv-ok' : 'bg-nv-edge-strong'}`} />}</span>
          {item.label}</button>
      </span>;
    })}
  </nav>;
}
