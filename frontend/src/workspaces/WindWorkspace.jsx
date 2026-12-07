import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Metric, Notice, Segmented, SelectField } from '../ui/controls.jsx';
import RunCard from '../shell/RunCard.jsx';
import RotorViewport from '../ui/RotorViewport.jsx';
import { NeedsVersion, Notes, NumberInput, OptimisationCard, ReadyCard, SectionHeader, SheetLayout, configKey, savedAt, useAutoRun } from './sectionKit.jsx';
import { NoiseCharts, SourceTable } from './acousticsKit.jsx';
import { CompareTable, useSectionCompare, withCompare } from './compareKit.jsx';
import { announceSectionRun } from '../shell/useSectionStatus.js';
import { DynamicsCentre, LoopPanel, dynamicsSections, useDynamicsTuning } from './WindDynamics.jsx';

// Wind-turbine project sections (HAWT and VAWT): System = site and turbine, Power = drivetrain, power curve, energy and
// cost, Dynamics = pitch control (PI or LQR) in reference winds (HAWT, WindDynamics.jsx). The rotor is the one of the version (Rotor section).

const ORANGE = '#FF8533';
const CYAN = '#4CC9F0';
const VIOLET = '#B49CFB';
const CLASSES = [['I', 'I · 50 m/s'], ['II', 'II · 42.5 m/s'], ['III', 'III · 37.5 m/s']];
const TURBULENCE = [['A+', 'A+'], ['A', 'A'], ['B', 'B'], ['C', 'C']];

const ticks = (lo, hi) => [lo, (lo + hi) / 2, hi];

export default function WindWorkspace({ context, view = 'system', onOpenWorkflow, onShowWorkflow, onApplied, onNavigate }) {
  const simulation = context?.simulation;
  const spec = simulation?.configuration?.spec;
  const turbine = spec?.kind === 'hawt' || spec?.kind === 'vawt';
  const [record, setRecord] = useState(null);
  const [config, setConfig] = useState(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);
  const [site, setSite] = useState(null);
  const [power, setPower] = useState(null);
  const [dynamics, setDynamics] = useState(null);
  const [noise, setNoise] = useState(null);
  const [times, setTimes] = useState({});  // when each result was computed (saved with the version)
  const [ranWith, setRanWith] = useState({});  // the inputs each result was computed with: a result is out of date when they differ
  const [optimisation, setOptimisation] = useState(null);  // the latest optimisation opened from this section
  const [sheetOpen, setSheetOpen] = useState(null);
  const [lens, setLens] = useState('curve');
  const [dynPrevious, setDynPrevious] = useState(null);  // the response before the last change, dashed while tuning
  const [dynShown, setDynShown] = useState(null);  // the inputs of the response on screen (a preview while tuning)

  const load = useCallback(async () => {
    if (!simulation?.id || !turbine) return;
    setError('');
    try {
      const [stored, runs] = await Promise.all([request(`/v2/simulations/${simulation.id}/wind`), request(`/v2/simulations/${simulation.id}/wind/runs`)]);
      setRecord(stored); setConfig(stored.config);
      // the saved runs of this version: leaving the page loses nothing
      const keep = (saved) => (current) => current || saved?.result || null;  // a run finished meanwhile wins
      setSite(keep(runs.site)); setPower(keep(runs.power)); setDynamics(keep(runs.dynamics)); setNoise(keep(runs.acoustics));
      setTimes((t) => ({ ...Object.fromEntries(Object.entries(runs).map(([k, r]) => [k, r.at])), ...t }));
      setRanWith((w) => ({ ...Object.fromEntries(Object.entries(runs).map(([k, r]) => [k, configKey(r.config)])), ...w }));
      setOptimisation(runs.optimisation || null);
    } catch (e) { setError(e.message); }
  }, [simulation?.id, turbine]);
  useEffect(() => { setSite(null); setPower(null); setDynamics(null); setNoise(null); load(); }, [load]);
  const dirty = useMemo(() => record && config && configKey(record.config) !== configKey(config), [record, config]);
  // quick runs compute by themselves (site and HAWT power follow every change); the step simulation waits for its button
  const current = view === 'acoustics' ? 'acoustics' : view === 'dynamics' ? 'dynamics' : view === 'power' ? 'power' : 'site';
  const autoMode = { site: 'live', power: spec?.kind === 'hawt' ? 'live' : 'open', acoustics: 'open', dynamics: null }[current];
  const actRef = useRef(null);
  useAutoRun({ scope: `${simulation?.id}:${current}`, open: Boolean(autoMode), live: autoMode === 'live', ready: Boolean(config && turbine), busy,
    hasResult: Boolean({ site, power, dynamics, acoustics: noise }[current]), inputs: config, run: (options) => actRef.current?.(options) });
  const compare = useSectionCompare({ context, section: 'wind', action: current });
  const tuning = useDynamicsTuning({ simulationId: simulation?.id, config, active: view === 'dynamics' && spec?.kind === 'hawt', hasResult: Boolean(dynamics),
    shownKey: dynShown ?? ranWith.dynamics, onPreview: (out, key) => { setDynPrevious(dynamics); setDynamics(out); setDynShown(key); } });
  const cmp = (series, id, pick) => withCompare(compare, series, id, pick);

  if (!simulation) return <NeedsVersion what="The site and power data" onNavigate={onNavigate} />;
  if (!turbine) return <div className="mx-auto mt-16 max-w-xl p-6"><Notice tone="info">This version is not a wind turbine of the rotor engine: open a
    HAWT or VAWT version to define its site, power and control.</Notice></div>;
  if (!config) return <div className="grid flex-1 place-items-center p-8 text-[13px] text-nv-muted">{error || 'Loading the turbine sections…'}</div>;

  const hawt = spec.kind === 'hawt';
  const set = (group, key, value) => setConfig((c) => ({ ...c, [group]: { ...c[group], [key]: value } }));
  const s = config.site, p = config.power, d = config.dynamics || {};
  const save = async () => {
    const saved = await request(`/v2/simulations/${simulation.id}/wind`, { config, expected_revision: record.revision ?? null }, 'PUT');
    setRecord(saved); return saved;
  };
  const run = view === 'acoustics' ? 'acoustics' : view === 'dynamics' ? 'dynamics' : view === 'power' ? 'power' : 'site';
  // auto: a run started by the page itself (useAutoRun) computes with the inputs on screen without saving them
  const act = async ({ auto = false } = {}) => {
    setBusy(true); setError('');
    try {
      if (!auto && (dirty || record.revision == null)) await save();
      const out = await request(`/v2/simulations/${simulation.id}/wind/${run}`, { config });
      if (run === 'dynamics') { setDynPrevious(dynamics); setDynShown(configKey(config)); }
      ({ site: setSite, power: setPower, dynamics: setDynamics, acoustics: setNoise })[run](out);
      setTimes((t) => ({ ...t, [run]: new Date().toISOString() }));
      setRanWith((w) => ({ ...w, [run]: configKey(config) }));
      announceSectionRun();
    } catch (e) { setError(e.message); } finally { setBusy(false); }
  };
  actRef.current = act;
  // Optimise: the LCOE optimisation template with this version's rotor (any of its values can be a variable).
  const optimise = async () => {
    setBusy(true); setError('');
    try {
      const template = await request('/v1/blocks/templates/lcoe_optimization');
      const workflow = template.workflow || template;
      workflow.nodes = workflow.nodes.map((n) => n.type === `rotor_${spec.kind}` ? { ...n, config: { ...n.config, geometry: spec.geometry, section: spec.section } } : n);
      onOpenWorkflow?.({ ...template, origin: { section: 'wind', simulation_id: simulation.id, view, label: 'Wind turbine' } });
    } catch (e) { setError(e.message); } finally { setBusy(false); }
  };

  const ac = config.acoustics || { wind_speed_m_s: 8, tripped: false, trailing_edge_thickness_pct: 0 };
  const sheets = {
    acoustics: [
      { id: 'operating-point', label: 'Operating point', summary: `${formatValue(ac.wind_speed_m_s, 3)} m/s at the hub`, content: <>
      <NumberInput label="Wind speed at hub" unit="m/s" value={ac.wind_speed_m_s} onChange={(x) => set('acoustics', 'wind_speed_m_s', x)} />
      <p className="m-0 text-xs text-nv-muted">At the design tip-speed ratio of the Rotor section; the hub height is the one of the site (System).</p>
    </> },
      { id: 'blade-surface', label: 'Blade surface', summary: `${ac.tripped ? 'tripped' : 'natural'} · trailing edge ${formatValue(ac.trailing_edge_thickness_pct, 2)} % c`, content: <>
      <NumberInput label="Trailing edge thickness" unit="% c" value={ac.trailing_edge_thickness_pct} onChange={(x) => set('acoustics', 'trailing_edge_thickness_pct', x ?? 0)} />
      <SelectField label="Boundary layer" value={ac.tripped ? 'tripped' : 'natural'} onChange={(x) => set('acoustics', 'tripped', x === 'tripped')}
        options={[['natural', 'Natural transition'], ['tripped', 'Tripped (rough)']]} />
    </> },
    ],
    system: [
      { id: 'site', label: 'Site', summary: `Weibull A ${formatValue(s.weibull_a_m_s, 3)} · k ${formatValue(s.weibull_k, 2)}`, content: <>
      <NumberInput label="Weibull scale A" unit="m/s" value={s.weibull_a_m_s} onChange={(x) => set('site', 'weibull_a_m_s', x)} />
      <NumberInput label="Weibull shape k" unit="" value={s.weibull_k} onChange={(x) => set('site', 'weibull_k', x)} />
      <NumberInput label="Measured at" unit="m" value={s.measurement_height_m} onChange={(x) => set('site', 'measurement_height_m', x)} />
      <NumberInput label="Shear exponent α" unit="" value={s.shear_exponent} onChange={(x) => set('site', 'shear_exponent', x)} />
      <NumberInput label="Air density" unit="kg/m³" value={s.air_density_kg_m3} onChange={(x) => set('site', 'air_density_kg_m3', x)} />
      <p className="m-0 text-xs text-nv-muted">The Weibull measured at one height moves to the hub with the power-law shear. A measured table or a time
        series is planned.</p>
    </> },
      { id: 'turbine-class', label: 'Turbine class', summary: `IEC ${s.turbine_class}${s.turbulence_category}`, content: <>
      <Segmented label="Wind class" value={s.turbine_class} onChange={(x) => set('site', 'turbine_class', x)} options={CLASSES} />
      <Segmented label="Turbulence category" value={s.turbulence_category} onChange={(x) => set('site', 'turbulence_category', x)} options={TURBULENCE} />
      <p className="m-0 text-xs text-nv-muted">IEC 61400-1: the annual mean at hub height at most 0.2 V_ref; the class sets the load cases in Dynamics.</p>
    </> },
      { id: 'turbine', label: 'Turbine', summary: `hub ${formatValue(s.hub_height_m, 3)} m`, content: <>
      <NumberInput label="Hub height" unit="m" value={s.hub_height_m} onChange={(x) => set('site', 'hub_height_m', x)} />
      <NumberInput label="Rated power" unit="kW" scale={1e3} value={p.rated_power_w} onChange={(x) => set('power', 'rated_power_w', x)} />
      <NumberInput label="Cut-in" unit="m/s" value={p.cut_in_m_s} onChange={(x) => set('power', 'cut_in_m_s', x)} />
      <NumberInput label="Cut-out" unit="m/s" value={p.cut_out_m_s} onChange={(x) => set('power', 'cut_out_m_s', x)} />
    </> },
    ],
    power: [
      { id: 'drivetrain', label: 'Drivetrain', summary: `η ${formatValue((p.mechanical_efficiency || 0) * (p.generator_efficiency || 0), 3)}`, content: <>
      <NumberInput label="Mechanical efficiency" unit="%" scale={0.01} value={p.mechanical_efficiency} onChange={(x) => set('power', 'mechanical_efficiency', x)} />
      <NumberInput label="Generator efficiency" unit="%" scale={0.01} value={p.generator_efficiency} onChange={(x) => set('power', 'generator_efficiency', x)} />
    </> },
      { id: 'operating-strategy', label: 'Operating strategy', summary: "optimal λ, pitch above rated", content: <>
      <NumberInput label="Rated power" unit="kW" scale={1e3} value={p.rated_power_w} onChange={(x) => set('power', 'rated_power_w', x)} />
      <NumberInput label="Minimum rotor speed" unit="rpm" value={p.rpm_min} onChange={(x) => set('power', 'rpm_min', x)} />
      <NumberInput label="Maximum rotor speed" unit="rpm" value={p.rpm_max} onChange={(x) => set('power', 'rpm_max', x)} placeholder="no limit" />
      <p className="m-0 text-xs text-nv-muted">The optimum tip-speed ratio of the rotor between the speed limits; above rated the excess is shed by pitch.</p>
    </> },
      { id: 'energy-and-cost', label: 'Energy and cost', summary: p.capital_cost != null ? 'with costs' : 'energy only', content: <>
      <NumberInput label="Availability" unit="%" scale={0.01} value={p.availability} onChange={(x) => set('power', 'availability', x)} />
      <NumberInput label="Other losses" unit="%" scale={0.01} value={p.losses} onChange={(x) => set('power', 'losses', x)} />
      <NumberInput label="Capital cost" unit="" value={p.capital_cost} onChange={(x) => set('power', 'capital_cost', x)} placeholder="your cost" />
      <NumberInput label="O&M per year" unit="" value={p.opex_per_year} onChange={(x) => set('power', 'opex_per_year', x)} placeholder="your cost" />
      <NumberInput label="Discount rate" unit="%" scale={0.01} value={p.discount_rate} onChange={(x) => set('power', 'discount_rate', x)} />
      <NumberInput label="Lifetime" unit="years" value={p.lifetime_years} onChange={(x) => set('power', 'lifetime_years', x)} />
    </> },
    ],
    dynamics: hawt ? dynamicsSections({ d, design: tuning.design, setDynamics: (next) => setConfig((c) => ({ ...c, dynamics: next })) }) : [
      { id: 'vertical-axis-dynamics', label: 'Vertical-axis dynamics', summary: "planned", tone: 'warn', content: <>
      <p className="m-0 text-xs text-nv-muted">The torque ripple around the revolution is in the Rotor results; speed control and the strut and tower loads of a
        vertical-axis turbine are planned.</p>
    </> },
    ],
  };
  const sections = sheets[view] || sheets.system;
  const openId = sections.some((x) => x.id === sheetOpen) ? sheetOpen : sections[0].id;

  let centre;
  if (view === 'system') {
    const v = site?.values;
    centre = site ? <>
      <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
        <Metric label="Mean wind at hub" value={formatValue(v.mean_wind_hub_m_s, 3)} unit="m/s" sub={`Weibull A ${formatValue(v.weibull_a_hub_m_s, 3)}, k ${formatValue(v.weibull_k, 2)}`} />
        <Metric label="Hours operating" value={formatValue(v.hours_operating, 4)} unit="h/yr" sub="between cut-in and cut-out" />
        <Metric label="Turbine class" value={`${s.turbine_class}${s.turbulence_category}`} sub={`limit ${formatValue(v.class_mean_limit_m_s, 3)} m/s · I_ref ${formatValue(v.turbulence_reference, 2)}`} />
        <Metric label="Power density" value={formatValue(v.power_density_w_m2, 3)} unit="W/m²" sub="at hub height" />
      </dl>
      <CompareTable compare={compare} result={site} version={context.version} runLabel="Compute site of"
        rows={[['Mean wind at hub', (r) => r.values.mean_wind_hub_m_s, 'm/s', 3], ['Hours operating', (r) => r.values.hours_operating, 'h/yr', 4], ['Power density', (r) => r.values.power_density_w_m2, 'W/m²', 3]]} />
      <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
        <LineChart title="Wind speed distribution" unit="h/yr" xLabel="wind speed m/s" xDomain={[0, 30]} xTicks={ticks(0, 30)} legend={compare.active}
          series={cmp([{ id: 'h', color: CYAN, points: site.bins.map((b) => ({ x: b.wind_speed_m_s, y: b.hours_per_year })) }], 'h', (r) => r.bins.map((b) => ({ x: b.wind_speed_m_s, y: b.hours_per_year })))} />
        {(() => {
          const shear = cmp([{ id: 'z', color: ORANGE, points: site.profile.map((r) => ({ x: r.mean_wind_m_s, y: r.height_m })) }], 'z', (o) => o.profile.map((r) => ({ x: r.mean_wind_m_s, y: r.height_m })));
          const xs = shear.flatMap((x) => x.points.map((pt) => pt.x));
          const lo = Math.floor(Math.min(...xs)), hi = Math.ceil(Math.max(...xs));
          return <LineChart title="Shear profile" unit="m" xLabel="mean wind m/s" xDomain={[lo, hi]} xTicks={ticks(lo, hi)} legend={compare.active} series={shear} />;
        })()}
      </div>
    </> : <ReadyCard title="Ready to compute the site" detail="The wind at hub height, its distribution over the year and the turbine class check."
      runLabel="Compute site" onRun={act} busy={busy} />;
  } else if (view === 'power') {
    const v = power?.values;
    const rows = power?.rows || [];
    const vmax = rows.length ? rows[rows.length - 1].wind_speed_m_s : 25;
    centre = power ? <>
      <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
        <Metric label="Annual energy" value={formatValue(v.aep_mwh, 3)} unit="MWh" sub={`after ${formatValue((p.losses || 0) * 100, 2)} % losses`} />
        <Metric label="Capacity factor" value={formatValue(v.capacity_factor * 100, 3)} unit="%" sub={`${formatValue(v.full_load_hours, 4)} full-load hours`} />
        <Metric label="Cp max" value={formatValue(v.cp_max, 3)} sub={`at λ ${formatValue(v.optimum_tip_speed_ratio, 3)} (Rotor)`} />
        <Metric label="LCOE" value={v.lcoe_per_mwh == null ? '—' : formatValue(v.lcoe_per_mwh, 3)} unit="per MWh" sub={v.lcoe_per_mwh == null ? 'give the costs' : 'currency of the costs'} />
      </dl>
      <CompareTable compare={compare} result={power} version={context.version} runLabel="Compute power of"
        rows={[['Annual energy', (r) => r.values.aep_mwh, 'MWh', 4], ['Capacity factor', (r) => r.values.capacity_factor, '%', 3, 100], ['Cp max', (r) => r.values.cp_max, '', 3],
          ['LCOE', (r) => r.values.lcoe_per_mwh, 'per MWh', 3]]} />
      {lens !== 'energy' ? <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
        <LineChart title="Power curve" unit="kW" xLabel="wind speed m/s" xDomain={[0, vmax]} xTicks={ticks(0, vmax)} legend
          series={cmp([{ id: 'e', label: compare.active ? `v${context.version} electrical` : 'electrical', color: ORANGE, points: rows.map((r) => ({ x: r.wind_speed_m_s, y: r.power_w / 1e3 })) },
            ...(compare.active ? [] : [{ id: 'r', label: 'rotor', color: ORANGE, dashed: true, points: rows.map((r) => ({ x: r.wind_speed_m_s, y: r.rotor_power_w / 1e3 })) }])],
          'e', (o) => o.rows.map((r) => ({ x: r.wind_speed_m_s, y: r.power_w / 1e3 })))} />
        <LineChart title="Rotor speed" unit="rpm" xLabel="wind speed m/s" xDomain={[0, vmax]} xTicks={ticks(0, vmax)} legend={compare.active}
          series={cmp([{ id: 'n', color: ORANGE, points: rows.map((r) => ({ x: r.wind_speed_m_s, y: r.rpm })) }], 'n', (o) => o.rows.map((r) => ({ x: r.wind_speed_m_s, y: r.rpm })))} />
      </div> : <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
        <LineChart title="Energy by wind speed" unit="MWh/yr" xLabel="wind speed m/s" xDomain={[0, vmax]} xTicks={ticks(0, vmax)}
          legend={compare.active} series={cmp([{ id: 'b', color: CYAN, points: power.energy_by_bin.map((b) => ({ x: b.wind_speed_m_s, y: b.energy_kwh / 1e3 })) }], 'b', (o) => o.energy_by_bin.map((b) => ({ x: b.wind_speed_m_s, y: b.energy_kwh / 1e3 })))} />
        <LineChart title="Power coefficient" unit="Cp" xLabel="λ" xDomain={[power.cp_curve[0]?.tip_speed_ratio ?? 0, power.cp_curve[power.cp_curve.length - 1]?.tip_speed_ratio ?? 1]}
          xTicks={ticks(power.cp_curve[0]?.tip_speed_ratio ?? 0, power.cp_curve[power.cp_curve.length - 1]?.tip_speed_ratio ?? 1)}
          legend={compare.active} series={cmp([{ id: 'cp', color: VIOLET, points: power.cp_curve.map((r) => ({ x: r.tip_speed_ratio, y: r.CP })) }], 'cp', (o) => o.cp_curve.map((r) => ({ x: r.tip_speed_ratio, y: r.CP })))} />
      </div>}
    </> : <ReadyCard title="Ready to compute the power curve" detail="The power curve, the annual energy, the capacity factor and, with the costs, the LCOE."
      estimate={hawt ? null : 'A few seconds'} runLabel="Compute power curve" onRun={act} busy={busy} />;
  } else {
    const winds = (d.winds || []).filter((w) => w.enabled !== false);
    centre = !hawt ? <p className="m-0 text-[13px] text-nv-muted">Vertical-axis dynamics are planned.</p> : dynamics ? <>
      {dynShown && ranWith.dynamics !== dynShown && <Notice tone="info">Preview with the inputs on screen, not saved: Simulate keeps it with the version.</Notice>}
      <DynamicsCentre result={dynamics} previous={dynPrevious} design={tuning.design} compare={compare} context={context} live={tuning.live}
        onLive={tuning.setLive} previewing={tuning.previewing} rated={dynamics.values?.rated_rpm} />
    </> : <ReadyCard title="Ready to simulate the reference winds" detail="The controller in each reference wind: rotor speed, pitch and power in time, the overshoot, the settling, the pitch rate and the loop margins."
      checks={[['Controller', d.architecture === 'lqr' ? 'LQR, rotor speed and pitch' : `pitch PI, ${d.gains === 'manual' ? 'gains by hand' : 'from the bandwidth'}`],
        ['Reference winds', winds.length ? `${winds.length} ticked` : 'tick at least one', winds.length ? 'ok' : 'warn'],
        ['Rotor inertia', d.rotor_inertia_kg_m2 == null ? 'from the default blade layup' : 'given', d.rotor_inertia_kg_m2 == null ? 'warn' : 'ok']]}
      estimate={winds.some((w) => w.kind === 'turbulence') ? 'About 20 s' : 'About 10 s'} runLabel="Simulate" onRun={act} busy={busy} disabled={!winds.length} />;
  }

  if (view === 'acoustics') {
    const v = noise?.values;
    centre = noise ? <>
      <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
        <Metric label="Apparent sound power" value={formatValue(v.sound_power_dba, 3)} unit="dBA" sub="L_WA, IEC 61400-11" />
        <Metric label="At the IEC position" value={formatValue(v.reference_level_dba, 3)} unit="dBA" sub={`ground, ${formatValue(v.reference_distance_m, 3)} m downwind`} />
        <Metric label="Tip speed" value={formatValue(v.tip_speed_m_s, 3)} unit="m/s" sub={`${formatValue(v.rpm, 3)} rpm · λ ${formatValue(v.tip_speed_ratio, 2)}`} />
        <Metric label="Blade passing" value={formatValue(v.blade_passing_hz, 2)} unit="Hz" sub={`main source: ${(v.dominant_source || '—').replaceAll('_', ' ')}`} />
      </dl>
      <CompareTable compare={compare} result={noise} version={context.version} runLabel="Compute noise of"
        rows={[['Sound power', (r) => r.values.sound_power_dba, 'dBA', 3], ['At the IEC position', (r) => r.values.reference_level_dba, 'dBA', 3], ['Tip speed', (r) => r.values.tip_speed_m_s, 'm/s', 3]]} />
      <NoiseCharts angleLabel="from downwind °" angle={0}
        directivity={noise.around.map((r) => ({ angle_deg: r.angle_deg, overall_dba: r.overall_dba, broadband_dba: r.overall_dba, tonal_dba: -100 }))}
        spectrum={noise.spectrum} byDistance={noise.by_distance.map((r) => ({ distance_m: Math.max(r.distance_m, 2), overall_dba: r.overall_dba }))}
        compare={compare} read={(o) => ({ directivity: (o.around || []).map((r) => ({ angle_deg: r.angle_deg, overall_dba: r.overall_dba })), spectrum: o.spectrum,
          byDistance: (o.by_distance || []).map((r) => ({ distance_m: Math.max(r.distance_m, 2), overall_dba: r.overall_dba })) })} />
    </> : <ReadyCard title="Ready to compute the noise" detail="The sound power of the rotor, the level at the IEC position, the spectrum and the directivity."
      runLabel="Compute noise" onRun={act} busy={busy} />;
  }
  const titles = { acoustics: 'Acoustics · rotor noise', system: 'System · site and turbine', power: 'Power · drivetrain, power curve and energy', dynamics: 'Dynamics · control in reference winds' };
  const labels = { acoustics: 'Compute noise', site: 'Compute site', power: 'Compute power curve', dynamics: 'Simulate' };
  const result = { system: site, power, dynamics, acoustics: noise }[view];
  const rv = result?.values;
  const metrics = !rv ? null : {
    system: [['Wind at hub', formatValue(rv.mean_wind_hub_m_s, 3), 'm/s'], ['Operating', formatValue(rv.hours_operating, 4), 'h/yr'], ['Class', `${s.turbine_class}${s.turbulence_category}`]],
    power: [['Energy', formatValue(rv.aep_mwh, 3), 'MWh'], ['CF', formatValue(rv.capacity_factor * 100, 3), '%'], ['Rated', formatValue((p.rated_power_w || 0) / 1e3, 3), 'kW']],
    dynamics: [['Overshoot', formatValue(rv.rotor_speed_overshoot_pct, 3), '%'], ['Settling', formatValue(rv.settling_time_s, 3), 's'],
      ['Phase m.', rv.pitch_loop_phase_margin_deg == null ? '—' : formatValue(rv.pitch_loop_phase_margin_deg, 3), '°']],
    acoustics: [['L_WA', formatValue(rv.sound_power_dba, 3), 'dBA'], ['IEC pos.', formatValue(rv.reference_level_dba, 3), 'dBA'], ['Tip', formatValue(rv.tip_speed_m_s, 3), 'm/s']],
  }[view];
  const stale = Boolean(result) && ranWith[run] != null && ranWith[run] !== configKey(config);
  const side = <>
    <RunCard title={view === 'dynamics' && dynShown && ranWith.dynamics !== dynShown ? 'Preview (not saved)' : 'Latest run'} when={result ? savedAt(times[run]) : ''} stale={stale} onRun={act} runDisabled={busy || (view === 'dynamics' && !hawt)}
      metrics={metrics} empty="Not run yet." />
    {result && <p className="m-0 -mt-3 text-xs text-nv-muted">Saved with the version: change section and it is still here.</p>}
    {hawt && <div className="aspect-[4/3] w-full shrink-0 overflow-hidden rounded-lg border border-nv-line">
      <RotorViewport spec={spec} hubHeight={s.hub_height_m} /></div>}
    <p className="m-0 text-xs text-nv-muted">Rotor of this version: {spec.kind.toUpperCase()}, R {formatValue(spec.geometry?.radius_m, 3)} m,
      {' '}{spec.geometry?.blades} blades (Rotor section){hawt ? `, hub at ${formatValue(s.hub_height_m, 3)} m; drag to turn` : ''}.</p>
    <OptimisationCard kept={optimisation} section="wind" simulationId={simulation.id} view={view} label="Wind turbine" busy={busy}
      onApplied={async (out) => { await onApplied?.(out); load(); }} onShowWorkflow={onShowWorkflow} onError={setError} />
    {view === 'dynamics' && hawt && <LoopPanel design={tuning.design} error={tuning.designError} />}
    {view === 'acoustics' && result && <SourceTable sources={result.spectrum.sources} />}
    {result && <Notes notes={result.notes} />}
  </>;

  return <SheetLayout
    header={<SectionHeader title={titles[view]} context={context} kind={spec.kind} busy={busy || (view === 'dynamics' && !hawt)} dirty={dirty}
      onSave={() => save().catch((e) => setError(e.message))} onOptimise={onOpenWorkflow && hawt ? optimise : null}
      runLabel={labels[run]} onRun={act} auto={autoMode} hasResult={view === 'dynamics' && !hawt ? undefined : Boolean(result)} compare={view === 'dynamics' && !hawt ? null : compare} />}
    title={{ system: 'Site and turbine', power: 'Power', dynamics: 'Control', acoustics: 'Noise' }[view]} sections={sections} open={openId} onOpen={setSheetOpen}
    views={view === 'power' && power ? [['curve', 'Power curve'], ['energy', 'Energy']] : null} view={lens} onView={setLens}
    centre={<>{error && <Notice tone="err">{error}</Notice>}{centre}</>}
    side={side} />;
}
