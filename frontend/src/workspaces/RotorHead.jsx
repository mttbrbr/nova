import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Metric, Notice, Segmented } from '../ui/controls.jsx';
import { NumberInput, ReadyCard } from './sectionKit.jsx';
import RotorHeadMbdyn from './RotorHeadMbdyn.jsx';

// The rotor head of a helicopter-type drone (single rotor with a tail rotor, coaxial pair, tandem): hub type and
// hinges, blade pitch control through the swashplate, anti-torque, flybar, ground resonance. Inputs live in the
// vehicle sheet; the "Rotor head" view shows the hub schematic, the flapping and what the hub gives.

export const HELICOPTER_LAYOUTS = { single: 'single', coaxial: 'coaxial', tandem: 'tandem' };
export const HUB_TYPES = [['articulated', 'Articulated'], ['teetering', 'Teetering'], ['hingeless', 'Hingeless'], ['bearingless', 'Bearingless']];
const HUB_PRESETS = {
  articulated: { flap_hinge_offset_pct: 4, flap_spring_nm_per_rad: 0, lag_hinge_offset_pct: 6, precone_deg: 0 },
  teetering: { flap_hinge_offset_pct: 0, flap_spring_nm_per_rad: 0, lag_hinge_offset_pct: 0, precone_deg: 2.5 },
  hingeless: { flap_hinge_offset_pct: 10, lag_hinge_offset_pct: 10, precone_deg: 2.5 },
  bearingless: { flap_hinge_offset_pct: 8, lag_hinge_offset_pct: 8, precone_deg: 2.5 },
};
const HUB_NOTES = {
  articulated: 'Flap and lag hinges plus a feathering bearing for the pitch.',
  teetering: 'Two blades on one see-saw hinge at the shaft: no lag hinge, the coning fixed at the precone.',
  hingeless: 'Flexures in place of the flap and lag hinges, given as an equivalent hinge offset and spring.',
  bearingless: 'A flexbeam also takes the pitch (no feathering bearing): equivalent hinge offset and spring.',
};
const BLADE_MODELS = [['rigid', 'Rigid'], ['elastic', 'Elastic']];
const CONTROLS = [['collective_cyclic', 'Collective + cyclic'], ['collective', 'Collective only'], ['fixed', 'Fixed pitch (rpm)']];
const ORANGE = '#FF8533';
const CYAN = '#4CC9F0';
const VIOLET = '#B49CFB';
const GREY = '#9AA3AE';

export function rotorHeadSections({ head, setHead, layout }) {
  const set = (key, value) => setHead({ ...head, [key]: value });
  const group = (name, key, value) => setHead({ ...head, [name]: { ...(head[name] || {}), [key]: value } });
  const tail = head.tail || {}, fb = head.flybar || {}, support = head.support || {};
  const teeter = head.hub_type === 'teetering';
  const bs = head.blade_structure || {};
  const elastic = bs.model === 'elastic';
  const hubLabel = HUB_TYPES.find(([id]) => id === head.hub_type)?.[1] || head.hub_type;
  const control = CONTROLS.find(([id]) => id === head.control)?.[1] || head.control;
  return [
    { id: 'hub', label: 'Hub & hinges', tone: 'ok', summary: `${hubLabel.toLowerCase()}${teeter ? '' : ` · e ${formatValue(head.flap_hinge_offset_pct, 3)} %`}`, content: <>
      <Segmented label="Hub type" value={head.hub_type} onChange={(x) => setHead({ ...head, hub_type: x, ...HUB_PRESETS[x] })} options={HUB_TYPES} wrap />
      <p className="m-0 text-xs text-nv-muted">{HUB_NOTES[head.hub_type]}</p>
      {!teeter && <NumberInput label="Flap hinge offset e" unit="% R" value={head.flap_hinge_offset_pct} onChange={(x) => set('flap_hinge_offset_pct', x ?? 0)} />}
      <NumberInput label="Flap spring" unit="N·m/rad" value={head.flap_spring_nm_per_rad} onChange={(x) => set('flap_spring_nm_per_rad', x ?? 0)} />
      <NumberInput label="Precone" unit="°" value={head.precone_deg} onChange={(x) => set('precone_deg', x ?? 0)} />
      <NumberInput label="Pitch–flap δ₃" unit="°" value={head.delta3_deg} onChange={(x) => set('delta3_deg', x ?? 0)} />
      {!teeter && <>
        <NumberInput label="Lag hinge offset" unit="% R" value={head.lag_hinge_offset_pct} onChange={(x) => set('lag_hinge_offset_pct', x ?? 0)} />
        <NumberInput label="Lag spring" unit="N·m/rad" value={head.lag_spring_nm_per_rad} onChange={(x) => set('lag_spring_nm_per_rad', x ?? 0)} />
        <NumberInput label="Lag damper" unit="N·m·s/rad" value={head.lag_damper_nms_per_rad} onChange={(x) => set('lag_damper_nms_per_rad', x)} placeholder="none" />
        <NumberInput label="Flap stop down" unit="°" value={head.flap_stop_down_deg} onChange={(x) => set('flap_stop_down_deg', x ?? -4)} />
        <NumberInput label="Flap stop up" unit="°" value={head.flap_stop_up_deg} onChange={(x) => set('flap_stop_up_deg', x ?? 18)} />
      </>}
      <NumberInput label="Blade mass" unit="g" scale={1e-3} value={head.blade_mass_kg} onChange={(x) => set('blade_mass_kg', x)} placeholder="from the chord" />
      <NumberInput label="Hub above the CG" unit="mm" scale={1e-3} value={head.mast_height_m} onChange={(x) => set('mast_height_m', x)} placeholder="0.25 R" />
    </> },
    { id: 'blade_structure', label: 'Blade structure', tone: 'ok',
      summary: elastic ? `elastic · ${bs.elements ?? 4} beam elements${[bs.flap_stiffness_nm2, bs.lag_stiffness_nm2, bs.torsion_stiffness_nm2].some((x) => x == null) ? ' · EI, GJ estimated' : ''}` : 'rigid blade (MBDyn)', content: <>
      <Segmented label="Blade in MBDyn" value={elastic ? 'elastic' : 'rigid'} onChange={(x) => group('blade_structure', 'model', x)} options={BLADE_MODELS} />
      <p className="m-0 text-xs text-nv-muted">{elastic ? 'Beam elements outboard of the pitch bearing: tip deflection, twist and the elastic flap, lag and torsion frequencies in the MBDyn check. Empty stiffnesses are estimated from a thin-walled carbon/epoxy section of the chord.'
        : 'One rigid body on the hinges in the MBDyn check, as the closed form.'}</p>
      {elastic && <>
        <NumberInput label="Flapwise EI" unit="N·m²" value={bs.flap_stiffness_nm2} onChange={(x) => group('blade_structure', 'flap_stiffness_nm2', x)} placeholder="estimated" />
        <NumberInput label="Chordwise EI" unit="N·m²" value={bs.lag_stiffness_nm2} onChange={(x) => group('blade_structure', 'lag_stiffness_nm2', x)} placeholder="estimated" />
        <NumberInput label="Torsional GJ" unit="N·m²" value={bs.torsion_stiffness_nm2} onChange={(x) => group('blade_structure', 'torsion_stiffness_nm2', x)} placeholder="estimated" />
        <NumberInput label="Mass per length" unit="g/m" scale={1e-3} value={bs.mass_per_length_kg_m} onChange={(x) => group('blade_structure', 'mass_per_length_kg_m', x)} placeholder="blade mass / span" />
        <NumberInput label="Beam elements" unit="" value={bs.elements} onChange={(x) => group('blade_structure', 'elements', x == null ? 4 : Math.round(x))} placeholder="4" />
        <NumberInput label="Structural damping" unit="%" scale={0.01} value={bs.damping_ratio ?? 0.01} onChange={(x) => group('blade_structure', 'damping_ratio', x ?? 0.01)} />
      </>}
    </> },
    { id: 'pitch_control', label: 'Pitch control', tone: 'ok',
      summary: head.control === 'collective_cyclic' ? `swashplate ${head.servos} × ${formatValue(head.servo_spacing_deg, 3)}°` : control.toLowerCase(), content: <>
      <Segmented label="Blade pitch" value={head.control} onChange={(x) => set('control', x)} options={CONTROLS} wrap />
      <NumberInput label="Rotor speed" unit="rpm" value={head.rpm} onChange={(x) => set('rpm', x)} placeholder="C_T/σ 0.08" />
      {head.control !== 'fixed' && <>
        <NumberInput label="Collective min" unit="°" value={head.collective_min_deg} onChange={(x) => set('collective_min_deg', x ?? -2)} />
        <NumberInput label="Collective max" unit="°" value={head.collective_max_deg} onChange={(x) => set('collective_max_deg', x ?? 14)} />
      </>}
      {head.control === 'collective_cyclic' && <>
        <NumberInput label="Cyclic range ±" unit="°" value={head.cyclic_max_deg} onChange={(x) => set('cyclic_max_deg', x ?? 8)} />
        <NumberInput label="Control phase" unit="°" value={head.control_phase_deg} onChange={(x) => set('control_phase_deg', x)} placeholder="the flapping lag" />
        <NumberInput label="Servos" unit="" value={head.servos} onChange={(x) => set('servos', x ?? 3)} />
        <NumberInput label="Servo spacing" unit="°" value={head.servo_spacing_deg} onChange={(x) => set('servo_spacing_deg', x ?? 120)} />
      </>}
      {head.control !== 'fixed' && <NumberInput label="Servo bandwidth" unit="Hz" value={head.servo_bandwidth_hz} onChange={(x) => set('servo_bandwidth_hz', x ?? 12)} />}
      <p className="m-0 text-xs text-nv-muted">{head.control === 'collective_cyclic' ? 'Swashplate: lifting it changes the collective, tilting it the cyclic. The control phase cancels the flapping lag; empty, it is set to it.'
        : head.control === 'collective' ? 'Variable pitch at constant rotor speed, no cyclic (multirotor-style control of the attitude).' : 'Fixed blades: the thrust follows the rotor speed.'}</p>
    </> },
    layout === 'single' ? { id: 'anti_torque', label: 'Anti-torque', tone: 'ok', summary: `tail rotor · arm ${tail.arm_m == null ? '1.18 R' : `${formatValue(tail.arm_m, 3)} m`}`, content: <>
      <NumberInput label="Tail rotor radius" unit="mm" scale={1e-3} value={tail.radius_m} onChange={(x) => group('tail', 'radius_m', x)} placeholder="0.18 R" />
      <NumberInput label="Tail blades" unit="" value={tail.blades} onChange={(x) => group('tail', 'blades', x ?? 2)} />
      <NumberInput label="Tail chord" unit="mm" scale={1e-3} value={tail.chord_m} onChange={(x) => group('tail', 'chord_m', x)} placeholder="scaled" />
      <NumberInput label="Tail arm" unit="mm" scale={1e-3} value={tail.arm_m} onChange={(x) => group('tail', 'arm_m', x)} placeholder="1.18 R" />
      <NumberInput label="Tip speed / main" unit="" value={tail.tip_speed_ratio} onChange={(x) => group('tail', 'tip_speed_ratio', x ?? 1)} />
    </> } : layout === 'coaxial' ? { id: 'anti_torque', label: 'Coaxial pair', tone: 'ok', summary: 'counter-rotating · yaw by differential collective', content: <>
      <NumberInput label="Rotor spacing" unit="mm" scale={1e-3} value={head.coaxial?.spacing_m} onChange={(x) => group('coaxial', 'spacing_m', x)} placeholder="0.2 R" />
    </> } : { id: 'anti_torque', label: 'Tandem rotors', tone: 'ok', summary: 'counter-rotating · fore and aft', content: <>
      <NumberInput label="Rotor separation" unit="mm" scale={1e-3} value={head.tandem?.separation_m} onChange={(x) => group('tandem', 'separation_m', x)} placeholder="1.7 R" />
      <p className="m-0 text-xs text-nv-muted">Below two radii the disks overlap and the induced power grows.</p>
    </> },
    { id: 'flybar', label: 'Flybar', tone: fb.enabled ? 'ok' : 'muted', summary: fb.enabled ? `Bell–Hiller · ${formatValue(fb.hiller_ratio, 2)} Hiller` : 'none (flybarless)', content: <>
      <Segmented label="Flybar" value={fb.enabled ? 'on' : 'off'} onChange={(x) => group('flybar', 'enabled', x === 'on')} options={[['off', 'Flybarless'], ['on', 'Bell–Hiller']]} />
      {fb.enabled && <>
        <NumberInput label="Paddle Lock number" unit="" value={fb.paddle_lock_number} onChange={(x) => group('flybar', 'paddle_lock_number', x ?? 1.2)} />
        <NumberInput label="Hiller ratio" unit="" value={fb.hiller_ratio} onChange={(x) => group('flybar', 'hiller_ratio', x ?? 0.5)} />
      </>}
    </> },
    { id: 'ground_resonance', label: 'Ground resonance', tone: support.body_frequency_hz ? 'ok' : 'muted',
      summary: support.body_frequency_hz ? `body ${formatValue(support.body_frequency_hz, 3)} Hz` : 'give the landing-gear frequency', content: <>
      <NumberInput label="Body on its gear" unit="Hz" value={support.body_frequency_hz} onChange={(x) => group('support', 'body_frequency_hz', x)} />
      <NumberInput label="Body damping" unit="" value={support.body_damping_ratio} onChange={(x) => group('support', 'body_damping_ratio', x ?? 0.05)} />
      <p className="m-0 text-xs text-nv-muted">Roll or pitch of the vehicle on the landing gear, in Hz. The stability itself needs the MBDyn run.</p>
    </> },
    { id: 'rotor_aero', label: 'Blade aerodynamics', tone: 'ok', summary: `a ${formatValue(head.lift_slope_per_rad, 3)} /rad · C_d0 ${formatValue(head.profile_drag, 3)}`, content: <>
      <NumberInput label="Lift slope" unit="/rad" value={head.lift_slope_per_rad} onChange={(x) => set('lift_slope_per_rad', x ?? 5.73)} />
      <NumberInput label="Profile drag C_d0" unit="" value={head.profile_drag} onChange={(x) => set('profile_drag', x ?? 0.011)} />
      <NumberInput label="Forward speed" unit="m/s" value={head.forward_speed_m_s} onChange={(x) => set('forward_speed_m_s', x ?? 0)} />
      <p className="m-0 text-xs text-nv-muted">The forward speed sets the flapping shown over one revolution.</p>
    </> },
    { id: 'drivetrain', label: 'Drivetrain', tone: 'ok',
      summary: `${head.drive?.gear_ratio == null ? 'gear ratio from the motor' : `${formatValue(head.drive.gear_ratio, 3)}:1`} · ${formatValue((head.drive?.gear_efficiency ?? 0.95) * 100, 3)} %`, content: <>
      <NumberInput label="Gear ratio motor : rotor" unit="" value={head.drive?.gear_ratio} onChange={(x) => group('drive', 'gear_ratio', x)} placeholder="85 % of no-load speed" />
      <NumberInput label="Gear efficiency" unit="%" scale={0.01} value={head.drive?.gear_efficiency ?? 0.95} onChange={(x) => group('drive', 'gear_efficiency', x ?? 0.95)} />
      <p className="m-0 text-xs text-nv-muted">One motor per main rotor (the tail rotor geared to the main one), the motor and battery of the Power section.</p>
    </> },
  ];
}

// The hub, not to scale: mast, swashplate and pitch links, then the hinges of the chosen hub type on one blade.
function HubSchematic({ geometry, values }) {
  const type = geometry.hub_type;
  const e = geometry.radius_m ? geometry.flap_hinge_m / geometry.radius_m : 0;
  const hingeX = 530 + Math.max(e, 0.02) * 1200;
  const label = (x, y, text, fill = '#C4CAD2') => <text x={x} y={y} fill={fill} fontSize="13">{text}</text>;
  return <svg viewBox="0 0 1000 430" className="h-auto w-full" role="img"
    aria-label={`Hub schematic, ${type}: mast, swashplate with ${values.servo_travel_deg ? 'servos' : 'no servos'}, the hinges of one blade`}>
    <g stroke="#3A414C" strokeWidth="2" fill="none">
      <path d="M500 420V120" />
      <ellipse cx="500" cy="330" rx="150" ry="22" stroke={VIOLET} /><ellipse cx="500" cy="316" rx="150" ry="22" stroke={VIOLET} strokeDasharray="5 4" />
      <path d="M380 360v40M500 352v48M620 360v40" stroke={GREY} />
      <path d="M420 312L450 175M580 312L550 175" stroke={VIOLET} />
      <rect x="470" y="110" width="60" height="40" rx="6" stroke="#E6E8EB" />
    </g>
    {type === 'teetering' ? <g>
      <path d="M470 130L40 112M530 130L960 112" stroke={ORANGE} strokeWidth="3" fill="none" />
      <circle cx="500" cy="130" r="11" fill="#0B0D10" stroke={ORANGE} strokeWidth="2" />
      {label(520, 100, 'teeter hinge at the shaft')}
    </g> : type === 'articulated' ? <g>
      <path d={`M530 130H${hingeX}M470 130H${1000 - hingeX}`} stroke={ORANGE} strokeWidth="3" fill="none" />
      <path d={`M${hingeX + 40} 130L960 112M${960 - hingeX} 130L40 112`} stroke={ORANGE} strokeWidth="3" fill="none" />
      <g fill="#0B0D10" stroke={ORANGE} strokeWidth="2"><circle cx={hingeX} cy="130" r="9" /><circle cx={1000 - hingeX} cy="130" r="9" />
        <rect x={hingeX + 12} y="120" width="22" height="20" rx="4" /><rect x={1000 - hingeX - 34} y="120" width="22" height="20" rx="4" /></g>
      {label(hingeX - 30, 100, `flap hinge · e = ${formatValue(e * 100, 3)} % R`)}{label(hingeX + 10, 162, 'lag hinge + damper')}
    </g> : <g>
      <path d={`M530 130H${hingeX}`} stroke={ORANGE} strokeWidth="9" fill="none" /><path d={`M470 130H${1000 - hingeX}`} stroke={ORANGE} strokeWidth="9" fill="none" />
      <path d={`M${hingeX} 130L960 112M${1000 - hingeX} 130L40 112`} stroke={ORANGE} strokeWidth="3" fill="none" />
      {label(hingeX - 40, 100, `${type === 'bearingless' ? 'flexbeam (flap, lag, pitch)' : 'flexure (flap, lag)'} · equivalent e = ${formatValue(e * 100, 3)} % R`)}
    </g>}
    {label(660, 330, 'swashplate: tilt = cyclic, lift = collective', VIOLET)}
    {label(470, 246, 'pitch links', VIOLET)}{label(512, 426, 'mast', '#7C8590')}
    {label(300, 416, 'servo', GREY)}{label(630, 416, 'servo', GREY)}
  </svg>;
}

function KeyValues({ title, rows, note, warn }) {
  return <div className={`flex flex-col gap-1.5 rounded-lg border p-3 text-[13px] ${warn ? 'border-nv-warn/50' : 'border-nv-line'}`}>
    <span className="font-medium text-nv-ink-strong">{title}</span>
    {rows.filter(Boolean).map(([label, value, hot]) => <span key={label} className="flex justify-between gap-3 text-nv-muted">
      <span>{label}</span><span className={`font-mono ${hot ? 'text-nv-warn-ink' : 'text-nv-ink'}`}>{value}</span></span>)}
    {note && <span className="text-xs text-nv-muted">{note}</span>}
  </div>;
}

// The electric side of the helicopter (also shown in the Power section): hover with the tail rotor, the drive, the envelope.
export function ForwardCard({ summary: s, title = 'Electric drive and envelope' }) {
  return <KeyValues title={title} rows={[
    ['hover, electrical', `${formatValue(s.hover_electrical_power_w, 3)} W`],
    s.hover_tail_power_w > 0 && ['of which tail rotor (shaft)', `${formatValue(s.hover_tail_power_w, 3)} W`],
    s.hover_throttle != null && ['hover throttle', `${formatValue(s.hover_throttle * 100, 3)} %`, s.hover_throttle > 0.85],
    ['hover endurance', `${formatValue(s.hover_endurance_min, 3)} min`],
    ['best range speed', s.best_range_speed_m_s == null ? '—' : `${formatValue(s.best_range_speed_m_s, 3)} m/s`],
    ['gear ratio', `${formatValue(s.gear_ratio, 3)}:1 · motor ${formatValue(s.motor_rpm, 4)} rpm`],
    s.retreating_stall_speed_m_s != null && ['retreating-blade stall from', `${formatValue(s.retreating_stall_speed_m_s, 3)} m/s`,
      s.max_speed_m_s != null && s.retreating_stall_speed_m_s <= s.max_speed_m_s],
  ]} note={`Momentum and blade element, uniform inflow; profile power × (1 + ${formatValue(s.profile_factor, 3)} μ²) (Leishman).`} />;
}

// Level flight against speed: trim (collective, cyclic), the power the rotors need and what the battery gives.
// The curves stop at the top speed within the collective, cyclic and power limits.
const TEAL = '#5FB0B7';
const LIMITS = { collective: 'collective range', cyclic: 'cyclic range', power: 'motor or battery' };
function ForwardFlight({ result }) {
  const s = result.forward_summary;
  const all = result.forward_curve || [];
  if (!s || all.length < 2) return null;
  const limit = (s.max_speed_limit || []).map((k) => LIMITS[k] || k).join(' and ');
  // hover itself beyond a limit: no level flight to show
  if (s.max_speed_m_s == null && limit) return <Notice tone="warn">No trimmed level flight: already in hover the {limit} limit is reached
    {s.hover_throttle > 1 ? ` (throttle ${formatValue(s.hover_throttle * 100, 3)} %)` : ''}. Lighten the vehicle, or change the motor, the gear ratio or the rotor speed.</Notice>;
  const rows = s.max_speed_m_s == null ? all : all.filter((r) => r.speed_m_s <= s.max_speed_m_s + 1e-9);
  if (rows.length < 2) return null;
  const top = rows[rows.length - 1].speed_m_s;
  const round = (x) => Number(x.toPrecision(3));
  const axis = { xLabel: 'speed m/s', xDomain: [0, top], xTicks: [0, round(top / 2), round(top)] };
  const line = (id, label, color, key, extra = {}) => ({ id, label, color, points: rows.map((r) => ({ x: r.speed_m_s, y: r[key] })), ...extra });
  const tail = rows.some((r) => r.tail_power_w > 0);
  return <section aria-label="Forward flight" className="flex flex-col gap-4">
    <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
      <Metric label="Best range" value={s.best_range_km == null ? '—' : formatValue(s.best_range_km, 3)} unit="km"
        sub={s.best_range_speed_m_s == null ? '' : `at ${formatValue(s.best_range_speed_m_s, 3)} m/s`} />
      <Metric label="Best endurance" value={s.best_endurance_min == null ? '—' : formatValue(s.best_endurance_min, 3)} unit="min"
        sub={s.best_endurance_speed_m_s == null ? '' : `at ${formatValue(s.best_endurance_speed_m_s, 3)} m/s · hover ${formatValue(s.hover_endurance_min, 3)} min`} />
      <Metric label="Minimum power" value={formatValue(s.min_power_w, 3)} unit="W" sub={`at ${formatValue(s.min_power_speed_m_s, 3)} m/s · hover ${formatValue(s.hover_shaft_power_w, 3)} W`} />
      <Metric label="Top speed" value={s.max_speed_m_s == null ? '—' : formatValue(s.max_speed_m_s, 3)} unit="m/s" sub={limit ? `${limit} limit` : 'no limit in the sweep'} />
    </dl>
    <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
      <LineChart title="Power required (shaft)" unit="W" {...axis} legend
        series={[line('total', 'total', ORANGE, 'power_w'), line('induced', 'induced', CYAN, 'induced_power_w'),
          line('profile', 'profile', VIOLET, 'profile_power_w'), line('parasite', 'parasite', GREY, 'parasite_power_w', { dashed: true }),
          ...(tail ? [line('tail', 'tail rotor', TEAL, 'tail_power_w', { dashed: true })] : [])]} />
      <LineChart title="Controls in trim" unit="°" {...axis} legend
        series={[line('collective', 'collective θ₇₅', ORANGE, 'collective_deg'), line('long', 'longitudinal cyclic (forward)', CYAN, 'cyclic_long_deg'),
          line('lat', 'lateral cyclic', VIOLET, 'cyclic_lat_deg', { dashed: true })]} />
      <LineChart title="Endurance" unit="min" {...axis} series={[line('endurance', 'endurance', ORANGE, 'endurance_min')]} />
      <LineChart title="Range" unit="km" {...axis} series={[line('range', 'range', CYAN, 'range_km')]} />
    </div>
  </section>;
}

export function RotorHeadCentre({ result, busy, onRun, mbdyn }) {
  if (!result) return <ReadyCard title="Ready to compute the rotor head" estimate="Under a second" runLabel="Compute rotor head" onRun={onRun} busy={busy}
    detail="Hover and forward-flight trim, power, endurance and range, blade flapping, hub moment and control power, swashplate mixing, anti-torque, flybar and the ground-resonance check, from the blade of the Propeller section." />;
  const v = result.values;
  const flapping = result.flapping || [];
  const series = [
    { id: 'hover', label: 'hover', color: GREY, dashed: true, points: flapping.map((f) => ({ x: f.azimuth_deg, y: f.hover_deg })) },
    ...(v.control_power_nm_per_deg > 0 ? [{ id: 'cyclic', label: 'full cyclic, hover', color: VIOLET, points: flapping.map((f) => ({ x: f.azimuth_deg, y: f.full_cyclic_deg })) }] : []),
    { id: 'forward', label: `forward flight μ ${formatValue(v.advance_ratio, 2)}`, color: ORANGE, points: flapping.map((f) => ({ x: f.azimuth_deg, y: f.forward_flight_deg })) },
  ];
  const gr = result.ground_resonance || [];
  return <>
    <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
      <Metric label="Rotor speed" value={formatValue(v.rotor_rpm, 4)} unit="rpm" sub={`tip ${formatValue(v.tip_speed_m_s, 3)} m/s`} />
      <Metric label="Collective for hover" value={formatValue(v.collective_hover_deg, 3)} unit="°" sub={`C_T/σ ${formatValue(v.blade_loading, 2)}`} />
      <Metric label="Hover power" value={formatValue(v.hover_power_w, 3)} unit="W" sub={`FoM ${formatValue(v.figure_of_merit, 2)}`} />
      <Metric label="Lock number" value={formatValue(v.lock_number, 3)} sub={`ν_β ${formatValue(v.flap_frequency_per_rev, 3)} /rev`} />
    </dl>
    <section aria-label="Hub schematic" className="flex flex-col gap-2 rounded-lg border border-nv-line p-3">
      <span className="text-xs text-nv-muted">Schematic, not to scale: it follows the hub type and the hinge offset</span>
      <HubSchematic geometry={result.geometry} values={v} />
    </section>
    <ForwardFlight result={result} />
    <LineChart title="Blade flapping over one revolution" unit="°" xLabel="azimuth °" xDomain={[0, 360]} xTicks={[0, 90, 180, 270, 360]} legend series={series} />
    {gr.length > 0 && <LineChart title="Ground resonance" unit="Hz" xLabel="rotor speed rpm" legend
      series={[{ id: 'lag', label: 'regressing lag mode', color: ORANGE, points: gr.map((g) => ({ x: g.rpm, y: g.regressing_lag_hz })) },
        { id: 'body', label: 'body on its gear', color: CYAN, dashed: true, points: gr.map((g) => ({ x: g.rpm, y: g.body_hz })) }]} />}
    {result.mixing?.length > 0 && <table className="w-full border-collapse text-[12.5px]"><caption className="pb-2 text-left text-[13px] font-medium text-nv-ink-strong">Swashplate mixing: servo motion per degree of blade pitch</caption>
      <thead><tr className="text-nv-muted">{['Servo', 'At azimuth °', 'Collective', 'Longitudinal cyclic', 'Lateral cyclic'].map((x) => <th key={x} scope="col" className="py-1 text-right font-normal first:text-left">{x}</th>)}</tr></thead>
      <tbody>{result.mixing.map((m) => <tr key={m.servo} className="border-t border-nv-line">
        <th scope="row" className="py-1.5 text-left font-normal">{m.servo}</th><td className="py-1.5 text-right font-mono">{formatValue(m.azimuth_deg, 3)}</td>
        <td className="py-1.5 text-right font-mono">{formatValue(m.collective, 3)}</td><td className="py-1.5 text-right font-mono">{formatValue(m.longitudinal, 3)}</td>
        <td className="py-1.5 text-right font-mono">{formatValue(m.lateral, 3)}</td></tr>)}</tbody></table>}
    {mbdyn && <RotorHeadMbdyn {...mbdyn} />}
  </>;
}

export function RotorHeadSide({ result }) {
  if (!result) return null;
  const v = result.values;
  const deg = (x, d = 3) => (x == null ? '—' : `${formatValue(x, d)}°`);
  return <>
    <KeyValues title="What the hub gives" rows={[
      ['flap frequency ν_β', `${formatValue(v.flap_frequency_per_rev, 3)} /rev`],
      ['lag frequency ν_ζ', v.lag_frequency_per_rev == null ? 'stiff in-plane' : `${formatValue(v.lag_frequency_per_rev, 3)} /rev`, v.lag_frequency_per_rev != null && v.lag_frequency_per_rev < 1],
      v.lag_damping_ratio != null && ['lag damping', `${formatValue(v.lag_damping_ratio * 100, 3)} %`],
      ['coning in hover', deg(v.coning_deg)],
      ['flapping lag', deg(v.flap_phase_lag_deg)],
      ['control phase', `${deg(v.control_phase_deg)}${Math.abs(v.cross_coupling_deg) > 1 ? ` (cross ${deg(v.cross_coupling_deg, 2)})` : ''}`, Math.abs(v.cross_coupling_deg) > 10],
      ['flapping per cyclic', `${formatValue(v.flapping_per_cyclic, 3)} °/°`],
      ['hub stiffness', `${formatValue(v.hub_stiffness_nm_per_rad, 3)} N·m/rad`],
      ['control power', `${formatValue(v.control_power_nm_per_deg, 3)} N·m/°`],
      v.pitch_acceleration_deg_s2_per_deg != null && ['pitch acceleration', `${formatValue(v.pitch_acceleration_deg_s2_per_deg, 3)} °/s² per °`],
      ['flapping time constant', v.flap_time_constant_s == null ? '—' : `${formatValue(v.flap_time_constant_s * 1000, 3)} ms`],
      ['flapping range', `${deg(v.flap_min_deg, 2)} … ${deg(v.flap_max_deg, 2)}`],
    ]} note="Rigid blade on an equivalent hinge (Padfield; Johnson): the aeroelastic run is MBDyn." />
    {result.blade_structure && <KeyValues title="Elastic blade (MBDyn check)" rows={[
      ...[['flapwise EI', 'flap_stiffness_nm2'], ['chordwise EI', 'lag_stiffness_nm2'], ['torsional GJ', 'torsion_stiffness_nm2']].map(([label, key]) =>
        [label, `${formatValue(result.blade_structure[key], 3)} N·m²${result.blade_structure.estimated.includes(key) ? ' (estimated)' : ''}`]),
      ['first elastic flap', `${formatValue(result.blade_structure.flap_elastic_per_rev, 3)} /rev`],
      ['first elastic lag', `${formatValue(result.blade_structure.lag_elastic_per_rev, 3)} /rev`],
      ['first torsion', `${formatValue(result.blade_structure.torsion_per_rev, 3)} /rev`],
    ]} note="Uniform beam on its hinge, Southwell's formula with Rayleigh's coefficient (Southwell & Gough; Johnson)." />}
    {result.tail && <KeyValues title="Tail rotor" rows={[['thrust', `${formatValue(result.tail.thrust_n, 3)} N`], ['pitch', deg(result.tail.pitch_deg)],
      ['speed', `${formatValue(result.tail.rpm, 4)} rpm (×${formatValue(result.tail.gear_ratio, 3)})`], ['power', `${formatValue(result.tail.power_w, 3)} W · ${formatValue(result.tail.power_share_pct, 3)} %`]]} />}
    {result.forward_summary && <ForwardCard summary={result.forward_summary} />}
    {result.flybar && <KeyValues title="Flybar" rows={[['time constant', `${formatValue(result.flybar.time_constant_s * 1000, 3)} ms`],
      ['added rate damping', `${formatValue(result.flybar.rate_damping_nms, 3)} N·m·s`],
      result.flybar.damping_ratio_to_rotor != null && ['against the rotor alone', `×${formatValue(result.flybar.damping_ratio_to_rotor, 3)}`]]} />}
  </>;
}
