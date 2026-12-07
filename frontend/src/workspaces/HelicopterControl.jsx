import { RotateCcw } from 'lucide-react';
import { useEffect, useRef, useState } from 'react';
import { request } from '../backend.js';
import { formatValue } from '../lib/blade.js';
import LineChart from '../ui/LineChart.jsx';
import { Metric, Segmented } from '../ui/controls.jsx';
import { NumberInput, ReadyCard, configKey } from './sectionKit.jsx';
import { CompareTable, withCompare } from './compareKit.jsx';
import { Cell, GainInput, MatrixEditor } from './WindDynamics.jsx';

// Dynamics of a helicopter-type drone (single rotor with a tail rotor, coaxial, tandem): the flight controller driving
// collective, longitudinal and lateral cyclic and pedal — PID cascade from bandwidths or by hand, LQR from weights or
// one knob with Q, R and K entry by entry — its loop margins and poles (updated as you tune, before any run) and the
// flight of the drone scenario; with "Re-run as I tune" the scenario is flown again and the previous response is dashed.

const ORANGE = '#FF8533';
const CYAN = '#4CC9F0';
const VIOLET = '#B49CFB';
const GREEN = '#7BD88F';
const GREY = '#9AA3AE';
const BEFORE = { color: '#8C95A1', dash: '6 4' };
const LIVE_KEY = 'nova.helicopterControl.live';
const AXES = [['collective', 'Collective'], ['longitudinal', 'Longitudinal'], ['lateral', 'Lateral'], ['pedal', 'Pedal']];
const STATE_SHORT = ['x', 'y', 'z', 'u', 'v', 'w', 'φ', 'θ', 'ψ', 'p', 'q', 'r', 'θ₀', 'lon', 'lat', 'ped', '∫x', '∫y', '∫z', '∫ψ'];
const INPUT_SHORT = ['θ₀', 'lon', 'lat', 'ped'];
export const PEDAL_LABEL = { single: 'Tail-rotor pitch', coaxial: 'Differential collective', tandem: 'Differential lateral cyclic' };
const LONGITUDINAL_LABEL = { single: 'Longitudinal cyclic', coaxial: 'Longitudinal cyclic', tandem: 'Differential collective' };
const GAIN_GROUPS = [['Roll rate → lateral cyclic', ['roll_rate_kp', 'roll_rate_ki', 'roll_rate_kd']],
  ['Pitch rate → longitudinal', ['pitch_rate_kp', 'pitch_rate_ki', 'pitch_rate_kd']], ['Yaw rate → pedal', ['yaw_rate_kp', 'yaw_rate_ki', 'yaw_rate_kd']],
  ['Attitude, velocity, position', ['angle_kp', 'velocity_kp', 'velocity_ki', 'position_kp']], ['Altitude → collective', ['altitude_kp', 'altitude_kd', 'altitude_ki']]];
const SHORT_GAIN = { roll_rate_kp: 'K_P', roll_rate_ki: 'K_I', roll_rate_kd: 'K_D', pitch_rate_kp: 'K_P', pitch_rate_ki: 'K_I', pitch_rate_kd: 'K_D',
  yaw_rate_kp: 'K_P', yaw_rate_ki: 'K_I', yaw_rate_kd: 'K_D', angle_kp: 'Att K_P', velocity_kp: 'Vel K_P', velocity_ki: 'Vel K_I', position_kp: 'Pos K_P',
  altitude_kp: 'K_P', altitude_kd: 'K_D', altitude_ki: 'K_I' };

// ------------------------------------------------------------------ design and live re-run

export function useHelicopterTuning({ simulationId, config, canonical, airfoil, active, hasResult, shownKey, onPreview }) {
  const [design, setDesign] = useState(null);
  const [designError, setDesignError] = useState('');
  const [previewing, setPreviewing] = useState(false);
  const [live, setLiveState] = useState(() => { try { return localStorage.getItem(LIVE_KEY) !== 'off'; } catch { return true; } });
  const setLive = (on) => { setLiveState(on); try { localStorage.setItem(LIVE_KEY, on ? 'on' : 'off'); } catch { /* private mode */ } };
  const key = config ? configKey({ c: config.helicopter_control, h: config.rotor_head, v: config.vehicle, p: config.propeller, m: config.motor,
    b: config.battery, dt: config.scenario?.dt_s, g: canonical?.stations?.length ? canonical : null, a: airfoil }) : '';
  const fullKey = config ? configKey(config) : '';
  const body = { config, canonical: canonical?.stations?.length ? canonical : null, airfoil };
  const latest = useRef(0);
  const preview = useRef(onPreview);
  preview.current = onPreview;
  useEffect(() => {
    if (!active || !config || !simulationId) return undefined;
    const ticket = ++latest.current;
    const timer = setTimeout(() => {
      request(`/v2/simulations/${simulationId}/drone/flight_design`, body)
        .then((out) => { if (ticket === latest.current) { setDesign(out); setDesignError(''); } })
        .catch((e) => { if (ticket === latest.current) setDesignError(e.message); });
    }, 300);
    return () => clearTimeout(timer);
    // the inputs are read through key
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [active, simulationId, key]);
  const run = useRef(0);
  useEffect(() => {
    if (!active || !live || !hasResult || !config || !simulationId || !shownKey || shownKey === fullKey) return undefined;
    const ticket = ++run.current;
    const timer = setTimeout(() => {
      setPreviewing(true);
      request(`/v2/simulations/${simulationId}/drone/flight_preview`, body)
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

function KEditor({ lqr, onChange }) {
  const K = lqr.K;
  const commit = (i, j, x) => onChange(K.map((row, a) => row.map((v, b) => (a === i && b === j ? x : v))));
  return <div className="flex flex-col gap-1.5">
    <div className="flex items-center gap-2 text-[12.5px]"><span className="font-medium text-nv-ink">K</span>
      <span className="text-[11.5px] text-nv-muted">{lqr.K_manual ? 'given by hand: the Riccati solution is not used' : 'optimal for Q and R'}</span><span className="flex-1" />
      {lqr.K_manual && <button type="button" onClick={() => onChange(null)} className="inline-flex items-center gap-1 text-[11.5px] text-nv-reference hover:text-nv-ink">
        <RotateCcw size={11} aria-hidden="true" />Use the optimal gains</button>}</div>
    <div className="overflow-x-auto"><div className="grid gap-1" style={{ gridTemplateColumns: `32px repeat(${STATE_SHORT.length}, 58px)` }}>
      <span />{STATE_SHORT.map((l) => <span key={l} className="text-center font-mono text-[11px] text-nv-muted">{l}</span>)}
      {K.map((row, i) => <div key={INPUT_SHORT[i]} className="contents">
        <span className="self-center font-mono text-[11px] text-nv-muted">{INPUT_SHORT[i]}</span>
        {row.map((x, j) => <Cell key={STATE_SHORT[j]} label={`K ${INPUT_SHORT[i]} ${STATE_SHORT[j]}`} value={x} manual={lqr.K_manual} onCommit={(v) => commit(i, j, v)} />)}
      </div>)}
    </div></div>
  </div>;
}

// The sheet sections of the helicopter Dynamics view (the scenario section is the drone's)
export function helicopterSections({ hc, setHc, head, setHead, layout, design, compare, setCompare }) {
  const set = (key, value) => setHc({ ...hc, [key]: value });
  const goals = hc.goals || {};
  const setGoal = (key, value) => set('goals', { ...goals, [key]: value });
  const lqr = hc.lqr || {};
  const setLqr = (key, value) => set('lqr', { ...lqr, [key]: value });
  const advanced = lqr.advanced || {};
  const setAdvanced = (key, value) => setLqr('advanced', { ...advanced, [key]: value });
  const isLqr = hc.architecture === 'lqr';
  const manual = hc.gains === 'manual';
  const rows = Object.fromEntries((design?.pid?.gains || []).map((g) => [g.key, g]));
  const anyManual = advanced.Q != null || advanced.R != null || advanced.K != null;
  const L = design?.lqr;
  const setHeadKey = (key, value) => setHead({ ...head, [key]: value });
  const pedal = PEDAL_LABEL[layout];
  return [
    { id: 'architecture', label: 'Architecture', summary: isLqr ? `LQR · ${lqr.tuning === 'goal' ? 'one knob' : 'weights'}${anyManual ? ' · matrices by hand' : ''}`
      : `PID cascade · ${manual ? 'gains by hand' : 'from the bandwidths'}`, tone: 'ok', show: true, content: <>
      <Segmented label="Controller architecture" value={isLqr ? 'lqr' : 'pid'} onChange={(x) => set('architecture', x)} options={[['pid', 'PID cascade'], ['lqr', 'LQR']]} />
      <label className="flex items-center gap-2 text-[12.5px] text-nv-muted"><input type="checkbox" className="accent-nv-accent" checked={compare} onChange={(e) => setCompare(e.target.checked)} />
        Also fly the {isLqr ? 'PID cascade' : 'LQR'} and compare</label>
      <p className="m-0 text-xs text-nv-muted">Collective → height, {LONGITUDINAL_LABEL[layout].toLowerCase()} → pitch, lateral cyclic → roll, {pedal.toLowerCase()} → yaw.
        The PID outputs are decoupled by the inverse of the hover control matrix (swashplate phase error and collective–yaw torque mixed out).</p>
    </> },
    { id: 'pid', label: 'PID gains', summary: manual ? 'given by hand' : `rate ${formatValue(goals.rate_bandwidth_hz ?? 2, 2)} Hz`, tone: 'ok', show: !isLqr, content: <>
      <Segmented label="PID gains" value={manual ? 'manual' : 'bandwidth'} size="sm"
        onChange={(x) => setHc({ ...hc, gains: x, ...(x === 'manual' && !Object.keys(hc.manual || {}).length && design?.pid
          ? { manual: Object.fromEntries(design.pid.gains.map((g) => [g.key, g.reference])) } : {}) })}
        options={[['bandwidth', 'From bandwidths'], ['manual', 'Manual gains']]} />
      {manual ? GAIN_GROUPS.map(([title, keys]) => <div key={title} className="flex flex-col gap-2">
        <span className="text-[12px] font-medium text-nv-ink">{title}</span>
        {keys.map((k) => rows[k] && <GainInput key={k} label={SHORT_GAIN[k]} unit={rows[k].unit} value={hc.manual?.[k] ?? rows[k].reference}
          reference={rows[k].reference} onChange={(x) => set('manual', { ...(hc.manual || {}), [k]: x })} />)}
      </div>) : <>
        <NumberInput label="Rate bandwidth" unit="Hz" value={goals.rate_bandwidth_hz ?? 2} onChange={(x) => setGoal('rate_bandwidth_hz', x)} />
        <NumberInput label="Attitude bandwidth" unit="Hz" value={goals.attitude_bandwidth_hz ?? 0.7} onChange={(x) => setGoal('attitude_bandwidth_hz', x)} />
        <NumberInput label="Velocity bandwidth" unit="Hz" value={goals.velocity_bandwidth_hz ?? 0.3} onChange={(x) => setGoal('velocity_bandwidth_hz', x)} />
        <NumberInput label="Position bandwidth" unit="Hz" value={goals.position_bandwidth_hz ?? 0.1} onChange={(x) => setGoal('position_bandwidth_hz', x)} />
        <NumberInput label="Altitude bandwidth" unit="Hz" value={goals.altitude_bandwidth_hz ?? 0.4} onChange={(x) => setGoal('altitude_bandwidth_hz', x)} />
        <NumberInput label="Altitude damping" unit="" value={goals.damping_ratio ?? 0.8} onChange={(x) => setGoal('damping_ratio', x)} />
        <NumberInput label="Yaw rate bandwidth" unit="Hz" value={goals.yaw_rate_bandwidth_hz ?? 2} onChange={(x) => setGoal('yaw_rate_bandwidth_hz', x)} />
        <NumberInput label="Rate K_D share" unit="" value={goals.rate_kd_fraction ?? 0} onChange={(x) => setGoal('rate_kd_fraction', x)} />
        {rows.roll_rate_kp && <p className="m-0 font-mono text-[11.5px] text-nv-muted">roll K_P {formatValue(rows.roll_rate_kp.value, 3)} · pitch K_P {formatValue(rows.pitch_rate_kp.value, 3)} ·
          yaw K_P {formatValue(rows.yaw_rate_kp.value, 3)} °/(°/s) · altitude K_P {formatValue(rows.altitude_kp.value, 3)} °/m</p>}
        <p className="m-0 text-xs text-nv-muted">Rate K_P = ω/L_δ with the PI zero on the rotor's rate damping; each loop at least twice as fast as the one around it.
          Switch to manual gains to set every gain, with the bandwidth value beside it.</p>
      </>}
    </> },
    { id: 'lqr', label: 'LQR weights', summary: lqr.tuning === 'goal' ? `knob ${formatValue(lqr.goal_tuning ?? 0.5, 2)}` : 'Bryson weights', tone: 'ok', show: isLqr, content: <>
      <Segmented label="LQR tuning" value={lqr.tuning === 'goal' ? 'goal' : 'weights'} onChange={(x) => setLqr('tuning', x)} size="sm" options={[['goal', 'One knob'], ['weights', 'Weights']]} />
      {lqr.tuning === 'goal' && <label className="grid grid-cols-[132px_minmax(0,1fr)_48px] items-center gap-2 text-[12.5px] text-nv-muted">Smooth ↔ tight
        <input aria-label="LQR tuning knob" type="range" min="0" max="1" step="0.05" value={lqr.goal_tuning ?? 0.5} onChange={(e) => setLqr('goal_tuning', Number(e.target.value))} className="accent-[#FF8533]" />
        <span className="font-mono text-xs">{formatValue(lqr.goal_tuning ?? 0.5, 2)}</span></label>}
      <p className="m-0 text-xs text-nv-muted">Largest value you accept for each quantity (Bryson): Q = 1/max², R = 1/max². A smaller maximum, tighter control of it.
        {lqr.tuning === 'goal' ? ' The knob scales the state maxima tenfold either way.' : ''}</p>
      <NumberInput label="Position error" unit="m" value={lqr.position_error_m ?? 0.5} onChange={(x) => setLqr('position_error_m', x)} />
      <NumberInput label="Velocity" unit="m/s" value={lqr.velocity_m_s ?? 1.5} onChange={(x) => setLqr('velocity_m_s', x)} />
      <NumberInput label="Tilt" unit="°" value={lqr.tilt_deg ?? 10} onChange={(x) => setLqr('tilt_deg', x)} />
      <NumberInput label="Heading error" unit="°" value={lqr.yaw_error_deg ?? 10} onChange={(x) => setLqr('yaw_error_deg', x)} />
      <NumberInput label="Body rate" unit="°/s" value={lqr.rate_deg_s ?? 60} onChange={(x) => setLqr('rate_deg_s', x)} />
      <NumberInput label="Collective" unit="°" value={lqr.collective_deg ?? 2} onChange={(x) => setLqr('collective_deg', x)} />
      <NumberInput label="Cyclic" unit="°" value={lqr.cyclic_deg ?? 2} onChange={(x) => setLqr('cyclic_deg', x)} />
      <NumberInput label={pedal} unit="°" value={lqr.pedal_deg ?? 4} onChange={(x) => setLqr('pedal_deg', x)} />
      <NumberInput label="Integral time" unit="s" value={lqr.integral_time_s ?? 3} onChange={(x) => setLqr('integral_time_s', x)} />
      <NumberInput label="Error clip" unit="m" value={hc.max_position_error_m ?? 2} onChange={(x) => set('max_position_error_m', x)} />
      <p className="m-0 text-xs text-nv-muted">Designed on the hover model with the rotor states quasi-steady; the margins on the right include the flapping, servo and one step of delay.</p>
    </> },
    { id: 'advanced', label: 'Advanced · Q, R and K', summary: anyManual ? 'entries given by hand' : 'from the weights', tone: anyManual ? 'warn' : 'ok', show: isLqr, content: <>
      <p className="m-0 text-xs text-nv-muted">Every entry of the weights and of the gains, in SI units and radians. States x = [position x y z (heading frame, z down),
        velocity u v w, roll φ, pitch θ, heading ψ, body rates p q r, servo positions θ₀ lon lat ped from the trim, integrals of x y z ψ]; u = u_trim − K x.</p>
      {!L ? <p className="m-0 text-xs text-nv-muted">Computing the design…</p> : <>
        <div className="overflow-x-auto"><div style={{ minWidth: 20 * 58 + 32 }}>
          <MatrixEditor name="Q" value={L.Q} manual={L.Q_manual} symmetric labels={STATE_SHORT} onChange={(m) => setAdvanced('Q', m)} />
        </div></div>
        <MatrixEditor name="R" value={L.R} manual={L.R_manual} symmetric labels={INPUT_SHORT} onChange={(m) => setAdvanced('R', m)} />
        <KEditor lqr={L} onChange={(K) => setAdvanced('K', K)} />
        {anyManual && <button type="button" onClick={() => setLqr('advanced', { Q: null, R: null, K: null })}
          className="self-start text-[12px] text-nv-reference underline decoration-dotted underline-offset-2 hover:text-nv-ink">Clear every entry given by hand</button>}
      </>}
    </> },
    { id: 'servos', label: 'Servos and limits', summary: `${formatValue(head.servo_bandwidth_hz ?? 12, 3)} Hz · ${formatValue(hc.servo_rate_deg_s ?? 200, 3)} °/s`, tone: 'ok', show: true, content: <>
      <NumberInput label="Servo bandwidth" unit="Hz" value={head.servo_bandwidth_hz ?? 12} onChange={(x) => setHeadKey('servo_bandwidth_hz', x)} />
      <NumberInput label="Servo rate limit" unit="°/s" value={hc.servo_rate_deg_s ?? 200} onChange={(x) => set('servo_rate_deg_s', x)} />
      <NumberInput label="Collective min" unit="°" value={head.collective_min_deg ?? -2} onChange={(x) => setHeadKey('collective_min_deg', x)} />
      <NumberInput label="Collective max" unit="°" value={head.collective_max_deg ?? 14} onChange={(x) => setHeadKey('collective_max_deg', x)} />
      <NumberInput label="Cyclic range" unit="± °" value={head.cyclic_max_deg ?? 8} onChange={(x) => setHeadKey('cyclic_max_deg', x)} />
      <NumberInput label={`${pedal} min`} unit="°" value={hc.pedal_min_deg ?? null} onChange={(x) => set('pedal_min_deg', x)}
        placeholder={design?.plant ? formatValue(design.plant.pedal_range_deg[0], 3) : 'default'} />
      <NumberInput label={`${pedal} max`} unit="°" value={hc.pedal_max_deg ?? null} onChange={(x) => set('pedal_max_deg', x)}
        placeholder={design?.plant ? formatValue(design.plant.pedal_range_deg[1], 3) : 'default'} />
      <NumberInput label="Maximum tilt" unit="°" value={hc.max_tilt_deg ?? 25} onChange={(x) => set('max_tilt_deg', x)} />
      <NumberInput label="Maximum rate" unit="°/s" value={hc.max_rate_deg_s ?? 180} onChange={(x) => set('max_rate_deg_s', x)} />
      <NumberInput label="Maximum speed" unit="m/s" value={hc.max_speed_m_s ?? 8} onChange={(x) => set('max_speed_m_s', x)} />
      <p className="m-0 text-xs text-nv-muted">First-order servos with a blade-pitch rate limit; the collective and cyclic ranges are those of the rotor head (System).
        Tilt, rate and speed limits apply to the PID cascade.</p>
    </> },
  ].filter((x) => x.show);
}

// ------------------------------------------------------------------ centre

// Heading kept continuous: a turn through ±180° is drawn as a turn, not as a jump across the chart
const ANGLES = new Set(['yaw', 'yaw_ref']);
function unwrap(values) {
  const out = [];
  let shift = 0;
  values.forEach((y, i) => {
    if (i > 0 && y != null && values[i - 1] != null) shift -= 360 * Math.round((y - values[i - 1]) / 360);
    out.push(y == null ? y : y + shift);
  });
  return out;
}
const column = (series, key) => (ANGLES.has(key) ? unwrap(series[key]) : series[key]);

function Charts({ flight, previous, compare }) {
  const s = flight.series;
  const t = s.time_s;
  const end = t[t.length - 1];
  const ticks = [0, end / 2, end];
  const line = (key, color, label, dashed) => { const y = column(s, key); return { id: key, color, label, dashed, points: t.map((x, i) => ({ x, y: y[i] })) }; };
  const before = previous?.series?.time_s ? previous.series : null;
  const was = (key, label) => (before?.[key] ? [{ id: `${key}-before`, label, ...BEFORE, dashed: true, points: ((y) => before.time_s.map((x, i) => ({ x, y: y[i] })))(column(before, key)) }] : []);
  const other = flight.comparison;
  const otherName = other ? (other.architecture === 'lqr' ? 'LQR' : 'PID') : '';
  const ghost = (key, color) => (other?.series?.[key] ? [{ id: `${key}-other`, color, label: `${key} ${otherName}`, dashed: true,
    points: ((y) => other.series.time_s.map((x, i) => ({ x, y: y[i] })))(column(other.series, key)) }] : []);
  const theirs = (key) => (o) => (o.series?.time_s || []).map((x, i) => ({ x, y: o.series[key][i] }));
  const track = flight.scenario?.kind === 'waypoints' && s.east_ref;
  const span = track ? Math.max(1, ...s.east.map(Math.abs), ...s.east_ref.map(Math.abs)) : 1;
  const trackDomain = [-Math.ceil(span * 1.1), Math.ceil(span * 1.1)];
  const layout = flight.helicopter?.layout;
  return <div className="grid grid-cols-1 gap-5 2xl:grid-cols-2">
    <LineChart title="Position" unit="m" xLabel="time s" xDomain={[0, end]} xTicks={ticks} legend
      series={withCompare(compare, [line('north', ORANGE, compare?.active ? `north v${compare.currentVersion}` : 'north'), line('north_ref', GREY, 'north ref', true),
        line('east', CYAN, 'east'), ...(s.east_ref?.some((x) => x) ? [line('east_ref', '#5FB0B7', 'east ref', true)] : []),
        ...was('north', 'north before the last edit'), ...ghost('north', ORANGE), ...ghost('east', CYAN)], 'north', theirs('north'))} />
    <LineChart title="Attitude" unit="°" xLabel="time s" xDomain={[0, end]} xTicks={ticks} legend
      series={[line('roll', ORANGE, 'roll'), line('pitch', CYAN, 'pitch'), line('yaw', VIOLET, 'yaw'), line('yaw_ref', GREY, 'yaw ref', true),
        ...was('yaw', 'yaw before'), ...ghost('pitch', CYAN), ...ghost('yaw', VIOLET)]} />
    <LineChart title="Altitude" unit="m" xLabel="time s" xDomain={[0, end]} xTicks={ticks} legend
      series={withCompare(compare, [line('altitude', ORANGE, compare?.active ? `altitude v${compare.currentVersion}` : 'altitude'), line('altitude_ref', GREY, 'reference', true),
        ...was('altitude', 'before the last edit')], 'altitude', theirs('altitude'))} />
    <LineChart title="Controls (servo positions)" unit="°" xLabel="time s" xDomain={[0, end]} xTicks={ticks} legend
      series={[line('collective', ORANGE, 'collective'), line('longitudinal', CYAN, LONGITUDINAL_LABEL[layout]?.toLowerCase() || 'longitudinal'),
        line('lateral', GREEN, 'lateral cyclic'), line('pedal', VIOLET, PEDAL_LABEL[layout]?.toLowerCase() || 'pedal'),
        ...was('collective', 'collective before'), ...was('longitudinal', 'longitudinal before'), ...was('lateral', 'lateral before'), ...was('pedal', 'pedal before')]} />
    <LineChart title="Blade flapping (tip-path tilt to the shaft)" unit="°" xLabel="time s" xDomain={[0, end]} xTicks={ticks} legend
      series={[line('flap_lon', CYAN, 'longitudinal a₁ (aft +), rotor 1'), line('flap_lat', GREEN, 'lateral b₁ (right +), rotor 1'), line('flapping', ORANGE, 'largest tilt, any rotor'),
        ...was('flapping', 'largest before')]} />
    {layout === 'single' && <LineChart title="Tail-rotor thrust" unit="N" xLabel="time s" xDomain={[0, end]} xTicks={ticks} legend={Boolean(before)}
      series={[line('tail_thrust', VIOLET, 'tail thrust'), ...was('tail_thrust', 'before')]} />}
    {track && <LineChart title="Ground track (north against east)" unit="m north" xLabel="east m" xDomain={trackDomain} xTicks={[trackDomain[0], 0, trackDomain[1]]} legend
      series={[{ id: 'track', color: ORANGE, label: 'flown', points: s.east.map((x, i) => ({ x, y: s.north[i] })) },
        { id: 'track-ref', color: GREY, label: 'reference', dashed: true, points: s.east_ref.map((x, i) => ({ x, y: s.north_ref[i] })) },
        ...(before?.east ? [{ id: 'track-before', label: 'before', ...BEFORE, dashed: true, points: before.east.map((x, i) => ({ x, y: before.north[i] })) }] : [])]} />}
  </div>;
}

const COMPARE_ROWS = [['Step settling (±10 %)', 'north_settling_s', 's'], ['Overshoot', 'north_overshoot_pct', '%'], ['Tracking error (RMS)', 'tracking_error_rms_m', 'm'],
  ['Gust drift', 'gust_drift_m', 'm'], ['Largest tilt', 'max_tilt_deg', '°'], ['Largest flapping', 'flapping_max_deg', '°'], ['Servos at a limit', 'saturation_pct', '%']];

function Change({ now, was }) {
  if (now == null || was == null || Math.abs(now - was) <= 1e-6 * Math.max(1, Math.abs(was))) return null;
  const d = now - was;
  return <span className={`ml-1.5 text-[11px] ${d < 0 ? 'text-nv-ok-ink' : 'text-nv-warn-ink'}`} title="change from before the last edit">{d > 0 ? '+' : '−'}{formatValue(Math.abs(d), 2)}</span>;
}

export function HelicopterCentre({ flight, previous, compare, context, live, onLive, previewing, busy, onRun }) {
  if (!flight?.helicopter) {
    return <ReadyCard title="Ready to fly the helicopter" detail="The closed-loop response to the scenario with collective, cyclic and pedal: margins, servo positions and blade flapping."
      estimate="A few seconds" runLabel="Simulate" onRun={onRun} busy={busy} />;
  }
  const m = flight.metrics;
  const p = previous?.metrics;
  const g = flight.margins;
  const name = (a) => (a === 'lqr' ? 'LQR' : 'PID cascade');
  return <>
    <div className="flex flex-wrap items-center gap-3 text-[12.5px] text-nv-muted">
      <span>{name(flight.architecture)} · {flight.scenario?.kind === 'waypoints' ? 'waypoints' : 'steps and gust'}{previous ? ' · dashed: before the last edit' : ''}</span>
      <span className="flex-1" />
      {previewing && <span role="status" className="text-nv-reference">Re-running…</span>}
      <label className="inline-flex items-center gap-2 text-nv-ink"><input type="checkbox" className="accent-nv-accent" checked={live} onChange={(e) => onLive(e.target.checked)} />Re-run as I tune</label>
    </div>
    <dl className="m-0 grid grid-cols-2 gap-4 rounded-lg border border-nv-line p-4 lg:grid-cols-4">
      <Metric label="Roll (lateral) phase margin" value={formatValue(g.lateral_phase_margin_deg, 3)} unit="°" sub={`at ${formatValue(g.lateral_crossover_hz, 3)} Hz · pitch ${formatValue(g.longitudinal_phase_margin_deg, 3)}°`} />
      <Metric label="Yaw (pedal) phase margin" value={formatValue(g.pedal_phase_margin_deg, 3)} unit="°" sub={`collective ${formatValue(g.collective_phase_margin_deg, 3)}°`} />
      {m.tracking_error_rms_m != null
        ? <Metric label="Tracking error (RMS)" value={formatValue(m.tracking_error_rms_m, 3)} unit="m" sub={`max ${formatValue(m.tracking_error_max_m, 3)} m`} />
        : <Metric label="Step settling (±10 %)" value={m.north_settling_s == null ? '—' : formatValue(m.north_settling_s, 3)} unit="s" sub={`overshoot ${formatValue(m.north_overshoot_pct, 3)} %`} />}
      <Metric label="Largest flapping" value={formatValue(m.flapping_max_deg, 3)} unit="°" sub={`gust drift ${formatValue(m.gust_drift_m, 3)} m · servos limited ${formatValue(m.saturation_pct, 2)} %`} />
    </dl>
    {p && <div className="shrink-0 overflow-x-auto rounded-lg border border-nv-line">
      <table aria-label="Change from before the last edit" className="w-full min-w-[560px] border-collapse text-[12.5px]">
        <thead><tr className="text-right text-xs text-nv-muted">{COMPARE_ROWS.map(([label, , unit]) => <th key={label} scope="col" className="px-3 py-2 font-medium">{label} <span className="font-normal">[{unit}]</span></th>)}</tr></thead>
        <tbody><tr className="border-t border-nv-line text-right font-mono tabular-nums">{COMPARE_ROWS.map(([label, key]) => <td key={label} className="px-3 py-2">
          {m[key] == null ? '—' : formatValue(m[key], 3)}<Change now={m[key]} was={p[key]} /></td>)}</tr></tbody>
      </table>
    </div>}
    <CompareTable compare={compare} result={flight} version={context.version}
      rows={[['Roll phase margin', (r) => r.margins.roll_rate_phase_margin_deg, '°', 3], ['Step overshoot', (r) => r.metrics.north_overshoot_pct, '%', 3],
        ['Tracking error', (r) => r.metrics.tracking_error_rms_m, 'm', 3], ['Gust drift', (r) => r.metrics.gust_drift_m, 'm', 3], ['Servos at a limit', (r) => r.metrics.saturation_pct, '%', 2]]} />
    {flight.comparison && <table className="w-full max-w-xl border-collapse text-[12.5px]">
      <caption className="pb-2 text-left text-[13px] font-medium text-nv-ink-strong">Same scenario, both architectures (dashed: {name(flight.comparison.architecture)})</caption>
      <thead><tr className="text-xs text-nv-muted"><th className="py-1 text-left font-normal" scope="col">Metric</th>
        <th className="py-1 text-right font-normal" scope="col">{name(flight.architecture)}</th><th className="py-1 text-right font-normal" scope="col">{name(flight.comparison.architecture)}</th></tr></thead>
      <tbody>{COMPARE_ROWS.filter(([, key]) => m[key] != null || flight.comparison.metrics[key] != null).map(([label, key, unit]) => <tr key={key} className="border-t border-nv-line">
        <td className="py-1.5">{label}</td><td className="py-1.5 text-right font-mono">{formatValue(m[key], 3)} {unit}</td>
        <td className="py-1.5 text-right font-mono">{formatValue(flight.comparison.metrics[key], 3)} {unit}</td></tr>)}</tbody>
    </table>}
    <Charts flight={flight} previous={previous?.helicopter ? previous : null} compare={compare} />
  </>;
}

// ------------------------------------------------------------------ side: the loops of the controller

export function HelicopterLoopPanel({ design, error }) {
  const [axis, setAxis] = useState('lateral');
  if (!design) return error ? <p className="m-0 text-xs text-nv-err-ink">{error}</p> : <p className="m-0 text-xs text-nv-muted">Designing the controller…</p>;
  const loop = design.loops?.[axis];
  const bode = loop?.bode || [];
  const lo = Math.log10(bode[0]?.frequency_hz || 0.01), hi = Math.log10(bode.at(-1)?.frequency_hz || 100);
  const slowest = design.poles?.[0];
  const t = design.trim || {};
  const d = design.derivatives || {};
  const pedal = PEDAL_LABEL[design.layout] || 'Pedal';
  const decades = [-2, -1, 0, 1, 2, 3].filter((x) => x >= lo && x <= hi);
  return <div className="flex flex-col gap-3 rounded-lg border border-nv-line p-3.5">
    <div className="flex items-baseline justify-between"><span className="text-[13px] font-medium text-nv-ink-strong">{design.architecture === 'lqr' ? 'LQR loops' : 'PID loops'}</span>
      <span className="text-xs text-nv-muted">at hover, updated as you tune</span></div>
    {error && <p className="m-0 text-xs text-nv-err-ink">{error}</p>}
    <table aria-label="Loop margins by control" className="w-full border-collapse text-[12px]">
      <thead><tr className="text-right text-[11px] text-nv-muted"><th scope="col" className="py-1 text-left font-normal">Broken at</th><th scope="col" className="py-1 font-normal">PM °</th>
        <th scope="col" className="py-1 font-normal">GM dB</th><th scope="col" className="py-1 font-normal">f_c Hz</th></tr></thead>
      <tbody>{AXES.map(([key, label]) => { const l = design.loops[key]; return <tr key={key} onClick={() => setAxis(key)}
        className={`cursor-pointer border-t border-nv-line text-right font-mono ${axis === key ? 'bg-nv-accent/10' : 'hover:bg-nv-hover'}`}>
        <th scope="row" className="py-1 text-left font-sans font-normal">{key === 'pedal' ? pedal : label}</th>
        <td className={`py-1 ${l.phase_margin_deg != null && l.phase_margin_deg < 30 ? 'text-nv-warn-ink' : ''}`}>{l.phase_margin_deg == null ? '—' : formatValue(l.phase_margin_deg, 3)}</td>
        <td className="py-1">{l.gain_margin_db == null ? '∞' : formatValue(l.gain_margin_db, 3)}</td><td className="py-1">{l.crossover_hz == null ? '—' : formatValue(l.crossover_hz, 3)}</td></tr>; })}</tbody>
    </table>
    <dl className="m-0 grid grid-cols-2 gap-3">
      <Metric size="sm" label="Slowest pole" value={slowest ? `${formatValue(slowest.real, 3)}${slowest.imag > 1e-6 ? ` ± ${formatValue(slowest.imag, 3)}j` : ''}` : '—'} unit=""
        sub={design.stable ? `ζ min ${formatValue(design.damping_min, 3)}` : 'unstable'} />
      <Metric size="sm" label="Hover trim" value={formatValue(t.collective_deg, 3)} unit="° coll." sub={`${pedal.toLowerCase()} ${formatValue(t.pedal_deg, 3)}° · roll ${formatValue(t.roll_deg, 2)}°`} />
    </dl>
    {!design.stable && <p className="m-0 text-xs text-nv-err-ink">The linearised closed loop is unstable at hover: lower the gains or the bandwidths.</p>}
    {bode.length > 1 && <>
      <LineChart title={`Open loop |L| at the ${axis === 'pedal' ? pedal.toLowerCase() : axis}`} unit="dB" xLabel="Hz" height={150} xDomain={[lo, hi]} xTicks={decades}
        formatXTick={(x) => String(10 ** x)} digits={3}
        series={[{ id: 'm', color: ORANGE, points: bode.map((b) => ({ x: Math.log10(b.frequency_hz), y: b.magnitude_db })) },
          { id: 'one', color: GREY, dashed: true, dash: '2 4', points: [{ x: lo, y: 0 }, { x: hi, y: 0 }] }]} />
      <LineChart title="Phase of L" unit="°" xLabel="Hz" height={150} xDomain={[lo, hi]} xTicks={decades} formatXTick={(x) => String(10 ** x)} digits={3}
        series={[{ id: 'p', color: CYAN, points: bode.map((b) => ({ x: Math.log10(b.frequency_hz), y: b.phase_deg })) }]} />
    </>}
    <p className="m-0 text-xs text-nv-muted">Loop broken at one control with the others closed, on the full hover model: flapping and thrust lag (τ {formatValue(design.plant?.flap_time_constant_s, 2)} s),
      servos ({formatValue(design.plant?.servo_bandwidth_hz, 3)} Hz) and one control step of delay.</p>
    <p className="m-0 font-mono text-[11px] text-nv-muted">L_p {formatValue(d.Lp_per_s, 3)} · M_q {formatValue(d.Mq_per_s, 3)} · N_r {formatValue(d.Nr_per_s, 3)} · Z_w {formatValue(d.Zw_per_s, 3)} 1/s
      {d.pitch_from_lateral_ratio ? ` · cross-coupling ${formatValue(d.pitch_from_lateral_ratio, 2)}` : ''}</p>
  </div>;
}
