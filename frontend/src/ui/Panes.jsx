import { PanelRightClose, PanelRightOpen } from 'lucide-react';
import { useCallback, useEffect, useRef, useState } from 'react';

// Resizable columns of the three-band pages: the left sheet and the right panel are dragged by their inner edge
// (or moved with the arrow keys once focused); a double click, Enter or Home puts the default width back. Widths
// are kept per kind of page (all the section pages share theirs) in localStorage.
// The grid reads them as CSS variables: grid-cols-[var(--nv-left)_minmax(0,1fr)_var(--nv-right)].

const RAIL = 84;
const CENTRE_MIN = 420;
const STORE = 'nova.panes.';
const WIDE = 1600;
const MIN = { left: 280, right: 300 };  // narrower, the sheet fields become unreadable

function read(key) {
  try { return JSON.parse(localStorage.getItem(STORE + key) || 'null') || {}; } catch { return {}; }
}

export function usePanes(key, { left = [340, 360], right = [480, 600], min = MIN } = {}) {
  const [stored, setStored] = useState(() => read(key));
  const [wide, setWide] = useState(() => typeof window !== 'undefined' && window.innerWidth >= WIDE);
  useEffect(() => {
    const onResize = () => setWide(window.innerWidth >= WIDE);
    window.addEventListener('resize', onResize);
    return () => window.removeEventListener('resize', onResize);
  }, []);
  // other pages of the same kind share the widths
  useEffect(() => {
    const onStorage = (event) => { if (event.key === STORE + key) setStored(read(key)); };
    const onLocal = (event) => { if (event.detail === key) setStored(read(key)); };
    window.addEventListener('storage', onStorage);
    window.addEventListener('nova-panes', onLocal);
    return () => { window.removeEventListener('storage', onStorage); window.removeEventListener('nova-panes', onLocal); };
  }, [key]);
  const defaults = { left: wide ? left[1] : left[0], right: wide ? right[1] : right[0] };
  const widths = { left: stored.left ?? defaults.left, right: stored.right ?? defaults.right };
  const save = useCallback((next) => {
    setStored(next);
    try { localStorage.setItem(STORE + key, JSON.stringify(next)); } catch { /* private mode: kept for this page */ }
    window.dispatchEvent(new CustomEvent('nova-panes', { detail: key }));
  }, [key]);
  const clamp = (side, value, other) => {
    const view = typeof window !== 'undefined' ? window.innerWidth : 1920;
    const max = side === 'left' ? Math.min(760, view * 0.45) : Math.min(1200, view * 0.55);
    const room = view - RAIL - CENTRE_MIN - (other ?? 0);
    return Math.round(Math.max(min[side], Math.min(value, max, room)));
  };
  const set = (side, value, live = false) => {
    const next = { ...stored, [side]: value == null ? undefined : clamp(side, value, side === 'left' ? widths.right : widths.left) };
    if (live) setStored(next); else save(next);
    window.dispatchEvent(new Event('resize'));  // charts and 3-D views measure their box on resize
  };
  const hidden = Boolean(stored.hidden);
  const toggle = () => { save({ ...stored, hidden: !hidden }); window.dispatchEvent(new Event('resize')); };
  return { widths, defaults, set, save, stored, min, hidden, toggle, style: { '--nv-left': `${widths.left}px`, '--nv-right': `${widths.right}px` } };
}

// The drag handle on the inner edge of a column, a child of the (positioned) grid that carries panes.style, so it stays
// put while the columns scroll. side: which column it sizes ('left' sits on its right edge).
export function PaneHandle({ panes, side, label, className = '' }) {
  const start = useRef(null);
  const [dragging, setDragging] = useState(false);
  const width = panes.widths[side];
  const sign = side === 'left' ? 1 : -1;
  const onPointerDown = (event) => {
    if (event.button !== 0) return;
    event.preventDefault();
    event.currentTarget.setPointerCapture(event.pointerId);
    start.current = { x: event.clientX, width };
    setDragging(true);
    document.body.classList.add('nv-resizing');
  };
  const onPointerMove = (event) => {
    if (!start.current) return;
    panes.set(side, start.current.width + sign * (event.clientX - start.current.x), true);
  };
  const end = (event) => {
    if (!start.current) return;
    start.current = null;
    setDragging(false);
    document.body.classList.remove('nv-resizing');
    event.currentTarget.releasePointerCapture?.(event.pointerId);
    panes.save({ ...panes.stored, [side]: panes.widths[side] });
  };
  const onKeyDown = (event) => {
    const step = event.shiftKey ? 64 : 16;
    if (event.key === 'ArrowLeft') panes.set(side, width - sign * step);
    else if (event.key === 'ArrowRight') panes.set(side, width + sign * step);
    else if (event.key === 'Home' || event.key === 'Enter') panes.set(side, null);
    else return;
    event.preventDefault();
  };
  return <div role="separator" aria-orientation="vertical" aria-label={label} aria-valuenow={width} aria-valuemin={panes.min[side]}
    tabIndex={0} title="Drag to resize · double-click for the default width"
    onPointerDown={onPointerDown} onPointerMove={onPointerMove} onPointerUp={end} onPointerCancel={end} onDoubleClick={() => panes.set(side, null)} onKeyDown={onKeyDown}
    style={side === 'left' ? { left: 'calc(var(--nv-left) - 4px)' } : { right: 'calc(var(--nv-right) - 4px)' }}
    className={`group absolute inset-y-0 z-20 w-2 cursor-col-resize touch-none focus-visible:outline-none ${className}`}>
    <span aria-hidden="true" className={`nv-ease absolute inset-y-0 left-1/2 w-[2px] -translate-x-1/2 rounded-full ${dragging ? 'bg-nv-accent' : 'bg-transparent group-hover:bg-nv-accent/60 group-focus-visible:bg-nv-accent'}`} />
  </div>;
}

// Shows or hides the right panel at xl widths: a round button straddling the panel's edge (the screen edge when hidden).
export function PanelToggle({ panes, label = 'results panel' }) {
  const Icon = panes.hidden ? PanelRightOpen : PanelRightClose;
  return <button type="button" onClick={panes.toggle} aria-pressed={!panes.hidden}
    aria-label={`${panes.hidden ? 'Show' : 'Hide'} the ${label}`} title={`${panes.hidden ? 'Show' : 'Hide'} the ${label}`}
    style={{ right: panes.hidden ? '10px' : 'calc(var(--nv-right) - 13px)' }}
    className="nv-ease absolute top-3 z-30 hidden h-[26px] w-[26px] place-items-center rounded-full border border-nv-line bg-nv-chrome text-nv-muted hover:border-nv-accent/60 hover:text-nv-ink-strong focus-visible:outline-none focus-visible:ring-2 focus-visible:ring-nv-accent xl:grid">
    <Icon size={14} aria-hidden="true" />
  </button>;
}
